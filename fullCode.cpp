#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <U8g2lib.h>
#include <Keypad.h>
#include <HX711.h>
#include <DFRobot_MAX30102.h>
#include <WiFi.h>
#include <Firebase_ESP_Client.h>
#include "addons/TokenHelper.h"
#include "addons/RTDBHelper.h"
#include <time.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>

// WiFi credentials - UPDATE THESE WITH YOUR WIFI
#define WIFI_SSID "wifi"
#define WIFI_PASSWORD "password"

// Firebase project credentials
#define API_KEY "AIzaSyATu43da3NDgXtOfNW0x8PI93-ufwl-nwA"
#define FIREBASE_PROJECT_ID "healthcare-f8131"
#define USER_EMAIL "example@gmail.com"
#define USER_PASSWORD "password"

// NTP Server for timestamp
const char* ntpServer = "pool.ntp.org";
const long gmtOffset_sec = 19800; // GMT+5:30 for Sri Lanka
const int daylightOffset_sec = 0;

// Sensor I2C addresses
#define MAX30205_ADDRESS 0x48

// ECG AD8232 Pins
#define ECG_PIN 34
#define LO_PLUS 35
#define LO_MINUS 39

// HX711 Pins
#define DT 4
#define SCK 17

// Display setup
U8G2_ST7920_128X64_F_SW_SPI u8g2(U8G2_R0, 18, 23, 5, 16);

// Keypad setup
const byte ROWS = 4;
const byte COLS = 4;
char keys[ROWS][COLS] = {
  {'1','2','3','A'},
  {'4','5','6','B'},
  {'7','8','9','C'},
  {'*','0','#','D'}
};
byte rowPins[ROWS] = {13, 12, 14, 27};
byte colPins[COLS] = {26, 25, 33, 32};
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

// WebSocket server on port 81
WebSocketsServer webSocket = WebSocketsServer(81);

// Sensor 
Adafruit_VL53L0X lox = Adafruit_VL53L0X();
HX711 scale;
DFRobot_MAX30102 particleSensor;

// Firebase objects
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// System states
enum SystemState {
  WELCOME_STATE,
  NIC_INPUT_STATE,
  MENU_STATE,
  HEART_RATE_STATE,
  TEMPERATURE_STATE,
  WEIGHT_STATE,
  HEIGHT_STATE,
  BLOOD_PRESSURE_STATE,
  BMI_STATE,
  ECG_STATE  
};

float bmi = 0.0;


SystemState currentState = WELCOME_STATE;
String nicNumber = "";
String documentId = "";
bool sessionActive = false;
bool dataChanged = false;
unsigned long sessionStartTime = 0;

// ECG sampling 
const int SAMPLE_RATE = 1000;
const int ECG_BUFFER_SIZE = 200;  
const int FILTER_SIZE = 5;

// ECG data 
int ecgBuffer[ECG_BUFFER_SIZE];
int bufferIndex = 0;
unsigned long lastSampleTime = 0;
const unsigned long SAMPLE_INTERVAL = 1000000 / SAMPLE_RATE; 

// ECG Signal processing 
float filteredValue = 0;
float prevFilteredValue = 0;

// Moving average filter ECG noise
class MovingAverageFilter {
private:
    float buffer[FILTER_SIZE];
    int index;
    float sum;
    
public:
    MovingAverageFilter() {
        index = 0;
        sum = 0;
        for(int i = 0; i < FILTER_SIZE; i++) {
            buffer[i] = 0;
        }
    }
    
    float filter(float input) {
        sum -= buffer[index];
        buffer[index] = input;
        sum += input;
        index = (index + 1) % FILTER_SIZE;
        return sum / FILTER_SIZE;
    }
};

MovingAverageFilter movingAvg;

// High-pass filter for baseline drift removal
class HighPassFilter {
private:
    float alpha;
    float prevInput;
    float prevOutput;
    
public:
    HighPassFilter(float cutoffFreq, float sampleRate) {
        float RC = 1.0 / (2.0 * PI * cutoffFreq);
        float dt = 1.0 / sampleRate;
        alpha = RC / (RC + dt);
        prevInput = 0;
        prevOutput = 0;
    }
    
    float filter(float input) {
        float output = alpha * (prevOutput + input - prevInput);
        prevInput = input;
        prevOutput = output;
        return output;
    }
};

HighPassFilter highPassFilter(0.5, SAMPLE_RATE);

// Low-pass filter for high-frequency noise removal
class LowPassFilter {
private:
    float alpha;
    float prevOutput;
    
public:
    LowPassFilter(float cutoffFreq, float sampleRate) {
        float RC = 1.0 / (2.0 * PI * cutoffFreq);
        float dt = 1.0 / sampleRate;
        alpha = dt / (RC + dt);
        prevOutput = 0;
    }
    
    float filter(float input) {
        prevOutput = alpha * input + (1 - alpha) * prevOutput;
        return prevOutput;
    }
};

LowPassFilter lowPassFilter(150, SAMPLE_RATE);

// Notch filter for 50/60 Hz power line noise
class NotchFilter {
private:
    float x1, x2, y1, y2;
    float a0, a1, a2, b1, b2;
    
public:
    NotchFilter(float notchFreq, float sampleRate, float Q = 10.0) {
        x1 = x2 = y1 = y2 = 0;
        
        float w = 2.0 * PI * notchFreq / sampleRate;
        float cosw = cos(w);
        float sinw = sin(w);
        float alpha = sinw / (2.0 * Q);
        
        a0 = 1.0 + alpha;
        a1 = -2.0 * cosw;
        a2 = 1.0 - alpha;
        b1 = -2.0 * cosw;
        b2 = 1.0 - alpha;
        
        // Normalize
        a1 /= a0;
        a2 /= a0;
        b1 /= a0;
        b2 /= a0;
        a0 = 1.0;
    }
    
    float filter(float input) {
        float output = input + a1 * x1 + a2 * x2 - b1 * y1 - b2 * y2;
        
        x2 = x1;
        x1 = input;
        y2 = y1;
        y1 = output;
        
        return output;
    }
};

NotchFilter notchFilter(50, SAMPLE_RATE);

// WebSocket ECG data transmission
const int WS_BATCH_SIZE = 20;
int wsBatch[WS_BATCH_SIZE];
int wsBatchIndex = 0;
unsigned long lastHeartbeat = 0;

// ECG quality assessment
class ECGQualityAssessment {
private:
    int noiseBuffer[50];
    int noiseIndex;
    float baselineVariance;
    
public:
    ECGQualityAssessment() {
        noiseIndex = 0;
        baselineVariance = 0;
        for(int i = 0; i < 50; i++) {
            noiseBuffer[i] = 0;
        }
    }
    
    int assessQuality(int rawValue, float filteredValue) {
        float noise = abs(rawValue - filteredValue);
        noiseBuffer[noiseIndex] = noise;
        noiseIndex = (noiseIndex + 1) % 50;
        
        float avgNoise = 0;
        for(int i = 0; i < 50; i++) {
            avgNoise += noiseBuffer[i];
        }
        avgNoise /= 50;
        
        int quality = map(avgNoise, 0, 200, 100, 0);
        return constrain(quality, 0, 100);
    }
};

ECGQualityAssessment qualityAssessment;

// Other health sensor variables (existing)
int32_t heartRate = 0;
int8_t heartRateValid = 0;
int32_t SPO2 = 0;
int8_t SPO2Valid = 0;
float temperature = 0.0;
float weight = 0.0;
int height = 0;
float bmi = 0.0;


// Simple averaging for heart rate sensor
int32_t lastValidHR = 0;
int32_t lastValidSPO2 = 0;
int validCount = 0;

// Timing variables
unsigned long lastSensorRead = 0;
unsigned long lastFirebaseUpdate = 0;
const unsigned long SENSOR_INTERVAL = 1000;
const unsigned long FIREBASE_INTERVAL = 3000;

// ECG session tracking
bool ecgSessionActive = false;
String ecgDataBuffer = "";

void setup() {
    Serial.begin(115200);
    Wire.begin(21, 22);

    // Set ADC resolution to 12-bit for better ECG precision
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);

    // Initialize display first
    u8g2.begin();
    displayStartupMessage();

    // Initialize WiFi
    initWiFi();

    // Initialize time
    initTime();

    // Initialize random seed
    initRandomSeed();

    // Initialize Firebase
    initFirebase();

    // Initialize WebSocket server
    initWebSocket();

    // Initialize sensors
    initSensors();

    // Initialize ECG pins
    pinMode(LO_PLUS, INPUT);
    pinMode(LO_MINUS, INPUT);

    // Clear ECG buffer
    for (int i = 0; i < ECG_BUFFER_SIZE; i++) {
        ecgBuffer[i] = 2048; // Middle value for 12-bit ADC
    }

    displayWelcome();
    lastSampleTime = micros();
    Serial.println("Integrated Health Monitor with ECG initialized successfully!");
}

void displayStartupMessage() {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_ncenB08_tr);
    u8g2.drawStr(0, 20, "Health Monitor ");
    u8g2.drawStr(0, 40, "Starting...");
    u8g2.sendBuffer();
}

void initWiFi() {
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_ncenB08_tr);
    u8g2.drawStr(0, 30, "Connecting WiFi...");
    u8g2.sendBuffer();

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 20) {
        delay(500);
        Serial.print(".");
        attempts++;
    }

    if (WiFi.status() == WL_CONNECTED) {
        Serial.println();
        Serial.print("Connected with IP: ");
        Serial.println(WiFi.localIP());
    } else {
        Serial.println("Failed to connect to WiFi!");
    }
}

void initTime() {
    configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
    Serial.println("Getting time from NTP server...");

    struct tm timeinfo;
    if(!getLocalTime(&timeinfo)){
        Serial.println("Failed to obtain time");
    } else {
        Serial.println("Time synchronized with NTP server");
    }
}

void initRandomSeed() {
    unsigned long seed = millis() + 
                        micros() + 
                        analogRead(0) + 
                        analogRead(1) + 
                        esp_random();

    if (WiFi.status() == WL_CONNECTED) {
        String mac = WiFi.macAddress();
        for (int i = 0; i < mac.length(); i++) {
            seed += (unsigned long)mac.charAt(i) * (i + 1);
        }
    }

    randomSeed(seed);
    Serial.println("Random seed initialized with value: " + String(seed));
}

void initFirebase() {
    config.api_key = API_KEY;
    auth.user.email = USER_EMAIL;
    auth.user.password = USER_PASSWORD;
    config.token_status_callback = tokenStatusCallback;

    Firebase.begin(&config, &auth);
    Firebase.reconnectWiFi(true);

    Serial.println("Firebase initialized");
}

void initWebSocket() {
    webSocket.begin();
    webSocket.onEvent(webSocketEvent);
    Serial.println("WebSocket server initialized on port 81");
    Serial.print("WebSocket URL: ws://");
    Serial.print(WiFi.localIP());
    Serial.println(":81");
}

void initSensors() {
    // Initialize VL53L0X
    if (!lox.begin()) {
        Serial.println("VL53L0X not detected!");
    } else {
        Serial.println("VL53L0X initialized successfully");
    }

    // Initialize MAX30102
    if (!particleSensor.begin()) {
        Serial.println("MAX30102 not found!");
        while(1);
    }

    particleSensor.sensorConfiguration(25, SAMPLEAVG_4, MODE_MULTILED, SAMPLERATE_100, PULSEWIDTH_411, ADCRANGE_16384);
    Serial.println("Place finger on sensor...");
    delay(2000);

    // Initialize HX711
    scale.begin(DT, SCK);
    scale.set_scale(21598.7);
    scale.tare();
    Serial.println("HX711 (Weight sensor) initialized");

    Serial.println("All sensors initialized");
}

String getFirestoreTimestamp() {
    struct tm timeinfo;
    if(!getLocalTime(&timeinfo)){
        time_t now = time(nullptr);
        if (now < 1000000) {
            now = millis() / 1000 + 1609459200;
        }
        struct tm* utc_tm = gmtime(&now);
        if (utc_tm) timeinfo = *utc_tm;
    }

    char timestamp[30];
    strftime(timestamp, sizeof(timestamp), "%Y-%m-%dT%H:%M:%S.000Z", &timeinfo);
    return String(timestamp);
}

String generateFirebaseFunctionId() {
    struct tm timeinfo;
    if(getLocalTime(&timeinfo)) {
        char datePart[12];
        char timePart[8];
        strftime(datePart, sizeof(datePart), "%Y-%m-%d", &timeinfo);
        strftime(timePart, sizeof(timePart), "%H%M%S", &timeinfo);

        randomSeed(micros() + esp_random());
        String randomPart = "";
        const String chars = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789";
        for (int i = 0; i < 5; i++) {
            randomPart += chars.charAt(random(0, chars.length()));
        }

        String finalId = String(datePart) + "_" + String(timePart) + "_" + randomPart;
        Serial.println("Generated Firebase Function Compatible ID: " + finalId);
        return finalId;
    } else {
        return "T" + String(millis()) + "_" + String(random(1000, 9999));
    }
}

FirebaseJson createFirestoreTimestamp() {
    FirebaseJson timestampField;
    String formattedTimestamp = getFirestoreTimestamp();
    timestampField.set("timestampValue", formattedTimestamp);
    Serial.println("Generated timestamp: " + formattedTimestamp);
    return timestampField;
}

void loop() {
    // Handle WebSocket connections
    webSocket.loop();

    // Handle keypad input
    char key = keypad.getKey();
    if (key) {
        handleKeyPress(key);
    }

    // Sample ECG data at precise intervals when in ECG state
    if (currentState == ECG_STATE && (micros() - lastSampleTime >= SAMPLE_INTERVAL)) {
        sampleAndProcessECG();
        lastSampleTime = micros();
    }

    // Read other sensors at intervals
    if (millis() - lastSensorRead > SENSOR_INTERVAL) {
        readSensors();
        lastSensorRead = millis();
    }

    // Update Firebase if session is active and data changed
    if (sessionActive && dataChanged && (millis() - lastFirebaseUpdate > FIREBASE_INTERVAL)) {
        updateFirebaseData();
        lastFirebaseUpdate = millis();
        dataChanged = false;
    }

    // Update LCD display every 50ms
    static unsigned long lastLCDUpdate = 0;
    if (millis() - lastLCDUpdate > 50) {
        updateDisplay();
        lastLCDUpdate = millis();
    }

    // Send WebSocket heartbeat every 5 seconds
    if (millis() - lastHeartbeat > 5000) {
        sendHeartbeat();
        lastHeartbeat = millis();
    }

    delay(10); // Small delay to prevent watchdog issues
}

void handleKeyPress(char key) {
    Serial.println("Key pressed: " + String(key));

    switch (currentState) {
        case WELCOME_STATE:
            if (key == 'A') {
                currentState = NIC_INPUT_STATE;
                nicNumber = "";
                Serial.println("Switching to NIC input state");
            }
            break;

        case NIC_INPUT_STATE:
            if (key >= '0' && key <= '9') {
                if (nicNumber.length() < 12) {
                    nicNumber += key;
                    Serial.println("NIC so far: " + nicNumber);
                }
            } else if (key == '#' && nicNumber.length() > 0) {
                nicNumber = nicNumber.substring(0, nicNumber.length() - 1);
                Serial.println("Backspace - NIC now: " + nicNumber);
            } else if (key == 'A' && nicNumber.length() > 0) {
                Serial.println("Creating Firebase session for NIC: " + nicNumber);
                createFirebaseSession();
                if (sessionActive) {
                    currentState = MENU_STATE;
                }
            }
            break;

        case MENU_STATE:
            switch (key) {
                case '1':
                    currentState = HEART_RATE_STATE;
                    Serial.println("Switching to Heart Rate measurement");
                    break;
                case '2':
                    currentState = TEMPERATURE_STATE;
                    Serial.println("Switching to Temperature measurement");
                    break;
                case '3':
                    currentState = ECG_STATE;
                    ecgSessionActive = true;
                    Serial.println("Switching to ECG measurement - WebSocket streaming started");
                    break;
                case '4':
                    currentState = WEIGHT_STATE;
                    Serial.println("Switching to Weight measurement");
                    break;
                case '5':
                    currentState = HEIGHT_STATE;
                    Serial.println("Switching to Height measurement");
                    break;
                case '6':
                    currentState = BMI_STATE;    // Changed from BLOOD_PRESSURE_STATE
                    Serial.println("Calculating BMI");
                    break;
                case '*':
                    Serial.println("Ending session");
                    endFirebaseSession();
                    currentState = WELCOME_STATE;
                    break;
            }
            break;

        case ECG_STATE:
            if (key == '#') {
                ecgSessionActive = false;
                currentState = MENU_STATE;
                Serial.println("Stopping ECG measurement - returning to menu");
            } else if (key == '*') {
                ecgSessionActive = false;
                Serial.println("Ending session from ECG state");
                endFirebaseSession();
                currentState = WELCOME_STATE;
            }
            break;

        // This is where the default case goes - AFTER all the specific cases but BEFORE the closing brace
        default:
            if (key == '#') {
                currentState = MENU_STATE;
                Serial.println("Returning to menu");
            } else if (key == '*') {
                Serial.println("Ending session from measurement state");
                endFirebaseSession();
                currentState = WELCOME_STATE;
            }
            break;
            
    } // This closing brace ends the switch (currentState) statement
}

void sampleAndProcessECG() {
    // Check if electrodes are connected
    bool leadsOff = (digitalRead(LO_PLUS) == 1) || (digitalRead(LO_MINUS) == 1);

    int rawValue;
    if (leadsOff) {
        rawValue = -1; // Special value indicating leads off
    } else {
        // Read raw ADC value
        rawValue = analogRead(ECG_PIN);
        
        // Apply signal processing chain for better PQRST morphology
        rawValue = processECGSignal(rawValue);
    }

    // Add to LCD buffer
    ecgBuffer[bufferIndex] = rawValue;
    bufferIndex = (bufferIndex + 1) % ECG_BUFFER_SIZE;

    // Add to WebSocket batch
    wsBatch[wsBatchIndex] = rawValue;
    wsBatchIndex++;

    // Send batch when full
    if (wsBatchIndex >= WS_BATCH_SIZE) {
        sendECGBatch();
        wsBatchIndex = 0;
    }
}

int processECGSignal(int rawValue) {
    // Convert to voltage (0-3.3V)
    float voltage = rawValue * 3.3 / 4095.0;

    // Apply moving average for initial noise reduction
    float smoothed = movingAvg.filter(voltage);

    // Apply high-pass filter to remove baseline drift
    float highPassed = highPassFilter.filter(smoothed);

    // Apply low-pass filter to remove high-frequency noise
    float lowPassed = lowPassFilter.filter(highPassed);

    // Apply notch filter for power line noise
    float notchFiltered = notchFilter.filter(lowPassed);

    // Amplify signal for better visibility
    float amplified = notchFiltered * 1000.0; // Gain of 1000

    // Convert back to ADC units and constrain
    int processed = constrain(amplified + 2048, 0, 4095);

    return processed;
}

void sendECGBatch() {
    // Assess signal quality
    float avgQuality = 0;
    for (int i = 0; i < WS_BATCH_SIZE; i++) {
        if (wsBatch[i] != -1) {
            avgQuality += qualityAssessment.assessQuality(wsBatch[i], wsBatch[i]);
        }
    }
    avgQuality /= WS_BATCH_SIZE;

    // Create JSON message with enhanced data
    StaticJsonDocument<768> doc;
    doc["type"] = "ecg_data";
    doc["timestamp"] = millis();
    doc["sample_rate"] = SAMPLE_RATE;
    doc["quality"] = avgQuality;
    doc["nic"] = nicNumber; // Include patient NIC
    doc["session_id"] = documentId; // Include session ID

    JsonArray data = doc.createNestedArray("data");
    for (int i = 0; i < WS_BATCH_SIZE; i++) {
        data.add(wsBatch[i]);
    }

    doc["batch_size"] = WS_BATCH_SIZE;
    doc["adc_resolution"] = 4096;
    doc["voltage_range"] = 3.3;

    String message;
    serializeJson(doc, message);

    // Broadcast to all connected clients
    webSocket.broadcastTXT(message);

    // Store ECG data summary for Firebase (optional)
    ecgDataBuffer = "Quality:" + String(avgQuality) + "%";
    dataChanged = true;
}



void sendHeartbeat() {
    StaticJsonDocument<256> doc;
    doc["type"] = "heartbeat";
    doc["timestamp"] = millis();
    doc["clients"] = webSocket.connectedClients();
    doc["sample_rate"] = SAMPLE_RATE;
    doc["buffer_usage"] = (bufferIndex * 100) / ECG_BUFFER_SIZE;
    doc["session_active"] = sessionActive;
    doc["ecg_active"] = ecgSessionActive;
    doc["nic"] = nicNumber;

    String message;
    serializeJson(doc, message);
    webSocket.broadcastTXT(message);
}

void webSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
    switch(type) {
        case WStype_DISCONNECTED:
            Serial.printf("[%u] WebSocket Client Disconnected!\n", num);
            break;

        case WStype_CONNECTED: {
            IPAddress ip = webSocket.remoteIP(num);
            Serial.printf("[%u] WebSocket Client Connected from %d.%d.%d.%d\n", num, ip[0], ip[1], ip[2], ip[3]);

            // Send enhanced configuration
            StaticJsonDocument<512> doc;
            doc["type"] = "config";
            doc["sample_rate"] = SAMPLE_RATE;
            doc["batch_size"] = WS_BATCH_SIZE;
            doc["adc_resolution"] = 4096;
            doc["voltage_range"] = 3.3;
            doc["filters_enabled"] = true;
            doc["filter_chain"] = "MovingAvg->HighPass(0.5Hz)->LowPass(150Hz)->Notch(50Hz)";
            doc["session_active"] = sessionActive;
            doc["nic"] = nicNumber;

            JsonObject calibration = doc.createNestedObject("calibration");
            calibration["baseline"] = 2048;
            calibration["gain"] = 1000;
            calibration["offset"] = 0;

            String message;
            serializeJson(doc, message);
            webSocket.sendTXT(num, message);
            break;
        }

        case WStype_TEXT:
            Serial.printf("[%u] Received WebSocket message: %s\n", num, payload);
            handleWebSocketMessage(num, (char*)payload);
            break;

        default:
            break;
    }
}

void handleWebSocketMessage(uint8_t clientNum, String message) {
    StaticJsonDocument<512> doc;
    deserializeJson(doc, message);

    String type = doc["type"];

    if (type == "start_recording") {
        Serial.println("Starting enhanced ECG recording...");
        ecgSessionActive = true;
        filteredValue = 0;
        prevFilteredValue = 0;

    } else if (type == "stop_recording") {
        Serial.println("Stopping ECG recording...");
        ecgSessionActive = false;

    } else if (type == "calibrate") {
        Serial.println("Calibrating ECG sensor...");
        calibrateECGBaseline();

    } else if (type == "ping") {
        StaticJsonDocument<128> response;
        response["type"] = "pong";
        response["timestamp"] = millis();
        response["original_timestamp"] = doc["timestamp"];
        response["session_active"] = sessionActive;
        response["nic"] = nicNumber;

        String responseMsg;
        serializeJson(response, responseMsg);
        webSocket.sendTXT(clientNum, responseMsg);
    }
}

void calibrateECGBaseline() {
    Serial.println("Calibrating ECG baseline...");

    float baseline = 0;
    int samples = 0;
    unsigned long startTime = millis();

    while (millis() - startTime < 2000) {
        if (digitalRead(LO_PLUS) == 0 && digitalRead(LO_MINUS) == 0) {
            baseline += analogRead(ECG_PIN);
            samples++;
        }
        delay(1);
    }

    if (samples > 0) {
        baseline /= samples;
        Serial.println("Baseline calibrated to: " + String(baseline));

        StaticJsonDocument<256> doc;
        doc["type"] = "calibration_result";
        doc["baseline"] = baseline;
        doc["samples"] = samples;
        doc["timestamp"] = millis();
        doc["nic"] = nicNumber;

        String message;
        serializeJson(doc, message);
        webSocket.broadcastTXT(message);
    } else {
        Serial.println("Calibration failed - no valid samples");
    }
}

void readSensors() {
    switch (currentState) {
        case HEART_RATE_STATE:
            readHeartRateSensor();
            break;
        case TEMPERATURE_STATE:
            readTemperatureSensor();
            break;
        case WEIGHT_STATE:
            readWeightSensor();
            break;
        case HEIGHT_STATE:
            readHeightSensor();
            break;
        case BMI_STATE:
            calculateBMI();
            break;
        // ECG is handled separately in the main loop
    }
}

void readHeartRateSensor() {
    static unsigned long lastValidReading = 0;

    particleSensor.heartrateAndOxygenSaturation(&SPO2, &SPO2Valid, &heartRate, &heartRateValid);

    if (heartRateValid && SPO2Valid) {
        // Changed heart rate range from 50-120 to 60-100
        if (heartRate >= 60 && heartRate <= 100 && SPO2 >= 90) {
            if (lastValidHR > 0) {
                if (abs(heartRate - lastValidHR) > 25) {
                    Serial.println("Large change detected, filtering...");
                    return;
                }
                heartRate = (heartRate * 3 + lastValidHR * 2) / 5;
                SPO2 = (SPO2 * 3 + lastValidSPO2 * 2) / 5;
            }

            lastValidHR = heartRate;
            lastValidSPO2 = SPO2;
            validCount++;

            if (validCount >= 3) {
                dataChanged = true;
                lastValidReading = millis();
                Serial.printf("HR: %d BPM, SpO2: %d%%\n", (int)heartRate, (int)SPO2);
            }
        } else {
            Serial.println("Values out of range - check finger placement");
            validCount = 0;
        }
    } else {
        Serial.println("Invalid reading - ensure good contact");
        validCount = 0;
    }
}

void readTemperatureSensor() {
    static unsigned long lastValidReading = 0;
    static int validReadingCount = 0;

    Wire.beginTransmission(MAX30205_ADDRESS);
    Wire.write(0x00);
    if (Wire.endTransmission(false) == 0) {
        Wire.requestFrom(MAX30205_ADDRESS, 2);

        if (Wire.available() == 2) {
            int16_t temp = (Wire.read() << 8) | Wire.read();
            float newTemp = (temp * 0.00390625) + 2.0; // Calibration offset

            if (newTemp > 35.0 && newTemp < 42.0) {
                validReadingCount++;
                if (validReadingCount >= 3) {
                    temperature = newTemp;
                    dataChanged = true;
                    lastValidReading = millis();
                    Serial.printf("Valid Temperature: %.1f°C\n", temperature);
                }
            } else {
                if (validReadingCount > 0) validReadingCount--;
            }
        }
    }
}

void readWeightSensor() {
    static unsigned long lastValidReading = 0;
    static int validReadingCount = 0;

    if (scale.is_ready()) {
        float newWeight = scale.get_units(5); // Average of 5 readings

        if (newWeight > 10 && newWeight < 200) { // Reasonable weight range
            validReadingCount++;
            if (validReadingCount >= 3) {
                weight = newWeight;
                dataChanged = true;
                lastValidReading = millis();
                Serial.printf("Valid Weight: %.2f kg\n", weight);
            }
        } else {
            if (validReadingCount > 0) validReadingCount--;
        }
    }
}

void readHeightSensor() {
    static unsigned long lastValidReading = 0;
    static int validReadingCount = 0;

    VL53L0X_RangingMeasurementData_t measure;
    lox.rangingTest(&measure, false);

    if (measure.RangeStatus != 4) {
        int newHeight = 200 - (measure.RangeMilliMeter / 10); // Convert to height in cm

        static int sumHeight = 0;
        static int sampleCount = 0;

        if (newHeight > 100 && newHeight < 220) {
            sumHeight += newHeight;
            sampleCount++;
            if (sampleCount >= 3) {
                height = sumHeight / sampleCount;
                dataChanged = true;
                sampleCount = 0;
                sumHeight = 0;
                Serial.printf("Valid Height: %d cm\n", height);
            }
        } else {
            sampleCount = 0;
            sumHeight = 0;
        }
    }
}

void calculateBMI() {
    if (height > 0 && weight > 0) {
        float heightM = height / 100.0;  // Convert cm to meters
        bmi = weight / (heightM * heightM);
        dataChanged = true;
        Serial.printf("BMI calculated: %.1f\n", bmi);
    } else {
        bmi = 0.0;
        Serial.println("BMI calculation requires both height and weight measurements");
    }
}

void createFirebaseSession() {
    if (!Firebase.ready()) {
        Serial.println("Firebase not ready!");
        displayFirebaseError("Firebase not ready!");
        return;
    }

    int maxRetries = 3;
    int retryCount = 0;
    bool sessionCreated = false;

    while (retryCount < maxRetries && !sessionCreated) {
        documentId = generateFirebaseFunctionId();
        sessionStartTime = millis();

        // Create properly formatted Firestore document
        FirebaseJson json;

        // NIC field
        FirebaseJson nicField;
        nicField.set("stringValue", nicNumber);
        json.set("fields/nic", nicField);

        // Timestamp field
        FirebaseJson timestampField = createFirestoreTimestamp();
        json.set("fields/timestamp", timestampField);

        // Initialize all fields with default values
        FirebaseJson tempField;
        tempField.set("stringValue", "36");
        json.set("fields/temp", tempField);

        FirebaseJson heartrateField;
        heartrateField.set("stringValue", "75");
        json.set("fields/heartrate", heartrateField);

        FirebaseJson spo2Field;
        spo2Field.set("stringValue", "98%");
        json.set("fields/spo2", spo2Field);

        FirebaseJson heightField;
        heightField.set("stringValue", "170");
        json.set("fields/height", heightField);

        FirebaseJson weightField;
        weightField.set("stringValue", "70");
        json.set("fields/weight", weightField);

        FirebaseJson statusField;
        statusField.set("stringValue", "active");
        json.set("fields/status", statusField);

        FirebaseJson bmiField;
        bmiField.set("stringValue", "24");
        json.set("fields/bmi", bmiField);

        FirebaseJson bpField;
        bpField.set("stringValue", "120/80");
        json.set("fields/blood_pressure", bpField);

        // ECG field - will be updated when ECG measurements are taken
        FirebaseJson ecgField;
        ecgField.set("stringValue", "-");
        json.set("fields/ecg", ecgField);

        String documentPath = "records/" + documentId;

        Serial.println("Attempt " + String(retryCount + 1) + " - Creating document at path: " + documentPath);
        Serial.println("Document ID: " + documentId);

        if (Firebase.Firestore.createDocument(&fbdo, FIREBASE_PROJECT_ID, "", documentPath.c_str(), json.raw())) {
            sessionActive = true;
            sessionCreated = true;
            Serial.println("✓ Firebase session created successfully!");
            Serial.println("Session ID: " + documentId);
            Serial.println("NIC: " + nicNumber);
            Serial.print("WebSocket ECG URL: ws://");
            Serial.print(WiFi.localIP());
            Serial.println(":81");
        } else {
            retryCount++;
            Serial.println("✗ Attempt " + String(retryCount) + " failed: " + fbdo.errorReason());

            if (retryCount < maxRetries) {
                Serial.println("Retrying with new document ID...");
                delay(1000);
            }
        }
    }

    if (!sessionCreated) {
        Serial.println("✗ Failed to create Firebase session after " + String(maxRetries) + " attempts!");
        sessionActive = false;
        displayFirebaseError("Connection Failed!");
    }
}

void displayFirebaseError(String errorMsg) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_ncenB08_tr);
    u8g2.drawStr(5, 20, "Firebase Error!");
    u8g2.drawStr(5, 35, errorMsg.c_str());
    u8g2.drawStr(5, 50, "Check connection");
    u8g2.drawStr(5, 60, "Press 'A' to retry");
    u8g2.sendBuffer();
    delay(3000);
}

void updateFirebaseData() {
    if (!Firebase.ready() || !sessionActive) {
        Serial.println("Firebase not ready or session not active");
        return;
    }

    // Create properly formatted Firestore document for update
    FirebaseJson json;

    // NIC field
    FirebaseJson nicField;
    nicField.set("stringValue", nicNumber);
    json.set("fields/nic", nicField);

    // Temperature field
    FirebaseJson tempField;
    if (temperature > 0) {
        tempField.set("stringValue", String(temperature, 1));
    } else {
        tempField.set("stringValue", "");
    }
    json.set("fields/temp", tempField);

    // Heart Rate field
    FirebaseJson heartrateField;
    if (heartRate > 0) {
        heartrateField.set("stringValue", String(heartRate));
    } else {
        heartrateField.set("stringValue", "");
    }
    json.set("fields/heartrate", heartrateField);

    // SpO2 field
    FirebaseJson spo2Field;
    if (SPO2 > 0) {
        spo2Field.set("stringValue", String(SPO2) + "%");
    } else {
        spo2Field.set("stringValue", "");
    }
    json.set("fields/spo2", spo2Field);

    // Height field
    FirebaseJson heightField;
    if (height > 0) {
        heightField.set("stringValue", String(height));
    } else {
        heightField.set("stringValue", "");
    }
    json.set("fields/height", heightField);

    // Weight field
    FirebaseJson weightField;
    if (weight > 0) {
        weightField.set("stringValue", String(weight, 1));
    } else {
        weightField.set("stringValue", "");
    }
    json.set("fields/weight", weightField);

    // Timestamp field
    FirebaseJson timestampField = createFirestoreTimestamp();
    json.set("fields/timestamp", timestampField);

    // Status field
    FirebaseJson statusField;
    statusField.set("stringValue", "active");
    json.set("fields/status", statusField);

    // Calculate and add BMI
    FirebaseJson bmiField;
    if (height > 0 && weight > 0) {
        float heightM = height / 100.0;
        float bmi = weight / (heightM * heightM);
        bmiField.set("stringValue", String(bmi, 1));
        Serial.println("BMI calculated: " + String(bmi));
    } else {
        bmiField.set("stringValue", "");
    }
    json.set("fields/bmi", bmiField);

    // Blood Pressure field
    FirebaseJson bpField;
    bpField.set("stringValue", "");
    json.set("fields/blood_pressure", bpField);

    // ECG field - include ECG session status
    FirebaseJson ecgField;
    if (ecgSessionActive) {
        ecgField.set("stringValue", "Active: " + ecgDataBuffer);
    } else if (ecgDataBuffer.length() > 0) {
        ecgField.set("stringValue", "Completed: " + ecgDataBuffer);
    } else {
        ecgField.set("stringValue", "-");
    }
    json.set("fields/ecg", ecgField);

    String documentPath = "records/" + documentId;

    Serial.println("Updating Firebase document...");

    if (Firebase.Firestore.patchDocument(&fbdo, FIREBASE_PROJECT_ID, "", documentPath.c_str(), json.raw(), "")) {
        Serial.println("✓ Firebase data updated successfully");
    } else {
        Serial.println("✗ Failed to update Firebase data");
        Serial.println("Error: " + fbdo.errorReason());
    }
}

void endFirebaseSession() {
    if (!Firebase.ready() || !sessionActive) {
        Serial.println("No active session to end");
        return;
    }

    unsigned long sessionDuration = millis() - sessionStartTime;

    // Stop ECG session if active
    ecgSessionActive = false;

    // Create properly formatted Firestore document for session end
    FirebaseJson json;

    // Preserve all sensor data
    FirebaseJson nicField;
    nicField.set("stringValue", nicNumber);
    json.set("fields/nic", nicField);

    FirebaseJson tempField;
    if (temperature > 0) {
        tempField.set("stringValue", String(temperature, 1));
    } else {
        tempField.set("stringValue", "");
    }
    json.set("fields/temp", tempField);

    FirebaseJson heartrateField;
    if (heartRate > 0) {
        heartrateField.set("stringValue", String(heartRate));
    } else {
        heartrateField.set("stringValue", "");
    }
    json.set("fields/heartrate", heartrateField);

    FirebaseJson spo2Field;
    if (SPO2 > 0) {
        spo2Field.set("stringValue", String(SPO2) + "%");
    } else {
        spo2Field.set("stringValue", "");
    }
    json.set("fields/spo2", spo2Field);

    FirebaseJson heightField;
    if (height > 0) {
        heightField.set("stringValue", String(height));
    } else {
        heightField.set("stringValue", "");
    }
    json.set("fields/height", heightField);

    FirebaseJson weightField;
    if (weight > 0) {
        weightField.set("stringValue", String(weight, 1));
    } else {
        weightField.set("stringValue", "");
    }
    json.set("fields/weight", weightField);

    // Timestamp field
    FirebaseJson timestampField = createFirestoreTimestamp();
    json.set("fields/timestamp", timestampField);

    // Update status to completed
    FirebaseJson statusField;
    statusField.set("stringValue", "completed");
    json.set("fields/status", statusField);

    // Session Duration field
    FirebaseJson durationField;
    durationField.set("stringValue", String(sessionDuration / 1000));
    json.set("fields/sessionDuration", durationField);

    // Calculate and add final BMI
    FirebaseJson bmiField;
    if (height > 0 && weight > 0) {
        float heightM = height / 100.0;
        float bmi = weight / (heightM * heightM);
        bmiField.set("stringValue", String(bmi, 1));
        Serial.println("Final BMI: " + String(bmi));
    } else {
        bmiField.set("stringValue", "");
    }
    json.set("fields/bmi", bmiField);

    FirebaseJson bpField;
    bpField.set("stringValue", "");
    json.set("fields/blood_pressure", bpField);

    // Final ECG status
    FirebaseJson ecgField;
    if (ecgDataBuffer.length() > 0) {
        ecgField.set("stringValue", "Completed: " + ecgDataBuffer);
    } else {
        ecgField.set("stringValue", "Not measured");
    }
    json.set("fields/ecg", ecgField);

    String documentPath = "records/" + documentId;

    if (Firebase.Firestore.patchDocument(&fbdo, FIREBASE_PROJECT_ID, "", documentPath.c_str(), json.raw(), "")) {
        Serial.println("✓ Firebase session ended successfully");
        Serial.println("Session duration: " + String(sessionDuration/1000) + " seconds");
    } else {
        Serial.println("✗ Failed to end Firebase session");
        Serial.println("Error: " + fbdo.errorReason());
    }

    // Reset session variables
    sessionActive = false;
    nicNumber = "";
    documentId = "";
    sessionStartTime = 0;
    ecgSessionActive = false;
    ecgDataBuffer = "";

    // Reset all sensor values
    heartRate = 0;
    SPO2 = 0;
    temperature = 0.0;
    weight = 0.0;
    height = 0;
    bmi = 0.0;

    Serial.println("Session ended and variables reset");
}

void updateDisplay() {
    u8g2.clearBuffer();

    switch (currentState) {
        case WELCOME_STATE:
            displayWelcome();
            break;
        case NIC_INPUT_STATE:
            displayNICInput();
            break;
        case MENU_STATE:
            displayMenu();
            break;
        case HEART_RATE_STATE:
            displayHeartRate();
            break;
        case TEMPERATURE_STATE:
            displayTemperature();
            break;
        case WEIGHT_STATE:
            displayWeight();
            break;
        case HEIGHT_STATE:
            displayHeight();
            break;
        case BMI_STATE:
            displayBMI();
            break;
        case ECG_STATE:
            displayECG();
            break;
    }

    u8g2.sendBuffer();
}

void displayWelcome() {
    u8g2.setFont(u8g2_font_ncenB10_tr);
    u8g2.drawStr(5, 20, "HEALTH MONITOR");
    u8g2.setFont(u8g2_font_ncenB08_tr);
    u8g2.drawStr(5, 45, "Press 'A' to Start");

    // Show WiFi and WebSocket status
    if (WiFi.status() == WL_CONNECTED) {
        u8g2.drawStr(5, 55, "WiFi: Connected");
        String wsInfo = "WS:" + String(webSocket.connectedClients());
        u8g2.drawStr(5, 64, wsInfo.c_str());
    } else {
        u8g2.drawStr(5, 55, "WiFi: Disconnected");
    }
}

void displayNICInput() {
    u8g2.setFont(u8g2_font_ncenB10_tr);
    u8g2.drawStr(5, 20, "Enter NIC:");
    u8g2.setFont(u8g2_font_ncenB08_tr);

    // Show NIC with cursor
    String displayNIC = nicNumber + "_";
    u8g2.drawStr(5, 35, displayNIC.c_str());

    u8g2.drawStr(5, 50, "A - Confirm");
    u8g2.drawStr(5, 60, "# - Backspace");
}

void displayMenu() {
    u8g2.setFont(u8g2_font_ncenB08_tr);
    char line[30];
    snprintf(line, sizeof(line), "MENU - NIC:%.8s", nicNumber.c_str());
    u8g2.drawStr(0, 12, line);
    u8g2.drawStr(0, 22, "1-Heart Rate ");
    u8g2.drawStr(0, 32, " 2-Temperature  3-ECG ");
    u8g2.drawStr(0, 42, "4-Weight  5-Height");
    u8g2.drawStr(0, 52, "6-BMI Calculator");
    u8g2.drawStr(0, 62, "*End Session #-Back");
}

void displayHeartRate() {
    u8g2.setFont(u8g2_font_ncenB10_tr);
    u8g2.drawStr(5, 15, "HEART RATE");
    u8g2.setFont(u8g2_font_ncenB08_tr);
    if (heartRateValid && heartRate > 0) {
        char str[30];
        sprintf(str, "BPM: %d", heartRate);
        u8g2.drawStr(5, 30, str);
        sprintf(str, "SpO2: %d%%", SPO2);
        u8g2.drawStr(5, 42, str);
        u8g2.drawStr(5, 54, "Data Updated!");
    } else {
        u8g2.drawStr(5, 30, "Place finger on");
        u8g2.drawStr(5, 42, "sensor...");
    }
    u8g2.drawStr(5, 64, "# - Menu  * - End");
}

void displayTemperature() {
    u8g2.setFont(u8g2_font_ncenB10_tr);
    u8g2.drawStr(5, 15, "TEMPERATURE");
    u8g2.setFont(u8g2_font_ncenB08_tr);
    if (temperature > 0) {
        char str[30];
        sprintf(str, "Temp: %.1f C", temperature);
        u8g2.drawStr(5, 30, str);
        u8g2.drawStr(5, 42, "Data Updated!");
    } else {
        u8g2.drawStr(5, 30, "Place finger on");
        u8g2.drawStr(5, 42, "sensor...");
    }
    u8g2.drawStr(5, 64, "# - Menu  * - End");
}

void displayWeight() {
    u8g2.setFont(u8g2_font_ncenB10_tr);
    u8g2.drawStr(5, 15, "WEIGHT");
    u8g2.setFont(u8g2_font_ncenB08_tr);
    if (weight > 0) {
        char str[30];
        sprintf(str, "Weight: %.1f kg", weight);
        u8g2.drawStr(5, 30, str);
        u8g2.drawStr(5, 42, "Data Updated!");
    } else {
        u8g2.drawStr(5, 30, "Step on scale...");
    }
    u8g2.drawStr(5, 64, "# - Menu  * - End");
}

void displayHeight() {
    u8g2.setFont(u8g2_font_ncenB10_tr);
    u8g2.drawStr(5, 15, "HEIGHT");
    u8g2.setFont(u8g2_font_ncenB08_tr);
    if (height > 0) {
        char str[30];
        sprintf(str, "Height: %d cm", height);
        u8g2.drawStr(5, 30, str);
        u8g2.drawStr(5, 42, "Data Updated!");
    } else {
        u8g2.drawStr(5, 30, "Stand under");
        u8g2.drawStr(5, 42, "sensor...");
    }
    u8g2.drawStr(5, 64, "# - Menu  * - End");
}

void displayBMI() {
    u8g2.setFont(u8g2_font_ncenB10_tr);
    u8g2.drawStr(5, 15, "BMI CALCULATOR");
    u8g2.setFont(u8g2_font_ncenB08_tr);
    
    if (height > 0 && weight > 0) {
        char str[30];
        sprintf(str, "BMI: %.1f", bmi);
        u8g2.drawStr(5, 30, str);
        
        // Add BMI category
        String category = "";
        if (bmi < 18.5) {
            category = "Underweight";
        } else if (bmi < 25.0) {
            category = "Normal";
        } else if (bmi < 30.0) {
            category = "Overweight";
        } else {
            category = "Obese";
        }
        
        u8g2.drawStr(5, 42, category.c_str());
        u8g2.drawStr(5, 54, "Data Updated!");
    } else {
        u8g2.drawStr(5, 30, "Need Height &");
        u8g2.drawStr(5, 42, "Weight first");
        u8g2.drawStr(5, 54, "Measure 4 & 5");
    }
    u8g2.drawStr(5, 64, "# - Menu  * - End");
}

void displayECG() {
    u8g2.setFont(u8g2_font_ncenB10_tr);
    u8g2.drawStr(5, 15, "ECG MONITOR");
    u8g2.setFont(u8g2_font_ncenB08_tr);
    
    // Show connection status and sample rate
    String info = String(webSocket.connectedClients()) + "C " + String(SAMPLE_RATE) + "Hz";
    u8g2.drawStr(70, 15, info.c_str());

    // Check if leads are connected
    bool leadsOff = (digitalRead(LO_PLUS) == 1) || (digitalRead(LO_MINUS) == 1);
    if (leadsOff) {
        u8g2.drawStr(20, 35, "LEADS OFF!");
        u8g2.drawStr(15, 45, "Check Electrodes");
    } else {
        // Draw ECG waveform
        drawECGWaveform();
        
        // Show signal quality
        int quality = qualityAssessment.assessQuality(analogRead(ECG_PIN), filteredValue);
        String qualityStr = "Q:" + String(quality) + "%";
        u8g2.drawStr(5, 25, qualityStr.c_str());
        
        // Show WebSocket URL info
        u8g2.drawStr(5, 55, "Streaming to WS");
    }
    
    u8g2.drawStr(5, 64, "# - Menu  * - End");
}

void drawECGWaveform() {
    // Draw waveform area border
    u8g2.drawFrame(0, 28, 128, 25);
    
    // Draw baseline reference
    u8g2.drawLine(0, 40, 128, 40);
    
    // Draw ECG waveform
    int startIdx = bufferIndex;
    for (int x = 1; x < 126; x++) {
        int idx1 = (startIdx + x - 1) % ECG_BUFFER_SIZE;
        int idx2 = (startIdx + x) % ECG_BUFFER_SIZE;
        
        if (ecgBuffer[idx1] != -1 && ecgBuffer[idx2] != -1) {
            // Map ADC values to display height
            int y1 = map(ecgBuffer[idx1], 0, 4095, 52, 30);
            int y2 = map(ecgBuffer[idx2], 0, 4095, 52, 30);
            
            // Constrain to display area
            y1 = constrain(y1, 30, 52);
            y2 = constrain(y2, 30, 52);
            
            // Draw line
            u8g2.drawLine(x, y1, x + 1, y2);
        }
    }
}