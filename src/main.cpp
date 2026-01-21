// Voice Light Switch - Final Wake Word Version
// With microphone calibration and new 4-class model
// Classes: wake_word, lights_on, lights_off, noise

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <SparkFun_SCD4x_Arduino_Library.h>
#include <Preferences.h>

// Edge Impulse Arduino library - folder: voice-light-switch-wake-word_inferencing
#include <voice-light-switch-wake-word_inferencing.h>

// Load credentials
#include "secrets.h"

// Voice recognition settings
#define WAKE_WORD_CONFIDENCE 0.75        // Threshold for wake word
#define COMMAND_CONFIDENCE 0.80          // Threshold for commands
#define COMMAND_WINDOW_MS 3000           // 3 seconds to say command after wake word
#define VOICE_COOLDOWN_MS 1000           // 1 second cooldown after command

// Hardware pins
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define I2C_SDA 8
#define I2C_SCL 9
#define BUTTON_PIN 11
#define LED_PIN 10
#define MIC_PIN 4

// Calibration
#define CALIBRATION_SAMPLES 50

// MQTT Topics
const char* TOPIC_COMMAND = "homeassistant/switch/voice_light_switch/command";
const char* TOPIC_STATE = "homeassistant/switch/voice_light_switch/state";
const char* TOPIC_AVAILABILITY = "homeassistant/switch/voice_light_switch/availability";
const char* TOPIC_TEMP = "homeassistant/sensor/voice_light_switch/temperature/state";
const char* TOPIC_HUMIDITY = "homeassistant/sensor/voice_light_switch/humidity/state";
const char* TOPIC_CO2 = "homeassistant/sensor/voice_light_switch/co2/state";
const char* TOPIC_DISCOVERY_SWITCH = "homeassistant/switch/voice_light_switch/config";
const char* TOPIC_DISCOVERY_TEMP = "homeassistant/sensor/voice_light_switch_temp/config";
const char* TOPIC_DISCOVERY_HUMIDITY = "homeassistant/sensor/voice_light_switch_humidity/config";
const char* TOPIC_DISCOVERY_CO2 = "homeassistant/sensor/voice_light_switch_co2/config";

// Global objects
WiFiClient espClient;
PubSubClient mqttClient(espClient);
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
SCD4x scd41;
Preferences preferences;

// Edge Impulse buffer
static int16_t inference_buffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];

// State variables
int currentScreen = 0;
const int totalScreens = 4;
bool lightState = false;
float temperature = 0;
float humidity = 0;
uint16_t co2 = 0;
unsigned long lastSensorRead = 0;
unsigned long lastMqttPublish = 0;
unsigned long lastVoiceCommand = 0;
unsigned long buttonPressTime = 0;
bool buttonWasPressed = false;
bool wifiConnected = false;
bool mqttConnected = false;

// Calibration
int32_t noiseThreshold = 200;  // Default, will be calibrated
bool isCalibrated = false;
int32_t currentAudioLevel = 0;

// Wake word system
enum VoiceState {
  LISTENING_FOR_WAKE_WORD,
  LISTENING_FOR_COMMAND,
  COOLDOWN
};

VoiceState voiceState = LISTENING_FOR_WAKE_WORD;
unsigned long commandWindowStart = 0;

// Voice stats
char lastVoiceCommand_text[32] = "None";
char lastWakeWord_text[32] = "None";
float lastVoiceConfidence = 0.0;
unsigned long voiceCommandCount = 0;
unsigned long wakeWordCount = 0;

// Semaphores
SemaphoreHandle_t ledMutex;
SemaphoreHandle_t voiceStatsMutex;
SemaphoreHandle_t serialMutex;

// Task handle
TaskHandle_t voiceTaskHandle = NULL;

// Function declarations
void connectWiFi();
void connectMQTT();
void mqttCallback(char* topic, byte* payload, unsigned int length);
void publishDiscovery();
void publishState();
void publishSensors();
void setLight(bool state);
void handleButton();
void readSensors();
void updateDisplay();
void showMainScreen();
void showEnvironmentScreen();
void showSystemScreen();
void showVoiceScreen();
void calibrateMicrophone();
void saveCalibration();
void loadCalibration();

// Voice recognition
void voiceRecognitionTask(void * parameter);
bool microphone_inference_record();
int microphone_audio_signal_get_data(size_t offset, size_t length, float *out_ptr);
int32_t getAudioLevel();

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(LED_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT);
  pinMode(MIC_PIN, INPUT);
  digitalWrite(LED_PIN, LOW);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  Wire.begin(I2C_SDA, I2C_SCL);

  Serial.println("\n=================================");
  Serial.println("Voice Light Switch v2.0");
  Serial.println("Wake Word + Calibration");
  Serial.println("=================================\n");

  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("❌ OLED init failed!");
    while(1);
  }
  Serial.println("✓ OLED initialized");

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0,0);
  display.println("Voice Switch v2.0");
  display.println("Starting...");
  display.display();

  if (scd41.begin() == false) {
    Serial.println("❌ SCD41 init failed!");
    while(1);
  }
  Serial.println("✓ SCD41 initialized");
  scd41.startPeriodicMeasurement();

  Serial.println("Initializing voice recognition...");
  if (EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME != 1) {
    Serial.println("❌ Edge Impulse expects raw data!");
    while(1);
  }
  Serial.println("✓ Voice recognition initialized");

  // Load/calibrate microphone
  preferences.begin("voice-switch", false);
  loadCalibration();

  if (!isCalibrated) {
    Serial.println("\n⚙️ First boot - calibrating microphone...");
    display.clearDisplay();
    display.setCursor(0,0);
    display.println("CALIBRATING MIC");
    display.println("Please be quiet");
    display.println("for 5 seconds...");
    display.display();
    delay(1000);
    calibrateMicrophone();
  } else {
    Serial.print("✓ Using saved calibration: ");
    Serial.println(noiseThreshold);
  }

  connectWiFi();

  mqttClient.setBufferSize(1024);
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setKeepAlive(60);
  mqttClient.setSocketTimeout(30);

  connectMQTT();

  // Create mutexes
  ledMutex = xSemaphoreCreateMutex();
  voiceStatsMutex = xSemaphoreCreateMutex();
  serialMutex = xSemaphoreCreateMutex();
  
  // Create voice task on Core 0
  xTaskCreatePinnedToCore(
    voiceRecognitionTask,
    "VoiceRecognition",
    10240,  // Increased stack size for new model
    NULL,
    1,
    &voiceTaskHandle,
    0
  );

  Serial.println("\n✓ All systems ready!");
  Serial.println("✓ Wake word detection active");
  Serial.print("✓ Noise threshold: ");
  Serial.println(noiseThreshold);
  Serial.println("\nUsage:");
  Serial.println("1. Say wake word");
  Serial.println("2. LED blinks → ready!");
  Serial.println("3. Say command (3s window)");
  Serial.println("\nControls:");
  Serial.println("- 1 click: Change screen");
  Serial.println("- Long press: Toggle light");
  Serial.println("- 5x click: Recalibrate mic");
  Serial.println("- 10x click: Cut threshold\n");
}

void loop() {
  // WiFi/MQTT maintenance
  if (WiFi.status() != WL_CONNECTED) {
    wifiConnected = false;
    connectWiFi();
  } else {
    wifiConnected = true;
  }

  if (!mqttClient.connected()) {
    if (mqttConnected) {
      Serial.println("\n⚠️ MQTT disconnected!");
    }
    mqttConnected = false;
    connectMQTT();
  } else {
    mqttConnected = true;
    mqttClient.loop();
  }

  handleButton();
  readSensors();
  updateDisplay();

  if (millis() - lastMqttPublish > 30000) {
    if (mqttConnected) {
      publishSensors();
      lastMqttPublish = millis();
    }
  }

  delay(10);
}

// Voice recognition with wake word system
void voiceRecognitionTask(void * parameter) {
  if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
    Serial.println("🎤 Voice task started on Core 0");
    xSemaphoreGive(serialMutex);
  }
  
  while(true) {
    
    switch(voiceState) {
      
      case LISTENING_FOR_WAKE_WORD:
        {
          bool m = microphone_inference_record();
          if (!m) {
            vTaskDelay(100 / portTICK_PERIOD_MS);
            break;
          }

          // Check audio level
          int32_t sum = 0;
          for (uint32_t i = 0; i < EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE; i++) {
            sum += abs(inference_buffer[i]);
          }
          int32_t avg_level = sum / EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
          currentAudioLevel = avg_level;
          
          // Skip if too quiet
          if (avg_level < noiseThreshold) {
            vTaskDelay(100 / portTICK_PERIOD_MS);
            break;
          }

          // Run inference
          signal_t signal;
          signal.total_length = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
          signal.get_data = &microphone_audio_signal_get_data;

          ei_impulse_result_t result = {0};
          EI_IMPULSE_ERROR res = run_classifier(&signal, &result, false);

          if (res != EI_IMPULSE_OK) {
            vTaskDelay(100 / portTICK_PERIOD_MS);
            break;
          }

          // Find max confidence
          float max_confidence = 0.0;
          const char* max_label = "";
          
          for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
            if (result.classification[ix].value > max_confidence) {
              max_confidence = result.classification[ix].value;
              max_label = result.classification[ix].label;
            }
          }
          
          // Check for wake_word class (lowercase!)
          if (strcmp(max_label, "wake_word") == 0 && max_confidence > WAKE_WORD_CONFIDENCE) {
            
            if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
              Serial.print("\n🔔 WAKE WORD detected! (");
              Serial.print(max_confidence * 100, 1);
              Serial.println("%)");
              Serial.println("   Listening for command...");
              xSemaphoreGive(serialMutex);
            }
            
            // Visual feedback - quick blink
            bool prevState = lightState;
            digitalWrite(LED_PIN, HIGH);
            delay(150);
            digitalWrite(LED_PIN, prevState ? HIGH : LOW);
            
            // Update stats
            if (xSemaphoreTake(voiceStatsMutex, portMAX_DELAY) == pdTRUE) {
              strncpy(lastWakeWord_text, max_label, sizeof(lastWakeWord_text) - 1);
              wakeWordCount++;
              xSemaphoreGive(voiceStatsMutex);
            }
            
            voiceState = LISTENING_FOR_COMMAND;
            commandWindowStart = millis();
          }
        }
        break;
        
      case LISTENING_FOR_COMMAND:
        {
          // Check timeout
          if (millis() - commandWindowStart > COMMAND_WINDOW_MS) {
            if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
              Serial.println("⏱️ Command timeout - back to standby");
              xSemaphoreGive(serialMutex);
            }
            voiceState = LISTENING_FOR_WAKE_WORD;
            break;
          }
          
          bool m = microphone_inference_record();
          if (!m) {
            vTaskDelay(100 / portTICK_PERIOD_MS);
            break;
          }

          // Check audio level (lower threshold in command mode)
          int32_t sum = 0;
          for (uint32_t i = 0; i < EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE; i++) {
            sum += abs(inference_buffer[i]);
          }
          int32_t avg_level = sum / EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
          currentAudioLevel = avg_level;
          
          if (avg_level < noiseThreshold / 2) {
            vTaskDelay(100 / portTICK_PERIOD_MS);
            break;
          }

          // Run inference
          signal_t signal;
          signal.total_length = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
          signal.get_data = &microphone_audio_signal_get_data;

          ei_impulse_result_t result = {0};
          EI_IMPULSE_ERROR res = run_classifier(&signal, &result, false);

          if (res != EI_IMPULSE_OK) {
            vTaskDelay(100 / portTICK_PERIOD_MS);
            break;
          }

          // Find max confidence
          float max_confidence = 0.0;
          const char* max_label = "";
          
          for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
            if (result.classification[ix].value > max_confidence) {
              max_confidence = result.classification[ix].value;
              max_label = result.classification[ix].label;
            }
          }

          // Process command with HIGH confidence requirement
          if (max_confidence >= COMMAND_CONFIDENCE) {

            if (strcmp(max_label, "Lights_on") == 0) {
              if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
                Serial.print("✅ COMMAND: Lights_on (");
                Serial.print(max_confidence * 100, 1);
                Serial.println("%)");
                xSemaphoreGive(serialMutex);
              }
              
              setLight(true);
              
              if (xSemaphoreTake(voiceStatsMutex, portMAX_DELAY) == pdTRUE) {
                strncpy(lastVoiceCommand_text, "Lights_on", sizeof(lastVoiceCommand_text) - 1);
                lastVoiceConfidence = max_confidence;
                voiceCommandCount++;
                xSemaphoreGive(voiceStatsMutex);
              }
              
              voiceState = COOLDOWN;
              lastVoiceCommand = millis();
              
            } else if (strcmp(max_label, "Lights_off") == 0) {
              if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
                Serial.print("✅ COMMAND: Lights_off (");
                Serial.print(max_confidence * 100, 1);
                Serial.println("%)");
                xSemaphoreGive(serialMutex);
              }
              
              setLight(false);
              
              if (xSemaphoreTake(voiceStatsMutex, portMAX_DELAY) == pdTRUE) {
                strncpy(lastVoiceCommand_text, "Lights_off", sizeof(lastVoiceCommand_text) - 1);
                lastVoiceConfidence = max_confidence;
                voiceCommandCount++;
                xSemaphoreGive(voiceStatsMutex);
              }
              
              voiceState = COOLDOWN;
              lastVoiceCommand = millis();
            }
            // Ignore wake_word and Noice in command mode
          }
        }
        break;
        
      case COOLDOWN:
        if (millis() - lastVoiceCommand > VOICE_COOLDOWN_MS) {
          if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
            Serial.println("🎤 Ready - listening for wake word\n");
            xSemaphoreGive(serialMutex);
          }
          voiceState = LISTENING_FOR_WAKE_WORD;
        }
        vTaskDelay(100 / portTICK_PERIOD_MS);
        break;
    }
    
    vTaskDelay(50 / portTICK_PERIOD_MS);
  }
}

bool microphone_inference_record() {
  for (uint32_t i = 0; i < EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE; i++) {
    inference_buffer[i] = 0;
  }

  uint32_t sample_interval_us = (1000000 / EI_CLASSIFIER_FREQUENCY);
  uint32_t next_sample_time = micros();

  for (uint32_t i = 0; i < EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE; i++) {
    while (micros() < next_sample_time) {
      delayMicroseconds(10);
    }
    int16_t sample = analogRead(MIC_PIN);
    inference_buffer[i] = sample - 2048;
    next_sample_time += sample_interval_us;
  }

  return true;
}

int microphone_audio_signal_get_data(size_t offset, size_t length, float *out_ptr) {
  for (size_t i = 0; i < length; i++) {
    out_ptr[i] = (float)inference_buffer[offset + i];
  }
  return 0;
}

void calibrateMicrophone() {
  Serial.println("\n🎚️ Calibrating microphone...");
  Serial.println("Please be quiet for 5 seconds...");
  
  int32_t sum = 0;
  int32_t minLevel = 9999;
  int32_t maxLevel = 0;
  
  for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
    int32_t level = getAudioLevel();
    sum += level;
    if (level < minLevel) minLevel = level;
    if (level > maxLevel) maxLevel = level;
    
    if (i % 10 == 0) {
      Serial.print(".");
      display.clearDisplay();
      display.setCursor(0,0);
      display.println("CALIBRATING...");
      display.print("Progress: ");
      display.print((i * 100) / CALIBRATION_SAMPLES);
      display.println("%");
      display.print("Level: ");
      display.println(level);
      display.display();
    }
    delay(100);
  }
  
  // Use minimum + 1/3 of range
  noiseThreshold = minLevel + ((maxLevel - minLevel) / 3);
  
  // Safety check
  if (noiseThreshold > 1000) {
    Serial.println("⚠️ Threshold too high! Using fallback.");
    noiseThreshold = 200;
  }
  
  Serial.println("\n✓ Calibration complete!");
  Serial.print("Min: ");
  Serial.print(minLevel);
  Serial.print(" | Max: ");
  Serial.print(maxLevel);
  Serial.print(" | Threshold: ");
  Serial.println(noiseThreshold);
  
  isCalibrated = true;
  saveCalibration();
  
  display.clearDisplay();
  display.setCursor(0,0);
  display.println("CALIBRATED!");
  display.print("Threshold: ");
  display.println(noiseThreshold);
  display.println("\nReady!");
  display.display();
  delay(2000);
}

int32_t getAudioLevel() {
  int32_t sum = 0;
  for (int i = 0; i < 1000; i++) {
    int16_t sample = analogRead(MIC_PIN) - 2048;
    sum += abs(sample);
    delayMicroseconds(100);
  }
  return sum / 1000;
}

void saveCalibration() {
  preferences.putInt("noiseThresh", noiseThreshold);
  preferences.putBool("calibrated", true);
  Serial.println("✓ Calibration saved to flash");
}

void loadCalibration() {
  isCalibrated = preferences.getBool("calibrated", false);
  if (isCalibrated) {
    noiseThreshold = preferences.getInt("noiseThresh", 200);
  }
}

void setLight(bool state) {
  if (xSemaphoreTake(ledMutex, portMAX_DELAY) == pdTRUE) {
    lightState = state;
    digitalWrite(LED_PIN, state ? HIGH : LOW);
    xSemaphoreGive(ledMutex);
  }
  publishState();
}

// Button handler with multi-click support
int buttonClickCount = 0;
unsigned long lastButtonClick = 0;

void handleButton() {
  bool buttonPressed = digitalRead(BUTTON_PIN) == HIGH;

  if (buttonPressed && !buttonWasPressed) {
    buttonPressTime = millis();
    buttonWasPressed = true;
    
    if (millis() - lastButtonClick < 500) {
      buttonClickCount++;
      
      if (buttonClickCount >= 9) {
        // 10x click - cut threshold in half
        noiseThreshold = noiseThreshold / 2;
        Serial.print("\n🔧 Threshold adjusted: ");
        Serial.println(noiseThreshold);
        saveCalibration();
        buttonClickCount = 0;
        buttonWasPressed = false;
        
        display.clearDisplay();
        display.setCursor(0,0);
        display.println("THRESHOLD CUT");
        display.print("New: ");
        display.println(noiseThreshold);
        display.display();
        delay(1500);
        return;
        
      } else if (buttonClickCount >= 4) {
        // 5x click - recalibrate
        Serial.println("\n🎚️ Manual recalibration...");
        calibrateMicrophone();
        buttonClickCount = 0;
        buttonWasPressed = false;
        return;
      }
    } else {
      buttonClickCount = 0;
    }
    lastButtonClick = millis();
  }

  if (!buttonPressed && buttonWasPressed) {
    unsigned long duration = millis() - buttonPressTime;

    if (buttonClickCount < 4) {
      if (duration < 1000) {
        // Short press - change screen
        currentScreen = (currentScreen + 1) % totalScreens;
        Serial.print("📱 Screen: ");
        Serial.println(currentScreen + 1);
      } else {
        // Long press - toggle light
        setLight(!lightState);
        Serial.print("💡 Light: ");
        Serial.println(lightState ? "ON" : "OFF");
      }
    }

    buttonWasPressed = false;
    delay(100);
  }
}

void connectWiFi() {
  Serial.print("Connecting WiFi: ");
  Serial.println(WIFI_SSID);
  
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 20) {
    delay(500);
    Serial.print(".");
    attempts++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n✓ WiFi connected!");
    Serial.print("IP: ");
    Serial.println(WiFi.localIP());
    wifiConnected = true;
  } else {
    Serial.println("\n❌ WiFi failed!");
    wifiConnected = false;
  }
}

void connectMQTT() {
  if (!wifiConnected) return;

  int attempts = 0;
  while (!mqttClient.connected() && attempts < 3) {
    if (mqttClient.connect(DEVICE_ID, MQTT_USER, MQTT_PASSWORD,
                           TOPIC_AVAILABILITY, 0, true, "offline")) {
      mqttClient.publish(TOPIC_AVAILABILITY, "online", true);
      mqttClient.subscribe(TOPIC_COMMAND);
      publishDiscovery();
      publishState();
      mqttConnected = true;
      Serial.println("✓ MQTT connected");
    } else {
      attempts++;
      if (attempts < 3) delay(2000);
    }
  }
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String message;
  for (unsigned int i = 0; i < length; i++) {
    message += (char)payload[i];
  }

  if (strcmp(topic, TOPIC_COMMAND) == 0) {
    if (message == "ON") {
      setLight(true);
    } else if (message == "OFF") {
      setLight(false);
    }
  }
}

void publishDiscovery() {
  StaticJsonDocument<512> doc;
  char buffer[512];

  // Switch
  doc.clear();
  doc["name"] = "Light";
  doc["unique_id"] = "voice_light_switch_01";
  doc["command_topic"] = TOPIC_COMMAND;
  doc["state_topic"] = TOPIC_STATE;
  doc["availability_topic"] = TOPIC_AVAILABILITY;
  doc["payload_on"] = "ON";
  doc["payload_off"] = "OFF";
  doc["optimistic"] = false;
  doc["retain"] = true;

  JsonObject device = doc.createNestedObject("device");
  device["identifiers"][0] = DEVICE_ID;
  device["name"] = "Voice Light Switch";
  device["model"] = "ESP32-S3 Wake Word v2";
  device["manufacturer"] = "DIY";

  serializeJson(doc, buffer);
  mqttClient.publish(TOPIC_DISCOVERY_SWITCH, buffer, true);
  delay(100);

  // Temperature
  doc.clear();
  doc["name"] = "Temperature";
  doc["unique_id"] = "voice_light_switch_temp";
  doc["state_topic"] = TOPIC_TEMP;
  doc["availability_topic"] = TOPIC_AVAILABILITY;
  doc["unit_of_measurement"] = "°C";
  doc["device_class"] = "temperature";
  doc["state_class"] = "measurement";
  device = doc.createNestedObject("device");
  device["identifiers"][0] = DEVICE_ID;
  device["name"] = "Voice Light Switch";
  serializeJson(doc, buffer);
  mqttClient.publish(TOPIC_DISCOVERY_TEMP, buffer, true);
  delay(100);

  // Humidity
  doc.clear();
  doc["name"] = "Humidity";
  doc["unique_id"] = "voice_light_switch_humidity";
  doc["state_topic"] = TOPIC_HUMIDITY;
  doc["availability_topic"] = TOPIC_AVAILABILITY;
  doc["unit_of_measurement"] = "%";
  doc["device_class"] = "humidity";
  doc["state_class"] = "measurement";
  device = doc.createNestedObject("device");
  device["identifiers"][0] = DEVICE_ID;
  device["name"] = "Voice Light Switch";
  serializeJson(doc, buffer);
  mqttClient.publish(TOPIC_DISCOVERY_HUMIDITY, buffer, true);
  delay(100);

  // CO2
  doc.clear();
  doc["name"] = "CO2";
  doc["unique_id"] = "voice_light_switch_co2";
  doc["state_topic"] = TOPIC_CO2;
  doc["availability_topic"] = TOPIC_AVAILABILITY;
  doc["unit_of_measurement"] = "ppm";
  doc["device_class"] = "carbon_dioxide";
  doc["state_class"] = "measurement";
  device = doc.createNestedObject("device");
  device["identifiers"][0] = DEVICE_ID;
  device["name"] = "Voice Light Switch";
  serializeJson(doc, buffer);
  mqttClient.publish(TOPIC_DISCOVERY_CO2, buffer, true);
}

void publishState() {
  if (!mqttConnected) return;
  const char* state = lightState ? "ON" : "OFF";
  mqttClient.publish(TOPIC_STATE, state, true);
}

void publishSensors() {
  if (!mqttConnected) return;
  char buffer[16];
  dtostrf(temperature, 4, 1, buffer);
  mqttClient.publish(TOPIC_TEMP, buffer);
  dtostrf(humidity, 4, 1, buffer);
  mqttClient.publish(TOPIC_HUMIDITY, buffer);
  sprintf(buffer, "%d", co2);
  mqttClient.publish(TOPIC_CO2, buffer);
}

void readSensors() {
  if (millis() - lastSensorRead > 5000) {
    if (scd41.readMeasurement()) {
      temperature = scd41.getTemperature();
      humidity = scd41.getHumidity();
      co2 = scd41.getCO2();
    }
    lastSensorRead = millis();
  }
}

void updateDisplay() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  switch(currentScreen) {
    case 0: showMainScreen(); break;
    case 1: showEnvironmentScreen(); break;
    case 2: showSystemScreen(); break;
    case 3: showVoiceScreen(); break;
  }

  display.display();
}

void showMainScreen() {
  display.setCursor(0,0);
  display.setTextSize(2);
  display.print(lightState ? "LIGHT ON" : "LIGHT OFF");

  display.setTextSize(1);
  display.setCursor(0,20);
  display.println("----------------");

  display.print("WiFi:");
  if (wifiConnected) {
    int rssi = WiFi.RSSI();
    if (rssi > -50) display.print("####");
    else if (rssi > -60) display.print("### ");
    else if (rssi > -70) display.print("##  ");
    else display.print("#   ");
  } else {
    display.print("X");
  }

  display.print(" MQTT:");
  display.println(mqttConnected ? "OK" : "X");

  display.print("Voice: ");
  if (voiceState == LISTENING_FOR_WAKE_WORD) {
    display.println("Standby");
  } else if (voiceState == LISTENING_FOR_COMMAND) {
    display.println("LISTENING!");
  } else {
    display.println("Cooldown");
  }

  display.setCursor(0,56);
  display.print("1/4");
}

void showEnvironmentScreen() {
  display.setCursor(0,0);
  display.println("ENVIRONMENT");
  display.println("----------------");

  display.print("Temp:  ");
  display.print(temperature, 1);
  display.println(" C");

  display.print("Humid: ");
  display.print(humidity, 0);
  display.println(" %");

  display.print("CO2:   ");
  display.print(co2);
  if (co2 < 800) {
    display.println(" Good");
  } else if (co2 < 1000) {
    display.println(" OK");
  } else if (co2 < 1500) {
    display.println(" High");
  } else {
    display.println(" Bad!");
  }

  display.setCursor(0,56);
  display.print("2/4");
}

void showSystemScreen() {
  display.setCursor(0,0);
  display.println("SYSTEM INFO");
  display.println("----------------");

  unsigned long uptime = millis() / 1000;
  display.print("Uptime: ");
  display.print(uptime / 60);
  display.print("m ");
  display.print(uptime % 60);
  display.println("s");

  if (wifiConnected) {
    display.print("IP: ");
    display.println(WiFi.localIP());
    display.print("RSSI: ");
    display.print(WiFi.RSSI());
    display.println(" dBm");
  } else {
    display.println("WiFi: Off");
  }

  display.setCursor(0,56);
  display.print("3/4");
}

void showVoiceScreen() {
  display.setCursor(0,0);
  display.println("VOICE - WAKE WORD");
  display.println("----------------");

  display.print("Mode: ");
  if (voiceState == LISTENING_FOR_WAKE_WORD) {
    display.println("Standby");
  } else if (voiceState == LISTENING_FOR_COMMAND) {
    display.println("ACTIVE!");
  } else {
    display.println("Cooldown");
  }

  display.print("Threshold: ");
  display.println(noiseThreshold);

  display.print("Level: ");
  display.println(currentAudioLevel);

  if (xSemaphoreTake(voiceStatsMutex, 10 / portTICK_PERIOD_MS) == pdTRUE) {
    display.print("Wake: ");
    display.print(wakeWordCount);
    display.print(" Cmd: ");
    display.println(voiceCommandCount);
    xSemaphoreGive(voiceStatsMutex);
  }

  display.setCursor(0,56);
  display.print("5x=Cal 10x=Cut 4/4");
}