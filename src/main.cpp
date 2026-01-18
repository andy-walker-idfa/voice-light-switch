// Voice Light Switch - Dual Core Version
// Voice runs on Core 0, everything else on Core 1 (no interference!)

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <SparkFun_SCD4x_Arduino_Library.h>

// Edge Impulse library
#include <voice_light_switch_russian2_inferencing.h>

// Load credentials
#include "secrets.h"

// Voice recognition settings
#define VOICE_CONFIDENCE_THRESHOLD 0.75
#define VOICE_COOLDOWN_MS 2000

// Hardware pins
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define I2C_SDA 8
#define I2C_SCL 9
#define BUTTON_PIN 11
#define LED_PIN 10
#define MIC_PIN 4  // GPIO4 - clean ADC pin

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

// Edge Impulse buffer
static int16_t inference_buffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];

// State variables
int currentScreen = 0;
const int totalScreens = 4;  // Main, Environment, System, Voice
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

// Voice stats (accessed by both cores - use mutex for protection)
char lastVoiceCommand_text[32] = "None";
float lastVoiceConfidence = 0.0;
unsigned long voiceCommandCount = 0;

// Semaphore for LED control (prevents race condition)
SemaphoreHandle_t ledMutex;
SemaphoreHandle_t voiceStatsMutex;

// Task handle for voice recognition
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

// Voice recognition task (runs on Core 0)
void voiceRecognitionTask(void * parameter);
bool microphone_inference_record();
int microphone_audio_signal_get_data(size_t offset, size_t length, float *out_ptr);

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
  Serial.println("Voice Light Switch - Dual Core");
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

  connectWiFi();

  mqttClient.setBufferSize(1024);
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setKeepAlive(60);
  mqttClient.setSocketTimeout(30);

  connectMQTT();

  // Create mutexes for thread-safe access
  ledMutex = xSemaphoreCreateMutex();
  voiceStatsMutex = xSemaphoreCreateMutex();
  
  // Create voice recognition task on Core 0
  xTaskCreatePinnedToCore(
    voiceRecognitionTask,   // Task function
    "VoiceRecognition",     // Name
    8192,                   // Stack size
    NULL,                   // Parameters
    1,                      // Priority
    &voiceTaskHandle,       // Task handle
    0                       // Core 0
  );

  Serial.println("\n✓ All systems initialized!");
  Serial.println("✓ Voice recognition running on Core 0");
  Serial.println("✓ Main loop running on Core 1");
  Serial.println("\nControls:");
  Serial.println("- Voice: Say your commands! (always active)");
  Serial.println("- Short press: Change screen");
  Serial.println("- Long press (2s): Toggle light\n");
}

void loop() {
  // This runs on Core 1 (default core)
  
  // WiFi/MQTT maintenance
  if (WiFi.status() != WL_CONNECTED) {
    wifiConnected = false;
    connectWiFi();
  } else {
    wifiConnected = true;
  }

  if (!mqttClient.connected()) {
    if (mqttConnected) {
      Serial.println("\n⚠️ MQTT connection lost! Reconnecting...");
    }
    mqttConnected = false;
    connectMQTT();
  } else {
    mqttConnected = true;
    mqttClient.loop();
  }

  // Handle button - FAST and responsive!
  handleButton();
  
  // Update sensors and display
  readSensors();
  updateDisplay();

  // MQTT sensor publishing
  if (millis() - lastMqttPublish > 30000) {
    if (mqttConnected) {
      publishSensors();
      lastMqttPublish = millis();
    }
  }

  delay(10);  // Fast loop - button is always responsive!
}

// Voice recognition task - runs on Core 0
void voiceRecognitionTask(void * parameter) {
  Serial.println("Voice task started on Core 0");
  
  while(true) {
    // Check cooldown
    if (millis() - lastVoiceCommand > VOICE_COOLDOWN_MS) {
      
      // Record audio
      bool m = microphone_inference_record();
      if (!m) {
        vTaskDelay(100 / portTICK_PERIOD_MS);
        continue;
      }

      // Create signal
      signal_t signal;
      signal.total_length = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
      signal.get_data = &microphone_audio_signal_get_data;

      // Run inference
      ei_impulse_result_t result = {0};
      EI_IMPULSE_ERROR res = run_classifier(&signal, &result, false);

      if (res != EI_IMPULSE_OK) {
        vTaskDelay(100 / portTICK_PERIOD_MS);
        continue;
      }

      // Find max confidence
      float max_confidence = 0.0;
      int max_index = -1;

      for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
        if (result.classification[ix].value > max_confidence) {
          max_confidence = result.classification[ix].value;
          max_index = ix;
        }
      }

      // Process result
      if (max_confidence >= VOICE_CONFIDENCE_THRESHOLD) {
        const char* label = result.classification[max_index].label;

        Serial.print("🎤 Voice: ");
        Serial.print(label);
        Serial.print(" (");
        Serial.print(max_confidence * 100, 1);
        Serial.println("%)");

        // Update stats (thread-safe)
        if (xSemaphoreTake(voiceStatsMutex, portMAX_DELAY) == pdTRUE) {
          strncpy(lastVoiceCommand_text, label, sizeof(lastVoiceCommand_text) - 1);
          lastVoiceCommand_text[sizeof(lastVoiceCommand_text) - 1] = '\0';
          lastVoiceConfidence = max_confidence;
          voiceCommandCount++;
          xSemaphoreGive(voiceStatsMutex);
        }
        lastVoiceCommand = millis();

        // Act on command
        if (strcmp(label, "Lights_on") == 0) {
          setLight(true);
          Serial.println("💡 ON via voice");
        } else if (strcmp(label, "Lights_off") == 0) {
          setLight(false);
          Serial.println("💡 OFF via voice");
        }
        // Ignore "Noice" - no action needed
      }
    }
    
    // Small delay to prevent CPU hogging
    vTaskDelay(100 / portTICK_PERIOD_MS);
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

void setLight(bool state) {
  // Use mutex to prevent race condition between cores
  if (xSemaphoreTake(ledMutex, portMAX_DELAY) == pdTRUE) {
    lightState = state;
    digitalWrite(LED_PIN, state ? HIGH : LOW);
    xSemaphoreGive(ledMutex);
  }
  publishState();
}

void handleButton() {
  bool buttonPressed = digitalRead(BUTTON_PIN) == HIGH;

  if (buttonPressed && !buttonWasPressed) {
    buttonPressTime = millis();
    buttonWasPressed = true;
  }

  if (!buttonPressed && buttonWasPressed) {
    unsigned long duration = millis() - buttonPressTime;

    if (duration < 1000) {
      // SHORT PRESS - change screen
      currentScreen = (currentScreen + 1) % totalScreens;
      Serial.print("📱 Screen: ");
      Serial.println(currentScreen + 1);
    } else {
      // LONG PRESS - toggle light
      setLight(!lightState);
      Serial.print("💡 Light: ");
      Serial.println(lightState ? "ON" : "OFF");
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
  doc["state_on"] = "ON";
  doc["state_off"] = "OFF";
  doc["optimistic"] = false;
  doc["retain"] = true;

  JsonObject device = doc.createNestedObject("device");
  device["identifiers"][0] = DEVICE_ID;
  device["name"] = "Voice Light Switch";
  device["model"] = "ESP32-S3 Dual Core";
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
    case 0:
      showMainScreen();
      break;
    case 1:
      showEnvironmentScreen();
      break;
    case 2:
      showSystemScreen();
      break;
    case 3:
      showVoiceScreen();
      break;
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

  display.print("WiFi: ");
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

  display.println("Voice: Always ON");

  display.setCursor(0,56);
  display.print("Screen 1/4");
}

void showEnvironmentScreen() {
  display.setCursor(0,0);
  display.println("ENVIRONMENT");
  display.println("----------------");
  display.println();

  display.print("Temp:  ");
  display.print(temperature, 1);
  display.println(" C");

  display.print("Humid: ");
  display.print(humidity, 0);
  display.println(" %");

  display.print("CO2:   ");
  display.print(co2);
  display.print(" ppm");

  if (co2 < 400) {
    display.println();
  } else if (co2 < 800) {
    display.println(" Good");
  } else if (co2 < 1000) {
    display.println(" OK");
  } else if (co2 < 1500) {
    display.println(" High");
  } else {
    display.println(" Bad!");
  }

  display.setCursor(0,56);
  display.print("Screen 2/4");
}

void showSystemScreen() {
  display.setCursor(0,0);
  display.println("SYSTEM INFO");
  display.println("----------------");
  display.println();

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
  display.print("Screen 3/4");
}

void showVoiceScreen() {
  display.setCursor(0,0);
  display.println("VOICE STATUS");
  display.println("----------------");
  display.println();

  display.println("State: Active");
  display.println("Core: 0 (separate)");

  // Thread-safe access to voice stats
  if (xSemaphoreTake(voiceStatsMutex, 10 / portTICK_PERIOD_MS) == pdTRUE) {
    display.print("Last: ");
    display.println(lastVoiceCommand_text);

    display.print("Conf: ");
    display.print(lastVoiceConfidence * 100, 0);
    display.println("%");

    display.print("Total: ");
    display.print(voiceCommandCount);
    display.println(" cmds");
    
    xSemaphoreGive(voiceStatsMutex);
  } else {
    display.println("Updating...");
  }

  display.setCursor(0,56);
  display.print("Screen 4/4");
}