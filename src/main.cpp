// Voice Light Switch - WiFi + MQTT + HomeAssistant Integration
// Complete firmware with all hardware components

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <SparkFun_SCD4x_Arduino_Library.h>
#include "secrets.h"

const char* getMqttStateString(int state) {
  switch(state) {
    case -4: return "MQTT_CONNECTION_TIMEOUT";
    case -3: return "MQTT_CONNECTION_LOST";
    case -2: return "MQTT_CONNECT_FAILED";
    case -1: return "MQTT_DISCONNECTED";
    case 0: return "MQTT_CONNECTED";
    case 1: return "MQTT_CONNECT_BAD_PROTOCOL";
    case 2: return "MQTT_CONNECT_BAD_CLIENT_ID";
    case 3: return "MQTT_CONNECT_UNAVAILABLE";
    case 4: return "MQTT_CONNECT_BAD_CREDENTIALS";
    case 5: return "MQTT_CONNECT_UNAUTHORIZED";
    default: return "UNKNOWN";
  }
}

// ========================================
// CONFIGURATION - Now loaded from secrets.h
// ========================================
// All sensitive credentials are stored in include/secrets.h
// See include/secrets.h.template for the required format

// ========================================
// HARDWARE PIN DEFINITIONS
// ========================================

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define I2C_SDA 8
#define I2C_SCL 9

#define BUTTON_PIN 11
#define LED_PIN 10  // Will be relay in final version

// ========================================
// MQTT TOPICS
// ========================================

// Command topic (receive commands from HA)
const char* TOPIC_COMMAND = "homeassistant/switch/voice_light_switch/command";

// State topic (send current state to HA)
const char* TOPIC_STATE = "homeassistant/switch/voice_light_switch/state";

// Availability topic
const char* TOPIC_AVAILABILITY = "homeassistant/switch/voice_light_switch/availability";

// Sensor topics
const char* TOPIC_TEMP = "homeassistant/sensor/voice_light_switch/temperature/state";
const char* TOPIC_HUMIDITY = "homeassistant/sensor/voice_light_switch/humidity/state";
const char* TOPIC_CO2 = "homeassistant/sensor/voice_light_switch/co2/state";

// Auto-discovery topics
const char* TOPIC_DISCOVERY_SWITCH = "homeassistant/switch/voice_light_switch/config";
const char* TOPIC_DISCOVERY_TEMP = "homeassistant/sensor/voice_light_switch_temp/config";
const char* TOPIC_DISCOVERY_HUMIDITY = "homeassistant/sensor/voice_light_switch_humidity/config";
const char* TOPIC_DISCOVERY_CO2 = "homeassistant/sensor/voice_light_switch_co2/config";

// ========================================
// GLOBAL OBJECTS
// ========================================

WiFiClient espClient;
PubSubClient mqttClient(espClient);
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
SCD4x scd41;

// ========================================
// STATE VARIABLES
// ========================================

int currentScreen = 0;
const int totalScreens = 3;
bool lightState = false;

float temperature = 0;
float humidity = 0;
uint16_t co2 = 0;

unsigned long lastSensorRead = 0;
unsigned long lastMqttPublish = 0;
unsigned long buttonPressTime = 0;
bool buttonWasPressed = false;

bool wifiConnected = false;
bool mqttConnected = false;

// ========================================
// FUNCTION DECLARATIONS
// ========================================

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

// ========================================
// SETUP
// ========================================

void setup() {
  Serial.begin(115200);
  delay(1000);
  
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT);
  digitalWrite(LED_PIN, LOW);
  
  Wire.begin(I2C_SDA, I2C_SCL);
  
  Serial.println("\n=================================");
  Serial.println("Voice Light Switch");
  Serial.println("WiFi + MQTT + HomeAssistant");
  Serial.println("=================================\n");
  
  // Initialize OLED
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
  
  // Initialize SCD41
  if (scd41.begin() == false) {
    Serial.println("❌ SCD41 init failed!");
    while(1);
  }
  Serial.println("✓ SCD41 initialized");
  scd41.startPeriodicMeasurement();
  
  // Connect to WiFi
  connectWiFi();
  
  // Setup MQTT with larger buffer for discovery messages
  Serial.println("Setting up MQTT client...");
  mqttClient.setBufferSize(1024);  // Increase from default 256 to 1024 bytes
  Serial.print("MQTT buffer size set to: ");
  Serial.println(mqttClient.getBufferSize());
  
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setKeepAlive(60);
  mqttClient.setSocketTimeout(30);
  
  // Connect to MQTT
  connectMQTT();
  
  Serial.println("\n✓ All systems initialized!");
  Serial.println("\nControls:");
  Serial.println("- Short press: Change screen");
  Serial.println("- Long press (2s): Toggle light");
  Serial.println("- MQTT commands from HomeAssistant\n");
}

// ========================================
// MAIN LOOP
// ========================================

void loop() {
  // Check WiFi
  if (WiFi.status() != WL_CONNECTED) {
    wifiConnected = false;
    Serial.println("⚠️ WiFi disconnected! Reconnecting...");
    connectWiFi();
  } else {
    wifiConnected = true;
  }
  
  // Check MQTT with detailed logging
  if (!mqttClient.connected()) {
    mqttConnected = false;
    Serial.print("⚠️ MQTT disconnected! State: ");
    Serial.println(mqttClient.state());
    connectMQTT();
  } else {
    mqttConnected = true;
    mqttClient.loop();
  }
  
  // Handle hardware
  handleButton();
  readSensors();
  updateDisplay();
  
  // Publish sensor data every 30 seconds
  if (millis() - lastMqttPublish > 30000) {
    if (mqttConnected) {
      Serial.println("Publishing sensors...");
      publishSensors();
      lastMqttPublish = millis();
    } else {
      Serial.println("⚠️ Skipping sensor publish - MQTT not connected");
    }
  }
  
  delay(50);
}

// ========================================
// WIFI CONNECTION
// ========================================

void connectWiFi() {
  Serial.print("Connecting to WiFi: ");
  Serial.println(WIFI_SSID);
  
  display.clearDisplay();
  display.setCursor(0,0);
  display.println("Connecting WiFi...");
  display.println(WIFI_SSID);
  display.display();
  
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
    Serial.print("IP Address: ");
    Serial.println(WiFi.localIP());
    Serial.print("RSSI: ");
    Serial.println(WiFi.RSSI());
    
    wifiConnected = true;
  } else {
    Serial.println("\n❌ WiFi connection failed!");
    wifiConnected = false;
  }
}

// ========================================
// MQTT CONNECTION
// ========================================

void connectMQTT() {
  if (!wifiConnected) {
    Serial.println("Cannot connect MQTT - WiFi not connected");
    return;
  }
  
  Serial.print("Connecting to MQTT broker: ");
  Serial.println(MQTT_BROKER);
  
  display.clearDisplay();
  display.setCursor(0,0);
  display.println("Connecting MQTT...");
  display.display();
  
  int attempts = 0;
  while (!mqttClient.connected() && attempts < 3) {
    Serial.print("Attempting MQTT connection (attempt ");
    Serial.print(attempts + 1);
    Serial.print("/3)...");
    
    if (mqttClient.connect(DEVICE_ID, MQTT_USER, MQTT_PASSWORD, 
                           TOPIC_AVAILABILITY, 0, true, "offline")) {
      Serial.println(" connected!");
      
      // Publish availability
      bool availResult = mqttClient.publish(TOPIC_AVAILABILITY, "online", true);
      Serial.print("Availability published: ");
      Serial.println(availResult ? "SUCCESS" : "FAILED");
      
      // Subscribe to command topic
      bool subResult = mqttClient.subscribe(TOPIC_COMMAND);
      Serial.print("Subscribed to ");
      Serial.print(TOPIC_COMMAND);
      Serial.print(": ");
      Serial.println(subResult ? "SUCCESS" : "FAILED");
      
      // Publish discovery messages
      Serial.println("\n=== Publishing Discovery Messages ===");
      publishDiscovery();
      Serial.println("=== Discovery Complete ===\n");
      
      // Publish initial state
      publishState();
      
      mqttConnected = true;
      
    } else {
      Serial.print(" failed!");
      Serial.print(" rc=");
      Serial.print(mqttClient.state());
      
      // Decode the error
      switch(mqttClient.state()) {
        case -4:
          Serial.println(" (MQTT_CONNECTION_TIMEOUT - Server didn't respond)");
          break;
        case -3:
          Serial.println(" (MQTT_CONNECTION_LOST - Network connection broken)");
          break;
        case -2:
          Serial.println(" (MQTT_CONNECT_FAILED - Network connection failed)");
          break;
        case -1:
          Serial.println(" (MQTT_DISCONNECTED - Client not connected)");
          break;
        case 1:
          Serial.println(" (MQTT_CONNECT_BAD_PROTOCOL - Protocol version mismatch)");
          break;
        case 2:
          Serial.println(" (MQTT_CONNECT_BAD_CLIENT_ID - Client ID rejected)");
          break;
        case 3:
          Serial.println(" (MQTT_CONNECT_UNAVAILABLE - Service unavailable)");
          break;
        case 4:
          Serial.println(" (MQTT_CONNECT_BAD_CREDENTIALS - Wrong username/password)");
          break;
        case 5:
          Serial.println(" (MQTT_CONNECT_UNAUTHORIZED - Not authorized)");
          break;
        default:
          Serial.println(" (UNKNOWN ERROR)");
      }
      
      attempts++;
      if (attempts < 3) {
        Serial.println("Retrying in 2 seconds...");
        delay(2000);
      }
    }
  }
  
  if (!mqttClient.connected()) {
    Serial.println("❌ MQTT connection failed after 3 attempts");
    mqttConnected = false;
  }
}

// ========================================
// MQTT CALLBACK (Receive commands)
// ========================================

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  Serial.print("MQTT message received on topic: ");
  Serial.println(topic);
  
  // Convert payload to string
  String message;
  for (unsigned int i = 0; i < length; i++) {
    message += (char)payload[i];
  }
  
  Serial.print("Message: ");
  Serial.println(message);
  
  // Handle switch command
  if (strcmp(topic, TOPIC_COMMAND) == 0) {
    if (message == "ON") {
      setLight(true);
      Serial.println("💡 Light turned ON via MQTT");
    } else if (message == "OFF") {
      setLight(false);
      Serial.println("💡 Light turned OFF via MQTT");
    }
  }
}

// ========================================
// MQTT AUTO-DISCOVERY
// ========================================

void publishDiscovery() {
  Serial.println("Publishing HomeAssistant discovery messages...");
  Serial.print("Current buffer size: ");
  Serial.println(mqttClient.getBufferSize());
  Serial.println();
  
  StaticJsonDocument<512> doc;
  char buffer[512];
  
  // Switch discovery
  doc.clear();
  doc["name"] = "Light";  // Simple and clear!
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
  device["model"] = "ESP32-S3 Custom";
  device["manufacturer"] = "DIY";
  
  size_t len = serializeJson(doc, buffer);
  
  Serial.print("Switch config message size: ");
  Serial.print(len);
  Serial.println(" bytes");
  Serial.print("Publishing to: ");
  Serial.println(TOPIC_DISCOVERY_SWITCH);
  
  bool result = mqttClient.publish(TOPIC_DISCOVERY_SWITCH, buffer, true);
  Serial.print("Result: ");
  Serial.println(result ? "✓ SUCCESS" : "❌ FAILED");
  Serial.println();
  
  delay(100);
  
  // Temperature sensor discovery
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
  
  len = serializeJson(doc, buffer);
  
  Serial.print("Temperature config message size: ");
  Serial.print(len);
  Serial.println(" bytes");
  
  result = mqttClient.publish(TOPIC_DISCOVERY_TEMP, buffer, true);
  Serial.print("Result: ");
  Serial.println(result ? "✓ SUCCESS" : "❌ FAILED");
  Serial.println();
  
  delay(100);
  
  // Humidity sensor discovery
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
  
  len = serializeJson(doc, buffer);
  
  Serial.print("Humidity config message size: ");
  Serial.print(len);
  Serial.println(" bytes");
  
  result = mqttClient.publish(TOPIC_DISCOVERY_HUMIDITY, buffer, true);
  Serial.print("Result: ");
  Serial.println(result ? "✓ SUCCESS" : "❌ FAILED");
  Serial.println();
  
  delay(100);
  
  // CO2 sensor discovery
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
  
  len = serializeJson(doc, buffer);
  
  Serial.print("CO2 config message size: ");
  Serial.print(len);
  Serial.println(" bytes");
  
  result = mqttClient.publish(TOPIC_DISCOVERY_CO2, buffer, true);
  Serial.print("Result: ");
  Serial.println(result ? "✓ SUCCESS" : "❌ FAILED");
  Serial.println();
  
  Serial.println("✓ All discovery messages sent!");
}

// ========================================
// PUBLISH STATE
// ========================================

void publishState() {
  if (!mqttConnected) return;
  
  const char* state = lightState ? "ON" : "OFF";
  mqttClient.publish(TOPIC_STATE, state, true);
  
  Serial.print("Published state: ");
  Serial.println(state);
}

// ========================================
// PUBLISH SENSORS
// ========================================

void publishSensors() {
  if (!mqttConnected) return;
  
  char buffer[16];
  
  // Temperature
  dtostrf(temperature, 4, 1, buffer);
  mqttClient.publish(TOPIC_TEMP, buffer);
  
  // Humidity
  dtostrf(humidity, 4, 1, buffer);
  mqttClient.publish(TOPIC_HUMIDITY, buffer);
  
  // CO2
  sprintf(buffer, "%d", co2);
  mqttClient.publish(TOPIC_CO2, buffer);
  
  Serial.println("📊 Sensors published to MQTT");
}

// ========================================
// LIGHT CONTROL
// ========================================

void setLight(bool state) {
  lightState = state;
  digitalWrite(LED_PIN, state ? HIGH : LOW);
  publishState();
}

// ========================================
// BUTTON HANDLING
// ========================================

void handleButton() {
  bool buttonPressed = digitalRead(BUTTON_PIN) == HIGH;
  
  if (buttonPressed && !buttonWasPressed) {
    buttonPressTime = millis();
    buttonWasPressed = true;
  }
  
  if (!buttonPressed && buttonWasPressed) {
    unsigned long duration = millis() - buttonPressTime;
    
    if (duration < 1000) {
      // SHORT PRESS - next screen
      currentScreen = (currentScreen + 1) % totalScreens;
      Serial.print("📱 Screen changed to: ");
      Serial.println(currentScreen + 1);
    } else {
      // LONG PRESS - toggle light
      setLight(!lightState);
      Serial.print("💡 Light toggled: ");
      Serial.println(lightState ? "ON" : "OFF");
    }
    
    buttonWasPressed = false;
    delay(200);
  }
}

// ========================================
// SENSOR READING
// ========================================

void readSensors() {
  if (millis() - lastSensorRead > 5000) {
    if (scd41.readMeasurement()) {
      temperature = scd41.getTemperature();
      humidity = scd41.getHumidity();
      co2 = scd41.getCO2();
      
      Serial.print("📊 Sensors: CO2=");
      Serial.print(co2);
      Serial.print("ppm, Temp=");
      Serial.print(temperature, 1);
      Serial.print("°C, Humidity=");
      Serial.print(humidity, 1);
      Serial.println("%");
    }
    lastSensorRead = millis();
  }
}

// ========================================
// DISPLAY UPDATE
// ========================================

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
  
  // WiFi status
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
  
  // MQTT status
  display.print(" MQTT:");
  display.println(mqttConnected ? "OK" : "X");
  
  display.println("Voice: Ready");
  
  display.setCursor(0,56);
  display.print("Screen 1/3");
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
  
  // CO2 quality indicator
  if (co2 < 400) {
    display.println(); // Just newline, unusual value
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
  display.print("Screen 2/3");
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
    display.println("WiFi: Disconnected");
  }
  
  display.setCursor(0,56);
  display.print("Screen 3/3");
}