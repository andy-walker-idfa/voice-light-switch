# Voice Light Switch

ESP32-S3 based voice-controlled light switch with MQTT integration for Home Assistant.

## Features

- 🎤 Voice control (Russian language support)
- 💡 Manual control via button
- 📊 Environmental monitoring (CO2, Temperature, Humidity)
- 🏠 Home Assistant integration via MQTT
- 📱 OLED display with multiple screens
- 🌐 WiFi connectivity

## Hardware Components

- **MCU**: ESP32-S3 DevKitC-1
- **Display**: SSD1306 OLED (128x64)
- **Sensor**: SparkFun SCD41 (CO2, Temperature, Humidity)
- **Button**: GPIO11 (screen change / light toggle)
- **LED/Relay**: GPIO10

### Pin Configuration

- I2C SDA: GPIO8
- I2C SCL: GPIO9
- Button: GPIO11
- LED/Relay: GPIO10

## Setup Instructions

### 1. Clone the Repository

```bash
git clone git@github.com:andy-walker-idfa/voice-light-switch.git
cd voice-light-switch
```

### 2. Configure Secrets

**IMPORTANT**: Create your secrets file before building:

```bash
cp include/secrets.h.template include/secrets.h
```

Edit `include/secrets.h` with your credentials:

```cpp
#define WIFI_SSID "your_wifi_ssid"
#define WIFI_PASSWORD "your_wifi_password"
#define MQTT_BROKER "192.168.x.x"
#define MQTT_PORT 1883
#define MQTT_USER "your_mqtt_username"
#define MQTT_PASSWORD "your_mqtt_password"
```

**⚠️ NEVER commit `secrets.h` to Git! It's automatically excluded via `.gitignore`**

### 3. Install PlatformIO

Install PlatformIO IDE or CLI:
- **VS Code**: Install PlatformIO IDE extension
- **CLI**: `pip install platformio`

### 4. Build and Upload

```bash
# Build the project
pio run

# Upload to device
pio run --target upload

# Monitor serial output
pio device monitor
```

## MQTT Topics

### Switch Control
- **Command**: `homeassistant/switch/voice_light_switch/command`
- **State**: `homeassistant/switch/voice_light_switch/state`
- **Availability**: `homeassistant/switch/voice_light_switch/availability`

### Sensors
- **Temperature**: `homeassistant/sensor/voice_light_switch/temperature/state`
- **Humidity**: `homeassistant/sensor/voice_light_switch/humidity/state`
- **CO2**: `homeassistant/sensor/voice_light_switch/co2/state`

## Home Assistant Auto-Discovery

The device automatically publishes MQTT discovery messages for Home Assistant. No manual configuration needed!

## Usage

### Button Controls

- **Short press** (< 1 second): Change display screen
- **Long press** (≥ 1 second): Toggle light on/off

### Display Screens

1. **Main Screen**: Light status, WiFi/MQTT connection, voice status
2. **Environment Screen**: CO2, temperature, humidity readings
3. **System Screen**: Uptime, IP address, WiFi signal strength

## Development

### Project Structure

```
voice-light-switch/
├── src/
│   └── main.cpp              # Main firmware code
├── include/
│   ├── secrets.h.template    # Template for credentials
│   └── secrets.h             # Your credentials (git-ignored)
├── lib/
│   └── voice_light_switch_russian2_inferencing/  # Edge Impulse ML model
├── platformio.ini            # PlatformIO configuration
└── README.md                 # This file
```

### Dependencies

All dependencies are managed via PlatformIO:
- Adafruit SSD1306
- Adafruit GFX Library
- SparkFun SCD4x Arduino Library
- PubSubClient (MQTT)
- ArduinoJson
- WiFiManager

## Security Notes

- ✅ Secrets are stored in `include/secrets.h` (excluded from Git)
- ✅ Template file provided for easy setup
- ✅ No credentials in source code
- ⚠️ Always verify `.gitignore` before committing
- ⚠️ Never share your `secrets.h` file

## License

This project is open source. Feel free to modify and distribute.

## Contributing

Pull requests are welcome! Please ensure:
1. No secrets in committed code
2. Code follows existing style
3. Test on hardware before submitting

## Troubleshooting

### WiFi Connection Issues
- Verify SSID and password in `secrets.h`
- Check WiFi signal strength
- Ensure 2.4GHz WiFi (ESP32 doesn't support 5GHz)

### MQTT Connection Issues
- Verify broker IP and credentials
- Check firewall rules
- Ensure MQTT broker is running
- Check serial monitor for error codes

### Sensor Issues
- Verify I2C connections (SDA: GPIO8, SCL: GPIO9)
- Check sensor power supply
- Run I2C scanner if sensor not detected

## Serial Monitor Output

Connect at 115200 baud to see:
- WiFi connection status
- MQTT connection and messages
- Sensor readings
- Button presses and screen changes
- Home Assistant discovery status
