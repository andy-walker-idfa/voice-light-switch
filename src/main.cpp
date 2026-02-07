// Voice Sample Recorder for Edge Impulse Training
// Records multiple samples using INMP441 I2S microphone
// OLED display interface + Web download

#include <Arduino.h>
#include <SPIFFS.h>
#include <FS.h>
#include <driver/i2s.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// Edge Impulse library
#include <voice-light-switch-wake-word_inferencing.h>

// ============== DISPLAY CONFIGURATION ==============
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define SCREEN_ADDRESS 0x3C
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ============== I2S CONFIGURATION ==============
#define I2S_WS   5    // Word Select (LRCLK)
#define I2S_SCK  6    // Serial Clock (BCLK)
#define I2S_SD   7    // Serial Data (DOUT from mic)
#define I2S_PORT I2S_NUM_0
#define LED_PIN  10   // LED for recording indicator
#define BUTTON_PIN 11 // Button for recording/mode

// File naming
#define MAX_SAMPLES 100
static int sampleCounter = 0;
static int noiseCounter = 0;

// Recording modes: 0=VOICE, 1=NOISE
static int recordingMode = 0;

// Calibration data
static int32_t dcOffset = 0;
static bool calibrated = false;


// WiFi IP for display
static String ipAddress = "Not connected";

// I2S configuration for INMP441
void i2s_init() {
  const i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = EI_CLASSIFIER_FREQUENCY,  // 16000 Hz from model
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,  // INMP441 outputs 24-bit in 32-bit frame
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,   // INMP441 L/R pin to GND = left channel
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = 256,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };

  const i2s_pin_config_t pin_config = {
    .bck_io_num = I2S_SCK,
    .ws_io_num = I2S_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,  // Not used (RX only)
    .data_in_num = I2S_SD
  };

  esp_err_t err = i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  if (err != ESP_OK) {
    Serial.printf("❌ I2S driver install failed: %d\n", err);
    return;
  }

  err = i2s_set_pin(I2S_PORT, &pin_config);
  if (err != ESP_OK) {
    Serial.printf("❌ I2S set pin failed: %d\n", err);
    return;
  }

  Serial.println("✅ I2S initialized for INMP441");
}

// ============== DISPLAY FUNCTIONS ==============
void displayInit() {
  Wire.begin(8, 9);  // SDA=8, SCL=9 for ESP32-S3
  if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    Serial.println("❌ SSD1306 allocation failed");
    return;
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.display();
  Serial.println("✅ Display initialized");
}

void displayMessage(const char* line1, const char* line2 = "", const char* line3 = "", const char* line4 = "") {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(line1);
  if (strlen(line2) > 0) { display.setCursor(0, 16); display.println(line2); }
  if (strlen(line3) > 0) { display.setCursor(0, 32); display.println(line3); }
  if (strlen(line4) > 0) { display.setCursor(0, 48); display.println(line4); }
  display.display();
}

void displayBigMessage(const char* line1, const char* line2 = "") {
  display.clearDisplay();
  display.setTextSize(2);
  display.setCursor(0, 10);
  display.println(line1);
  if (strlen(line2) > 0) {
    display.setCursor(0, 35);
    display.println(line2);
  }
  display.display();
}

void displayMainScreen(const char* ipAddress) {
  display.clearDisplay();
  display.setTextSize(1);

  // Mode indicator (large)
  display.setTextSize(2);
  display.setCursor(0, 0);
  display.println(recordingMode == 0 ? "VOICE" : "NOISE");

  // Sample counts
  display.setTextSize(1);
  display.setCursor(70, 0);
  display.printf("V:%d", sampleCounter);
  display.setCursor(70, 10);
  display.printf("N:%d", noiseCounter);

  // Instructions
  display.setCursor(0, 24);
  display.println("SHORT press: Record");
  display.setCursor(0, 34);
  display.println("LONG press: Mode");

  // IP address
  display.setCursor(0, 50);
  display.print("IP:");
  display.println(ipAddress);

  display.display();
}

void displayCountdown(int seconds, const char* mode) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(mode);

  display.setTextSize(4);
  display.setCursor(50, 20);
  display.print(seconds);

  display.display();
}

void displayRecording(const char* mode) {
  display.clearDisplay();
  display.setTextSize(2);
  display.setCursor(10, 5);
  display.println("RECORDING");
  display.setTextSize(1);
  display.setCursor(0, 35);
  display.println(mode);
  display.setCursor(0, 50);
  display.println("Speak now!");
  display.display();
}

void displaySaved(const char* filename, int total) {
  display.clearDisplay();
  display.setTextSize(2);
  display.setCursor(20, 5);
  display.println("SAVED!");
  display.setTextSize(1);
  display.setCursor(0, 35);
  display.println(filename);
  display.setCursor(0, 50);
  display.printf("Total: %d samples", total);
  display.display();
}

// ============== CALIBRATION ==============
void calibrateMicrophone() {
  Serial.println("\n🔧 MICROPHONE CALIBRATION");
  displayMessage("CALIBRATING", "Be quiet...", "", "2 seconds");

  int32_t i2s_buffer[256];
  size_t bytes_read = 0;
  int64_t sum = 0;
  int samples = 0;

  unsigned long startTime = millis();
  while (millis() - startTime < 2000) {
    esp_err_t result = i2s_read(I2S_PORT, i2s_buffer, sizeof(i2s_buffer), &bytes_read, portMAX_DELAY);
    if (result == ESP_OK && bytes_read > 0) {
      int count = bytes_read / sizeof(int32_t);
      for (int i = 0; i < count; i++) {
        sum += i2s_buffer[i];
        samples++;
      }
    }
  }

  if (samples > 0) {
    dcOffset = sum / samples;
    calibrated = true;
    Serial.printf("   ✅ DC Offset: %ld\n", dcOffset);
    displayMessage("CALIBRATED", "", "DC offset set");
    delay(500);
  } else {
    Serial.println("   ❌ Calibration failed!");
    displayMessage("CALIBRATION", "FAILED!", "No samples");
    delay(1000);
  }
}
// ====================================================

// Buffer for recording - 2 seconds at 16kHz
#define RECORD_SECONDS 2
#define RECORD_SAMPLES (EI_CLASSIFIER_FREQUENCY * RECORD_SECONDS)  // 32000 samples
static int16_t inference_buffer[RECORD_SAMPLES];

// Forward declaration
void recordProductionAudio();

// WAV header
struct WAVHeader {
  char riff[4] = {'R', 'I', 'F', 'F'};
  uint32_t fileSize;
  char wave[4] = {'W', 'A', 'V', 'E'};
  char fmt[4] = {'f', 'm', 't', ' '};
  uint32_t fmtSize = 16;
  uint16_t audioFormat = 1;
  uint16_t numChannels = 1;
  uint32_t sampleRate;
  uint32_t byteRate;
  uint16_t blockAlign = 2;
  uint16_t bitsPerSample = 16;
  char data[4] = {'d', 'a', 't', 'a'};
  uint32_t dataSize;
};

// Web server for managing samples
#include <WiFi.h>
#include <WebServer.h>
#include "secrets.h"

WebServer server(80);

// Count existing samples on SPIFFS (returns voice count, sets noiseCounter too)
int countExistingSamples() {
  int voiceCount = 0;
  int noiseCount = 0;
  File root = SPIFFS.open("/");
  File file = root.openNextFile();
  while (file) {
    String name = file.name();
    // file.name() may or may not include leading slash depending on ESP32 core version
    if (name.startsWith("/")) name = name.substring(1);
    if (name.startsWith("sample_") && name.endsWith(".wav")) {
      int num = name.substring(7, name.length() - 4).toInt();
      if (num >= voiceCount) voiceCount = num + 1;
    }
    if (name.startsWith("noise_") && name.endsWith(".wav")) {
      int num = name.substring(6, name.length() - 4).toInt();
      if (num >= noiseCount) noiseCount = num + 1;
    }
    file = root.openNextFile();
  }
  noiseCounter = noiseCount;  // Set global noise counter
  return voiceCount;
}

// Get list of all sample files (voice and noise)
String getFileListJSON() {
  String json = "[";
  bool first = true;
  File root = SPIFFS.open("/");
  File file = root.openNextFile();
  while (file) {
    String name = file.name();
    // file.name() may or may not include leading slash depending on ESP32 core version
    if (name.startsWith("/")) name = name.substring(1);
    // Include both sample_ and noise_ files
    bool isSample = name.startsWith("sample_") && name.endsWith(".wav");
    bool isNoise = name.startsWith("noise_") && name.endsWith(".wav");
    if (isSample || isNoise) {
      if (!first) json += ",";
      String type = isSample ? "voice" : "noise";
      json += "{\"name\":\"/" + name + "\",\"size\":" + String(file.size()) + ",\"type\":\"" + type + "\"}";
      first = false;
    }
    file = root.openNextFile();
  }
  json += "]";
  return json;
}

void startWebServer() {
  // Connect to WiFi
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\n✅ WiFi connected!");
  Serial.print("IP: ");
  Serial.println(WiFi.localIP());
  ipAddress = WiFi.localIP().toString();

  // Initialize sample counter from existing files
  sampleCounter = countExistingSamples();
  Serial.printf("Found %d existing samples\n", sampleCounter);

  // API: Get file list as JSON
  server.on("/api/files", HTTP_GET, []() {
    server.send(200, "application/json", getFileListJSON());
  });

  // API: Delete all files (voice and noise)
  server.on("/api/delete-all", HTTP_POST, []() {
    File root = SPIFFS.open("/");
    File file = root.openNextFile();
    int deleted = 0;
    while (file) {
      String name = file.name();
      file = root.openNextFile();  // Move to next before deleting
      // file.name() may or may not include leading slash
      String checkName = name;
      if (checkName.startsWith("/")) checkName = checkName.substring(1);
      bool isSample = checkName.startsWith("sample_") && checkName.endsWith(".wav");
      bool isNoise = checkName.startsWith("noise_") && checkName.endsWith(".wav");
      if (isSample || isNoise) {
        // SPIFFS.remove needs the path with leading slash
        String pathToDelete = name.startsWith("/") ? name : "/" + name;
        SPIFFS.remove(pathToDelete);
        deleted++;
      }
    }
    sampleCounter = 0;
    noiseCounter = 0;
    server.send(200, "application/json", "{\"deleted\":" + String(deleted) + "}");
    Serial.printf("🗑️ Deleted %d files\n", deleted);
  });

  // Download individual file
  server.on("/download", HTTP_GET, []() {
    if (!server.hasArg("file")) {
      server.send(400, "text/plain", "Missing file parameter");
      return;
    }
    String filename = server.arg("file");
    if (!filename.startsWith("/")) filename = "/" + filename;

    File file = SPIFFS.open(filename, FILE_READ);
    if (!file) {
      server.send(404, "text/plain", "File not found");
      return;
    }

    String downloadName = filename.substring(1);  // Remove leading /
    server.sendHeader("Content-Disposition", "attachment; filename=" + downloadName);
    server.streamFile(file, "audio/wav");
    file.close();
    Serial.println("📥 Downloaded: " + filename);
  });

  // Root route - Full management interface
  server.on("/", HTTP_GET, []() {
    size_t totalBytes = SPIFFS.totalBytes();
    size_t usedBytes = SPIFFS.usedBytes();

    String html = "<!DOCTYPE html><html><head>";
    html += "<title>Voice Sample Recorder</title>";
    html += "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">";
    html += "<script src=\"https://cdnjs.cloudflare.com/ajax/libs/jszip/3.10.1/jszip.min.js\"></script>";
    html += "<style>";
    html += "body{font-family:Arial,sans-serif;padding:20px;max-width:800px;margin:0 auto}";
    html += "h1{color:#333}.info{background:#e8f5e9;padding:15px;border-radius:8px;margin:15px 0}";
    html += ".storage{background:#fff3e0;padding:15px;border-radius:8px;margin:15px 0}";
    html += ".actions{margin:20px 0}";
    html += "button{padding:12px 24px;font-size:16px;cursor:pointer;margin:5px;border:none;border-radius:5px}";
    html += ".btn-download{background:#4CAF50;color:white}";
    html += ".btn-delete{background:#f44336;color:white}";
    html += ".btn-refresh{background:#2196F3;color:white}";
    html += ".file-list{margin:20px 0}";
    html += ".file-item{display:flex;justify-content:space-between;align-items:center;padding:10px;border-bottom:1px solid #ddd}";
    html += ".file-item:hover{background:#f5f5f5}";
    html += ".file-name{font-family:monospace}.file-size{color:#666;font-size:14px}";
    html += ".download-link{color:#1976D2;text-decoration:none}";
    html += ".download-link:hover{text-decoration:underline}";
    html += "#status{padding:10px;margin:10px 0;border-radius:5px;display:none}";
    html += ".status-success{background:#c8e6c9;color:#2e7d32}";
    html += ".status-error{background:#ffcdd2;color:#c62828}";
    html += ".status-info{background:#bbdefb;color:#1565c0}";
    html += "#progress{margin:10px 0}";
    html += "</style></head><body>";
    html += "<h1>Voice Sample Recorder</h1>";
    html += "<div class=\"info\">";
    html += "<strong>Microphone:</strong> INMP441 I2S Digital<br>";
    html += "<strong>Sample Rate:</strong> " + String(EI_CLASSIFIER_FREQUENCY) + " Hz<br>";
    html += "<strong>Duration:</strong> " + String(RECORD_SECONDS) + " seconds per sample<br>";
    html += "<strong>Press the button on GPIO11 to record a new sample</strong>";
    html += "</div>";
    html += "<div class=\"storage\">";
    html += "<strong>Storage:</strong> " + String(usedBytes/1024) + " KB used / " + String(totalBytes/1024) + " KB total";
    html += " (" + String((totalBytes-usedBytes)/1024) + " KB free)";
    html += "</div>";
    html += "<div class=\"actions\">";
    html += "<button class=\"btn-refresh\" onclick=\"loadFiles()\">Refresh</button>";
    html += "<button class=\"btn-download\" onclick=\"downloadAll()\">Download All (ZIP)</button>";
    html += "<button class=\"btn-delete\" onclick=\"deleteAll()\">Delete All</button>";
    html += "</div>";
    html += "<div id=\"status\"></div>";
    html += "<div id=\"progress\"></div>";
    html += "<h2>Recorded Samples (<span id=\"file-count\">0</span>)</h2>";
    html += "<div id=\"file-list\" class=\"file-list\">Loading...</div>";
    html += "<script>";
    html += "function showStatus(m,t){var s=document.getElementById('status');s.textContent=m;s.className='status-'+t;s.style.display='block';if(t!='info')setTimeout(function(){s.style.display='none'},5000)}";
    html += "async function loadFiles(){try{var r=await fetch('/api/files');var f=await r.json();var c=document.getElementById('file-list');var n=document.getElementById('file-count');n.textContent=f.length;if(f.length==0){c.innerHTML='<p style=\"color:#666\">No samples recorded yet. Press the button to record!</p>';return}f.sort(function(a,b){return a.name.localeCompare(b.name)});var h='';for(var i=0;i<f.length;i++){var badge=f[i].type=='noise'?'<span style=\"background:#ff9800;color:white;padding:2px 6px;border-radius:3px;font-size:12px;margin-right:8px\">NOISE</span>':'<span style=\"background:#4caf50;color:white;padding:2px 6px;border-radius:3px;font-size:12px;margin-right:8px\">VOICE</span>';h+='<div class=\"file-item\"><span>'+badge+'<span class=\"file-name\">'+f[i].name+'</span> <span class=\"file-size\">('+((f[i].size/1024).toFixed(1))+' KB)</span></span><a href=\"/download?file='+encodeURIComponent(f[i].name)+'\" class=\"download-link\">Download</a></div>'}c.innerHTML=h}catch(e){showStatus('Failed to load: '+e.message,'error')}}";
    html += "async function downloadAll(){try{showStatus('Fetching file list...','info');var r=await fetch('/api/files');var f=await r.json();if(f.length==0){showStatus('No files to download','error');return}var z=new JSZip();var p=document.getElementById('progress');for(var i=0;i<f.length;i++){showStatus('Downloading '+(i+1)+'/'+f.length+': '+f[i].name,'info');p.innerHTML='<progress value=\"'+i+'\" max=\"'+f.length+'\"></progress>';var fr=await fetch('/download?file='+encodeURIComponent(f[i].name));var b=await fr.blob();z.file(f[i].name.replace('/',''),b)}showStatus('Creating ZIP...','info');var zb=await z.generateAsync({type:'blob'});var u=URL.createObjectURL(zb);var a=document.createElement('a');a.href=u;a.download='voice_samples_'+new Date().toISOString().slice(0,10)+'.zip';a.click();URL.revokeObjectURL(u);p.innerHTML='';showStatus('Downloaded '+f.length+' files as ZIP','success')}catch(e){showStatus('Download failed: '+e.message,'error');document.getElementById('progress').innerHTML=''}}";
    html += "async function deleteAll(){if(!confirm('Delete ALL recorded samples?'))return;try{showStatus('Deleting...','info');var r=await fetch('/api/delete-all',{method:'POST'});var j=await r.json();showStatus('Deleted '+j.deleted+' files','success');loadFiles()}catch(e){showStatus('Delete failed: '+e.message,'error')}}";
    html += "loadFiles();setInterval(loadFiles,5000);";
    html += "</script></body></html>";
    server.send(200, "text/html", html);
  });

  server.begin();
  Serial.println("✅ Web server started!");
}

void setup() {
  Serial.begin(115200);
  delay(2000);

  Serial.println("\n\n*** BOOT START ***");
  Serial.flush();

  pinMode(BUTTON_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  // Initialize display first
  displayInit();
  displayMessage("BOOTING...", "", "Voice Recorder", "v2.0");

  Serial.println("Initializing I2S...");
  Serial.flush();

  // ============== CHANGED: Initialize I2S instead of ADC ==============
  i2s_init();  // Initialize INMP441 I2S microphone
  // =====================================================================

  Serial.println("\n==========================================");
  Serial.println("PRODUCTION AUDIO TEST - INMP441 I2S MIC");
  Serial.println("Records EXACTLY like inference will hear it");
  Serial.println("==========================================\n");

  // Initialize SPIFFS
  if (!SPIFFS.begin(true)) {
    Serial.println("❌ SPIFFS failed!");
    while(1);
  }

  Serial.println("✅ SPIFFS initialized");

  Serial.println("\n📊 Edge Impulse Model Settings:");
  Serial.printf("  Sample Rate: %d Hz\n", EI_CLASSIFIER_FREQUENCY);
  Serial.printf("  Frame Size: %d samples\n", EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE);
  Serial.printf("  Window: %.2f seconds\n",
                (float)EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE / EI_CLASSIFIER_FREQUENCY);

  // ============== NEW: Show I2S pin configuration ==============
  Serial.println("\n🎙️ INMP441 I2S Microphone:");
  Serial.printf("  WS (LRCLK): GPIO %d\n", I2S_WS);
  Serial.printf("  SCK (BCLK): GPIO %d\n", I2S_SCK);
  Serial.printf("  SD (DATA):  GPIO %d\n", I2S_SD);
  // ==============================================================

  // Run microphone calibration
  calibrateMicrophone();

  // Start web server
  startWebServer();

  Serial.println("\n🎤 READY TO RECORD!");
  Serial.println("   SHORT press: Record sample");
  Serial.println("   LONG press (>1s): Toggle VOICE/NOISE mode\n");
}

void loop() {
  // Handle web requests
  server.handleClient();

  // Update main display
  static unsigned long lastDisplayUpdate = 0;
  if (millis() - lastDisplayUpdate > 1000) {
    displayMainScreen(ipAddress.c_str());
    lastDisplayUpdate = millis();
  }

  // Button handling with short/long press detection
  static bool lastButtonState = LOW;
  static unsigned long buttonPressTime = 0;
  static bool buttonHandled = false;
  bool buttonState = digitalRead(BUTTON_PIN);

  // Button pressed
  if (buttonState == HIGH && lastButtonState == LOW) {
    buttonPressTime = millis();
    buttonHandled = false;
  }

  // Button held - check for long press (mode toggle)
  if (buttonState == HIGH && !buttonHandled && (millis() - buttonPressTime > 1000)) {
    // Long press: toggle mode
    recordingMode = 1 - recordingMode;  // Toggle between 0 and 1
    Serial.printf("Mode changed to: %s\n", recordingMode == 0 ? "VOICE" : "NOISE");
    displayBigMessage(recordingMode == 0 ? "VOICE" : "NOISE", "MODE");
    delay(800);
    buttonHandled = true;
  }

  // Button released
  if (buttonState == LOW && lastButtonState == HIGH) {
    if (!buttonHandled && (millis() - buttonPressTime > 50) && (millis() - buttonPressTime < 1000)) {
      // Short press: record
      Serial.println(">>> SHORT PRESS - RECORD <<<");
      recordProductionAudio();
      lastDisplayUpdate = 0;  // Force display update
    }
  }

  lastButtonState = buttonState;
  delay(10);
}

void recordProductionAudio() {
  const char* modeStr = (recordingMode == 0) ? "VOICE" : "NOISE";
  Serial.printf("\n======== %s RECORDING ========\n", modeStr);

  // Same countdown for both modes - display based
  displayCountdown(2, modeStr);
  delay(1000);
  displayCountdown(1, modeStr);
  delay(1000);

  // Recording screen
  displayRecording(modeStr);
  digitalWrite(LED_PIN, HIGH);  // LED ON = recording
  Serial.println("🎤 RECORDING...");

  unsigned long startTime = millis();

  // ============== CHANGED: I2S recording instead of ADC ==============
  // Read audio data from INMP441 via I2S
  // INMP441 outputs 24-bit audio in 32-bit frames, left-justified

  int32_t i2s_buffer[256];  // Temporary buffer for I2S reads
  size_t bytes_read = 0;
  uint32_t samples_recorded = 0;

  while (samples_recorded < RECORD_SAMPLES) {
    // Calculate how many samples we still need
    uint32_t samples_needed = RECORD_SAMPLES - samples_recorded;
    uint32_t samples_to_read = (samples_needed > 256) ? 256 : samples_needed;

    // Read from I2S
    esp_err_t result = i2s_read(I2S_PORT, i2s_buffer, samples_to_read * sizeof(int32_t), &bytes_read, portMAX_DELAY);

    if (result == ESP_OK && bytes_read > 0) {
      uint32_t samples_got = bytes_read / sizeof(int32_t);

      for (uint32_t i = 0; i < samples_got && samples_recorded < RECORD_SAMPLES; i++) {
        // INMP441: 24-bit data is in upper 24 bits of 32-bit word
        // Apply DC offset correction, then shift to 16-bit
        int32_t corrected = i2s_buffer[i] - dcOffset;
        inference_buffer[samples_recorded] = (int16_t)(corrected >> 14);
        samples_recorded++;
      }
    }
  }
  // ===================================================================

  unsigned long recordTime = millis() - startTime;
  digitalWrite(LED_PIN, LOW);  // LED OFF = recording done

  Serial.println("\n✅ RECORDING STOPPED!");
  Serial.printf("   Duration: %lu ms\n", recordTime);
  Serial.printf("   Samples recorded: %lu / %d\n", samples_recorded, RECORD_SAMPLES);

  // Verify we got actual data
  int32_t sum = 0;
  for (int i = 0; i < 1000; i++) {
    sum += abs(inference_buffer[i]);
  }
  Serial.printf("   Audio level (first 1000 samples): %ld\n", sum / 1000);

  if (samples_recorded < RECORD_SAMPLES) {
    Serial.println("❌ Recording incomplete! Not saving.");
    displayMessage("ERROR", "Recording", "incomplete!");
    delay(1500);
    return;
  }

  // Save to WAV file with sequential naming
  Serial.println("\n💾 Saving to SPIFFS...");
  displayMessage("SAVING...", "", "Please wait");

  // Check available space first
  size_t totalBytes = SPIFFS.totalBytes();
  size_t usedBytes = SPIFFS.usedBytes();
  size_t freeBytes = totalBytes - usedBytes;
  size_t requiredBytes = sizeof(WAVHeader) + (RECORD_SAMPLES * 2) + 4096; // +4KB buffer

  Serial.printf("   SPIFFS: %d used / %d total (%d free)\n", usedBytes, totalBytes, freeBytes);

  if (freeBytes < requiredBytes) {
    Serial.printf("❌ Not enough space! Need %d, have %d\n", requiredBytes, freeBytes);
    displayMessage("STORAGE FULL", "Delete samples", "via web interface");
    delay(2000);
    return;
  }

  // Check sample limits based on mode
  if (recordingMode == 0 && sampleCounter >= MAX_SAMPLES) {
    Serial.printf("❌ Maximum voice samples (%d) reached!\n", MAX_SAMPLES);
    displayMessage("MAX SAMPLES", "Delete via web", "interface");
    delay(2000);
    return;
  }
  if (recordingMode == 1 && noiseCounter >= MAX_SAMPLES) {
    Serial.printf("❌ Maximum noise samples (%d) reached!\n", MAX_SAMPLES);
    displayMessage("MAX SAMPLES", "Delete via web", "interface");
    delay(2000);
    return;
  }

  // Generate filename with zero-padded number
  char filename[32];
  if (recordingMode == 0) {
    snprintf(filename, sizeof(filename), "/sample_%03d.wav", sampleCounter);
  } else {
    snprintf(filename, sizeof(filename), "/noise_%03d.wav", noiseCounter);
  }

  WAVHeader header;
  header.sampleRate = EI_CLASSIFIER_FREQUENCY;
  header.byteRate = EI_CLASSIFIER_FREQUENCY * 2;
  header.dataSize = RECORD_SAMPLES * 2;  // 2 bytes per sample
  header.fileSize = sizeof(WAVHeader) + header.dataSize - 8;

  File file = SPIFFS.open(filename, FILE_WRITE);
  if (!file) {
    Serial.println("❌ Failed to create file!");
    return;
  }

  // Write header
  size_t headerWritten = file.write((uint8_t*)&header, sizeof(WAVHeader));
  if (headerWritten != sizeof(WAVHeader)) {
    Serial.printf("❌ Header write failed: %d / %d\n", headerWritten, sizeof(WAVHeader));
    file.close();
    return;
  }

  // Write audio data in chunks to avoid SPIFFS buffer issues
  size_t dataWritten = 0;
  size_t totalData = RECORD_SAMPLES * 2;
  size_t chunkSize = 4096;  // Write 4KB at a time
  uint8_t* dataPtr = (uint8_t*)inference_buffer;

  while (dataWritten < totalData) {
    size_t toWrite = (totalData - dataWritten > chunkSize) ? chunkSize : (totalData - dataWritten);
    size_t written = file.write(dataPtr + dataWritten, toWrite);

    if (written != toWrite) {
      Serial.printf("❌ Chunk write failed at %d: wrote %d / %d\n", dataWritten, written, toWrite);
      file.close();
      SPIFFS.remove(filename);  // Clean up partial file
      return;
    }
    dataWritten += written;
  }

  file.flush();
  file.close();

  // Verify file was written correctly
  size_t fileSize = 0;
  File checkFile = SPIFFS.open(filename, "r");
  if (checkFile) {
    fileSize = checkFile.size();
    checkFile.close();
  }

  // Increment counter based on mode
  int total;
  if (recordingMode == 0) {
    sampleCounter++;
    total = sampleCounter;
  } else {
    noiseCounter++;
    total = noiseCounter;
  }

  Serial.printf("✅ SAVED: %s (%d bytes)\n", filename, fileSize);
  Serial.printf("   Total %s samples: %d\n", recordingMode == 0 ? "voice" : "noise", total);

  // Show success on display
  displaySaved(filename + 1, total);  // +1 to skip leading /
  delay(1500);

  // Return to main screen (loop will update it)
}