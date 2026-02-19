// ============================================================
// Audio Sample Recorder for ML Training Data Collection
// ESP32-S3 DevKitC-1 + INMP441 I2S Microphone
//
// Records 1-second 16-bit PCM WAV files for wake-word /
// command model training.  Files are downloadable via Wi-Fi.
//
// Build: pio run -e recorder -t upload
// ============================================================

#include <Arduino.h>
#include <driver/i2s.h>
#include <FS.h>
#include <LittleFS.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <time.h>
#include "secrets.h"

// ---- Hardware Pins ----
#define I2S_WS      5
#define I2S_SCK     6
#define I2S_SD      7
#define I2S_PORT    I2S_NUM_0
#define I2C_SDA     8
#define I2C_SCL     9
#define LED_PIN     10
#define BUTTON_PIN  11

// ---- Audio Configuration ----
#define SAMPLE_RATE         16000
#define RECORD_SECONDS      2
#define RECORD_SAMPLES      (SAMPLE_RATE * RECORD_SECONDS)
#define I2S_BLOCK_SAMPLES   256

// ---- WAV Format ----
#define WAV_HEADER_SIZE     44
#define WAV_DATA_SIZE       (RECORD_SAMPLES * (int)sizeof(int16_t))
#define WAV_FILE_SIZE       (WAV_HEADER_SIZE + WAV_DATA_SIZE)
#define MIN_FREE_SPACE      (WAV_FILE_SIZE + 8192)

// ---- Display ----
#define SCREEN_WIDTH    128
#define SCREEN_HEIGHT   64
#define OLED_RESET      -1

// ---- NTP ----
#define NTP_SERVER      "pool.ntp.org"

// ---- Globals ----
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
WebServer server(80);
volatile bool isRecording = false;
int recordingIndex = 0;
bool ntpSynced = false;

// Display state
unsigned long lastDisplayUpdate = 0;
unsigned long resultDisplayTime = 0;

// Button state
bool buttonState = false;
bool lastButtonState = false;
unsigned long lastDebounceTime = 0;
static const unsigned long DEBOUNCE_MS = 50;

// ---- Recording result ----
struct RecordResult {
    bool success;
    char filename[64];
    int32_t rms;
    int32_t minVal;
    int32_t maxVal;
    bool clipping;
    char error[64];
};
static RecordResult lastResult;

// ---- Forward declarations ----
void i2s_init();
void wifi_init();
void ntp_init();
String getTimestamp();
int countAudioFiles();
size_t getFreeSpace();
size_t getTotalSpace();
void writeWavHeader(File& f);
RecordResult doRecording();
void showIdleScreen();
void showRecordingScreen();
void showResultScreen(const RecordResult& r);
void handleButton();
void setupWebServer();

// f.name() may return full path or bare name depending on core version
String baseName(const char* name) {
    String s(name);
    int idx = s.lastIndexOf('/');
    return (idx >= 0) ? s.substring(idx + 1) : s;
}

// ============================================================
// I2S Microphone
// ============================================================
void i2s_init() {
    const i2s_config_t config = {
        .mode            = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
        .sample_rate     = SAMPLE_RATE,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
        .channel_format  = I2S_CHANNEL_FMT_ONLY_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count   = 8,
        .dma_buf_len     = 256,
        .use_apll        = false,
        .tx_desc_auto_clear = false,
        .fixed_mclk      = 0
    };

    const i2s_pin_config_t pins = {
        .bck_io_num   = I2S_SCK,
        .ws_io_num    = I2S_WS,
        .data_out_num = I2S_PIN_NO_CHANGE,
        .data_in_num  = I2S_SD
    };

    esp_err_t err = i2s_driver_install(I2S_PORT, &config, 0, NULL);
    if (err != ESP_OK) {
        Serial.printf("I2S driver install FAILED: %d\n", err);
        while (1) delay(1000);
    }

    err = i2s_set_pin(I2S_PORT, &pins);
    if (err != ESP_OK) {
        Serial.printf("I2S pin config FAILED: %d\n", err);
        while (1) delay(1000);
    }

    // Flush stale DMA data
    int32_t discard[I2S_BLOCK_SAMPLES];
    size_t bytes;
    for (int i = 0; i < 10; i++) {
        i2s_read(I2S_PORT, discard, sizeof(discard), &bytes, portMAX_DELAY);
    }

    Serial.printf("I2S initialized (sample rate: %d Hz)\n", SAMPLE_RATE);
}

// ============================================================
// Wi-Fi
// ============================================================
void wifi_init() {
    Serial.printf("Connecting to WiFi: %s\n", WIFI_SSID);

    display.clearDisplay();
    display.setCursor(0, 0);
    display.println("Connecting WiFi...");
    display.println(WIFI_SSID);
    display.display();

    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 30) {
        delay(500);
        Serial.print(".");
        attempts++;
    }

    if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("\nWiFi connected: %s\n", WiFi.localIP().toString().c_str());
    } else {
        Serial.println("\nWiFi FAILED");
    }
}

// ============================================================
// NTP Time Sync
// ============================================================
void ntp_init() {
    if (WiFi.status() != WL_CONNECTED) return;

    configTime(0, 0, NTP_SERVER);
    Serial.print("Waiting for NTP sync");

    time_t now = 0;
    int tries = 0;
    while (now < 1700000000 && tries < 20) {
        delay(500);
        time(&now);
        Serial.print(".");
        tries++;
    }

    if (now >= 1700000000) {
        ntpSynced = true;
        struct tm ti;
        localtime_r(&now, &ti);
        Serial.printf("\nNTP synced: %04d-%02d-%02d %02d:%02d:%02d UTC\n",
            ti.tm_year + 1900, ti.tm_mon + 1, ti.tm_mday,
            ti.tm_hour, ti.tm_min, ti.tm_sec);
    } else {
        Serial.println("\nNTP failed - using fallback timestamps");
    }
}

String getTimestamp() {
    if (ntpSynced) {
        time_t now;
        time(&now);
        struct tm ti;
        localtime_r(&now, &ti);
        char buf[16];
        snprintf(buf, sizeof(buf), "%04d%02d%02d_%02d%02d%02d",
            ti.tm_year + 1900, ti.tm_mon + 1, ti.tm_mday,
            ti.tm_hour, ti.tm_min, ti.tm_sec);
        return String(buf);
    }
    char buf[16];
    snprintf(buf, sizeof(buf), "boot_%07lu", millis() / 1000);
    return String(buf);
}

// ============================================================
// Filesystem Helpers
// ============================================================
int countAudioFiles() {
    int count = 0;
    File dir = LittleFS.open("/audio");
    if (!dir || !dir.isDirectory()) return 0;
    File f = dir.openNextFile();
    while (f) {
        if (baseName(f.name()).endsWith(".wav")) count++;
        f = dir.openNextFile();
    }
    return count;
}

size_t getFreeSpace()  { return LittleFS.totalBytes() - LittleFS.usedBytes(); }
size_t getTotalSpace() { return LittleFS.totalBytes(); }

// ============================================================
// WAV Header
// ============================================================
void writeWavHeader(File& f) {
    uint32_t dataSize    = WAV_DATA_SIZE;
    uint32_t fileSize    = 36 + dataSize;
    uint32_t fmtSize     = 16;
    uint16_t audioFormat = 1;       // PCM
    uint16_t numChannels = 1;       // Mono
    uint32_t sampleRate  = SAMPLE_RATE;
    uint32_t byteRate    = SAMPLE_RATE * sizeof(int16_t);
    uint16_t blockAlign  = sizeof(int16_t);
    uint16_t bitsPerSamp = 16;

    f.write((const uint8_t*)"RIFF", 4);
    f.write((uint8_t*)&fileSize, 4);
    f.write((const uint8_t*)"WAVE", 4);
    f.write((const uint8_t*)"fmt ", 4);
    f.write((uint8_t*)&fmtSize, 4);
    f.write((uint8_t*)&audioFormat, 2);
    f.write((uint8_t*)&numChannels, 2);
    f.write((uint8_t*)&sampleRate, 4);
    f.write((uint8_t*)&byteRate, 4);
    f.write((uint8_t*)&blockAlign, 2);
    f.write((uint8_t*)&bitsPerSamp, 2);
    f.write((const uint8_t*)"data", 4);
    f.write((uint8_t*)&dataSize, 4);
}

// ============================================================
// Recording
// ============================================================
RecordResult doRecording() {
    RecordResult result = {};

    if (getFreeSpace() < MIN_FREE_SPACE) {
        result.success = false;
        snprintf(result.error, sizeof(result.error),
                 "Storage full (%u KB free)", (unsigned)(getFreeSpace() / 1024));
        Serial.println(result.error);
        return result;
    }

    int16_t* buffer = (int16_t*)malloc(RECORD_SAMPLES * sizeof(int16_t));
    if (!buffer) {
        result.success = false;
        snprintf(result.error, sizeof(result.error), "Memory allocation failed");
        Serial.println(result.error);
        return result;
    }

    String ts = getTimestamp();
    snprintf(result.filename, sizeof(result.filename),
             "/audio/%s_%03d.wav", ts.c_str(), recordingIndex);

    isRecording = true;
    digitalWrite(LED_PIN, HIGH);

    Serial.printf("Recording: %s\n", result.filename);

    // Flush stale DMA data before capture (~32 ms)
    int32_t flush_buf[I2S_BLOCK_SAMPLES];
    size_t flush_bytes;
    for (int i = 0; i < 2; i++) {
        i2s_read(I2S_PORT, flush_buf, sizeof(flush_buf), &flush_bytes, portMAX_DELAY);
    }

    // ---- Capture audio ----
    int32_t i2s_buf[I2S_BLOCK_SAMPLES];
    size_t bytes_read;
    uint32_t samples_recorded = 0;
    int64_t sq_sum = 0;
    int16_t minVal = INT16_MAX;
    int16_t maxVal = INT16_MIN;

    while (samples_recorded < RECORD_SAMPLES) {
        uint32_t remaining = RECORD_SAMPLES - samples_recorded;
        uint32_t to_read = (remaining > I2S_BLOCK_SAMPLES) ? I2S_BLOCK_SAMPLES : remaining;

        esp_err_t err = i2s_read(I2S_PORT, i2s_buf,
                                  to_read * sizeof(int32_t),
                                  &bytes_read, portMAX_DELAY);
        if (err != ESP_OK || bytes_read == 0) {
            free(buffer);
            result.success = false;
            snprintf(result.error, sizeof(result.error), "I2S read error: %d", err);
            Serial.println(result.error);
            isRecording = false;
            digitalWrite(LED_PIN, LOW);
            return result;
        }

        uint32_t got = bytes_read / sizeof(int32_t);
        for (uint32_t i = 0; i < got && samples_recorded < RECORD_SAMPLES; i++) {
            int32_t sample24 = i2s_buf[i] >> 8;
            int16_t s = sample24 >> 9;

            buffer[samples_recorded] = s;
            sq_sum += (int64_t)s * s;
            if (s < minVal) minVal = s;
            if (s > maxVal) maxVal = s;
            samples_recorded++;
        }
    }

    digitalWrite(LED_PIN, LOW);
    isRecording = false;

    // ---- Stats ----
    result.rms      = (int32_t)sqrt((double)sq_sum / RECORD_SAMPLES);
    result.minVal   = minVal;
    result.maxVal   = maxVal;
    result.clipping = (maxVal >= 32760 || minVal <= -32760);

    // ---- Write WAV file ----
    File f = LittleFS.open(result.filename, FILE_WRITE);
    if (!f) {
        free(buffer);
        result.success = false;
        snprintf(result.error, sizeof(result.error), "File create failed");
        Serial.println(result.error);
        return result;
    }

    writeWavHeader(f);
    f.write((uint8_t*)buffer, WAV_DATA_SIZE);
    f.close();
    free(buffer);

    recordingIndex++;
    result.success = true;

    Serial.printf("Saved: %s (RMS: %d, min: %d, max: %d%s)\n",
        result.filename, result.rms, result.minVal, result.maxVal,
        result.clipping ? " CLIPPING!" : "");
    Serial.printf("Storage: %u KB free\n", (unsigned)(getFreeSpace() / 1024));

    return result;
}

// ============================================================
// OLED Display
// ============================================================
void showIdleScreen() {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("AUDIO RECORDER");
    display.println("----------------");

    display.printf("Files: %d\n", countAudioFiles());
    display.printf("Free:  %u KB\n", (unsigned)(getFreeSpace() / 1024));

    if (WiFi.status() == WL_CONNECTED) {
        display.printf("IP: %s\n", WiFi.localIP().toString().c_str());
    } else {
        display.println("WiFi: disconnected");
    }

    display.println();
    display.println("BTN = Record sample");
    display.display();
}

void showRecordingScreen() {
    display.clearDisplay();
    display.setTextSize(2);
    display.setCursor(5, 10);
    display.println("RECORDING");
    display.setTextSize(1);
    display.setCursor(0, 40);
    display.printf("Sample #%d", recordingIndex + 1);
    display.setCursor(0, 55);
    display.println("Speak now!");
    display.display();
}

void showResultScreen(const RecordResult& r) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 0);

    if (r.success) {
        display.setTextSize(2);
        display.println("SAVED!");
        display.setTextSize(1);
        display.println();
        display.printf("RMS: %d\n", r.rms);
        display.printf("Range: %d..%d\n", r.minVal, r.maxVal);
        if (r.clipping) display.println("!! CLIPPING !!");
        display.printf("Free: %u KB\n", (unsigned)(getFreeSpace() / 1024));
    } else {
        display.setTextSize(2);
        display.println("ERROR!");
        display.setTextSize(1);
        display.println();
        display.println(r.error);
    }

    display.display();
}

// ============================================================
// Button
// ============================================================
void handleButton() {
    bool reading = (digitalRead(BUTTON_PIN) == HIGH);

    if (reading != lastButtonState) {
        lastDebounceTime = millis();
    }

    if ((millis() - lastDebounceTime) > DEBOUNCE_MS) {
        if (reading != buttonState) {
            buttonState = reading;

            if (buttonState && !isRecording) {
                showRecordingScreen();
                lastResult = doRecording();
                resultDisplayTime = millis();
                showResultScreen(lastResult);
            }
        }
    }

    lastButtonState = reading;
}

// ============================================================
// Web Server
// ============================================================

// ---- API: list files ----
void handleApiFiles() {
    File dir = LittleFS.open("/audio");
    String json = "[";
    bool first = true;

    if (dir && dir.isDirectory()) {
        File f = dir.openNextFile();
        while (f) {
            String fname = baseName(f.name());
            if (fname.endsWith(".wav")) {
                if (!first) json += ",";
                json += "{\"name\":\"";
                json += fname;
                json += "\",\"size\":";
                json += String(f.size());
                json += ",\"path\":\"/audio/";
                json += fname;
                json += "\"}";
                first = false;
            }
            f = dir.openNextFile();
        }
    }

    json += "]";
    server.send(200, "application/json", json);
}

// ---- API: storage info ----
void handleApiStorage() {
    String json = "{";
    json += "\"totalKB\":" + String(getTotalSpace() / 1024);
    json += ",\"usedKB\":" + String(LittleFS.usedBytes() / 1024);
    json += ",\"freeKB\":" + String(getFreeSpace() / 1024);
    json += ",\"files\":" + String(countAudioFiles());
    json += ",\"maxFiles\":" + String(getFreeSpace() / WAV_FILE_SIZE);
    json += "}";
    server.send(200, "application/json", json);
}

// ---- API: download single file ----
void handleApiDownload() {
    if (!server.hasArg("file")) {
        server.send(400, "text/plain", "Missing file parameter");
        return;
    }

    String path = server.arg("file");
    if (!path.startsWith("/")) path = "/" + path;

    File f = LittleFS.open(path, FILE_READ);
    if (!f) {
        server.send(404, "text/plain", "File not found");
        return;
    }

    String name = path.substring(path.lastIndexOf('/') + 1);
    server.sendHeader("Content-Disposition", "attachment; filename=" + name);
    server.streamFile(f, "audio/wav");
    f.close();
}

// ---- API: trigger recording ----
void handleApiRecord() {
    if (isRecording) {
        server.send(409, "application/json", "{\"success\":false,\"error\":\"Recording in progress\"}");
        return;
    }

    showRecordingScreen();
    RecordResult r = doRecording();
    lastResult = r;
    resultDisplayTime = millis();
    showResultScreen(r);

    String json = "{\"success\":";
    json += r.success ? "true" : "false";
    if (r.success) {
        json += ",\"filename\":\"" + String(r.filename) + "\"";
        json += ",\"rms\":" + String(r.rms);
        json += ",\"min\":" + String(r.minVal);
        json += ",\"max\":" + String(r.maxVal);
        json += ",\"clipping\":" + String(r.clipping ? "true" : "false");
        json += ",\"freeKB\":" + String(getFreeSpace() / 1024);
    } else {
        json += ",\"error\":\"" + String(r.error) + "\"";
    }
    json += "}";

    server.send(r.success ? 200 : 500, "application/json", json);
}

// ---- API: delete all ----
void handleApiDeleteAll() {
    File dir = LittleFS.open("/audio");
    int deleted = 0;

    if (dir && dir.isDirectory()) {
        File f = dir.openNextFile();
        while (f) {
            String fname = baseName(f.name());
            f = dir.openNextFile();
            if (fname.endsWith(".wav")) {
                LittleFS.remove("/audio/" + fname);
                deleted++;
            }
        }
    }

    recordingIndex = 0;

    Serial.printf("Deleted %d files\n", deleted);

    String json = "{\"deleted\":" + String(deleted) + ",\"freeKB\":" + String(getFreeSpace() / 1024) + "}";
    server.send(200, "application/json", json);
}

// ---- Web UI ----
static const char HTML_PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html><head>
<title>Audio Sample Recorder</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<script src="https://cdnjs.cloudflare.com/ajax/libs/jszip/3.10.1/jszip.min.js"></script>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:system-ui,sans-serif;background:#111;color:#eee;padding:16px;max-width:900px;margin:0 auto}
h1{color:#4CAF50;margin-bottom:16px;font-size:1.5em}
.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(140px,1fr));gap:10px;margin-bottom:16px}
.card{background:#222;padding:12px;border-radius:8px;text-align:center}
.card .val{font-size:1.8em;font-weight:700;color:#4CAF50}
.card .lbl{font-size:.8em;color:#888;margin-top:4px}
.actions{display:flex;gap:8px;flex-wrap:wrap;margin-bottom:16px}
button{padding:10px 20px;border:none;border-radius:6px;font-size:1em;cursor:pointer;font-weight:600}
.btn-rec{background:#4CAF50;color:#fff;font-size:1.1em;flex-grow:1}
.btn-rec:disabled{background:#555;cursor:not-allowed}
.btn-dl{background:#2196F3;color:#fff}
.btn-del{background:#f44336;color:#fff}
#status{padding:10px;border-radius:6px;margin-bottom:12px;display:none}
.s-ok{background:#1b3a1b;color:#8f8;display:block}
.s-err{background:#3a1b1b;color:#f88;display:block}
.s-info{background:#1b2a3a;color:#8bf;display:block}
#progress{margin-bottom:8px}
progress{width:100%;height:16px;border-radius:4px}
table{width:100%;border-collapse:collapse;margin-top:8px}
th{text-align:left;color:#888;border-bottom:1px solid #333;padding:6px 8px;font-size:.85em}
td{padding:6px 8px;border-bottom:1px solid #222;font-size:.9em}
tr:hover{background:#1a1a1a}
.mono{font-family:monospace;color:#8f8}
.sz{color:#888;font-size:.85em}
.empty{color:#666;padding:20px;text-align:center}
.result{background:#1a2a1a;border:1px solid #333;border-radius:6px;padding:12px;margin-bottom:12px}
.result.err{background:#2a1a1a}
.clip{color:#f44;font-weight:700}
</style>
</head><body>
<h1>Audio Sample Recorder</h1>

<div class="cards">
 <div class="card"><div class="val" id="v-files">-</div><div class="lbl">Recordings</div></div>
 <div class="card"><div class="val" id="v-free">-</div><div class="lbl">Free (KB)</div></div>
 <div class="card"><div class="val" id="v-max">-</div><div class="lbl">Remaining</div></div>
</div>

<div id="status"></div>
<div id="result-box"></div>
<div id="progress"></div>

<div class="actions">
 <button class="btn-rec" id="btn-rec" onclick="doRecord()">Record Sample</button>
 <button class="btn-dl" onclick="downloadAll()">Download All (ZIP)</button>
 <button class="btn-del" onclick="deleteAll()">Delete All</button>
</div>

<h2 style="font-size:1.1em;color:#aaa;margin-bottom:4px">Recorded Files</h2>
<div id="file-list"><div class="empty">Loading...</div></div>

<script>
function S(m,t){var e=document.getElementById('status');e.textContent=m;e.className='s-'+t;setTimeout(function(){if(t!='info')e.style.display='none'},5000)}

async function loadStorage(){
 try{
  var r=await fetch('/api/storage');var d=await r.json();
  document.getElementById('v-files').textContent=d.files;
  document.getElementById('v-free').textContent=d.freeKB;
  document.getElementById('v-max').textContent=d.maxFiles;
 }catch(e){}
}

async function loadFiles(){
 try{
  var r=await fetch('/api/files');var files=await r.json();
  var el=document.getElementById('file-list');
  if(!files.length){el.innerHTML='<div class="empty">No recordings yet. Press the button or click Record.</div>';return}
  files.sort(function(a,b){return a.name.localeCompare(b.name)});
  var h='<table><tr><th>File</th><th>Size</th><th></th></tr>';
  for(var i=0;i<files.length;i++){
   h+='<tr><td class="mono">'+files[i].name+'</td>';
   h+='<td class="sz">'+(files[i].size/1024).toFixed(1)+' KB</td>';
   h+='<td><a href="/api/download?file='+encodeURIComponent(files[i].path)+'" style="color:#4CAF50">dl</a></td></tr>';
  }
  h+='</table>';el.innerHTML=h;
 }catch(e){S('Failed to load files: '+e.message,'err')}
}

async function doRecord(){
 var btn=document.getElementById('btn-rec');
 btn.disabled=true;btn.textContent='Recording...';
 document.getElementById('result-box').innerHTML='';
 try{
  var r=await fetch('/api/record',{method:'POST'});var d=await r.json();
  var box=document.getElementById('result-box');
  if(d.success){
   var clip=d.clipping?'<span class="clip"> CLIPPING!</span>':'';
   box.innerHTML='<div class="result">Saved: <b>'+d.filename+'</b><br>RMS: '+d.rms+' | min: '+d.min+' | max: '+d.max+clip+'</div>';
  }else{
   box.innerHTML='<div class="result err">Error: '+d.error+'</div>';
  }
  loadFiles();loadStorage();
 }catch(e){S('Record failed: '+e.message,'err')}
 btn.disabled=false;btn.textContent='Record Sample';
}

async function downloadAll(){
 try{
  S('Fetching file list...','info');
  var r=await fetch('/api/files');var files=await r.json();
  if(!files.length){S('No files to download','err');return}
  var z=new JSZip();
  var p=document.getElementById('progress');
  for(var i=0;i<files.length;i++){
   S('Downloading '+(i+1)+'/'+files.length+': '+files[i].name,'info');
   p.innerHTML='<progress value="'+i+'" max="'+files.length+'"></progress>';
   var fr=await fetch('/api/download?file='+encodeURIComponent(files[i].path));
   var b=await fr.blob();
   z.file(files[i].name,b);
  }
  S('Creating ZIP...','info');
  var zb=await z.generateAsync({type:'blob'});
  var u=URL.createObjectURL(zb);
  var a=document.createElement('a');a.href=u;
  a.download='audio_samples_'+new Date().toISOString().slice(0,10)+'.zip';
  a.click();URL.revokeObjectURL(u);
  p.innerHTML='';
  S('Downloaded '+files.length+' files as ZIP','ok');
 }catch(e){S('Download failed: '+e.message,'err');document.getElementById('progress').innerHTML=''}
}

async function deleteAll(){
 if(!confirm('Delete ALL recordings? This cannot be undone.'))return;
 try{
  S('Deleting...','info');
  await fetch('/api/delete-all',{method:'POST'});
  S('All recordings deleted','ok');
  loadFiles();loadStorage();
  document.getElementById('result-box').innerHTML='';
 }catch(e){S('Delete failed: '+e.message,'err')}
}

loadFiles();loadStorage();
setInterval(function(){loadFiles();loadStorage()},5000);
</script>
</body></html>)rawliteral";

void handleRoot() {
    server.send_P(200, "text/html", HTML_PAGE);
}

void setupWebServer() {
    server.on("/",             HTTP_GET,  handleRoot);
    server.on("/api/files",    HTTP_GET,  handleApiFiles);
    server.on("/api/storage",  HTTP_GET,  handleApiStorage);
    server.on("/api/download", HTTP_GET,  handleApiDownload);
    server.on("/api/record",   HTTP_POST, handleApiRecord);
    server.on("/api/delete-all", HTTP_POST, handleApiDeleteAll);
    server.begin();
    Serial.println("HTTP server started");
}

// ============================================================
// Setup & Loop
// ============================================================
void setup() {
    Serial.begin(115200);
    delay(2000);

    Serial.println("\n==========================================");
    Serial.println(" Audio Sample Recorder for ML Training");
    Serial.println(" ESP32-S3 + INMP441 | 16 kHz | Mono");
    Serial.println("==========================================\n");

    pinMode(LED_PIN, OUTPUT);
    pinMode(BUTTON_PIN, INPUT);
    digitalWrite(LED_PIN, LOW);

    // OLED
    Wire.begin(I2C_SDA, I2C_SCL);
    if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
        Serial.println("OLED init FAILED");
        while (1) delay(1000);
    }
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("Audio Recorder");
    display.println("Starting...");
    display.display();
    Serial.println("OLED initialized");

    // LittleFS
    if (!LittleFS.begin(true)) {
        Serial.println("LittleFS FAILED");
        while (1) delay(1000);
    }
    if (!LittleFS.exists("/audio")) {
        LittleFS.mkdir("/audio");
    }
    Serial.printf("LittleFS: %u KB used / %u KB total\n",
        (unsigned)(LittleFS.usedBytes() / 1024),
        (unsigned)(getTotalSpace() / 1024));

    recordingIndex = countAudioFiles();
    Serial.printf("Existing recordings: %d\n", recordingIndex);

    // I2S
    i2s_init();

    // WiFi
    wifi_init();

    // NTP
    ntp_init();

    // HTTP server
    setupWebServer();

    Serial.println("\nReady! Press button to record a sample.");
    if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("Web UI: http://%s/\n", WiFi.localIP().toString().c_str());
    }

    showIdleScreen();
}

void loop() {
    server.handleClient();
    handleButton();

    // Display management: show result for 3 seconds, then idle
    if (!isRecording) {
        if (resultDisplayTime > 0 && millis() - resultDisplayTime < 3000) {
            // keep showing result
        } else if (millis() - lastDisplayUpdate > 5000) {
            showIdleScreen();
            lastDisplayUpdate = millis();
            resultDisplayTime = 0;
        }
    }

    delay(10);
}
