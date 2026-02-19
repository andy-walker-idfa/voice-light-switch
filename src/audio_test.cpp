// Audio Test Firmware for INMP441 + ESP32-S3
// Verifies microphone hardware before moving to ML inference.
// Reads I2S samples, applies bit-shift correction, computes stats.
//
// Build: pio run -e audio-test -t upload

#include <Arduino.h>
#include <driver/i2s.h>

// I2S Microphone pins (INMP441) - must match your wiring
#define I2S_WS   5    // Word Select (LRCLK)
#define I2S_SCK  6    // Serial Clock (BCLK)
#define I2S_SD   7    // Serial Data (DOUT from mic)
#define I2S_PORT I2S_NUM_0

#define SAMPLE_RATE     16000
#define BLOCK_SAMPLES   256          // samples per I2S read
#define STATS_INTERVAL  500          // ms between serial prints

// ---- I2S setup ----
void i2s_init() {
    const i2s_config_t i2s_config = {
        .mode            = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
        .sample_rate     = SAMPLE_RATE,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
        .channel_format  = I2S_CHANNEL_FMT_ONLY_LEFT,
        .communication_format = I2S_COMM_FORMAT_I2S,
        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count   = 8,
        .dma_buf_len     = 256,
        .use_apll        = false,
        .tx_desc_auto_clear = false,
        .fixed_mclk      = 0
    };

    const i2s_pin_config_t pin_config = {
        .bck_io_num   = I2S_SCK,
        .ws_io_num    = I2S_WS,
        .data_out_num = I2S_PIN_NO_CHANGE,
        .data_in_num  = I2S_SD
    };

    esp_err_t err = i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
    if (err != ESP_OK) {
        Serial.printf("I2S driver install FAILED: %d\n", err);
        while (1) delay(1000);
    }

    err = i2s_set_pin(I2S_PORT, &pin_config);
    if (err != ESP_OK) {
        Serial.printf("I2S set pin FAILED: %d\n", err);
        while (1) delay(1000);
    }

    Serial.printf("I2S initialized OK (sample rate: %d Hz)\n", SAMPLE_RATE);
}

// ---- Accumulator for running statistics ----
static int64_t  acc_sum     = 0;
static int64_t  acc_sq_sum  = 0;
static int32_t  acc_min     = INT32_MAX;
static int32_t  acc_max     = INT32_MIN;
static uint32_t acc_samples = 0;
static uint32_t acc_zc      = 0;   // zero-crossing count
static int16_t  prev_sample = 0;

static void reset_stats() {
    acc_sum     = 0;
    acc_sq_sum  = 0;
    acc_min     = INT32_MAX;
    acc_max     = INT32_MIN;
    acc_samples = 0;
    acc_zc      = 0;
}

// ---- Setup ----
void setup() {
    Serial.begin(115200);
    delay(2000);
    Serial.println("\n=================================");
    Serial.println(" INMP441 Audio Test Firmware");
    Serial.println(" ESP32-S3  |  16 kHz  |  Mono");
    Serial.println("=================================\n");

    i2s_init();

    // Flush a few DMA buffers so the first real read is clean
    int32_t discard[BLOCK_SAMPLES];
    size_t  discard_bytes;
    for (int i = 0; i < 10; i++) {
        i2s_read(I2S_PORT, discard, sizeof(discard), &discard_bytes, portMAX_DELAY);
    }

    reset_stats();
    prev_sample = 0;

    Serial.println("Streaming audio stats every 500 ms ...\n");
    Serial.println("  RMS   |  min    |  max    |  ZCR");
    Serial.println("  ------+--------+--------+------");
}

// ---- Main loop ----
void loop() {
    static unsigned long last_print = 0;

    // Read one block from the mic
    int32_t raw[BLOCK_SAMPLES];
    size_t  bytes_read = 0;

    esp_err_t res = i2s_read(I2S_PORT, raw, sizeof(raw), &bytes_read, portMAX_DELAY);
    if (res != ESP_OK || bytes_read == 0) return;

    uint32_t n = bytes_read / sizeof(int32_t);

    for (uint32_t i = 0; i < n; i++) {
        // INMP441: 24-bit left-justified in 32-bit frame
        // >> 8 removes padding, >> 9 scales to int16 with -6 dB headroom
        int32_t sample24 = raw[i] >> 8;
        int16_t s        = sample24 >> 9;

        acc_sum    += s;
        acc_sq_sum += (int64_t)s * s;

        if (s < acc_min) acc_min = s;
        if (s > acc_max) acc_max = s;

        // Zero-crossing: sign change between consecutive samples
        if ((prev_sample > 0 && s < 0) || (prev_sample < 0 && s > 0)) {
            acc_zc++;
        }
        prev_sample = s;
        acc_samples++;
    }

    // Print every ~500 ms
    if (millis() - last_print >= STATS_INTERVAL && acc_samples > 0) {
        last_print = millis();

        // RMS = sqrt( mean( sample^2 ) )
        double mean_sq = (double)acc_sq_sum / acc_samples;
        int32_t rms    = (int32_t)sqrt(mean_sq);

        // Zero-crossing rate = crossings / second
        float duration_s = (float)acc_samples / SAMPLE_RATE;
        float zcr        = acc_zc / duration_s;

        Serial.printf("RMS: %5d | min: %6d | max: %6d | ZCR: %.0f\n",
                       rms, (int)acc_min, (int)acc_max, zcr);

        if (acc_max >= 32760 || acc_min <= -32760) {
            Serial.println("WARNING: CLIPPING DETECTED");
        }

        reset_stats();
    }
}
