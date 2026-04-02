#include "ADS1262.h"

// ─────────────────────────────────────────────
//  Hardware pins
// ─────────────────────────────────────────────
#define PIN_CS    5
#define PIN_DRDY  22
#define PIN_RESET 4
#define PIN_MOSI  19
#define PIN_MISO  21
#define PIN_SCK   18

// ─────────────────────────────────────────────
//  ADC instance
//  ADS1262(cs, drdy, reset, mosi, miso, sck)
//  Optional: spiFreq (default 2 MHz), vref (default 2.5 V)
// ─────────────────────────────────────────────
ADS1262 adc(PIN_CS, PIN_DRDY, PIN_RESET, PIN_MOSI, PIN_MISO, PIN_SCK);

// ════════════════════════════════════════════════════════
//  Setup
// ════════════════════════════════════════════════════════
void setup() {
    Serial.begin(500000);
    delay(500);
    Serial.println("=== ADS1262 @ 1200 SPS — ESP32 ===\n");

    if (!adc.begin()) {
        Serial.println("FATAL: ADS1262 init failed.");
        while (true);
    }

    // configure(mux, refmux, dataRate) — all args optional, defaults to:
    //   AIN0 vs AVSS, internal 2.5 V ref, 1200 SPS
    if (!adc.configure()) {
        Serial.println("FATAL: Config failed.");
        while (true);
    }

    Serial.println("Input range: 0–2.5 V (internal 2.5 V reference).");
    Serial.println("Printing every sample at 500000 baud.\n");
}

// ════════════════════════════════════════════════════════
//  Loop — read one sample per DRDY pulse, print it
// ════════════════════════════════════════════════════════
void loop() {
    AdcResult r = adc.read();
    if (!r.valid) return;

    if      (r.raw == (int32_t)0x7FFFFFFF) Serial.printf("[+CLIP]  %7.5fV\n", r.voltage);
    else if (r.raw == (int32_t)0x80000000) Serial.printf("[-CLIP]  %7.5fV\n", r.voltage);
    else                                   Serial.printf("%7.5fV\n",           r.voltage);
}
