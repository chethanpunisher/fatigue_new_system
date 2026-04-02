#include "drivers/ADS1262.h"

// ════════════════════════════════════════════════════════
//  Constructor
// ════════════════════════════════════════════════════════
ADS1262::ADS1262(int pinCS, int pinDRDY, int pinReset,
                 int pinMOSI, int pinMISO, int pinSCK,
                 uint32_t spiFreq, float vref)
    : _pinCS(pinCS), _pinDRDY(pinDRDY), _pinReset(pinReset),
      _pinMOSI(pinMOSI), _pinMISO(pinMISO), _pinSCK(pinSCK),
      _vref(vref),
      _spiCfg(spiFreq, MSBFIRST, SPI_MODE1)
{}


// ════════════════════════════════════════════════════════
//  SPI helpers
// ════════════════════════════════════════════════════════
void ADS1262::_csLo() { digitalWrite(_pinCS, LOW);  delayMicroseconds(2); }
void ADS1262::_csHi() { delayMicroseconds(2); digitalWrite(_pinCS, HIGH); }

void ADS1262::sendCmd(uint8_t cmd) {
    SPI.beginTransaction(_spiCfg);
    _csLo(); SPI.transfer(cmd); _csHi();
    SPI.endTransaction();
    delay(2);
}

void ADS1262::writeReg(uint8_t reg, uint8_t val) {
    SPI.beginTransaction(_spiCfg);
    _csLo();
    SPI.transfer(ADS1262_CMD_WREG | reg);
    SPI.transfer(0x00);
    SPI.transfer(val);
    _csHi();
    SPI.endTransaction();
    delay(2);
}

uint8_t ADS1262::readReg(uint8_t reg) {
    SPI.beginTransaction(_spiCfg);
    _csLo();
    SPI.transfer(ADS1262_CMD_RREG | reg);
    SPI.transfer(0x00);
    uint8_t v = SPI.transfer(ADS1262_CMD_NOP);
    _csHi();
    SPI.endTransaction();
    delay(2);
    return v;
}

bool ADS1262::writeVerify(uint8_t reg, uint8_t val, const char* label) {
    writeReg(reg, val);
    uint8_t rb = readReg(reg);
    bool ok = (rb == val);
    Serial.printf("  %-12s %s  wrote=0x%02X  read=0x%02X\n",
                  label, ok ? "OK  " : "FAIL", val, rb);
    return ok;
}


// ════════════════════════════════════════════════════════
//  DRDY wait
//  yield() feeds the ESP32 FreeRTOS watchdog — prevents
//  Task WDT reset at high sample rates
// ════════════════════════════════════════════════════════
bool ADS1262::_waitDRDY(uint32_t timeout_ms) {
    uint32_t t = millis();

    // Flush stale LOW
    while (digitalRead(_pinDRDY) == LOW) {
        if (millis() - t > timeout_ms) {
            Serial.println("ERR: DRDY stuck LOW");
            return false;
        }
        yield();
    }

    // Wait for fresh falling edge
    t = millis();
    while (digitalRead(_pinDRDY) == HIGH) {
        if (millis() - t > timeout_ms) {
            Serial.println("ERR: DRDY never went LOW");
            return false;
        }
        yield();
    }
    return true;
}


// ════════════════════════════════════════════════════════
//  Raw 4-byte read
// ════════════════════════════════════════════════════════
int32_t ADS1262::_readRaw() {
    SPI.beginTransaction(_spiCfg);
    _csLo();
    SPI.transfer(ADS1262_CMD_RDATA1);
    uint8_t b3 = SPI.transfer(ADS1262_CMD_NOP);
    uint8_t b2 = SPI.transfer(ADS1262_CMD_NOP);
    uint8_t b1 = SPI.transfer(ADS1262_CMD_NOP);
    uint8_t b0 = SPI.transfer(ADS1262_CMD_NOP);
    _csHi();
    SPI.endTransaction();
    return (int32_t)(((uint32_t)b3 << 24) | ((uint32_t)b2 << 16)
                   | ((uint32_t)b1 <<  8) |  (uint32_t)b0);
}

void ADS1262::_discard(int n) {
    for (int i = 0; i < n; i++) {
        if (!_waitDRDY()) return;
        int32_t raw = _readRaw();
        Serial.printf("  [discard %d] raw=0x%08X\n", i + 1, (uint32_t)raw);
    }
}


// ════════════════════════════════════════════════════════
//  Zero-check + self-calibration
// ════════════════════════════════════════════════════════
void ADS1262::_zeroCheck() {
    Serial.println("\n-- Zero-check (AVSS vs AVSS) --");
    sendCmd(ADS1262_CMD_STOP1);  delay(5);
    writeReg(ADS1262_REG_INPMUX, ADS1262_MUX_AVSS_AVSS);  delay(10);
    sendCmd(ADS1262_CMD_START1);
    _discard(2);
    if (!_waitDRDY()) return;
    int32_t raw = _readRaw();
    float v = ((float)raw / 2147483648.0f) * _vref;
    Serial.printf("  Zero: raw=0x%08X  voltage=%.6fV  ", (uint32_t)raw, v);
    if (raw == (int32_t)0x80000000)
        Serial.println("FAIL — check AVDD/INTREF");
    else if (abs(raw) < 5000000)
        Serial.println("PASS");
    else
        Serial.println("WARN — offset present, calibration will correct it");
    sendCmd(ADS1262_CMD_STOP1);  delay(5);
}

void ADS1262::_selfCalibrate() {
    Serial.println("-- Self offset calibration --");
    writeReg(ADS1262_REG_INPMUX, ADS1262_MUX_AVSS_AVSS);  delay(10);
    sendCmd(ADS1262_CMD_START1);  delay(10);
    sendCmd(ADS1262_CMD_SFOCAL1);
    Serial.print("  Calibrating... ");
    uint32_t t = millis();
    while (digitalRead(_pinDRDY) == HIGH) {
        if (millis() - t > 5000) { Serial.println("TIMEOUT"); return; }
        yield();
    }
    while (digitalRead(_pinDRDY) == LOW) { yield(); }
    Serial.println("done.");
    sendCmd(ADS1262_CMD_STOP1);  delay(10);
}


// ════════════════════════════════════════════════════════
//  Public API
// ════════════════════════════════════════════════════════
bool ADS1262::begin() {
    pinMode(_pinCS,    OUTPUT); digitalWrite(_pinCS,    HIGH);
    pinMode(_pinReset, OUTPUT); digitalWrite(_pinReset, HIGH);
    pinMode(_pinDRDY,  INPUT_PULLUP);

    SPI.begin(_pinSCK, _pinMISO, _pinMOSI, _pinCS);

    Serial.println("Resetting...");
    digitalWrite(_pinReset, LOW);  delay(100);
    digitalWrite(_pinReset, HIGH); delay(500);

    uint8_t id = readReg(ADS1262_REG_ID);
    Serial.printf("ID = 0x%02X  ", id);
    if (id == 0xFF) {
        Serial.println("MISO floating! Check wiring.");
        return false;
    } else if (id == 0x00) {
        Serial.println("ADS1262 rev A. OK.");
    } else {
        Serial.printf("ADS1262 rev 0x%X. OK.\n", id & 0x0F);
    }
    return true;
}

bool ADS1262::configure(uint8_t mux, uint8_t refmux, uint8_t dataRate) {
    Serial.println("\nConfiguring ADS1262...");
    sendCmd(ADS1262_CMD_STOP1);  delay(20);

    bool ok = true;
    ok &= writeVerify(ADS1262_REG_POWER,     ADS1262_POWER_ON,            "POWER");
    ok &= writeVerify(ADS1262_REG_INTERFACE, ADS1262_INTF_NONE,           "INTERFACE");
    ok &= writeVerify(ADS1262_REG_MODE0,     ADS1262_MODE0_CONT,          "MODE0");
    ok &= writeVerify(ADS1262_REG_MODE1,     ADS1262_MODE1_SINC1,         "MODE1");
    ok &= writeVerify(ADS1262_REG_MODE2,     ADS1262_BYPASS | dataRate,   "MODE2");
    ok &= writeVerify(ADS1262_REG_INPMUX,    mux,                         "INPMUX");
    ok &= writeVerify(ADS1262_REG_REFMUX,    refmux,                      "REFMUX");

    if (!ok) {
        Serial.println("FATAL: Register mismatch. Check SPI wiring.");
        return false;
    }

    _zeroCheck();
    _selfCalibrate();

    // Restore measurement MUX after calibration
    writeReg(ADS1262_REG_INPMUX, mux);
    delay(50);

    sendCmd(ADS1262_CMD_START1);
    delay(10);

    Serial.println("Flushing pipeline...");
    _discard(3);

    Serial.println("\nReady.");
    return true;
}

AdcResult ADS1262::read() {
    AdcResult r = {0, 0.0f, false};
    if (!_waitDRDY()) return r;
    r.raw     = _readRaw();
    r.voltage = ((float)r.raw / 2147483648.0f) * _vref;
    r.valid   = true;
    return r;
}
