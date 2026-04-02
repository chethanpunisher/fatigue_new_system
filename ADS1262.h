#pragma once
#include <Arduino.h>
#include <SPI.h>

// ─────────────────────────────────────────────
//  Commands
// ─────────────────────────────────────────────
#define ADS1262_CMD_NOP      0x00
#define ADS1262_CMD_START1   0x08
#define ADS1262_CMD_STOP1    0x0A
#define ADS1262_CMD_RDATA1   0x12
#define ADS1262_CMD_SFOCAL1  0x19
#define ADS1262_CMD_RREG     0x20
#define ADS1262_CMD_WREG     0x40

// ─────────────────────────────────────────────
//  Registers
// ─────────────────────────────────────────────
#define ADS1262_REG_ID        0x00
#define ADS1262_REG_POWER     0x01
#define ADS1262_REG_INTERFACE 0x02
#define ADS1262_REG_MODE0     0x03
#define ADS1262_REG_MODE1     0x04
#define ADS1262_REG_MODE2     0x05
#define ADS1262_REG_INPMUX    0x06
#define ADS1262_REG_REFMUX    0x0F

// ─────────────────────────────────────────────
//  Register values
// ─────────────────────────────────────────────
#define ADS1262_POWER_ON      0x03
#define ADS1262_INTF_NONE     0x00
#define ADS1262_MODE0_CONT    0x00
#define ADS1262_MODE1_SINC1   0x00
#define ADS1262_BYPASS        0x80

// ── Data rates ────────────────────────────────
#define ADS1262_DR_20_SPS     0x03
#define ADS1262_DR_100_SPS    0x05
#define ADS1262_DR_400_SPS    0x07
#define ADS1262_DR_1200_SPS   0x09

// ── MUX: single-ended AINx vs AVSS ───────────
#define ADS1262_MUX_AIN0_AVSS 0x0B
#define ADS1262_MUX_AVSS_AVSS 0xBB   // zero-check

// ── Reference ─────────────────────────────────
#define ADS1262_REFMUX_INT25  0x00   // internal 2.5 V

// ─────────────────────────────────────────────
//  Result struct
// ─────────────────────────────────────────────
struct AdcResult {
    int32_t raw;
    float   voltage;
    bool    valid;
};

// ─────────────────────────────────────────────
//  Driver class
// ─────────────────────────────────────────────
class ADS1262 {
public:
    // Constructor — pass all hardware pins and optional SPI frequency / Vref
    ADS1262(int pinCS, int pinDRDY, int pinReset,
            int pinMOSI, int pinMISO, int pinSCK,
            uint32_t spiFreq = 2000000UL,
            float    vref    = 2.5f);

    // Initialise GPIO, SPI, reset chip, verify ID
    // Returns false if MISO is floating (ID == 0xFF)
    bool begin();

    // Write and verify all config registers, run zero-check + self-calibration,
    // then start continuous conversions.  Call once after begin().
    bool configure(uint8_t mux      = ADS1262_MUX_AIN0_AVSS,
                   uint8_t refmux   = ADS1262_REFMUX_INT25,
                   uint8_t dataRate = ADS1262_DR_1200_SPS);

    // Block until DRDY pulses, then return one sample
    AdcResult read();

    // ── Low-level access (public so callers can do ad-hoc reg reads) ──
    void    sendCmd(uint8_t cmd);
    void    writeReg(uint8_t reg, uint8_t val);
    uint8_t readReg(uint8_t reg);
    bool    writeVerify(uint8_t reg, uint8_t val, const char* label);

private:
    int         _pinCS, _pinDRDY, _pinReset;
    int         _pinMOSI, _pinMISO, _pinSCK;
    float       _vref;
    SPISettings _spiCfg;

    void    _csLo();
    void    _csHi();
    bool    _waitDRDY(uint32_t timeout_ms = 2000);
    int32_t _readRaw();
    void    _discard(int n);
    void    _zeroCheck();
    void    _selfCalibrate();
};
