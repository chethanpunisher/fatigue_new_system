#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "driver/spi_master.h"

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
#define ADS1262_PGA_BYPASS    0x80   // MODE2 bit7: bypass PGA entirely

// ── PGA Gain — MODE2 bits [6:4] ──────────────
//  BYPASS must be 0 for these to take effect
#define ADS1262_GAIN_1        0x00   //  1 V/V
#define ADS1262_GAIN_2        0x10   //  2 V/V
#define ADS1262_GAIN_4        0x20   //  4 V/V
#define ADS1262_GAIN_8        0x30   //  8 V/V
#define ADS1262_GAIN_16       0x40   // 16 V/V
#define ADS1262_GAIN_32       0x50   // 32 V/V

// ── Data rates ────────────────────────────────
#define ADS1262_DR_20_SPS     0x03
#define ADS1262_DR_100_SPS    0x05
#define ADS1262_DR_400_SPS    0x07
#define ADS1262_DR_1200_SPS   0x09

// ── MUX: INPMUX[7:4]=MUXP, INPMUX[3:0]=MUXN ─
//  AINx codes: 0=AIN0 1=AIN1 … 0xA=AINCOM 0xB=AVSS
#define ADS1262_MUX_AIN0_AIN1 0x01   // differential AIN0(+) / AIN1(−)
#define ADS1262_MUX_AIN0_AVSS 0x0B   // single-ended AIN0 vs AVSS
#define ADS1262_MUX_AVSS_AVSS 0xBB   // zero-check

// ── Reference ─────────────────────────────────
//  REFMUX[5:3] = RMUP,  REFMUX[2:0] = RMUN
#define ADS1262_REFMUX_INT25      0x00   // RMUP=internal 2.5V  RMUN=internal 2.5V
#define ADS1262_REFMUX_AVDD_AVSS  0x24   // RMUP=AVDD (5V)      RMUN=AVSS

// ─────────────────────────────────────────────
//  Result struct
// ─────────────────────────────────────────────
typedef struct {
    int32_t raw;
    float   voltage;
    bool    valid;
} ads1262_result_t;

// ─────────────────────────────────────────────
//  Device handle — fill pin fields before calling begin()
// ─────────────────────────────────────────────
typedef struct {
    int      pin_cs;
    int      pin_drdy;
    int      pin_reset;
    int      pin_mosi;
    int      pin_miso;
    int      pin_sck;
    uint32_t spi_freq;   // Hz, default 2 000 000
    float    vref;       // V,  default 2.5
    // --- private, filled by ads1262_begin() ---
    spi_device_handle_t  spi;
    SemaphoreHandle_t    drdy_sem;
} ads1262_t;

// ─────────────────────────────────────────────
//  Public API
// ─────────────────────────────────────────────

// Init GPIO, SPI bus, reset chip, verify ID.
// Returns false if MISO is floating (ID == 0xFF).
bool ads1262_begin(ads1262_t *dev);

// Write + verify all config registers, run zero-check + self-calibration,
// then start continuous conversions.  Call once after ads1262_begin().
bool ads1262_configure(ads1262_t *dev,
                       uint8_t mux,       // e.g. ADS1262_MUX_AIN0_AVSS
                       uint8_t refmux,    // e.g. ADS1262_REFMUX_AVDD_AVSS
                       uint8_t gain,      // e.g. ADS1262_GAIN_16  or ADS1262_PGA_BYPASS
                       uint8_t data_rate);// e.g. ADS1262_DR_1200_SPS

// Block until DRDY pulses, then return one sample.
ads1262_result_t ads1262_read(ads1262_t *dev);

// ── Low-level access ──────────────────────────
void    ads1262_send_cmd(ads1262_t *dev, uint8_t cmd);
void    ads1262_write_reg(ads1262_t *dev, uint8_t reg, uint8_t val);
uint8_t ads1262_read_reg(ads1262_t *dev, uint8_t reg);
bool    ads1262_write_verify(ads1262_t *dev, uint8_t reg, uint8_t val, const char *label);
