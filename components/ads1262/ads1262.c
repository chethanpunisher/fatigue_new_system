#include "ads1262.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <stdio.h>
#include <string.h>
#include <inttypes.h>

static const char *TAG = "ADS1262";

// ════════════════════════════════════════════════════════
//  Timing helpers
// ════════════════════════════════════════════════════════
static inline uint32_t millis_now(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static inline void delay_ms(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms ? ms : 1));
}

// ════════════════════════════════════════════════════════
//  CS helpers
// ════════════════════════════════════════════════════════
static void cs_lo(ads1262_t *dev)
{
    gpio_set_level(dev->pin_cs, 0);
    esp_rom_delay_us(2);
}

static void cs_hi(ads1262_t *dev)
{
    esp_rom_delay_us(2);
    gpio_set_level(dev->pin_cs, 1);
}

// ════════════════════════════════════════════════════════
//  SPI transfer — full-duplex, any length, DMA-disabled
// ════════════════════════════════════════════════════════
static void spi_xfer(ads1262_t *dev, const uint8_t *tx, uint8_t *rx, size_t len)
{
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length    = len * 8;
    t.tx_buffer = tx;
    t.rx_buffer = rx;
    spi_device_polling_transmit(dev->spi, &t);
}

// ════════════════════════════════════════════════════════
//  Public low-level API
// ════════════════════════════════════════════════════════
void ads1262_send_cmd(ads1262_t *dev, uint8_t cmd)
{
    cs_lo(dev);
    spi_xfer(dev, &cmd, NULL, 1);
    cs_hi(dev);
    delay_ms(2);
}

void ads1262_write_reg(ads1262_t *dev, uint8_t reg, uint8_t val)
{
    uint8_t tx[3] = { ADS1262_CMD_WREG | reg, 0x00, val };
    cs_lo(dev);
    spi_xfer(dev, tx, NULL, 3);
    cs_hi(dev);
    delay_ms(2);
}

uint8_t ads1262_read_reg(ads1262_t *dev, uint8_t reg)
{
    uint8_t tx[3] = { ADS1262_CMD_RREG | reg, 0x00, ADS1262_CMD_NOP };
    uint8_t rx[3] = { 0 };
    cs_lo(dev);
    spi_xfer(dev, tx, rx, 3);
    cs_hi(dev);
    delay_ms(2);
    return rx[2];
}

bool ads1262_write_verify(ads1262_t *dev, uint8_t reg, uint8_t val, const char *label)
{
    ads1262_write_reg(dev, reg, val);
    uint8_t rb = ads1262_read_reg(dev, reg);
    bool ok = (rb == val);
    printf("  %-12s %s  wrote=0x%02X  read=0x%02X\n",
           label, ok ? "OK  " : "FAIL", val, rb);
    return ok;
}

// ════════════════════════════════════════════════════════
//  DRDY ISR + semaphore-based wait
//  The main task blocks on xSemaphoreTake → IDLE0 runs freely
//  → task watchdog never starves.
// ════════════════════════════════════════════════════════
static void IRAM_ATTR drdy_isr_handler(void *arg)
{
    ads1262_t *dev = (ads1262_t *)arg;
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(dev->drdy_sem, &woken);
    portYIELD_FROM_ISR(woken);
}

static bool wait_drdy(ads1262_t *dev, uint32_t timeout_ms)
{
    // Step 1 — flush stale LOW: after each RDATA1 read the ADS1262 deasserts
    // DRDY (goes HIGH), but it may take a few µs.  Poll with vTaskDelay(1) so
    // IDLE0 gets CPU time and the task watchdog never starves.
    if (gpio_get_level(dev->pin_drdy) == 0) {
        uint32_t t = millis_now();
        while (gpio_get_level(dev->pin_drdy) == 0) {
            if (millis_now() - t > timeout_ms) {
                ESP_LOGE(TAG, "DRDY stuck LOW");
                return false;
            }
            vTaskDelay(1);   // yield — lets IDLE0 run and reset its WDT
        }
    }

    // Step 2 — wait for the next fresh falling edge via the ISR semaphore.
    // The main task blocks here, so IDLE0 runs freely between conversions.
    xSemaphoreTake(dev->drdy_sem, 0);   // drain any edge captured while we were reading
    if (xSemaphoreTake(dev->drdy_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        ESP_LOGE(TAG, "DRDY timeout — re-arming interrupt");
        gpio_intr_enable(dev->pin_drdy);  // re-arm in case edge was missed during SPI transfer
        xSemaphoreTake(dev->drdy_sem, 0); // drain any token that arrived during re-arm
        return false;
    }
    return true;
}

// ════════════════════════════════════════════════════════
//  Raw 4-byte read via RDATA1
// ════════════════════════════════════════════════════════
static int32_t read_raw(ads1262_t *dev)
{
    uint8_t tx[5] = { ADS1262_CMD_RDATA1, 0x00, 0x00, 0x00, 0x00 };
    uint8_t rx[5] = { 0 };
    cs_lo(dev);
    spi_xfer(dev, tx, rx, 5);
    cs_hi(dev);
    // rx[0] = don't-care (response to CMD byte)
    // rx[1..4] = MSB-first 32-bit sample
    return (int32_t)(((uint32_t)rx[1] << 24) | ((uint32_t)rx[2] << 16)
                   | ((uint32_t)rx[3] <<  8) |  (uint32_t)rx[4]);
}

static void discard_samples(ads1262_t *dev, int n)
{
    for (int i = 0; i < n; i++) {
        if (!wait_drdy(dev, 2000)) return;
        int32_t raw = read_raw(dev);
        printf("  [discard %d] raw=0x%08" PRIx32 "\n", i + 1, (uint32_t)raw);
    }
}

// ════════════════════════════════════════════════════════
//  Zero-check + self-calibration
// ════════════════════════════════════════════════════════
static void zero_check(ads1262_t *dev)
{
    printf("\n-- Zero-check (AVSS vs AVSS) --\n");
    ads1262_send_cmd(dev, ADS1262_CMD_STOP1);
    delay_ms(5);
    ads1262_write_reg(dev, ADS1262_REG_INPMUX, ADS1262_MUX_AVSS_AVSS);
    delay_ms(10);
    ads1262_send_cmd(dev, ADS1262_CMD_START1);
    discard_samples(dev, 2);
    if (!wait_drdy(dev, 2000)) return;
    int32_t raw = read_raw(dev);
    float v = ((float)raw / 2147483648.0f) * dev->vref;
    printf("  Zero: raw=0x%08" PRIx32 "  voltage=%.6fV  ", (uint32_t)raw, v);
    if (raw == (int32_t)0x80000000)
        printf("FAIL — check AVDD/INTREF\n");
    else if (raw > -5000000 && raw < 5000000)
        printf("PASS\n");
    else
        printf("WARN — offset present, calibration will correct it\n");
    ads1262_send_cmd(dev, ADS1262_CMD_STOP1);
    delay_ms(5);
}

static void self_calibrate(ads1262_t *dev)
{
    printf("-- Self offset calibration --\n");
    ads1262_write_reg(dev, ADS1262_REG_INPMUX, ADS1262_MUX_AVSS_AVSS);
    delay_ms(10);
    ads1262_send_cmd(dev, ADS1262_CMD_START1);
    delay_ms(10);
    ads1262_send_cmd(dev, ADS1262_CMD_SFOCAL1);
    printf("  Calibrating... ");
    fflush(stdout);
    uint32_t t = millis_now();
    // Wait for DRDY to go LOW (calibration in progress)
    while (gpio_get_level(dev->pin_drdy) == 1) {
        if (millis_now() - t > 5000) { printf("TIMEOUT\n"); return; }
        vTaskDelay(1);
    }
    // Wait for DRDY to return HIGH (calibration done)
    while (gpio_get_level(dev->pin_drdy) == 0) { vTaskDelay(1); }
    printf("done.\n");
    ads1262_send_cmd(dev, ADS1262_CMD_STOP1);
    delay_ms(10);
}

// ════════════════════════════════════════════════════════
//  Public API
// ════════════════════════════════════════════════════════
bool ads1262_begin(ads1262_t *dev)
{
    // CS and RESET as outputs, deasserted
    gpio_reset_pin(dev->pin_cs);
    gpio_set_direction(dev->pin_cs, GPIO_MODE_OUTPUT);
    gpio_set_level(dev->pin_cs, 1);

    gpio_reset_pin(dev->pin_reset);
    gpio_set_direction(dev->pin_reset, GPIO_MODE_OUTPUT);
    gpio_set_level(dev->pin_reset, 1);

    // DRDY as input with pull-up + falling-edge interrupt
    dev->drdy_sem = xSemaphoreCreateBinary();
    gpio_reset_pin(dev->pin_drdy);
    gpio_set_direction(dev->pin_drdy, GPIO_MODE_INPUT);
    gpio_set_pull_mode(dev->pin_drdy, GPIO_PULLUP_ONLY);
    gpio_set_intr_type(dev->pin_drdy, GPIO_INTR_NEGEDGE);
    // gpio_install_isr_service may already be called; ignore ESP_ERR_INVALID_STATE
    esp_err_t isr_err = gpio_install_isr_service(0);
    if (isr_err != ESP_OK && isr_err != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(isr_err);
    }
    gpio_isr_handler_add(dev->pin_drdy, drdy_isr_handler, dev);

    // Init SPI bus (SPI2 / HSPI)
    spi_bus_config_t buscfg = {
        .mosi_io_num   = dev->pin_mosi,
        .miso_io_num   = dev->pin_miso,
        .sclk_io_num   = dev->pin_sck,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_DISABLED));

    // Add device — SPI Mode 1 (CPOL=0, CPHA=1), software CS
    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = (int)dev->spi_freq,
        .mode           = 1,
        .spics_io_num   = -1,  // we drive CS manually
        .queue_size     = 1,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &devcfg, &dev->spi));

    // Hardware reset
    printf("Resetting...\n");
    gpio_set_level(dev->pin_reset, 0);  delay_ms(100);
    gpio_set_level(dev->pin_reset, 1);  delay_ms(500);

    // Read and verify ID register
    uint8_t id = ads1262_read_reg(dev, ADS1262_REG_ID);
    printf("ID = 0x%02X  ", id);
    if (id == 0xFF) {
        printf("MISO floating! Check wiring.\n");
        return false;
    } else if (id == 0x00) {
        printf("ADS1262 rev A. OK.\n");
    } else {
        printf("ADS1262 rev 0x%X. OK.\n", id & 0x0F);
    }
    return true;
}

bool ads1262_configure(ads1262_t *dev, uint8_t mux, uint8_t refmux, uint8_t gain, uint8_t data_rate)
{
    printf("\nConfiguring ADS1262...\n");
    ads1262_send_cmd(dev, ADS1262_CMD_STOP1);
    delay_ms(20);

    bool ok = true;
    ok &= ads1262_write_verify(dev, ADS1262_REG_POWER,     ADS1262_POWER_ON,            "POWER");
    ok &= ads1262_write_verify(dev, ADS1262_REG_INTERFACE, ADS1262_INTF_NONE,           "INTERFACE");
    ok &= ads1262_write_verify(dev, ADS1262_REG_MODE0,     ADS1262_MODE0_CONT,          "MODE0");
    ok &= ads1262_write_verify(dev, ADS1262_REG_MODE1,     ADS1262_MODE1_SINC1,         "MODE1");
    ok &= ads1262_write_verify(dev, ADS1262_REG_MODE2,     gain | data_rate,            "MODE2");
    ok &= ads1262_write_verify(dev, ADS1262_REG_INPMUX,    mux,                         "INPMUX");
    ok &= ads1262_write_verify(dev, ADS1262_REG_REFMUX,    refmux,                      "REFMUX");

    if (!ok) {
        printf("FATAL: Register mismatch. Check SPI wiring.\n");
        return false;
    }

    zero_check(dev);
    self_calibrate(dev);

    // Restore measurement MUX after calibration
    ads1262_write_reg(dev, ADS1262_REG_INPMUX, mux);
    delay_ms(50);

    ads1262_send_cmd(dev, ADS1262_CMD_START1);
    delay_ms(10);

    printf("Flushing pipeline...\n");
    discard_samples(dev, 3);

    printf("\nReady.\n");
    return true;
}

ads1262_result_t ads1262_read(ads1262_t *dev)
{
    ads1262_result_t r = { 0, 0.0f, false };
    if (!wait_drdy(dev, 2000)) return r;
    r.raw     = read_raw(dev);
    r.voltage = ((float)r.raw / 2147483648.0f) * dev->vref;
    r.valid   = true;
    return r;
}
