#include "cytron_driver.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include <stdlib.h>

// 10-bit resolution → duty range 0–1023
#define LEDC_RESOLUTION  LEDC_TIMER_10_BIT
#define LEDC_MAX_DUTY    ((1u << 10) - 1)   // 1023
#define LEDC_FREQ_HZ     1000u              // 1 kHz — suitable for DC motors

bool cytron_init(cytron_t *dev)
{
    // ── Direction GPIO ──────────────────────────────────────────────────────
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << dev->pin_dir),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&io) != ESP_OK) return false;
    gpio_set_level(dev->pin_dir, 0);

    // ── LEDC timer ──────────────────────────────────────────────────────────
    ledc_timer_config_t timer_cfg = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_RESOLUTION,
        .timer_num       = dev->ledc_timer,
        .freq_hz         = LEDC_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    if (ledc_timer_config(&timer_cfg) != ESP_OK) return false;

    // ── LEDC channel ────────────────────────────────────────────────────────
    ledc_channel_config_t ch_cfg = {
        .gpio_num   = dev->pin_pwm,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = dev->ledc_channel,
        .timer_sel  = dev->ledc_timer,
        .duty       = 0,
        .hpoint     = 0,
    };
    if (ledc_channel_config(&ch_cfg) != ESP_OK) return false;

    return true;
}

void cytron_drive(cytron_t *dev, int8_t percent)
{
    if (percent >  100) percent =  100;
    if (percent < -100) percent = -100;

    bool     forward = (percent >= 0);
    uint32_t speed   = (uint32_t)abs((int)percent);

    gpio_set_level(dev->pin_dir, forward ? 1 : 0);

    uint32_t duty = speed * LEDC_MAX_DUTY / 100u;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, dev->ledc_channel, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, dev->ledc_channel);
}

void cytron_stop(cytron_t *dev)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, dev->ledc_channel, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, dev->ledc_channel);
}
