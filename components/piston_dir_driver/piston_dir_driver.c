#include "piston_dir_driver.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>

static piston_dir_t s_current = PISTON_NEUTRAL;

// ─────────────────────────────────────────────────────────────────────────────
//  Internal helper — unconditionally force both outputs LOW.
//  Called every time before any direction is applied.
// ─────────────────────────────────────────────────────────────────────────────
static void _force_neutral(void)
{
    // Write LOW to both pins individually.
    // Both are set LOW before either is set HIGH — this is the core safety rule.
    gpio_set_level(PISTON_PIN_A, 0);
    gpio_set_level(PISTON_PIN_B, 0);
}

// ─────────────────────────────────────────────────────────────────────────────
//  Public API
// ─────────────────────────────────────────────────────────────────────────────
bool piston_dir_init(void)
{
    // Force outputs LOW at the register level BEFORE configuring as outputs
    // so the GPIO never glitches HIGH during init.
    gpio_set_level(PISTON_PIN_A, 0);
    gpio_set_level(PISTON_PIN_B, 0);

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PISTON_PIN_A) | (1ULL << PISTON_PIN_B),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&io) != ESP_OK) return false;

    // Confirm both LOW after configuration
    _force_neutral();
    s_current = PISTON_NEUTRAL;

    printf("[PISTON] Initialised — GPIO%d & GPIO%d both LOW (NEUTRAL)\n",
           PISTON_PIN_A, PISTON_PIN_B);
    return true;
}

void piston_dir_set(piston_dir_t dir)
{
    if (dir == s_current) return;   // nothing to do

    // ── Step 1: deenergise both outputs (NEUTRAL) ─────────────────────────
    _force_neutral();
    s_current = PISTON_NEUTRAL;

    // ── Step 2: interlock delay — let solenoid/valve fully release ────────
    vTaskDelay(pdMS_TO_TICKS(PISTON_INTERLOCK_MS));

    // ── Step 3: apply new direction ───────────────────────────────────────
    switch (dir) {

        case PISTON_UP:
            // GPIO25 HIGH, GPIO26 stays LOW (already confirmed by _force_neutral)
            gpio_set_level(PISTON_PIN_A, 1);
            s_current = PISTON_UP;
            printf("[PISTON] UP   — GPIO%d=HIGH  GPIO%d=LOW\n",
                   PISTON_PIN_A, PISTON_PIN_B);
            break;

        case PISTON_DOWN:
            // GPIO26 HIGH, GPIO25 stays LOW (already confirmed by _force_neutral)
            gpio_set_level(PISTON_PIN_B, 1);
            s_current = PISTON_DOWN;
            printf("[PISTON] DOWN — GPIO%d=LOW   GPIO%d=HIGH\n",
                   PISTON_PIN_A, PISTON_PIN_B);
            break;

        case PISTON_NEUTRAL:
            // already neutral from Step 1
            printf("[PISTON] NEUTRAL — GPIO%d=LOW  GPIO%d=LOW\n",
                   PISTON_PIN_A, PISTON_PIN_B);
            break;
    }
}

piston_dir_t piston_dir_get(void)
{
    return s_current;
}
