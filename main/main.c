#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "ads1262.h"
#include "adc_sample.h"
#include "loadcell_service.h"
#include "actuator_service.h"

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
//  Shared state
// ─────────────────────────────────────────────
#define QUEUE_LEN 32

static QueueHandle_t s_queue;
static ads1262_t     s_adc;

// ════════════════════════════════════════════════════════
//  ADC task — CPU0, priority 5
//  Blocks on every DRDY pulse and always pushes to queue.
//  loadcell_task decides what to do with each sample.
// ════════════════════════════════════════════════════════
static void adc_task(void *arg)
{
    int fail_count = 0;
    while (1) {
        ads1262_result_t r = ads1262_read(&s_adc);
        if (!r.valid) {
            if (++fail_count >= 3) {
                printf("[ADC] DRDY failures — restarting ADC\n");
                ads1262_send_cmd(&s_adc, ADS1262_CMD_STOP1);
                vTaskDelay(pdMS_TO_TICKS(20));
                ads1262_send_cmd(&s_adc, ADS1262_CMD_START1);
                vTaskDelay(pdMS_TO_TICKS(10));
                fail_count = 0;
            }
            continue;
        }
        fail_count = 0;
        sample_t s = { .raw = r.raw, .voltage = r.voltage };
        xQueueSend(s_queue, &s, 0);   // drop if full — never stall ADC timing
    }
}

// ════════════════════════════════════════════════════════
//  Console task — CPU1, priority 3
//  Reads UART0 (CP2102) and routes commands to loadcell_task
//  and actuator_task.
//
//  Load cell commands:
//    RD            — start weight + voltage display
//    STOP          — stop display
//    CAL           — begin 2-step calibration
//    OK            — confirm current calibration step
//    KWV - <kg>    — enter known weight  (e.g. KWV - 120.0)
//
//  Actuator commands:
//    PA+ <speed>   — pressure actuator extend  (speed 1–100 %)
//    PA- <speed>   — pressure actuator retract (speed 1–100 %)
//    PA STOP       — stop pressure actuator
//    FA+ <speed>   — flow actuator extend      (speed 1–100 %)
//    FA- <speed>   — flow actuator retract     (speed 1–100 %)
//    FA STOP       — stop flow actuator
//    ACT STOP      — stop ALL actuators
//
//  Piston direction commands (GPIO25/GPIO26 — safety interlocked):
//    PISTON UP     — GPIO25=HIGH  GPIO26=LOW
//    PISTON DOWN   — GPIO25=LOW   GPIO26=HIGH
//    PISTON STOP   — GPIO25=LOW   GPIO26=LOW  (neutral / safe state)
// ════════════════════════════════════════════════════════
static void console_task(void *arg)
{
    // Install interrupt-driven UART0 driver (RX only).
    // TX continues via the low-level VFS path used by printf.
    esp_err_t err = uart_driver_install(UART_NUM_0, 512, 0, 0, NULL, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(err);

    printf("Load cell commands:\n");
    printf("  RD            - start weight display\n");
    printf("  STOP          - stop display\n");
    printf("  CAL           - begin 2-step calibration\n");
    printf("  OK            - confirm calibration step\n");
    printf("  KWV - <kg>    - enter known weight (e.g. KWV - 120.0)\n\n");
    printf("Actuator commands:\n");
    printf("  PA+ <speed>   - pressure actuator extend  (1-100%%)\n");
    printf("  PA- <speed>   - pressure actuator retract (1-100%%)\n");
    printf("  PA STOP       - stop pressure actuator\n");
    printf("  FA+ <speed>   - flow actuator extend      (1-100%%)\n");
    printf("  FA- <speed>   - flow actuator retract     (1-100%%)\n");
    printf("  FA STOP       - stop flow actuator\n");
    printf("  ACT STOP      - stop ALL actuators\n\n");
    printf("Piston direction commands:\n");
    printf("  PISTON UP     - GPIO25=HIGH GPIO26=LOW  (up direction)\n");
    printf("  PISTON DOWN   - GPIO25=LOW  GPIO26=HIGH (down direction)\n");
    printf("  PISTON STOP   - GPIO25=LOW  GPIO26=LOW  (neutral/safe)\n\n");

    char          line[48];
    int           pos   = 0;
    QueueHandle_t lc_q  = loadcell_cmd_queue();
    QueueHandle_t act_q = actuator_cmd_queue();

    for (;;) {
        uint8_t ch;
        if (uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(200)) <= 0)
            continue;

        if (ch == '\r') continue;   // ignore CR in CR+LF pairs

        if (ch == '\n') {
            line[pos] = '\0';
            pos = 0;

            // ── Load cell commands ───────────────────────────────────────
            lc_cmd_t lc = { .value = 0.0f };

            if (strcmp(line, "RD") == 0) {
                lc.type = LC_CMD_RD;
                xQueueSend(lc_q, &lc, pdMS_TO_TICKS(100));

            } else if (strcmp(line, "STOP") == 0) {
                lc.type = LC_CMD_STOP;
                xQueueSend(lc_q, &lc, pdMS_TO_TICKS(100));

            } else if (strcmp(line, "CAL") == 0) {
                lc.type = LC_CMD_CAL;
                xQueueSend(lc_q, &lc, pdMS_TO_TICKS(100));

            } else if (strcmp(line, "OK") == 0) {
                lc.type = LC_CMD_OK;
                xQueueSend(lc_q, &lc, pdMS_TO_TICKS(100));

            } else if (sscanf(line, "KWV - %f", &lc.value) == 1) {
                lc.type = LC_CMD_KWV;
                xQueueSend(lc_q, &lc, pdMS_TO_TICKS(100));

            // ── Actuator commands ────────────────────────────────────────
            } else {
                act_cmd_t ac = { .speed = 0 };
                unsigned int spd = 0;

                if (sscanf(line, "PA+ %u", &spd) == 1) {
                    ac.type  = ACT_CMD_EXTEND;
                    ac.id    = ACT_PRESSURE;
                    ac.speed = (uint8_t)spd;
                    xQueueSend(act_q, &ac, pdMS_TO_TICKS(100));

                } else if (sscanf(line, "PA- %u", &spd) == 1) {
                    ac.type  = ACT_CMD_RETRACT;
                    ac.id    = ACT_PRESSURE;
                    ac.speed = (uint8_t)spd;
                    xQueueSend(act_q, &ac, pdMS_TO_TICKS(100));

                } else if (strcmp(line, "PA STOP") == 0) {
                    ac.type = ACT_CMD_STOP;
                    ac.id   = ACT_PRESSURE;
                    xQueueSend(act_q, &ac, pdMS_TO_TICKS(100));

                } else if (sscanf(line, "FA+ %u", &spd) == 1) {
                    ac.type  = ACT_CMD_EXTEND;
                    ac.id    = ACT_FLOW;
                    ac.speed = (uint8_t)spd;
                    xQueueSend(act_q, &ac, pdMS_TO_TICKS(100));

                } else if (sscanf(line, "FA- %u", &spd) == 1) {
                    ac.type  = ACT_CMD_RETRACT;
                    ac.id    = ACT_FLOW;
                    ac.speed = (uint8_t)spd;
                    xQueueSend(act_q, &ac, pdMS_TO_TICKS(100));

                } else if (strcmp(line, "FA STOP") == 0) {
                    ac.type = ACT_CMD_STOP;
                    ac.id   = ACT_FLOW;
                    xQueueSend(act_q, &ac, pdMS_TO_TICKS(100));

                } else if (strcmp(line, "ACT STOP") == 0) {
                    ac.type = ACT_CMD_STOP_ALL;
                    xQueueSend(act_q, &ac, pdMS_TO_TICKS(100));

                } else if (strcmp(line, "PISTON UP") == 0) {
                    ac.type = ACT_CMD_PISTON_UP;
                    xQueueSend(act_q, &ac, pdMS_TO_TICKS(100));

                } else if (strcmp(line, "PISTON DOWN") == 0) {
                    ac.type = ACT_CMD_PISTON_DOWN;
                    xQueueSend(act_q, &ac, pdMS_TO_TICKS(100));

                } else if (strcmp(line, "PISTON STOP") == 0) {
                    ac.type = ACT_CMD_PISTON_NEUTRAL;
                    xQueueSend(act_q, &ac, pdMS_TO_TICKS(100));
                }
            }

        } else if (pos < (int)sizeof(line) - 1) {
            line[pos++] = (char)ch;
        }
    }
}

// ════════════════════════════════════════════════════════
//  app_main — init ADS1262, create queue, launch tasks
// ════════════════════════════════════════════════════════
void app_main(void)
{
    s_adc = (ads1262_t){
        .pin_cs    = PIN_CS,
        .pin_drdy  = PIN_DRDY,
        .pin_reset = PIN_RESET,
        .pin_mosi  = PIN_MOSI,
        .pin_miso  = PIN_MISO,
        .pin_sck   = PIN_SCK,
        .spi_freq  = 2000000UL,
        .vref      = 5.0f,
    };

    printf("=== ADS1262 Load Cell Scale — ESP32 ===\n\n");

    if (!ads1262_begin(&s_adc)) {
        printf("FATAL: ADS1262 init failed.\n");
        while (1);
    }

    if (!ads1262_configure(&s_adc,
                           ADS1262_MUX_AIN0_AIN1,
                           ADS1262_REFMUX_AVDD_AVSS,
                           ADS1262_GAIN_16,
                           ADS1262_DR_1200_SPS)) {
        printf("FATAL: Config failed.\n");
        while (1);
    }

    printf("Input range    : 0-5.0 V (AVDD reference via REFMUX RMUP=AVDD, RMUN=AVSS)\n");
    printf("ADC task       : CPU0 @ 1200 SPS\n");
    printf("Loadcell task  : CPU1 @ 100 Hz display + calibration\n");
    printf("Actuator task  : CPU0 — pressure (DIR27/PWM14) + flow (DIR12/PWM13)\n");
    printf("Console task   : CPU1 — UART0 command input\n\n");

    s_queue = xQueueCreate(QUEUE_LEN, sizeof(sample_t));

    loadcell_init(s_queue);
    actuator_service_init();

    xTaskCreatePinnedToCore(adc_task,      "adc",      4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(loadcell_task, "loadcell", 4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(actuator_task, "actuator", 3072, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(console_task,  "console",  3072, NULL, 3, NULL, 1);
}
