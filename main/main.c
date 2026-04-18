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
#include "step_logger.h"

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
//  SINE frequency limits
// ─────────────────────────────────────────────
#define FREQ_MIN_HZ  0.1f
#define FREQ_MAX_HZ  5.0f

// ─────────────────────────────────────────────
//  Shared state
// ─────────────────────────────────────────────
#define QUEUE_LEN 32

static QueueHandle_t s_queue;
static ads1262_t     s_adc;

// ════════════════════════════════════════════════════════
//  ADC task — CPU0, priority 5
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
        xQueueSend(s_queue, &s, 0);
    }
}

// ════════════════════════════════════════════════════════
//  Console task — CPU1, priority 3
//
//  Original commands (unchanged):
//    RD, STOP, CAL, OK, KWV - <kg>
//    PA+/PA-/PA STOP, FA+/FA-/FA STOP, ACT STOP
//    PISTON UP/DOWN/STOP
//
//  New PID / fatigue testing commands:
//    SINE f Fm A       Start sine: freq=f Hz, mean=Fm kg, amp=A kg
//    ESTOP             Immediate stop — all outputs off, piston neutral
//    SET_KP val        Proportional gain
//    SET_KI val        Integral gain
//    SET_KD val        Derivative gain
//    SET_KFF val       Feedforward gain
//    SET_BIAS val      Flow bias duty %
//    SET_FMAX val      Force safety limit (kg)
//    SET_FLOW val      Open-loop flow at val% (only when PID disabled)
//    SET_PRES val      Pressure solenoid duty %
//    STEP_START        Begin step-response burst capture (1200 Hz)
//    STEP_STOP         Stop burst capture
//    DUMP              Stream captured CSV over UART
//    STATUS            Print current gains, setpoint, actual, state
// ════════════════════════════════════════════════════════
static void console_task(void *arg)
{
    esp_err_t err = uart_driver_install(UART_NUM_0, 512, 0, 0, NULL, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(err);

    printf("Load cell commands:\n");
    printf("  RD            - start weight display\n");
    printf("  STOP          - stop display (or graceful stop if sine running)\n");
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
    printf("PID / fatigue testing commands:\n");
    printf("  SINE f Fm A   - start sine: freq=f Hz, mean=Fm kg, amp=A kg\n");
    printf("  ESTOP         - immediate stop, all outputs off\n");
    printf("  SET_KP/KI/KD/KFF/BIAS/FMAX/FLOW/PRES <val>\n");
    printf("  STEP_START / STEP_STOP / DUMP\n");
    printf("  STATUS\n\n");

    char          line[64];
    int           pos   = 0;
    QueueHandle_t lc_q  = loadcell_cmd_queue();
    QueueHandle_t act_q = actuator_cmd_queue();

    for (;;) {
        uint8_t ch;
        if (uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(200)) <= 0)
            continue;

        if (ch == '\r') continue;

        if (ch == '\n') {
            line[pos] = '\0';
            pos = 0;

            // ════════════════════════════════════════════════════════
            //  ESTOP — fastest path, checked before all other parsing
            // ════════════════════════════════════════════════════════
            if (strcmp(line, "ESTOP") == 0) {
                g_pid_enabled = false;
                cytron_stop(&g_flow_dev);
                cytron_stop(&g_pres_dev);
                piston_dir_set(PISTON_NEUTRAL);
                sine_gen_stop(&s_sine);
                pid_reset(&s_pid);
                printf("ACK ESTOP\n");
                continue;
            }

            // ════════════════════════════════════════════════════════
            //  Load cell commands
            // ════════════════════════════════════════════════════════
            lc_cmd_t lc = { .value = 0.0f };

            if (strcmp(line, "RD") == 0) {
                lc.type = LC_CMD_RD;
                xQueueSend(lc_q, &lc, pdMS_TO_TICKS(100));

            } else if (strcmp(line, "STOP") == 0) {
                // If sine is running → graceful ramp-down; otherwise normal stop
                if (g_pid_enabled || sine_gen_is_running(&s_sine)) {
                    sine_gen_stop(&s_sine);
                    printf("ACK STOP\n");
                } else {
                    lc.type = LC_CMD_STOP;
                    xQueueSend(lc_q, &lc, pdMS_TO_TICKS(100));
                }

            } else if (strcmp(line, "CAL") == 0) {
                lc.type = LC_CMD_CAL;
                xQueueSend(lc_q, &lc, pdMS_TO_TICKS(100));

            } else if (strcmp(line, "OK") == 0) {
                lc.type = LC_CMD_OK;
                xQueueSend(lc_q, &lc, pdMS_TO_TICKS(100));

            } else if (sscanf(line, "KWV - %f", &lc.value) == 1) {
                lc.type = LC_CMD_KWV;
                xQueueSend(lc_q, &lc, pdMS_TO_TICKS(100));

            } else if (sscanf(line, "SET_CAL %f %f", &lc.value, &lc.value2) == 2) {
                lc.type = LC_CMD_SET_CAL;
                xQueueSend(lc_q, &lc, pdMS_TO_TICKS(100));

            // ════════════════════════════════════════════════════════
            //  PID / fatigue testing commands
            // ════════════════════════════════════════════════════════
            } else if (strcmp(line, "STATUS") == 0) {
                printf("STATUS kp=%.6f ki=%.6f kd=%.6f kff=%.6f bias=%.1f fmax=%.1f\n",
                       g_kp, g_ki, g_kd, g_kff, g_flow_bias, g_force_limit_kg);
                printf("STATUS fc=%.3f fa=%.3f fl=%.1f pr=%.1f st=%s cy=%" PRIu32 "\n",
                       g_force_cmd_kg, g_force_actual_kg, g_flow_duty_pct, g_pres_duty,
                       g_pid_enabled ? "RUN" :
                       (s_sine.state == SINE_RAMP_UP   ? "RAMP_UP"   :
                       (s_sine.state == SINE_RAMP_DOWN ? "RAMP_DOWN" : "IDLE")),
                       s_sine.cycle_count);

            } else if (strcmp(line, "STEP_START") == 0) {
                step_logger_start();
                printf("ACK STEP_START\n");

            } else if (strcmp(line, "STEP_STOP") == 0) {
                step_logger_stop();
                printf("ACK STEP_STOP\n");

            } else if (strcmp(line, "DUMP") == 0) {
                step_logger_dump();   // streams CSV + DUMP_END

            } else {
                float val = 0.0f;

                if (sscanf(line, "SET_KP %f", &val) == 1) {
                    g_kp = val;
                    printf("ACK SET_KP\n");

                } else if (sscanf(line, "SET_KI %f", &val) == 1) {
                    g_ki = val;
                    printf("ACK SET_KI\n");

                } else if (sscanf(line, "SET_KD %f", &val) == 1) {
                    g_kd = val;
                    printf("ACK SET_KD\n");

                } else if (sscanf(line, "SET_KFF %f", &val) == 1) {
                    g_kff = val;
                    printf("ACK SET_KFF\n");

                } else if (sscanf(line, "SET_BIAS %f", &val) == 1) {
                    g_flow_bias = val;
                    printf("ACK SET_BIAS\n");

                } else if (sscanf(line, "SET_FMAX %f", &val) == 1) {
                    g_force_limit_kg = val;
                    printf("ACK SET_FMAX\n");

                } else if (sscanf(line, "SET_FLOW %f", &val) == 1) {
                    if (g_pid_enabled) {
                        printf("NACK SET_FLOW PID_RUNNING\n");
                    } else {
                        if (val < 0.0f)   val = 0.0f;
                        if (val > 100.0f) val = 100.0f;
                        cytron_drive(&g_flow_dev, (int8_t)val);
                        printf("ACK SET_FLOW\n");
                    }

                } else if (sscanf(line, "SET_PRES %f", &val) == 1) {
                    g_pres_duty = val;
                    if (g_pid_enabled) {
                        cytron_drive(&g_pres_dev, (int8_t)g_pres_duty);
                    }
                    printf("ACK SET_PRES\n");

                } else {
                    float freq = 0.0f, f_mean = 0.0f, amp = 0.0f;
                    if (sscanf(line, "SINE %f %f %f", &freq, &f_mean, &amp) == 3) {
                        if ((f_mean - amp) <= 0.0f) {
                            printf("NACK SINE R_RATIO_INVALID\n");
                        } else if (freq < FREQ_MIN_HZ || freq > FREQ_MAX_HZ) {
                            printf("NACK SINE FREQ_OUT_OF_RANGE\n");
                        } else {
                            pid_reset(&s_pid);
                            sine_gen_start(&s_sine, freq, f_mean, amp);
                            cytron_drive(&g_pres_dev, (int8_t)g_pres_duty);
                            g_pid_enabled = true;
                            printf("ACK SINE\n");
                        }

                    // ════════════════════════════════════════════════════
                    //  Actuator commands (manual, existing)
                    // ════════════════════════════════════════════════════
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
                }
            }

        } else if (pos < (int)sizeof(line) - 1) {
            line[pos++] = (char)ch;
        }
    }
}

// ════════════════════════════════════════════════════════
//  app_main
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
    printf("Loadcell task  : CPU1 @ 100 Hz display + 1200 Hz PID\n");
    printf("Actuator task  : CPU0 — pressure (DIR27/PWM14) + flow (DIR12/PWM13)\n");
    printf("Console task   : CPU1 — UART0 command input\n\n");

    s_queue = xQueueCreate(QUEUE_LEN, sizeof(sample_t));

    // loadcell_init() initialises cytron devices + PID + sine + step_logger
    loadcell_init(s_queue);
    // actuator_service_init() initialises piston direction GPIO only
    actuator_service_init();

    xTaskCreatePinnedToCore(adc_task,      "adc",      4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(loadcell_task, "loadcell", 4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(actuator_task, "actuator", 3072, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(console_task,  "console",  3072, NULL, 3, NULL, 1);
}
