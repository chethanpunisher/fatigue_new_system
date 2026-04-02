#include "loadcell_service.h"
#include "adc_sample.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>
#include <math.h>

// ─────────────────────────────────────────────
//  Calibration constants
// ─────────────────────────────────────────────
#define CAL_SAMPLES  200   // samples averaged per step (~167 ms @ 1200 SPS)

// ─────────────────────────────────────────────
//  Internal state machine
// ─────────────────────────────────────────────
typedef enum {
    LS_IDLE,               // waiting for a command
    LS_RUNNING,            // printing voltage + weight at 100 Hz
    LS_CAL_WAIT_UNLOAD,    // waiting for user to remove load and type OK
    LS_CAL_ZERO_CAPTURE,   // averaging CAL_SAMPLES for zero offset
    LS_CAL_WAIT_LOAD,      // waiting for user to place load and enter KWV
    LS_CAL_SPAN_CAPTURE,   // averaging CAL_SAMPLES for span reading
    LS_CAL_DONE,           // calibration complete, waiting for RD
} lc_state_t;

// ─────────────────────────────────────────────
//  Module-level variables
// ─────────────────────────────────────────────
static QueueHandle_t s_adc_q;
static QueueHandle_t s_cmd_q;

static lc_state_t s_state       = LS_IDLE;
static float      s_offset_v    = 0.0f;   // zero-load voltage
static float      s_scale_kgv   = 1.0f;   // scale factor  [kg / V]
static bool       s_calibrated  = false;

static double     s_cal_sum;              // accumulator for calibration averaging
static int        s_cal_count;
static float      s_known_kg;             // user-entered known weight

// ════════════════════════════════════════════════════════
//  Command handler (called inside loadcell_task)
// ════════════════════════════════════════════════════════
static void handle_cmd(const lc_cmd_t *cmd)
{
    sample_t tmp;

    switch (cmd->type) {

        case LC_CMD_RD:
            s_state = LS_RUNNING;
            if (s_calibrated)
                printf("\nWeight reading started.  "
                       "Zero=%.6fV  Scale=%.4f kg/V\n",
                       s_offset_v, s_scale_kgv);
            else
                printf("\nReading started (not calibrated — showing voltage only).\n");
            break;

        case LC_CMD_STOP:
            s_state = LS_IDLE;
            printf("\nReading stopped.\n");
            break;

        case LC_CMD_CAL:
            s_state = LS_CAL_WAIT_UNLOAD;
            printf("\n--- Calibration ---\n"
                   "Step 1: Remove ALL load from the scale, then type 'OK'.\n");
            break;

        case LC_CMD_OK:
            if (s_state == LS_CAL_WAIT_UNLOAD) {
                // Flush stale samples so we average only fresh ones
                while (xQueueReceive(s_adc_q, &tmp, 0) == pdTRUE) {}
                s_cal_sum   = 0.0;
                s_cal_count = 0;
                s_state     = LS_CAL_ZERO_CAPTURE;
                printf("Capturing zero offset (%d samples)...\n", CAL_SAMPLES);
            } else {
                printf("Nothing to confirm right now.\n");
            }
            break;

        case LC_CMD_KWV:
            if (s_state == LS_CAL_WAIT_LOAD) {
                s_known_kg = cmd->value;
                // Flush stale samples so we average only fresh ones
                while (xQueueReceive(s_adc_q, &tmp, 0) == pdTRUE) {}
                s_cal_sum   = 0.0;
                s_cal_count = 0;
                s_state     = LS_CAL_SPAN_CAPTURE;
                printf("Known weight: %.3f kg — capturing span (%d samples)...\n",
                       s_known_kg, CAL_SAMPLES);
            } else {
                printf("Not in load-entry calibration step.\n");
            }
            break;
    }
}

// ════════════════════════════════════════════════════════
//  Zero-offset capture
// ════════════════════════════════════════════════════════
static void process_zero_sample(float v)
{
    s_cal_sum += (double)v;
    if (++s_cal_count < CAL_SAMPLES) return;

    s_offset_v = (float)(s_cal_sum / CAL_SAMPLES);
    printf("\nZero offset captured : %.6f V\n", s_offset_v);
    printf("Step 2: Place the KNOWN load, then enter  'KWV - <kg>'\n"
           "        e.g.  KWV - 120.0\n");
    s_state = LS_CAL_WAIT_LOAD;
}

// ════════════════════════════════════════════════════════
//  Span capture + scale factor calculation
// ════════════════════════════════════════════════════════
static void process_span_sample(float v)
{
    s_cal_sum += (double)v;
    if (++s_cal_count < CAL_SAMPLES) return;

    float span_v  = (float)(s_cal_sum / CAL_SAMPLES);
    float delta   = span_v - s_offset_v;

    if (fabsf(delta) < 1e-7f) {
        printf("\nERROR: span delta nearly zero (%.9f V).\n"
               "Check load cell wiring or use a larger test weight.\n", delta);
        s_state = LS_IDLE;
        return;
    }

    s_scale_kgv  = s_known_kg / delta;
    s_calibrated = true;
    s_state      = LS_CAL_DONE;

    printf("\n--- Calibration complete ---\n");
    printf("  Zero voltage  : %.6f V\n",    s_offset_v);
    printf("  Span voltage  : %.6f V\n",    span_v);
    printf("  Span delta    : %.6f V\n",    delta);
    printf("  Known weight  : %.3f kg\n",   s_known_kg);
    printf("  Scale factor  : %.4f kg/V\n", s_scale_kgv);
    printf("\nType 'RD' to start weighing.\n");
}

// ════════════════════════════════════════════════════════
//  Public API
// ════════════════════════════════════════════════════════
void loadcell_init(QueueHandle_t adc_queue)
{
    s_adc_q = adc_queue;
    s_cmd_q = xQueueCreate(8, sizeof(lc_cmd_t));
}

QueueHandle_t loadcell_cmd_queue(void)
{
    return s_cmd_q;
}

// ════════════════════════════════════════════════════════
//  loadcell_task — CPU1, priority 4
//  Drains ADC queue, applies calibration, prints at 100 Hz.
//  Handles the calibration state machine.
// ════════════════════════════════════════════════════════
void loadcell_task(void *arg)
{
    sample_t s;
    lc_cmd_t cmd;
    int64_t  print_t0 = esp_timer_get_time();
    int64_t  sps_t0   = esp_timer_get_time();
    uint32_t sps_cnt  = 0;

    for (;;) {
        // ── Check command queue (non-blocking) ──────────────────────────────
        while (xQueueReceive(s_cmd_q, &cmd, 0) == pdTRUE)
            handle_cmd(&cmd);

        // ── Drain one ADC sample (50 ms timeout keeps cmd-check responsive) ─
        if (xQueueReceive(s_adc_q, &s, pdMS_TO_TICKS(50)) != pdTRUE) continue;

        // ── Dispatch by state ───────────────────────────────────────────────
        switch (s_state) {

            // ── Normal output ──────────────────────────────────────────────
            case LS_RUNNING: {
                int64_t now = esp_timer_get_time();
                sps_cnt++;

                // SPS report every second
                if (now - sps_t0 >= 1000000LL) {
                    uint32_t sps = (uint32_t)((uint64_t)sps_cnt * 1000000ULL
                                              / (uint64_t)(now - sps_t0));
                    printf("[SPS: %" PRIu32 "]\n", sps);
                    sps_cnt = 0;
                    sps_t0  = now;
                }

                // Print at ~100 Hz (every 10 ms)
                if (now - print_t0 >= 100000LL) {
                    print_t0 = now;

                    const char *clip =
                        (s.raw == (int32_t)0x7FFFFFFF) ? "[+CLIP]  " :
                        (s.raw == (int32_t)0x80000000) ? "[-CLIP]  " : "";

                    if (s_calibrated) {
                        float kg = (s.voltage - s_offset_v) * s_scale_kgv;
                        printf("%s%.5fV  %.3f kg\n", clip, s.voltage, kg);
                    } else {
                        printf("%s%.5fV  (not calibrated)\n", clip, s.voltage);
                    }
                }
                break;
            }

            // ── Calibration capture ────────────────────────────────────────
            case LS_CAL_ZERO_CAPTURE:
                process_zero_sample(s.voltage);
                break;

            case LS_CAL_SPAN_CAPTURE:
                process_span_sample(s.voltage);
                break;

            // ── All other states: discard sample ──────────────────────────
            default:
                break;
        }
    }
}
