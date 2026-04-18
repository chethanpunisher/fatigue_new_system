#include "loadcell_service.h"
#include "adc_sample.h"
#include "cytron_driver.h"
#include "pid.h"
#include "sine_gen.h"
#include "step_logger.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>
#include <math.h>

// ─────────────────────────────────────────────
//  Cytron pin assignments (owned here for PID control)
// ─────────────────────────────────────────────
#define PRESSURE_PIN_DIR   27
#define PRESSURE_PIN_PWM   14
#define FLOW_PIN_DIR       12
#define FLOW_PIN_PWM       13

// ─────────────────────────────────────────────
//  Display / telemetry sub-sampling
// ─────────────────────────────────────────────
#define DISPLAY_DIVIDER    12   // 1200/12 = 100 Hz
#define TELEMETRY_DIVIDER  12   // 1200/12 = 100 Hz

// ─────────────────────────────────────────────
//  Calibration constants
// ─────────────────────────────────────────────
#define CAL_SAMPLES  200   // samples averaged per step (~167 ms @ 1200 SPS)

// ─────────────────────────────────────────────
//  Global cytron handles (externed in loadcell_service.h)
// ─────────────────────────────────────────────
cytron_t g_flow_dev;
cytron_t g_pres_dev;

// ─────────────────────────────────────────────
//  PID and sine instances (externed in loadcell_service.h)
// ─────────────────────────────────────────────
pid_context_t s_pid;
sine_gen_t    s_sine;

// ─────────────────────────────────────────────
//  Volatile globals — written by console_task
// ─────────────────────────────────────────────
volatile bool  g_pid_enabled      = false;

volatile float g_kp               = 0.0f;
volatile float g_ki               = 0.0f;
volatile float g_kd               = 0.0f;
volatile float g_kff              = 0.0f;
volatile float g_flow_bias        = 30.0f;
volatile float g_force_limit_kg   = 999.0f;
volatile float g_pres_duty        = 40.0f;

// Telemetry read-back (written by loadcell_task)
volatile float g_force_actual_kg  = 0.0f;
volatile float g_flow_duty_pct    = 0.0f;
volatile float g_force_cmd_kg     = 0.0f;

// ─────────────────────────────────────────────
//  Internal state machine
// ─────────────────────────────────────────────
typedef enum {
    LS_IDLE,
    LS_RUNNING,
    LS_CAL_WAIT_UNLOAD,
    LS_CAL_ZERO_CAPTURE,
    LS_CAL_WAIT_LOAD,
    LS_CAL_SPAN_CAPTURE,
    LS_CAL_DONE,
} lc_state_t;

// ─────────────────────────────────────────────
//  Module-level variables
// ─────────────────────────────────────────────
static QueueHandle_t s_adc_q;
static QueueHandle_t s_cmd_q;

static lc_state_t s_state      = LS_IDLE;
static float      s_offset_v   = 0.0f;
static float      s_scale_kgv  = 1.0f;
static bool       s_calibrated = false;

static double     s_cal_sum;
static int        s_cal_count;
static float      s_known_kg;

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

        case LC_CMD_SET_CAL:
            s_offset_v   = cmd->value;
            s_scale_kgv  = cmd->value2;
            s_calibrated = true;
            printf("ACK SET_CAL offset=%.6f V  scale=%.6f kg/V\n",
                   s_offset_v, s_scale_kgv);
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

    float span_v = (float)(s_cal_sum / CAL_SAMPLES);
    float delta  = span_v - s_offset_v;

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

    // ── Cytron device initialisation (pressure + flow solenoids) ─────────────
    g_pres_dev = (cytron_t){
        .pin_dir      = PRESSURE_PIN_DIR,
        .pin_pwm      = PRESSURE_PIN_PWM,
        .ledc_channel = LEDC_CHANNEL_0,
        .ledc_timer   = LEDC_TIMER_0,
    };
    g_flow_dev = (cytron_t){
        .pin_dir      = FLOW_PIN_DIR,
        .pin_pwm      = FLOW_PIN_PWM,
        .ledc_channel = LEDC_CHANNEL_1,
        .ledc_timer   = LEDC_TIMER_1,
    };
    cytron_init(&g_pres_dev);
    cytron_init(&g_flow_dev);

    // ── PID — default parameters, zero state ─────────────────────────────────
    s_pid.params = (pid_params_t){
        .kp             = 0.0f,
        .ki             = 0.0f,
        .kd             = 0.0f,
        .kff            = 0.0f,
        .flow_bias      = 30.0f,
        .force_limit_kg = 999.0f,
        .integral_max   = 20.0f,
    };
    pid_reset(&s_pid);

    // ── Sine generator ────────────────────────────────────────────────────────
    sine_gen_init(&s_sine);

    // ── Step logger ───────────────────────────────────────────────────────────
    step_logger_init();
}

QueueHandle_t loadcell_cmd_queue(void)
{
    return s_cmd_q;
}

// ════════════════════════════════════════════════════════
//  loadcell_task — CPU1, priority 4
// ════════════════════════════════════════════════════════
void loadcell_task(void *arg)
{
    sample_t s;
    lc_cmd_t cmd;
    int64_t  sps_t0  = esp_timer_get_time();
    uint32_t sps_cnt = 0;

    static uint32_t display_ctr   = 0;
    static uint32_t telemetry_ctr = 0;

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

                // ── Compute weight (needed by PID and display) ─────────────
                float weight_kg = s_calibrated
                    ? (s.voltage - s_offset_v) * s_scale_kgv
                    : 0.0f;
                g_force_actual_kg = weight_kg;

                // ── SPS report every second (time-based for accuracy) ──────
                if (now - sps_t0 >= 1000000LL) {
                    uint32_t sps = (uint32_t)((uint64_t)sps_cnt * 1000000ULL
                                              / (uint64_t)(now - sps_t0));
                    printf("[SPS: %" PRIu32 "]\n", sps);
                    sps_cnt = 0;
                    sps_t0  = now;
                }

                // ── Step logger (full 1200 Hz when active) ─────────────────
                if (step_logger_is_active()) {
                    step_log_entry_t e = {
                        .t_ms        = (uint32_t)(now / 1000),
                        .f_actual_kg = weight_kg,
                        .f_cmd_kg    = g_force_cmd_kg,
                        .flow_duty   = g_flow_duty_pct,
                        .pres_duty   = g_pres_duty,
                    };
                    step_logger_record(e);
                }

                // ── PID + sine (full 1200 Hz) ──────────────────────────────
                if (g_pid_enabled) {
                    // Advance sine setpoint
                    float f_cmd = sine_gen_tick(&s_sine);
                    g_force_cmd_kg = f_cmd;

                    // Sync tunable params from volatile globals
                    s_pid.params.kp             = g_kp;
                    s_pid.params.ki             = g_ki;
                    s_pid.params.kd             = g_kd;
                    s_pid.params.kff            = g_kff;
                    s_pid.params.flow_bias      = g_flow_bias;
                    s_pid.params.force_limit_kg = g_force_limit_kg;

                    // Run PID
                    float duty = pid_update(&s_pid, f_cmd, weight_kg);
                    g_flow_duty_pct = duty;

                    // Drive flow solenoid (0–100 %, one direction only)
                    cytron_drive(&g_flow_dev, (int8_t)duty);

                    // Safety trip — over-force
                    if (weight_kg > g_force_limit_kg) {
                        g_pid_enabled = false;
                        sine_gen_stop(&s_sine);
                        pid_reset(&s_pid);
                        cytron_stop(&g_flow_dev);
                        cytron_stop(&g_pres_dev);
                        printf("FAULT FORCE_LIMIT weight=%.3f limit=%.3f\n",
                               weight_kg, g_force_limit_kg);
                    }

                    // Auto-stop when sine ramp-down completes
                    if (!sine_gen_is_running(&s_sine)) {
                        g_pid_enabled = false;
                        pid_reset(&s_pid);
                        cytron_stop(&g_flow_dev);
                        printf("ACK SINE_COMPLETE cycles=%" PRIu32 "\n",
                               s_sine.cycle_count);
                    }
                }

                // ── Display at 100 Hz ──────────────────────────────────────
                if (++display_ctr >= DISPLAY_DIVIDER) {
                    display_ctr = 0;
                    const char *clip =
                        (s.raw == (int32_t)0x7FFFFFFF) ? "[+CLIP]  " :
                        (s.raw == (int32_t)0x80000000) ? "[-CLIP]  " : "";

                    if (s_calibrated) {
                        printf("%s%.5fV  %.3f kg\n", clip, s.voltage, weight_kg);
                    } else {
                        printf("%s%.5fV  (not calibrated)\n", clip, s.voltage);
                    }
                }

                // ── JSON telemetry at 100 Hz ───────────────────────────────
                if (++telemetry_ctr >= TELEMETRY_DIVIDER) {
                    telemetry_ctr = 0;
                    printf("{\"t\":%" PRIu32 ",\"fc\":%.3f,\"fa\":%.3f,"
                           "\"fl\":%.1f,\"pr\":%.1f,\"st\":\"%s\",\"cy\":%" PRIu32 "}\n",
                           (uint32_t)(now / 1000),
                           g_force_cmd_kg,
                           g_force_actual_kg,
                           g_flow_duty_pct,
                           g_pres_duty,
                           g_pid_enabled ? "RUN" :
                           (s_sine.state == SINE_RAMP_UP   ? "RAMP_UP"   :
                           (s_sine.state == SINE_RAMP_DOWN ? "RAMP_DOWN" : "IDLE")),
                           s_sine.cycle_count);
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
