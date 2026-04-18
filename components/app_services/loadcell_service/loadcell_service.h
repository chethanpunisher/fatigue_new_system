#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "cytron_driver.h"
#include "pid.h"
#include "sine_gen.h"

// ─────────────────────────────────────────────
//  Commands sent from console_task → loadcell_task
// ─────────────────────────────────────────────
typedef enum {
    LC_CMD_RD,       // start weight + voltage display
    LC_CMD_STOP,     // stop display
    LC_CMD_CAL,      // begin 2-step calibration
    LC_CMD_OK,       // user confirmed current calibration step
    LC_CMD_KWV,      // known weight value (value field holds kg)
    LC_CMD_SET_CAL,  // restore saved calibration: value=offset_v, value2=scale_kgv
} lc_cmd_type_t;

typedef struct {
    lc_cmd_type_t type;
    float         value;   // used by LC_CMD_KWV and LC_CMD_SET_CAL (offset_v)
    float         value2;  // used by LC_CMD_SET_CAL (scale_kgv)
} lc_cmd_t;

// ─────────────────────────────────────────────
//  Global cytron device handles
//  Defined in loadcell_service.c, used by loadcell_task (PID)
//  and console_task (SINE pressure drive, ESTOP, SET_FLOW).
// ─────────────────────────────────────────────
extern cytron_t g_flow_dev;
extern cytron_t g_pres_dev;

// ─────────────────────────────────────────────
//  PID and sine generator instances
//  Non-static so console_task can call pid_reset / sine_gen_start
// ─────────────────────────────────────────────
extern pid_context_t s_pid;
extern sine_gen_t    s_sine;

// ─────────────────────────────────────────────
//  Volatile globals — written by console_task, read by loadcell_task
// ─────────────────────────────────────────────
extern volatile bool  g_pid_enabled;

extern volatile float g_kp;
extern volatile float g_ki;
extern volatile float g_kd;
extern volatile float g_kff;
extern volatile float g_flow_bias;
extern volatile float g_force_limit_kg;
extern volatile float g_pres_duty;

// Telemetry read-back (written by loadcell_task, read by STATUS command)
extern volatile float g_force_actual_kg;
extern volatile float g_flow_duty_pct;
extern volatile float g_force_cmd_kg;

// ─────────────────────────────────────────────
//  Public API
// ─────────────────────────────────────────────

// Call once from app_main before creating tasks.
// Initialises ADC queue, cytron devices, PID, sine generator, step logger.
void          loadcell_init(QueueHandle_t adc_queue);

// Returns the command queue; console_task sends lc_cmd_t items here.
QueueHandle_t loadcell_cmd_queue(void);

// FreeRTOS task entry point — pin to CPU1, priority 4.
void          loadcell_task(void *arg);
