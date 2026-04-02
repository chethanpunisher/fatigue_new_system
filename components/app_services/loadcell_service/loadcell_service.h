#pragma once
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// ─────────────────────────────────────────────
//  Commands sent from console_task → loadcell_task
// ─────────────────────────────────────────────
typedef enum {
    LC_CMD_RD,    // start weight + voltage display
    LC_CMD_STOP,  // stop display
    LC_CMD_CAL,   // begin 2-step calibration
    LC_CMD_OK,    // user confirmed current calibration step
    LC_CMD_KWV,   // known weight value (value field holds kg)
} lc_cmd_type_t;

typedef struct {
    lc_cmd_type_t type;
    float         value;   // used by LC_CMD_KWV
} lc_cmd_t;

// ─────────────────────────────────────────────
//  Public API
// ─────────────────────────────────────────────

// Call once from app_main before creating the task.
// adc_queue  — the FreeRTOS queue that adc_task pushes sample_t items into.
void          loadcell_init(QueueHandle_t adc_queue);

// Returns the command queue; console_task sends lc_cmd_t items here.
QueueHandle_t loadcell_cmd_queue(void);

// FreeRTOS task entry point — pin to CPU1, priority 4.
void          loadcell_task(void *arg);
