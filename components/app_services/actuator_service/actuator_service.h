#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "piston_dir_driver.h"
#include <stdint.h>

// ─────────────────────────────────────────────
//  Actuator identifiers
// ─────────────────────────────────────────────
typedef enum {
    ACT_PRESSURE = 0,   // pressure control  — DIR=GPIO27, PWM=GPIO14
    ACT_FLOW     = 1,   // flow control      — DIR=GPIO12, PWM=GPIO13
} act_id_t;

// ─────────────────────────────────────────────
//  Commands sent to actuator_task
// ─────────────────────────────────────────────
typedef enum {
    ACT_CMD_EXTEND,          // drive forward  at given speed (1–100 %)
    ACT_CMD_RETRACT,         // drive reverse  at given speed (1–100 %)
    ACT_CMD_STOP,            // stop a specific actuator
    ACT_CMD_STOP_ALL,        // stop both actuators
    ACT_CMD_PISTON_UP,       // piston direction → UP   (GPIO25=H GPIO26=L)
    ACT_CMD_PISTON_DOWN,     // piston direction → DOWN (GPIO25=L GPIO26=H)
    ACT_CMD_PISTON_NEUTRAL,  // piston direction → NEUTRAL (both LOW — safe)
} act_cmd_type_t;

typedef struct {
    act_cmd_type_t type;
    act_id_t       id;      // target actuator (ignored for ACT_CMD_STOP_ALL)
    uint8_t        speed;   // 1–100 %, used by EXTEND / RETRACT
} act_cmd_t;

// ─────────────────────────────────────────────
//  Public API
// ─────────────────────────────────────────────

// Call once from app_main before creating the task.
void          actuator_service_init(void);

// Returns the command queue; console_task sends act_cmd_t items here.
QueueHandle_t actuator_cmd_queue(void);

// FreeRTOS task entry — pin to CPU0 or CPU1, priority 3.
void          actuator_task(void *arg);
