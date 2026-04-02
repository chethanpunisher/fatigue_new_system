#pragma once
#include <stdbool.h>

// ─────────────────────────────────────────────────────────────────────────────
//  Piston Direction Driver
//
//  Controls two GPIOs that drive a directional valve for piston movement.
//
//  GPIO25 — Direction A  (HIGH when piston moves UP)
//  GPIO26 — Direction B  (HIGH when piston moves DOWN)
//
//  ⚠ SAFETY RULES — enforced by this driver:
//    1. GPIO25 and GPIO26 are NEVER HIGH at the same time.
//    2. Every direction change goes through NEUTRAL (both LOW) first.
//    3. A 50 ms interlock delay is inserted between deenergising and
//       reenergising to allow solenoid/valve to fully release.
//    4. On init both outputs are forced LOW before GPIO direction is set.
// ─────────────────────────────────────────────────────────────────────────────

#define PISTON_PIN_A   25   // HIGH = UP   direction active
#define PISTON_PIN_B   26   // HIGH = DOWN direction active
#define PISTON_INTERLOCK_MS  50   // dead-time between direction changes

typedef enum {
    PISTON_NEUTRAL = 0,   // both LOW  — safe / idle state
    PISTON_UP,            // GPIO25=HIGH  GPIO26=LOW
    PISTON_DOWN,          // GPIO25=LOW   GPIO26=HIGH
} piston_dir_t;

// Initialise both GPIOs as outputs, force both LOW.  Call before any task.
// Returns false on GPIO config failure.
bool         piston_dir_init(void);

// Set direction.  Always transitions through NEUTRAL with interlock delay.
// Safe to call from a FreeRTOS task (uses vTaskDelay internally).
void         piston_dir_set(piston_dir_t dir);

// Return the current direction state.
piston_dir_t piston_dir_get(void);
