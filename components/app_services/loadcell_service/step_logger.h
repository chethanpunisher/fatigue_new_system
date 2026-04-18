#ifndef LOADCELL_STEP_LOGGER_H
#define LOADCELL_STEP_LOGGER_H

// ─────────────────────────────────────────────
//  Step-response ring buffer — 1200 Hz burst capture
//  Used during Phase 3 characterisation before PID tuning.
//
//  Capacity: STEP_LOG_SIZE entries = 5 seconds at 1200 Hz.
//  Auto-stops when full.  step_logger_dump() streams CSV
//  over UART then clears the buffer.
// ─────────────────────────────────────────────

#include <stdint.h>
#include <stdbool.h>

#define STEP_LOG_SIZE  6000   // 5 s × 1200 Sa/s

typedef struct {
    uint32_t t_ms;          // timestamp (ms since boot)
    float    f_actual_kg;   // measured force
    float    f_cmd_kg;      // PID setpoint
    float    flow_duty;     // flow solenoid duty %
    float    pres_duty;     // pressure solenoid duty %
} step_log_entry_t;

// Call once at startup
void step_logger_init(void);

// Begin capturing (resets buffer)
void step_logger_start(void);

// Stop capturing (buffer contents are preserved until next start or dump)
void step_logger_stop(void);

// Store one entry — silently ignored when not active or when buffer is full
void step_logger_record(step_log_entry_t e);

// Stream all captured entries as CSV over UART, then clear the buffer.
// Format:
//   DUMP_START
//   t_ms,f_actual_kg,f_cmd_kg,flow_duty,pres_duty
//   <rows>
//   DUMP_END
void step_logger_dump(void);

// Returns true while actively capturing
bool step_logger_is_active(void);

#endif // LOADCELL_STEP_LOGGER_H
