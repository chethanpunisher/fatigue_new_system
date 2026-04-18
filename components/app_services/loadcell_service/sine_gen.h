#ifndef LOADCELL_SINE_GEN_H
#define LOADCELL_SINE_GEN_H

// ─────────────────────────────────────────────
//  Sine wave setpoint generator with soft ramp
//
//  State machine:
//    IDLE → [sine_gen_start] → RAMP_UP (3 s linear 0→F_mean)
//         → SINE_RUNNING (F_mean + A*sin(2π*f*t))
//         → [sine_gen_stop or cycle limit] → RAMP_DOWN (3 s F_mean→0)
//         → IDLE
// ─────────────────────────────────────────────

#include <stdbool.h>
#include <stdint.h>

#define RAMP_DURATION_S  3.0f   // seconds for both ramp-up and ramp-down

typedef enum {
    SINE_IDLE,
    SINE_RAMP_UP,
    SINE_RUNNING,
    SINE_RAMP_DOWN,
} sine_state_t;

typedef struct {
    sine_state_t state;
    float        freq_hz;         // sine frequency (Hz)
    float        f_mean_kg;       // mean force (kg)
    float        amplitude_kg;    // half-amplitude (kg)
    float        t_s;             // monotonic time (s), increments by PID_DT each tick
    float        ramp_elapsed_s;  // time spent in current ramp phase
    float        ramp_start_kg;   // force at the moment ramp-down began
    uint32_t     cycle_count;     // upward zero-crossings counted
    float        prev_cmd;        // last returned command (for cycle detection)
} sine_gen_t;

// Initialise to IDLE, zero all fields
void  sine_gen_init(sine_gen_t *sg);

// Start a sine run.  Rejects silently (prints NACK) if (f_mean - amp) <= 0.
// Caller is responsible for validating freq range before calling.
void  sine_gen_start(sine_gen_t *sg, float freq, float f_mean, float amp);

// Request graceful stop — transitions RUNNING/RAMP_UP → RAMP_DOWN.
// Idempotent if already IDLE or already in RAMP_DOWN.
void  sine_gen_stop(sine_gen_t *sg);

// Advance by one PID_DT tick.  Returns the current force setpoint (kg).
// Call exactly once per ADC sample (1200 Hz).
float sine_gen_tick(sine_gen_t *sg);

// Returns true while state != IDLE (i.e. during ramp-up, running, ramp-down)
bool  sine_gen_is_running(const sine_gen_t *sg);

#endif // LOADCELL_SINE_GEN_H
