#ifndef LOADCELL_PID_H
#define LOADCELL_PID_H

// ─────────────────────────────────────────────
//  PID engine — Tustin (bilinear) discretisation
//  Fixed sample period: 1/1200 s (matches ADS1262 rate)
// ─────────────────────────────────────────────

#define PID_DT  (1.0f / 1200.0f)   // 0.000833 s per tick

// Runtime state — cleared by pid_reset(), NOT by param changes
typedef struct {
    float integral;   // accumulated integral term
    float prev_err;   // error from previous tick (for Tustin I and D)
    float prev_d;     // D term from previous tick (for Tustin D recursion)
    float prev_cmd;   // setpoint from previous tick (for feedforward)
} pid_state_t;

// Tunable parameters — preserved across pid_reset()
typedef struct {
    float kp;              // proportional gain
    float ki;              // integral gain
    float kd;              // derivative gain
    float kff;             // feedforward gain (scales d(setpoint)/dt)
    float flow_bias;       // duty% that holds F_mean with zero error
    float force_limit_kg;  // safety trip threshold (kg)
    float integral_max;    // anti-windup clamp (± this value)
} pid_params_t;

// Combined context passed to every API call
typedef struct {
    pid_state_t  state;
    pid_params_t params;
} pid_context_t;

// Zero all state fields; params are untouched
void  pid_reset(pid_context_t *ctx);

// Run one iteration. Returns flow duty % clamped to [0, 100].
float pid_update(pid_context_t *ctx, float f_cmd, float f_actual);

#endif // LOADCELL_PID_H
