#include "pid.h"
#include <string.h>

// ════════════════════════════════════════════════════════
//  pid_reset — zero all runtime state, preserve params
// ════════════════════════════════════════════════════════
void pid_reset(pid_context_t *ctx)
{
    ctx->state.integral = 0.0f;
    ctx->state.prev_err = 0.0f;
    ctx->state.prev_d   = 0.0f;
    ctx->state.prev_cmd = 0.0f;
    // Do NOT touch ctx->params — gains survive a reset
}

// ════════════════════════════════════════════════════════
//  pid_update — one Tustin-discretised PID iteration
//
//  P   = Kp * err
//  I   = Tustin bilinear integral (anti-windup clamped)
//  D   = Tustin bilinear derivative (low-noise recursive form)
//  FF  = Kff * d(setpoint)/dt  (reduces phase lag during sine)
//  out = bias + P + I + D + FF  clamped to [0, 100] %
// ════════════════════════════════════════════════════════
float pid_update(pid_context_t *ctx, float f_cmd, float f_actual)
{
    pid_state_t  *st = &ctx->state;
    pid_params_t *pm = &ctx->params;

    float err = f_cmd - f_actual;

    // ── P term ──────────────────────────────────────────────────────────────
    float P = pm->kp * err;

    // ── I term — Tustin bilinear integration ────────────────────────────────
    st->integral += pm->ki * (PID_DT / 2.0f) * (err + st->prev_err);
    if (st->integral >  pm->integral_max) st->integral =  pm->integral_max;
    if (st->integral < -pm->integral_max) st->integral = -pm->integral_max;
    float I = st->integral;

    // ── D term — Tustin bilinear derivative ─────────────────────────────────
    //  D[n] = (2*Kd/dt)*(err - prev_err) - prev_d
    float D_new = (2.0f * pm->kd / PID_DT) * (err - st->prev_err) - st->prev_d;
    float D = D_new;

    // ── Feedforward — derivative of setpoint ────────────────────────────────
    float FF = pm->kff * (f_cmd - st->prev_cmd) / PID_DT;

    // ── Sum and output clamp (flow solenoid: 0–100 %, one direction) ────────
    float output = pm->flow_bias + P + I + D + FF;
    if (output <   0.0f) output =   0.0f;
    if (output > 100.0f) output = 100.0f;

    // ── Save state for next iteration ───────────────────────────────────────
    st->prev_err = err;
    st->prev_d   = D_new;
    st->prev_cmd = f_cmd;

    return output;
}
