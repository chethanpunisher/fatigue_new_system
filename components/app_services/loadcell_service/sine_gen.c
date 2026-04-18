#include "sine_gen.h"
#include "pid.h"    // for PID_DT
#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ════════════════════════════════════════════════════════
//  sine_gen_init
// ════════════════════════════════════════════════════════
void sine_gen_init(sine_gen_t *sg)
{
    memset(sg, 0, sizeof(*sg));
    sg->state = SINE_IDLE;
}

// ════════════════════════════════════════════════════════
//  sine_gen_start
//  Safety check: R-ratio = (f_mean - amp) / f_mean must be > 0,
//  i.e. (f_mean - amp) > 0, otherwise piston loses contact.
// ════════════════════════════════════════════════════════
void sine_gen_start(sine_gen_t *sg, float freq, float f_mean, float amp)
{
    if ((f_mean - amp) <= 0.0f) {
        printf("NACK SINE R_RATIO_INVALID\n");
        return;
    }

    sg->state          = SINE_RAMP_UP;
    sg->freq_hz        = freq;
    sg->f_mean_kg      = f_mean;
    sg->amplitude_kg   = amp;
    sg->t_s            = 0.0f;
    sg->ramp_elapsed_s = 0.0f;
    sg->ramp_start_kg  = 0.0f;
    sg->cycle_count    = 0;
    sg->prev_cmd       = 0.0f;
}

// ════════════════════════════════════════════════════════
//  sine_gen_stop — graceful stop via ramp-down
// ════════════════════════════════════════════════════════
void sine_gen_stop(sine_gen_t *sg)
{
    if (sg->state == SINE_RUNNING || sg->state == SINE_RAMP_UP) {
        sg->ramp_elapsed_s = 0.0f;
        sg->ramp_start_kg  = sg->prev_cmd;   // ramp down from current output
        sg->state          = SINE_RAMP_DOWN;
    } else if (sg->state != SINE_RAMP_DOWN) {
        sg->state = SINE_IDLE;               // already idle or forced idle
    }
    // if already RAMP_DOWN, let it finish naturally
}

// ════════════════════════════════════════════════════════
//  sine_gen_tick — advance one PID_DT step, return F_cmd
// ════════════════════════════════════════════════════════
float sine_gen_tick(sine_gen_t *sg)
{
    float cmd = 0.0f;

    switch (sg->state) {

        case SINE_IDLE:
            cmd = 0.0f;
            break;

        case SINE_RAMP_UP:
            sg->ramp_elapsed_s += PID_DT;
            if (sg->ramp_elapsed_s >= RAMP_DURATION_S) {
                sg->ramp_elapsed_s = RAMP_DURATION_S;
                sg->state          = SINE_RUNNING;
            }
            // Linear 0 → f_mean
            cmd = sg->f_mean_kg * (sg->ramp_elapsed_s / RAMP_DURATION_S);
            break;

        case SINE_RUNNING: {
            float prev = sg->prev_cmd;
            cmd = sg->f_mean_kg
                + sg->amplitude_kg * sinf(2.0f * (float)M_PI * sg->freq_hz * sg->t_s);
            sg->t_s += PID_DT;
            // Count upward zero-crossings through f_mean (one per cycle)
            if (prev < sg->f_mean_kg && cmd >= sg->f_mean_kg) {
                sg->cycle_count++;
            }
            break;
        }

        case SINE_RAMP_DOWN:
            sg->ramp_elapsed_s += PID_DT;
            if (sg->ramp_elapsed_s >= RAMP_DURATION_S) {
                sg->ramp_elapsed_s = RAMP_DURATION_S;
                sg->state          = SINE_IDLE;
            }
            // Linear ramp_start_kg → 0
            cmd = sg->ramp_start_kg
                * (1.0f - sg->ramp_elapsed_s / RAMP_DURATION_S);
            break;
    }

    sg->prev_cmd = cmd;
    return cmd;
}

// ════════════════════════════════════════════════════════
//  sine_gen_is_running
// ════════════════════════════════════════════════════════
bool sine_gen_is_running(const sine_gen_t *sg)
{
    return sg->state != SINE_IDLE;
}
