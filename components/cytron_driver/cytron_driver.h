#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "driver/ledc.h"

// ─────────────────────────────────────────────
//  Cytron 15 A motor driver — PWM + DIR mode
//
//  DIR high  = forward (extend)
//  DIR low   = reverse (retract)
//  PWM duty  = speed (0 – 100 %)
// ─────────────────────────────────────────────

typedef struct {
    int            pin_dir;       // GPIO for direction
    int            pin_pwm;       // GPIO for PWM
    ledc_channel_t ledc_channel;  // LEDC channel (unique per driver)
    ledc_timer_t   ledc_timer;    // LEDC timer   (unique per driver)
} cytron_t;

// Initialise DIR GPIO and LEDC PWM output.
// Returns true on success.
bool cytron_init(cytron_t *dev);

// Drive at -100..+100 %.
//   positive → DIR high (extend / forward)
//   negative → DIR low  (retract / reverse)
//   0        → stop (PWM = 0)
void cytron_drive(cytron_t *dev, int8_t percent);

// Stop: set PWM duty to 0.
void cytron_stop(cytron_t *dev);
