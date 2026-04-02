#include "actuator_service.h"
#include "cytron_driver.h"
#include "piston_dir_driver.h"
#include <stdio.h>

// ─────────────────────────────────────────────
//  Pin assignments
// ─────────────────────────────────────────────
#define PRESSURE_PIN_DIR   27
#define PRESSURE_PIN_PWM   14
#define FLOW_PIN_DIR       12
#define FLOW_PIN_PWM       13

// ─────────────────────────────────────────────
//  Module state
// ─────────────────────────────────────────────
static cytron_t      s_act[2];
static QueueHandle_t s_cmd_q;

static const char *act_name(act_id_t id)
{
    return (id == ACT_PRESSURE) ? "Pressure" : "Flow";
}

// ════════════════════════════════════════════════════════
//  Public API
// ════════════════════════════════════════════════════════
void actuator_service_init(void)
{
    // Pressure actuator — LEDC timer 0, channel 0
    s_act[ACT_PRESSURE] = (cytron_t){
        .pin_dir      = PRESSURE_PIN_DIR,
        .pin_pwm      = PRESSURE_PIN_PWM,
        .ledc_channel = LEDC_CHANNEL_0,
        .ledc_timer   = LEDC_TIMER_0,
    };

    // Flow actuator — LEDC timer 1, channel 1
    s_act[ACT_FLOW] = (cytron_t){
        .pin_dir      = FLOW_PIN_DIR,
        .pin_pwm      = FLOW_PIN_PWM,
        .ledc_channel = LEDC_CHANNEL_1,
        .ledc_timer   = LEDC_TIMER_1,
    };

    cytron_init(&s_act[ACT_PRESSURE]);
    cytron_init(&s_act[ACT_FLOW]);
    piston_dir_init();

    s_cmd_q = xQueueCreate(16, sizeof(act_cmd_t));
}

QueueHandle_t actuator_cmd_queue(void)
{
    return s_cmd_q;
}

// ════════════════════════════════════════════════════════
//  actuator_task
//  Blocks on the command queue and drives both actuators.
// ════════════════════════════════════════════════════════
void actuator_task(void *arg)
{
    act_cmd_t cmd;

    for (;;) {
        if (xQueueReceive(s_cmd_q, &cmd, portMAX_DELAY) != pdTRUE) continue;

        uint8_t spd = cmd.speed;
        if (spd > 100) spd = 100;
        if (spd < 1)   spd = 1;

        switch (cmd.type) {

            case ACT_CMD_EXTEND:
                cytron_drive(&s_act[cmd.id], (int8_t)spd);
                printf("[ACT] %s: extending at %u%%\n", act_name(cmd.id), spd);
                break;

            case ACT_CMD_RETRACT:
                cytron_drive(&s_act[cmd.id], -(int8_t)spd);
                printf("[ACT] %s: retracting at %u%%\n", act_name(cmd.id), spd);
                break;

            case ACT_CMD_STOP:
                cytron_stop(&s_act[cmd.id]);
                printf("[ACT] %s: stopped\n", act_name(cmd.id));
                break;

            case ACT_CMD_STOP_ALL:
                cytron_stop(&s_act[ACT_PRESSURE]);
                cytron_stop(&s_act[ACT_FLOW]);
                printf("[ACT] All actuators stopped\n");
                break;

            // ── Piston direction commands ──────────────────────────────────
            // piston_dir_set() enforces the safety interlock internally:
            //   both GPIOs go LOW first → 50 ms dead-time → new direction set.
            case ACT_CMD_PISTON_UP:
                piston_dir_set(PISTON_UP);
                break;

            case ACT_CMD_PISTON_DOWN:
                piston_dir_set(PISTON_DOWN);
                break;

            case ACT_CMD_PISTON_NEUTRAL:
                piston_dir_set(PISTON_NEUTRAL);
                break;
        }
    }
}
