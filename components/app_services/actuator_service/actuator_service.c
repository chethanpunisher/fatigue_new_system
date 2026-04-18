#include "actuator_service.h"
#include "loadcell_service.h"   // for g_flow_dev, g_pres_dev
#include "piston_dir_driver.h"
#include <stdio.h>

// ─────────────────────────────────────────────
//  Module state
// ─────────────────────────────────────────────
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
    // Cytron devices (g_flow_dev, g_pres_dev) are initialised by
    // loadcell_init() so that the PID controller owns those handles.
    // This function only initialises the piston direction GPIO.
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
//  Uses the global cytron handles (g_pres_dev, g_flow_dev)
//  initialised in loadcell_init().
// ════════════════════════════════════════════════════════
void actuator_task(void *arg)
{
    act_cmd_t cmd;

    for (;;) {
        if (xQueueReceive(s_cmd_q, &cmd, portMAX_DELAY) != pdTRUE) continue;

        uint8_t spd = cmd.speed;
        if (spd > 100) spd = 100;
        if (spd < 1)   spd = 1;

        // Resolve which device to address
        cytron_t *dev = (cmd.id == ACT_PRESSURE) ? &g_pres_dev : &g_flow_dev;

        switch (cmd.type) {

            case ACT_CMD_EXTEND:
                cytron_drive(dev, (int8_t)spd);
                printf("[ACT] %s: extending at %u%%\n", act_name(cmd.id), spd);
                break;

            case ACT_CMD_RETRACT:
                cytron_drive(dev, -(int8_t)spd);
                printf("[ACT] %s: retracting at %u%%\n", act_name(cmd.id), spd);
                break;

            case ACT_CMD_STOP:
                cytron_stop(dev);
                printf("[ACT] %s: stopped\n", act_name(cmd.id));
                break;

            case ACT_CMD_STOP_ALL:
                cytron_stop(&g_pres_dev);
                cytron_stop(&g_flow_dev);
                printf("[ACT] All actuators stopped\n");
                break;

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
