#include "step_logger.h"
#include <stdio.h>
#include <string.h>
#include <inttypes.h>

// ─────────────────────────────────────────────
//  Module state
// ─────────────────────────────────────────────
static step_log_entry_t s_buf[STEP_LOG_SIZE];
static uint32_t         s_count  = 0;   // entries stored
static bool             s_active = false;

// ════════════════════════════════════════════════════════
//  Public API
// ════════════════════════════════════════════════════════
void step_logger_init(void)
{
    s_count  = 0;
    s_active = false;
}

void step_logger_start(void)
{
    s_count  = 0;
    s_active = true;
}

void step_logger_stop(void)
{
    s_active = false;
}

void step_logger_record(step_log_entry_t e)
{
    if (!s_active) return;
    if (s_count >= STEP_LOG_SIZE) {
        s_active = false;   // auto-stop — buffer full
        return;
    }
    s_buf[s_count++] = e;
}

void step_logger_dump(void)
{
    printf("DUMP_START\n");
    printf("t_ms,f_actual_kg,f_cmd_kg,flow_duty,pres_duty\n");
    for (uint32_t i = 0; i < s_count; i++) {
        const step_log_entry_t *e = &s_buf[i];
        printf("%" PRIu32 ",%.3f,%.3f,%.1f,%.1f\n",
               e->t_ms, e->f_actual_kg, e->f_cmd_kg,
               e->flow_duty, e->pres_duty);
    }
    printf("DUMP_END\n");
    s_count = 0;   // clear after dump
}

bool step_logger_is_active(void)
{
    return s_active;
}
