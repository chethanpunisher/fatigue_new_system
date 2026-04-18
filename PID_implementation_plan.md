# INA_test — Fatigue Testing Machine Firmware

ESP32-based firmware (ESP-IDF + FreeRTOS) for hydraulic sine wave fatigue
testing. Load cell feedback → PID → proportional valve (EFBG) → hydraulic
cylinder compresses specimen.

---

## Project structure (existing — do not reorganise)

```
INA_test/
├── main/
│   ├── main.c                    ← entry point, task creation, queues
│   ├── CMakeLists.txt
│   └── Kconfig.projbuild
├── components/
│   ├── ads1262/
│   │   ├── ads1262.h / ads1262.c ← ADS1262 24-bit ADC driver (DO NOT MODIFY)
│   │   └── CMakeLists.txt
│   ├── app_services/
│   │   ├── loadcell_service/
│   │   │   ├── adc_sample.h      ← sample_t struct (DO NOT MODIFY)
│   │   │   ├── loadcell_service.h
│   │   │   └── loadcell_service.c ← PRIMARY FILE TO MODIFY
│   │   ├── actuator_service/
│   │   │   ├── actuator_service.h
│   │   │   └── actuator_service.c
│   │   └── CMakeLists.txt
│   ├── cytron_driver/
│   │   ├── cytron_driver.h / cytron_driver.c  (DO NOT MODIFY)
│   │   └── CMakeLists.txt
│   └── piston_dir_driver/
│       ├── piston_dir_driver.h / piston_dir_driver.c  (DO NOT MODIFY)
│       └── CMakeLists.txt
└── CMakeLists.txt
```

---

## Hardware facts (do not change pin assignments)

| Signal          | GPIO | Notes                        |
|-----------------|------|------------------------------|
| ADS1262 CS      | 5    | SPI chip select              |
| ADS1262 DRDY    | 22   | Falling-edge ISR             |
| ADS1262 RESET   | 4    |                              |
| SPI MOSI/MISO/SCK | 19/21/18 | SPI2 HSPI, 2 MHz         |
| Pressure DIR    | 27   | Cytron ACT_PRESSURE direction |
| Pressure PWM    | 14   | LEDC CH0                     |
| Flow DIR        | 12   | Cytron ACT_FLOW direction    |
| Flow PWM        | 13   | LEDC CH1                     |
| Piston UP       | 25   | Active HIGH                  |
| Piston DOWN     | 26   | Active HIGH                  |

**Cytron driver API** (existing, do not modify):
```c
cytron_drive(cytron_dev_t *dev, int8_t percent);  // -100..+100
cytron_stop(cytron_dev_t *dev);
```

**For fatigue testing, flow solenoid is 0–100% only (one direction).**
Always call `cytron_drive(&flow_dev, (int8_t)duty)` with duty clamped to [0, 100].
Never use negative values for the flow channel during test.

---

## FreeRTOS task architecture (existing)

| Task           | Core | Priority | Role                              |
|----------------|------|----------|-----------------------------------|
| adc_task       | 0    | 5        | ADS1262 read → sample_queue       |
| loadcell_task  | 1    | 4        | queue read + calibration + **PID**|
| actuator_task  | 0    | 3        | Cytron PWM + piston GPIO          |
| console_task   | 1    | 3        | UART RX → command queues          |

**DO NOT add new tasks.** PID runs inside `loadcell_task`.
**DO NOT add new semaphores or shared variables.** The force value is
already available inside `loadcell_task` after calibration.

---

## Units

All force values are in **kilograms (kg)** throughout the firmware.
Do NOT use Newtons. The load cell is calibrated in kg.
Setpoint, feedback, limits — all kg.

---

## ADC sample rate and PID timing

- ADS1262 configured at **1200 SPS** → one sample every 0.833 ms.
- `loadcell_task` already blocks on `xQueueReceive` and wakes at 1200 Hz.
- **PID runs every iteration of the loadcell_task loop = 1200 Hz.**
- `dt = 1.0f / 1200.0f = 0.000833f` seconds. Use this constant everywhere
  in Ki and Kd calculations.
- No separate timer or semaphore is needed.

---

## What to implement

### 1. New files to create

#### `components/app_services/loadcell_service/pid.h`

Public API for the PID engine. Declare:
- `pid_state_t` struct (holds all runtime state — integral, prev_err, prev_d,
  prev_cmd, ramp counters)
- `pid_params_t` struct (holds Kp, Ki, Kd, Kff, flow_bias, force_limit_kg,
  integral_max)
- `pid_context_t` struct combining both
- `void pid_reset(pid_context_t *ctx)` — zeros all state, does NOT touch params
- `float pid_update(pid_context_t *ctx, float f_cmd, float f_actual)` —
  runs one PID iteration, returns flow duty % (0–100)

#### `components/app_services/loadcell_service/sine_gen.h` / `sine_gen.c`

Sine wave setpoint generator. State machine with four states:

```
SINE_IDLE
  → [SINE command received] →
SINE_RAMP_UP   (3 second linear ramp from 0 to F_mean)
  → [ramp complete] →
SINE_RUNNING   (F_cmd = F_mean + A * sinf(2*PI*freq*t))
  → [STOP command or cycle limit reached] →
SINE_RAMP_DOWN (3 second linear ramp from F_mean to 0)
  → [ramp complete] →
SINE_IDLE
```

Declare:
```c
typedef enum {
    SINE_IDLE, SINE_RAMP_UP, SINE_RUNNING, SINE_RAMP_DOWN
} sine_state_t;

typedef struct {
    sine_state_t state;
    float freq_hz;
    float f_mean_kg;
    float amplitude_kg;
    float t_s;           // monotonic time in seconds, increments by dt each tick
    float ramp_elapsed_s;
    float ramp_start_kg;
    uint32_t cycle_count;
    float prev_cmd;      // for feedforward derivative in pid_update
} sine_gen_t;

void  sine_gen_init(sine_gen_t *sg);
void  sine_gen_start(sine_gen_t *sg, float freq, float f_mean, float amp);
void  sine_gen_stop(sine_gen_t *sg);
float sine_gen_tick(sine_gen_t *sg); // call every 1/1200 s, returns F_cmd
bool  sine_gen_is_running(const sine_gen_t *sg);
```

**R-ratio safety check in `sine_gen_start`:**
```c
if ((f_mean - amp) <= 0.0f) {
    // reject — piston would lose contact with specimen
    // print "NACK SINE R_RATIO_INVALID\n" and return without changing state
    return;
}
```

**Ramp-up:** linearly interpolate from 0 to f_mean over RAMP_DURATION_S (3.0s).
**Sine running:** `F_cmd = f_mean + amp * sinf(2.0f * M_PI * freq_hz * t_s)`
**Ramp-down:** linearly interpolate from f_mean to 0 over RAMP_DURATION_S.
Increment `t_s` by `dt` (0.000833s) on every `sine_gen_tick` call.
Count cycles: increment `cycle_count` on each zero-crossing
(prev_cmd < f_mean AND current cmd >= f_mean).

#### `components/app_services/loadcell_service/step_logger.h` / `step_logger.c`

Ring buffer for 1200 Hz burst logging. Used during Phase 3 step response
characterisation (before PID is tuned).

```c
#define STEP_LOG_SIZE 6000   // 5 seconds at 1200 Hz

typedef struct {
    uint32_t t_ms;
    float    f_actual_kg;
    float    f_cmd_kg;
    float    flow_duty;
    float    pres_duty;
} step_log_entry_t;

void step_logger_init(void);
void step_logger_start(void);           // begin capturing
void step_logger_stop(void);            // stop capturing
void step_logger_record(step_log_entry_t e); // called every tick if active
void step_logger_dump(void);            // streams CSV over UART then clears
bool step_logger_is_active(void);
```

`step_logger_dump` format — stream these lines over UART:
```
DUMP_START
t_ms,f_actual_kg,f_cmd_kg,flow_duty,pres_duty
1000,4.987,5.000,52.1,40.0
1001,4.991,5.000,52.3,40.0
...
DUMP_END
```

---

### 2. Modify `loadcell_service.c` — fold PID into the running loop

**Global volatile variables to add (file-scope or in a shared header):**

```c
// --- PID enable flag ---
volatile bool g_pid_enabled = false;

// --- PID parameters (written by console_task via new commands) ---
volatile float g_kp            = 0.0f;
volatile float g_ki            = 0.0f;
volatile float g_kd            = 0.0f;
volatile float g_kff           = 0.0f;
volatile float g_flow_bias     = 30.0f;  // duty% that produces F_mean, set after calibration
volatile float g_force_limit_kg = 999.0f; // safety trip threshold

// --- Pressure solenoid fixed duty (set once at startup, not changed during test) ---
volatile float g_pres_duty     = 40.0f;  // default, overridden by SET_PRES command

// --- Telemetry read-back (written by loadcell_task, read by console for STATUS) ---
volatile float g_force_actual_kg = 0.0f;
volatile float g_flow_duty_pct   = 0.0f;
volatile float g_force_cmd_kg    = 0.0f;
```

**Instances to add (file-scope in loadcell_service.c):**
```c
static pid_context_t s_pid;
static sine_gen_t    s_sine;
```

**Modified running loop — the ONLY section that changes in loadcell_service.c:**

```c
// Counters for sub-sampling outputs
#define DISPLAY_DIVIDER    12   // 1200/12 = 100 Hz
#define TELEMETRY_DIVIDER  12   // 1200/12 = 100 Hz
#define STEP_LOG_DIVIDER   1    // 1200/1  = full 1200 Hz when logging

static uint32_t display_ctr    = 0;
static uint32_t telemetry_ctr  = 0;

// Inside the while(1) loop after apply_calibration() produces weight_kg:

/* ---------- STEP LOGGER (always record if active) ---------- */
if (step_logger_is_active()) {
    step_log_entry_t e = {
        .t_ms        = (uint32_t)(esp_timer_get_time() / 1000),
        .f_actual_kg = weight_kg,
        .f_cmd_kg    = g_force_cmd_kg,
        .flow_duty   = g_flow_duty_pct,
        .pres_duty   = g_pres_duty,
    };
    step_logger_record(e);
}

/* ---------- PID + SINE (runs at full 1200 Hz) ---------- */
if (g_pid_enabled) {
    // 1. Advance sine generator → get setpoint
    float f_cmd = sine_gen_tick(&s_sine);
    g_force_cmd_kg = f_cmd;

    // 2. Run PID
    float duty = pid_update(&s_pid, f_cmd, weight_kg);
    g_flow_duty_pct = duty;
    g_force_actual_kg = weight_kg;

    // 3. Drive flow solenoid (0–100% only, positive direction)
    cytron_drive(&g_flow_dev, (int8_t)duty);

    // 4. Safety trip
    if (weight_kg > g_force_limit_kg) {
        g_pid_enabled = false;
        sine_gen_stop(&s_sine);
        pid_reset(&s_pid);
        cytron_stop(&g_flow_dev);
        cytron_stop(&g_pres_dev);
        printf("FAULT FORCE_LIMIT weight=%.3f limit=%.3f\n",
               weight_kg, g_force_limit_kg);
    }

    // 5. Auto-stop when sine returns to IDLE after ramp-down
    if (!sine_gen_is_running(&s_sine)) {
        g_pid_enabled = false;
        pid_reset(&s_pid);
        cytron_stop(&g_flow_dev);
        printf("ACK SINE_COMPLETE cycles=%lu\n", s_sine.cycle_count);
    }
}

/* ---------- DISPLAY at 100 Hz (unchanged) ---------- */
if (++display_ctr >= DISPLAY_DIVIDER) {
    display_ctr = 0;
    // existing weight print — keep exactly as-is
}

/* ---------- JSON TELEMETRY at 100 Hz ---------- */
if (++telemetry_ctr >= TELEMETRY_DIVIDER) {
    telemetry_ctr = 0;
    printf("{\"t\":%lu,\"fc\":%.3f,\"fa\":%.3f,\"fl\":%.1f,"
           "\"pr\":%.1f,\"st\":\"%s\",\"cy\":%lu}\n",
           (uint32_t)(esp_timer_get_time() / 1000),
           g_force_cmd_kg,
           g_force_actual_kg,
           g_flow_duty_pct,
           g_pres_duty,
           g_pid_enabled ? "RUN" :
           (s_sine.state == SINE_RAMP_UP   ? "RAMP_UP"   :
           (s_sine.state == SINE_RAMP_DOWN ? "RAMP_DOWN" : "IDLE")),
           s_sine.cycle_count);
}
```

---

### 3. PID algorithm — exact implementation

Implement `pid_update` in `pid.c` as follows:

```c
#define PID_DT  (1.0f / 1200.0f)   // 0.000833 seconds — fixed, matches ADC rate

float pid_update(pid_context_t *ctx, float f_cmd, float f_actual)
{
    pid_state_t  *st = &ctx->state;
    pid_params_t *pm = &ctx->params;

    float err = f_cmd - f_actual;

    /* P term */
    float P = pm->kp * err;

    /* I term — Tustin (bilinear) integration */
    st->integral += pm->ki * (PID_DT / 2.0f) * (err + st->prev_err);
    /* Anti-windup clamp */
    if (st->integral >  pm->integral_max) st->integral =  pm->integral_max;
    if (st->integral < -pm->integral_max) st->integral = -pm->integral_max;
    float I = st->integral;

    /* D term — Tustin derivative */
    float D_new = (2.0f * pm->kd / PID_DT) * (err - st->prev_err) - st->prev_d;
    float D = D_new;

    /* Feedforward — derivative of setpoint */
    /* Uses (f_cmd - prev_cmd) / dt  =  rate of change of command */
    float FF = pm->kff * (f_cmd - st->prev_cmd) / PID_DT;

    /* Sum */
    float output = pm->flow_bias + P + I + D + FF;

    /* Output clamp — 0 to 100% only (compression only, one direction) */
    if (output < 0.0f)   output = 0.0f;
    if (output > 100.0f) output = 100.0f;

    /* Store state for next iteration */
    st->prev_err  = err;
    st->prev_d    = D_new;
    st->prev_cmd  = f_cmd;

    return output;
}

void pid_reset(pid_context_t *ctx)
{
    ctx->state.integral  = 0.0f;
    ctx->state.prev_err  = 0.0f;
    ctx->state.prev_d    = 0.0f;
    ctx->state.prev_cmd  = 0.0f;
    /* Do NOT touch ctx->params — gains survive a reset */
}
```

**Default parameter values:**
```c
pid_params_t default_params = {
    .kp           = 0.0f,    // tuned during Phase 4
    .ki           = 0.0f,    // tuned during Phase 4
    .kd           = 0.0f,    // tuned during Phase 4
    .kff          = 0.0f,    // tuned during Phase 5
    .flow_bias    = 30.0f,   // duty% at F_mean with zero error — calibrate offline
    .force_limit_kg = 999.0f, // overridden by SET_FMAX command
    .integral_max = 20.0f,   // anti-windup clamp value
};
```

---

### 4. New UART commands to add in `main.c` (console_task)

Add these commands to the existing command parser alongside the current ones.
Follow the same pattern as existing commands — parse the string, send a
command struct to the appropriate queue OR act directly on the volatile globals.

PID-related commands act directly on volatile globals (no queue needed —
they are written once and read by loadcell_task):

| Command              | Action                                              |
|----------------------|-----------------------------------------------------|
| `SINE f Fm A`        | Start sine: freq=f Hz, mean=Fm kg, amp=A kg. Validates R>0. Enables PID. Sets pressure solenoid to g_pres_duty. |
| `STOP`               | Stop sine gracefully (triggers RAMP_DOWN state)     |
| `ESTOP`              | Immediate: g_pid_enabled=false, cytron_stop both channels, piston NEUTRAL |
| `SET_KP val`         | g_kp = val                                          |
| `SET_KI val`         | g_ki = val                                          |
| `SET_KD val`         | g_kd = val                                          |
| `SET_KFF val`        | g_kff = val                                         |
| `SET_BIAS val`       | g_flow_bias = val (duty% at operating point)        |
| `SET_FMAX val`       | g_force_limit_kg = val                              |
| `SET_FLOW val`       | Open-loop: cytron_drive flow at val% (0–100). Only when PID disabled. |
| `SET_PRES val`       | g_pres_duty = val. Immediately applies to pressure cytron if PID running. |
| `STEP_START`         | step_logger_start()                                 |
| `STEP_STOP`          | step_logger_stop()                                  |
| `DUMP`               | step_logger_dump() — streams CSV then prints DUMP_END |
| `STATUS`             | Print current state: gains, setpoint, actual, state, cycles |

**ACK/NACK protocol** — every command must reply:
```
ACK <COMMAND>\n          on success
NACK <COMMAND> <REASON>\n  on failure
```

Example responses:
```
ACK SINE\n
NACK SINE R_RATIO_INVALID\n
ACK SET_KP\n
ACK ESTOP\n
```

**STATUS response format:**
```
STATUS kp=0.0008 ki=0.0003 kd=0.00005 kff=0.00015 bias=30.0 fmax=10.0
STATUS fc=5.000 fa=4.987 fl=52.1 pr=40.0 st=RUN cy=142
```

**SINE command behaviour:**
1. Parse: `sscanf(cmd, "SINE %f %f %f", &freq, &f_mean, &amp)`
2. Validate R > 0: `if ((f_mean - amp) <= 0) → NACK`
3. Validate freq: `if (freq < 0.1f || freq > 5.0f) → NACK FREQ_OUT_OF_RANGE`
4. Reset PID state: `pid_reset(&s_pid)` (gains preserved)
5. Start sine: `sine_gen_start(&s_sine, freq, f_mean, amp)`
6. Apply pressure: `cytron_drive(&g_pres_dev, (int8_t)g_pres_duty)`
7. Enable PID: `g_pid_enabled = true`
8. Reply: `ACK SINE\n`

**ESTOP must be the fastest-path command** — check for "ESTOP" before
entering any other parsing logic. Handle it inline without queue:
```c
if (strcmp(line, "ESTOP") == 0) {
    g_pid_enabled = false;
    cytron_stop(&g_flow_dev);
    cytron_stop(&g_pres_dev);
    piston_dir_set(PISTON_NEUTRAL);
    sine_gen_stop(&s_sine);
    pid_reset(&s_pid);
    printf("ACK ESTOP\n");
    continue;  // skip rest of parser
}
```

---

### 5. CMakeLists.txt changes

In `components/app_services/CMakeLists.txt`, add the new source files:
```cmake
# Add to the existing SRCS list:
"loadcell_service/pid.c"
"loadcell_service/sine_gen.c"
"loadcell_service/step_logger.c"
```

Add `esp_timer` to REQUIRES if not already present (needed for
`esp_timer_get_time()` in telemetry timestamp).

---

## Coding conventions (match existing code style)

- ESP-IDF style: `snake_case` for functions and variables
- Static file-scope variables prefixed with `s_` (e.g. `s_pid`, `s_sine`)
- Global volatile variables prefixed with `g_` (e.g. `g_pid_enabled`)
- Constants: `#define` ALL_CAPS, no `const` globals
- No C++ — pure C99
- No dynamic allocation (`malloc`/`free`) — all state is static or stack
- FreeRTOS: use `portMAX_DELAY` for indefinite blocking
- Logging: use `printf` directly (existing pattern) — not ESP_LOGI
- Header guards: `#ifndef COMPONENT_NAME_H` pattern (match existing headers)

---

## What NOT to change

- `ads1262.h` / `ads1262.c` — ADC driver is complete and tested
- `cytron_driver.h` / `cytron_driver.c` — PWM driver is complete and tested
- `piston_dir_driver.h` / `piston_dir_driver.c` — direction driver is complete
- `adc_sample.h` — shared struct, frozen
- The existing calibration state machine in `loadcell_service.c`
- The existing display printf format (`%.5fV  %.3f kg`) — Python GUI parses it
- The existing command set (RD, STOP, CAL, OK, KWV, PA+, FA+, PISTON UP, etc.)
- GPIO pin assignments
- Task priorities and core affinity
- Queue depths and sizes

---

## Implementation order

Implement in this exact sequence to allow incremental testing:

1. `pid.h` + `pid.c` — PID engine only, no integration yet
2. `sine_gen.h` + `sine_gen.c` — sine generator, standalone
3. `step_logger.h` + `step_logger.c` — ring buffer + CSV dump
4. Modify `loadcell_service.c` — add volatile globals, fold step_logger call and
   PID+sine block into the running loop, add telemetry printf
5. Modify `main.c` console_task — add new commands (SINE, ESTOP, SET_KP, etc.)
6. Update `CMakeLists.txt` — add new source files

Do NOT jump to step 4 before steps 1–3 compile cleanly.

---

## Testing checkpoints (verify each before proceeding)

After step 1–3: `idf.py build` must complete with zero errors and zero warnings.

After step 4: Send `SET_KP 0.001\n` → expect `ACK SET_KP\n`. Send `STATUS\n` →
expect two STATUS lines with correct values.

After step 5: Send `SINE 0.5 5.0 3.0\n` with piston not connected to specimen →
expect `ACK SINE\n` and telemetry JSON streaming at 100Hz. Verify
`{"st":"RAMP_UP"}` for 3 seconds then `{"st":"RUN"}`.

After step 6: Full build with all components — confirm no duplicate symbols.

---

## Key constants summary

```c
#define PID_DT             (1.0f / 1200.0f)  // seconds per PID tick
#define RAMP_DURATION_S    3.0f              // ramp-up and ramp-down duration
#define DISPLAY_DIVIDER    12                // 1200/12 = 100 Hz display
#define TELEMETRY_DIVIDER  12                // 1200/12 = 100 Hz JSON telemetry
#define STEP_LOG_SIZE      6000              // 5 seconds at 1200 Hz
#define INTEGRAL_MAX_DEFAULT 20.0f           // anti-windup clamp
#define FREQ_MIN_HZ        0.1f
#define FREQ_MAX_HZ        5.0f
#define DUTY_MIN           0.0f             // flow solenoid minimum
#define DUTY_MAX           100.0f           // flow solenoid maximum
```
