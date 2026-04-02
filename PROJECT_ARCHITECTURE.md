# INA_test — Project Architecture

ESP32-based firmware for precision load cell measurement and pneumatic/hydraulic actuator control, built on ESP-IDF with FreeRTOS.

---

## Directory Structure

```
INA_test/
├── main/
│   ├── main.c                # Application entry point; task creation, SPI + UART init
│   ├── CMakeLists.txt
│   ├── Kconfig.projbuild
│   └── idf_component.yml
│
├── components/
│   ├── ads1262/
│   │   ├── ads1262.h         # ADS1262 driver public API + type definitions
│   │   ├── ads1262.c         # SPI driver, DRDY interrupt, calibration logic
│   │   └── CMakeLists.txt
│   │
│   ├── app_services/
│   │   ├── loadcell_service/
│   │   │   ├── adc_sample.h          # Shared sample_t struct (raw + voltage)
│   │   │   ├── loadcell_service.h    # Load cell command API
│   │   │   └── loadcell_service.c    # Calibration state machine + weight output
│   │   ├── actuator_service/
│   │   │   ├── actuator_service.h    # Actuator command API
│   │   │   └── actuator_service.c    # Motor + piston command dispatcher
│   │   └── CMakeLists.txt
│   │
│   ├── cytron_driver/
│   │   ├── cytron_driver.h   # Cytron PWM+DIR interface
│   │   ├── cytron_driver.c   # LEDC PWM + GPIO direction setup
│   │   └── CMakeLists.txt
│   │
│   └── piston_dir_driver/
│       ├── piston_dir_driver.h   # Piston direction enum + API
│       ├── piston_dir_driver.c   # GPIO safety interlock implementation
│       └── CMakeLists.txt
│
├── ADS1262.h                 # Arduino-compatible C++ class (Arduino IDE variant)
├── ADS1262.cpp               # Arduino variant implementation (polled DRDY)
├── pytest_blink.py           # ESP-IDF pytest integration script
└── CMakeLists.txt            # Root build configuration
```

---

## FreeRTOS Task Architecture

| Task | CPU Core | Priority | Inputs | Outputs |
|------|----------|----------|--------|---------|
| `adc_task` | 0 | 5 | ADS1262 via SPI | → ADC sample queue |
| `loadcell_task` | 1 | 4 | ← ADC queue, ← loadcell cmd queue | UART weight print |
| `actuator_task` | 0 | 3 | ← actuator cmd queue | Cytron PWM + piston GPIO |
| `console_task` | 1 | 3 | UART0 RX (CP2102) | → loadcell / actuator queues |

CPU affinity splits high-frequency ADC sampling (Core 0) from measurement and UI (Core 1).

### Inter-task Queues

```
adc_task        →[sample_t × 32]→   loadcell_task
console_task    →[lc_cmd_t × 8]→    loadcell_task
console_task    →[act_cmd_t × 16]→  actuator_task
```

---

## Component Descriptions

### `main/main.c`
Application entry point (`app_main`). Responsibilities:
- Initializes the ADS1262 ADC over SPI2 (HSPI): CS=GPIO5, DRDY=GPIO22, RESET=GPIO4; MOSI=GPIO19, MISO=GPIO21, SCK=GPIO18; 2 MHz, Mode 1.
- Creates all FreeRTOS queues.
- Spawns the four tasks above.
- Runs `console_task` itself on CPU1: parses ASCII commands from UART0 (115200 baud) and routes them to the appropriate queue.

**UART Command Reference**

| Command | Target | Action |
|---------|--------|--------|
| `RD` | LoadCell | Begin weight display |
| `STOP` | LoadCell | Stop weight display |
| `CAL` | LoadCell | Start 2-step calibration |
| `OK` | LoadCell | Confirm calibration step |
| `KWV - <kg>` | LoadCell | Enter known reference weight |
| `PA+` / `PA-` | Actuator | Pressure actuator extend / retract |
| `FA+` / `FA-` | Actuator | Flow actuator extend / retract |
| `PA STOP` / `FA STOP` | Actuator | Stop individual actuator |
| `ACT STOP` | Actuator | Stop all actuators |
| `PISTON UP` | Actuator | Energise piston UP direction |
| `PISTON DOWN` | Actuator | Energise piston DOWN direction |
| `PISTON STOP` | Actuator | Piston to neutral |

---

### `components/ads1262/`
Driver for the Texas Instruments ADS1262 24-bit delta-sigma ADC.

**Key types**
```c
typedef struct {
    int32_t raw;      // Full 32-bit signed ADC word
    float   voltage;  // Converted value (V)
    bool    valid;    // False on timeout or checksum error
} ads1262_result_t;
```

**Public API**
| Function | Description |
|----------|-------------|
| `ads1262_begin(dev)` | GPIO + SPI init, hardware reset, chip ID verify |
| `ads1262_configure(dev, mux, refmux, rate)` | Write all registers with readback verify, zero-check, self-calibrate, discard pipeline samples |
| `ads1262_read(dev)` | Block on DRDY (ISR semaphore, 2 s timeout), return one sample |

**DRDY synchronisation** uses a falling-edge GPIO interrupt feeding a FreeRTOS binary semaphore. The read path first flushes any stale low-level then waits for a fresh edge — preventing false triggers.

**Configuration in main:**  1200 SPS, AIN0–AIN1 differential, AVDD (5 V) reference.

---

### `components/app_services/loadcell_service/`
Converts raw ADC samples into calibrated weight readings.

**Calibration state machine**

```
IDLE
 └─[CAL]─▶ WAIT_UNLOAD  (prompt user to remove load)
              └─[OK]─▶  ZERO_CAPTURE  (average 200 samples → s_offset_v)
                            └─▶ WAIT_LOAD  (prompt user to place known load)
                                   └─[KWV - X.X]─▶ SPAN_CAPTURE  (average 200 samples)
                                                        └─▶ DONE
                                                              └─[RD]─▶ RUNNING
```

**Weight formula**
```
weight_kg = (voltage − offset_v) × scale_kgv
scale_kgv = known_kg / (span_voltage − offset_v)
```

Running state prints weight at ~100 Hz and logs samples-per-second every second.

---

### `components/app_services/actuator_service/`
Receives `act_cmd_t` commands and dispatches to the correct hardware driver.

**Actuator pin mapping**

| ID | DIR GPIO | PWM GPIO | LEDC Channel |
|----|----------|----------|--------------|
| `ACT_PRESSURE` | 27 | 14 | 0 |
| `ACT_FLOW` | 12 | 13 | 1 |

Piston commands (`PISTON_UP`, `PISTON_DOWN`, `PISTON_NEUTRAL`) are forwarded directly to `piston_dir_set()`.

---

### `components/cytron_driver/`
Thin wrapper around ESP32 LEDC and GPIO for Cytron 15A PWM+DIR motor drivers.

- **Direction**: DIR pin HIGH = extend/forward; LOW = retract/reverse.
- **Speed**: LEDC 10-bit, 1 kHz. `duty = |percent| × 1023 / 100`.
- `cytron_drive(dev, percent)`: -100 … +100. `cytron_stop(dev)`: duty = 0.

---

### `components/piston_dir_driver/`
Controls a directional valve via two GPIO lines with a hardware-safe interlock.

**Safety rules (enforced in software):**
1. GPIO25 and GPIO26 are **never HIGH simultaneously**.
2. Every direction change passes through NEUTRAL (both LOW).
3. A **50 ms dead-time** (`PISTON_INTERLOCK_MS`) is enforced between de-energise and re-energise.
4. Both pins are driven LOW at the register level *before* being configured as outputs.

| State | GPIO25 (A) | GPIO26 (B) |
|-------|-----------|-----------|
| NEUTRAL | LOW | LOW |
| UP | HIGH | LOW |
| DOWN | LOW | HIGH |

---

## Hardware Pin Summary

| Signal | GPIO | Notes |
|--------|------|-------|
| ADS1262 CS | 5 | Active low, manual control |
| ADS1262 DRDY | 22 | Falling-edge interrupt |
| ADS1262 RESET | 4 | Active low, 100 ms pulse |
| SPI MOSI | 19 | SPI2 (HSPI) |
| SPI MISO | 21 | SPI2 (HSPI) |
| SPI SCK | 18 | SPI2 (HSPI) |
| Pressure DIR | 27 | Cytron direction |
| Pressure PWM | 14 | LEDC CH0 |
| Flow DIR | 12 | Cytron direction |
| Flow PWM | 13 | LEDC CH1 |
| Piston UP | 25 | Active high |
| Piston DOWN | 26 | Active high |

---

## Communication Protocols

| Protocol | Peripheral | Parameters | Purpose |
|----------|-----------|------------|---------|
| SPI (Mode 1) | SPI2 / HSPI | 2 MHz, MSB-first | ADS1262 ADC |
| UART | UART0 | 115200 baud | Console (CP2102 USB bridge) |
| LEDC PWM | LEDC CH0/1 | 1 kHz, 10-bit | Motor speed control |
| GPIO (discrete) | GPIO12/13/25/26/27 | 3.3 V logic | Motor direction + piston |

---

## Python GUI Controller (`python/gui_controller.py`)

A desktop host application that provides a real-time graphical interface for the ESP32 firmware over a USB serial connection.

**Dependencies**: `pyserial`, `matplotlib` (optional — plot is hidden if not installed)

### Layout

```
┌─ Top bar ──────────────────────────────────────────────────────┐
│  Port ▾  Baud ▾  [⟳]  [ Connect ]  ● status                  │
├─ Left column (310 px) ──┬─ Right column (expands) ─────────────┤
│  Live Readings           │  Live ADC Plot (voltage + weight)   │
│    Voltage  X.XXXXX V   │    (matplotlib / TkAgg, 300 points) │
│    Weight   X.XXX kg    ├──────────────────────────────────────┤
│    SPS      XXXX Sa/s   │  Serial Log (colour-coded RX/TX)     │
│                          │    [Clear]                           │
│  Load Cell               │                                      │
│    [▶ RD] [■ STOP]      │                                      │
│    [CAL]  [OK]           │                                      │
│    Known weight: [__] kg │                                      │
│    [Set KWV]             │                                      │
│                          │                                      │
│  Pressure Actuator       │                                      │
│    Speed: ──────── 50%   │                                      │
│    [▲ Extend] [▼ Retract] [■ Stop]                             │
│                          │                                      │
│  Flow Actuator           │                                      │
│    Speed: ──────── 50%   │                                      │
│    [▲ Extend] [▼ Retract] [■ Stop]                             │
│                          │                                      │
│  Piston Direction        │                                      │
│    Mode: ◉ Toggle ○ Study│                                      │
│    State: NEUTRAL        │                                      │
│    [▲ UP] [▼ DOWN] [■ STOP]                                    │
│                          │                                      │
│  [⛔ ACT STOP ALL]       │                                      │
└──────────────────────────┴──────────────────────────────────────┘
```

### Threading Model

| Thread | Role |
|--------|------|
| Main (Tk) | UI rendering, button callbacks, `_poll()` every 40 ms |
| `_rx_loop` (daemon) | Reads 128-byte chunks from serial, splits on `\n`, pushes lines to `rx_q` |

The main thread drains `rx_q` in `_poll()` via `get_nowait()` so serial RX never blocks the UI.

### Serial Line Parsing (`_parse`)

Incoming lines are matched with three regex patterns:

| Pattern | Example | Action |
|---------|---------|--------|
| `[\d.]+V\s+[\d.]+\s*kg` | `0.01234V  5.678 kg` | Update voltage + weight labels and rolling plot buffers |
| `[\d.]+V\s+\(not calibrated\)` | `0.01234V  (not calibrated)` | Update voltage, set weight to `N/CAL` |
| `\[SPS:\s*\d+\]` | `[SPS: 1200]` | Update SPS label |
| `\[PISTON\]\s*(UP\|DOWN\|NEUTRAL)` | `[PISTON] UP` | Update piston state label |

### Live Plot

- Built with **matplotlib TkAgg** backend embedded in the Tk window.
- Two sub-plots (stacked): **Voltage (V)** on top, **Weight (kg)** below.
- Rolling buffer of **300 samples** (`deque`, FIFO).
- Redrawn every **120 ms** via `root.after()`.
- Y-axis auto-scales with a 10 % margin; gracefully degrades (plot panel hidden) if matplotlib is not installed.

### Piston Control Modes

| Mode | UP / DOWN button behaviour |
|------|---------------------------|
| **Toggle** | `ButtonPress` → `PISTON UP/DOWN`; `ButtonRelease` → `PISTON STOP` (momentary, like a deadman switch) |
| **Study** | `ButtonPress` → `PISTON UP/DOWN`; release has no effect (latched) |

### Command Encoding

All commands are sent as ASCII text terminated with `\n` — matching the ESP32 UART parser exactly:

```python
self.ser.write((cmd + "\n").encode())
```

Examples: `PA+ 75\n`, `KWV - 10.0\n`, `PISTON UP\n`, `ACT STOP\n`.

---

## Arduino Variant (`ADS1262.h` / `ADS1262.cpp`)

Root-level Arduino C++ class providing equivalent ADS1262 functionality for use with the Arduino IDE or PlatformIO. Key difference from the ESP-IDF driver: DRDY is **polled** (`digitalRead()` + `yield()`) rather than interrupt-driven. Use this when targeting non-IDF Arduino environments.

---

## Test Script (`pytest_blink.py`)

**Framework**: ESP-IDF's `pytest-embedded` integration (`idf_parametrize`, `IdfDut`).

**Purpose**: Automated build-artifact verification step in the ESP-IDF CI pipeline. The test:
1. Locates the compiled `blink.bin` inside the build output directory for the target device.
2. Reads and logs the binary size in KB.
3. Acts as a smoke-check gate — if the binary was not produced or is unexpectedly large/small, the test fails and blocks the CI pipeline.

This is not a functional hardware test; it validates that the firmware image was successfully built and is within expected size bounds before flashing.

---

## Build System

CMake-based ESP-IDF project. Component dependency chain:

```
main
 ├── ads1262
 │    └── esp_driver_spi, esp_driver_gpio, esp_timer, esp_rom, log
 └── app_services
      ├── cytron_driver  →  esp_driver_gpio, esp_driver_ledc
      └── piston_dir_driver  →  esp_driver_gpio, freertos
```
