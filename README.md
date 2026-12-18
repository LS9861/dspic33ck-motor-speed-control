# dsPIC33CK Motor Speed Control — a controller comparison bench

Closed-loop speed control of a 12 V geared DC motor (JGA25-370, 30 rpm, 1:275) on a
Microchip Curiosity Nano (EV88G73A), developed in MATLAB/Simulink with the MPLAB
Device Blocks for Simulink blockset, with a Python live-plotter / command panel and an
ESP32-C3 INA228 voltage/current bridge.

The point of the project is not one controller but **several, measured on the same
machine and the same test profiles**:

| Controller | Status |
|---|---|
| PI + dead-zone feedforward + reference ramp | **implemented — reference controller** |
| Model-based feedforward (from measured plant) | **implemented** (v1.2) |
| Explicit MPC (condensed QP, current constraint) | **implemented and measured** (v2.0–v2.4) |
| Fuzzy (25 rules, 2 inputs, fuzzy-PI accumulator) | **implemented and measured** (v1.0) |
| Neural network (2-20-1 MLP, distilled from the fuzzy) | designed + simulated, not measured |

Everything needed for a fair comparison is already in place: identical command/telemetry
protocol, 10 ms control loop, 100 Hz logging, and an error channel streamed to the plotter.

## Result: the PI wins on balance, the fuzzy wins on speed

Three controllers, built and measured on the same profile, same metrics:

| | PI v1.2 | Best MPC (v2.2) | Fuzzy v1.0 |
|---|---|---|---|
| Overshoot, 0 → 5 rpm | 2.0 % | 7.3 % | **0.0 %** |
| Settling time | 0.74 s | 1.0 s | **0.26–0.39 s** * |
| RMS tracking | **6.26 rpm** | 6.58 rpm | 6.40 rpm |
| Steady-state error | 0.063 rpm | **0.048 rpm** | ~0.06 rpm |
| Steady ripple | **0.05 rpm** | — | 0.20 rpm |
| Tuning effort | **4 parameters** | QP + matrices + trim | 25 rules + 3 bug fixes |

\* the fuzzy takes the **raw** reference while the PI follows the +5 rpm/s ramp — the settling
gap is partly the reference shaping, not only the controller. The like-for-like run was done:
with the ramp removed the PI **overshoots 185 %** on 0→5 rpm, while the fuzzy stays at 0 %.

**Why the PI still wins overall:** it is the simplest, the smoothest in steady state, and it
never needed any of the three failure modes the fuzzy and MPC both hit. **Why the fuzzy is
interesting:** it reaches the target 2–3× faster with the same accuracy, at 3× the design effort.

**The recurring finding:** every model-based controller spent most of its authority in the
**feedforward** — the fuzzy's accumulator stays within ±0.03 of the feedforward duty at every
setpoint. The valuable part was the measured plant model, not the clever controller on top.

Full evidence:
[PI vs MPC](docs/analysis/comparisons/DATA_COMPARISON_PI_vs_MPC.pdf) (13 pages, five rounds),
[PI vs fuzzy](docs/analysis/comparisons/DATA_COMPARISON_PI_vs_FUZZY.pdf) (4 pages, three bugs),
[final verdict](docs/analysis/comparisons/FINAL_VERDICT.pdf) (3 pages, all controllers),
and the tutorials [MPC explained](docs/guides/mpc/MPC_EXPLAINED.pdf) /
[fuzzy blocks](docs/guides/fuzzy/FUZZY_BLOCKS.pdf).

### Visual summary

![3 controllers, 1 motor, 1 bench](docs/analysis/comparisons/visual1.png)

![The numbers](docs/analysis/comparisons/visual2.png)

![Two lessons from the bench](docs/analysis/comparisons/visual3.png)

The measured comparison plot with the raw PI is in
[final_all_controllers.png](docs/analysis/comparisons/final_all_controllers.png).

## In pictures

![The bench](docs/hardware/bench_photo.jpg)

*The bench — dsPIC33CK Curiosity Nano, L298N driver, the JGA25-370 motor with its encoder on a
test stand, breadboards, and the ESP32-C3 / INA228 current-voltage bridge.*

![The Simulink model](docs/analysis/pi/matlab_model.png)

*The Simulink top level — UART receivers (PC and ESP32), encoder reading, the controller,
the `ModeCtrl` state machine, and the PWM / direction outputs.*

![The live plotter](docs/hardware/live_plotter.png)

*The live plotter at 100 Hz — reference and measured speed, duty, error, and the 12.0 V bus,
captured while the controller follows a multi-step profile.*

![The PWM at the driver input](docs/hardware/pwm_scope.png)

*The PWM on the L298N **ENA** pin, caught with a scope (OpenHantek6022 / DSO-6022BL, 2 V/div,
100 µs/div). CH2: a clean 20 kHz square wave — **19.92 kHz measured**, 4.36 Vpp. CH1 is unused
(flat). It confirms the timer and the duty the firmware computes actually reach the driver.*

## Where this stands, and what is next

Release notes: [`docs/releases/VERSION_2.pdf`](docs/releases/VERSION_2.pdf).

**Open items, in priority order:**

| # | Item | Type |
|---|---|---|
| 1 | Zero-reference gate missing in the **PI and MPC** models (fuzzy has it) | code |
| 2 | **LED fault indicator** — blink the DTC code on RD10/RB11 (designed, not built) | code |
| 3 | DTC codes verified only on the over-current path | bench test |
| 4 | `e_n` / `err` telemetry channels unreliable after the debug remap | minor |
| 5 | **Neural-network controller** — trained and simulated (docs/guides/nn/NN_APP.pdf); needs a model + bench runs | optional |

## Documentation

All documents are in [`docs/`](docs/README.md), organised by purpose.

| Folder | Content |
|---|---|
| [`docs/releases/`](docs/releases) | release notes — [VERSION_1.pdf](docs/releases/VERSION_1.pdf) (v1.0: PI, protocols), [VERSION_2.pdf](docs/releases/VERSION_2.pdf) (**v2.0: three controllers, DTC, known issues**) |
| [`docs/analysis/`](docs/analysis/README.md) | by controller — [`pi/`](docs/analysis/pi/) (plant ID, feedforward fix), [`mpc/`](docs/analysis/mpc/) (model + five rounds), [`fuzzy/`](docs/analysis/fuzzy/), [`comparisons/`](docs/analysis/comparisons/) (**the verdicts**) |
| [`docs/guides/`](docs/guides/README.md) | by topic — [`setup/`](docs/guides/setup/) (plotter, pin plan), [`system-id/`](docs/guides/system-id/), [`pi/`](docs/guides/pi/), [`mpc/`](docs/guides/mpc/), [`fuzzy/`](docs/guides/fuzzy/) (design + **block reference**) |
| [`docs/hardware/`](docs/hardware) | [wiring v1](docs/hardware/wiring_v1.png), command-link block diagram |
| [CHANGELOG.md](CHANGELOG.md) | version history and versioning policy |

---

## 1. System overview

```
        PC (Python)                                dsPIC33CK64MC105                Power stage
 +-----------------------+   UART1 115200   +--------------------------+   PWM    +---------+
 | plot_signals.py       | ----------------> | command decoder          | -------> | L298N   | ---> Motor
 |  - live telemetry     | <---------------- | 6-byte frame, 20 Hz      |          | ENA=RB14|      JGA25-370
 |  - Run/Stop, duty,    |   23-byte frame   | PI / MPC / fuzzy         |   IN1/2  |         |
 |    rpm reference      |   100 Hz          | QEI speed measurement    | -------> | RD1/RD8 |
 +-----------------------+                   +--------------------------+          +---------+
                                                          ^
                                                          | UART2 115200 (6-byte frame, 20 Hz)
                                              +-----------+-----------+
                                              | ESP32-C3 + INA228     |
                                              | VBUS / VSHUNT -> V, A |
                                              +-----------------------+
```

---

## 2. Hardware

| Item | Detail |
|---|---|
| MCU board | dsPIC33CK64MC105 Curiosity Nano (EV88G73A) |
| Motor | JGA25-370, 12 V, 30 rpm, gear 1:275, 11 PPR encoder |
| Motor driver | L298N (ENA jumper removed, driven by PWM) |
| Current/voltage sensor | TI INA228, 15 mΩ shunt, read by an ESP32-C3 over I2C |
| Logic levels | 3.3 V (dsPIC and ESP32) |

### Pin assignment (as built)

| Pin | Function | Notes |
|---|---|---|
| RB14 | PWM1H | L298N ENA, 20 kHz |
| RD1 | Digital out | L298N IN1 |
| RD8 | Digital out | L298N IN2 |
| RD10 | Digital out | status LED |
| RC8 / RC9 | QEIA / QEIB | encoder A/B |
| RC10 / RC11 | UART1 TX / RX | PC link (telemetry + commands) |
| RB10 / RB11 | UART2 RX / TX | ESP32 bridge (voltage / current) |
| RB8 / RB9 | SCL1 / SDA1 | reserved for I2C1 (sensor currently on the ESP32) |

---

## 3. Communication protocols

### 3.1 PC -> dsPIC (UART1, 115200, 20 Hz, 6 bytes)

| Byte | Field | Values |
|---|---|---|
| 0 | sync | `0xA5` |
| 1 | enable | 1 = run, 0 = stop |
| 2 | direction | 0 = forward, 1 = reverse |
| 3 | duty | 0…100 % |
| 4 | rpm reference | `round(rpm × 2)` (0.5 rpm resolution) |
| 5 | checksum | XOR of bytes 0…4 |

### 3.2 dsPIC -> PC (UART1, 115200, 100 Hz, 19 bytes)

`0xA5` followed by nine little-endian `int16` values:

| # | Channel | Scale |
|---|---|---|
| 1 | `n_ref` | ×10 rpm |
| 2 | `n_shaft_f` | ×10 rpm |
| 3 | `u_sat` | ×1000 |
| 4 | `duty_cmd` | ×1000 |
| 5 | `i_motor_meas` | ×100 A |
| 6 | `v_bus_meas` | ×100 V |
| 7 | `e_n` (ramped reference) | ×10 rpm |
| 8 | `cnt_frame` | ×1 |
| 9 | `err` (n_ref − n_shaft) | ×10 rpm |

### 3.3 ESP32-C3 -> dsPIC (UART2, 115200, 20 Hz, 6 bytes)

| Byte | Field |
|---|---|
| 0 | `0xA5` |
| 1–2 | VBUS, `V × 100`, big-endian |
| 3–4 | current, `A × 100`, big-endian signed |
| 5 | XOR of bytes 0…4 |

The dsPIC validates the frame (sync + XOR) and holds the last valid values on error.

---

## 4. Control

The firmware is written so the controller is a replaceable block between the reference,
the measured speed and the duty output — the baseline is:

```
n_ref -> rate limiter (5 rpm/s) -> ( + ) -> PI -> ( + ) -> clamp 0.1…0.9 -> PWM
                                     ^                              ^
                                     |                              |
                              n_shaft_f (QEI)              feedforward 0.55 when n_ref > 0.5
```

Alternative controllers (MPC, neural network, gain-scheduled PI) must consume the same
`n_ref`, `n_shaft_f`, `err` signals and produce the same `0…0.9` duty command, so any of
them can be dropped in and compared without touching the rest of the system.

| Parameter | Value | File |
|---|---|---|
| `Kp` | 0.04 duty/rpm | `param.m` |
| `Ki` | 0.20 duty/(rpm·s) | `param.m` |
| `u_min`, `u_max` | 0.0, 0.9 | `param.m` |
| `T_sample` | 0.01 s | `param.m` |
| Feedforward | 0.55 (overcomes the gearbox dead zone) | model |
| Reference ramp | +5 rpm/s, −20 rpm/s | model |

The L298N drops ~2 V and the geared motor needs roughly 50 % duty to break away, so a
feedforward term is required; a plain PI winds up during standstill and overshoots badly.

---

## 5. Repository layout

```
.
├── matlab/
│   ├── simulink/
│   │   ├── ctrl_12Vmotor_PI.slx     PI controller model (production)
│   │   ├── ctrl_12Vmotor_MPC.slx    MPC controller model (research)
│   │   ├── ctrl_12Vmotor_Fuzzy.slx  fuzzy controller model (research)
│   │   ├── param.m                  controller / timing parameters
│   │   └── statusword.m             DTC block used by all models
│   ├── controllers/                 one folder per controller
│   │   ├── pi/                      gains documented (implemented inside the model)
│   │   ├── mpc/mpc_ctl.m            the QP controller
│   │   └── fuzzy/                   motor_fuzzy.fis, fuzzy_init.m, builder, loop sim
│   ├── archive/ina228/              unused dsPIC I2C driver (not compiled)
│   ├── data/                        .mat design files
│   └── sysid/                       identification walkthrough scripts
├── python/
│   ├── plot_signals.py            live plotter, command panel, CSV logging
│   ├── encoder_cal.py             QEI counts-per-revolution calibration
│   ├── tx_test.py                 raw command-frame injector
│   ├── uart_monitor.py            simple serial monitor
│   └── check_link.py              link sanity check
├── test/
│   ├── ina228_esp32c3/            ESP32 INA228 bring-up / bus scan sketch
│   └── ina228_bridge/             ESP32 -> dsPIC bridge sketch
├── docs/                          wiring diagram, release notes, manuals
├── CHANGELOG.md
└── README.md
```

The MPLAB project (`matlab/simulink/PWM_LED_Dimming.X/`) is generated by the blockset on
every build and is not committed.

---

## 6. Build and run

### 6.1 Firmware

Requirements:
- MATLAB R2018a
- MPLAB Device Blocks for Simulink 3.63.20
- MPLAB X IDE 6.35
- XC-DSC 3.31

Steps:
1. Open `matlab/simulink/ctrl_12Vmotor_PI.slx` (or `ctrl_12Vmotor_MPC.slx`).
2. Run `matlab/simulink/param.m` once so `T_Sys_Clk`, `T_sample`, `Kp`, `Ki`, `u_min`, `u_max`
   exist in the base workspace.
3. Press **Build** (Ctrl+B). The blockset generates a project folder next to the model
   (`ctrl_12Vmotor_PI.X/`) and produces `ctrl_12Vmotor_PI.hex`.
4. Flash with the MPLAB X IPE or *Make and Program Device*.

### 6.2 Python tools

```
python -m pip install pyserial numpy pyqtgraph PySide6
python python/plot_signals.py --port COM4
```

The plotter owns the COM port, so close it before running `tx_test.py` or `uart_monitor.py`.

### 6.3 ESP32 bridge

Open `test/ina228_bridge/ina228_bridge.ino` in the Arduino IDE (ESP32 core 3.x),
select *ESP32C3 Dev Module*, upload, then wire:

```
ESP32 GPIO5 (UART1 TX) -> dsPIC RB10 (UART2 RX)
ESP32 GND              -> dsPIC GND
INA228 SDA -> GPIO0, SCL -> GPIO1, VCC -> 3.3 V
```

---

## 7. Results

| Condition | Behaviour |
|---|---|
| Open loop | 63 % duty ≈ 9.8 rpm, 100 % ≈ 25 rpm |
| Closed loop, 10 rpm step | settles in ~2 s, overshoot limited by the reference ramp |
| Closed loop, 20 rpm step | small overshoot (the kick-start duty already gives ~22 rpm) |
| Current at 100 % no load | ≈ 0.10 A |
| Bus voltage | 12.0 V |

---

## 8. Roadmap

- [ ] system identification from step-response data (first order + dead time)
- [ ] model-based feedforward / gain scheduling for the dead zone
- [ ] explicit MPC (short horizon) as an alternative to the PI
- [ ] small neural network controller for comparison (designed, simulated: docs/guides/nn/NN_APP.pdf)
- [ ] MPU-6050 vibration monitoring on the same I2C bus
- [ ] 300 ms command timeout and over-current protection

---

## 9. License

Internal research project. Third-party documents in `docs/` remain under their original
licenses.
