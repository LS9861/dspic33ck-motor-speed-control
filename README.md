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
| Small neural-network controller | not started |

Everything needed for a fair comparison is already in place: identical command/telemetry
protocol, 10 ms control loop, 100 Hz logging, and an error channel streamed to the plotter.

## Result: the PI wins

Five MPC variants were built, tuned and measured against the PI on the same profiles:

| | PI v1.2 | Best MPC (v2.2) |
|---|---|---|
| Overshoot, 0 → 5 rpm | **2.0 %** | 7.3 % |
| Settling time | **0.74 s** | 1.0 s |
| RMS tracking | **6.26 rpm** | 6.58 rpm |
| Steady-state error | 0.063 rpm | **0.048 rpm** |
| Tuning effort / transparency | **4 parameters** | QP + matrices + trim |

**Why:** the PI carries a model-based feedforward *and* an integrator. Every MPC needed the
integrator added back (the "trim") to remove steady-state offset, and a better-fitting model
made the closed-loop response *worse* — fit quality and control quality are different objectives.

**Honest scope:** this is a single-input speed loop on one geared motor. MPC keeps a genuine
advantage for hard constraints (current, voltage), multi-variable objectives and predictable
disturbances — see the current-constraint experiment in the comparison document, where the MPC
held the limit but could not capture the inrush.

Full evidence: [`docs/analysis/comparisons/DATA_COMPARISON_PI_vs_MPC.pdf`](docs/analysis/comparisons/DATA_COMPARISON_PI_vs_MPC.pdf)
(13 pages, five rounds) and the tutorial
[`docs/guides/mpc/MPC_EXPLAINED.pdf`](docs/guides/mpc/MPC_EXPLAINED.pdf) (what MPC is, every parameter,
and how to decide whether it is worth it).

## Documentation

All documents are in [`docs/`](docs/README.md), organised by purpose.

| Folder | Content |
|---|---|
| [`docs/releases/`](docs/releases) | release notes — [VERSION_1.pdf](docs/releases/VERSION_1.pdf) (v1.0: features, protocols, parameters, results) |
| [`docs/analysis/`](docs/analysis/README.md) | by controller — [`pi/`](docs/analysis/pi/) (plant ID, feedforward fix), [`mpc/`](docs/analysis/mpc/) (model + five rounds), [`comparisons/`](docs/analysis/comparisons/) (the verdict) |
| [`docs/guides/`](docs/guides/README.md) | by topic — [`setup/`](docs/guides/setup/) (plotter, pin plan), [`system-id/`](docs/guides/system-id/), [`pi/`](docs/guides/pi/), [`mpc/`](docs/guides/mpc/), [`fuzzy/`](docs/guides/fuzzy/) |
| [`docs/hardware/`](docs/hardware) | [wiring v1](docs/hardware/wiring_v1.png), command-link block diagram |
| [CHANGELOG.md](CHANGELOG.md) | version history and versioning policy |

---

## 1. System overview

```
        PC (Python)                                dsPIC33CK64MC105                Power stage
 +-----------------------+   UART1 115200   +--------------------------+   PWM    +---------+
 | plot_signals.py       | ----------------> | command decoder          | -------> | L298N   | ---> Motor
 |  - live telemetry     | <---------------- | 6-byte frame, 20 Hz      |          | ENA=RB14|      JGA25-370
 |  - Run/Stop, duty,    |   19-byte frame   | speed PI + feedforward   |   IN1/2  |         |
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
│   │   ├── ctrl_12Vmotor_PI.slx    PI controller model (production)
│   │   ├── ctrl_12Vmotor_MPC.slx   MPC controller model (research)
│   │   ├── mpc_ctl.m               the MPC: matrices, QP solver, trim, constraints
│   │   ├── param.m                 controller / timing parameters
│   │   └── ina228.c / ina228.h     polled I2C driver (compiled, currently unused)
│   └── controllers/               one folder per controller variant (pi, mpc, nn …)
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
- [ ] small neural network controller for comparison
- [ ] MPU-6050 vibration monitoring on the same I2C bus
- [ ] 300 ms command timeout and over-current protection

---

## 9. License

Internal research project. Third-party documents in `docs/` remain under their original
licenses.
