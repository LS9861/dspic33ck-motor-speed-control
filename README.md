# dsPIC33CK Motor Speed Control — a controller comparison bench

Closed-loop speed control of a 12 V geared DC motor (JGA25-370, 30 rpm, 1:275) on a
Microchip Curiosity Nano (EV88G73A), developed in MATLAB/Simulink with the MPLAB
Device Blocks for Simulink blockset, with a Python live-plotter / command panel and an
ESP32-C3 INA228 voltage/current bridge.

The point of the project is not one controller but **several, measured on the same
machine and the same test profiles**:

| Controller | Status |
|---|---|
| PI + dead-zone feedforward + reference ramp | implemented (baseline) |
| Model-based feedforward / gain scheduling | planned |
| Explicit MPC (short horizon) | planned |
| Small neural-network controller | planned |

Everything needed for a fair comparison is already in place: identical command/telemetry
protocol, 10 ms control loop, 100 Hz logging, and an error channel streamed to the plotter.

## Documentation

| Document | Content |
|---|---|
| [docs/VERSION_1.pdf](docs/VERSION_1.pdf) / [.md](docs/VERSION_1.md) | release v1.0 — features, protocols, control parameters, results, limitations |
| [docs/DATA_ANALYSIS_1.pdf](docs/DATA_ANALYSIS_1.pdf) | plant identification from the v1.0 baseline data |
| [docs/DATA_COMPARISON_v1_v1.2.pdf](docs/DATA_COMPARISON_v1_v1.2.pdf) | v1.0 vs v1.2: how the start-up overshoot was removed (172 % → 2 %) |
| [docs/PLOTTER_MANUAL.pdf](docs/PLOTTER_MANUAL.pdf) / [.md](docs/PLOTTER_MANUAL.md) | how to start the plotter, every control explained, troubleshooting |
| [docs/wiring_v1.png](docs/wiring_v1.png) | wiring diagram for v1 |
| [CHANGELOG.md](CHANGELOG.md) | version history and versioning policy |
| [docs/motor_control_manual.pdf](docs/motor_control_manual.pdf) | project manual |
| [docs/signal_and_pin_plan.pdf](docs/signal_and_pin_plan.pdf) | signal and pin plan |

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
│   │   ├── PWM_LED_Dimming.slx    Simulink model (code generation + control)
│   │   ├── param.m                controller / timing parameters
│   │   └── ina228.c / ina228.h    polled I2C driver (compiled, currently unused)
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
1. Open `matlab/simulink/PWM_LED_Dimming.slx`.
2. Run `matlab/simulink/param.m` once so `T_Sys_Clk`, `T_sample`, `Kp`, `Ki`, `u_min`, `u_max`
   exist in the base workspace.
3. Press **Build** (Ctrl+B). The blockset generates the project in
   `matlab/simulink/PWM_LED_Dimming.X/` and produces `PWM_LED_Dimming.hex`.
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
