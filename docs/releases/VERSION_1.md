# Release v1.0 — working PI speed control with voltage/current telemetry

Date: 2026-12-04
Firmware: `ctrl_12Vmotor_PI.hex` built 23:17
Status: motor speed control, command link, telemetry and the ESP32-C3/INA228
voltage-current bridge all verified on hardware.

---

## 1. What this version does

| Function | State |
|---|---|
| Motor drive (PWM + direction, forward/reverse) | works |
| Encoder speed measurement (QEI, X4) | works |
| Closed-loop speed control (PI + feedforward + ramp) | works |
| Speed reference from the PC (0–30 rpm, 0.5 rpm steps) | works |
| Manual duty mode (PC slider drives the PWM) | works |
| Command link PC → dsPIC (6-byte frame, 20 Hz, sync + XOR) | works |
| Telemetry dsPIC → PC (9 × int16, 100 Hz) | works |
| Bus voltage and motor current (INA228 via ESP32, UART2) | works |
| Live plotter, command panel, CSV/PNG recording | works |

---

## 2. Wiring

See `docs/hardware/wiring_v1.png` for the diagram. Summary:

### dsPIC33CK64MC105 Curiosity Nano

| Pin | Function | Connects to |
|---|---|---|
| RB14 | PWM1H (20 kHz) | L298N **ENA** (jumper removed) |
| RD1 | digital out | L298N **IN1** |
| RD8 | digital out | L298N **IN2** |
| RD10 | digital out | status LED |
| RC8 | QEIA | encoder **A** |
| RC9 | QEIB | encoder **B** |
| RC10 | UART1 TX | PC RX (via the Nano USB-CDC) |
| RC11 | UART1 RX | PC TX (via the Nano USB-CDC) |
| RB10 | UART2 RX | ESP32 **GPIO5** (UART1 TX) |
| RB11 | UART2 TX | not used |
| RB8 / RB9 | SCL1 / SDA1 | reserved for I2C1 (sensor currently on the ESP32) |

### L298N / motor

| L298N | Connects to |
|---|---|
| +12V | 12 V supply **+** |
| GND | 12 V supply **−** and Nano GND |
| +5V | 5 V (module logic supply) |
| ENA | Nano RB14 — **remove the ENA jumper** |
| IN1 / IN2 | Nano RD1 / RD8 |
| OUT1 / OUT2 | motor M+ / M− |

### ESP32-C3 + INA228

| INA228 | Connects to |
|---|---|
| VCC | 3.3 V |
| GND | common ground |
| SDA | ESP32 GPIO0 |
| SCL | ESP32 GPIO1 |
| IN+ / IN− | 15 mΩ shunt in the motor supply |
| VBUS | motor supply node |
| ESP32 GPIO5 | Nano RB10 (UART2 RX) |
| ESP32 USB | PC (optional monitor) |

All grounds (12 V supply, L298N, Nano, ESP32) must be common.

---

## 3. Communication protocols

### 3.1 PC → dsPIC — UART1, 115200, 20 Hz, 6 bytes

| Byte | Field | Values |
|---|---|---|
| 0 | sync | `0xA5` |
| 1 | **flags** | bit0: 1 = Run / 0 = Stop — bit1: 1 = Manual duty / 0 = speed PI |
| 2 | direction | 0 = forward, 1 = reverse |
| 3 | duty | 0…100 % (used in Manual) |
| 4 | rpm reference | `round(rpm × 2)` |
| 5 | checksum | XOR of bytes 0…4 |

Examples: `A5 00 00 28 00 8D` (stop), `A5 01 00 28 00 8C` (run, PI),
`A5 03 00 28 00 8E` (run, manual).

### 3.2 dsPIC → PC — UART1, 115200, 100 Hz, 19 bytes

`0xA5` + nine little-endian `int16`:

| # | Channel | Scale |
|---|---|---|
| 1 | n_ref | ×10 rpm |
| 2 | n_shaft_f | ×10 rpm |
| 3 | u_sat | ×1000 |
| 4 | duty_cmd | ×1000 |
| 5 | i_motor_meas | ×100 A |
| 6 | v_bus_meas | ×100 V |
| 7 | e_n (ramped reference) | ×10 rpm |
| 8 | cnt_frame | ×1 |
| 9 | err (n_ref − n_shaft) | ×10 rpm |

### 3.3 ESP32 → dsPIC — UART2, 115200, 20 Hz, 6 bytes

| Byte | Field |
|---|---|
| 0 | `0xA5` |
| 1–2 | VBUS ×100, big-endian |
| 3–4 | current ×100, signed, big-endian |
| 5 | XOR of bytes 0…4 |

The dsPIC validates the frame and holds the last good value when it fails.

---

## 4. Control structure and parameters

```
n_ref ──► rate limiter (5 rpm/s) ──►( + )──► PI ──►( + )──► ModeSw ──► clamp 0.1…0.9 ──► PWM
                                      ▲             ▲          ▲
                               n_shaft_f (QEI)   feedforward   manual duty (PC)
                                                0.55 if n_ref > 0.5
```

| Parameter | Value | Where |
|---|---|---|
| Sample time `T_sample` | 0.01 s | `matlab/simulink/param.m` |
| System base `T_Sys_Clk` | 0.001 s | `matlab/simulink/param.m` |
| Proportional gain `Kp` | **0.04** duty/rpm | `matlab/simulink/param.m` |
| Integral gain `Ki` | **0.20** duty/(rpm·s) | `matlab/simulink/param.m` |
| Output limits `u_min` / `u_max` | 0.0 / 0.9 | `matlab/simulink/param.m` |
| PID anti-windup | back-calculation, Kb = 10 | PID block |
| Feedforward | 0.55 when `n_ref > 0.5` | `FeedFwd` block |
| Reference ramp | +5 rpm/s, −20 rpm/s | `RefRamp` block |
| Duty floor (final clamp) | 0.10 | `SatDuty` downstream |
| PWM frequency | 20 kHz | PWM block |

Plant characteristics measured on this machine:

| Duty | Speed |
|---|---|
| 50 % | does not move (stiction) |
| 63 % | ≈ 9.8 rpm |
| 90 % | ≈ 22 rpm |
| 100 % | ≈ 25 rpm |

That dead zone is why the feedforward and the ramp exist.

---

## 5. Verified results

| Test | Result |
|---|---|
| 10 rpm step | settles ≈ 10 rpm, small overshoot, ~2 s with the ramp |
| 20 rpm step | settles ≈ 20 rpm, minimal overshoot |
| Reverse | works, encoder sign consistent |
| Manual mode | slider drives the PWM, Run/Stop still brakes |
| Bus voltage | 12.01 V (INA228, cross-checked with the ESP32 serial monitor) |
| Current, no load | ≈ 0.10 A at 100 % duty |
| Encoder counts/rev | 12 083.8 measured (theoretical 12 100) |

---

## 6. Known limitations (to fix in later versions)

- **No command timeout**: if the PC stops sending, the last command is held.
- **No over-current or over-voltage protection** yet.
- **Startup overshoot** on large steps — mitigated by the ramp, solved properly by a model-based
  feedforward.
- **dsPIC I2C path not used**: `ina228.c` is compiled and linked but cannot be called from
  Simulink under R2018a (`C Function Call` mask init fails, `coder.ceval` needs an S-function mex).
  The sensor therefore runs on the ESP32 bridge.
- **Manual ↔ PI switching is not bumpless** (duty steps when toggling).
- Telemetry has no error/validity flag beyond the sync byte.

---

## 7. Build and flash

1. MATLAB R2018a + MPLAB Device Blocks for Simulink 3.63.20 + MPLAB X 6.35 + XC-DSC 3.31.
2. Open `matlab/simulink/ctrl_12Vmotor_PI.slx (or ctrl_12Vmotor_MPC.slx)`, run `matlab/simulink/param.m` once.
3. **Build** (Ctrl+B) -> `matlab/simulink/ctrl_12Vmotor_PI.X/ctrl_12Vmotor_PI.hex`.
4. Flash with the MPLAB X IPE or *Make and Program Device*.

---

## 8. Changelog

| Version | Date | Change |
|---|---|---|
| **v1.0** | 2026-12-04 | First working release: motor, encoder, PI + feedforward + ramp, command link, 9-channel telemetry, manual mode, voltage/current bridge |
