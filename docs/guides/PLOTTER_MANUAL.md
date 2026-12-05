# Plotter and command panel — user manual

Live telemetry, motor commands and data logging for the dsPIC33CK motor controller.

---

## 1. Install (once)

```
python -m pip install pyserial numpy pyqtgraph PySide6
```

Python 3.9+ recommended.

---

## 2. Start

```
cd F:\All_AboutProject\DC12V_MotorControl_Microchip_Matlab
python python\plot_signals.py --port COM4
```

- Replace `COM4` with the port of the **dsPIC Curiosity Nano** (check *Device Manager → Ports*).
- Without `--port`, the script tries to find the port automatically.
- The window starts in **receiving** mode; the status bar at the bottom shows
  `receiving | rate 100 Hz | frames … | skipped … | bad chk … | tx …`.
- Command frames are sent **50 times per second** by default (`--cmd-rate 90` is the hardware
  ceiling: the dsPIC drains at most 6 bytes per 10 ms and a frame is 6 bytes).
- `tx` counts the command frames this program has sent. If `tx` keeps increasing while the
  plots freeze, the problem is on the receive side, not the sender.

**Only one program may own the COM port.** Close the plotter before running
`tx_test.py`, `uart_monitor.py` or the MPLAB X terminal.

---

## 3. The command bar

```
Motor  [Run] [Stop] [✓ Manual] [Forward ▾]  ===slider===  40 %  ref [10.0 rpm] [typed cmd]  status
```

| Control | Function |
|---|---|
| **Run** | enable (flag bit 0 = 1). The motor only moves while Run is active — in both modes |
| **Stop** | disable (flag bit 0 = 0). Brakes the bridge (IN1 = IN2 = 0) |
| **Manual** | mode (flag bit 1). ✓ = the duty slider drives the PWM; ✗ = the speed PI drives it |
| **Forward / Reverse** | direction (flag bit 2) |
| **Slider** | manual duty 0…100 % — used only in Manual mode |
| **ref … rpm** | speed reference 0…30.0 rpm in 0.5 rpm steps — used only in PI mode. Applies on **Enter** (or with the arrows) |
| **Profile ▾ + Profile** | runs a scripted step sequence and records it automatically (see §3.1) |
| **typed box** | `d 40` duty, `n 12.5` rpm reference, `f` / `r` forward / reverse, `s` stop |
| **status** | `PI RUN 40 % fwd | ref 10.0 rpm` |

The frame is sent 20 times per second continuously, so Run/Stop and any change take
effect within 50 ms.

### 3.1 Scripted step profiles (data collection)

Select the profile in the dropdown, then press **Profile**:

| Profile | Sequence (seconds per step) |
|---|---|
| **Closed loop** | 0 → 2 s → 5 rpm 5 s → 10 rpm 5 s → 15 rpm 5 s → 20 rpm 5 s → 0 |
| **Open loop** | 0 → 2 s → 60 % 5 s → 70 % 5 s → 80 % 5 s → 90 % 5 s → 0 |

- Recording starts automatically and stops at the end; the CSV lands in `python/data/`.
- The button turns into **Abort** while running; pressing it stops the motor and closes the file.
- The mode (Manual / PI) is set by the profile itself, so you don't touch the checkboxes.

Each CSV row carries two extra columns so the analysis knows exactly where each step is:

```
t_s, segment, target, n_ref, n_shaft_f, u_sat, duty_cmd,
i_motor_meas, v_bus_meas, e_n, cnt_frame, err, mode, faults
```

| Column | Meaning |
|---|---|
| `t_s` | seconds since the recording started |
| `segment` | index of the step (0…5) |
| `target` | commanded value for that segment (rpm or %) |

### Typical sessions

**Speed control (closed loop)**
1. `Manual` unchecked.
2. Type `10` in the ref box → Enter.
3. Press **Run**.
4. The motor ramps to 10 rpm; watch `n_shaft_f` and `err`.

**Open-loop duty (manual)**
1. Tick **Manual**.
2. Press **Run**.
3. Move the slider — the duty is applied directly.

> In manual the motor needs ≈ 50 % duty to start turning; below that it stalls.

---

## 4. The plots

Four tiles, each with two channel selectors (**A** and **B**) in its header.

| Channel | Unit | Meaning |
|---|---|---|
| `n_ref` | rpm | reference you typed |
| `n_shaft_f` | rpm | measured shaft speed (filtered) |
| `e_n` | rpm | reference after the soft-start ramp |
| `err` | rpm | `n_ref − n_shaft_f` |
| `duty_cmd` | – | duty actually applied (0…1) |
| `u_sat` | – | controller output before the manual/PI switch |
| `v_bus_meas` | V | bus voltage (INA228 via ESP32) |
| `i_motor_meas` | A | motor current (INA228 via ESP32) |
| `cnt_frame` | – | raw encoder count |
| `mode` | – | 0 = controller, 1 = manual |
| `faults` | – | DTC bitmask (see below) |

**Diagnostic trouble codes (DTC)** — channel 11, encoded as a bitmask

| DTC | Meaning | Bit weight |
|---|---|---|
| 1 | motor over-current | 1 |
| 2 | motor over-voltage | 2 |
| 3 | comm fault (PC / plotter → MCU) | 4 |
| 4 | motor fault (from the safety chart) | 8 |
| 5 | reserved | 16 |
| 6 | reserved | 32 |

The value on the channel is the **sum** of the active codes, so several faults can be
reported at once:

| Value | Meaning |
|---|---|
| 0 | no fault |
| 1 | DTC 1 only |
| 5 | **DTC 1 + DTC 3** (over-current and comm fault) |
| 10 | DTC 2 + DTC 4 |
| 63 | all six |

The plotter decodes every set bit and lists them in the status bar, e.g.
`DTC 1: motor over-current  DTC 3: comm fault`.

Toolbar:

| Button | Function |
|---|---|
| **Pause / Resume** | freeze the plots (telemetry keeps running) |
| **Freeze Y** | lock the Y axis |
| **History [s]** | how much time is visible |
| **Record** | write the received frames to CSV in `python/data/` |
| **Save PNG** | screenshot of the window into `python/plots/` |
| **Export window** | CSV of the currently visible window |
| **Clear** | wipe the buffers |

---

## 5. Expected values (sanity checks)

| Signal | Expected |
|---|---|
| `v_bus_meas` | ≈ 12.0 V (supply voltage) |
| `i_motor_meas` | ≈ 0.1 A at 100 % no load, 0.3–1.5 A loaded |
| `n_shaft_f` | follows the reference within ~1 s |
| `err` | ≈ 0 in steady state |
| `duty_cmd` | ≈ 0.5 at 10 rpm, ≈ 0.9 at 20+ rpm |
| status bar | `rate 100 Hz`, `bad chk 0` |

---

## 6. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `cannot open COM4` | the plotter (or another terminal) already owns the port — close it |
| `waiting for data`, rate 0 Hz | wrong port, or the firmware isn't running — check the Nano |
| `bad chk` growing | serial noise; check the USB cable / baud 115200 |
| `v_bus_meas` stays 0 | ESP32 bridge not connected or not powered; check GPIO5 → RB10 and common ground |
| Motor doesn't move, `duty_cmd` > 0.5 | **Stop** is active (brake), or the L298N ENA jumper is still fitted |
| Motor stalls at low duty | the ≈ 50 % dead zone — use more duty or the PI mode |
| Values jump when switching Manual | expected (not bumpless yet) |

---

## 7. Quick command reference

```
python python\plot_signals.py --port COM4      # normal use
python python\encoder_cal.py --port COM4 --turns 10   # encoder calibration
python python\tx_test.py --port COM4 --byte 0x55      # inject a raw command
python python\uart_monitor.py --port COM4             # plain serial dump
```
