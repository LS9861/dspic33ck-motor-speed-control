# Release v2.0 — three controllers, full telemetry, fault codes

Date: 2026-12-07
Status: PI (production), MPC and fuzzy (research) all built and measured on the same hardware,
same profiles, same metrics. Telemetry expanded to 11 channels with DTC fault codes.

| Firmware | Built | Size | Role |
|---|---|---|---|
| `ctrl_12Vmotor_PI.hex` | 15:09 | 58 744 B | production controller |
| `ctrl_12Vmotor_MPC.hex` | 12:14 | 72 379 B | research |
| `ctrl_12Vmotor_Fuzzy.hex` | 14:17 | 73 668 B | research |

---

## 1. What changed since v1.0

| Area | v1.0 | v2.0 |
|---|---|---|
| Controllers | PI only | **PI, MPC, fuzzy** — one model each |
| Telemetry | 9 × int16 | **11 × int16** (+`mode`, +`faults`) |
| Fault handling | none | **DTC bitmask**, 6 codes |
| Plant model | none | identified: first-order + dead zone + delay, fit 96.9 % |
| Feedforward | constant 0.55 | model-based `0.0166·n_ref + 0.463` |
| Documentation | 1 release + 2 notes | **guides, analysis, comparisons** by controller |
| Stop behaviour | duty held at the FF | **gated to 0** below 0.5 rpm (fuzzy) |

---

## 2. The three controllers

| Metric | PI v1.2 | MPC v2.2 | Fuzzy v1.0 |
|---|---|---|---|
| Overshoot 0→5 rpm | 2.0 % | 7.3 % | **0.0 %** |
| Settling (ramped ref) | 0.74 s | 1.0 s | 0.73 s |
| Settling (raw ref) | **185 % overshoot** | — | 0.73 s, **0 %** |
| RMS tracking | **6.26 rpm** | 6.58 rpm | 6.40 rpm |
| Steady error | 0.063 rpm | **0.048 rpm** | ~0.06 rpm |
| Ripple | **0.05 rpm** | — | 0.20 rpm |
| Effort | **4 numbers** | QP + trim + model | 25 rules + 3 bugs |

**Winner on balance: the PI** (simplest, smoothest, and with the ramp it is good enough).
**Winner on raw-step tracking: the fuzzy** — and the experiment that proved it was removing the
PI's ramp, which sent it to 185 % overshoot while the fuzzy stayed at 0 %.

The recurring finding across all three: **the feedforward does most of the work.** The fuzzy's
accumulator stays within ±0.03 of the feedforward duty at every setpoint; the MPC needed an
integral trim on top of its model. The measured plant model was the valuable part, not the
controller on top of it.

---

## 3. Telemetry — 11 channels

| # | Name | Scale | Content |
|---|---|---|---|
| 1 | `n_ref` | ×10 | reference speed |
| 2 | `n_shaft_f` | ×10 | measured speed |
| 3 | `u_sat` | ×1000 | controller output before the clamp |
| 4 | `duty_cmd` | ×1000 | duty actually applied |
| 5 | `i_motor_meas` | ×100 | motor current |
| 6 | `v_bus_meas` | ×100 | bus voltage |
| 7 | `en` | ×1 | 1 = running |
| 8 | `cnt_frame` / debug | ×1 | frame counter, or `u_acc` during fuzzy tuning |
| 9 | `err` | ×10 | speed error |
| 10 | `mode` | ×1 | 0 = controller, 1 = manual |
| 11 | `faults` | ×1 | **DTC bitmask** |

Frame: `[0xA5][14 int16...]` = 23 bytes at 100 Hz. The plotter decodes the DTC and shows the
fault name in the status bar.

---

## 4. Fault codes (DTC)

| Code | Meaning |
|---|---|
| 1 | over-current |
| 2 | over-voltage |
| 3 | communication lost |
| 4 | motor fault |
| 5, 6 | reserved |

Bit *n* of the `faults` word = DTC *n*. `StatusWord` passes the code through (range-gated 0…63);
the previous version sent a boolean.

---

## 5. The stop/start fix

At a zero reference the controller was still commanding the feedforward intercept (~46 % duty),
because `duty = u_acc + 0.0166·n_ref + 0.463` and the constant is added unconditionally.

Fixed in the fuzzy model:

```
n_ref > 0.5 ──┬──► Switch ──► duty      (0 when the reference is ~0)
              └──► Product ──► u_acc     (accumulator reset while gated)
```

The switch alone would hide the output but leave the accumulator wound up, giving a kick on the
next start — hence both.

**Not yet in PI and MPC.** Both still add their feedforward constant at zero reference; the same
gate is the next task.

---

## 6. Documentation map

| Document | What |
|---|---|
| `docs/guides/setup/` | plotter, pin plan |
| `docs/guides/system-id/` | identification walkthrough + app tutorial |
| `docs/guides/pi/` | how the gains were found (Bode, root locus, step) |
| `docs/guides/mpc/` | MPC explained, every parameter |
| `docs/guides/fuzzy/` | designer walkthrough + **block-by-block reference** |
| `docs/analysis/pi/` | plant ID, feedforward fix |
| `docs/analysis/mpc/` | model and five rounds |
| `docs/analysis/fuzzy/` | loop simulation |
| `docs/analysis/comparisons/` | **PI vs MPC**, **PI vs fuzzy** (+ reference-shaping experiment) |

---

## 7. Known issues and next steps

| # | Item | Priority |
|---|---|---|
| 1 | Zero-reference gate missing in PI and MPC | high |
| 2 | LED fault indicator (blink the DTC) — designed, not implemented | medium |
| 3 | DTC codes tested only for the over-current path | medium |
| 4 | `e_n` and `err` telemetry channels unreliable (remapped for debugging) | low |
| 5 | Neural-network controller — not started | optional |
| 6 | MPC fuzzy-gate parity re-measure | optional |

---

## 8. How to build

```matlab
cd matlab/simulink
run('param.m')                      % numbers, limits, timing
addpath('..\controllers\fuzzy');    % fuzzy only
fuzzy_init                          % loads motor_fuzzy into the workspace
rtwbld('ctrl_12Vmotor_Fuzzy')       % or _PI / _MPC
```

Then flash `ctrl_12Vmotor_<name>.X/ctrl_12Vmotor_<name>.hex` with MPLAB X or the blockset's
programmer.

Plotters and recordings: `python/plot_signals.py`, data in `python/data/<version>/`.
