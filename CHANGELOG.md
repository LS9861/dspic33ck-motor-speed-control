# Changelog

All notable changes to this project are documented here.

## Versioning

```
vMAJOR.MINOR
```

| Part | Bumped when |
|---|---|
| **MAJOR** | a big change: different controller family (MPC, NN), new hardware, protocol break, or a change that makes old plotter/firmware incompatible |
| **MINOR** | small but user-visible additions or fixes on the same architecture (new signal, new mode, tuning change, bug fix) |

Every release gets:

1. an entry here,
2. an updated `docs/VERSION_x.md` (+ `.pdf`),
3. a git tag: `git tag v1.0 && git push --tags`.

---

## [v2.0] — 2026-12-07

**Three controllers measured, telemetry complete, release notes written.** The bench is closed
for now; the remaining items are listed in `docs/releases/VERSION_2.pdf`.

### Added
- **`docs/releases/VERSION_2.pdf`** — release notes: firmware table, the three-controller
  result, 11-channel telemetry, DTC codes, the stop/start fix, and the known-issues list.
- **Zero-reference gate** in the fuzzy model: duty forced to 0 below 0.5 rpm, accumulator reset
  while gated (`FzRefThr`, `FzRefOn`, `FzGate`, `FzZero`, `FzAccProd`).
- Reference-shaping experiment: PI without the ramp overshoots **185 %**, the fuzzy **0 %** on
  the same raw step (`python/data/v1.2_noramp/`).

### Changed
- `FUZZY_BLOCKS` now documents the gate blocks and why the switch alone is not enough.

### Known issues carried forward
| # | Item |
|---|---|
| 1 | Zero-reference gate missing in PI and MPC models |
| 2 | LED fault indicator not implemented (blink the DTC) |
| 3 | `e_n` / `err` telemetry channels unreliable after the debug remap |
| 4 | Neural-network controller not started |

---

## [v1.4] — 2026-12-07

**The fuzzy controller joined the bench.** 25 rules, two inputs, fuzzy-PI accumulator — it
matched the PI on accuracy and settles 2–3× faster, at 3× the design effort.

### Added
- **Fuzzy controller** designed (`matlab/controllers/fuzzy/motor_fuzzy.fis`): 2 inputs
  (`e`, `de`), 5 membership functions each, 25 diagonal rules, output Δu.
- **`ctrl_12Vmotor_Fuzzy.slx`** — the controller wired into a model: error/derivative chain,
  input clamps, FIS block, ×0.05 gain, accumulator, feedforward, duty clamp.
- **`FUZZY_BLOCKS.pdf`** — block-by-block reference with every parameter and its purpose.
- **`FUZZY_APP.pdf`** — the design and the Fuzzy Logic Designer walkthrough.
- **`DATA_COMPARISON_PI_vs_FUZZY.pdf`** — the measured result and the three-bug story.
- **Modified telemetry** for the debug session: channel 3 = controller output before the clamp,
  channel 8 = the fuzzy accumulator (`u_acc`).
- Fuzzy data: `python/data/fuzzy_v1.0/` (final) and `fuzzy_dev/` (the 11 development runs).

### Fixed (in order, each a different symptom)
1. **Whole model dead** (no manual, no state machine) — the FIS was generated in `double` with
   101 output samples and overran the 10 ms task. → `single`, 21 samples.
2. **Speed runaway, duty pinned** — an error beyond the FIS universe gave zero memberships,
   so **no rule fired**; the generated code does not clip out-of-range inputs (MATLAB's
   `evalfis` does). → saturation blocks on both inputs.
3. **±5…13 rpm limit cycle** — loop gain too high for the filtered, delayed speed feedback.
   → Δu gain 0.1, then 0.05.

### Measured outcome

| | PI | MPC | Fuzzy |
|---|---|---|---|
| Overshoot 0→5 rpm | 2.0 % | 7.3 % | **0.0 %** |
| Settling | 0.74 s | 1.0 s | **0.26–0.39 s** |
| RMS | **6.26** | 6.58 | 6.40 |
| Steady error | 0.063 rpm | **0.048** | ~0.06 rpm |

### Known issues
- `e_n` and `err` telemetry channels are unreliable — they have been remapped for debugging.
- The fuzzy takes the **raw** reference while the PI follows the ramp (re-measure planned).
- No command timeout; no over-current protection.

---

## [v1.3] — 2026-12-05

**Controller verdict: the PI stays.** The MPC was implemented, tuned through five variants and
measured on the same profiles; the PI won 3 of 4 performance metrics and is far simpler.

### Added
- **Plant identification** from measured step data: first-order + dead zone + delay, fit 96.9 %
  (`docs/analysis/MODEL_AND_MPC_v2.pdf`).
- **MPC controller** (`matlab/controllers/mpc/mpc_ctl.m`): condensed QP, projected-gradient solver
  (codegen-safe), offset-free integral trim, optional current constraint, rate limits.
- **Two models**: `ctrl_12Vmotor_PI.slx` (production) and `ctrl_12Vmotor_MPC.slx` (research),
  replacing the old `PWM_LED_Dimming.slx`.
- **Data analysis documents**: v1.0 baseline, v1.0→v1.2 comparison, model + MPC design,
  PI vs MPC (five rounds, 13 pages).
- **MPC explainer** for future reference (`docs/guides/MPC_EXPLAINED.pdf`).
- Scripted test profiles in the plotter (Closed loop / Open loop / Open low) with automatic
  recording and `segment` / `target` columns in the CSV.
- Command rate raised to 50 Hz (`--cmd-rate`, max 90 Hz) with a `tx` counter.

### Changed
- Feedforward is now model-based (lookup from the measured plant) instead of the constant 0.55.
- PID external reset on stop/manual — no integrator carry-over between runs.
- Documentation reorganised into `docs/releases|analysis|guides|hardware`.

### Measured outcome
| | PI v1.2 | Best MPC |
|---|---|---|
| Overshoot 0→5 rpm | **2.0 %** | 7.3 % |
| Settling | **0.74 s** | 1.0 s |
| RMS | **6.26 rpm** | 6.58 rpm |
| Steady error | 0.063 rpm | **0.048 rpm** |

### Known issues
- `e_n` and `err` telemetry channels are stuck at 1.0 (remapped during the safety edits).
- No command timeout, no over-current protection (deferred: R&D phase).

---

## [v1.0] — 2026-12-04

First working release.

### Added
- PWM motor drive on RB14, direction on RD1/RD8 (L298N), 20 kHz.
- Quadrature encoder on RC8/RC9, X4 decoding, filtered speed measurement.
- Closed-loop speed control: PI + dead-zone feedforward (0.55) + reference ramp (+5 rpm/s).
- Manual / closed-loop mode select (flag bit 1 of the command frame).
- Command link PC → dsPIC: 6-byte frame, 20 Hz, sync + XOR checksum, hold on invalid.
- Telemetry dsPIC → PC: 9 × int16 at 100 Hz (rpm reference, speed, duty, voltage, current,
  ramped reference, raw count, error).
- Bus voltage and motor current through an INA228 read by an ESP32-C3 and forwarded on UART2.
- Python plotter/command panel: 4 tiles, 2 channels each, Run/Stop/Manual, duty slider,
  rpm reference box, typed commands, CSV/PNG recording.
- Documentation: wiring diagram, release notes, plotter manual.

### Verified
- 10 rpm and 20 rpm steps track the reference; reverse works.
- Bus voltage 12.0 V, current 0.10 A at 100 % no load.
- Encoder calibration 12 083.8 counts per output revolution (theoretical 12 100).

### Known issues
- No command timeout, no over-current / over-voltage protection.
- Startup overshoot on large steps (dead zone); mitigated by the ramp.
- Manual ↔ PI switching is not bumpless.
- dsPIC I2C path unused (R2018a blockset limitation); sensor runs on the ESP32.
