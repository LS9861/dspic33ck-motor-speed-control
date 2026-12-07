# Fuzzy controller — block-by-block reference

Every block of the fuzzy chain as implemented in `ctrl_12Vmotor_Fuzzy.slx`, why it exists, and
what happens if you change it. All names match the model's block names.

![block diagram](fuzzy_block_diagram.png)

---

## 1. The signal path in one line

```
n_ref ──►( + )──► e ──► clamp ±5 ──────────────┐
n_shaft ►(−)         │                          ├──► Mux[e;de] ──► FIS ──► ×0.05 ──► + ──► clamp ──┐
                     └► z⁻¹ ─►( + )(−) ─► ×100 ─┘                                      ▲           │
                                                                                     z⁻¹ ───────────┤
                                                                                                     ▼
                                        0.0166·n_ref + 0.463  ──────────────────────────────► ( + ) ──► clamp 0.1…0.9 ──► duty
```

---

## 2. The blocks

### Inputs

| Block | Type | Setting | Why |
|---|---|---|---|
| **`FzFromNref`** | From | tag `n_ref` | the raw reference from the PC. **Note:** the PI uses the *ramped* reference — this is a deliberate difference, documented in the comparison |
| **`FzFromNfb`** | From | tag `n_shaft_f` | the measured speed (filtered by the firmware) |

### Error and its rate

| Block | Type | Setting | Why | If you change it |
|---|---|---|---|---|
| **`FzSumE`** | Sum | `+−` | `e = n_ref − n_shaft`. Positive = too slow | — |
| **`FzPrev`** | Unit Delay | IC 0, Ts `T_sample` | remembers the previous error for the derivative | — |
| **`FzSumDE`** | Sum | `+−` | `Δe = e − e_prev` (change per sample) | — |
| **`FzGainDE`** | Gain | **1/Ts = 100** | converts "per sample" to "per second" (rpm/s) | if you remove it, `de` becomes rpm/sample — the FIS range then needs rescaling |
| **`FzSatE`** | Saturation | **−5 … +5** | **critical**: clamps the error to the FIS universe. Without it, an out-of-range `e` gives all-zero memberships and **no rule fires** (the generated code does not clip; MATLAB's `evalfis` does) | widening it lets bigger errors saturate the MFs differently |
| **`FzSatDE`** | Saturation | **−20 … +20** | same, for the rate. Real `de` reaches ±500 rpm/s, so this saturates almost always — it keeps the FIS valid but the damping term is coarse | a filtered derivative here would give a usable damping term |

### The fuzzy block

| Block | Setting | Why |
|---|---|---|
| **`FuzzyCtl`** | FIS `motor_fuzzy`, **DataType `single`**, **OutputSampleNumber 21**, **Code generation** | `single` = the dsPIC FPU; `double` was emulated and overran the 10 ms task. 21 points (not 101) = 5× less work in the centroid. **Code generation** is what makes it compile instead of running in MATLAB |
| **`FzMux`** | 2 inputs | builds the vector `[e ; de]` — the **order must match the FIS input order** (`e` first, `de` second) |

### Output scaling and the accumulator

| Block | Type | Setting | Why | If you change it |
|---|---|---|---|---|
| **`FzGainDU`** | Gain | **0.05** | the FIS outputs Δu up to ±0.05; this scales it down. At ×1 the loop was too fast for the filtered/delayed speed feedback and produced a **5–13 rpm limit cycle** | smaller = smoother but slower; larger = faster but eventually oscillates |
| **`FzAcc`** | Sum `++` | — | `u_acc = Δu + u_acc` — the accumulator. **This is the integral action** of the fuzzy PI | — |
| **`FzAccSat`** | Saturation | **−0.35 … 0.45** | bounds the accumulator. It **must allow negative** values: with `0…0.45` the controller could only ever *add* duty and could never correct an overshoot | widen for more authority, but the duty clamp still applies downstream |
| **`FzAccDly`** | Unit Delay | IC **0**, Ts `T_sample` | the `z⁻¹` in the feedback — without it, the sum would be an algebraic loop | IC sets the starting duty offset (0 = start from the feedforward alone) |

### Feedforward

| Block | Type | Setting | Why |
|---|---|---|---|
| **`FzFFg`** | Gain | **0.0166** | slope of the measured plant: `duty ≈ 0.0166·n_ref + 0.463` is the inverse of `n = 60.3·(duty − 0.475)` |
| **`FzFFk`** | Constant | **0.463** | the intercept — the dead zone plus the offset of the fit |
| **`FzSumFF`** | Sum `+++` | — | `u_sat = u_acc + FF` — the controller output **before** the duty clamp |
| **`FzDutySat`** | Saturation | **0.1 … 0.9** | the actuator limit |

### Zero-reference gate (added after the "PWM active at standstill" finding)

At `n_ref = 0` the chain above still outputs `0.463` (46 % duty), because the feedforward
intercept is added unconditionally. The motor does not turn — 0.463 is just below the 0.475 dead
zone — but the bridge stays switching, and telemetry looks broken.

| Block | Type | Setting | Why |
|---|---|---|---|
| **`FzRefThr`** | Constant | **0.5** | the standstill threshold in rpm |
| **`FzRefOn`** | Relational | `n_ref > 0.5` | enable |
| **`FzGate`** | Switch | `u2 ~= 0` | duty when enabled, **0** when not |
| **`FzZero`** | Constant | **0** | the gated output |
| **`FzAccProd`** | Product | `**` | multiplies the accumulator feedback by the enable → **`u_acc` = 0** while stopped |

**Why both a switch and a product:** the switch alone hides the output but leaves `u_acc` wound
up. On the next Run the controller would start from `FF + u_acc` and kick. The product resets the
integrator so every start begins at the feedforward alone.

```
stopped, switch only:      u_acc = 0.30 kept  →  Run  →  duty = FF + 0.30  (kick)
stopped, switch + product: u_acc = 0.00 kept  →  Run  →  duty = FF          (clean)
```

---

## 3. Why each part exists — the short version

| Part | Job |
|---|---|
| `FzSumE` / `FzGainDE` | turn speed into an **error** and an **error rate** the FIS understands |
| `FzSatE` / `FzSatDE` | keep the FIS inside its universe (the first big bug) |
| `FuzzyCtl` | the 25-rule map: *how much duty for this error and rate* |
| `FzGainDU` | set how **fast** the fuzzy acts (the third big bug) |
| `FzAcc` + `FzAccDly` + `FzAccSat` | **integrate** Δu into a duty offset, with limits |
| `FzFFg` / `FzFFk` | supply the steady-state duty so the fuzzy only trims |
| `FzDutySat` | never exceed the bridge's usable range |

---

## 4. What to touch when you retune

| Symptom | Block to change | Direction |
|---|---|---|
| oscillates in steady state | `FzGainDU` | ↓ (0.05 → 0.02) |
| too sluggish | `FzGainDU` | ↑ (0.05 → 0.1), watch for the limit cycle |
| steady-state offset | `FzAccSat` range, or add an integral gain | widen / add `Ki·e` term |
| overshoot on steps | FIS rules (`Z` row) or `FzGainDU` | ↓ |
| duty saturates at 0.9 | `FzFFk` / `FzFFg` (feedforward too high) | re-fit the feedforward |
| model "dies" (no manual, no state machine) | `FuzzyCtl` data type / samples | `single`, 21 |

---

## 5. The two numbers that are easy to get wrong

```
FzGainDE = 1/Ts = 100     →  de is in rpm/s
FzGainDU = 0.05           →  the loop gain
```

Get the first wrong and the derivative input saturates permanently (dead damping).
Get the second wrong and the controller either oscillates or crawls.

Everything else in this chain is a limit or a fixed feedforward constant that should not need
touching once the plant model is right.

---

## 6. Related files

| File | Content |
|---|---|
| `matlab/controllers/fuzzy/motor_fuzzy.fis` | the FIS (text — you can read the rules) |
| `matlab/controllers/fuzzy/fuzzy_init.m` | loads the FIS into the workspace before building |
| `matlab/controllers/fuzzy/fuzzy_build_and_plot.m` | rebuilds the FIS and its figures |
| `docs/guides/fuzzy/FUZZY_APP.pdf` | how to design the FIS in the designer |
| `docs/analysis/comparisons/DATA_COMPARISON_PI_vs_FUZZY.pdf` | the measured result |
