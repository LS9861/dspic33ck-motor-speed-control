# PI vs fuzzy — measured on hardware

Date: 2026-12-07
Data: `python/data/v1.2_modelff/` (PI, 3 runs) and `python/data/fuzzy_v1.0/` (fuzzy, 3 runs).
Same profile, same metrics as the MPC study.

![PI vs fuzzy](comparison_pi_fuzzy.png)

---

## 1. Result table (mean of 3 runs)

| Step | Overshoot PI | Overshoot Fuzzy | Settling PI | Settling Fuzzy | SS error PI | SS error Fuzzy |
|---|---|---|---|---|---|---|
| 0 → 5 | **2.00 %** | **0.00 %** | 0.74 s | 0.73 s | −0.07 | −0.07 |
| 5 → 10 | 1.00 % | 1.00 % | 0.89 s | **0.39 s** | −0.03 | −0.04 |
| 10 → 15 | 0.44 % | 0.44 % | 0.89 s | **0.31 s** | −0.09 | −0.09 |
| 15 → 20 | **0.33 %** | 1.00 % | 0.80 s | **0.26 s** | −0.06 | −0.05 |
| RMS tracking | **6.26 rpm** | 6.40 rpm | | | | |
| Steady ripple | ~0.05 rpm | **0.20 rpm** | | | | |

### Reading

- **Settling: the fuzzy wins, and not by a little** — 0.26–0.39 s against the PI's 0.80–0.89 s
  on the upper steps, i.e. **2–3× faster**.
- **Overshoot: a tie.** The PI is cleaner on the top step (0.33 % vs 1.0 %), the fuzzy is
  cleaner on the first (0 % vs 2 %).
- **Steady-state accuracy: identical** within measurement noise.
- **RMS: slightly worse for the fuzzy** (6.40 vs 6.26) — but the RMS is dominated by the
  reference ramp, so this reflects the ramp tracking, not the step response.
- **Steady ripple: the PI is smoother** (0.05 vs 0.20 rpm).

> **⚠️ Caveat on the settling column — the two controllers see different references.**
> The PI follows the **ramped** reference (`RefRamp1`, +5 rpm/s), so its 0.74–0.89 s settling
> is largely *the ramp it was given*. The fuzzy chain in this build takes **`n_ref` directly**
> (the raw step), which is why it reaches the target in 0.26 s.
>
> So the speed advantage is **partly real, partly the reference shaping**. What is genuinely
> good: the fuzzy reaches the target that fast **without more than 1–2 % overshoot** on a raw
> step. A like-for-like comparison needs either the ramp on both, or on neither — planned as
> the next experiment (remove the ramp from the PI and re-measure).

**Verdict: the fuzzy controller matches the PI on accuracy and beats it on settling, at the
cost of a slightly rougher steady state and far more design effort.** The settling claim is
qualified by the reference difference above.

---

## 2. The design in one view

```
e = n_ref − n                     −5 … +5 rpm
de = change of e                  −20 … +20 rpm/s
                                  ↓
         2 inputs × 5 membership functions
         25 diagonal rules  (if e is Z and de is PS → du is PS)
                                  ↓
         Δu ∈ ±0.05     ×0.05 (gain)     → accumulator → clamp −0.35 … 0.45
                                  ↓
         duty = u_acc + 0.0166·n_ref + 0.463      clamp 0.1 … 0.9
```

The feedforward is the same one the PI uses. The fuzzy only supplies the correction.

---

## 3. Three bugs, three different symptoms

This is the part worth keeping. The fuzzy controller failed three times, each with a symptom
that pointed somewhere else.

### 3.1 The model was "useless" — manual mode and the state machine were dead

| | |
|---|---|
| **Symptom** | with the fuzzy block enabled, *nothing* worked — no manual mode, no Run/Stop, the state machine frozen. Disabling fuzzy fixed everything. |
| **Looked like** | a memory problem (the fuzzy adds code) |
| **Actually** | the generated FIS used **`double`** with **101 output samples**. The dsPIC has a single-precision FPU, so double is emulated — the 10 ms task overran badly and starved everything sharing it. |
| **Fix** | `DataType = single`, `OutputSampleNumber = 21` |

Memory was never the issue: 812 bytes of RAM (9 %) and 17.5 KB of flash (26 %) in both builds.

### 3.2 The speed ran away and the duty pinned at 0.9

| | |
|---|---|
| **Symptom** | duty climbed to 0.9 and stayed; the speed ignored the reference; `u_acc` frozen at +0.303 |
| **Looked like** | integrator wind-up |
| **Actually** | the generated code evaluates membership functions **only inside their range** — an error of −18 rpm against a ±5 rpm universe gives **all memberships zero → no rule fires → output 0**. The fuzzy was blind exactly when it was needed. `evalfis` in MATLAB **clips** the input, which is why the offline simulation tracked perfectly and the hardware did not. |
| **Fix** | `Saturation` blocks on both inputs: `e ∈ [−5, 5]`, `de ∈ [−20, 20]` |

### 3.3 It worked, but oscillated ±5…13 rpm

| | |
|---|---|
| **Symptom** | steady 5–13 rpm limit cycle after the clamp fix |
| **Looked like** | a fuzzy rule problem |
| **Actually** | the loop gain was far too high for a **filtered, delayed** speed feedback: Δu of ±0.042 per 10 ms = 4.2 duty/s ≈ 265 rpm/s of authority. The simulation said "stable" because it had no speed filter and no transport delay. |
| **Fix** | `Δu × 0.1`, then `× 0.05` |

The progression measured:

| Δu gain | overshoot spikes | steady oscillation |
|---|---|---|
| 1.0 | 6.7 – 8 % | 5 – 13 rpm |
| 0.1 | 0.5 – 8 % | 0.20 rpm |
| **0.05** | **0 – 2 %** | **0.20 rpm** |

---

## 4. What this means for the bench

| Controller | Overshoot | Settling | RMS | Effort |
|---|---|---|---|---|
| **PI** | 0.3 – 2 % | 0.74 – 0.89 s | **6.26** | 4 numbers |
| MPC | 2 – 7 % | 1.0 s | 6.58 | QP + trim + model |
| **Fuzzy** | 0 – 2 % | **0.26 – 0.73 s** | 6.40 | 25 rules + 15 MF positions + 3 bug fixes |

- The **fuzzy is the fastest** of the three on step settling.
- It is also the **most expensive to build and debug** — three distinct failure modes that the
  PI never had.
- The **PI remains the best engineering choice** (fewest parts, smoothest steady state), but
  the fuzzy is a legitimate alternative when the plant's non-linearity is better expressed as
  words than as gains.

### What the fuzzy did *not* need

The feedforward still does most of the work. On every setpoint `u_acc` sits within ±0.03 —
i.e. the fuzzy contributes a few percent of the duty. That is the same lesson as the MPC study:
**the model-based feedforward is the valuable part; the controller on top only trims it.**
