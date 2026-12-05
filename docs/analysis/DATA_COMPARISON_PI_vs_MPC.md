# PI vs MPC on hardware — the real result

Date: 2026-12-05
Data: `python/data/v1.2_modelff/` (PI, 3 runs) and the MPC runs recorded at 20:33–20:35 (3 runs).
Both used the same 5-step profile (0 → 5 → 10 → 15 → 20 rpm, 5 s per step).

![PI vs MPC](comparison_pi_mpc.png)

---

## 1. Result table (mean of 3 runs)

| Step | Overshoot PI | Overshoot MPC | Steady error PI | Steady error MPC | Settling PI | Settling MPC |
|---|---|---|---|---|---|---|
| 0 → 5 rpm | **2.0 %** | 2.7 % | **−0.07 rpm** | −0.22 rpm | **0.74 s** | 0.98 s |
| 5 → 10 rpm | **1.0 %** | 5.3 % | **−0.03 rpm** | −0.17 rpm | **0.89 s** | 1.19 s |
| 10 → 15 rpm | **0.4 %** | 2.0 % | **−0.09 rpm** | −0.14 rpm | **0.89 s** | 0.99 s |
| 15 → 20 rpm | **0.3 %** | 2.2 % | −0.06 rpm | **−0.001 rpm** | **0.80 s** | 0.96 s |
| RMS tracking | **6.26 rpm** | 6.67 rpm | | | | |

**The PI wins on hardware.** Not marginally — it is faster, overshoots less and holds the
setpoint better everywhere except exactly at 20 rpm.

## 2. Why the MPC lost, when the simulation said it would win

### 2.1 No integral action → steady-state offset

The MPC regulates on its **model**. Where the model is slightly wrong, the MPC happily settles
at the wrong speed, because from its point of view the target is reached:

| Step | duty applied | model says | measured |
|---|---|---|---|
| 5 rpm | 0.550 | 5.64 rpm | **4.79 rpm** |
| 10 rpm | 0.634 | 10.63 rpm | **9.85 rpm** |
| 15 rpm | 0.711 | 15.21 rpm | **14.87 rpm** |
| 20 rpm | 0.786 | 19.66 rpm | **20.00 rpm** |

The model was identified on open-loop data at **60–90 % duty** (7.9–25.9 rpm). At 5–15 rpm the
real machine has a *lower* gain than that fit predicts, so the MPC stops short. At 20 rpm the
model is accurate, and there the MPC is the best controller of the two (−0.001 rpm).

**A PI cannot get this wrong**: its integrator keeps pushing until the measured speed equals the
reference. That is the whole reason the PI has no offset.

### 2.2 The move penalty makes it sluggish

`R = 0.3` plus the rate limit `±0.04` duty per sample make the MPC conservative. In the
simulation the cost was tuned against a perfect model, where slowness is harmless; on hardware
it shows up as a ~0.2 s lag at the start of every step and as 2–5× the PI's overshoot.

### 2.3 Visible chatter

The MPC speed trace oscillates by ±0.1 rpm around 20 rpm (see the top-right panel). With a
finite-horizon solver that has not fully converged (40 projected-gradient steps with a
conservative step size), the applied duty keeps nudging instead of settling.

## 3. What this means for the project

This is the most valuable result of the whole comparison: **a model-based controller is not
automatically better than a well-tuned PI with feedforward.** The PI carries a model-based
feedforward *and* an integrator; the MPC carries only a model. On a plant with a dead zone and
a gain that changes with speed, the integrator is doing real work.

## 4. How to make the MPC competitive (v2.1)

| Fix | Why |
|---|---|
| **Offset-free MPC** — add a disturbance/integral state (estimate the model error, subtract it in the prediction) | removes the low-speed offset; this is the standard remedy and usually the single biggest improvement |
| **Re-identify the model over 5–20 rpm** — add open-loop steps at 50 / 55 / 60 % duty | the current model is only valid at high duty |
| **Reduce `R`** (0.3 → 0.05) and relax the rate limit (±0.04 → ±0.08) | removes the sluggishness |
| **Increase solver iterations or use a Newton step** | removes the chatter |

Only after these should the MPC be compared again — otherwise we would be measuring the model,
not the controller.

## 5. Side finding — telemetry regression

In the MPC recordings the `e_n` and `err` channels are constant **1.0**. Those channels now
carry the enable flag instead of the ramped reference and the speed error (the mapping was
changed during the safety-work edits). The speed and duty channels are still correct, which is
why this comparison is valid, but the two channels should be restored before the next data run.
