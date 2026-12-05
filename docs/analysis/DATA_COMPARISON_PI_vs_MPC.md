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

---

## 6. v2.1 — the fixes, implemented

### 6.1 Offset-free MPC (integral trim)

The pure MPC of v2.0 had no way to correct a model error. v2.1 adds an integral trim on top of
the MPC output:

```matlab
e    = n_ref - n_meas;
ierr = ierr + KI_TRIM * e * Ts;          % KI_TRIM = 0.10
ierr = min(TRIM_MAX, max(-TRIM_MAX, ierr));   % ±0.15 anti-windup
if n_ref < 0.5 && n_meas < 0.5
    ierr = 0;                            % stopped: no wind-up
end
u = u_mpc + ierr;
```

The MPC still shapes the transient; the trim removes whatever the model gets wrong. Since the
model is only used over a 0.25 s horizon, this is the standard industrial arrangement.

### 6.2 Retuned weights

| Parameter | v2.0 | v2.1 |
|---|---|---|
| Move weight `R` | 0.30 | **0.05** |
| Duty rate limit | ±0.04 | **±0.08** |
| Integral trim gain | — | 0.10 |

### 6.3 Validation against a deliberate plant mismatch

Simulated with the real plant **15 % weaker than the model** — the same kind of error that
produced the −0.22 rpm offset at 5 rpm in section 1:

| Metric | Result |
|---|---|
| Steady error @ 5 / 10 / 15 / 20 rpm | **0.00 / 0.00 / 0.00 / 0.00 rpm** |
| Overshoot, 0 → 5 rpm | 2.0 % |
| RMS tracking | 2.14 rpm |

![offset-free MPC](mpc_trim_test.png)

The offset is gone even with the model wrong, which is exactly what the pure MPC could not do.

### 6.4 New identification profile

The plant model is weakest below 8 rpm (the original open-loop data started at 60 % duty →
7.9 rpm). The plotter now has a third profile:

| Profile | Sequence |
|---|---|
| **Open low** | 0 → 2 s → **50 % 5 s → 52 % → 55 % → 58 %** → 2 s → 0 |

Recording that band lets the model be re-identified where it actually matters.

### 6.5 Next bench run

1. Flash the v2.1 hex (72 175 bytes, built 20:42).
2. Record **Open low** × 3 → re-identify the model.
3. Record **Closed** (MPC) × 3 → compare again with `v1.2_modelff`.

Only then does the PI-vs-MPC verdict get its second round.

---

## 7. Round 2 — v2.1 measured (2026-12-05, 20:46–20:49)

The trim did its job, but overcorrected:

| Step | Overshoot MPC v2.1 | Steady error MPC v2.1 | PI (reference) |
|---|---|---|---|
| 5 rpm | **11.3 %** (sd 10.4) | −0.08 | 2.0 % / −0.07 |
| 10 rpm | 6.0 % | −0.03 | 1.0 % / −0.03 |
| 15 rpm | 2.7 % | −0.09 | 0.4 % / −0.09 |
| 20 rpm | 4.5 % | −0.05 | 0.3 % / −0.06 |

**Offset: fixed** — the steady-state errors now match the PI almost exactly.
**New problem: ringing.** The start-up trace oscillates between 2.5 and 6.3 rpm before
settling. Causes:

- `KI_TRIM = 0.10` with a 5 s step winds the trim to its ±0.15 clamp within ~0.3 s — that is
  ±8.9 rpm of equivalent duty, far too much authority;
- the faster move weight (`R = 0.05`) and rate limit (±0.08) made the whole loop under-damped.

![round 2](comparison_pi_mpc_v2.1.png)

## 8. Round 3 — v2.2 retuned (built 20:52)

| Parameter | v2.1 | v2.2 |
|---|---|---|
| Trim gain `KI_TRIM` | 0.10 | **0.03** |
| Trim clamp `TRIM_MAX` | ±0.15 | **±0.05** |
| Duty rate limit | ±0.08 | **±0.05** |

Validated offline against the same 15 % plant mismatch:

| Metric | v2.2 |
|---|---|
| Steady error @ 5 / 10 / 15 / 20 rpm | **−0.02 / −0.02 / −0.02 / −0.09 rpm** |
| Overshoot, 0 → 5 rpm | **−0.3 %** (none) |
| RMS tracking | 2.20 rpm |
| Ringing | **none** |

The clamp keeps the trim's authority to ±3 rpm of equivalent duty — enough to absorb the
low-speed model error, not enough to destabilise the loop.

`ctrl_12Vmotor_PI.hex`, 72 559 bytes, built 20:52.

### 8.1 What is still missing

The **Open low** profile (50 / 52 / 55 / 58 % duty) was not recorded in this session — the three
open-loop runs were the standard 60–90 % ones. Without that band the model below 8 rpm is still
a straight-line extrapolation, which is exactly where the remaining −0.02 rpm offset and part of
the v2.1 ringing came from.

---

## 9. Round 3 — v2.2 measured (2026-12-05, 20:57–21:00)

| Step | Overshoot PI | Overshoot MPC | Steady err PI | Steady err MPC | Settling PI | Settling MPC |
|---|---|---|---|---|---|---|
| 0 → 5 | **2.0 %** | 7.3 % (sd 3.4) | −0.07 | −0.12 | **0.74 s** | 1.04 s |
| 5 → 10 | **1.0 %** | 5.0 % | −0.03 | **−0.02** | **0.89 s** | 0.97 s |
| 10 → 15 | **0.4 %** | 4.2 % | −0.09 | **−0.05** | **0.89 s** | 1.25 s |
| 15 → 20 | **0.3 %** | 2.2 % | −0.06 | **+0.001** | **0.80 s** | 0.96 s |
| RMS | **6.26** | 6.58 | | | | |
| mean abs steady error | 0.063 | **0.048** | | | | |

![round 3](comparison_pi_mpc_v2.2.png)

### 9.1 What improved from v2.1 to v2.2

| | v2.1 | v2.2 |
|---|---|---|
| Overshoot 0 → 5 rpm | 11.3 % | **7.3 %** |
| Ringing | strong | mild |
| Mean abs steady error | 0.060 | **0.048** |

The trim is now doing its job without destabilising the loop.

### 9.2 The remaining gap

The MPC's transient is still visibly worse: a stepped, slower rise (the rate limit plus a
partially converged finite-horizon solution) and 2–7× the PI's overshoot. Two causes remain:

1. **The model below 8 rpm is extrapolated** — the Open low band has still not been recorded.
2. **Two integrators are working against each other** — the MPC's model-based action and the
   trim both push after a step, which shows up as the small overshoot.

---

## 10. Verdict after three rounds

| Criterion | Winner |
|---|---|
| Steady-state accuracy | **MPC (v2.2)** — mean abs error 0.048 vs 0.063 rpm |
| Overshoot | **PI** — 0.3–2 % vs 2.2–7.3 % |
| Settling time | **PI** — 0.74–0.89 s vs 0.96–1.25 s |
| RMS tracking | **PI** — 6.26 vs 6.58 rpm |
| Complexity / risk | **PI** — 4 parameters vs a QP solver, 350 matrices and a trim |
| Debuggability | **PI** — every number is visible in the plotter |

**The PI stays the reference controller for this plant.** The MPC is now competitive in steady
state, which is a real achievement (v2.0 was not), but it does not beat a PI with a measured
feedforward on a single-input, single-output geared motor with a dead zone.

That is the honest engineering answer, and it is the one worth recording: for this machine the
model-based feedforward was the valuable idea, not the optimizer on top of it.

### 10.1 When the MPC would be the right choice

- **Constraints matter**: a current limit or a voltage-sag limit that must never be violated.
- **Multiple inputs or outputs**: speed plus vibration (once the MPU-6050 is in), where a PI
  would need decoupling.
- **Feedforward from a known disturbance**: a load profile that can be predicted ahead.

If the project continues, the next useful experiment is not more MPC tuning — it is measuring
whether the MPC respects a current limit that the PI cannot, which is the one place it can
genuinely win.

---

## 11. The current-constraint experiment (v2.3)

### 11.1 Current model

From the measured steady-state data:

```
i ≈ (duty·V_BUS − V_DROP − K_e·ω) / R_WIND
R_WIND ≈ 90 Ω   (winding + L298N equivalent)
V_DROP ≈ 1.5 V  (L298N forward drop)
K_e negligible at these shaft speeds
```

Check against the open-loop runs:

| duty | measured current | model |
|---|---|---|
| 0.60 | 0.062 A | 0.063 A |
| 0.70 | 0.080 A | 0.076 A |
| 0.80 | 0.091 A | 0.090 A |
| 0.90 | 0.098 A | 0.103 A |

### 11.2 Constraint inside the QP

The current limit becomes a duty cap that the QP box constraint enforces:

```
duty ≤ (I_MAX · R_WIND + V_DROP) / V_BUS
```

With `I_MAX = 0.085 A` → **duty ≤ 0.763**. Because the cap is inside the box, the optimizer plans
its whole approach knowing it can never exceed it — no external limiter, no wind-up, no
post-hoc clipping.

### 11.3 Expected behaviour (model simulation)

| | PI (unconstrained) | MPC (current-limited) |
|---|---|---|
| Peak current | **0.093 A** | **0.085 A** (exactly at the limit) |
| Max duty | 0.821 | 0.763 (capped) |
| 20 rpm reached? | **yes**, 20.00 rpm | no, **18.26 rpm** |

![current constraint](mpc_current_test.png)

The lower panel is the whole point: the PI's current crosses the dashed limit on the 15 → 20 rpm
step; the MPC's never does.

### 11.4 The honest reading of the trade-off

The MPC **keeps the constraint at the cost of the setpoint**. That is correct behaviour — a hard
constraint outranks a setpoint — but it is not a free win:

- The limit was set at 0.085 A, while 20 rpm needs 0.088 A. The MPC therefore sits at 18.3 rpm.
- A **PI plus a separate current limiter** would also respect the limit, and would recover the
  setpoint afterwards if the limit allows it.

So the fair statement for the document is:

> The MPC enforces the current constraint **by construction** — one place to define it, and the
> optimizer handles the consequences. A PI needs an external limiter with its own anti-windup
> logic, and the interaction between the limiter and the integrator becomes a new tuning problem.

That is a real advantage, but it is an engineering-quality advantage, not a performance one.

### 11.5 Bench run for v2.3

1. Flash the 21:13 hex (`I_MAX = 0.085 A`).
2. Record **Closed** × 3 (MPC, current-limited).
3. Compare with `v1.2_modelff` (PI): the PI's `i_motor_meas` peaks around 0.12 A, the MPC should
   stay near 0.085 A, and the 20 rpm step should settle low.

---

## 12. Round 4 — current-constrained MPC measured (2026-12-05, 21:20)

### 12.1 What the cap did

| Step | PI (v1.2) | MPC v2.3 |
|---|---|---|
| 5 rpm | 4.93 | 4.89 |
| 10 rpm | 9.97 | 9.98 |
| 15 rpm | 14.91 | 14.95 |
| **20 rpm** | **19.94** | **18.48** |
| duty at 20 rpm | 0.785 | **0.762 (exactly the cap)** |
| current at 20 rpm | 0.089 A | 0.089 A |

The duty cap works exactly as designed: the MPC never exceeds **0.762**, and the 20 rpm setpoint
is simply not reachable under the limit — it settles at 18.5 rpm. That is the constraint being
honoured, at the cost of the setpoint, as predicted.

### 12.2 But the peak current was NOT limited

| Version | Peak `i_motor_meas` |
|---|---|
| PI v1.2 | **0.10 – 0.11 A** |
| MPC v2.2 (no limit) | 0.12 – 0.14 A |
| MPC v2.3 (`I_MAX = 0.085`) | **0.12 A** |

The transient inrush still reaches 0.12 A — **above the 0.085 A limit, and even above the PI's
peak**. The constraint only controls the steady-state operating point.

**Why:** the current model is static —

```
i = (duty·V_BUS − V_DROP) / R_WIND
```

— which assumes the current is set by the duty and the back-EMF alone. But during acceleration the
motor needs extra torque, so the current is higher than the static model predicts. Fitting the
model to the startup transient gives `R ≈ 42 Ω`, not 90 Ω; a single linear model cannot fit both
the accelerating and the steady-state regimes (the L298N drop is itself current-dependent).

### 12.3 Conclusion of the constraint experiment

- **The duty/current cap works** for the steady operating point — one place to state the limit,
  enforced by the optimizer.
- **It does not limit inrush**, because the current model has no torque (acceleration) term.
  A real current limit needs either a **measured-current feedback loop** (a limiter, which a PI
  can also have) or an **electrical + mechanical model** in the prediction.

So the constraint experiment confirms the same lesson as the speed comparison: **the model is
what limits the controller.** An optimizer is only as good as the model it is given, and here the
current model is the weak link.

### 12.4 Data note

The three runs at 21:18–21:19 labelled "Open low" were **not** open-loop: a plotter bug left
`Manual` unchecked for profile 2, so the profile applied a 50–58 **rpm reference in closed loop**.
The motor saturated at the current cap (18.2–18.7 rpm, duty 0.762) — that is why those files look
like closed-loop data. The bug is fixed (`prof_kind >= 1`); the Open low band still needs a clean
recording.

---

## 13. Round 5 — v2.4 with the re-identified model (2026-12-05, 21:36)

After a clean Open low recording, the model was re-identified:

| | first ID | re-identified |
|---|---|---|
| dead zone | 0.455 | **0.475** |
| gain | 59.4 rpm/duty | **63.4 rpm/duty** |
| τ | 0.338 s | **0.377 s** |
| open-loop fit | 96.8 % | 96.1–96.9 % (12 high runs) + 91 % (55–58 %) + 76 % (50–52 %, stiction) |

The MPC was rebuilt on that model with the current cap disabled, and measured:

| Step | Overshoot PI | Overshoot MPC v2.4 | Steady err PI | Steady err MPC |
|---|---|---|---|---|
| 0 → 5 | **2.0 %** | **15.3 %** | −0.07 | −0.08 |
| 5 → 10 | **1.0 %** | 6.0 % | −0.03 | −0.05 |
| 10 → 15 | **0.4 %** | 2.7 % | −0.09 | −0.07 |
| 15 → 20 | **0.3 %** | 5.8 % | −0.06 | −0.03 |
| Settling | **0.74–0.89 s** | 1.0–2.3 s | | |
| RMS | **6.26** | 6.64 | | |

![round 5](comparison_pi_mpc_v2.4.png)

**A better-fitting model made the closed-loop performance worse.** The transient degraded from
7.3 % (v2.2 model) to 15.3 %, and the top step developed a ±0.5 rpm ripple that was not there
before. The open-loop fit actually improved over the 60–90 % runs — but the controller lives at
5–20 rpm, where the small change of `u0` (0.455 → 0.475) and gain shifted the operating point the
trim was calibrated against.

That is a well-known trap: **identification fit quality and closed-loop quality are different
objectives.** Minimising one-step prediction error over open-loop data does not guarantee a
better controller.

---

## 14. Final scorecard across every round

| Version | Model | Trim | Overshoot 0→5 | Steady error @5 | RMS | Verdict |
|---|---|---|---|---|---|---|
| **PI v1.2** | feedforward | integral | **2.0 %** | **−0.07** | **6.26** | **baseline, still the best** |
| MPC v2.0 | first ID | none | 2.7 % | **−0.22** | 6.67 | gentle transient, offset |
| MPC v2.1 | first ID | 0.10, ±0.15 | **11.3 %** | −0.08 | 6.59 | offset fixed, ringing |
| MPC v2.2 | first ID | 0.03, ±0.05 | 7.3 % | −0.12 | 6.58 | balanced, still behind |
| MPC v2.3 | first ID | 0.03 | — | — | — | current cap: 18.5 rpm at 20 |
| MPC v2.4 | re-identified | 0.03 | **15.3 %** | −0.08 | 6.64 | better model, worse control |

### 14.1 The three lessons that came out of five rounds

1. **A model-based controller is not automatically better.** The PI carries a model-based
   feedforward *and* an integrator; every MPC variant here carried only a model and had to be
   taught an integrator to recover.
2. **Every MPC improvement came from engineering, not from the optimizer** — the trim, the
   retuned weights, the gentler clamp. Changing the optimizer's model made it worse.
3. **A constraint is only as good as the model behind it** (round 4: the current cap held in
   steady state but not during inrush).

### 14.2 Recommendation for the project

| Use | Controller |
|---|---|
| Production speed control on this machine | **PI v1.2** — measured feedforward + integrator, 4 parameters, transparent |
| Research / teaching baseline | PI v1.2 (it is the one to beat) |
| Constraint-dominant problems (current, voltage, multi-variable) | MPC — but only with a model that covers the operating point, and expect the tuning effort to be 5–10× the PI's |

The comparison platform did its job: it produced a defensible, reproducible answer, and the
answer is that the simple controller won.
