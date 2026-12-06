# Model Predictive Control — a practical explainer

A plain-language reference written while comparing an MPC against the PI on the
JGA25-370 motor. Every number here comes from that machine.

Author's note: this is the document I wish I had before starting. It explains what MPC
is, what each knob really does, and how to tell whether it is worth using.

---

## 1. The idea in one sentence

> **Predict what will happen, choose the plan that looks best, apply only the first step,
> then do it all again 10 ms later.**

Think of driving a car. You do not look at the bonnet; you look 100 m ahead, decide how much
to press the pedal *now* so that the car will be at the right speed *there*, then adjust again
a moment later. That is MPC.

![MPC concept](mpc_concept.png)

The shaded band is the **prediction horizon**. Inside it the controller simulates its model
forward in time. The red line is the best plan it can find; the dotted grey line is what would
happen if it did nothing new. It applies **only the first move** of the red plan and throws the
rest away — because the world will have changed by the next sample.

---

## 2. The loop, in four steps

| Step | What happens | In our firmware |
|---|---|---|
| 1. Measure | read the speed | `n_meas` from the QEI |
| 2. Predict | push the model `Np` samples ahead | `y_pred = Phi·x + Su·W` |
| 3. Optimise | pick the move sequence with the lowest cost | projected-gradient QP, 40 iterations |
| 4. Apply | send the first move only | `u = w₁ + dead_zone + trim` |

This runs every **10 ms**.

---

## 3. The model

MPC needs a model. For our machine it is a first-order difference equation:

```
x[k+1] = 0.97382 · x[k] + 1.65916 · w[k]      w = duty − 0.475 (dead zone)
y[k]   = x[k]                                  Ts = 0.01 s
```

| Term | Meaning | Real-world reading |
|---|---|---|
| 0.97382 | how much of the old speed survives one sample | large = slow motor |
| 1.65916 | how much a duty change moves the speed | large = responsive motor |
| 0.475 | dead zone | duty below this does nothing |
| 2 samples | transport delay | the motor answers 20 ms late |

Derived from the measured data at 96.9 % fit. See `docs/analysis/mpc/MODEL_AND_MPC_v2.pdf`.

---

## 4. The cost function

At every sample the controller minimises:

```
cost =  Σ (speed_predicted − speed_reference)²        ← tracking error  (weight Q)
      + Σ R · (change in duty)²                       ← effort penalty  (weight R)
```

- **Q** says *how much do I care about following the reference?*
- **R** says *how much do I care about moving smoothly?*

Big Q / small R → aggressive. Big R → lazy. That is the only tuning trade-off in a basic MPC.

---

## 5. The parameters that matter

| Parameter | Symbol | Typical | If too small | If too large | Ours |
|---|---|---|---|---|---|
| Sample time | `Ts` | 1–20 ms | unstable, noise | misses the dynamics | 10 ms |
| Prediction horizon | `Np` | 10–50 | short-sighted, settles high | slow to solve, little gain | 25 (0.25 s) |
| Control horizon | `Nc` | 3–10 | jumpy moves | conservative | 5 |
| Output weight | `Q` | 1 | ignores the reference | violent | 1 |
| Move weight | `R` | 0.01–0.5 | chatters, overshoots | sluggish | 0.05 |
| Rate limit | `Δu` | hardware | — | cannot follow a step | 0.05/step |
| Min / max duty | `u` | actuator | — | — | 0.475 / 0.9 |
| Solver iterations | — | 20–100 | residual error | CPU time | 40 |

**The horizon rule of thumb:** `Np · Ts` should be at least **2–3× the plant time constant**.
Ours is 0.377 s, so `Np ≥ 75` would be ideal; we used 25, which is why the pure MPC settles
slightly high.

---

## 6. A worked example (two steps, by hand)

State: speed = **9.5 rpm**, duty held at **0.635** → `w = 0.635 − 0.475 = 0.16`.

**Predict one step:**

```
x1 = 0.97382 · 9.5 + 1.65916 · 0.16
   = 9.2513   +  0.2655
   = 9.5168 rpm
```

**Predict two steps:**

```
x2 = 0.97382 · 9.5168 + 1.65916 · 0.16
   = 9.2575   +  0.2655
   = 9.5230 rpm
```

The speed is creeping up because the held duty sustains only:

```
x_steady = 1.65916 / (1 − 0.97382) · 0.16 = 63.4 · 0.16 = 10.14 rpm
```

**To land exactly on 10 rpm the controller needs:**

```
w = 10 / 63.4 = 0.1578   →   duty = 0.475 + 0.1578 = 0.6328
```

Now imagine the model is wrong by 0.06 in the dead zone. The MPC still commands 0.6328, but the
real machine then runs at `63.4 · (0.6328 − 0.535) ≈ 6.2 rpm` — and the controller *believes it
is at 10*. That is the offset, and no amount of tuning inside the MPC removes it. See §8.

---

## 7. What Np and R actually do

On a slow plant the horizon matters a lot. On **our** fast plant (τ = 0.377 s, and a hard duty
rate limit) the differences are small — which is itself a useful lesson: do not expect these
knobs to fix a structural problem.

| Change | Effect on our machine |
|---|---|
| `Np` 5 → 50 | peak 10.52 → 10.22 rpm (0.3 rpm) |
| `R` 0.005 → 0.5 | almost none — the rate limit dominates |

---

## 8. The trap: a pure MPC has no integrator

![why an offset appears](mpc_offset_explained.png)

- **Green** — model matches the plant: the MPC settles near the target (the small residual comes
  from the short horizon and the finite solver).
- **Red** — the dead zone is 6 % off: the controller stops where *its model* says 10 rpm. The
  machine is at 9.4 and stays there forever.
- **Blue** — same model error, plus a small integral trim: the offset disappears.

**Rule:** any MPC on a real plant needs either an **integral trim** or an **offset-free
formulation** (a disturbance state). Without one, every model error becomes a permanent error.

---

## 9. When MPC is worth it — and when it is not

| Situation | Use MPC? |
|---|---|
| Single input, single output, speed control, good PI possible | **No** — the PI won 3 of 4 metrics on our machine |
| Hard constraints (current, voltage, temperature) | **Yes** — that is its real strength |
| Several inputs or outputs that interact | **Yes** — it handles the coupling natively |
| A disturbance you can predict (load profile) | **Yes** — feedforward is free |
| Very nonlinear plant with a linear model | **No** — the model will betray you |
| Tiny MCU, tight CPU budget | **Careful** — a QP every 10 ms is real work |

---

## 10. Our case study (five rounds, measured)

| Round | Change | Overshoot 0→5 rpm | Steady error | Verdict |
|---|---|---|---|---|
| PI baseline | feedforward + integrator | **2.0 %** | −0.07 rpm | reference |
| MPC v2.0 | pure MPC | 2.7 % | **−0.22 rpm** | offset |
| MPC v2.1 | + strong trim | 11.3 % | −0.08 | ringing |
| MPC v2.2 | trim retuned | 7.3 % | −0.12 | balanced |
| MPC v2.3 | + current cap | — | — | cap held, inrush did not |
| MPC v2.4 | better model | 15.3 % | −0.08 | worse! |

**Conclusions:**

1. A model-based controller is not automatically better than a well-tuned PI.
2. Every MPC improvement came from **engineering** (the trim, the weights), not from the
   optimiser itself.
3. A better-fitting model made the closed-loop response **worse** — fit quality and control
   quality are different objectives.
4. A constraint is only as good as the model behind it.

Full evidence: `docs/analysis/comparisons/DATA_COMPARISON_PI_vs_MPC.pdf` (13 pages).

---

## 11. Checklist to build one

1. **Identify the plant** — step tests, fit a discrete model, measure the dead zone and delay.
2. **Choose Ts** — 10–50× faster than the plant time constant.
3. **Choose Np** — 2–3× τ / Ts; `Nc` 3–5.
4. **Set the constraints** — duty limits, rate limits, current/speed limits.
5. **Build the condensed matrices offline** — `Phi`, `Su`, `H`, step size.
6. **Implement the solver** — projected gradient, fixed iteration count (deterministic).
7. **Add the integral trim** — no exceptions on a real plant.
8. **Tune on hardware** — start gentle, then reduce R until it is responsive but not ringing.
9. **Compare against the PI on the same profile and data** — otherwise the result means nothing.

---

## 12. Glossary

| Term | Meaning |
|---|---|
| Horizon | how far into the future the controller looks |
| Condensed QP | the optimisation rewritten as one small matrix problem |
| Projected gradient | simple iterative solver that keeps the answer inside the constraints |
| Offset-free | MPC variant with an integrator or disturbance model, so steady errors vanish |
| Receding horizon | the loop: solve, apply one move, shift one sample, solve again |
| Rate limit | maximum change of the actuator per sample |
| Dead zone | input range where the plant does not respond |

---

## 13. Where our code lives

| File | What |
|---|---|
| `matlab/controllers/mpc/mpc_ctl.m` | the controller: matrices, QP, trim, constraints |
| `docs/analysis/mpc/MODEL_AND_MPC_v2.pdf` | the identification and the design |
| `docs/analysis/comparisons/DATA_COMPARISON_PI_vs_MPC.pdf` | the five measured rounds |
| `python/data/mpc_v2.*/` | the raw data behind every number here |
