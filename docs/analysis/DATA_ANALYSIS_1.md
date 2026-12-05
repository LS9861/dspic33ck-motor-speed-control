# Data analysis — v1.0 baseline

Recorded 2026-12-05, firmware v1.0 (constant feedforward 0.55, PI `Kp = 0.04`,
`Ki = 0.20`, ramp +5 rpm/s).
Raw data: `python/data/v1.0_baseline/` (6 runs, 3 closed loop + 3 open loop).

---

## 1. Measurement quality

| Item | Value |
|---|---|
| Sampling | 99.8 Hz at the PC, 100 Hz in the firmware |
| Run length | 24.0 s |
| Segments per run | 6 (0…5), all present |
| Lost frames | none observed |
| Bus voltage | 12.01–12.06 V (stable) |

**Verdict:** the dataset is clean and sufficient. The motor time constant is ~0.11 s, so a
5 s step is ≈45 time constants — steady state is fully reached (speed standard deviation
0.00 rpm over the last 1.5 s of each step). Shorter steps (3 s) would also have been enough.

---

## 2. Plant identification (open loop)

Mean over the three open-loop runs:

| Duty | Speed | Current |
|---|---|---|
| 60 % | 7.94 rpm | 0.062 A |
| 70 % | 14.34 rpm | 0.080 A |
| 80 % | 21.03 rpm | 0.091 A |
| 90 % | 25.85 rpm | 0.098 A |

Linear fit and step-response parameters (60 → 70 % step, three runs):

```
static gain   n = 60.3 · d − 27.9        (60.3 rpm per unit duty)
dead zone     d ≈ 0.463                  (below this the motor does not turn)
dead time     L ≈ 0.03 s
time constant τ ≈ 0.11 s
inverse model d_ff = 0.0166 · n_ref + 0.463
```

The feedforward used in v1.0 was a constant **0.55**, which is correct only near 5 rpm. The
measured steady-state duties are:

| n_ref | v1.0 feedforward | model-based |
|---|---|---|
| 5 rpm | 0.55 | 0.55 |
| 10 rpm | 0.55 | 0.63 |
| 15 rpm | 0.55 | 0.71 |
| 20 rpm | 0.55 | 0.79 |

So at 20 rpm the PI had to supply ~0.24 duty by itself — that is the integrator wind-up that
produced the start-up overshoot.

---

## 3. Closed-loop performance (PI)

Steady-state tracking, mean over three runs:

| Reference | Measured | Std |
|---|---|---|
| 5 rpm | 4.95 | 0.02 |
| 10 rpm | 9.97 | 0.00 |
| 15 rpm | 14.90 | 0.00 |
| 20 rpm | 19.94 | 0.00 |

Step responses:

| Step | Overshoot | Settling (±0.5 rpm) |
|---|---|---|
| 0 → 5 rpm, run 1 | 6 % | 0.22 s |
| 0 → 5 rpm, runs 2–3 | **172 %** | 0.78 s |
| 10 → 15 rpm, all runs | 0 % | ~1.0 s |

---

## 4. Findings

1. **The PI is excellent in steady state** — error below 0.1 rpm on all setpoints.
2. **The first step of runs 2 and 3 overshoots 172 %** (13.6 rpm for a 5 rpm target) while
   run 1 overshoots 6 %. Cause: the firmware keeps the **integral state between runs**; after
   a run that ended at 20 rpm the integrator is still charged when the next run starts.
3. **The constant feedforward 0.55 is the root of the remaining start-up overshoot** — it is
   only correct at ~5 rpm, so at every higher setpoint the integral has to make up the
   difference during the very first seconds.
4. **The plant is fast** (τ = 0.11 s, L = 0.03 s), so the ramp of 5 rpm/s is not the limiting
   factor; the PI could be made more aggressive if needed.

## 5. Actions for v1.2

| Change | Reason |
|---|---|
| feedforward → `d_ff = 0.0166·n_ref + 0.463`, clamped 0.45…0.9, 0 when `n_ref < 0.5` | removes the integrator's work at higher setpoints |
| PID **external reset = level**, reset signal `(NOT en) OR man` | clean integrator at every Run press and in manual mode |
| keep `Kp = 0.04`, `Ki = 0.20`, ramp +5 rpm/s | already at the dead-time limit; no evidence they need changing |

Expected result: overshoot on the 0 → 5 rpm step below ~10 % on **every** run, and unchanged
steady-state accuracy.
