# How the PI gains were found

A clean record of the speed-loop design: the plant, the structure, the two numbers
(`Kp = 0.04`, `Ki = 0.20`), why they are what they are, and what the classical plots say.

Machine: JGA25-370, 12 V, 1:275, 30 rpm — the same one used for every measurement in this
repository.

---

## 1. The plant

Identified from step tests (see `SYSTEM_ID_EXPLAINED.pdf`):

```
G(s) = 63.4 / (0.377 s + 1) · e^(−0.02 s)        speed [rpm] / duty [0..1]
```

| Parameter | Value | Meaning |
|---|---|---|
| `K` | 63.4 rpm per unit duty | static gain |
| `τ` | 0.377 s | time constant |
| `L` | 20 ms | transport delay |
| dead zone | 0.475 | below this duty the motor does not turn |

For control design the dead zone is handled by the **feedforward** (it supplies the 0.475 and
the steady-state duty), so the loop itself works on the *incremental* model above.

---

## 2. The structure

```
 n_ref ──► ramp (+5 rpm/s) ──►( + )──► PI ──►( + )──► clamp 0.1…0.9 ──► duty
                               ▲  ▲            ▲
                        n_shaft_f  │         feedforward:
                                   │         d_ff = (n_ref + 27.9)/60.3
                            measured speed
```

Three parts, each solving a different problem:

| Part | Fixes |
|---|---|
| **feedforward** | the steady-state duty needed at each speed (dead zone + gain) |
| **PI** | whatever the feedforward gets wrong, and any disturbance |
| **ramp** | the reference step, so the mechanics are not shocked |

---

## 3. Choosing Kp — the "loop gain one" rule

Start from a simple rule used in drive tuning: at the desired bandwidth the open-loop gain
should be **1**.

```
|C(jωc) · G(jωc)| = 1
```

If the integrator is ignored at crossover (`Kp ≫ Ki/ωc`), the rule reduces to:

```
Kp · K ≈ 1        →     Kp = 1 / K
```

The first estimate used the rough plant gain available at the time (`K ≈ 25 rpm/duty`):

```
Kp = 1 / 25 = 0.04
```

That is exactly the value in the firmware. The later, more accurate identification
(`K = 63.4`) shows the true loop gain is higher — which is why the response is fast and why
the phase margin matters more than the "1.0" itself.

---

## 4. Choosing Ki — the integral time

The integrator removes steady-state error. Its speed is set by the ratio:

```
Ki / Kp = 5 rad/s           →   Ki = 5 · 0.04 = 0.20
```

That places the controller **zero at 5 rad/s**, inside the loop bandwidth (crossover ≈ 7.6 rad/s)
so the integrator adds its authority where it is useful without slowing the loop.

| Parameter | Value | Chosen from |
|---|---|---|
| `Kp` | 0.04 | loop-gain-one rule (1/K) |
| `Ki` | 0.20 | zero at 5 rad/s, `Ki = 5·Kp` |
| `u` limits | 0.0 … 0.9 | actuator |
| anti-windup | `Kb = 10` | back-calculation, standard |

---

## 5. What the classical analysis says

The loop model used for the plots (delay as a first-order Padé so the phase stays readable):

```matlab
G  = 63.4/(0.377*s + 1);
C  = 0.04 + 0.20/s;
L  = C*G*(1 - 0.01*s)/(1 + 0.01*s);     % 20 ms delay
[Gm, Pm, Wcg, Wcp] = margin(L);
```

### Bode with margins

![Bode](pi_bode.png)

| Quantity | Value | Reading |
|---|---|---|
| **Crossover** | **7.6 rad/s** (1.21 Hz) | the loop responds in ≈ 1/7.6 = 0.13 s |
| **Phase margin** | **67.2°** | very healthy (30–60° is the usual target) |
| **Gain margin** | **23.2 dB** | a 14× gain increase before instability |

> The phase is drawn wrapped (270° ≡ −90°); the integrator starts at −90° and the motor pole
> plus the delay take it toward −270°.

### Root locus

![root locus](pi_rootlocus.png)

The PI places a zero at **−5 rad/s**, which pulls the branches into the left half-plane and
keeps them there for a wide range of gains. That is the visual counterpart of the 23 dB gain
margin.

### Closed-loop step response

![step](pi_step.png)

| | rise time | overshoot | settling |
|---|---|---|---|
| no delay | 0.21 s | 7.0 % | 0.86 s |
| with 20 ms delay | 0.18 s | 8.9 % | 0.82 s |

The delay does not destabilise anything — at 7.6 rad/s it contributes only
`0.02 · 7.6 rad ≈ 8.7°` of extra phase lag.

### Sensitivity

![sensitivity](pi_sensitivity.png)

Low sensitivity at low frequency means disturbances (friction changes, load) are rejected by
the integrator; it rises above 1 near the bandwidth, which is normal and harmless.

---

## 6. What the hardware actually did

The linear analysis predicts 7–9 % overshoot. The measured controller is better:

| | predicted (linear) | measured (3 runs) |
|---|---|---|
| Overshoot, 0 → 5 rpm | 7–9 % | **2.0 %** |
| Settling | 0.86 s | **0.74 s** |
| Steady error | 0 | **−0.07 rpm** |

Three things explain the improvement:

1. the **reference ramp** (+5 rpm/s) turns the step into a slow ramp the loop tracks without
   overshoot;
2. the **feedforward** supplies most of the duty, so the integrator does very little;
3. the **anti-windup** prevents the integral from charging while the output is clamped.

The dead zone is invisible to the linear analysis — it appears as a gain change of zero below
0.475 duty — and it is exactly what the feedforward compensates.

---

## 7. If you ever need to retune

1. Re-identify the plant (`SYSTEM_ID_EXPLAINED.pdf`) — do not tune against a wrong `K` or `τ`.
2. Set `Kp = 1/K` (loop gain one) and check the crossover.
3. Set `Ki = Kp · ωz` with `ωz ≈ 0.6 · ωc` (zero below crossover).
4. Check **PM > 45°** and **GM > 10 dB** on the Bode with the delay included.
5. Keep the feedforward updated — it does more work than the PI.
6. Verify on hardware with the standard profile, 3 runs, and compare against
   `python/data/v1.2_modelff/`.

### Rules of thumb used here

| Symptom | Adjust |
|---|---|
| too slow | raise `Kp` (or `ωc`) until PM ≈ 45° |
| overshoot | lower `Kp` or slow the reference ramp |
| oscillates | lower `Kp`, check the delay |
| steady error remains | raise `Ki`, check anti-windup |
| wind-up on start | lower `Kb`, or reset on stop (already done) |

---

## 8. Files

| File | Content |
|---|---|
| `matlab/simulink/param.m` | `Kp = 0.04`, `Ki = 0.20` |
| `docs/analysis/mpc/MODEL_AND_MPC_v2.pdf` | plant identification |
| `docs/analysis/pi/DATA_COMPARISON_v1_v1.2.pdf` | what the feedforward changed (172 % → 2 %) |
| `docs/analysis/comparisons/DATA_COMPARISON_PI_vs_MPC.pdf` | PI vs MPC, five rounds |
| `docs/guides/pi_*.png` | the four plots in this document |
