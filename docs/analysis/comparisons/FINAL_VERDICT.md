# Final verdict — PI, MPC and Fuzzy on the same bench

**Input = error `e` and error rate `de`; output (target) = the change of duty `Δu`.**

| Setup | Value |
|---|---|
| Motor | JGA25-370 geared DC motor, **12 V**, 30 rpm output, ratio **1:275**, encoder **11 PPR** (QEI ×4) |
| Driver / supply | L298N (ENA = RB14, IN1/IN2 = RD1/RD8), **12 V** supply, measured bus 12.02 V |
| PWM / loop | 20 kHz, 2 µs dead time / **10 ms control task** (100 Hz), 11-channel telemetry at 100 Hz |
| Plant (identified) | τ 0.377 s, K 63.4 rpm/duty, delay 20 ms, **dead zone 0.475 duty**, fit 96.9 % |
| Profile | 0 → 5 → 10 → 15 → 20 → 0 rpm, 5 s per step, 27 s, **3 runs each** |
| Metrics | overshoot vs target, settling to ±0.5 rpm, steady error (last 1.5 s), RMS vs reference |

![comparison](final_all_controllers.png){w=5.6}

## The numbers (mean of 3 runs)

| Controller | Overshoot 5 / 10 / 15 / 20 rpm | Settling 5 / 10 / 15 / 20 s | RMS | Steady error |
|---|---|---|---|---|
| **PI + ramp** | 2.0 / 1.0 / 0.4 / 0.3 % | 0.74 / 0.89 / 0.89 / 0.80 | **6.26** | −0.07 … −0.03 |
| **MPC v2.2** | 7.3 / 5.0 / 4.2 / 2.2 % | 1.04 / 0.97 / 1.25 / 0.96 | 6.58 | −0.12 … +0.001 |
| **Fuzzy v1.0** | **0.0 / 1.0 / 0.4 / 1.0 %** | **0.73 / 0.39 / 0.31 / 0.26** | 6.40 | −0.07 … −0.04 |
| PI without ramp | 185 / 114 / 46 / 14 % | 0.79 / 0.80 / 0.57 / 0.36 | 6.56 | same |
| NN (2-20-1, simulated) | — | — | — | tracks like the fuzzy (sim) |

## The neural network — simulated only (not yet measured)

A 2-20-1 MLP distilled from the fuzzy FIS on the 6 561-sample grid: **R 0.9991, RMS 1.08e-3, max error 5.2e-3** (Δu ±0.042), hand-written forward pass matches the toolbox to 1e-15. Built into `ctrl_12Vmotor_NN_Ctrl.slx` (and `ctrl_12Vmotor_NN_App.slx`, using the app's own Simulink block). On the identified plant it follows the fuzzy almost exactly — 4.62 / 9.70 / 14.70 / 19.70 rpm vs the fuzzy's 4.70 / 9.75 / 14.75 / 19.75:

![NN vs fuzzy simulation](nn_sim_vs_fuzzy.png){w=4.9}

**What it means:** the network is a faithful, compact copy of the fuzzy controller (81 weights, one `tanh` per hidden node). Waiting for a bench run to enter the table above.

## Who wins, and why

**Overall winner: the PI + feedforward + ramp.** Best **RMS (6.26)**, the smoothest steady state (ripple 0.05 rpm vs the fuzzy's 0.20), the best overshoot after the start-up step, and it is **four numbers**. It never had a failure mode that the other two produced.

**Best transient: the Fuzzy.** Settles **2–3× faster** than the PI (0.26–0.39 s vs 0.74–0.89 s) with **0–1 % overshoot** — and on a **raw** reference it keeps that 0 % while the PI **without the ramp overshoots 185 %**. A real, measured advantage.

**Best steady-state accuracy: the MPC** — mean absolute error **0.048 rpm** vs the PI's 0.063, and the only controller that can hold a hard current limit.

## Who loses, and why

| Loser | Why |
|---|---|
| PI without the ramp | 185 % overshoot on 0→5 rpm — the feedforward plus `Kp·e` demand far more duty than the plant needs. The ramp is not a PI weakness; it is what makes the PI safe (and protects the plastic gearbox) |
| MPC v2.2 | Worst transient: overshoot 2.2–7.3 %, settling 0.96–1.25 s, RMS 6.58. Model extrapolated below 8 rpm; MPC action and its integral trim fight each other. Most complex: QP solver, ~350 matrices, trim — for one input |
| Fuzzy | Ties the PI on accuracy but 4× the steady ripple (0.20 vs 0.05 rpm), 25 rules, and three fixes the PI never needed (single precision, input clamps, loop gain) |
| NN | Not measured on the hardware — simulated only, tracks like the fuzzy; it is a copy of the fuzzy plus a `tanh` cost per sample |

## Better than this, but we choose this — why

| We could use… | It is better at… | We choose | Because |
|---|---|---|---|
| Fuzzy | step settling (2–3× faster), raw-step overshoot (0 % vs 185 %) | **PI** | the ramp already gives an acceptable 2 % / 0.8 s; ship the simple one that meets the spec |
| MPC | steady error (0.048 vs 0.063), hard constraints | **PI** | the accuracy gain is 0.015 rpm; the cost is a QP solver, worse transients, no debuggability |
| NN (from the fuzzy) | smaller (81 weights vs 25 rules) | **Fuzzy** | the NN is a blind copy; the fuzzy can be read and edited rule by rule |

**Bottom line:** for this 12 V geared motor the **PI is the production controller** — most columns and the effort column. The **fuzzy is the performance champion** (transient), the **MPC the accuracy champion** (steady state, constraints), and the **ramp is the most important non-controller block in the project** — removing it turns the PI from a 2 % controller into a 185 % one.

## Visual for sharing (draft for LinkedIn)

![LinkedIn summary](linkedin_summary.png){w=5.2}
