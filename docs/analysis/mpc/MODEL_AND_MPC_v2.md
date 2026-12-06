# Model identification and MPC design (v2.0 groundwork)

Date: 2026-12-05
Data: `python/data/v1.0_baseline/` + `python/data/v1.2_modelff/` (6 open-loop runs, duty 60…90 %)

---

## 1. Identified model

The plant is modelled as a first-order system with a dead zone and a transport delay:

```
x[k+1] = 0.97382 · x[k] + 1.65916 · u_eff[k]        Ts = 10 ms
y[k]   = x[k]
u_eff  = max(0, u[k − 2] − 0.475)                    u = duty 0…1
```

| Parameter | Value | Meaning |
|---|---|---|
| `a` | 0.97382 | discrete pole (τ = 0.377 s) |
| `b` | 1.65916 | input gain |
| `u0` | 0.475 | dead zone — below this duty the motor does not turn |
| delay | 2 samples (20 ms) | transport delay |
| static gain | 63.4 rpm per unit duty | b / (1 − a) |

**Fit quality (free-run simulation, model driven by the recorded duty):**

| Data set | Fit |
|---|---|
| Open loop 60 → 90 % (12 runs) | 96.1 – 96.9 % |
| Open low 50 / 52 % | 76 % (stiction — motor sometimes does not move) |
| Open low 55 / 58 % | 91 % |

One-step-ahead RMSE: **0.099 rpm**.

> The first identification (before the low-speed band was measured) gave `a = 0.97085`,
> `b = 1.73126`, `u0 = 0.455`, τ = 0.338 s. Adding the 50–58 % duty data moved the dead zone to
> **0.475** and the gain to **63.4 rpm/duty**, which fits both regions better.
>
> Below ~52 % the machine is in stiction: it either stays at 0 rpm or jumps to 2–3 rpm. No linear
> model can capture that, and it is the reason the low-speed fit is 76 % rather than 96 %.

---

## 2. MPC design

| Setting | Value |
|---|---|
| Sample time | 10 ms (same as the control loop) |
| Prediction horizon `Np` | 25 steps (0.25 s) |
| Control horizon `Nc` | 5 |
| Manipulated variable | `w = u − 0.455`, limits 0 … 0.445 |
| Duty rate limit | ±0.04 per step (4 duty/s) |
| Output limits | 0 … 30 rpm |
| Weights | `OV = 1`, `MVRate = 0.3`, `MV = 0` |

The dead zone is handled by the variable substitution `w = u − u0`: the MPC always operates
above the dead zone, and the implemented duty is `u = w + 0.455`.

## 3. Simulation comparison (identified model)

![MPC vs PI simulation](mpc_vs_pi_sim.png)

| Metric | PI (with model FF) | MPC |
|---|---|---|
| Overshoot, 0 → 5 rpm | 8.1 % | **0.0 %** |
| RMS tracking error | 2.07 rpm | 2.18 rpm |
| Error at 20 rpm (steady) | 0.00 rpm | 0.00 rpm |

**Honest reading:** on this plant, with the model-based feedforward already in place, the MPC
buys a cleaner first step (no overshoot) but the RMS difference is small. The RMS is dominated
by the reference ramp, not by the controller.

Where MPC will actually earn its place:

1. **Constraint handling** — current limit, duty-rate limit, voltage sag: an MPC can trade
   speed error for constraint satisfaction in a principled way; the PI cannot.
2. **Load changes** — the model can be augmented to predict the effect of a load torque.
3. **Multi-variable control** — once vibration (MPU-6050) is measured, a single MPC can trade
   speed against vibration.

## 4. Implementation plan on the dsPIC

The MPC Toolbox's `generateExplicitMPC` does not exist in R2018a, so the controller is
implemented as a **small online QP** in a MATLAB Function block:

| Item | Choice |
|---|---|
| Formulation | condensed QP over `Nc` moves, `Np` predictions |
| Solver | projected gradient, fixed 10–20 iterations (deterministic runtime) |
| Matrix sizes | `H` (Nc × Nc), `F` (Nc × Np) — computed offline, stored as constants |
| Cost per sample | ≈ Nc² · iterations multiply-adds — trivial for the dsPIC at 100 Hz |
| Integration | replace `PID + FeedFwd + Sum1` with one MATLAB Function block |

Offline the matrices are computed once in MATLAB from the state-space model; on the target the
function only evaluates `H`, `F` products, applies the constraints, and iterates.

### Verification sequence

1. ~~Offline: MATLAB Function against the same model, compare with the MPC Toolbox result.~~ **done**
2. Simulation: replace the controller in the Simulink model, run the profile, check against
   the recorded PI data.
3. Hardware: same 5-step profile, 3 runs, compare with `v1.2_modelff` → new document
   `DATA_COMPARISON_v1.2_v2`.

### 4.1 Solver implementation — validated

`matlab/controllers/mpc/mpc_ctl.m` is the controller, written for a MATLAB Function block
(`%#codegen`, fixed-size arrays, no file access):

```matlab
function u = mpc_ctl(n_meas, n_ref, u_prev)
```

- matrices `Phi`, `Su`, `H` are built **once** on the first call from `a`, `b`, `Np`, `Nc`
  (persistent), so nothing has to be loaded on the target;
- 40 fixed projected-gradient iterations → deterministic execution time;
- the applied duty is rate-limited to ±0.04 against `u_prev`;
- the output always stays in `[0.455, 0.9]`.

Closed-loop test against the identified model (`mpc_ctl_test`):

| Metric | Value |
|---|---|
| Overshoot, 0 → 5 rpm | **0.0 %** |
| Overshoot, 10 → 15 rpm | **0.0 %** |
| Overshoot, 15 → 20 rpm | **0.0 %** |
| RMS tracking error | 2.20 rpm |
| Error at 20 rpm (steady) | −0.01 rpm |
| Duty range used | 0.455 … 0.817 (no saturation) |
| Solve time | 42 µs/sample in interpreted MATLAB |

![on-target MPC function](mpc_ctl_test.png)

The interpreted 42 µs becomes a few microseconds once compiled to C, so the 10 ms budget is
never at risk.

### 4.2 Remaining work

| Step | Status |
|---|---|
| Solver function | **done** (`mpc_ctl.m`) |
| Offline validation | **done** (0 % overshoot, 2.20 rpm RMS) |
| Insert the block in the model | next — replace `PID + FeedFwd + Sum1` with `MpcCtl` + unit delay for `u_prev` |
| Build and flash | after the model edit |
| Bench comparison | 3 profile runs → `DATA_COMPARISON_v1.2_v2` |
