# MPC Designer app — step by step for this motor

How to design and tune the speed controller with the **MPC Designer** app (MATLAB R2018a),
starting from the plant you already identified. At the end you have an `mpc` object you can
simulate, compare with the hand-coded MPC, and (optionally) put in a Simulink model.

**What the app gives you that the hand-coded MPC does not:** sliders for the weights, a live
closed-loop plot, an automatic tune, and a stability check — without editing matrices.

---

## 0. Before you open the app

Open MATLAB, go to the model folder, load the parameters:

```matlab
cd('F:\All_AboutProject\DC12V_MotorControl_Microchip_Matlab\matlab\simulink')
run('param.m')
```

Check the toolbox is there:

```matlab
ver('mpc')          % MPC Toolbox 6.1
which mpcDesigner   % must return a path
```

---

## 1. Define the plant

The app wants a **linear** model. Your identified plant is

```
x[k+1] = 0.97382·x[k] + 1.65916·(u[k−2] − 0.475)
```

Drop the dead zone (0.475) — the feedforward in the firmware supplies it, so the app's controller
output `u` means **extra duty above the dead zone**. That leaves a first-order model with a
2-sample delay:

```matlab
a = 0.97382;  b = 1.65916;  Ts = 0.01;
plant = tf([0 0 b], [1 -a], Ts, 'Variable', 'z^-1');
```

```
plant = 0.01659 z^-2 / (1 - 0.9738 z^-1)
```

Check it before going on:

```matlab
dcgain(plant)          % 63.3  rpm per unit duty  (matches the identification)
step(plant)            % rises in ~0.4 s, after the 20 ms delay
```

> The script `matlab/controllers/mpc/mpc_app_plant.m` does all of this and opens the app.

---

## 2. Open the app

**Way A — with the plant already in:**

```matlab
mpcDesigner(plant)
```

This creates a default controller (Ts from the plant, Np and Nc from the default rule) and opens
MPC Designer on the **Home** tab.

**Way B — empty app, import later:**

```matlab
mpcDesigner
```

then Home → **Import Plant** → "From workspace" → `plant`.

What you should see:

- **Data Browser** on the left: `Plant` (yours), `Controller` (the default), `Scenario` (a default step)
- **Home** tab: Import Plant / Import Controller / Linearize Plant, I/O Configuration,
  MPC Structure, Edit Scenario, Plot Scenario, Simulate, Compare Controllers, Export Controller
- **Tune** tab: sample time, horizons, weights, constraints, Tune, Design Review

---

## 3. Set the structure

Home → **MPC Structure** (or the fields directly on the **Tune** tab):

| Field | Value | Why |
|---|---|---|
| **Sample time** | **0.01** s | same 100 Hz loop as the firmware |
| **Prediction horizon (Np)** | **25** | 0.25 s ≈ 2/3 of the plant time constant — the same as the hand-coded MPC |
| **Control horizon (Nc)** | **5** | 5 moves in 25 steps — same as the hand-coded MPC |

> If the dialog offers "Specify weights" leave it to the Tune tab in step 4.

---

## 4. Set the weights and constraints

### Weights (Tune tab → Weights)

| Weight | Value | Meaning |
|---|---|---|
| Output weight (speed) | **1** | tracking is what matters |
| Manipulated variable rate weight (Δu) | **0.05** | penalises duty jumps — the same `R = 0.05` as the hand-coded MPC |
| Manipulated variable weight (u) | **0** | neutral |

### Constraints (Tune tab → Constraints)

| Constraint | Min | Max | Source |
|---|---|---|---|
| Manipulated variable (duty **above the dead zone**) | **0** | **0.45** | real duty 0.475 … 0.925 → clamp 0.1 … 0.9 |
| Manipulated variable rate | **−0.05** | **+0.05** | the firmware rate limit |
| Output (speed) | none | none | no actuator limit on the speed |

> If you prefer to design in **real duty** instead, use MV 0.1 … 0.9 and keep the dead zone
> **inside** the plant — but then the linear model is wrong below 0.475 and the app's prediction
> drifts at standstill. The "extra duty" version is the one that matches the firmware.

---

## 5. Set the scenario

Home → **Edit Scenario**:

| Field | Value |
|---|---|
| Reference | the profile: `0 → 5 → 10 → 15 → 20 → 0`, 5 s per step, **27 s total** |
| Duration | **27** s |

Then Home → **Simulate** (or **Plot Scenario**).

What to look at:

- **Output tracking** — speed vs reference. Look for overshoot on the 0→5 step.
- **MV** — the duty. Watch it stay inside 0 … 0.45 and move no more than 0.05 per sample.
- **Prediction** — the predicted trajectory inside the horizon.

---

## 6. Tune

### Automatic (fast)

Tune tab → **Tune** (response speed / robustness sliders):

- **faster** → smaller MV rate weight or larger horizon
- **more robust** → larger MV rate weight

Click **Design Review** to see the closed-loop poles / stability margin.

### Manual (what the hand-coded design did)

Just change the numbers:

| To get | Change |
|---|---|
| less overshoot | raise the **MV rate weight** (0.05 → 0.2) |
| faster rise | lower it (0.05 → 0.01) |
| slower duty | lower the **MV rate limit** (0.05 → 0.02) |
| more aggressive | lower **R** or **Nc** |

Compare the result against the measured targets:

| Metric | PI v1.2 | Hand-coded MPC v2.2 |
|---|---|---|
| Overshoot 0→5 rpm | 2.0 % | 7.3 % |
| Settling | 0.74 s | 1.0 s |
| Steady error | 0.063 rpm | 0.048 rpm |

Keep in mind the app's plant has **no dead zone and no noise** — the real run will be worse than
the app suggests.

---

## 7. Export

Home → **Export Controller**:

| Option | Result |
|---|---|
| to **workspace** | `mpcobj` in the base workspace |
| to **MAT file** | `mpcobj.mat` |
| to **MATLAB script** | a `generateScript`-style script that rebuilds the object |

Then, in `ctrl_12Vmotor_MPC.slx` the **MPC Controller** block (`mpclib/MPC Controller`) takes
that object in its **mpcobj** parameter. The block can generate C code.

---

## 8. Run it against the real plant (Simulink, before any hardware)

The app thinks the plant is a linear transfer function. The real plant has the dead zone and the
feedforward. To compare fairly, put `mpcobj` behind the same feedforward you already use:

```
n_ref ──► mpcobj ──► +0.475 ──► clamp 0.1…0.9 ──► the non-linear plant
                      ▲
        0.0166·n_ref + 0.463  (or the feedforward)
```

In `ctrl_12Vmotor_MPC.slx` this is exactly what `mpc_ctl.m` does by hand (there is an integral
trim too — the app's controller has no trim, so a steady-state offset is possible).

---

## 9. The honest comparison with your hand-coded MPC

| | App (`mpc` object) | `mpc_ctl.m` |
|---|---|---|
| Solver | active-set QP (default) | 40-iteration projected gradient |
| Matrices | built by the toolbox | built once (`Phi`, `Su`, `H`) |
| Rate limit | via the rate weight/constraint | explicit `du` limit |
| Integral action | none (add an output disturbance or a trim) | `KI_TRIM = 0.03` |
| Code size / RAM | larger | small, fit the dsPIC |
| Where it runs | MATLAB or Simulink (codegen OK) | `MATLAB Function` block in the model |

**Use the app for design and tuning** (it shows the trade-offs instantly), then either export
and test the generated controller — or take the tuned weights back into `mpc_ctl.m`.

---

## 10. Troubleshooting

| Symptom | Cause |
|---|---|
| "Sample time must be positive" | the plant is continuous — the app derives Ts, or set it in the dialog |
| "MV has no limits" | set the constraints in step 4 |
| controller outputs ~0.5 at start | you designed in *real duty* without the dead zone in the plant; use the extra-duty convention |
| steady-state offset | the app's controller has no integral action — add an output disturbance model or a trim |
| Simulink codegen fails | the MPC Controller block needs Simulink Coder (present); the Microchip blockset may still reject the size — test the build early |

---

## Quick reference

```
plant     tf([0 0 1.65916], [1 -0.97382], 0.01, 'Variable','z^-1')
open      mpcDesigner(plant)
Np        25
Nc        5
Ts        0.01
weights   output 1, MV rate 0.05
limits    MV 0…0.45 (above the dead zone), rate ±0.05
profile   0→5→10→15→20→0 over 27 s
```
