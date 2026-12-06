# System identification with the MATLAB app — step by step (R2018a)

A click-by-click walkthrough of the **System Identification App** (`ident`), using the motor
data from this project. Written for MATLAB R2018a, with every dialog field, every menu name,
and the arithmetic behind the two numbers the app returns.

---

## 1. What you are doing, and why

The app fits a **linear model** to measured input/output data:

```
input  = the duty you commanded
output = the speed the motor produced
```

The model it returns for our machine is a first-order transfer function:

```
            K              60.6
G(s) = ───────────  =  ─────────────
        Tp·s + 1        0.339·s + 1
```

Two numbers. `K` is how much speed one unit of duty gives at steady state, `Tp` is how fast
the motor gets there. Those two numbers are enough to design a controller.

![workflow](ident_app_workflow.png)

---

## 2. Where the data comes from (and what `motor_open_loop` means)

`motor_open_loop` is **not a file**. It is simply the *name you type* into the app's import
dialog — a label for the dataset inside the app. You can call it `run1`, `test`, anything.

The actual data comes from a recorded CSV:

```matlab
T  = readtable('F:\All_AboutProject\DC12V_MotorControl_Microchip_Matlab\python\data\v1.2_modelff\rec_20261205_135339.csv');

u  = T.duty_cmd;        % input  (duty actually applied)
y  = T.n_shaft_f;       % output (measured speed)
Ts = 0.01;              % sample time from the firmware

% the app fits LINEAR models, so remove the dead zone first
u0 = 0.465;
ue = max(0, u - u0);
```

> **Why `max(0, u - u0)`?** Below 0.465 duty the motor does not turn at all — that is a
> non-linearity the app cannot represent. Remove it, and the remaining relationship is
> linear. Forget it, and the fit collapses.

Now you have three variables in the workspace: `ue`, `y`, `Ts`. The app will ask for exactly
those.

---

## 3. Open loop or closed loop data? — **open loop, always**

| | Open loop (use this) | Closed loop (avoid) |
|---|---|---|
| what it is | you command duty, the motor answers | the controller commands duty |
| the input | your own steps | the controller's reaction |
| what the app sees | the plant responding | the controller *correcting* the plant |
| result | correct model | wrong gain, wrong time constant |

In closed-loop data the controller constantly fights the measured speed, so input and output
are correlated through the controller. The app will happily fit a model — it will just be the
wrong one. This is the single most common identification mistake.

Our files:

| Folder | Loop type | Use for |
|---|---|---|
| `python/data/v1.2_modelff/*` (open runs, 60–90 %) | open | **identification** |
| `python/data/open_low/*` (50–58 %) | open | identification of the low range |
| `python/data/mpc_v2.*/` | closed | controller evaluation only |

---

## 4. Open the app (R2018a)

In the Command Window:

```matlab
ident
```

The **System Identification** window opens: an empty **Data Browser** on the left, a toolbar
with **Import data ▾**, **Estimate ▾**, **Model Views**, and a **To Workspace** drop area at
the bottom.

R2018a notes:

- the toolbar menus are *drop-down buttons* (click, don't hover),
- everything is drag-and-drop: data → estimation, model → workspace,
- if the window opens behind MATLAB, look for "System Identification" in the taskbar.

---

## 5. Import the data

1. **Import data ▾ → Time domain data…**
2. Fill the dialog exactly like this:

![dialogs](ident_app_dialogs.png)

| Field | Value | Why |
|---|---|---|
| Data name | `motor_open_loop` | any label you like |
| Input | `ue` | the dead-zone-compensated duty |
| Output | `y` | the measured speed |
| Starting time | `0` | our CSV starts at t = 0 |
| Sample time | `0.01` | 10 ms firmware loop |

3. **Import**.

The dataset appears in the Data Browser. Double-click it → a **Time Plot** opens; it must
look like the step data (input staircase, output ramps).

---

## 6. Estimate — and how to choose poles and zeros

1. Select `motor_open_loop`.
2. **Estimate ▾ → Transfer Function Models…**
3. Set:

| Field | Value |
|---|---|
| Number of poles | **1** |
| Number of zeros | **0** |
| Delay | `0` |
| Model type | **Continuous-time** |

4. **Estimate**.

### Why 1 pole, 0 zeros?

| Poles | Means | Use when |
|---|---|---|
| **1** | one energy store (motor inertia + electrical lag lumped) | a DC motor, a heater, a valve — **our case** |
| 2 | two stores (e.g. motor + spring coupling, or motor + slow sensor) | the residue still shows a slow tail |
| 3+ | usually over-fitting | only with clean, rich data |

A **zero** adds a "fast kick" at the start of the response. You need one when the measured
output jumps immediately after a step (a derivative term) — our motor does not, so 0 zeros.

### Do not guess — measure

I fitted the same data with 1, 2 and 3 poles:

| Poles | Fit |
|---|---|
| **1** | **91.2 %** |
| 2 | 91.5 % |
| 3 | **−93 %** (over-fitted, unstable) |

Two poles bought 0.3 percentage points — not worth doubling the model. Three poles broke
completely. That is how you choose: **add a pole only while the fit improves meaningfully and
the residue stops looking structured.**

---

## 7. Reading the result — and how K and Tp are calculated

After **Estimate**, the app shows:

```
motor_tf  =      60.51
              ---------------
              0.302 s + 1
Best fit: 96 %
```

### `K` — the steady-state gain

`K` answers: *how many rpm does one extra unit of duty give, once everything has settled?*

It comes straight from the steady-state data:

| duty | steady speed |
|---|---|
| 60 % | 7.50 rpm |
| 90 % | 25.69 rpm |

```
K = Δspeed / Δduty = (25.69 − 7.50) / (0.90 − 0.60) = 60.6 rpm per unit duty
```

The app's 60.51 matches. (Because we removed the dead zone, the app's input was
`ue = duty − 0.465`, so the same slope applies to it.)

### `Tp` — the time constant

`Tp` answers: *how long does the motor take to reach 63 % of a new speed?* For a first-order
system that time **is** the time constant.

It comes from the fitted pole:

```
continuous:   Tp = −1 / pole
discrete:     Tp = −Ts / ln(a)
```

With the discrete fit from our script (`a = 0.97095`, `Ts = 0.01 s`):

```
Tp = −0.01 / ln(0.97095) = 0.01 / 0.0295 = 0.339 s
```

The app's continuous fit gives `Tp = 0.302 s`. The two differ because a delay-free continuous
model and a delay-included discrete model distribute the lag differently — both are right
within the data quality.

### Why the app's `Tp` and the measured 63 % time do not agree exactly

Measured directly on the 60 → 70 % step: the speed crosses 63 % after about **0.16 s**, not
0.34 s. The motor rises fast and then has a slow tail, which a single pole cannot represent.
The fit minimises the error over the whole run, so it picks a compromise.

That is not a failure — it is the normal cost of a low-order model. If you need the fast part
exactly, use two poles (see §6) and accept a more complex controller.

---

## 8. Check the model before trusting it

With `motor_tf` selected, use **Model Views**:

| View | What to look for |
|---|---|
| **Model Output** | measured (solid) vs simulated (dashed) — should overlap through the steps |
| **Transient Response** | the step response — should rise in ≈ Tp and settle |
| **Frequency Response** | Bode plot of the model, use it for controller design |
| **Model Residue** | **the honest test**: leftover error should look like noise, not like the steps |

If the residue still shows the step shapes, the model is missing dynamics → add a pole.

The **Best fit** percentage is the same metric as the script's free-run fit. Above ~90 % is
good for a real machine; below 80 % means the model form is wrong.

---

## 9. Export and convert

Drag `motor_tf` into **To Workspace** (bottom of the window), or right-click → **Export…**.
Then in the workspace:

```matlab
dcgain(motor_tf)            % K          -> 60.51
-1/real(pole(motor_tf))     % Tp         -> 0.302

sysd = c2d(motor_tf, 0.01, 'zoh');   % discrete version, Ts = 10 ms
[A,B,C,D] = ssdata(sysd);
```

That `(a, b)` plus `u0 = 0.465` is what the controller and the MPC need
(`mpc_ctl.m`: `A_PLANT`, `B_PLANT`, `U0`).

---

## 10. R2018a specifics

| Thing | In R2018a |
|---|---|
| Open the app | `ident` |
| Import menu | **Import data ▾ → Time domain data…** |
| Estimation menu | **Estimate ▾ → Transfer Function Models…** / **State Space Models…** |
| Checking the fit | **Model Views → Model Output** (green "Best fit" number) |
| Export | drag to **To Workspace**, or **Model ▾ → Export…** |
| Not available | `generateExplicitMPC` (MPC Toolbox 6.1) — irrelevant here |
| Works with | System Identification Toolbox 9.8 (installed on this machine) |

---

## 11. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| fit below 80 % | dead zone not removed | `ue = max(0, u - u0)` |
| fit below 80 % | used closed-loop data | re-record open loop |
| model drifts over time | speed filter / slow thermal effect | add a pole, or fit only one run |
| residue has step shapes | missing dynamics | 2 poles |
| fit is negative or wild | too many poles / too little data | fewer poles, more data |
| `ident` not found | toolbox missing | check with `ver` for System Identification Toolbox |

---

## 12. Reusing this for another machine

The app knows nothing about motors — input and output are just numbers:

| New machine | What changes |
|---|---|
| heater (duty → temperature) | column names, units, sample time |
| valve (opening → flow) | same |
| pump (command → pressure) | same |
| no dead zone (linear servo) | skip `u0`, use the raw input |

Only the data preparation (step 2) changes. The app procedure is identical.

---

## 13. Related files

| File | Content |
|---|---|
| `matlab/sysid/sysid_walkthrough.m` | the same procedure as a script, with a CONFIG block |
| `SYSTEM_ID_EXPLAINED.pdf` | the theory: why steps, why free-run validation |
| `docs/analysis/mpc/MODEL_AND_MPC_v2.pdf` | how the model was used for the MPC |
