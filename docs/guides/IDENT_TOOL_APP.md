# System identification with the MATLAB app — step by step

A click-by-click walkthrough of the **System Identification App** (`ident`) in MATLAB
R2018a, using the motor data from this project. No programming needed until the last
step, where the fitted model is exported.

The app does the same job as `matlab/sysid/sysid_walkthrough.m`, but you watch it happen.

---

## 0. Before you start — prepare the input and output

The app needs two vectors: the **input** (what you commanded) and the **output** (what the
machine did). We prepare them from a recorded CSV:

```matlab
T  = readtable('F:\All_AboutProject\DC12V_MotorControl_Microchip_Matlab\python\data\v1.2_modelff\rec_20261205_135339.csv');
u  = T.duty_cmd;            % input  [0..1]
y  = T.n_shaft_f;           % output [rpm]
Ts = 0.01;                  % sample time [s]

% IMPORTANT: remove the dead zone before the app sees the input.
u0 = 0.465;                 % found from the data (see SYSTEM_ID_EXPLAINED)
ue = max(0, u - u0);
```

> **Why subtract the dead zone first?** The app estimates a *linear* model. A dead zone is a
> non-linearity, and the app has no way to find it. Feed it raw duty and it will return a
> model that is wrong everywhere. Subtract `u0` first, then the app sees a clean linear
> relationship.

---

## 1. Open the app

In the MATLAB Command Window:

```matlab
ident
```

The **System Identification** window opens with an empty "Data Browser".

---

## 2. Import the data

1. Click **Import data ▾** in the toolbar.
2. Choose **Time domain data…**
3. Fill the dialog:

| Field | Value |
|---|---|
| Input | `ue` |
| Output | `y` |
| Starting time | `0` |
| Sample time | `0.01` |
| Data name | `motor_open_loop` |

4. Click **Import** (or **OK**). The dataset now appears in the **Data Browser** on the left.

**How to check it imported correctly:** double-click `motor_open_loop` → the
**Time Plot** window opens showing input and output. They should look exactly like the
CSV plots from the walkthrough script.

---

## 3. Estimate a transfer function

1. Select `motor_open_loop` in the Data Browser (click it once).
2. Click **Estimate ▾ → Transfer Function Models…**
3. In the dialog:

| Field | Value | Meaning |
|---|---|---|
| Number of poles | **1** | first-order system (one energy store) |
| Number of zeros | **0** | no derivative action |
| Delay | `0` (or tick "estimate delay") | we already removed it by hand |
| Continuous-time | **selected** | the plant is physical |
| Method | `tf` (default) | |
| Name | `motor_tf` | |

4. Click **Estimate**.

A new model `motor_tf` appears under **Models** and a **Model Output** plot shows:

```
measured  ———
model     - - -
Best fit: ~96 %
```

The green percentage is the same free-run fit as the script's `free-run fit`.

5. Look at the model: double-click `motor_tf` (or right-click → **Model Info**) to read:

```
K  = 60.5          (gain, rpm per unit duty)
Tp = 0.302         (time constant, s)
```

Compare with the script's result (`K = 60.6`, `τ = 0.339 s`) — they should be close.

---

## 4. Inspect the model visually

Select `motor_tf` in the Models list, then use the **Model Views** in the toolbar:

| View | What to look for |
|---|---|
| **Transient Response** | the step response — should rise in ≈ τ and settle |
| **Frequency Response** | a Bode plot of the fitted model (use it for controller design) |
| **Model Residue** | the leftover error — should look like noise, not a pattern |
| **Model Output** | measured vs simulated over the whole run |

**Model Residue is the important one**: if the residue still has visible structure
(a slow drift, or the same shape as the steps), the model order is too low — go back to
step 3 and try 2 poles.

---

## 5. Validate on another dataset (optional but recommended)

1. Import a **second** open-loop run (step 2 again, name it `motor_validation`).
2. Select it, then **Model Views → Model Output** with `motor_tf` checked.
3. A good model fits the second run with a similar percentage.

If the fit drops badly on a different run, the model is over-fitted to the first one.

---

## 6. Export the model

1. Drag `motor_tf` from the **Models** list into the **To Workspace** drop area, or
2. Right-click → **Export…** and type `motor_tf` as the variable name.

The model is now a MATLAB variable in your workspace:

```matlab
motor_tf                 % display the transfer function
dcgain(motor_tf)         % steady-state gain
-1/real(pole(motor_tf))  % time constant
```

**Convert it to the difference equation the controller uses:**

```matlab
sysd = c2d(motor_tf, 0.01, 'zoh');   % discrete, Ts = 10 ms
[A,B,C,D] = ssdata(sysd);            % state space
% for a first-order model:  a = A, b = B*(1) ... check the delay separately
```

That `(a, b)` pair plus the dead zone `u0` is exactly what `mpc_ctl.m` needs
(`A_PLANT`, `B_PLANT`, `U0`).

---

## 7. When the app is not enough

| Symptom | Try in the app |
|---|---|
| fit below 85 % | increase poles (2, 3); check the delay |
| residue shows a slow drift | add a pole (second-order behaviour) |
| oscillates / underdamped | 2 poles, 1 zero |
| noisy data | **Preprocess → Filter** before estimating |
| want a state-space model | **Estimate → State Space Models…** (`n4sid`) |
| want a discrete-time model directly | tick **Discrete-time** and enter `0.01` |

The app can only estimate **linear** models. Dead zone, stiction and saturation must be
handled outside it — that is what the feedforward in this project does.

---

## 8. Is this reusable for other systems?

### The app: yes, completely
It knows nothing about motors. Input and output are just numbers — a heater's duty and
temperature, a valve's opening and flow, a pump's command and pressure. The only changes are
the units and the sample time.

### The script (`sysid_walkthrough.m`): yes, with a CONFIG edit

The algorithm assumes: **first-order + dead zone + delay**. That covers most drive
systems (motors, heaters, valves, pumps). To use it on another machine, change only the
top block:

```matlab
CFG.file     = ...;             % your CSV / MAT / table
CFG.in_col   = 'duty_cmd';      % your input column
CFG.out_col  = 'n_shaft_f';     % your output column
CFG.Ts       = 0.01;            % your sample time
CFG.u0_min   = 0.30;            % dead zone search range
CFG.u0_max   = 0.60;
CFG.has_deadzone = true;        % false if the system responds from zero
```

Everything else — the search, the least squares, the validation — is generic.

### When you need a different model form

| System | Model needed | Method |
|---|---|---|
| motor, heater, valve (1 store) | first order | this script / `tfest` 1 pole |
| motor + flexible coupling (2 stores) | second order | `tfest` 2 poles, or `n4sid` |
| no dead zone (e.g. a servo with a linear amp) | first order, `u0 = 0` | set `has_deadzone = false` |
| non-linear (strong stiction) | not linear | gain-scheduled models, one per region |

---

## 9. Cookbook — doing it again on a new machine

1. **Record open loop** with steps that cover the whole range, 5–10× τ per step, 3 runs.
2. **Plot first.** Where does it move? How fast does it settle?
3. **Find the dead zone** (the duty where motion starts).
4. **Subtract it** from the input before the app/script.
5. **Estimate** (app: 1 pole; script: the CONFIG block).
6. **Validate** on a run the model has not seen.
7. **Export** `(a, b, u0)` into the controller.

---

## 10. Related documents

| File | Content |
|---|---|
| `SYSTEM_ID_EXPLAINED.pdf` | the theory and the five-step recipe |
| `matlab/sysid/sysid_walkthrough.m` | the same procedure as a script, with plots |
| `docs/analysis/MODEL_AND_MPC_v2.pdf` | how the motor model was used |
