# System identification — how we did it, and how to do it again

The practical recipe behind `docs/analysis/mpc/MODEL_AND_MPC_v2.pdf`, written so it can be
repeated for any plant (motor, heater, valve, pump) without guessing.

---

## 1. What "system identification" means

> **Poke the plant, watch how it answers, and write down a formula that answers the same way.**

You need that formula for three things:

| Use | Why a model is needed |
|---|---|
| feedforward | to know *in advance* which duty gives 10 rpm |
| MPC / model-based control | the controller predicts ahead with it |
| simulation | to test a controller before it touches hardware |

It is not "getting the exact physics" — it is getting a formula **good enough** for the job.

---

## 2. The recipe in five steps

### Step 1 — Design the experiment

You want the plant to reveal its behaviour over the **whole operating range**.

| Rule | Why |
|---|---|
| Use steps, not ramps | a step excites every dynamic mode |
| Cover the full range, including the dead zone | a model fitted only at high duty will be wrong at low duty |
| Hold each step **5–10× the expected time constant** | you need to see the steady state |
| Repeat each profile **3 times** | you learn how repeatable the plant is |
| Never identify from closed-loop data | the controller hides the plant's true response |

What we did: duty steps **50 → 52 → 55 → 58 %** and **60 → 70 → 80 → 90 %**, 5 s each, 3 runs each.

![step test](sysid_steps.png)

### Step 2 — Record

Everything that matters, at a fixed rate:

```
time, duty actually applied, speed measured
```

Our plotter writes a CSV at 100 Hz with a `segment` column, so the analysis knows exactly
where each step starts.

### Step 3 — Look at the data first

Before fitting anything, answer:

- Where does it start moving? → **dead zone**
- How long before it reacts? → **dead time**
- How fast does it settle? → **time constant**
- Does it settle at the same place every run? → **repeatability**

For our motor: dead zone ≈ 0.475, dead time ≈ 20 ms, time constant ≈ 0.38 s.

### Step 4 — Fit a model

We used the simplest useful form — a first-order difference equation with a dead zone:

```
x[k+1] = a · x[k] + b · (u[k−d] − u0)        u0 = dead zone, d = delay in samples
```

Three unknowns: `a` (how fast), `b` (how strong), plus `u0` and `d`.

**How to solve it (the trick):** for a *guessed* `u0` and `d`, the equation is linear in `a`
and `b`:

```
x[k+1] = a·x[k] + b·u_eff[k]        ← straight-line fit, least squares
```

So:

1. sweat `u0` over a range (0.40 → 0.56 in 0.0025 steps),
2. sweat `d` over 0 → 6 samples,
3. for each pair, solve the least squares for `a` and `b`,
4. keep the pair with the smallest one-step prediction error.

That is exactly what our Python script does — no toolbox needed:

```python
A = build_matrix(y[k], ue[k-d])      # regression
sol, *_ = np.linalg.lstsq(A, Y)      # [a, b]
```

### Step 5 — Validate the model

A good one-step fit does **not** guarantee a good model. Simulate it forward:

```
x_model[k+1] = a·x_model[k] + b·u_eff[k]      driven by the recorded duty
```

Then compare against the measured speed:

```
fit % = 100 · (1 − RMS(error) / (max(y) − min(y)))
```

| Our result | Fit |
|---|---|
| 60–90 % duty runs (12 runs) | **96.1 – 96.9 %** |
| 55–58 % (above stiction) | 91 % |
| 50–52 % (stiction region) | 76 % |

The 76 % is not a fitting failure — it is the machine genuinely doing something a linear
model cannot describe (it sticks, then jumps).

---

## 3. Doing it with MATLAB instead (R2018a)

You have **System Identification Toolbox 9.8**, so the same job can be done in MATLAB:

```matlab
% load a run
M = readmatrix('rec_20261205_135339.csv');   % columns: t, segment, target, ...
u = M(:,7);      % duty_cmd
y = M(:,5);      % n_shaft_f
Ts = 0.01;

data = iddata(y, u, Ts);          % the toolbox's data object
data.InputName  = 'duty';
data.OutputName = 'speed';

% first-order with one-sample delay
opt = tfestOptions('Display', 'on');
sys = tfest(data, 1, 0, NaN, opt);      % 1 pole, no zeros, with delay estimate
sys                                     % view a, b, gain, delay

% or a state-space fit
sys2 = n4sid(data, 1);
compare(data, sys, sys2)                % shows the fit %
```

Even easier: type **`ident`** in MATLAB to open the *System Identification App* — load the
CSV, drag it into the data browser, pick "Transfer Function" and estimate. It plots the
measured and simulated responses side by side.

**Converting what you get into our form:**

| from `tfest` | to our equation |
|---|---|
| `dcgain(sys)` | `K` → `b = K·(1−a)` |
| `sys.delay` (s) | `d = round(delay / Ts)` |
| `pole(sys)` → `p` | `a = p` |
| dead zone | **not estimated by the toolbox** — you must find it from the data (the duty where the motor starts turning) |

> The dead zone is the one thing a black-box toolbox will not give you. Subtract it from the
> input before fitting — that is why our script searches over `u0`.

---

## 4. What MATLAB 2018a can and cannot do

Everything in this project was done in R2018a. The limits that actually mattered:

| Task | R2018a status |
|---|---|
| System identification (`iddata`, `tfest`, `n4sid`, `ident` App) | **available** (System Identification Toolbox 9.8) |
| MPC design and closed-loop simulation (`mpc`, `sim`, `mpcmove`) | **available** (MPC Toolbox 6.1) |
| Online MPC on the target | **doable** — but `generateExplicitMPC` does not exist, so write the QP by hand (we did: `mpc_ctl.m`) |
| Optimisation (`quadprog`, `fmincon`) | available (Optimization Toolbox 8.1) |
| Curve fitting | available (Curve Fitting 3.5.7) |
| Calling hand-written C from the model | **blocked** — fewest working paths; this is why the INA228 runs on the ESP32 |
| MPLAB Device Blocks 3.63.20 GUI | works, with style warnings |

**Short answer:** identification and MPC are *fully* possible here. The only real
blockers we hit were the custom-C integration and the missing explicit-MPC generator.

---

## 5. Decision guide: which method?

| Situation | Method |
|---|---|
| 1 input, 1 output, fast plant | the recipe above — least squares, 30 lines |
| Many inputs, noise, you want error bounds | `tfest` / `n4sid` in the toolbox |
| Strongly nonlinear | gain-scheduled models: identify one model per operating region |
| You cannot perturb the plant (production) | closed-loop identification (`iddata` with a controller), harder |

---

## 6. Pitfalls we actually hit

| Pitfall | What it looked like | Fix |
|---|---|---|
| **Sampling during acceleration only** | model matched transients but not steady state | record long holds |
| **No low-speed data** | model good at 80 %, offset at 5 rpm | add the low band (50–58 %) |
| **Dead zone ignored** | gain looked wrong at low duty | fit `u0` explicitly, subtract it |
| **Speed filter forgotten** | τ came out 0.11 s instead of 0.38 s | the sensor filter is part of the plant you control |
| **Closed-loop data for identification** | model circular / wrong | always open-loop |
| **Better fit, worse control** | MPC v2.4 | fit ≠ control; validate in closed loop |

---

## 7. Checklist

- [ ] steps over the **whole** range, including the dead zone
- [ ] each step held 5–10× the time constant
- [ ] 3 repetitions
- [ ] open loop, fixed sample rate
- [ ] plot first: dead zone, delay, settling
- [ ] fit `a`, `b` (sweat `u0`, `d`)
- [ ] validate by **free-run simulation**, report the fit %
- [ ] convert to state-space for the controller
- [ ] keep the raw data next to the model

---

## 8. Our numbers, for reference

```
x[k+1] = 0.97382 · x[k] + 1.65916 · (u[k−2] − 0.475)
τ = 0.377 s      K = 63.4 rpm per unit duty      dead time 20 ms
free-run fit ≈ 96.3 % (high speed), 76 % at stiction
```

Scripts: `python/data/` (raw), `matlab/controllers/mpc/mpc_ctl.m` (model use),
`docs/analysis/mpc/MODEL_AND_MPC_v2.pdf` (the full study).
