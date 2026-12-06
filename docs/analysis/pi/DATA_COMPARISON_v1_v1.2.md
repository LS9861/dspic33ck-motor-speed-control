# v1.0 → v1.2 — eliminating the start-up overshoot

Date: 2026-12-05
Data: `python/data/v1.0_baseline/` (3 closed-loop + 3 open-loop runs) and
`python/data/v1.2_modelff/` (same profiles after the change).

![v1.0 vs v1.2 comparison](comparison_v1_v1.2.png)

---

## 1. The symptom

With the v1.0 controller the first step (0 → 5 rpm) overshot to **13.6 rpm** in two of the
three runs — **172 %** — while the same step in the first run overshot only 6 %. Higher steps
(10 → 15, 15 → 20) were clean.

That asymmetry was the clue: the behaviour depended on **what the controller had done before**,
not on the step itself.

## 2. Root causes

### 2.1 Constant feedforward

v1.0 used a fixed feedforward of **0.55 duty**. From the open-loop measurements this is only
correct near 5 rpm:

| Reference | duty needed | v1.0 feedforward | missing duty the PI had to add |
|---|---|---|---|
| 5 rpm | 0.55 | 0.55 | 0.00 |
| 10 rpm | 0.63 | 0.55 | 0.08 |
| 15 rpm | 0.71 | 0.55 | 0.16 |
| 20 rpm | 0.79 | 0.55 | 0.24 |

At every setpoint above 5 rpm the **integral term** had to manufacture that missing duty. When
the next step arrived, the integrator was still carrying it, so the controller started the step
already "charged" — and overshot.

### 2.2 Integrator state carried between runs

The firmware keeps the PID state. A run that ended at 20 rpm left the integrator at ~0.79, so
the next run began with the motor already being commanded hard.

## 3. What was changed

### 3.1 Model-based feedforward (lookup, not a straight line)

The open-loop data gives the plant directly; the feedforward is its inverse:

| duty | 0.46 | 0.60 | 0.70 | 0.80 | 0.90 |
|---|---|---|---|---|---|
| speed | 0 (dead zone) | 7.94 | 14.34 | 21.03 | 25.85 |

```matlab
function u = fwd(nref)
%#codegen
if nref < 0.5
    u = 0.0;
elseif nref <= 7.94
    u = 0.46 + (nref / 7.94) * 0.14;
elseif nref <= 14.34
    u = 0.60 + (nref - 7.94) / 6.40 * 0.10;
elseif nref <= 21.03
    u = 0.70 + (nref - 14.34) / 6.69 * 0.10;
else
    u = 0.80 + (nref - 21.03) / 4.82 * 0.10;
end
if u > 0.9
    u = 0.9;
end
```

Now the correct duty is applied **immediately** at the start of every step, and the PI only
trims the residual (a few hundredths of duty) instead of building 0.24 from zero.

### 3.2 Integrator reset

PID block: **External reset = rising**, reset signal `(NOT en) OR man`.

- while stopped (`en = 0`) the integrator is cleared,
- in manual mode it is cleared as well, so switching back to PI does not jump,
- during a run it never resets — the integral keeps working between steps.

### 3.3 A bug found on the way

The first attempt at the model-based feedforward had a stray line:

```matlab
u = 0.0166 * nref + 0.463;
if u > 0.9
    u = 0.9;
end
u = 0.0;          % <-- overwrote the result: the feedforward was always 0
```

With the feedforward silently dead, the PI again had to build the whole duty. At 20 rpm this
showed up as a **persistent error of −0.7 rpm** (20.59 rpm measured for a 20 rpm reference),
because the integral could not finish converging inside a 5 s step. After removing that line the
offset disappeared (−0.04 rpm).

> Note: the **0.9 duty clamp was not the cause**. 0.9 duty produces 25.85 rpm, so a 20 rpm
> setpoint has plenty of headroom.

## 4. Results

### 4.1 Overshoot, 0 → 5 rpm step

| Run | v1.0 | v1.2 |
|---|---|---|
| 1 | 6 % | **2 %** |
| 2 | 172 % | **2 %** |
| 3 | 174 % | **2 %** |

### 4.2 Steady-state error (mean of 3 runs)

| Reference | v1.0 | v1.2 |
|---|---|---|
| 5 rpm | −0.05 | −0.07 |
| 10 rpm | −0.03 | −0.03 |
| 15 rpm | −0.10 | −0.09 |
| 20 rpm | −0.06 | −0.06 |

Unchanged — the change only affects the transient, which is what we wanted.

### 4.3 Response to the top step (15 → 20 rpm)

v1.2 reaches the new setpoint noticeably earlier because the feedforward supplies the extra
duty at once instead of waiting for the integral (see the top-right panel of the figure).

## 5. Lessons recorded for future controllers

1. **Feedforward must come from a measured plant model**, not a single constant. The dead zone
   and the non-linearity near maximum speed make a constant wrong everywhere except one point.
2. **A quick check for a dead feedforward**: watch `u_sat` (the controller output). If it is
   large in steady state, the feedforward is not doing its job.
3. **Integrator state must not leak between test runs** — reset on stop/manual, never mid-run.
4. **A steady-state offset at high speed** is usually either the output limit or a wrong
   feedforward, not a tuning problem.
5. Keep every dataset versioned (`v1.0_baseline/`, `v1.2_modelff/`) — the comparison is only
   meaningful when both halves are stored.

## 6. Related documents

| Document | Content |
|---|---|
| `docs/analysis/pi/DATA_ANALYSIS_1.pdf` | plant identification and v1.0 baseline analysis |
| `docs/releases/VERSION_1.pdf` | full v1.0 release notes, protocols and pin-out |
| `docs/hardware/wiring_v1.png` | wiring diagram |
