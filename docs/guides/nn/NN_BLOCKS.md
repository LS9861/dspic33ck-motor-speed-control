# Neural-network controller — block by block

Every block inside `ctrl_12Vmotor_NN_Ctrl/Subsystem1`, what it does and why it is there.
This is the same chain as the fuzzy model with **one block swapped**: the fuzzy FIS (`FuzzyCtl`)
became the network (`NNCtl`).

![NN controller blocks](book/NN_block_diagram.png)

---

## 1. The signal path in one line

```
e   = n_ref - n_shaft;      de = (e - e_prev)/Ts   (x100)
e, de -> clamps -> Mux -> NNCtl -> x0.05 -> u_acc -> + FF -> clamp -> gate -> duty
u_acc = u_acc + 0.05*du,  FF = 0.0166*n_ref + 0.463
gate: duty = 0 when n_ref <= 0.5 (and u_acc is reset)
```

---

## 2. The blocks

### Inputs and error

| Block | Type | Setting | Why |
|---|---|---|---|
| `n_ref` | Inport | rpm | the reference from the PC |
| `n_shaft_f` | Inport | rpm | measured speed |
| **`FzSumE`** | Sum `+−` | — | `e = n_ref − n_shaft_f` — how wrong we are |
| `error` | Outport | — | `e` to the telemetry |

### Error rate

| Block | Type | Setting | Why |
|---|---|---|---|
| **`FzPrev`** | Unit Delay | IC 0, Ts `T_sample` | remembers the previous error |
| **`FzSumDE`** | Sum `+−` | — | `Δe = e − e_prev` (per sample) |
| **`FzGainDE`** | Gain | **1/Ts = 100** | converts to `de` in **rpm/s** — the unit the network was trained on |

### Input clamps — the same as the fuzzy chain

| Block | Type | Setting | Why |
|---|---|---|---|
| **`FzSatE`** | Saturation | **−5 … +5** | the network was trained on this range only; outside it would extrapolate |
| **`FzSatDE`** | Saturation | **−20 … +20** | same for the rate (real `de` reaches ±500) |

> Without these the network is asked questions it never saw during training. In the fuzzy
> controller the same clamps fixed **bug #2** (out-of-range → no rule fires).

### The controller

| Block | Type | Setting | Why |
|---|---|---|---|
| **`FzMux`** | Mux, 2 inputs | `[e ; de]` | builds the vector the network takes |
| **`NNCtl`** | MATLAB Function | `function du = nn_ctl(u)` — 2-20-1, `tanh` hidden, linear output | **the network** that replaced `FuzzyCtl`. Input `u = [e; de]`, output `du` = the same Δu the FIS produced |

### Output scaling

| Block | Type | Setting | Why |
|---|---|---|---|
| **`FzGainDU`** | Gain | **0.05** | the network outputs ±0.042 (like the FIS); ×0.05 turns it into a gentle per-sample duty step — the value that made the fuzzy stable |

### The accumulator — this is the integral

| Block | Type | Setting | Why |
|---|---|---|---|
| **`FzAcc`** | Sum `++` | — | `u_acc = du·0.05 + u_acc` — **the integral action** |
| **`FzAccDly`** | Unit Delay | IC 0, Ts `T_sample` | the `z⁻¹` in the feedback |
| **`FzAccSat`** | Saturation | **−0.35 … 0.45** | bounds the accumulator; must allow negative to correct overshoot |
| **`FzAccProd`** | Product | `**` | multiplies the accumulator feedback by the gate → **`u_acc = 0` while stopped** |
| `u_acc` | Outport | — | for telemetry |

### Feedforward

| Block | Type | Setting | Why |
|---|---|---|---|
| **`FzFFg`** | Gain | **0.0166** | slope of the plant: `duty ≈ 0.0166·n_ref + 0.463` |
| **`FzFFk`** | Constant | **0.463** | intercept — the dead zone |
| **`FzSumFF`** | Sum `+++` | — | `u_sat = u_acc + FF` — **before** the clamp |
| `u_sat` | Outport | — | the controller output before the clamp |

### Duty clamp

| Block | Type | Setting | Why |
|---|---|---|---|
| **`FzDutySat`** | Saturation | **u_min … u_max** (0 … 0.9) | the actuator limit — from `param.m` |

### Zero-reference gate (stop behaviour)

| Block | Type | Setting | Why |
|---|---|---|---|
| **`FzRefThr`** | Constant | **0.5** rpm | the standstill threshold |
| **`FzRefOn`** | Relational | `n_ref > 0.5` | enable |
| **`FzGate`** | Switch `u2 ~= 0` | — | duty when enabled, **0** when not |
| **`FzZero`** | Constant | **0** | the gated value |

### Data types

| Block | Why |
|---|---|
| `Data Type Conversion2` | the constant/feedforward path in the model's working type |
| `single` block after `FzFFk` | feeds the sum in `single`, matching the dsPIC |

> In `ctrl_12Vmotor_NN_App` (the app-generated block variant) there are two more converters:
> `NNInDouble` (single→double, before the block) and `NNOutSingle` (double→single, after it),
> because the app's block diagram runs in `double`.

---

## 3. "Do we have an integral?" — yes, and it is the accumulator

```
u_acc[k] = u_acc[k−1] + 0.05 · du[k]
```

That **is** the integrator: as long as `du ≠ 0` the duty offset keeps moving. Nothing else in
the chain integrates.

### Then why is there a steady-state error?

Because the accumulator integrates **the network's output**, not `e` itself. It stops moving
when `du = 0` — and the network's zero is not exactly at `e = 0`. Measured:

| e [rpm] | `nn_ctl([e; 0])` |
|---|---|
| −0.30 | −0.00213 |
| −0.10 | −0.00105 |
| **0.00** | **−0.00052** |
| +0.10 | +0.00004 |
| +0.30 | +0.00138 |

The zero crossing is at **e ≈ +0.09 rpm**, and the simulation settles ~0.3 rpm off the target.
The fuzzy controller has exactly the same property (its `Z` band makes Δu ≈ 0 for a small
error) — ~0.26 rpm offset in the same simulation.

**So it is a design property, not a bug.** To remove it, add a small term on the error itself:

```
u_acc = u_acc + 0.05·du + Ki·e·Ts          Ki ≈ 0.02 … 0.05
```

or inside the function: `du = nn_ctl(u) + Ki·e`. Then the only way for `u_acc` to be stationary
is `e = 0`. This is exactly the MPC's `KI_TRIM = 0.03` idea.

---

## 4. What changed vs the fuzzy model

| | Fuzzy model | NN model |
|---|---|---|
| the controller block | `FuzzyCtl` — FIS `motor_fuzzy` | **`NNCtl`** — `nn_ctl(u)` |
| inputs | `[e; de]` from `FzMux` | **same `[e; de]`** |
| output | Δu ±0.042 | **same** |
| everything else | — | **identical** (Gain 0.05, accumulator, feedforward, clamps, gate) |

`motor_fuzzy.fis` was **not** overwritten or deleted — it is still the controller of
`ctrl_12Vmotor_Fuzzy.slx`. In the NN models only the block inside `Subsystem1` was replaced.

---

## 5. Which network is in which model

| Model | Network block | Weights from | Hex size |
|---|---|---|---|
| `ctrl_12Vmotor_NN_Ctrl.slx` | `NNCtl` — MATLAB Function `nn_ctl.m` | `nn_train.m` (2-20-1, raw units) | 69 139 B |
| `ctrl_12Vmotor_NN_App.slx` | `NNApp` — the app's "Function Fitting Neural Network" + 2 conversions | the Neural Net Fitting app session | 74 968 B |

Both take `[e; de]` and output `Δu`; both include the same clamps and the same chain around
them.

---

## 6. Realated files

| File | Content |
|---|---|
| `matlab/controllers/nn/nn_ctl.m` | the network function used in `NN_Ctrl` |
| `matlab/controllers/nn/nn_ctl_app.m` | the app's `myNeuralNetworkFunction` — the same net, app export |
| `matlab/controllers/nn/nn_net_block.slx` | the app's Simulink block diagram (source of `NNApp`) |
| `matlab/controllers/nn/nn_make_data.m` | builds the 6561-sample dataset from the FIS |
| `matlab/controllers/nn/nn_train.m` | trains, reports fit, writes `nn_ctl.m` |
| `docs/guides/nn/NN_APP.pdf` | the step-by-step guide (data → app → weights → model) |
| `docs/guides/fuzzy/FUZZY_BLOCKS.pdf` | the same documentation for the fuzzy chain |
