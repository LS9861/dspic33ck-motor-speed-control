# Neural-network controller — the Neural Net Fitting app, step by step

How to train a small network that does the job of the fuzzy controller, using the
**Neural Net Fitting** app (`nftool`) in MATLAB R2018a.

**The idea:** the fuzzy controller is a known-good *teacher*. We sample its whole input space,
let the network learn that map, and end up with a controller that needs only a few multiplies and
a `tanh` instead of 25 rules.

```
(e, de) ──► 2-20-1 MLP ──► Δu        ← the network replaces FuzzyCtl, nothing else changes
```

Everything after the network stays exactly as in the fuzzy model:

```
Δu ──► ×0.05 ──► accumulator ──► + feedforward ──► clamp 0.1…0.9 ──► duty
```

---

## 0. What you need

| Item | Check |
|---|---|
| Neural Network Toolbox 11.1 | `ver('nnet')` returns a version |
| `nftool` | `which nftool` returns a path |
| Fuzzy controller working | `motor_fuzzy.fis` + `fuzzy_init.m` exist |
| The dataset | `matlab/data/nn_fuzzy_dataset.mat` |

If any is missing, stop here — the rest depends on it.

---

## 1. Make the dataset

The teacher is `motor_fuzzy.fis`. Sample its input space on a grid:

```matlab
cd('F:\All_AboutProject\DC12V_MotorControl_Microchip_Matlab\matlab\simulink')
run('param.m')
run('../controllers/nn/nn_make_data.m')
```

What the script does:

```matlab
e  = -5:0.125:5;       % 81 points across e
de = -20:0.5:20;       % 81 points across de
[E, DE] = meshgrid(e, de);
inputs  = [E(:)'; DE(:)'];                 % 2 x 6561
targets = evalfis([e de], fis);            % 1 x 6561
```

Output in the workspace and in `matlab/data/nn_fuzzy_dataset.mat`:

```
inputs   2 x 6561   (row 1 = e, row 2 = de;  columns = samples)
targets  1 x 6561   (Δu, the FIS output)
```

```
6561 samples, du range −0.042 … +0.042
```

> **Why the whole universe?** A controller must behave everywhere it can be asked to work —
> not only where the training data happened to fall. The grid covers the whole clamped input.

---

## 1b. Why do we have data, and where does it come from?

Training a network **always** needs data — a table of inputs and the outputs it should learn.
We do not have to measure it on the bench, because we already own a controller that maps those
inputs to the right answer: **the fuzzy FIS**.

This is called *distillation*: the fuzzy controller is the teacher, the network is the student.

```
step 1   carve up the input space of the FIS:
           e  = -5 : 0.125 : 5        -> 81 values
           de = -20 : 0.5 : 20        -> 81 values
           every combination (meshgrid) -> 81 x 81 = 6561 points

step 2   ask the teacher at each point:
           targets = evalfis([e de], motor_fuzzy.fis)

step 3   the table is the dataset:
           inputs   2 x 6561   row 1 = e, row 2 = de     (the network's input)
           targets  1 x 6561   Δu from the FIS          (what it should output)
```

Saved to `matlab/data/nn_fuzzy_dataset.mat`; `nn_make_data.m` rebuilds it.

| Question | Answer |
|---|---|
| **Why not measured bench data?** | The bench only covers the points a run happened to visit, with noise. The fuzzy teacher answers *every* point in the universe, cleanly, and in milliseconds |
| **Is the data the plant?** | No. It is the **controller's** map (e, de) → Δu. The plant model is never learned |
| **Why a grid?** | A grid means equal coverage everywhere, including the corners that are rarely visited — where the network would otherwise extrapolate badly |
| **How many points?** | 6561 for a 2-D surface of 81 x 81 — dense enough for a 20-unit network |
| **What does the app do with them?** | Splits 70/15/15 (train/validate/test) at random, trains, and reports R and MSE on each split |

> You can also load your **own** data — e.g. thousands of (e, de) pairs recorded on the bench
> with `plot_signals.py` and the Δu the firmware produced. Same matrix layout: inputs 2 x N,
> targets 1 x N.

---

## 2. Open the app

```matlab
nftool
```

The **Neural Network Fitting** window opens on the *Welcome* page. Click **Next**.

### 2.1 Load Data page

| Field | Value |
|---|---|
| **Inputs:** | `inputs` |
| **Targets:** | `targets` |
| Inputs are | **(•) Matrix columns** |
| Targets are | **(•) Matrix columns** |

Then **Next**.

> If the app complains about sizes, the matrix is transposed — pick the other radio button.
> With `inputs` = 2×N and `targets` = 1×N, the answer is *Matrix columns*.

### 2.2 Validation and Test Data page

Leave the default **Random** split, or set:

| | |
|---|---|
| Training | 70 % |
| Validation | 15 % |
| Testing | 15 % |

Then **Next**.

### 2.3 Network Architecture page

| Field | Value |
|---|---|
| **Number of Hidden Neurons** | **20** |
| **Training algorithm** | **TrainLM** (Levenberg-Marquardt) |

Then **Next**.

### 2.4 Train page

Click **Train**. The training stops either at the goal or when the validation stops improving.
Look at the **Regression** plot: the R for each set should be within a hair of 1.

Then **Next**.

### 2.5 Evaluate page

The plots are worth a look:

- **Regression** — R ≈ 0.999 means the fit is good.
- **Error histogram** — centred on zero, small spread.
- **Performance** — MSE falling, validation flat.

Then **Next**.

### 2.6 Deploy page

Two useful buttons:

| Button | What it gives |
|---|---|
| **Generate MATLAB Function** | a function file with the network's forward pass — the basis for `nn_ctl.m` |
| **Generate Script** | a script that rebuilds the network from scratch |

For the dsPIC we need the **weights**, not this generated code — see step 4.

---

## 3. Is the fit good enough?

The app shows R and MSE. Our target, measured with the same data:

| Hidden neurons | R | RMS error | max error | vs Δu range ±0.042 |
|---|---|---|---|---|
| 5 | 0.9963 | 2.18e-3 | 9.5e-3 | 23 % |
| 10 | 0.9968 | 2.05e-3 | 10.0e-3 | 24 % |
| **20** | **0.9991** | **1.08e-3** | **5.2e-3** | **12 %** |
| 30 | 0.9992 | 1.04e-3 | 4.9e-3 | 12 % |
| 40 | 0.9996 | 6.77e-4 | 3.5e-3 | 8 % |

**Pick 20.** Below 10 the network misses the sharp corners of the fuzzy surface; above 30 it
costs more on the dsPIC without a real gain.

> The RMS number is the one to watch: it becomes a per-step duty error after ×0.05, and the
> accumulator integrates it. 1e-3 in Δu is about 5e-5 duty per sample — small.

---

## 4. Get the weights onto the dsPIC

The app gives you the network; the target needs **numbers**. After training, export the network
to the workspace (`Export`), or just let the script do the same job:

```matlab
nn_train(20)
```

It:

1. trains the same 2-20-1 network (same split, `rng(1)`),
2. checks that a hand-written forward pass matches the toolbox (`max diff 1e-15`),
3. saves `matlab/data/nn_weights.mat` — `W1, b1, W2, b2`,
4. writes **`matlab/controllers/nn/nn_ctl.m`** with the weights inline:

```matlab
function du = nn_ctl(u)          % u = [e ; de] from the Mux
e  = min(5,  max(-5,  u(1)));
de = min(20, max(-20, u(2)));
W1 = [...];  b1 = [...];        % 20 x 2, 20 x 1
W2 = [...];  b2 = 0.1108;       % 1 x 20
h  = tanh(W1 * [e; de] + b1);
du = W2 * h + b2;
end
```

**Note the clamps** — they are the same as the fuzzy chain's `FzSatE` / `FzSatDE`. Without them
the network would be asked about inputs it never saw.

### The model — already done

`matlab/simulink/ctrl_12Vmotor_NN_Ctrl.slx` has the swap made: inside `Subsystem1`, the
`FuzzyCtl` block is replaced by a **MATLAB Function** block named **`NNCtl`** containing
`nn_ctl.m`. Same connection as before: `FzMux` → `NNCtl` → `FzGainDU`.

Everything else is unchanged: `FzGainDU` 0.05, `FzAcc`, `FzAccDly`, `FzAccSat`, `FzFFg`,
`FzFFk`, `FzDutySat`, the gate and the accumulator reset.

To rebuild it from scratch: replace `FuzzyCtl` with a MATLAB Function block, paste
`nn_ctl.m`, wire `FzMux` → block → `FzGainDU`.

Built 2026-12-17: `ctrl_12Vmotor_NN_Ctrl.hex`, 69 139 bytes.

### The app's own network — function or Simulink block?

The app can export the trained network two ways. **They are the same network** (same weights,
same 20 hidden units, same `mapminmax` scaling), just two formats:

| Export | File | How to use |
|---|---|---|
| **Generate MATLAB Function** | `nn_ctl_app.m` (`myNeuralNetworkFunction`) | paste into a MATLAB Function block |
| **Generate Simulink block** | `nn_net_block.slx` ("Function Fitting Neural Network") | copy the subsystem into a model |

`nn_ctl.m` (the one in `ctrl_12Vmotor_NN_Ctrl`) is a **re-trained** network of the same shape:
same data, same 2-20-1 layout, but trained with raw inputs (no `mapminmax`) — functionally the
same, slightly better fit (R 0.9991 vs 0.9982).

Both app exports work, and a variant model using the **app-generated Simulink block** is built:

| Model | Network block | Hex | Size |
|---|---|---|---|
| `ctrl_12Vmotor_NN_Ctrl.slx` | `NNCtl` — MATLAB Function (`nn_ctl.m`) | `ctrl_12Vmotor_NN_Ctrl.hex` | 69 139 B |
| `ctrl_12Vmotor_NN_App.slx` | `NNApp` — the app's "Function Fitting Neural Network" | `ctrl_12Vmotor_NN_App.hex` | 74 968 B |

**One thing the app block needs:** it runs in `double`, while the rest of the dsPIC model is
`single`. Without conversions the build stops with
*"Input port 1 of NNApp/Layer 1/Delays 1/mux expects double, driven by single"*. Two
`Data Type Conversion` blocks fix it:

```
FzMux ──► [NNInDouble: single→double] ──► NNApp ──► [NNOutSingle: double→single] ──► FzGainDU
```

The app's network is bigger (74.9 KB vs 69.1 KB) and evaluates the network as a block diagram
(dot products, delays, `tansig`), while the MATLAB Function is a tight 40-line loop. **Prefer
the function** for the dsPIC; keep the app block for checking that the two agree.

### Files, and where they live

The model folder `matlab/simulink/` keeps only models and the shared files. The app's
outputs were moved next to the controller:

| File | What it is |
|---|---|
| `matlab/simulink/ctrl_12Vmotor_NN_Ctrl.slx` | the NN model (`NNCtl` replaces `FuzzyCtl`) |
| `matlab/controllers/nn/nn_ctl.m` | the controller used in the model — weights inline, 20 hidden |
| `matlab/controllers/nn/nn_ctl_app.m` | what the app's "Generate MATLAB Function" produced (`myNeuralNetworkFunction`, uses `mapminmax`) — kept for reference, not used |
| `matlab/controllers/nn/nn_app_script.m` | the script the app generated (`adv.m`) — rebuilds and retrains the network |
| `matlab/controllers/nn/nn_net_block.slx` | the Simulink block diagram the app generated (was `fis.slx`) |

---

## 5. Test it on the bench

Same protocol as the other three controllers:

1. Flash.
2. **Closed** profile → 3 runs.
3. Compare with the fuzzy:

```matlab
% after copying the files to python/data/nn_v1.0/
```

The metrics are the ones used everywhere: overshoot, settling, RMS, steady-state error.

---

## 6. What the simulation says before you flash

`matlab/controllers/nn/nn_loop_sim.m` closes the network around the identified plant with the
exact chain (×0.05 gain, accumulator, feedforward):

```
ref  5 → 4.62 rpm      ref 10 → 9.70 rpm
ref 15 → 14.70 rpm     ref 20 → 19.70 rpm
```

![NN loop simulation](../../analysis/nn/sim_loop.png)

It tracks the reference with no overshoot — the same shape as the fuzzy controller.

**One thing it shows that the fuzzy does not:** after the reference goes to 0 the accumulator
keeps drifting (u_acc wanders below zero). The network has a tiny non-zero output at `(0, 0)`,
and the accumulator integrates it. The fix is already in the model: the **zero-reference gate**
with the accumulator reset (`FzRefThr 0.5`, `FzGate`, `FzAccProd`). Keep it.

---

## 7. Warnings before you spend a bench session

| Issue | Detail |
|---|---|
| **`tanh` on a dsPIC** | 20 calls per sample. The dsPIC has no `tanh` instruction — it is a library call. Check the loop still makes 100 Hz; if not, fewer neurons or a lookup for `tanh` |
| **Extrapolation** | the network was trained on ±5 rpm / ±20 rpm/s. The clamps in `nn_ctl` are mandatory |
| **Weight drift in the accumulator** | see §6 — keep the gate and the reset |
| **Not interpretable** | you cannot read a rule out of the weights. If it fails you retrain, you do not tweak |
| **Retraining changes the weights** | the result depends on the random split → always call `rng(1)` or save the `.mat` |
| **Normalization** | `nn_train` clears the input/output pre-processing (`processFcns = {}`) so the weights are in raw units. If you export from the app, check the same or include `mapminmax` |

---

## 8. Why not Regression Learner?

`regressionLearner` fits **static** models (linear, trees, SVM, Gaussian process) from
features to a target. The controller is a static map too, so it *would* work — but the tree and
SVM models cannot be evaluated as a few lines of C, while a 2-20-1 network is 81 numbers and
one `tanh`. Classification Learner and the clustering app are for other problems entirely.

---

## 9. One-page recap

```
1  data     run('../controllers/nn/nn_make_data.m')     inputs 2×6561, targets 1×6561
2  app      nftool → Load Data: inputs/targets, Matrix columns
            → 70/15/15 → 20 neurons → TrainLM → Train
3  check    R > 0.999, RMS < 1.5e-3, max err < 6e-3
4  weights  nn_train(20)  →  nn_ctl.m + nn_weights.mat
5  model    FuzzyCtl → MATLAB Function (nn_ctl), keep ×0.05/acc/FF/clamp/gate
6  bench    3 × Closed profile, same metrics as PI/MPC/fuzzy
```

**What we expect:** a controller of the same shape and accuracy as the fuzzy, with 81 numbers
instead of 25 rules — the fourth entry in the bench table.
