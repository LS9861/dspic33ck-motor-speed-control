# nn — the neural-network controller

| File | Content |
|---|---|
| `NN_APP.pdf` | step-by-step: dataset from the fuzzy teacher → `nftool` → weights → `nn_ctl.m` → model → bench |
| `NN_BLOCKS.pdf` | every block of the NN controller (input vector, clamps, NNCtl, ×0.05, accumulator, feedforward, gate), plus why a steady-state error remains and how to remove it |

## In one line

```
(e, de) → 2-20-1 MLP → Δu → ×0.05 → accumulator → + feedforward → clamp → duty
```

The network replaces **only** `FuzzyCtl`. Everything around it is unchanged.

## Files

| File | Role |
|---|---|
| `../../../matlab/simulink/ctrl_12Vmotor_NN_Ctrl.slx` | the NN model (`NNCtl` replaced `FuzzyCtl`) |
| `../../../matlab/simulink/ctrl_12Vmotor_NN_App.slx` | the same model with the app-generated Simulink network block (`NNApp`) |
| `../../../matlab/controllers/nn/nn_make_data.m` | samples the FIS universe → `inputs` (2×6561), `targets` (1×6561) |
| `../../../matlab/controllers/nn/nn_train.m` | trains the 2-20-1 net, reports R/RMS/max error, writes `nn_ctl.m` and `nn_weights.mat` |
| `../../../matlab/controllers/nn/nn_ctl.m` | the controller used in the model (vector input, weights inline) |
| `../../../matlab/controllers/nn/nn_ctl_app.m` | the app's "Generate MATLAB Function" output — reference only |
| `../../../matlab/controllers/nn/nn_app_script.m` | the app's generated training script — reference only |
| `../../../matlab/controllers/nn/nn_net_block.slx` | the app's generated Simulink network block diagram |
| `../../../matlab/controllers/nn/nn_loop_sim.m` | closed-loop simulation on the identified plant |
| `../../analysis/nn/sim_loop.png` | the simulation result |

## Measured fit (20 hidden neurons)

```
R 0.9991   RMS 1.08e-3   max error 5.2e-3   (Δu range ±0.042)
hand-written MLP vs toolbox: max difference 1e-15
```

## Status

Built into `ctrl_12Vmotor_NN_Ctrl.slx` (`ctrl_12Vmotor_NN_Ctrl.hex`, 69 139 B) and simulated — **not yet measured on the bench**.
