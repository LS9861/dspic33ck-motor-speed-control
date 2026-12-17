# Controllers

One folder per controller. **Code only** — the Simulink models and the shared parameters stay
in `matlab/simulink/`.

```
matlab/
├── simulink/            models + shared parameters
│   ├── ctrl_12Vmotor_PI.slx
│   ├── ctrl_12Vmotor_MPC.slx
│   ├── ctrl_12Vmotor_Fuzzy.slx
│   ├── param.m          gains, limits, timing  (shared by every model)
│   └── statusword.m     DTC block used by all models
│
└── controllers/         one folder per controller
    ├── pi/              the PI (implemented inside the model) + this note
    ├── mpc/             mpc_ctl.m — the QP controller
    └── fuzzy/           motor_fuzzy.fis, fuzzy_init.m, builder, loop simulation
```

The unused INA228 I2C driver is in `matlab/archive/ina228/` (not compiled).

## Why this split

| Lives in | Why |
|---|---|
| `matlab/simulink/` | anything the models need to build: `param.m`, block sources, models |
| `matlab/controllers/<name>/` | the controller's own logic, its parameters, its design files |

The models never *read* these folders — the MATLAB Function blocks carry their own copy of the
code. The folders are the **source of truth** you edit, then paste into the block (or sync with
a short script). The fuzzy FIS is the exception: the model refers to the workspace variable
`motor_fuzzy`, loaded by `fuzzy/fuzzy_init.m` before each build.

## Status

| Controller | File | In a model? | Measured? |
|---|---|---|---|
| PI | `pi/README.md` (gains in `param.m`) | ✅ `ctrl_12Vmotor_PI.slx` | ✅ |
| MPC | `mpc/mpc_ctl.m` | ✅ `ctrl_12Vmotor_MPC.slx` | ✅ |
| Fuzzy | `fuzzy/motor_fuzzy.fis` | ✅ `ctrl_12Vmotor_Fuzzy.slx` | ✅ v1.0 |
| NN | nn/nn_ctl.m, nn/nn_train.m, nn/nn_make_data.m | ⬜ designed + simulated (not in a model yet) | — |

Measured results: `docs/analysis/` (PI vs MPC, PI vs fuzzy). Guides: `docs/guides/`.
