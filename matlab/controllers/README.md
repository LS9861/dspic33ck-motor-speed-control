# Controllers

One folder per controller. **Code only** — the Simulink models and the shared parameters stay
in `matlab/simulink/`.

```
matlab/
├── simulink/            models + shared parameters + driver code
│   ├── ctrl_12Vmotor_PI.slx
│   ├── ctrl_12Vmotor_MPC.slx
│   ├── param.m          gains, limits, timing  (shared by every model)
│   ├── statusword.m     DTC block used by both models
│   └── ina228.c/.h      I2C driver
│
└── controllers/         one folder per controller
    ├── pi/              the PI (implemented inside the model) + this note
    ├── mpc/             mpc_ctl.m — the QP controller
    └── fuzzy/           motor_fuzzy.fis + the builder script
```

## Why this split

| Lives in | Why |
|---|---|
| `matlab/simulink/` | anything the models need to build: `param.m`, block sources, models |
| `matlab/controllers/<name>/` | the controller's own logic, its parameters, its design files |

The models never *read* these folders — the MATLAB Function blocks carry their own copy of the
code. The folders are the **source of truth** you edit, then paste into the block (or sync with
a short script).

## Status

| Controller | File | In a model? |
|---|---|---|
| PI | `pi/README.md` (gains in `param.m`) | ✅ `ctrl_12Vmotor_PI.slx` |
| MPC | `mpc/mpc_ctl.m` | ✅ `ctrl_12Vmotor_MPC.slx` |
| Fuzzy | `fuzzy/motor_fuzzy.fis` | ⬜ designed, not yet integrated |
| NN | — | ⬜ not started |

Measured results: `docs/analysis/`. Guides: `docs/guides/`.
