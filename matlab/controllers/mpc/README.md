# MPC controller

`mpc_ctl.m` — the condensed-QP MPC that runs on the dsPIC inside
`ctrl_12Vmotor_MPC.slx` (a MATLAB Function block named `StatusWord`… no, named **`MATLAB
Function`**, wired `n_shaft_f → in1`, `e_n → in2`, unit delay → `in3`).

## What the file contains

| Section | Purpose |
|---|---|
| parameters | plant `a`, `b`, dead zone `u0`, horizons `Np = 25`, `Nc = 5`, `R = 0.05`, rate limit, trim gains |
| `persistent` init | builds `Phi`, `Su`, `H` **once** on the first call (no data files on the target) |
| QP | 40 projected-gradient iterations with a Gershgorin step size |
| integral trim | offset-free correction, `KI_TRIM = 0.03`, clamp ±0.05 |
| current cap | optional duty cap from the current model (`I_MAX`; set 0.5 A to disable) |
| output | duty, rate-limited and clamped to 0.0…0.9 |

## Interface

```matlab
function u = mpc_ctl(n_meas, n_ref, u_prev)
```

| port | signal in the model |
|---|---|
| `n_meas` | `n_shaft_f` (From14) |
| `n_ref` | `RefRamp1` output (the ramped reference) |
| `u_prev` | unit delay of the controller's own output, initialised 0.455 |

## Model of the plant it uses

```
x[k+1] = 0.97382·x[k] + 1.65916·(u[k−2] − 0.475)
```

Identified in `docs/guides/system-id/`; design in `docs/analysis/mpc/MODEL_AND_MPC_v2.pdf`.

## Editing it

1. Change `mpc_ctl.m`.
2. Sync it into the model's MATLAB Function block (the block stores its own copy):
   ```matlab
   load_system('ctrl_12Vmotor_MPC');
   sf = sfroot;
   ch = sf.find('-isa','Stateflow.EMChart','Path','ctrl_12Vmotor_MPC/MATLAB Function');
   ch.Script = fileread('matlab/controllers/mpc/mpc_ctl.m');
   save_system('ctrl_12Vmotor_MPC');
   rtwbuild('ctrl_12Vmotor_MPC');
   ```
3. Keep the block's port data types on **Inherit** — forcing `double` breaks the build.

## Results

Five measured rounds and the verdict: `docs/analysis/comparisons/DATA_COMPARISON_PI_vs_MPC.pdf`.
Tutorial: `docs/guides/mpc/MPC_EXPLAINED.pdf`.
