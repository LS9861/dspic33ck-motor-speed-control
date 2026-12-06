# mpc — Model Predictive Control

| File | Content |
|---|---|
| `MPC_EXPLAINED.pdf` | what MPC is, in plain language: the loop, the cost function, every parameter, the offset trap, and the five-round case study |
| `mpc_concept.png` | receding horizon: predict ahead, optimise, apply one move |
| `mpc_parameters.png` | what Np and R actually change on this machine |
| `mpc_offset_explained.png` | why a pure MPC leaves a steady-state error and what the integral trim does |

## In one line

```
Np = 25, Nc = 5, Q = 1, R = 0.05, rate limit 0.05, plus an integral trim
```

Controller: `../../../matlab/controllers/mpc/mpc_ctl.m`
Results: `../../analysis/mpc/` and `../../analysis/comparisons/`.
