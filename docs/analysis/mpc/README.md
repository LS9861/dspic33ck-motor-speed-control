# MPC — the model-based experiment

Everything about the MPC branch of this project.

| File | Content |
|---|---|
| `MODEL_AND_MPC_v2.pdf` | plant model (fit 96.9 %), MPC design, solver, five tuning rounds |
| `mpc_vs_pi_sim.png` | first simulation comparison |
| `mpc_custom_qp.png` | the condensed-QP implementation |
| `mpc_ctl_test.png` | on-target function validated against the model |
| `mpc_trim_test.png` | offset-free trim proven against a 15 % model error |
| `mpc_current_test.png` | current-constraint experiment |
| `DATA_COMPARISON_PI_vs_MPC.pdf` | **copy** of the cross-controller verdict — canonical file in `../comparisons/` |

## The MPC in one line

```
condensed QP, Np = 25, Nc = 5, offset-free integral trim, duty and current constraints
```

Controller: `../../../matlab/controllers/mpc/mpc_ctl.m`
Guide: `../../guides/mpc/MPC_EXPLAINED.pdf`
Recorded data: `../../../python/data/mpc_v2.0/` … `mpc_v2.4/`, `open_low/`
