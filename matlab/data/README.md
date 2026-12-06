# data — MATLAB data files

`.mat` files produced or consumed by the MATLAB scripts.

| File | What | Used by |
|---|---|---|
| `mpc_data.mat` | `Phi`, `Su`, `H`, `SuQ`, `alpha` — the condensed-QP matrices from the first MPC design | historical only: `mpc_ctl.m` now builds its own matrices on the first call, so nothing depends on this file |

## Why a separate folder

The models must be built from `matlab/simulink/`, and that folder should only contain what the
build needs. Generated or archived data lives here so it does not clutter the model folder.

## Recording data is elsewhere

The bench measurements (CSV, 100 Hz) are next to the tool that captured them:

```
python/data/
├── v1.0_baseline/    PI constant feedforward
├── v1.2_modelff/     PI + model feedforward + integrator reset
├── open_low/         low-speed identification (50–58 % duty)
├── mpc_v2.0/ … mpc_v2.4/
```

See `docs/analysis/` for what each one proved.
