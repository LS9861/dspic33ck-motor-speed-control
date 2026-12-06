# PI controller

The PI is implemented **inside the Simulink model**, not as a separate file. This folder is the
reference for what those blocks contain.

## Where it lives

| Piece | Block in `ctrl_12Vmotor_PI.slx` |
|---|---|
| PI | `PID Controller` (discrete, parallel form, Ts = 0.01) |
| feedforward | `FeedFwd` (MATLAB Function, `d_ff = (n_ref + 27.9)/60.3`) |
| reference ramp | `RefRamp1` (Rate Limiter, +5 / −20 rpm/s) |
| anti-windup | back-calculation, `Kb = 10` |
| output clamp | `0.1 … 0.9` |

## Parameters (in `matlab/simulink/param.m`)

```matlab
Kp = 0.04;      % [duty/rpm]
Ki = 0.20;      % [duty/(rpm·s)]
u_min = 0.0;
u_max = 0.90;
```

How they were chosen: `docs/guides/pi/PI_TUNING_EXPLAINED.pdf`
(loop-gain-one rule → `Kp = 1/K`; integral zero at 5 rad/s → `Ki = 5·Kp`).

## Measured performance

| | value |
|---|---|
| overshoot, 0 → 5 rpm | 2.0 % |
| settling | 0.74 s |
| steady-state error | ≤ 0.1 rpm |
| RMS tracking | 6.26 rpm |

Evidence: `docs/analysis/pi/` and `docs/analysis/comparisons/`.

## Changing it

1. Edit `param.m` (the model reads these from the base workspace).
2. Rebuild: open `ctrl_12Vmotor_PI.slx`, run `param.m`, press **Build**.
3. Verify with the plotter's **Closed** profile, 3 runs, compare against
   `python/data/v1.2_modelff/`.

> The PID block's gains are *not* stored in `param.m` directly — the block references `Kp`,
> `Ki`, `u_min`, `u_max` from the base workspace. Keep `param.m` as the only source.
