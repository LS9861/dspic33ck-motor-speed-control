# Comparisons — cross-controller results

The canonical home of every document that compares two or more controllers.

| File | Content |
|---|---|
| `DATA_COMPARISON_PI_vs_MPC.pdf` | **the verdict**: five measured rounds, PI vs MPC, with the current-constraint experiment |
| `comparison_pi_mpc*.png` | the four-panel figures for each round |

## Result in one table

| | PI v1.2 | Best MPC (v2.2) |
|---|---|---|
| Overshoot 0 → 5 rpm | **2.0 %** | 7.3 % |
| Settling | **0.74 s** | 1.0 s |
| RMS tracking | **6.26 rpm** | 6.58 rpm |
| Steady-state error | 0.063 rpm | **0.048 rpm** |

**The PI wins.** It carries a model-based feedforward *and* an integrator; every MPC variant
needed the integrator added back, and a better-fitting model made the closed loop worse.

## Copies

The PDF is also copied into `../pi/` and `../mpc/` so each controller's folder is
self-contained. **Only the copies here are maintained** — edit here, re-copy after.

Future comparisons (fuzzy, NN) go in this folder too, following the same rule.
