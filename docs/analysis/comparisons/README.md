# Comparisons — cross-controller results

The canonical home of every document that compares two or more controllers.

| File | Content |
|---|---|
| **`FINAL_VERDICT.pdf`** | **2-page summary of all controllers** (PI, MPC, Fuzzy, PI-no-ramp, NN): setup, plots, numbers, who wins/loses and why |
| `DATA_COMPARISON_PI_vs_MPC.pdf` | five measured rounds, PI vs MPC, with the current-constraint experiment |
| `DATA_COMPARISON_PI_vs_FUZZY.pdf` | PI vs fuzzy, the three-bug story, the reference-shaping experiment |
| `comparison_pi_mpc*.png`, `comparison_pi_fuzzy*.png`, `final_all_controllers.png` | the four-panel figures |

## Result in one table

| | PI v1.2 | MPC v2.2 | Fuzzy v1.0 |
|---|---|---|---|
| Overshoot 0 → 5 rpm | 2.0 % | 7.3 % | **0.0 %** |
| Settling | 0.74 s | 1.04 s | **0.73 / 0.39 / 0.31 / 0.26 s** |
| RMS tracking | **6.26 rpm** | 6.58 rpm | 6.40 rpm |
| Steady-state error | 0.063 rpm | **0.048 rpm** | ~0.06 rpm |
| Steady ripple | **0.05 rpm** | — | 0.20 rpm |
| Effort | **4 numbers** | QP + trim + model | 25 rules + 3 bugs |

**The PI wins on balance** (simplest, smoothest, best RMS). **The fuzzy wins on transients**
(2–3× faster settling; 0 % overshoot on a raw step while the PI without the ramp overshoots
185 %). **The MPC wins on steady-state accuracy** and is the only one that can hold a hard
constraint. The ramp is the most important non-controller block in the project.

## Copies

The PDF is also copied into `../pi/` and `../mpc/` so each controller's folder is
self-contained. **Only the copies here are maintained** — edit here, re-copy after.

Future comparisons (fuzzy, NN) go in this folder too, following the same rule.
