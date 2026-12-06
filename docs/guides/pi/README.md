# pi — the PI controller

| File | Content |
|---|---|
| `PI_TUNING_EXPLAINED.pdf` | how `Kp = 0.04` and `Ki = 0.20` were found: the loop-gain rule, the integral time, and the Bode, root locus, step and sensitivity plots |
| `pi_bode.png` | open-loop Bode with margins — **PM 67.2°, GM 23.2 dB, crossover 7.6 rad/s** |
| `pi_rootlocus.png` | root locus with the PI zero |
| `pi_step.png` | closed-loop step response (with and without the 20 ms delay) |
| `pi_sensitivity.png` | disturbance rejection |

## In one line

```
Kp = 1/K ≈ 0.04       Ki = 5·Kp = 0.20       plus a model-based feedforward
```
