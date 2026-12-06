# PI — the baseline controller

Everything about the PI that ships with this project.

| File | Content |
|---|---|
| `DATA_ANALYSIS_1.pdf` | plant identification from the first data set, and the PI's steady-state accuracy |
| `DATA_COMPARISON_v1_v1.2.pdf` | how the start-up overshoot was removed (172 % → 2 %): the model-based feedforward and the integrator reset |
| `comparison_v1_v1.2.png` | the four-panel figure for the document above |
| `DATA_COMPARISON_PI_vs_MPC.pdf` | **copy** of the cross-controller verdict — the canonical file lives in `../comparisons/` |

## The PI in one line

```
duty = (P + I) + feedforward + dead-zone        Kp = 0.04, Ki = 0.20
```

Tuning details: `../../guides/pi/PI_TUNING_EXPLAINED.pdf`.
Recorded data: `../../../python/data/v1.0_baseline/` and `v1.2_modelff/`.
