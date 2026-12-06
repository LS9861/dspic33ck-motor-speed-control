# setup — running the bench

| File | Content |
|---|---|
| `PLOTTER_MANUAL.pdf` | starting the plotter, every control (Run/Stop, Manual, ref, duty, profiles), all 11 telemetry channels, expected values, troubleshooting |
| `motor_control_manual.pdf` | project manual: hardware, protocols, build steps |
| `signal_and_pin_plan.pdf` | signal and pin plan |

## First commands

```bat
python python\plot_signals.py --port COM4
```

| Action | How |
|---|---|
| speed control | untick Manual, type a reference, press **Run** |
| open-loop duty | tick Manual, press **Run**, move the slider |
| scripted profile | pick Closed / Open / Open low, press **Profile** |

Wiring: `../../hardware/wiring_v1.png`.
