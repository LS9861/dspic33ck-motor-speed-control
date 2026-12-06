# Documentation

Everything is grouped by **purpose**, not by file type. Each document exists as
`.md` (source, editable), `.docx` (editable in Word) and `.pdf` (read-only, for sharing).

```
docs/
├── releases/     what each version does
├── analysis/     what the measured data says
├── guides/       how to use the system
├── hardware/     wiring and block diagrams
└── (vendor/      third-party PDFs — not committed)
```

---

## releases/ — version notes

| File | Content |
|---|---|
| `VERSION_1.pdf` | **v1.0** — features, wiring table, all three protocols, control parameters, verified results, limitations, build steps |

Add `VERSION_2.pdf` here when the next major release lands.

## analysis/ — data-driven documents

| File | Content |
|---|---|
| `DATA_ANALYSIS_1.pdf` | plant identification from the v1.0 baseline: static gain 60.3 rpm/duty, dead zone 0.463, τ 0.11 s, dead time 0.03 s; PI steady-state accuracy |
| `DATA_COMPARISON_v1_v1.2.pdf` | **how the start-up overshoot was removed** (172 % → 2 %): the constant-feedforward problem, the model-based feedforward, the integrator reset, and the bug that caused the residual offset |
| `comparison_v1_v1.2.png` | the 4-panel comparison figure used in that document |

Raw measurements live outside `docs/`, in `python/data/<version>/`.

## guides/ — how to operate it

| File | Content |
|---|---|
| `PI_TUNING_EXPLAINED.pdf` | how the PI gains were found: the plant, Kp/Ki rules, Bode, root locus, step response |
| `SYSTEM_ID_EXPLAINED.pdf` | how the plant model was identified, and how to repeat it |
| `IDENT_TOOL_APP.pdf` | step-by-step walkthrough of the System Identification app (`ident`) |
| `MPC_EXPLAINED.pdf` | what MPC is, every parameter, and when it is worth it |
| `PLOTTER_MANUAL.pdf` | starting the plotter, every control (Run/Stop, Manual, ref, duty, profiles), all telemetry channels, expected values, troubleshooting |
| `motor_control_manual.pdf` | project manual |
| `signal_and_pin_plan.pdf` | signal and pin plan |

## hardware/ — wiring and diagrams

| File | Content |
|---|---|
| `wiring_v1.png` | complete wiring: PC, dsPIC, L298N, motor/encoder, ESP32-C3 + INA228, supply |
| `command_link_model.png` | command-path block diagram and frame layout |
| `wiring_speed_setup.png` | earlier wiring sheet (superseded by `wiring_v1.png`) |

---

## Conventions

| Rule | Why |
|---|---|
| one folder per purpose, never per file type | stays readable as documents grow |
| keep the `.md` next to the `.docx`/`.pdf` | the markdown is the source of truth; the others are exports |
| name files `TOPIC_N` for versioned documents (`VERSION_1`, `DATA_ANALYSIS_1`) | history stays browsable |
| put figures that belong to one document beside it | relative links keep working in `.md` and `.docx` |
| third-party PDFs (Microchip guides) are not committed | size and licensing |
