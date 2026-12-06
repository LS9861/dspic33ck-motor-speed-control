# Documentation

Two kinds of document, each organised by **controller or topic**, so you go straight to what
you need.

```
docs/
├── releases/     what each version does
├── analysis/     what the measurements say     (by controller)
│   ├── pi/
│   ├── mpc/
│   ├── comparisons/
│   └── fuzzy/    (results once measured)
├── guides/       how to use things             (by topic)
│   ├── setup/
│   ├── system-id/
│   ├── pi/
│   ├── mpc/
│   └── fuzzy/
├── hardware/     wiring and block diagrams
└── README.md     this file
```

Every folder has its own `README.md` describing its files, so you never have to read this
index if you already know where you are going.

---

## Start here

| I want to… | Go to |
|---|---|
| **drive the motor and record data** | [`guides/setup/PLOTTER_MANUAL.pdf`](guides/setup/PLOTTER_MANUAL.pdf) |
| **understand the PI** (the controller that ships) | [`guides/pi/PI_TUNING_EXPLAINED.pdf`](guides/pi/PI_TUNING_EXPLAINED.pdf) |
| **identify a plant** | [`guides/system-id/SYSTEM_ID_EXPLAINED.pdf`](guides/system-id/SYSTEM_ID_EXPLAINED.pdf) |
| **use the System Identification app** | [`guides/system-id/IDENT_TOOL_APP.pdf`](guides/system-id/IDENT_TOOL_APP.pdf) |
| **understand MPC** | [`guides/mpc/MPC_EXPLAINED.pdf`](guides/mpc/MPC_EXPLAINED.pdf) |
| **build a fuzzy controller** | [`guides/fuzzy/FUZZY_APP.pdf`](guides/fuzzy/FUZZY_APP.pdf) |
| **see who won** | [`analysis/comparisons/DATA_COMPARISON_PI_vs_MPC.pdf`](analysis/comparisons/DATA_COMPARISON_PI_vs_MPC.pdf) |
| **wire the hardware** | [`hardware/wiring_v1.png`](hardware/wiring_v1.png) |
| **see what v1.0 contained** | [`releases/VERSION_1.pdf`](releases/VERSION_1.pdf) |

---

## analysis/ — the evidence

| Folder | Contains |
|---|---|
| [`pi/`](analysis/pi/) | plant identification, the feedforward fix (172 % → 2 % overshoot), PI-vs-MPC copy |
| [`mpc/`](analysis/mpc/) | model + MPC design, solver validation, trim and current experiments |
| [`comparisons/`](analysis/comparisons/) | **canonical** cross-controller verdicts |
| `fuzzy/` | reserved for the fuzzy results |

**Rule:** a comparison lives once in `comparisons/`; a PDF copy is also placed in the
controller folders it discusses (`pi/`, `mpc/`), so it is findable from both sides without
duplicating the editable sources.

## guides/ — the how-to documents

| Folder | Contains |
|---|---|
| [`setup/`](guides/setup/) | plotter manual, project manual, signal & pin plan |
| [`system-id/`](guides/system-id/) | identification recipe + System Identification app walkthrough |
| [`pi/`](guides/pi/) | how Kp and Ki were found, with Bode / root locus / step plots |
| [`mpc/`](guides/mpc/) | MPC explained, parameter by parameter |
| [`fuzzy/`](guides/fuzzy/) | fuzzy design + Fuzzy Logic Designer walkthrough |

## conventions

| Rule | Why |
|---|---|
| one folder per controller / topic | you open only what interests you |
| keep `.md` beside `.docx` and `.pdf` | the markdown is the source; the others are exports |
| name versioned documents `TOPIC_N` | history stays browsable |
| figures sit beside their document | relative links work in `.md` and `.docx` |
| third-party PDFs are not committed | size and licensing |
