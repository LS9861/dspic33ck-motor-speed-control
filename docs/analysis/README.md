# docs/analysis — the measurements

Each folder holds the documents for one controller, so you only open what you need.

```
analysis/
├── pi/            the baseline: plant identification + PI tuning results
├── mpc/           the MPC study: model, design, five tuning rounds
├── comparisons/   cross-controller verdicts (canonical copies)
└── fuzzy/         (results once measured)
```

## Where to start

| I want to… | Open |
|---|---|
| know what the machine does | `pi/DATA_ANALYSIS_1.pdf` |
| see how the overshoot was removed | `pi/DATA_COMPARISON_v1_v1.2.pdf` |
| understand the MPC and what it needed | `mpc/MODEL_AND_MPC_v2.pdf` |
| know who won | `comparisons/DATA_COMPARISON_PI_vs_MPC.pdf` |

## The rule about comparisons

A comparison between two controllers lives **once**, in `comparisons/`. A copy of the PDF is
also placed in each controller folder that it talks about (`pi/`, `mpc/`), so you find it from
either side — but the editable sources exist only in `comparisons/`, so they cannot diverge.

Raw measurements are not here — they live next to the tool that produced them, in
`python/data/<controller>/`.
