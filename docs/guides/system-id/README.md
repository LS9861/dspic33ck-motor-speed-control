# system-id — identifying a plant

| File | Content |
|---|---|
| `SYSTEM_ID_EXPLAINED.pdf` | the five-step recipe: design the experiment, record, look, fit, validate. MATLAB 2018a capability table and the pitfalls we hit |
| `IDENT_TOOL_APP.pdf` | click-by-click use of the System Identification app (`ident`): dialogs, loop type, pole/zero choice, how K and Tp are computed |
| `sysid_steps.png` | the step test, measured vs model |
| `ident_app_workflow.png`, `ident_app_dialogs.png` | the app workflow and its two dialogs |

## The short version

1. Record **open loop** steps across the whole range.
2. Find the dead zone and **subtract it** from the input.
3. Fit `x[k+1] = a·x[k] + b·(u[k−d] − u0)`.
4. Validate by **free-run simulation**, not by one-step error.
5. Cross-check with `tfest`.

Scripts: `../../../matlab/sysid/` (`prep_ident_data.m`, `sysid_walkthrough.m`, `fuzzy_build_and_plot.m`).
