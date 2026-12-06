# fuzzy — the fuzzy controller

| File | Content |
|---|---|
| `FUZZY_APP.pdf` | the design (inputs, 5×5 rules, output), the Fuzzy Logic Designer walkthrough for R2018a, and how to put it on the dsPIC |
| `fuzzy_structure.png` | the FIS block diagram (`plotfis`) |
| `fuzzy_mfs.png` | membership functions of both inputs and the output |
| `fuzzy_surface.png` | the control surface, 3-D and top view |
| `fuzzy_workflow.png` | the nine steps from opening the app to flashing |

## In one line

```
e and de -> 5 MFs each -> 25 diagonal rules -> Δu -> u += Δu, clamp 0.1…0.9
```

On the target: `interp2` over a sampled surface (≈2 µs), not `evalfis`.
Builder script: `../../../matlab/sysid/fuzzy_build_and_plot.m`.
