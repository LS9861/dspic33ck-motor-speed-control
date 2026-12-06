# Fuzzy controller

Designed, **not yet integrated** into a model.

| File | What |
|---|---|
| `motor_fuzzy.fis` | the fuzzy inference system: 2 inputs (`e`, `de`), 5 membership functions each, 25 rules, output `Δu` |
| `fuzzy_build_and_plot.m` | rebuilds the FIS from code and regenerates every figure in the guide |

## The controller

```
e = n_ref − n          −5 … +5 rpm
de = change of e       −20 … +20 rpm/s
Δu = output            −0.05 … +0.05 duty
```

Rule table (rows = `e`, columns = `de`, classic diagonal):

| e \ de | NB | NS | Z | PS | PB |
|---|---|---|---|---|---|
| **NB** | NB | NB | NB | NS | Z |
| **NS** | NB | NB | NS | Z | PS |
| **Z** | NB | NS | Z | PS | PB |
| **PS** | NS | Z | PS | PB | PB |
| **PB** | Z | PS | PB | PB | PB |

## How to use it

```matlab
fis = readfis('matlab/controllers/fuzzy/motor_fuzzy.fis');
du  = evalfis([e de], fis);        % design / test in MATLAB
```

## How it would go on the target

`evalfis` is not codegen-friendly, so sample the surface once and ship it as a table:

```matlab
[E, DE] = meshgrid(-5:0.25:5, -20:1:20);
DU = zeros(size(E));
for k = 1:numel(E)
    DU(k) = evalfis([E(k) DE(k)], fis);
end
```

then in a MATLAB Function block:

```matlab
du = interp2(E, DE, DU, e, de, 'linear');
u  = min(0.9, max(0.1, u + du));      % accumulate + clamp
```

**Do not forget the feedforward** — the fuzzy controller replaces the PI, not the dead-zone
compensation.

Full guide: `docs/guides/fuzzy/FUZZY_APP.pdf`.
