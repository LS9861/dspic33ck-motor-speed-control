# Fuzzy controller — design and how to build it in MATLAB

How the fuzzy speed controller for the JGA25-370 was designed, how to build it with the
**Fuzzy Logic Designer**, and how it goes onto the dsPIC. R2018a, Fuzzy Logic Toolbox 2.3.1.

---

## 1. What a fuzzy controller is

A PI controller computes:

```
u = Kp·e + Ki·∫e
```

A fuzzy controller says it in **words** instead of numbers:

> *"If the error is small and getting smaller, do almost nothing.
> If the error is large, increase the duty a lot."*

Those words are represented by **membership functions** (the "large", "small", "zero") and
connected by **rules**. The controller evaluates all rules, blends their conclusions, and
produces a number. It is a **non-linear** controller with no formula — which is exactly why it
behaves differently from the PI and is worth comparing.

| Part | Plain meaning |
|---|---|
| **Inputs** | error `e = n_ref − n`, and its rate `de` |
| **Membership functions (MF)** | how "true" each word is — e.g. `e = 2.1` is "positive small" to degree 0.84 |
| **Rules** | the if-then table |
| **Defuzzification** | turning the blended conclusions back into a number |

---

## 2. The design used here

**Structure:** a *fuzzy PI* — the output is the **change** of duty `Δu`, accumulated into the
applied duty. This is more robust than outputting the duty directly (it has built-in integral
action).

```
e, de ──► fuzzify ──► 25 rules ──► defuzzify ──► Δu ──► u = u + Δu ──► clamp 0.1…0.9
```

![structure](fuzzy_structure.png)

### Membership functions

Five triangular sets per variable — the classic *NB, NS, Z, PS, PB*
(negative big … positive big):

![membership functions](fuzzy_mfs.png)

| Variable | Range | Why that range |
|---|---|---|
| `e` | −5 … +5 rpm | the biggest step in the test profile is 5 rpm |
| `de` | −20 … +20 rpm/s | the motor can change speed by ~20 rpm/s |
| `Δu` | −0.05 … +0.05 | 5 % duty per 10 ms sample — fast enough, not violent |

### The rule table

Rows = error, columns = error rate, cell = resulting `Δu`:

| e \ de | NB | NS | Z | PS | PB |
|---|---|---|---|---|---|
| **NB** | NB | NB | NB | NS | Z |
| **NS** | NB | NB | NS | Z | PS |
| **Z** | NB | NS | Z | PS | PB |
| **PS** | NS | Z | PS | PB | PB |
| **PB** | Z | PS | PB | PB | PB |

Reading one cell: *"if the error is **Z** and the error rate is **PS**, then Δu is **PS**"* —
i.e. the speed is right but drifting up, so nudge the duty up a little.

The diagonal shape is the whole point: far from the target it acts strongly, near the target it
acts gently.

### The control surface

![control surface](fuzzy_surface.png)

The top view makes the design readable: a smooth diagonal ramp. Points checked:

| `e` | `de` | `Δu` |
|---|---|---|
| +5 | 0 | +0.042 |
| 0 | 0 | 0.000 |
| −5 | 0 | −0.042 |
| +2.5 | +10 | +0.042 |

---

## 3. Building it with the Fuzzy Logic Designer (R2018a)

![workflow](fuzzy_workflow.png)

### Step 1 — open the designer

```matlab
fuzzyLogicDesigner
```

In R2018a this opens the **Fuzzy Logic Designer**. (The older command `fuzzy` opens the same
tool.) A default FIS with one input and one output appears.

### Step 2 — add the second input

Toolbar: **Edit ▾ → Add Variable → Input**.
Rename the two inputs to `e` and `de` (click the label under each box).

### Step 3 — set the ranges

Double-click an input box → the **Membership Function Editor** opens.
Set **Range** to `[-5 5]` for `e`, `[-20 20]` for `de`.
Set the output range to `[-0.05 0.05]`.

### Step 4 — edit the membership functions

In the Membership Function Editor:

| Action | How |
|---|---|
| select a variable | drop-down at the top ("Input 1", "Input 2", "Output") |
| add a set | **Edit ▾ → Add MFs…** → type `trimf`, name `NB`, params |
| change shape | click the curve, drag its points |
| rename | double-click the name under the curve |

For five triangular sets on `[-5 5]`, the parameters are:

```
NB: [-5 -5 -2.5]     NS: [-5 -2.5 0]     Z: [-2.5 0 2.5]
PS: [0 2.5 5]        PB: [2.5 5 5]
```

(the three numbers are the triangle's left foot, peak, right foot)

### Step 5 — add the rules

**Edit ▾ → Rules…** opens the **Rule Editor**. One line per rule:

```
1. If (e is NB) and (de is NB) then (du is NB)
2. If (e is NB) and (de is NS) then (du is NB)
...
25. If (e is PB) and (de is PB) then (du is PB)
```

Use **Change format** and type the rules as text, or click through the drop-downs.
The connection is **and → min** (the weakest condition wins).

### Step 6 — look at it

| Menu | Shows |
|---|---|
| **View ▾ → Rules** | the rule viewer — move `e` and `de` sliders and watch `Δu` |
| **View ▾ → Surface** | the 3-D control surface (the figure above) |
| **View ▾ → Rule Viewer** | the firing strength of every rule for one operating point |

The **surface** is the quickest sanity check: it should be a smooth ramp, not a jagged mess.

### Step 7 — save / export

- **File ▾ → Export ▾ → To Workspace…** → variable name `motor_fuzzy`
- or `writefis(fis, 'motor_fuzzy')` to save a `.fis` file

The whole design can also be written as code (that is how `motor_fuzzy.fis` in this repo was
made — see `fuzzy_build_and_plot.m`, 30 lines, reproducible).

### Step 8 — test before flashing

```matlab
du = evalfis([e de], motor_fuzzy);
```

| input | expected |
|---|---|
| `[5 0]` | ≈ +0.042 |
| `[0 0]` | 0 |
| `[-5 0]` | ≈ −0.042 |

If the sign is wrong, the motor will run away — always check these three points first.

---

## 4. Putting it on the dsPIC

`evalfis` is not usable in generated code for this target. Instead, the surface is **sampled
once** and shipped as a table:

```matlab
[E, DE] = meshgrid(-5:0.25:5, -20:1:20);
DU = zeros(size(E));
for k = 1:numel(E)
    DU(k) = evalfis([E(k) DE(k)], motor_fuzzy);
end
```

Then in a MATLAB Function block:

```matlab
du = interp2(E, DE, DU, e, de, 'linear');   % bilinear lookup
du = min(0.05, max(-0.05, du));
u  = u + du;                                % accumulate
u  = min(0.9, max(0.1, u));                 % clamp
```

| Why this works | |
|---|---|
| `interp2` is codegen-safe | no toolbox call on the target |
| deterministic | fixed memory, fixed time |
| fast | ≈ 2 µs at 100 Hz |
| identical behaviour | the table *is* the FIS, sampled at 0.25 rpm / 1 rpm/s |

Accuracy: the table resolution is finer than the membership functions' width, so the
interpolated surface matches `evalfis` to within a few percent.

---

## 5. What to expect against the PI

| | PI with feedforward | Fuzzy PI |
|---|---|---|
| steady-state error | integral action → 0 | integral action (accumulator) → 0 |
| large step | linear, may overshoot | gentle far away, strong when needed |
| tuning | 2 numbers | 25 rules + 15 MF positions |
| transparency | formula | rules you can read |
| dead zone | handled by the feedforward | **needs the same feedforward** — fuzzy does not know about it |

**Important:** the fuzzy controller replaces the PI, *not* the feedforward. The dead zone still
has to be compensated, otherwise the fuzzy controller faces a plant that does nothing for half
its output range.

---

## 6. Reuse on another machine

| Change | How |
|---|---|
| ranges | set the MF ranges to your error / rate / output limits |
| rules | the same diagonal table works for any "increase to catch up" plant |
| sample time | `de` must be per second — divide by `Ts` if you compute per sample |

---

## 7. Files

| File | Content |
|---|---|
| `matlab/sysid/fuzzy_build_and_plot.m` | builds the FIS and all figures in one run |
| `motor_fuzzy.fis` | the saved controller |
| `docs/guides/fuzzy_*.png` | structure, MFs, surface, workflow |
