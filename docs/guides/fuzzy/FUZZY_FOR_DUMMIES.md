# Fuzzy logic for dummies — built on a real motor controller

A beginner's guide to fuzzy control, using this project's speed controller as the worked
example. No maths beyond multiplication and "greater than".

**What you will be able to do after reading:** choose the inputs, pick the membership
functions, write the rules, and explain why each number is what it is — for the controller in
`matlab/controllers/fuzzy/motor_fuzzy.fis`.

---

## 1. Why fuzzy at all?

A classic controller uses a formula. "If the error is more than 5 rpm, add 0.04 × error to the
duty." A fuzzy controller uses **sentences a human would say**: "if the error is medium and the
error is growing fast, increase the duty a lot."

The difference shows up at the boundaries:

![crisp vs fuzzy](book/01_crisp_vs_fuzzy.png)

| Classic logic | Fuzzy logic |
|---|---|
| 29.9 °C is **not hot**, 30.1 °C is **hot** | 25 °C is 0.33 hot, 30 °C is 0.67 hot |
| everything jumps at the threshold | everything changes **gradually** |
| easy to prove, hard to describe | easy to describe, harder to prove |

Fuzzy control is worth it when:

- the plant is non-linear (ours is: a **dead zone** below 47.5 % duty and a hard saturation),
- an experienced operator can explain the action in words,
- a formula would need many special cases.

It is *not* worth it when a PI works — and in this project a PI does work. That is exactly why
the comparison matters: fuzzy earned its place only after three bugs were fixed.

---

## 2. Five words you need

| Word | Meaning | In this project |
|---|---|---|
| **Universe of discourse** | the range a variable can take | `e` from −5 to +5 rpm |
| **Membership function (MF)** | a curve saying *how much* a value belongs to a word | the triangle for "PB" |
| **Linguistic variable** | a named quantity | `e`, `de`, `Δu` |
| **Rule** | one `IF … THEN …` sentence | "IF e is Z AND de is PS THEN Δu is PS" |
| **Defuzzification** | turning the fuzzy result back into one number | the **centroid** |

The names `NB NS Z PS PB` are the standard shorthand:

```
NB = Negative Big      NS = Negative Small     Z = Zero
PS = Positive Small    PB = Positive Big
```

---

## 3. Step 1 — choose the inputs and their ranges

### Which inputs?

Two, and they are the same pair every speed loop uses:

| Input | Symbol | Meaning |
|---|---|---|
| error | `e` | how far the speed is from the target: `e = n_ref − n` |
| error change | `de` | how fast the error is moving: `de = (e − e_prev)/Ts` |

`e` answers *"how wrong am I?"*, `de` answers *"am I getting better or worse?"* Without `de`
the controller has no damping — it will overshoot on every step.

### Which range?

**From measured data, not from taste.** We logged the error from the PI runs and looked at it:

![universe choice](book/07_universe_choice.png)

Most of the error is inside **±5 rpm**, which is why the universe is ±5. The error *rate* is a
different story: it reaches hundreds of rpm/s during a step, far beyond ±20 — that is why the
input is **clamped** to ±20 (and why forgetting the clamp was bug #2, see §9).

> **Rule of thumb:** make the universe cover roughly the range you want the controller to
> distinguish finely. Values outside are saturated — they all mean "very big".

---

## 4. Step 2 — choose the membership functions

This is the part everyone asks about: **why five triangles?**

### Shape

![shapes](book/02_mf_shapes.png)

| Shape | Parameters | Cost | When |
|---|---|---|---|
| **triangle** | 3 numbers | cheapest | **this project** |
| trapezoid | 4 numbers | same | when "fully true" over a band |
| gaussian | 2 numbers | `exp()` on a dsPIC | smooth, rarely worth it |

A dsPIC has an FPU for `single` but `exp()` is still expensive. Triangular MFs need only a
subtract and a divide — that matters at 100 Hz.

### Count

More MFs = finer resolution but more rules (`n²` for two inputs):

| MFs per input | Rules | Resolution | Cost |
|---|---|---|---|
| 3 | 9 | coarse | cheap |
| **5** | **25** | **good** | **~2 KB code** |
| 7 | 49 | fine | 2× the work |
| 9 | 81 | very fine | rarely worth it |

Five is the usual compromise: 25 rules fit in a small flash budget and are still few enough to
reason about by hand.

### Spacing and overlap

![universes](book/03_universes.png)

Three rules the project follows:

1. **Peaks evenly spaced** over the universe: `−5, −2.5, 0, +2.5, +5`.
2. **Neighbours overlap by exactly half** — at the crossing point each is 0.5. Less overlap
   leaves holes (an input where no rule fires); more overlap blurs everything.
3. **The edge MFs are half-triangles** (`NB` is `[-5 -5 -2.5]`) so the whole universe is covered.

The same design is repeated for `de` (±20, peaks every 10) and `Δu` (±0.05, peaks every 0.025).

---

## 5. Step 3 — write the rules

A two-input controller with 5 sets each needs **5 × 5 = 25 rules**. Write them as a table:

![rules](book/05_rules.png)

**Rows** = the error, **columns** = the error change, **cell** = what to do.

The project's table is the classic **diagonal**:

| if `e` is … | and `de` is … | then `Δu` is … | in words |
|---|---|---|---|
| NB | anything negative | NB | far too slow and getting worse → push hard |
| NB | Z | NB | far too slow, not moving → push |
| Z | Z | Z | on target, stable → do nothing |
| Z | PS | PS | on target but rising → anticipate, back off a little |
| PS | PS | PB | too fast and getting worse → back off hard |
| PB | anything positive | PB | far too fast → back off hard |

Read the table like a person driving:

- the **main diagonal** (top-left to bottom-right) is "error → opposite reaction",
- cells **below** the diagonal are *more aggressive* because the error is growing,
- cells **above** are *less aggressive* — the error is already shrinking, so calm down.

That last point is the whole value of `de`: **it lets the controller ease off before reaching the
target**, which is what a human does and a plain proportional controller does not.

> **Rule of thumb:** if you cannot explain a cell in one sentence, the rule is wrong.

---

## 6. Step 4 — choose the output

The output is the **change** of duty, not the duty:

```
Δu  ∈ [−0.05, +0.05] duty      (5 sets, same NB…PB pattern)
```

Why a *change* and not a duty? Because then the controller becomes a **fuzzy PI**: the duty
accumulates

```
u_acc = u_acc + Δu          (the integral)
duty  = u_acc + feedforward (the operating point)
```

With a direct output you would get a fuzzy **P** controller — faster but never able to remove a
steady-state error, because at `e = 0` it outputs 0.

The feedforward is separate and comes from the plant model:

```
duty = u_acc + 0.0166·n_ref + 0.463
```

---

## 7. Step 5 — what the computer actually does

Take a real case from the project: **e = 1.2 rpm, de = 3 rpm/s**.

### (a) Fuzzify — one number becomes two truths

![fuzzify](book/04_fuzzify.png)

```
e = 1.2  →  μ(Z) = 1 − 1.2/2.5 = 0.52
            μ(PS) = 1.2/2.5     = 0.48
de = 3   →  μ(Z) = 1 − 3/10     = 0.70
            μ(PS) = 3/10        = 0.30
```

### (b) Fire the rules — AND is `min`

| rule | strength = min(μ_e, μ_de) | output set |
|---|---|---|
| e is Z **and** de is Z → Δu is Z | min(0.52, 0.70) = **0.52** | Z |
| e is Z **and** de is PS → Δu is PS | min(0.52, 0.30) = **0.30** | PS |
| e is PS **and** de is Z → Δu is PS | min(0.48, 0.70) = **0.48** | PS |
| e is PS **and** de is PS → Δu is PB | min(0.48, 0.30) = **0.30** | PB |

Only 4 of the 25 rules fired. For each output set, keep the **strongest** strength (`max`):

```
Z  → 0.52      PS → max(0.30, 0.48) = 0.48      PB → 0.30
```

### (c) Aggregate — cut and union

![inference](book/06_inference.png)

Each output set is **cut** at its strength, then all cuts are **unioned** (the grey shape).

### (d) Defuzzify — centre of mass

```
           Σ (Δu · μ)
   Δu* = ─────────────  =  +0.01334 duty
             Σ μ
```

So this sample adds **+1.3 % duty**. Next sample, the error will be slightly different and the
answer will move smoothly — that smoothness is the whole point.

### (e) Then the outer loop

```
u_acc = clamp(u_acc + 0.05 · Δu*, −0.35 … 0.45)     ← note the ×0.05 gain
duty  = clamp(u_acc + 0.0166·n_ref + 0.463, 0.1 … 0.9)
```

The ×0.05 gain exists because the raw Δu was far too strong for this plant (bug #3).

---

## 8. Step 6 — tuning, without guessing

The controller has only four knobs that matter. Change them in this order:

| Symptom | Knob | Direction |
|---|---|---|
| oscillates around the target | **output gain** (`FzGainDU`) | ↓ 0.05 → 0.02 |
| slow to arrive | output gain | ↑ 0.05 → 0.1 |
| permanent offset | accumulator limits | widen `−0.35 … 0.45` |
| overshoot on steps | the `Z` row of the table, or the gain | soften |
| twitchy, follows noise | the `de` input | filter it or reduce its scale |

**Do not touch the membership functions first.** In this project every real problem was a gain,
a clamp or a missing limit — never the MF shapes.

---

## 9. The traps — three bugs, three symptoms

These cost an evening each. They are the most valuable part of the book.

### Bug 1 — the whole model died

| | |
|---|---|
| Symptom | with fuzzy enabled, manual mode and the state machine stopped working |
| Thought | "memory problem" |
| **Actually** | the FIS was generated in **double** with **101** output samples. A dsPIC has a **single**-precision FPU; `double` is emulated, the 10 ms task overran and starved everything sharing it |
| Fix | `DataType = single`, `OutputSampleNumber = 21` |

### Bug 2 — the fuzzy went blind

| | |
|---|---|
| Symptom | duty stuck, speed ran away, the accumulator frozen |
| Thought | "integral wind-up" |
| **Actually** | an error of −18 rpm against a ±5 universe gives **all memberships zero → no rule fires → output 0**. MATLAB's `evalfis` **clips** the input; the generated block **does not** |
| Fix | `Saturation` blocks on both inputs |

> **This is the single most important lesson in the book:** if no rule fires, the controller is
> not "gentle" — it is **dead**. Always clamp the inputs to the universe.

### Bug 3 — it worked, but sang

| | |
|---|---|
| Symptom | stable average, ±5…13 rpm limit cycle |
| Thought | "bad rules" |
| **Actually** | loop gain: Δu of ±0.042 per 10 ms = 4.2 duty/s against a filtered, delayed speed signal |
| Fix | ×0.1, then ×0.05 on Δu |

### And the one that is not a bug

A fuzzy controller has a **deadband near zero**: when `e` is small, `μ(Z) ≈ 1` and Δu ≈ 0, so it
stops pushing. That is why this controller still shows ~0.06 rpm of steady-state error while the
PI shows the same — and why a small integral term is still needed if you want zero.

---

## 10. Cheat sheet

```
1. inputs      e = ref − measured ;  de = Δe/Ts
2. universes   from measured data, then CLAMP the inputs to them
3. MFs         5 triangles, evenly spaced, 50 % overlap
4. rules       5×5 diagonal table, one sentence per cell
5. output      Δu (a change), accumulated → fuzzy PI
6. scale       start small: output gain 0.05, not 1.0
7. limits      accumulator −0.35…0.45, duty 0.1…0.9
8. stop        gate the duty to 0 below 0.5 rpm, and reset the accumulator
```

---

## 11. Where it lives in this project

| Item | File |
|---|---|
| the FIS (text — read the rules) | `matlab/controllers/fuzzy/motor_fuzzy.fis` |
| loads the FIS before building | `matlab/controllers/fuzzy/fuzzy_init.m` |
| rebuilds the FIS and the figures | `matlab/controllers/fuzzy/fuzzy_build_and_plot.m` |
| offline loop simulation | `matlab/controllers/fuzzy/fuzzy_loop_sim.m` |
| the model | `matlab/simulink/ctrl_12Vmotor_Fuzzy.slx` |
| every block explained | `docs/guides/fuzzy/FUZZY_BLOCKS.pdf` |
| designing it in the app | `docs/guides/fuzzy/FUZZY_APP.pdf` |
| measured result vs the PI | `docs/analysis/comparisons/DATA_COMPARISON_PI_vs_FUZZY.pdf` |

**The result, for honesty:** the fuzzy controller matches the PI on accuracy and settles
2–3× faster on the upper steps — but only after the three bugs above. It needs 25 rules and
three fixes to do what the PI does with four numbers. Use it when your plant is easier to
describe in words than in a formula; otherwise, ship the PI.
