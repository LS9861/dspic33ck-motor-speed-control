"""Figures for the fuzzy 'dummy book'. All numbers come from the project's motor_fuzzy.fis."""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import FancyArrowPatch, Rectangle

OUT = r"F:\All_AboutProject\DC12V_MotorControl_Microchip_Matlab\docs\guides\fuzzy\book"
os.makedirs(OUT, exist_ok=True)

BLUE, RED, GREEN, ORANGE, PURPLE = "#1f4e79", "#b3122b", "#1e8449", "#d68910", "#6c3483"
GRID = "#e2e2e2"
plt.rcParams.update({"font.size": 10, "axes.edgecolor": "#555555"})


def trimf(x, a, b, c):
    y = np.zeros_like(x, dtype=float)
    if b > a:
        m = (x >= a) & (x <= b)
        y[m] = (x[m] - a) / (b - a)
    if c > b:
        m = (x >= b) & (x <= c)
        y[m] = (c - x[m]) / (c - b)
    if a == b:
        y[x == b] = np.maximum(y[x == b], 1.0)
    if b == c:
        y[x == b] = np.maximum(y[x == b], 1.0)
    return y


def tri_set(peaks):
    """The five triangles the project uses, from a list of five peaks."""
    n = len(peaks)
    out = []
    for i in range(n):
        a = peaks[max(i - 1, 0)]
        b = peaks[i]
        c = peaks[min(i + 1, n - 1)]
        out.append((a, b, c))
    return out


# =====================================================================
# 1. crisp vs fuzzy
# =====================================================================
def fig_crisp():
    t = np.linspace(0, 40, 800)
    fig, ax = plt.subplots(2, 1, figsize=(9, 5), dpi=150, sharex=True)

    ax[0].step([0, 30, 30, 40], [0, 0, 1, 1], color=RED, lw=2)
    ax[0].set_title("Classic (crisp) logic:  'hot = above 30 °C'", fontsize=11, fontweight="bold")
    ax[0].set_ylabel("membership")
    ax[0].set_ylim(-0.05, 1.15)
    ax[0].annotate("29.9 °C → NOT hot", (25, 0.08), fontsize=9, color="#444")
    ax[0].annotate("30.1 °C → hot", (31, 0.85), fontsize=9, color="#444")

    ax[1].plot(t, np.clip((t - 20) / 15, 0, 1), color=GREEN, lw=2)
    ax[1].set_title("Fuzzy logic:  'hot' grows gradually", fontsize=11, fontweight="bold")
    ax[1].set_xlabel("temperature [°C]")
    ax[1].set_ylabel("membership")
    ax[1].set_ylim(-0.05, 1.15)
    ax[1].annotate("25 °C → 0.33 hot", (25, 0.36), fontsize=9, color="#444")
    for a in ax:
        a.grid(True, color=GRID)
    fig.suptitle("Why fuzzy: a number can be 'a bit of both'", fontsize=13, fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(os.path.join(OUT, "01_crisp_vs_fuzzy.png"), facecolor="white")
    plt.close(fig)


# =====================================================================
# 2. membership function shapes
# =====================================================================
def fig_shapes():
    x = np.linspace(-1, 1, 500)
    tri = trimf(x, -0.6, 0, 0.6)
    trap = np.clip(np.minimum((x + 0.8) / 0.3, (0.8 - x) / 0.3), 0, 1)
    gauss = np.exp(-(x / 0.3) ** 2)

    fig, ax = plt.subplots(1, 3, figsize=(12, 3.4), dpi=150, sharey=True)
    for a, y, name, col, note in [
        (ax[0], tri, "triangular (trimf)", BLUE, "cheap, 3 numbers"),
        (ax[1], trap, "trapezoidal (trapmf)", ORANGE, "flat top, 4 numbers"),
        (ax[2], gauss, "gaussian (gaussmf)", PURPLE, "smooth, exp() cost"),
    ]:
        a.plot(x, y, color=col, lw=2.4)
        a.fill_between(x, y, color=col, alpha=0.12)
        a.set_title(name, fontsize=11, fontweight="bold")
        a.set_xlabel("input")
        a.grid(True, color=GRID)
        a.text(0.5, -0.30, note, ha="center", fontsize=9, color="#555",
               transform=a.transAxes)
    ax[0].set_ylabel("membership")
    fig.suptitle("The three shapes you will ever need (the project uses triangles)",
                 fontsize=13, fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.9])
    fig.savefig(os.path.join(OUT, "02_mf_shapes.png"), facecolor="white")
    plt.close(fig)


# =====================================================================
# 3. the three universes of the project
# =====================================================================
def fig_universes():
    fig, ax = plt.subplots(3, 1, figsize=(10, 9), dpi=150)

    sets = [
        (ax[0], "e — speed error [rpm]", -5, 5, tri_set([-5, -2.5, 0, 2.5, 5])),
        (ax[1], "de — error change [rpm/s]", -20, 20, tri_set([-20, -10, 0, 10, 20])),
        (ax[2], "Δu — duty change [duty]", -0.05, 0.05, tri_set([-0.05, -0.025, 0, 0.025, 0.05])),
    ]
    cols = [RED, ORANGE, GREEN, BLUE, PURPLE]
    for a, title, lo, hi, tris in sets:
        x = np.linspace(lo, hi, 1200)
        for i, (a_, b_, c_) in enumerate(tris):
            y = trimf(x, a_, b_, c_)
            a.plot(x, y, color=cols[i], lw=2, label=["NB", "NS", "Z", "PS", "PB"][i])
        a.set_title(title, fontsize=11, fontweight="bold")
        a.set_ylim(-0.05, 1.12)
        a.set_ylabel("membership")
        a.grid(True, color=GRID)
        a.legend(ncol=5, fontsize=8, loc="upper center")
        a.set_xlim(lo, hi)
    ax[2].set_xlabel("input / output value")
    fig.suptitle("The project's five membership functions per variable\n"
                 "every triangle overlaps its neighbour by exactly half",
                 fontsize=13, fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.93])
    fig.savefig(os.path.join(OUT, "03_universes.png"), facecolor="white")
    plt.close(fig)


# =====================================================================
# 4. fuzzification of one value
# =====================================================================
def fig_fuzzify():
    x = np.linspace(-5, 5, 1200)
    tris = tri_set([-5, -2.5, 0, 2.5, 5])
    cols = [RED, ORANGE, GREEN, BLUE, PURPLE]
    names = ["NB", "NS", "Z", "PS", "PB"]
    e = 1.2
    fig, ax = plt.subplots(figsize=(9, 4.2), dpi=150)
    for i, (a_, b_, c_) in enumerate(tris):
        ax.plot(x, trimf(x, a_, b_, c_), color=cols[i], lw=2, label=names[i])
    ax.axvline(e, color="k", ls="--", lw=1.2)
    mu_z = 1 - e / 2.5
    mu_ps = e / 2.5
    ax.plot([e], [mu_z], "o", color=GREEN, ms=9, zorder=5)
    ax.plot([e], [mu_ps], "o", color=BLUE, ms=9, zorder=5)
    ax.annotate("e = 1.2 rpm", (e, 1.04), ha="center", fontsize=10, fontweight="bold")
    ax.annotate("μ(Z) = 0.52", (e - 0.1, mu_z + 0.06), ha="right", color=GREEN,
                fontsize=10, fontweight="bold")
    ax.annotate("μ(PS) = 0.48", (e + 0.15, mu_ps + 0.06), color=BLUE,
                fontsize=10, fontweight="bold")
    ax.set_xlabel("e [rpm]")
    ax.set_ylabel("membership")
    ax.set_ylim(-0.05, 1.18)
    ax.grid(True, color=GRID)
    ax.legend(ncol=5, fontsize=8, loc="upper left")
    ax.set_title("Step 1 — fuzzification: one number becomes two 'truths'",
                 fontsize=12, fontweight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "04_fuzzify.png"), facecolor="white")
    plt.close(fig)
    return mu_z, mu_ps


# =====================================================================
# 5. the rule table
# =====================================================================
def fig_rules():
    names = ["NB", "NS", "Z", "PS", "PB"]
    table = [
        ["NB", "NB", "NB", "NS", "Z"],
        ["NB", "NB", "NS", "Z", "PS"],
        ["NB", "NS", "Z", "PS", "PB"],
        ["NS", "Z", "PS", "PB", "PB"],
        ["Z", "PS", "PB", "PB", "PB"],
    ]
    idx = {n: i for i, n in enumerate(names)}
    cols = np.zeros((5, 5))
    for r in range(5):
        for c in range(5):
            cols[r, c] = idx[table[r][c]]

    fig, ax = plt.subplots(figsize=(7, 6), dpi=150)
    im = ax.imshow(cols, cmap="RdYlGn", vmin=0, vmax=4)
    ax.set_xticks(range(5)); ax.set_xticklabels(names)
    ax.set_yticks(range(5)); ax.set_yticklabels(names)
    ax.set_xlabel("de  (error change)", fontsize=11)
    ax.set_ylabel("e  (error)", fontsize=11)
    for r in range(5):
        for c in range(5):
            ax.text(c, r, table[r][c], ha="center", va="center",
                    fontsize=13, fontweight="bold", color="#111")
    ax.set_title("Step 3 — the 25 rules\n"
                 "row = error, column = error change, cell = change of duty",
                 fontsize=12, fontweight="bold")
    ax.add_patch(Rectangle((-0.5, -0.5), 5, 5, fill=False, ec="#333", lw=1.5))
    fig.colorbar(im, ax=ax, ticks=[0, 1, 2, 3, 4], shrink=0.8,
                 label="NB   NS    Z    PS   PB")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "05_rules.png"), facecolor="white")
    plt.close(fig)


# =====================================================================
# 6. inference + defuzzification, worked example
# =====================================================================
def fig_infer():
    du = np.linspace(-0.05, 0.05, 2000)
    tris = tri_set([-0.05, -0.025, 0, 0.025, 0.05])
    names = ["NB", "NS", "Z", "PS", "PB"]
    cols = [RED, ORANGE, GREEN, BLUE, PURPLE]

    e, de = 1.2, 3.0
    mu_e = {"Z": 1 - e / 2.5, "PS": e / 2.5}
    mu_de = {"Z": 1 - de / 10, "PS": de / 10}

    rules = [
        (("Z", "Z"), "Z"), (("Z", "PS"), "PS"),
        (("PS", "Z"), "PS"), (("PS", "PS"), "PB"),
    ]
    fired = {}
    for (a, b), out in rules:
        strength = min(mu_e[a], mu_de[b])
        fired[out] = max(fired.get(out, 0.0), strength)

    agg = np.zeros_like(du)
    clipped = {}
    for out, s in fired.items():
        i = names.index(out)
        a_, b_, c_ = tris[i]
        mf = trimf(du, a_, b_, c_)
        cl = np.minimum(mf, s)
        clipped[out] = (cl, s)
        agg = np.maximum(agg, cl)
    centroid = float(np.sum(du * agg) / np.sum(agg))

    fig, ax = plt.subplots(3, 1, figsize=(9, 9), dpi=150)
    for i, (a_, b_, c_) in enumerate(tris):
        ax[0].plot(du, trimf(du, a_, b_, c_), color=cols[i], lw=2, label=names[i])
    ax[0].set_title("The five output sets (Δu)", fontsize=11, fontweight="bold")
    ax[0].legend(ncol=5, fontsize=8)
    ax[0].set_xlabel("Δu [duty]")

    for i, (a_, b_, c_) in enumerate(tris):
        ax[1].plot(du, trimf(du, a_, b_, c_), color=cols[i], lw=1, alpha=0.35)
    for out, (cl, s) in clipped.items():
        i = names.index(out)
        ax[1].fill_between(du, cl, color=cols[i], alpha=0.45)
        ax[1].plot(du, cl, color=cols[i], lw=2)
        ax[1].text(tris[i][1], s + 0.05, "fired %.2f" % s, ha="center", fontsize=8,
                   color=cols[i], fontweight="bold")
    ax[1].set_title("Cut each output set at the strength of its rule (min), then take the union (max)",
                    fontsize=11, fontweight="bold")
    ax[1].set_xlabel("Δu [duty]")
    ax[1].set_ylim(-0.05, 1.25)

    ax[2].fill_between(du, agg, color="#888888", alpha=0.6)
    ax[2].axvline(centroid, color=RED, lw=2)
    ax[2].annotate("centroid → Δu = %+.5f" % centroid, (centroid, 0.75),
                   xytext=(centroid + 0.012, 0.85), fontsize=10, color=RED,
                   fontweight="bold",
                   arrowprops=dict(arrowstyle="->", color=RED))
    ax[2].set_title("Step 4 — defuzzification: the centre of mass is the number you send",
                    fontsize=11, fontweight="bold")
    ax[2].set_xlabel("Δu [duty]")
    ax[2].set_ylim(-0.05, 1.1)

    for a in ax:
        a.grid(True, color=GRID)
        a.set_ylabel("membership")
    fig.suptitle("A worked inference: e = 1.2 rpm, de = 3 rpm/s", fontsize=13, fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(os.path.join(OUT, "06_inference.png"), facecolor="white")
    plt.close(fig)
    return centroid, fired


# =====================================================================
# 7. why the universe is what it is
# =====================================================================
def fig_universe_choice():
    import csv
    import glob
    DATA = r"F:\All_AboutProject\DC12V_MotorControl_Microchip_Matlab\python\data"
    err = []
    for folder in ("v1.2_modelff", "fuzzy_v1.0"):
        for f in glob.glob(os.path.join(DATA, folder, "rec_*.csv")):
            with open(f, newline="", encoding="utf-8") as fh:
                rows = list(csv.DictReader(fh))
            if not rows:
                continue
            keys = {k.strip(): k for k in rows[0]}
            tgt = max(float(r[keys["target"]]) for r in rows)
            if tgt >= 50:
                continue
            e = np.array([float(r[keys["n_ref"]]) - float(r[keys["n_shaft_f"]])
                          for r in rows])
            err.append(e)
    err = np.concatenate(err) if err else np.zeros(1)

    fig, ax = plt.subplots(1, 2, figsize=(12, 3.8), dpi=150)
    ax[0].hist(err, bins=120, color=BLUE, alpha=0.8)
    ax[0].axvspan(-5, 5, color=GREEN, alpha=0.15, label="chosen universe  ±5 rpm")
    ax[0].set_yscale("log")
    ax[0].set_xlabel("speed error [rpm]")
    ax[0].set_ylabel("samples (log)")
    ax[0].set_title("Measured error: most of it is inside ±5 rpm", fontsize=10, fontweight="bold")
    ax[0].legend(fontsize=8)
    ax[0].grid(True, color=GRID)

    de = np.diff(err)
    ax[1].hist(de * 100, bins=120, color=ORANGE, alpha=0.8)
    ax[1].axvspan(-20, 20, color=GREEN, alpha=0.15, label="chosen universe  ±20 rpm/s")
    ax[1].set_yscale("log")
    ax[1].set_xlabel("error change [rpm/s]")
    ax[1].set_title("Error rate: the tail is why the clamp is needed", fontsize=10, fontweight="bold")
    ax[1].legend(fontsize=8)
    ax[1].grid(True, color=GRID)

    fig.suptitle("Step 1 of the design — the universe comes from measured data, not from taste",
                 fontsize=12, fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.9])
    fig.savefig(os.path.join(OUT, "07_universe_choice.png"), facecolor="white")
    plt.close(fig)
    return err


if __name__ == "__main__":
    fig_crisp()
    fig_shapes()
    fig_universes()
    mz, mps = fig_fuzzify()
    fig_rules()
    cen, fired = fig_infer()
    err = fig_universe_choice()
    print("fuzzify: mu(Z)=%.3f mu(PS)=%.3f" % (mz, mps))
    print("centroid = %+.5f  fired=%s" % (cen, fired))
    print("error stats: p1=%.2f p99=%.2f max|e|=%.2f" % (
        np.percentile(err, 1), np.percentile(err, 99), np.max(np.abs(err))))
    print("figures written to", OUT)
