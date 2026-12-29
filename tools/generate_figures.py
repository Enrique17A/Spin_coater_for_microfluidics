#!/usr/bin/env python3
"""
generate_figures.py — builds the figures in docs/img from the CSV files in data/.

Usage (from the repository root):
    pip install numpy matplotlib
    python tools/generate_figures.py
"""
import csv
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, FancyArrowPatch, FancyBboxPatch

ROOT = Path(__file__).resolve().parent.parent
DATA, IMG = ROOT / "data", ROOT / "docs" / "img"

INK, GRAY, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
BAND = (2950, 3150)          # rpm: unstable zone with the current chuck

plt.rcParams.update({
    "font.family": "sans-serif", "font.sans-serif": ["Liberation Sans", "Arial", "DejaVu Sans"],
    "font.size": 10, "text.color": INK, "axes.labelcolor": GRAY, "axes.edgecolor": AXIS,
    "xtick.color": GRAY, "ytick.color": GRAY, "axes.grid": True, "grid.color": GRID,
    "grid.linewidth": 0.8, "axes.axisbelow": True, "axes.spines.top": False, "axes.spines.right": False,
    "axes.titlesize": 11.5, "axes.titleweight": "bold", "axes.titlelocation": "left",
    "figure.facecolor": "white", "savefig.facecolor": "white", "savefig.dpi": 200, "legend.frameon": False,
})


def load(path):
    with open(path, newline="") as f:
        rows = list(csv.reader(f))
    head = rows[0]
    a = np.array([[float(x) for x in r] for r in rows[1:] if len(r) == len(head)])
    return {k: a[:, i] for i, k in enumerate(head)}


def save(fig, name):
    fig.savefig(IMG / name, bbox_inches="tight", pad_inches=0.12)
    plt.close(fig)


# ------------------------------------------------------------------ static curve
def levels(d):
    """Mean of the second half of each throttle level; splits the way up and the way down."""
    res = []
    for s in np.unique(d["seg"]):
        i = np.where(d["seg"] == s)[0]
        if len(i) < 20 or d["thr"][i[0]] == 0:
            continue
        i = i[round(len(i) / 2) - 1:]
        res.append((d["thr"][i[0]], d["rpm"][i].mean()))
    res = np.array(res)
    m = res[:, 0].argmax()
    return res[: m + 1], res[m:], res


def fig_static():
    up, down, full = levels(load(DATA / "identification/static_02_nvpwm.csv"))
    bare, _, _ = levels(load(DATA / "identification/static_03_test_h.csv"))
    z = (full[:, 0] >= 80) & (full[:, 0] <= 460)
    p = np.polyfit(full[z, 0], full[z, 1], 1)
    fig, ax = plt.subplots(figsize=(7.6, 4.3))
    ax.axhspan(*BAND, color="#f1f1f1", zorder=0)
    ax.text(1090, np.mean(BAND), "band to avoid", color=GRAY, fontsize=8.5, va="center", ha="right")
    ax.plot(bare[:, 0], bare[:, 1], color=AQUA, lw=2, marker="^", ms=5, label="without chuck (up)")
    ax.plot(up[:, 0], up[:, 1], color=BLUE, lw=2, marker="o", ms=5, label="with chuck, up")
    ax.plot(down[:, 0], down[:, 1], color=ORANGE, lw=2, marker="s", ms=4.5, label="with chuck, down")
    ax.set(xlabel="DShot throttle", ylabel="speed [rpm]", xlim=(0, 1110), ylim=(0, 5000),
           title="Static curve: throttle → speed")
    ax.legend(loc="upper left")
    ax.text(330, 700, f"Linear zone with chuck (80–460):\nrpm ≈ {p[0]:.2f}·throttle − {abs(p[1]):.1f}", fontsize=9, color=GRAY)
    save(fig, "static_curve.png")
    print(f"line: {p[0]:.3f}*thr {p[1]:+.1f}")


# ------------------------------------------------------------------ runs of the final firmware
def load_runs():
    out = []
    for f in (DATA / "runs").glob("run_*_a_*.csv"):
        rpm, acc = map(int, re.match(r"run_(\d+)_a_(\d+)", f.name).groups())
        out.append((rpm, acc, load(f)))
    return sorted(out, key=lambda r: (r[0], r[1]))


def table(cs):
    print("| Setpoint | Ramp | Peak after the ramp | Time to ±2 % | Mean ± std. dev. |\n|---|---|---|---|---|")
    for rpm, acc, d in cs:
        t = d["t_us"] / 1e6
        h = np.where((d["target"] == rpm) & (np.abs(d["ref"] - rpm) < 0.01) & (d["mode"] == 2))[0]
        y = d["rpm"][h]
        bad = np.where(np.abs(y - rpm) > 0.02 * rpm)[0]
        if len(bad) == 0:
            ts = "0 s"
        elif bad[-1] > len(h) - 100:
            ts = "does not settle"
        else:
            ts = f"{t[h[bad[-1] + 1]] - t[h[0]]:.2f} s"
        r = y[t[h] > t[h[0]] + 3]
        print(f"| {rpm} rpm | {acc} rpm/s | {100 * (y.max() - rpm) / rpm:+.1f} % | {ts} | {r.mean():.1f} ± {r.std():.1f} rpm |")


def fig_runs(cs):
    fig, ax = plt.subplots(figsize=(7.6, 4.6))
    for rpm, acc, d in cs:
        if (rpm, acc) == (500, 1000):       # the 300 rpm/s run is shown instead
            continue
        col = ORANGE if BAND[0] <= rpm <= BAND[1] else BLUE
        on = d["mode"] > 0                  # until the motor is cut (coasting not shown)
        ax.plot(d["t_us"][on] / 1e6, d["rpm"][on], color=col, lw=1.6)
        if col == ORANGE:
            ax.text(20, rpm - 170, f"{rpm} rpm (oscillates)", color=INK, fontsize=8.5, ha="center")
        else:
            ax.text(20, rpm + 45, f"{rpm} rpm", color=INK, fontsize=8.5, ha="center")
    ax.set(xlabel="time since start [s]", ylabel="measured speed [rpm]", xlim=(0, 37), ylim=(0, 3500),
           title="Cycles with the final firmware (30 s per setpoint, until motor cut-off)")
    save(fig, "runs.png")


def fig_stability(cs):
    sel = [c for c in cs if c[0] in (2600, 3000, 3200)]
    fig, axs = plt.subplots(3, 1, figsize=(7.6, 4.8), sharex=True, sharey=True)
    for ax, (rpm, acc, d) in zip(axs, sel):
        t = d["t_us"] / 1e6
        h = np.where((d["target"] == rpm) & (np.abs(d["ref"] - rpm) < 0.01) & (d["mode"] == 2))[0]
        x = t[h] - t[h[0]]
        y = d["rpm"][h] - rpm
        ax.axhline(0, color=AXIS, lw=0.8)
        ax.plot(x, y, color=ORANGE if rpm == 3000 else BLUE, lw=1.4)
        ax.set_title(f"{rpm} rpm   (std. dev. {y[x > 3].std():.1f} rpm)", fontsize=9.5, fontweight="normal")
        ax.set_ylim(-100, 100)
    axs[1].set_ylabel("deviation from setpoint [rpm]")
    axs[2].set_xlabel("time since the end of the ramp [s]")
    axs[2].set_xlim(0, 30)
    fig.suptitle("Stability around the 2950–3150 rpm band", x=0.125, ha="left", fontsize=11.5, fontweight="bold")
    fig.subplots_adjust(hspace=0.42, top=0.86)
    save(fig, "band_stability.png")


# ------------------------------------------------------------------ evolution of the control
def fig_control():
    cases = [("control_01", "PI only"), ("control_02_ff", "PI + static feedforward"),
             ("control_03_ff_wxlr8", "PI + static and acceleration feedforward (final version)")]
    fig, axs = plt.subplots(4, 1, figsize=(7.6, 6.6), sharex=True, gridspec_kw={"height_ratios": [1.3, 1, 1, 1]})
    for i, (f, label) in enumerate(cases):
        d = load(DATA / f"control/{f}.csv")
        t = d["t_us"] / 1e6
        run = d["mode"] == 2
        if i == 2:
            axs[0].plot(t, d["ref"], color=BLUE, lw=1.6)
            axs[0].set_ylabel("rpm")
            axs[0].set_title("Recipe: speed reference", fontsize=9.5, fontweight="normal")
        e = np.where(run, d["ref"] - d["rpm"], np.nan)
        ax = axs[i + 1]
        ax.axhline(0, color=AXIS, lw=0.8)
        ax.plot(t, e, color=BLUE, lw=1.2)
        ax.set_ylim(-250, 250)
        ax.set_title(label, fontsize=9.5, fontweight="normal")
    axs[2].set_ylabel("error = reference − measured [rpm]")
    axs[3].set_xlabel("time [s]")
    axs[3].set_xlim(0, t[run][-1])
    fig.suptitle("Tracking error with the same recipe", x=0.125, ha="left", fontsize=11.5, fontweight="bold")
    fig.subplots_adjust(hspace=0.42, top=0.92)
    save(fig, "control_evolution.png")


# ------------------------------------------------------------------ diagrams
def canvas(w, h, xl, yl):
    fig, ax = plt.subplots(figsize=(w, h))
    ax.set_xlim(0, xl); ax.set_ylim(0, yl); ax.axis("off")
    return fig, ax


def box(ax, x, y, w, h, txt, fc="#f6f6f6", ec=GRAY, fs=9.5):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=1.2", fc=fc, ec=ec, lw=1.2))
    ax.text(x + w / 2, y + h / 2, txt, ha="center", va="center", fontsize=fs, linespacing=1.35)


def arrow(ax, *pts, col=GRAY, ls="-"):
    if len(pts) > 2:
        ax.plot([p[0] for p in pts[:-1]], [p[1] for p in pts[:-1]], color=col, lw=1.4, ls=ls, solid_capstyle="round")
    ax.add_patch(FancyArrowPatch(pts[-2], pts[-1], arrowstyle="-|>", mutation_scale=11, lw=1.4, color=col, ls=ls,
                                 shrinkA=0, shrinkB=0))


def fig_system():
    fig, ax = canvas(8.6, 4.2, 100, 49)
    box(ax, 2, 30, 24, 15, "Interface\nSH1107 OLED 128×128\nKY-040 knob · buzzer")
    box(ax, 38, 30, 24, 15, "ESP32 (ESP-IDF)\nPI + feedforward\n10 ms loop", fc="#e9f2fd", ec=BLUE)
    box(ax, 74, 30, 24, 15, "F45A ESC (AM32)\n11.1 V / 3 A supply")
    box(ax, 74, 4, 24, 15, "BLDC motor\nSunnySky 1250 KV")
    box(ax, 38, 4, 24, 15, "30-slot disc\n+ optical sensor", fc="#fef1ea", ec=ORANGE)
    box(ax, 2, 4, 24, 15, "Chuck + substrate")
    arrow(ax, (26, 39.5), (38, 39.5)); ax.text(32, 41, "program", ha="center", fontsize=8.5, color=GRAY)
    arrow(ax, (38, 35), (26, 35)); ax.text(32, 32, "status", ha="center", fontsize=8.5, color=GRAY)
    arrow(ax, (62, 37.5), (74, 37.5)); ax.text(68, 39, "DShot600", ha="center", fontsize=8.5, color=GRAY)
    arrow(ax, (86, 30), (86, 19)); ax.text(87.5, 24.5, "3 phases", va="center", fontsize=8.5, color=GRAY)
    arrow(ax, (74, 11.5), (62, 11.5)); ax.text(68, 13, "shaft", ha="center", fontsize=8.5, color=GRAY)
    arrow(ax, (38, 11.5), (26, 11.5)); ax.text(32, 13, "shaft", ha="center", fontsize=8.5, color=GRAY)
    arrow(ax, (50, 19), (50, 30), col=ORANGE)
    ax.text(51.5, 24.5, "pulses (MCPWM)", va="center", fontsize=8.5, color=GRAY)
    save(fig, "system_diagram.png")


def fig_loop():
    fig, ax = canvas(9.4, 4.0, 116, 49)
    box(ax, 1, 24, 14, 12, "Program\nrpm, ramp,\ntime", fs=9)
    box(ax, 21, 24, 14, 12, "Ramp\ngenerator", fc="#e9f2fd", ec=BLUE, fs=9)
    box(ax, 50, 24, 14, 12, "PI\nKp = 0.3337\nKi = 1.2119", fc="#e9f2fd", ec=BLUE, fs=9)
    box(ax, 80, 24, 14, 12, "Saturation\n50–720 +\nanti-windup", fc="#e9f2fd", ec=BLUE, fs=9)
    box(ax, 100, 24, 14, 12, "ESC + motor\n+ chuck", fs=9)
    box(ax, 43, 39, 24, 9.5, "Feedforward\ntable(ref) + 0.09·dref/dt", fc="#e9f2fd", ec=BLUE, fs=9)
    box(ax, 60, 3, 32, 10, "Optical encoder, one-revolution\naverage and median of 3", fc="#fef1ea", ec=ORANGE, fs=9)
    for x in (43, 72):
        ax.add_patch(Circle((x, 30), 2.1, fc="white", ec=GRAY, lw=1.2)); ax.text(x, 29.9, "Σ", ha="center", va="center")
    arrow(ax, (15, 30), (21, 30)); arrow(ax, (35, 30), (40.9, 30)); arrow(ax, (45.1, 30), (50, 30))
    arrow(ax, (64, 30), (69.9, 30)); arrow(ax, (74.1, 30), (80, 30)); arrow(ax, (94, 30), (100, 30))
    arrow(ax, (37.5, 30), (37.5, 43.7), (43, 43.7)); arrow(ax, (67, 43.7), (72, 43.7), (72, 32.1))
    arrow(ax, (107, 24), (107, 8), (92, 8), col=ORANGE); arrow(ax, (60, 8), (43, 8), (43, 27.9), col=ORANGE)
    ax.text(36.6, 31.2, "ref", fontsize=8.5, color=GRAY, ha="center", bbox=dict(fc="white", ec="none", pad=0.3))
    ax.text(47.3, 31.2, "e", fontsize=8.5, color=GRAY, ha="center"); ax.text(77, 31.2, "u", fontsize=8.5, color=GRAY, ha="center")
    ax.text(97, 31.2, "thr", fontsize=8.5, color=GRAY, ha="center"); ax.text(40, 26.4, "−", fontsize=11, color=GRAY)
    ax.text(108.2, 16, "rpm", fontsize=8.5, color=GRAY)
    save(fig, "control_loop.png")


def fig_wiring():
    """Signal wiring; the pins are the ones defined in firmware/main."""
    fig, ax = canvas(9.4, 6.2, 116, 76)
    box(ax, 46, 10, 24, 60, "", fc="#e9f2fd", ec=BLUE)
    ax.text(58, 67.4, "ESP32-WROOM-32", ha="center", va="center", fontsize=9.5, fontweight="bold")

    def pin(y, left, gpio, name, x_mod, col=GRAY):
        """One wire between the ESP32 edge and the module edge."""
        x_esp = 46 if left else 70
        ax.plot([x_esp, x_mod], [y, y], color=col, lw=1.4)
        ax.text(x_esp + (1 if left else -1), y, gpio, ha="left" if left else "right", va="center", fontsize=8.5)
        ax.text(x_mod + (-1 if left else 1), y, name, ha="right" if left else "left", va="center", fontsize=8.5)

    def module(x, y, h, title, w=26, **k):
        box(ax, x, y, w, h, "", **k)
        ax.text(x + w / 2, y + h - 2.6, title, ha="center", va="center", fontsize=9.5, fontweight="bold")

    module(2, 50, 20, "Optical sensor (30 slots)", fc="#fef1ea", ec=ORANGE)
    pin(62, True, "3V3", "VCC", 28); pin(57, True, "GPIO 32", "OUT", 28, ORANGE); pin(52.5, True, "GND", "GND", 28)
    # pull-up and filter capacitor, both between the sensor output and 3.3 V
    for x in (30.3, 40.2):
        ax.plot([x, x], [57, 62], color=GRAY, lw=1.2)
        ax.plot([x, x], [57, 62], "o", color=GRAY, ms=3.5)
    ax.add_patch(plt.Rectangle((29.5, 58), 1.6, 3, fc="white", ec=GRAY, lw=1.2, zorder=3))
    ax.add_patch(plt.Rectangle((38.9, 59.1), 2.6, 0.8, fc="white", ec="none", zorder=3))
    for y in (59.1, 59.9):
        ax.plot([38.9, 41.5], [y, y], color=GRAY, lw=1.4, zorder=4)
    ax.text(31.6, 59.5, "4.7 kΩ", fontsize=8, va="center", color=GRAY)
    ax.text(42.0, 59.5, "1 nF", fontsize=8, va="center", color=GRAY)

    module(2, 15, 27, "KY-040 knob")
    for y, g, n in ((35, "GPIO 25", "CLK"), (31, "GPIO 26", "DT"), (27, "GPIO 27", "SW"), (23, "3V3", "+"), (19, "GND", "GND")):
        pin(y, True, g, n, 28)

    module(88, 50, 20, "SH1107 OLED (0x3C)")
    for y, g, n in ((64, "GPIO 21", "SDA"), (60, "GPIO 22", "SCL"), (56, "5V", "VCC"), (52, "GND", "GND")):
        pin(y, False, g, n, 88)
    module(88, 31, 16, "Active buzzer")
    pin(41, False, "GPIO 23", "I/O", 88); pin(37, False, "3V3", "VCC", 88); pin(33, False, "GND", "GND", 88)
    ax.add_patch(plt.Rectangle((76.5, 40.2), 4, 1.6, fc="white", ec=GRAY, lw=1.2, zorder=3))
    ax.text(78.5, 43, "47 Ω", fontsize=8, ha="center", va="center", color=GRAY)
    module(88, 14, 14, "F45A ESC (AM32)")
    pin(21.5, False, "GPIO 18", "signal (DShot600)", 88, BLUE); pin(17, False, "GND", "GND", 88)
    box(ax, 84, 1, 14, 8, "11.1 V supply\n(3 A limit)", fs=8.5); box(ax, 101, 1, 14, 8, "BLDC motor", fs=8.5)
    arrow(ax, (94, 9), (94, 14)); arrow(ax, (108, 14), (108, 9))
    ax.text(109, 11.5, "3 phases", fontsize=8, va="center", color=GRAY)
    box(ax, 50, 0.5, 16, 5.5, "5 V over USB", fs=8.5); arrow(ax, (58, 6), (58, 10))
    save(fig, "wiring.png")


if __name__ == "__main__":
    IMG.mkdir(parents=True, exist_ok=True)
    cs = load_runs()
    fig_system(); fig_loop(); fig_wiring(); fig_static(); fig_runs(cs); fig_stability(cs); fig_control()
    table(cs)
