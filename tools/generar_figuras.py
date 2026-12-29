#!/usr/bin/env python3
"""
generar_figuras.py — genera las figuras de docs/img a partir de los CSV de data/.

Uso (desde la raíz del repositorio):
    pip install numpy matplotlib
    python tools/generar_figuras.py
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

TINTA, GRIS, REJILLA, EJE = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
AZUL, NARANJA, AQUA = "#257de0", "#f47230", "#00b894"
BANDA = (2950, 3150)          # rpm: zona inestable con el chuck actual

plt.rcParams.update({
    "font.family": "sans-serif", "font.sans-serif": ["Liberation Sans", "Arial", "DejaVu Sans"],
    "font.size": 10, "text.color": TINTA, "axes.labelcolor": GRIS, "axes.edgecolor": EJE,
    "xtick.color": GRIS, "ytick.color": GRIS, "axes.grid": True, "grid.color": REJILLA,
    "grid.linewidth": 0.8, "axes.axisbelow": True, "axes.spines.top": False, "axes.spines.right": False,
    "axes.titlesize": 11.5, "axes.titleweight": "bold", "axes.titlelocation": "left",
    "figure.facecolor": "white", "savefig.facecolor": "white", "savefig.dpi": 200, "legend.frameon": False,
})


def cargar(ruta):
    with open(ruta, newline="") as f:
        filas = list(csv.reader(f))
    cab = filas[0]
    a = np.array([[float(x) for x in r] for r in filas[1:] if len(r) == len(cab)])
    return {k: a[:, i] for i, k in enumerate(cab)}


def guardar(fig, nombre):
    fig.savefig(IMG / nombre, bbox_inches="tight", pad_inches=0.12)
    plt.close(fig)


# ------------------------------------------------------------------ curva estática
def niveles(d):
    """Media de la segunda mitad de cada nivel de throttle; separa subida y bajada."""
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


def fig_estatica():
    sub, baj, todo = niveles(cargar(DATA / "identificacion/static_02_nvpwm.csv"))
    sin, _, _ = niveles(cargar(DATA / "identificacion/static_03_test_h.csv"))
    z = (todo[:, 0] >= 80) & (todo[:, 0] <= 460)
    p = np.polyfit(todo[z, 0], todo[z, 1], 1)
    fig, ax = plt.subplots(figsize=(7.6, 4.3))
    ax.axhspan(*BANDA, color="#f1f1f1", zorder=0)
    ax.text(1090, np.mean(BANDA), "banda a evitar", color=GRIS, fontsize=8.5, va="center", ha="right")
    ax.plot(sin[:, 0], sin[:, 1], color=AQUA, lw=2, marker="^", ms=5, label="sin chuck (subida)")
    ax.plot(sub[:, 0], sub[:, 1], color=AZUL, lw=2, marker="o", ms=5, label="con chuck, subida")
    ax.plot(baj[:, 0], baj[:, 1], color=NARANJA, lw=2, marker="s", ms=4.5, label="con chuck, bajada")
    ax.set(xlabel="throttle DShot", ylabel="velocidad [rpm]", xlim=(0, 1110), ylim=(0, 5000),
           title="Curva estática throttle → velocidad")
    ax.legend(loc="upper left")
    ax.text(330, 700, f"Zona lineal con chuck (80–460):\nrpm ≈ {p[0]:.2f}·throttle − {abs(p[1]):.1f}", fontsize=9, color=GRIS)
    guardar(fig, "curva_estatica.png")
    print(f"recta: {p[0]:.3f}*thr {p[1]:+.1f}")


# ------------------------------------------------------------------ corridas del firmware final
def corridas():
    out = []
    for f in (DATA / "corridas").glob("run_*_a_*.csv"):
        rpm, acc = map(int, re.match(r"run_(\d+)_a_(\d+)", f.name).groups())
        out.append((rpm, acc, cargar(f)))
    return sorted(out, key=lambda r: (r[0], r[1]))


def tabla(cs):
    print("| Consigna | Rampa | Pico tras la rampa | Tiempo a ±2 % | Media ± desv. est. |\n|---|---|---|---|---|")
    for rpm, acc, d in cs:
        t = d["t_us"] / 1e6
        h = np.where((d["target"] == rpm) & (np.abs(d["ref"] - rpm) < 0.01) & (d["mode"] == 2))[0]
        y = d["rpm"][h]
        mal = np.where(np.abs(y - rpm) > 0.02 * rpm)[0]
        if len(mal) == 0:
            ts = "0 s"
        elif mal[-1] > len(h) - 100:
            ts = "no se estabiliza"
        else:
            ts = f"{t[h[mal[-1] + 1]] - t[h[0]]:.2f} s"
        r = y[t[h] > t[h[0]] + 3]
        print(f"| {rpm} rpm | {acc} rpm/s | {100 * (y.max() - rpm) / rpm:+.1f} % | {ts} | {r.mean():.1f} ± {r.std():.1f} rpm |")


def fig_corridas(cs):
    fig, ax = plt.subplots(figsize=(7.6, 4.6))
    for rpm, acc, d in cs:
        if (rpm, acc) == (500, 1000):       # se muestra la de 300 rpm/s, sin sobreimpulso
            continue
        col = NARANJA if BANDA[0] <= rpm <= BANDA[1] else AZUL
        on = d["mode"] > 0                  # hasta el corte del motor (sin la parada por inercia)
        ax.plot(d["t_us"][on] / 1e6, d["rpm"][on], color=col, lw=1.6)
        if col == NARANJA:
            ax.text(20, rpm - 170, f"{rpm} rpm (oscila)", color=TINTA, fontsize=8.5, ha="center")
        else:
            ax.text(20, rpm + 45, f"{rpm} rpm", color=TINTA, fontsize=8.5, ha="center")
    ax.set(xlabel="tiempo desde INICIAR [s]", ylabel="velocidad medida [rpm]", xlim=(0, 37), ylim=(0, 3500),
           title="Ciclos con el firmware final (30 s por consigna, hasta el corte del motor)")
    guardar(fig, "corridas.png")


def fig_regimen(cs):
    sel = [c for c in cs if c[0] in (2600, 3000, 3200)]
    fig, axs = plt.subplots(3, 1, figsize=(7.6, 4.8), sharex=True, sharey=True)
    for ax, (rpm, acc, d) in zip(axs, sel):
        t = d["t_us"] / 1e6
        h = np.where((d["target"] == rpm) & (np.abs(d["ref"] - rpm) < 0.01) & (d["mode"] == 2))[0]
        x = t[h] - t[h[0]]
        y = d["rpm"][h] - rpm
        ax.axhline(0, color=EJE, lw=0.8)
        ax.plot(x, y, color=NARANJA if rpm == 3000 else AZUL, lw=1.4)
        ax.set_title(f"{rpm} rpm   (desv. est. {y[x > 3].std():.1f} rpm)", fontsize=9.5, fontweight="normal")
        ax.set_ylim(-100, 100)
    axs[1].set_ylabel("desviación de la consigna [rpm]")
    axs[2].set_xlabel("tiempo desde el fin de la rampa [s]")
    axs[2].set_xlim(0, 30)
    fig.suptitle("Estabilidad cerca de la banda 2950–3150 rpm", x=0.125, ha="left", fontsize=11.5, fontweight="bold")
    fig.subplots_adjust(hspace=0.42, top=0.86)
    guardar(fig, "estabilidad_banda.png")


# ------------------------------------------------------------------ evolución del control
def fig_control():
    casos = [("control_01", "Solo PI"), ("control_02_ff", "PI + feedforward estático"),
             ("control_03_ff_wxlr8", "PI + feedforward estático y de aceleración (versión final)")]
    fig, axs = plt.subplots(4, 1, figsize=(7.6, 6.6), sharex=True, gridspec_kw={"height_ratios": [1.3, 1, 1, 1]})
    for i, (f, nom) in enumerate(casos):
        d = cargar(DATA / f"control/{f}.csv")
        t = d["t_us"] / 1e6
        run = d["mode"] == 2
        if i == 2:
            axs[0].plot(t, d["ref"], color=AZUL, lw=1.6)
            axs[0].set_ylabel("rpm")
            axs[0].set_title("Receta: referencia de velocidad", fontsize=9.5, fontweight="normal")
        e = np.where(run, d["ref"] - d["rpm"], np.nan)
        ax = axs[i + 1]
        ax.axhline(0, color=EJE, lw=0.8)
        ax.plot(t, e, color=AZUL, lw=1.2)
        ax.set_ylim(-250, 250)
        ax.set_title(nom, fontsize=9.5, fontweight="normal")
    axs[2].set_ylabel("error = referencia − medida [rpm]")
    axs[3].set_xlabel("tiempo [s]")
    axs[3].set_xlim(0, t[run][-1])
    fig.suptitle("Error de seguimiento con la misma receta", x=0.125, ha="left", fontsize=11.5, fontweight="bold")
    fig.subplots_adjust(hspace=0.42, top=0.92)
    guardar(fig, "evolucion_control.png")


# ------------------------------------------------------------------ diagramas
def lienzo(w, h, xl, yl):
    fig, ax = plt.subplots(figsize=(w, h))
    ax.set_xlim(0, xl); ax.set_ylim(0, yl); ax.axis("off")
    return fig, ax


def caja(ax, x, y, w, h, txt, fc="#f6f6f6", ec=GRIS, fs=9.5):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=1.2", fc=fc, ec=ec, lw=1.2))
    ax.text(x + w / 2, y + h / 2, txt, ha="center", va="center", fontsize=fs, linespacing=1.35)


def flecha(ax, *pts, col=GRIS, ls="-"):
    if len(pts) > 2:
        ax.plot([p[0] for p in pts[:-1]], [p[1] for p in pts[:-1]], color=col, lw=1.4, ls=ls, solid_capstyle="round")
    ax.add_patch(FancyArrowPatch(pts[-2], pts[-1], arrowstyle="-|>", mutation_scale=11, lw=1.4, color=col, ls=ls,
                                 shrinkA=0, shrinkB=0))


def fig_sistema():
    fig, ax = lienzo(8.6, 4.2, 100, 49)
    caja(ax, 2, 30, 24, 15, "Interfaz\nOLED SH1107 128×128\nperilla KY-040 · buzzer")
    caja(ax, 38, 30, 24, 15, "ESP32 (ESP-IDF)\nPI + feedforward\nlazo de 10 ms", fc="#e9f2fd", ec=AZUL)
    caja(ax, 74, 30, 24, 15, "ESC F45A (AM32)\nfuente 11.1 V / 3 A")
    caja(ax, 74, 4, 24, 15, "Motor BLDC\nSunnySky 1250 KV")
    caja(ax, 38, 4, 24, 15, "Disco de 30 ranuras\n+ sensor óptico", fc="#fef1ea", ec=NARANJA)
    caja(ax, 2, 4, 24, 15, "Chuck + sustrato")
    flecha(ax, (26, 39.5), (38, 39.5)); ax.text(32, 41, "programa", ha="center", fontsize=8.5, color=GRIS)
    flecha(ax, (38, 35), (26, 35)); ax.text(32, 32, "estado", ha="center", fontsize=8.5, color=GRIS)
    flecha(ax, (62, 37.5), (74, 37.5)); ax.text(68, 39, "DShot600", ha="center", fontsize=8.5, color=GRIS)
    flecha(ax, (86, 30), (86, 19)); ax.text(87.5, 24.5, "3 fases", va="center", fontsize=8.5, color=GRIS)
    flecha(ax, (74, 11.5), (62, 11.5)); ax.text(68, 13, "eje", ha="center", fontsize=8.5, color=GRIS)
    flecha(ax, (38, 11.5), (26, 11.5)); ax.text(32, 13, "eje", ha="center", fontsize=8.5, color=GRIS)
    flecha(ax, (50, 19), (50, 30), col=NARANJA)
    ax.text(51.5, 24.5, "pulsos (MCPWM)", va="center", fontsize=8.5, color=GRIS)
    guardar(fig, "diagrama_sistema.png")


def fig_lazo():
    fig, ax = lienzo(9.4, 4.0, 116, 49)
    caja(ax, 1, 24, 14, 12, "Programa\nrpm, rampa,\ntiempo", fs=9)
    caja(ax, 21, 24, 14, 12, "Generador\nde rampa", fc="#e9f2fd", ec=AZUL, fs=9)
    caja(ax, 50, 24, 14, 12, "PI\nKp = 0.3337\nKi = 1.2119", fc="#e9f2fd", ec=AZUL, fs=9)
    caja(ax, 80, 24, 14, 12, "Saturación\n50–720 +\nanti-windup", fc="#e9f2fd", ec=AZUL, fs=9)
    caja(ax, 100, 24, 14, 12, "ESC + motor\n+ chuck", fs=9)
    caja(ax, 43, 39, 24, 9.5, "Feedforward\ntabla(ref) + 0.09·dref/dt", fc="#e9f2fd", ec=AZUL, fs=9)
    caja(ax, 60, 3, 32, 10, "Encoder óptico, promedio de una\nvuelta y mediana de 3", fc="#fef1ea", ec=NARANJA, fs=9)
    for x in (43, 72):
        ax.add_patch(Circle((x, 30), 2.1, fc="white", ec=GRIS, lw=1.2)); ax.text(x, 29.9, "Σ", ha="center", va="center")
    flecha(ax, (15, 30), (21, 30)); flecha(ax, (35, 30), (40.9, 30)); flecha(ax, (45.1, 30), (50, 30))
    flecha(ax, (64, 30), (69.9, 30)); flecha(ax, (74.1, 30), (80, 30)); flecha(ax, (94, 30), (100, 30))
    flecha(ax, (37.5, 30), (37.5, 43.7), (43, 43.7)); flecha(ax, (67, 43.7), (72, 43.7), (72, 32.1))
    flecha(ax, (107, 24), (107, 8), (92, 8), col=NARANJA); flecha(ax, (60, 8), (43, 8), (43, 27.9), col=NARANJA)
    ax.text(36.6, 31.2, "ref", fontsize=8.5, color=GRIS, ha="center", bbox=dict(fc="white", ec="none", pad=0.3))
    ax.text(47.3, 31.2, "e", fontsize=8.5, color=GRIS, ha="center"); ax.text(77, 31.2, "u", fontsize=8.5, color=GRIS, ha="center")
    ax.text(97, 31.2, "thr", fontsize=8.5, color=GRIS, ha="center"); ax.text(40, 26.4, "−", fontsize=11, color=GRIS)
    ax.text(108.2, 16, "rpm", fontsize=8.5, color=GRIS)
    guardar(fig, "lazo_control.png")


if __name__ == "__main__":
    IMG.mkdir(parents=True, exist_ok=True)
    cs = corridas()
    fig_sistema(); fig_lazo(); fig_estatica(); fig_corridas(cs); fig_regimen(cs); fig_control()
    tabla(cs)
