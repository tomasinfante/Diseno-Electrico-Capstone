"""Gráficos 6 y 7: filtro α-β de la velocidad del eje a 20 ms y a 5 ms."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from sim_ab import *

AZUL, NARANJA, AQUA, GRIS, OSCURO, TXT, TXT2 = "#257de0", "#f47230", "#00b894", "#9c9c9c", "#444444", "#191919", "#666666"
plt.rcParams.update({"font.size": 11, "axes.edgecolor": "#cccccc", "axes.labelcolor": TXT2, "xtick.color": TXT2,
                     "ytick.color": TXT2, "axes.grid": True, "grid.color": "#ececec", "axes.spines.top": False,
                     "axes.spines.right": False, "legend.frameon": False, "lines.linewidth": 2})
SAL = sys.argv[1] if len(sys.argv) > 1 else "."
F20 = (lambda: AlfaBeta(.02, .4, .08), .02)
F5 = (lambda: AlfaBeta(.005, .1, .01), .005)
FV = (lambda: AlfaBeta(.005, .4, .08), .005)
FD = (lambda: Derivada(.005), .005)


def titulo(ax, t, sub):
    ax.set_title(t, loc="left", fontsize=13, color=TXT, fontweight="bold", pad=22)
    ax.text(0, 1.02, sub, transform=ax.transAxes, fontsize=10, color=TXT2)


# ---------- 6: en el tiempo ----------
fig, axs = plt.subplots(3, 1, figsize=(11, 10.5))
w10 = lambda t: math.radians(10)
ax = axs[0]
o = correr(*FD, w10, 2.)
m = (o[:, 0] > 1) & (o[:, 0] < 1.5)
ax.step(o[m, 0], np.degrees(o[m, 2]), where="post", color=GRIS, lw=1.2, label="Derivada directa a 5 ms")
ax.axhline(10, color=OSCURO, lw=2, ls="--", label="Velocidad real (10°/s)")
ax.set_ylabel("°/s"); ax.legend(loc="upper right", ncol=2)
titulo(ax, "6a · Sin filtro: derivar el encoder cada 5 ms",
       "Eje girando a 10°/s · cada micropaso (0.13°) o cuenta del AS5600 (0.025°) se ve como un salto de velocidad")
ax = axs[1]
for (f, ts), c, n in ((F20, AZUL, "α-β a 20 ms (antes)"), (F5, NARANJA, "α-β a 5 ms (ahora)")):
    o = correr(f, ts, w10, 2.); m = (o[:, 0] > 1) & (o[:, 0] < 1.5)
    ax.step(o[m, 0], np.degrees(o[m, 2]), where="post", color=c, lw=1.8,
            label="%s · desv. %.2f°/s" % (n, ruido(f, ts, 10.)[0]))
ax.axhline(10, color=OSCURO, lw=2, ls="--", label="Velocidad real")
ax.set_ylim(9, 11); ax.set_ylabel("°/s"); ax.legend(loc="upper right", ncol=3, fontsize=10)
titulo(ax, "6b · Con el filtro α-β (mismo caso, escala ampliada)", "Ambos filtran bien; el de 5 ms queda incluso algo más estable")
ax = axs[2]
esc = lambda t: math.radians(20) if t >= .5 else 0.
o = correr(*F20, esc, 1.3, ruido_cuentas=0.)
ax.plot(o[:, 0], [20 if t >= .5 else 0 for t in o[:, 0]], color=OSCURO, lw=2, ls="--", label="Velocidad real")
for (f, ts), c, n in ((F20, AZUL, "α-β a 20 ms"), (F5, NARANJA, "α-β a 5 ms")):
    o = correr(f, ts, esc, 1.3)
    t90, sob = respuesta_escalon(f, ts)
    ax.step(o[:, 0], np.degrees(o[:, 2]), where="post", color=c, lw=1.8,
            label="%s · 90 %% en %.2f s, sobrepaso %.0f %%" % (n, t90, sob))
ax.set_xlim(.4, 1.3); ax.set_xlabel("tiempo [s]"); ax.set_ylabel("°/s"); ax.legend(loc="lower right")
titulo(ax, "6c · Retardo: la velocidad salta de 0 a 20°/s", "El de 5 ms responde más rápido (a cambio de pasarse un poco)")
fig.tight_layout(); fig.savefig(SAL + "/6_alfa_beta_tiempo.png", dpi=110); plt.close(fig)

# ---------- 7: ruido y respuesta en frecuencia ----------
fig, axs = plt.subplots(1, 2, figsize=(13, 4.8))
ax = axs[0]
casos = (("Derivada directa a 5 ms", FD, GRIS), ("α-β a 5 ms con ganancias de 20 ms", FV, AQUA),
         ("α-β a 20 ms (antes)", F20, AZUL), ("α-β a 5 ms (ahora)", F5, NARANJA))
vals = [ruido(f, ts, 10.)[0] for _, (f, ts), _ in casos]
y = np.arange(len(casos))
ax.barh(y, vals, color=[c for *_, c in casos], height=.6)
for yi, v in zip(y, vals):
    ax.text(v * 1.15, yi, "%.2f°/s" % v, va="center", color=TXT, fontsize=10)
ax.set_yticks(y); ax.set_yticklabels([n for n, *_ in casos]); ax.set_xscale("log"); ax.set_xlim(.05, 60)
ax.set_xlabel("ruido de la velocidad estimada [°/s] (escala log)"); ax.grid(axis="y", visible=False)
titulo(ax, "7a · Ruido a 10°/s", "Desviación estándar respecto de la velocidad real")
ax = axs[1]
f = np.logspace(-1, math.log10(60), 400)
for (A, B, ts), c, n in (((.4, .08, .02), AZUL, "α-β a 20 ms"), ((.1, .01, .005), NARANJA, "α-β a 5 ms")):
    h = respuesta_frecuencia(A, B, ts, f)
    bw = f[np.argmax(h < 1 / math.sqrt(2))]
    ax.semilogx(f, 20 * np.log10(h), color=c, label="%s · ancho de banda %.1f Hz" % (n, bw))
ax.axhline(-3, color=GRIS, lw=1, ls="--"); ax.text(.11, -2.4, "−3 dB", color=TXT2, fontsize=9)
ax.set_ylim(-25, 4); ax.set_xlabel("frecuencia del movimiento del eje [Hz]"); ax.set_ylabel("ganancia [dB]")
ax.legend(loc="lower left")
titulo(ax, "7b · Qué movimientos sigue", "Velocidad estimada / velocidad real: 0 dB = la sigue completa")
fig.tight_layout(); fig.savefig(SAL + "/7_alfa_beta_ruido.png", dpi=110); plt.close(fig)
print("listo")
