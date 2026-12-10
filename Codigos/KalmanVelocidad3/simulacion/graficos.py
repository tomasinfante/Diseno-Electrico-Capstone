"""Gráficos de las simulaciones de KalmanVelocidad3 (antes = KalmanVelocidad con Kp = Ki = 1 del video)."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from sim10 import *

AZUL, NARANJA, AQUA, GRIS, TXT, TXT2 = "#257de0", "#f47230", "#00b894", "#9c9c9c", "#191919", "#666666"
plt.rcParams.update({"font.size": 11, "axes.edgecolor": "#cccccc", "axes.labelcolor": TXT2, "xtick.color": TXT2,
                     "ytick.color": TXT2, "axes.grid": True, "grid.color": "#ececec", "axes.spines.top": False,
                     "axes.spines.right": False, "legend.frameon": False, "lines.linewidth": 2})
SAL = sys.argv[1] if len(sys.argv) > 1 else "."
os.makedirs(SAL, exist_ok=True)
LR = .06  # latencia real supuesta en las curvas de tiempo

antes = lambda: Actual(Kp=1., Ki=1.)                       # KalmanVelocidad + Kp = Ki = 1 (video)
nuevo = lambda: Quieto(zIn=3, zOut=8, wIn=G(2), wOut=G(4), **BASE)  # KalmanVelocidad3
nuevo_sin_quieto = lambda: Mejor(**BASE)


def titulo(ax, t, sub):
    ax.set_title(t, loc="left", fontsize=13, color=TXT, fontweight="bold", pad=22)
    ax.text(0, 1.02, sub, transform=ax.transAxes, fontsize=10, color=TXT2)


# 1. Desfase de 10° con el objetivo quieto
fig, ax = plt.subplots(figsize=(10, 4.6))
for f, c, n in ((antes, AZUL, "Antes (K_θ 1.5, Kp = Ki = 1)"), (nuevo, NARANJA, "Nuevo (K_θ 5, Kp = Ki = 0.5)")):
    o = sim(f(), escalon, Lr=LR, T=4)
    ax.plot(o[:, 0], np.degrees(o[:, 1]), color=c, label=n)
    ts = t_asentar(o)
    ax.annotate("bajo 1° en %.1f s" % ts, (ts, 1), xytext=(ts + .15, 3.2), color=TXT, fontsize=10,
                arrowprops=dict(arrowstyle="-", color=GRIS))
ax.axhspan(-1, 1, color="#f3f3f3", zorder=0); ax.text(3.95, -.75, "banda ±1°", ha="right", color=TXT2, fontsize=9)
ax.set_xlabel("tiempo [s]"); ax.set_ylabel("error de posición [°]"); ax.set_xlim(0, 4)
ax.legend(loc="upper right")
titulo(ax, "1 · Corrección de un desfase de 10°", "Objetivo quieto que aparece 10° fuera del centro · latencia real 0.06 s")
fig.tight_layout(); fig.savefig(SAL + "/1_desfase.png", dpi=110); plt.close(fig)

# 2. Láser rápido: ráfaga (ida y parada) y vaivén
fig, axs = plt.subplots(1, 2, figsize=(13, 4.6), sharey=False)
ax = axs[0]
ts = np.arange(5.5, 9.5, TS)
ax.plot(ts, [np.degrees(rafaga(t)) for t in ts], color=GRIS, lw=3, label="Objetivo")
for f, c, n in ((antes, AZUL, "Antes"), (nuevo, NARANJA, "Nuevo")):
    o = sim(f(), rafaga, Lr=LR, T=10); m = (o[:, 0] >= 5.5) & (o[:, 0] < 9.5)
    plat = np.array([np.degrees(rafaga(t)) for t in o[m, 0]]) - np.degrees(o[m, 1])
    ax.plot(o[m, 0], plat, color=c, label=n)
ax.set_xlabel("tiempo [s]"); ax.set_ylabel("ángulo [°]"); ax.legend(loc="center right")
titulo(ax, "2a · Movimiento brusco y parada", "Objetivo recorre 30° en 0.5 s (60°/s) y se detiene")
ax = axs[1]
for f, c, n in ((antes, AZUL, "Antes"), (nuevo, NARANJA, "Nuevo")):
    o = sim(f(), seno, Lr=LR, T=8); m = o[:, 0] > 4
    e = np.degrees(o[m, 1])
    ax.plot(o[m, 0], e, color=c, label="%s · RMS %.1f°" % (n, np.sqrt((e ** 2).mean())))
ax.set_xlabel("tiempo [s]"); ax.set_ylabel("error de posición [°]"); ax.legend(loc="upper right")
titulo(ax, "2b · Vaivén rápido", "Objetivo ±15° a 0.7 Hz (hasta 66°/s) · aquí el antes es algo mejor")
fig.tight_layout(); fig.savefig(SAL + "/2_laser_rapido.png", dpi=110); plt.close(fig)

# 3. Robustez a la latencia real de la cámara
Ls = np.arange(.03, .135, .01)
fig, ax = plt.subplots(figsize=(10, 4.6))
for f, c, n in ((antes, AZUL, "Antes (compensa 0.05 s, Kp = Ki = 1)"),
                (lambda: Actual(Kp=.3, Ki=1.), AQUA, "Antes con Kp 0.3, Ki 1"),
                (nuevo_sin_quieto, NARANJA, "Nuevo (compensa 0.06 s)")):
    y = [np.degrees(sim(f(), quieto, Lr=l, T=8)[200:, 2]).std() for l in Ls]
    ax.plot(Ls * 1000, y, color=c, marker="o", ms=8, label=n)
ax.axhline(5, color=GRIS, lw=1, ls="--"); ax.text(31, 6.5, "sobre esto el lazo oscila", color=TXT2, fontsize=9)
ax.set_xlabel("latencia real de la cámara [ms]"); ax.set_ylabel("variación de la velocidad [°/s]")
ax.legend(loc="upper left", bbox_to_anchor=(0, .9))
titulo(ax, "3 · ¿Oscila según la latencia real?", "Objetivo quieto · desviación estándar de la velocidad pedida a los motores (sin modo quieto)")
fig.tight_layout(); fig.savefig(SAL + "/3_latencia.png", dpi=110); plt.close(fig)

# 4. Tiriteo con el objetivo quieto
fig, axs = plt.subplots(3, 1, figsize=(10, 6.8), sharex=True, sharey=True)
for ax, (f, c, n) in zip(axs, ((nuevo_sin_quieto, AZUL, "Nuevo sin modo quieto (zona muerta 2 px)"),
                                (lambda: Mejor(zm=10, **BASE), AQUA, "Solo zona muerta más grande (10 px)"),
                                (nuevo, NARANJA, "Nuevo con modo quieto"))):
    o = sim(f(), quieto, Lr=LR, T=8); m = o[:, 0] > 3
    w = np.degrees(o[m, 2]); mov = (np.abs(w) > 1e-6).mean() * 100
    ax.plot(o[m, 0], w, color=c, lw=1.5)
    ax.text(0, 1.04, "%s · motores moviéndose el %.0f %% del tiempo" % (n, mov), transform=ax.transAxes, color=TXT, fontsize=10)
    ax.set_ylabel("°/s")
axs[-1].set_xlabel("tiempo [s]")
fig.suptitle("4 · Velocidad pedida a un motor con el objetivo quieto y centrado", x=.01, ha="left", fontsize=13, fontweight="bold", color=TXT)
fig.tight_layout(); fig.savefig(SAL + "/4_quieto.png", dpi=110); plt.close(fig)
print("listo", SAL)
