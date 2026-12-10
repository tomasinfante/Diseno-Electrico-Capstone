"""Gráfico 5: lazo a 20 ms vs 5 ms (sin modo quieto, para ver el ruido de fondo del lazo)."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from sim11 import *
AZUL, NARANJA, GRIS, TXT, TXT2 = "#257de0", "#f47230", "#9c9c9c", "#191919", "#666666"
plt.rcParams.update({"font.size": 11, "axes.edgecolor": "#cccccc", "axes.labelcolor": TXT2, "xtick.color": TXT2,
                     "ytick.color": TXT2, "axes.grid": True, "grid.color": "#ececec", "axes.spines.top": False,
                     "axes.spines.right": False, "legend.frameon": False, "lines.linewidth": 2})
SAL = sys.argv[1] if len(sys.argv) > 1 else "."
c20 = lambda: Lazo(Tc=.02)
c5 = lambda: Lazo(Tc=.005, sa=3., Kth=6., Kp=.5, Ki=.5, A=.1, B=.01)
def sinq(f):
    def g():
        c = f(); c.q = False; return c
    return g
fig, axs = plt.subplots(1, 2, figsize=(13, 4.6))
ax = axs[0]
Ls = np.arange(.03, .135, .01)
for f, c, n in ((c20, AZUL, "Lazo a 20 ms (K_θ 5)"), (c5, NARANJA, "Lazo a 5 ms (K_θ 6)")):
    ax.plot(Ls * 1000, [oscilacion(sinq(f), l)[0] for l in Ls], color=c, marker="o", ms=8, label=n)
ax.axhline(5, color=GRIS, lw=1, ls="--"); ax.text(31, 6.5, "sobre esto el lazo oscila", color=TXT2, fontsize=9)
ax.set_xlabel("latencia real de la cámara [ms]"); ax.set_ylabel("variación de la velocidad [°/s]")
ax.legend(loc="upper left", bbox_to_anchor=(0, .9))
ax.set_title("5a · Margen frente a la latencia", loc="left", fontsize=13, color=TXT, fontweight="bold", pad=22)
ax.text(0, 1.02, "Objetivo quieto, sin modo quieto: ruido de fondo del lazo", transform=ax.transAxes, fontsize=10, color=TXT2)
ax = axs[1]
for f, c, n in ((c20, AZUL, "20 ms"), (c5, NARANJA, "5 ms")):
    o = sim(sinq(f)(), quieto, Lr=.06, T=5); m = (o[:, 0] > 3) & (o[:, 0] < 4)
    ax.step(o[m, 0], np.degrees(o[m, 2]), where="post", color=c, lw=1.6,
            label="%s · desv. %.1f°/s" % (n, np.degrees(o[o[:, 0] > 3, 2]).std()))
ax.set_xlabel("tiempo [s]"); ax.set_ylabel("velocidad pedida [°/s]"); ax.legend(loc="upper right")
ax.set_title("5b · Velocidad pedida con el objetivo quieto", loc="left", fontsize=13, color=TXT, fontweight="bold", pad=22)
ax.text(0, 1.02, "Latencia real 0.06 s, sin modo quieto (con él, ambos quedan en 0)", transform=ax.transAxes, fontsize=10, color=TXT2)
fig.tight_layout(); fig.savefig(SAL + "/5_lazo_5ms.png", dpi=110); plt.close(fig)
print("listo")
