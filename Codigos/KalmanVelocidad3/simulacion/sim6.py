import math, sys, numpy as np
sys.path.insert(0, __file__.rsplit("\\", 1)[0])
from sim3 import *

G = math.radians


class Mejor(Actual):
    """Actual + corrección de posición no lineal (raíz) + opción de usar el error medido."""
    def __init__(s, Kth=4., aCorr=6., wCorr=1.0, sa=2., Kp=.3, Ki=1., aM=10., L=.05, zm=2):
        super().__init__(Kth=Kth, Kp=Kp, Ki=Ki, aM=aM, L=L, sa=sa)
        s.aCorr, s.wCorr, s.zm = aCorr, wCorr, zm

    def paso(s, t, enc, z, wmax):
        if s.v is None: s.v = enc
        p = s.v + TS * s.vw; r = enc - p; s.v = p + .4 * r; s.vw += .08 / TS * r
        s.h.append((t, enc)); s.h = s.h[-16:]
        zz = None
        if z is not None:
            tc = z[0] - s.L; ec = min(s.h, key=lambda q: abs(q[0] - tc))[1]; zz = ec + z[1]
        s.k.paso(zz)
        if not s.k.i: return 0.
        e = s.k.th + s.L * s.k.w - enc
        zm = s.zm * PX; e = math.copysign(max(abs(e) - zm, 0), e)
        # lineal cerca, raíz lejos: velocidad de corrección que se puede frenar con aCorr
        c = s.Kth * e
        if s.aCorr > 0:
            lim = math.sqrt(2 * s.aCorr * abs(e))
            c = math.copysign(min(abs(c), lim), e)
        c = max(-s.wCorr, min(s.wCorr, c))
        ref = s.k.w + c
        ev = ref - s.vw; s.xi += TS * ev; u = ref + s.Kp * ev + s.Ki * s.xi
        l = min(max(u, s.u - s.aM * TS), s.u + s.aM * TS); l = min(max(l, -wmax), wmax)
        if l != u: s.xi -= TS * ev
        s.u = l; return l


def escalon(t):   # objetivo quieto que aparece desplazado 10°
    return G(10)
def rafaga(t):    # se mueve rápido 30° en 0.5 s (60°/s) y se detiene; ida y vuelta cada 3 s
    f = (t % 6)
    x = min(max((f - 1) / .5, 0), 1) - min(max((f - 4) / .5, 0), 1)
    return G(30) * x
def seno(t):      # láser moviéndose ±15° a 0.7 Hz (máx ~66°/s)
    return G(15) * math.sin(2 * math.pi * .7 * t)
def deriva(t):    # velocidad constante 20°/s (se sigue bien la velocidad)
    return G(20) * t


def t_asentar(o, tol=1.0, t0=0.):
    e = np.degrees(np.abs(o[:, 1])); t = o[:, 0]
    fuera = np.where((e > tol) & (t >= t0))[0]
    return t[fuera[-1]] - t0 if len(fuera) else 0.


def metricas(f, Lr=.07):
    a = sim(f(), escalon, Lr=Lr, T=6)
    ts = t_asentar(a)
    b = sim(f(), rafaga, Lr=Lr, T=12)
    m = b[:, 0] > 6
    eb = np.degrees(np.abs(b[m, 1]))
    # tiempo para volver a < 1° tras detenerse (detención en t=7.5)
    tr = t_asentar(b[(b[:, 0] > 7.5) & (b[:, 0] < 9.5)], t0=7.5)
    c = sim(f(), seno, Lr=Lr, T=12)
    ec = np.degrees(np.sqrt((c[c[:, 0] > 4, 1] ** 2).mean()))
    q = sim(f(), quieto, Lr=Lr, T=8)
    osc = np.degrees(q[200:, 2]).std()
    return ts, eb.max(), tr, ec, osc


if __name__ == "__main__":
    confs = {
        "actual kp1 ki1": lambda: Actual(Kp=1., Ki=1.),
        "actual kp.3 ki1": lambda: Actual(Kp=.3, Ki=1.),
    }
    for kth in (3., 4., 5.):
        for ac in (0., 6., 12.):
            for sa in (2., 5.):
                for kp, ki in ((.3, 1.), (.3, .3), (0., 0.)):
                    confs["Kth%g aC%g sa%g kp%g ki%g" % (kth, ac, sa, kp, ki)] = (
                        lambda kth=kth, ac=ac, sa=sa, kp=kp, ki=ki: Mejor(Kth=kth, aCorr=ac, wCorr=1.5, sa=sa, Kp=kp, Ki=ki, aM=20.))
    print("%-30s %s" % ("config", "| L=0.07: asentar10° pico_rafaga volver<1° RMSseno osc_quieto | L=0.13: idem"))
    for n, f in confs.items():
        r1 = metricas(f, .07); r2 = metricas(f, .13)
        print("%-30s | %4.2fs %5.1f° %4.2fs %5.2f° %5.2f | %4.2fs %5.1f° %4.2fs %5.2f° %5.2f" % ((n,) + r1 + r2))
