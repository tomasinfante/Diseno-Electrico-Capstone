"""Filtro α-β de la velocidad del eje (velocidad_eje.c): ruido y retardo a 20 ms y a 5 ms.

Medición realista del encoder:
  - El eje no gira suave: el motor avanza de a micropasos (1.8° / 4 micropasos / reducción 3.5 =
    0.129° en el eje del tilt), así que a baja velocidad la posición real es una escalera.
  - AS5600: 4096 cuentas por vuelta del motor -> 0.025° en el eje, más ~0.5 cuenta de ruido.
"""
import math, random, numpy as np

RED = 3.5
MICROPASO = math.radians(1.8 / 4 / RED)
CUENTA = 2 * math.pi / 4096 / RED
DT = 1e-4  # paso de la "realidad" [s]


class AlfaBeta:
    def __init__(s, ts, A, B):
        s.ts, s.A, s.B = ts, A, B; s.x = None; s.v = 0.

    def paso(s, z):
        if s.x is None: s.x = z; return 0.
        p = s.x + s.ts * s.v; r = z - p
        s.x = p + s.A * r; s.v += s.B / s.ts * r
        return s.v


class Derivada:
    """Velocidad = diferencia entre dos lecturas / período (sin filtro), como referencia."""
    def __init__(s, ts): s.ts = ts; s.z = None

    def paso(s, z):
        v = 0. if s.z is None else (z - s.z) / s.ts; s.z = z; return v


FILTROS = {
    "α-β a 20 ms (A 0.4, B 0.08) · antes": (lambda: AlfaBeta(.02, .4, .08), .02),
    "α-β a 5 ms (A 0.1, B 0.01) · ahora": (lambda: AlfaBeta(.005, .1, .01), .005),
    "α-β a 5 ms con las ganancias de antes": (lambda: AlfaBeta(.005, .4, .08), .005),
    "derivada directa a 5 ms": (lambda: Derivada(.005), .005),
}


def correr(fabrica, ts, w_real, T, seed=1, ruido_cuentas=.5):
    """w_real(t) -> velocidad del eje [rad/s]. Devuelve (t, w real, w estimada) en cada muestra."""
    rnd = random.Random(seed); f = fabrica(); ang = 0.; out = []
    n_ts = int(round(ts / DT))
    for k in range(int(round(T / DT))):
        t = k * DT
        ang += w_real(t) * DT
        if k % n_ts == 0:
            eje = round(ang / MICROPASO) * MICROPASO           # el motor avanza de a micropasos
            z = round(eje / CUENTA + rnd.gauss(0, ruido_cuentas)) * CUENTA  # AS5600 cuantizado y con ruido
            out.append((t, w_real(t), f.paso(z)))
    return np.array(out)


def ruido(fabrica, ts, w_grados_s, T=6.):
    o = correr(fabrica, ts, lambda t: math.radians(w_grados_s), T)
    m = o[:, 0] > 1.
    return math.degrees((o[m, 2] - o[m, 1]).std()), math.degrees(o[m, 2].mean() - o[m, 1].mean())


def respuesta_escalon(fabrica, ts, w=20.):
    """Tiempo en llegar al 90 % ante un salto de velocidad de 0 a w °/s, y sobrepaso."""
    o = correr(fabrica, ts, lambda t: math.radians(w) if t >= .5 else 0., 2., ruido_cuentas=0.)
    # sin el ruido del encoder (sigue la escalera de micropasos) para medir solo la dinámica
    v = np.degrees(o[:, 2]); t = o[:, 0]
    m = t >= .5
    vv = v[m]; tt = t[m] - .5
    i90 = np.argmax(vv >= .9 * w)
    return tt[i90], max(vv.max() / w - 1, 0) * 100


def respuesta_frecuencia(A, B, ts, f):
    """|H| de posición medida -> velocidad estimada, dividida por la de un derivador ideal (=1 en la banda)."""
    M = np.array([[1 - A, (1 - A) * ts], [-B / ts, 1 - B]]); N = np.array([A, B / ts])
    out = []
    for fr in f:
        zi = np.exp(-1j * 2 * math.pi * fr * ts)
        S = np.linalg.solve(np.eye(2) - M * zi, N)
        out.append(abs(S[1]) / (2 * math.pi * fr))
    return np.array(out)


if __name__ == "__main__":
    print("%-42s %s" % ("", "ruido (desv. est.) y sesgo [°/s] a 2, 10 y 40 °/s | 90 % ante salto 0->20 °/s, sobrepaso"))
    for n, (f, ts) in FILTROS.items():
        r = [ruido(f, ts, w) for w in (2., 10., 40.)]
        e = respuesta_escalon(f, ts)
        print("%-42s %s | %.3f s %.0f %%" % (n, "  ".join("%5.2f (%+.2f)" % x for x in r), e[0], e[1]))
    f = np.logspace(-1, 2, 400)
    for n, (A, B, ts) in (("20 ms", (.4, .08, .02)), ("5 ms", (.1, .01, .005))):
        h = respuesta_frecuencia(A, B, ts, f)
        print(n, "ancho de banda -3 dB: %.1f Hz" % f[np.argmax(h < 1 / math.sqrt(2))], " pico %.2f" % h.max())
