"""Lazo con período de control Tc configurable (20 ms actual vs 5 ms).

Planta: eje que sigue la velocidad pedida (paso a paso), simulada cada 1 ms. Cámara: un paquete
cada 20 ms con el error en px (ruido ~1 px), que llega Lr después de la captura; el lazo lo usa en
su siguiente paso. Encoder AS5600 cuantizado (4096 cuentas / reducción 3.5), leído cada 10 ms en su
propia tarea (como ahora) o en cada paso del lazo (enc_sync).
"""
import math, random, numpy as np

PX = .0019
DT = .001
CUENTA = 2 * math.pi / 4096 / 3.5
G = math.radians


class Kal:
    def __init__(s, sa, ts, so=1., sm=.004):
        s.q = sa * sa; s.so = so; s.r = sm * sm; s.ts = ts; s.i = False; s.th = s.w = 0.

    def paso(s, z):
        if not s.i:
            if z is not None: s.th, s.w, s.a, s.b, s.c, s.i = z, 0., s.r, 0., s.so ** 2, True
            return
        T = s.ts; q = s.q; s.th += T * s.w
        s.a += T * (2 * s.b + T * s.c) + q * T ** 4 / 4; s.b += T * s.c + q * T ** 3 / 2; s.c += q * T * T
        if z is not None:
            y = z - s.th; S = s.a + s.r; k0 = s.a / S; k1 = s.b / S; s.th += k0 * y; s.w += k1 * y
            s.c -= k1 * s.b; s.b -= k0 * s.b; s.a -= k0 * s.a


class Lazo:
    def __init__(s, Tc=.02, Kth=5., sa=2., Kp=.5, Ki=.5, aM=15., L=.06, A=.4, B=.08, zm=2,
                 quieto=True, zIn=3, zOut=8, wIn=G(2), wOut=G(4), tQ=.1):
        s.Tc = Tc; s.k = Kal(sa, Tc); s.Kth, s.Kp, s.Ki, s.aM, s.L, s.A, s.B, s.zm = Kth, Kp, Ki, aM, L, A, B, zm
        s.q, s.zIn, s.zOut, s.wIn, s.wOut, s.nIn = quieto, zIn * PX, zOut * PX, wIn, wOut, max(1, round(tQ / Tc))
        s.xi = s.u = s.vw = 0.; s.v = None; s.h = []; s.nh = max(16, round(.32 / Tc)); s.enQ = False; s.cQ = 0

    def paso(s, t, enc, z, wmax):
        Tc = s.Tc
        if s.v is None: s.v = enc
        p = s.v + Tc * s.vw; r = enc - p; s.v = p + s.A * r; s.vw += s.B / Tc * r
        s.h.append((t, enc)); s.h = s.h[-s.nh:]
        zz = None
        if z is not None:
            tc = z[0] - s.L; ec = min(s.h, key=lambda q: abs(q[0] - tc))[1]; zz = ec + z[1]
        s.k.paso(zz)
        if not s.k.i: return 0.
        eb = s.k.th + s.L * s.k.w - enc
        if s.q:
            if s.enQ:
                if abs(eb) > s.zOut or abs(s.k.w) > s.wOut: s.enQ = False; s.cQ = 0
            else:
                s.cQ = s.cQ + 1 if (abs(eb) < s.zIn and abs(s.k.w) < s.wIn) else 0
                if s.cQ >= s.nIn: s.enQ = True
            if s.enQ:
                s.xi = 0.; s.u = min(max(0., s.u - s.aM * Tc), s.u + s.aM * Tc); return s.u
        e = math.copysign(max(abs(eb) - s.zm * PX, 0), eb)
        ref = s.k.w + s.Kth * e
        ev = ref - s.vw; s.xi += Tc * ev; u = ref + s.Kp * ev + s.Ki * s.xi
        l = min(max(u, s.u - s.aM * Tc), s.u + s.aM * Tc); l = min(max(l, -wmax), wmax)
        if l != u: s.xi -= Tc * ev
        s.u = l; return l


def sim(ctrl, obj, Lr=.06, T=12, wmax=1.5, enc_sync=None, seed=1, ruido=1.):
    """Devuelve filas (t, error = objetivo - eje, w pedida) en cada paso del lazo."""
    rnd = random.Random(seed); n = int(round(T / DT)); a = 0.; w = 0.; enc = 0.; out = []; pend = []; z_list = []
    paso_c = int(round(ctrl.Tc / DT)); fase_cam = 7  # cámara desfasada del lazo
    enc_sync = ctrl.Tc < .02 if enc_sync is None else enc_sync
    for k in range(n):
        t = k * DT
        a += w * DT
        if not enc_sync and k % 10 == 3: enc = round(a / CUENTA) * CUENTA       # tarea propia cada 10 ms
        if k % 20 == fase_cam: pend.append((t + Lr, obj(t) - a + rnd.gauss(0, ruido * PX)))
        if k % paso_c == 0:
            if enc_sync: enc = round(a / CUENTA) * CUENTA
            z = None
            while pend and pend[0][0] <= t: z = pend.pop(0)
            w = ctrl.paso(t, enc, z, wmax); out.append((t, obj(t) - a, w))
    return np.array(out)


quieto = lambda t: G(12)
escalon = lambda t: G(10)
def rafaga(t):
    f = t % 6; x = min(max((f - 1) / .5, 0), 1) - min(max((f - 4) / .5, 0), 1); return G(30) * x
seno = lambda t: G(15) * math.sin(2 * math.pi * .7 * t)


def t_asentar(o, tol=1., t0=0.):
    e = np.degrees(np.abs(o[:, 1])); fuera = np.where((e > tol) & (o[:, 0] >= t0))[0]
    return o[fuera[-1], 0] - t0 if len(fuera) else 0.


def metricas(f, Lr=.06):
    a = sim(f(), escalon, Lr=Lr, T=5); ts = t_asentar(a)
    b = sim(f(), rafaga, Lr=Lr, T=10); m = b[:, 0] > 6; pico = np.degrees(np.abs(b[m, 1])).max()
    vb = b[(b[:, 0] > 7.5) & (b[:, 0] < 9.5)]; tr = t_asentar(vb, t0=7.5)
    c = sim(f(), seno, Lr=Lr, T=10); rms = np.degrees(np.sqrt((c[c[:, 0] > 4, 1] ** 2).mean()))
    return ts, pico, tr, rms


def oscilacion(f, Lr):
    q = sim(f(), quieto, Lr=Lr, T=8); m = q[:, 0] > 3
    return np.degrees(q[m, 2]).std(), (np.abs(q[m, 2]) > 1e-6).mean() * 100
