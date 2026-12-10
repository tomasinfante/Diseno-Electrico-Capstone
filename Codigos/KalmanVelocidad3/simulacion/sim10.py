from sim6 import *
class Quieto(Mejor):
    """Mejor + modo quieto: objetivo centrado y sin velocidad -> motores en 0 (con histéresis)."""
    def __init__(s, zIn=3, zOut=8, wIn=G(2), wOut=G(4), nIn=5, **k):
        super().__init__(**k); s.zIn, s.zOut, s.wIn, s.wOut, s.nIn = zIn*PX, zOut*PX, wIn, wOut, nIn
        s.quieto = False; s.cuenta = 0; s.nq = 0
    def paso(s, t, enc, z, wmax):
        # misma estimación que Mejor, pero decidiendo antes del PI
        if s.v is None: s.v = enc
        p = s.v + TS * s.vw; r = enc - p; s.v = p + .4 * r; s.vw += .08 / TS * r
        s.h.append((t, enc)); s.h = s.h[-16:]
        zz = None
        if z is not None:
            tc = z[0] - s.L; ec = min(s.h, key=lambda q: abs(q[0] - tc))[1]; zz = ec + z[1]
        s.k.paso(zz)
        if not s.k.i: return 0.
        eb = s.k.th + s.L * s.k.w - enc
        if s.quieto:
            if abs(eb) > s.zOut or abs(s.k.w) > s.wOut: s.quieto = False; s.cuenta = 0
        else:
            s.cuenta = s.cuenta + 1 if (abs(eb) < s.zIn and abs(s.k.w) < s.wIn) else 0
            if s.cuenta >= s.nIn: s.quieto = True
        if s.quieto:
            s.nq += 1; s.xi = 0.
            l = min(max(0., s.u - s.aM * TS), s.u + s.aM * TS); s.u = l; return l
        e = math.copysign(max(abs(eb) - s.zm * PX, 0), eb)
        ref = s.k.w + s.Kth * e
        ev = ref - s.vw; s.xi += TS * ev; u = ref + s.Kp * ev + s.Ki * s.xi
        l = min(max(u, s.u - s.aM * TS), s.u + s.aM * TS); l = min(max(l, -wmax), wmax)
        if l != u: s.xi -= TS * ev
        s.u = l; return l
lentoC = lambda w: (lambda t: G(w) * t)
BASE = dict(Kth=5., aCorr=0., wCorr=1.5, sa=2., Kp=.5, Ki=.5, aM=15., L=.06)
confs = {"v3 (zona muerta 2 px)": lambda: Mejor(**BASE),
         "v3 zona muerta 6 px": lambda: Mejor(zm=6, **BASE),
         "v3 zona muerta 10 px": lambda: Mejor(zm=10, **BASE)}
for zi, zo in ((3, 8), (4, 10), (5, 12)):
    for wi in (2., 3.):
        confs["quieto %d/%dpx w%g/%g" % (zi, zo, wi, 2*wi)] = (lambda zi=zi, zo=zo, wi=wi: Quieto(zIn=zi, zOut=zo, wIn=G(wi), wOut=G(2*wi), **BASE))
if __name__ == "__main__":
    print("%-26s %s" % ("", "quieto: w std  %pasos moviendo  err medio px | lento 3gr/s: err RMS px max | 10gr/s RMS | asentar10 | rafaga pico/volver | seno RMS   (L=.06)"))
    for n, f in confs.items():
        c = f(); q = sim(c, quieto, Lr=.06, T=10); m = q[:, 0] > 4
        mov = (np.abs(q[m, 2]) > 1e-6).mean() * 100
        l3 = sim(f(), lentoC(3), Lr=.06, T=12); l3 = l3[l3[:, 0] > 4, 1] / PX
        l10 = sim(f(), lentoC(10), Lr=.06, T=10); l10 = l10[l10[:, 0] > 4, 1] / PX
        r = metricas(f, .06)
        print("%-26s  %5.2f  %5.1f%%  %5.1f | %5.1f %5.1f | %5.1f | %4.2fs | %4.1f° %4.2fs | %4.2f°" % (n, np.degrees(q[m, 2]).std(), mov, np.abs(q[m, 1]).mean() / PX, np.sqrt((l3**2).mean()), np.abs(l3).max(), np.sqrt((l10**2).mean()), r[0], r[1], r[2], r[3]))
