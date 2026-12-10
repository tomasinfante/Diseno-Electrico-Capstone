from sim11 import *
import itertools
Ls = (.03, .06, .09, .11, .12)
print("%-40s" % "", "osc sin quieto", Ls, "| asentar rafaga volver seno")
def fila(n, f):
    def sinq():
        c = f(); c.q = False; return c
    osc = [oscilacion(sinq, l)[0] for l in Ls]; r = metricas(f, .06)
    print("%-40s" % n, " ".join("%5.1f" % x for x in osc), "| %.2fs %.1f° %.2fs %.2f°" % r, flush=True)
fila("20 ms (KalmanVelocidad3)", lambda: Lazo(Tc=.02))
for sa, kth, (kp, ki), A, B in itertools.product((2., 3.), (5., 6.), ((.5, .5), (1., .5), (1., 1.)), (.1, .15), (.005, .01)):
    fila("5ms sa%g Kth%g kp%g ki%g A%g B%g" % (sa, kth, kp, ki, A, B), lambda sa=sa, kth=kth, kp=kp, ki=ki, A=A, B=B: Lazo(Tc=.005, sa=sa, Kth=kth, Kp=kp, Ki=ki, A=A, B=B))
