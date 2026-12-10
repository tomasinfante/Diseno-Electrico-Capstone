import math, random, numpy as np
TS=.02; PX=.0019; DT=.002
class Kal:
    def __init__(s,sa,so,sm=.004): s.q=sa*sa;s.so=so;s.r=sm*sm;s.i=False;s.th=s.w=0.
    def paso(s,z):
        if not s.i:
            if z is not None: s.th,s.w,s.a,s.b,s.c,s.i=z,0.,s.r,0.,s.so**2,True
            return
        T=TS;q=s.q;s.th+=T*s.w
        s.a+=T*(2*s.b+T*s.c)+q*T**4/4;s.b+=T*s.c+q*T**3/2;s.c+=q*T*T
        if z is not None:
            y=z-s.th;S=s.a+s.r;k0=s.a/S;k1=s.b/S;s.th+=k0*y;s.w+=k1*y
            s.c-=k1*s.b;s.b-=k0*s.b;s.a-=k0*s.a
# escala: angulo que reporta el encoder / angulo real del eje.  gm: velocidad real / pedida
def sim(ctrl,obj,Lr=.07,escala=1.,gm=1.,wmax=1.5,T=12,tau=0.,seed=1,a0=0.,juego=0.,ruido=1.0):
    rnd=random.Random(seed);n=int(T/DT);a=a0;am=a0;w=0.;wr=0.;H=[];enc=0.;out=[];pend=[]
    for k in range(n):
        t=k*DT
        wr+= (w*gm-wr)*(DT/tau) if tau>0 else 0
        v=wr if tau>0 else w*gm
        am+=v*DT
        if juego>0: a=min(max(a,am-juego),am+juego)
        else: a=am
        H.append(a)
        if k%5==0: enc=round((am*escala)/(2*math.pi/4096/3.5))*(2*math.pi/4096/3.5)
        if k%10==3: pend.append((t+Lr,obj(t)-a+rnd.gauss(0,ruido*PX)))
        if k%10==0:
            z=None
            while pend and pend[0][0]<=t: z=pend.pop(0)
            w=ctrl.paso(t,enc,z,wmax); out.append((t,obj(t)-a,w,ctrl.k.w))
    return np.array(out)
class Actual:
    def __init__(s,Kth=1.5,Kp=.3,Ki=1.,aM=10.,L=.05,sa=2.,ff=1.):
        s.k=Kal(sa,1.);s.Kth,s.Kp,s.Ki,s.aM,s.L,s.ff=Kth,Kp,Ki,aM,L,ff;s.xi=0.;s.u=0.;s.v=None;s.vw=0.;s.h=[]
    def paso(s,t,enc,z,wmax):
        if s.v is None: s.v=enc
        p=s.v+TS*s.vw;r=enc-p;s.v=p+.4*r;s.vw+=.08/TS*r
        s.h.append((t,enc));s.h=s.h[-16:]
        zz=None
        if z is not None:
            tc=z[0]-s.L; ec=min(s.h,key=lambda q:abs(q[0]-tc))[1]; zz=ec+z[1]
        s.k.paso(zz)
        if not s.k.i: return 0.
        e=s.k.th+s.L*s.k.w-enc; zm=2*PX; e=math.copysign(max(abs(e)-zm,0),e)
        ref=s.ff*s.k.w+s.Kth*e; ev=ref-s.vw;s.xi+=TS*ev;u=ref+s.Kp*ev+s.Ki*s.xi
        l=min(max(u,s.u-s.aM*TS),s.u+s.aM*TS);l=min(max(l,-wmax),wmax)
        if l!=u: s.xi-=TS*ev
        s.u=l;return l
def res(o,t0=4):
    s=o[:,0]>t0;e=np.degrees(o[s,1]);w=o[s,2];x=w-w.mean();f=np.fft.rfftfreq(len(x),TS);P=abs(np.fft.rfft(x*np.hanning(len(x))))
    return "err RMS %6.2f max %6.2f | w max %.2f std %.2f | frec %.2f Hz"%(math.sqrt((e**2).mean()),abs(e).max(),abs(w).max(),w.std(),f[np.argmax(P)] if w.std()>.02 else 0)
quieto=lambda t: math.radians(12)
lento=lambda t: math.radians(15)*math.sin(2*math.pi*t/5)
if __name__=="__main__":
    print("== latencia real (encoder correcto), avion QUIETO a 12 grados")
    for L in (.03,.05,.07,.09,.12): print(L,res(sim(Actual(),quieto,Lr=L)))
    print("== escala del encoder respecto del eje real, L=0.07")
    for e in (-1,.5,.7,.8,.9,1.1,1.25,1.4,1.7,2): print(e,res(sim(Actual(),quieto,escala=e)), "| coherente motor:",res(sim(Actual(),quieto,escala=e,gm=1/e)))
    print("== retardo/flexibilidad mecanica"); 
    for tau in (.03,.06,.1,.2): print(tau,res(sim(Actual(),quieto,tau=tau)))
    print("== juego mecanico")
    for j in (.5,1,2,4): print(j,"grados",res(sim(Actual(),quieto,juego=math.radians(j))))
    print("== sin compensacion de latencia"); print(res(sim(Actual(L=0.),quieto)))
