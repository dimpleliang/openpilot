"""Turn-signal detection for radar-framed vehicles (display only). numpy only.

route(radar class, width, ground speed) -> 'car' | 'large' | 'scooter' | None (pedestrians and unknown things: nothing).
CarDetector.step(t, P, Lamp, d) and ScooterDetector.step(t, S) take one picture each camera frame (20 a second) and
return None or (side, kind): side 0 left / 1 right, kind 'first' (one strong flash), 'confirmed' (a repeat with a
flasher's rhythm at the same place on the vehicle) or 'hazard' (both sides together). One instance per tracked vehicle;
a gap of more than 0.13 s starts it afresh. The pictures are made by ars510_patch.py.

Worked out on recordings of this car (115 motorway, 86 town, 131 stop-and-go one-minute segments, December 2026) and
checked against 136 car and 32 scooter cases looked at by eye: motorway 31 of 32 real signals kept and 0 of 5 false ones,
town 17 of 19 and 0 of 7, scooters 8 of 11 and 0 of 16, no event on the wrong side. Not yet checked on other drives.
Revision 7 (cars): a first flash is now reported for 73 % of the confirmed signals instead of 34 %, about 0.15 s after the
lamp's rise; 154 confirmed episodes instead of 137 on the same recordings, the same two false ones, none on the wrong side.
Scooters since then: the lamp may sit up to 20 px from where it was at the last flash and be on for up to 65 % of the
period (was 15 px and 62.5 %): 10 of 11 instead of 8, still 0 of 16.
The 'large' geometry (lamps higher and wider) found one missed bus but added false events: callers use 'car' for now.
"""
import numpy as np

def route(radar_class, width_m, ground_speed):
    if radar_class==2: return 'car'
    if radar_class==3: return 'large'
    if radar_class==6: return 'scooter'
    v = abs(float(ground_speed)) if ground_speed is not None else 0.
    if radar_class==4 and 5.6<v<np.inf: return 'scooter'
    if radar_class in (1,5) and width_m is not None and 0<width_m<=1 and 2<=v<np.inf:
        return 'scooter'

D0,D1 = np.arange(26,40),np.arange(34,46)
W0,W1 = 1/(1+.012*(D0-31)**2),1/(1+.012*(D1-40)**2)
PR = 1+.0005*(np.arange(41)-20)**2
N,windows = np.count_nonzero,np.lib.stride_tricks.sliding_window_view
def body(p,large):
    D,W,lo,hi = (D1,W1,52,84) if large else (D0,W0,39,55)
    a = p[3:45:3].astype(np.int16).transpose(0,2,1).copy(); w = windows(a,56,axis=2)
    e = abs(w[...,:28:2]-w[...,55:27:-2]).clip(0,50).sum((0,1,3)); c = int((PR*e).argmin())+28
    def red(x):
        v = (p if large else p[8:46])[:,x:x+48,2]; i,j = divmod(int(v.argmax()),48)
        return i,j+x,int(v[i,j])
    (y,x,u),(z,q,v) = red(0),red(48)
    if min(u,v)>=195 and abs(y-z)<=3 and lo<=q-x<=hi: c = (x+q+1)//2
    g = abs(a[...,4:]-a[...,:-4]).clip(0,50).sum((0,1))
    def edge(sign):
        i = c-2+sign*D; s = W*g[i.clip(0,91)]*((i>=0)&(i<92))
        return int(D[s.argmax()]) if s.max() else (40 if large else 30)
    return c+12,edge(-1),edge(1),float(e.min())/588
def score(p):
    y,u,v = p.transpose(2,0,1).astype(np.int16); b,r = 128-u,v-128
    s = np.minimum(y+2*b+r-128,4*(b+r)-80)
    return np.pad(np.minimum(s,2*y-96).clip(0,255).astype('u1'),((4,4),(12,12)))
class Frame:
    __slots__ = ('large','top','t','p','d','l','z','pk','geom','am','count')
    def __init__(self,t,p,l,d,large):
        self.top,bottom = (4,52) if large else (10,50)
        self.t,self.p,self.d,self.large = t,p.copy(),d,large
        self.l = score(p) if l is None else l.copy()
        self.z = self.l[self.top:bottom,12:60],self.l[self.top:bottom,60:108]; self.pk = tuple(int(z.max()) for z in self.z)
        self.geom,self.am,self.count = None,[None,None],[None,None]
    def car(self):
        if self.geom is None: self.geom = body(self.p,self.large)
        return self.geom
    def peak(self,y,x,w=8): return int(self.l[max(0,y-5):y+6,max(0,x-w):x+w+1].max())
    def amber(self,s):
        if self.am[s] is None:
            p = self.p if self.large else self.p[6:46]
            Y,U,V = p[:,48*s:48*s+48].astype(np.int16).transpose(2,0,1); b,r = 128-U,V-128
            ok = (Y>=115)&(r>=7)&(5*r>=2*b)&(2*r<=3*b)&(b>=16)
            self.am[s] = np.where(ok,np.minimum(b,2*b-r),0).astype(np.uint8)
        return self.am[s]
    def patch(self,s,y,x,w=8,h=5):
        j,i = y-self.top,x-12-48*s
        return self.amber(s)[max(0,j-h):j+h+1,max(0,i-w):max(0,i+w+1)]
    def area(self,s,y,x):
        a = self.patch(s,y,x,11,7); return (N(a>=15)+N(a>=21))*.5
    def broad(self,s):
        if self.count[s] is None: self.count[s] = .5*(N(self.amber(s)>=15)+N(self.amber(s)>=21))
        return self.count[s]
def tails(f,y,c):
    p = f.p[max(0,y-14):y+7].astype(np.int16); r = p[:,:,2]-128-(128-p[:,:,1]).clip(0)//2
    def peak(a): return windows(a.max(1),5).max(1)
    a,b,d,e = (56,34,10,32) if f.large else (44,26,2,20)
    z = np.minimum(peak(r[:,max(0,c-a):c-b]),peak(r[:,c+d:c+e]))
    pair = int(z.max())
    return pair,min(pair,pair-int(np.median(r[:,c-22:c-2]))-4),max(0,y-14)+6+int(z.argmax())
def central(f,y):
    red = f.p[max(24,y+1):,:,2]>=180
    def mass(i): return N(red[:,i:i+20])
    return mass(38)>max(10,(mass(14)+mass(62))//2)
def energy(f,y,x,w=0):
    p = f.p[max(0,y-10-w):y+3+w,max(0,x-21-w):max(0,x-2+w)]
    if p.size<12: return 0,0,0
    Y,U,V = p.astype(np.int16).transpose(2,0,1); b,r = 128-U,V-128
    a = np.minimum(np.minimum(b,2*b-r),np.minimum(2*r,Y-85)).clip(0)
    return np.partition(a.ravel(),-4)[-4:].sum()/4,int((a-15).clip(0).sum()),int(Y.max())
def bright(h,s,y,x,c,dx,dX,t):
    if abs(dx-dX)>5 or central(h[3],y) or y>45: return False
    on,j = h[3:],2*c-1-x; pair = min(tails(f,y,f.car()[0])[1] for f in (h[3],h[5]))
    if pair<.52*t or t<18 and dx>26: return False
    pk = sorted(f.peak(y,x) for f in on)[1]
    base,e,Y = map(max,zip(*(energy(f,y,x,3) for f in h[:2])))
    q,a,z = (sorted(v)[1] for v in zip(*(energy(f,y,x) for f in on)))
    mirror = [energy(f,y,j,3) for f in on]; b,o,v = (sorted(v)[-2] for v in zip(*mirror))
    if v>max(165,max(energy(f,y,j,2)[2] for f in h[:2])+35): return False
    rise = pk-max(f.peak(y,x,14) for f in h[:2]); opp = sorted(f.peak(y,j,14) for f in on)[-2]
    if min(pair,t)<14 and (a<160 or opp>=90 or q<34): return False
    if q<32 and min(t,pair)<25 or max(mirror)[0]>max(.70*q,32) and (a<320 or dx>25 and a<500): return False
    if min(t,pair)>=22 and pk>=200 and rise>=70 and q>=max(base+12,38) and pk-opp>=60: return True
    if max(f.broad(1-s) for f in on)>20 and a<900 or q<base+12 and e>350: return False
    if q<34 and dx>=28 or dx<18 and opp>=210 and a<850 or opp>205 and b>.65*q and a<310: return False
    return (q>=max(21,base+6) and rise>=30 and pk>=max(120,opp+52) and a>=1.7*o
            and (a>65 or pk>=185 or h[3].d>=50) and (y>=20 or z>=Y-10)
            or dx>=17 and q>=max(40,base+8) and a>max(135,1.6*e,2*o)
            and (z>=Y+22 or a-e>=245) and max(f.broad(1-s) for f in on)<=14)
class Pulse:
    def __init__(self,f,s,y,x,dx,lo,hi,wide,strong):
        self.t,self.side,self.y,self.x,self.dx = f.t,s,y,x,dx
        self.wide,self.strong,self.sent,self.extra = wide,strong,False,False
        self.rise,self.thr = hi-lo,lo+.43*(hi-lo); self.dy = self.off = self.end = None
        _,level,ref = tails(f,y,f.car()[0])
        if level>=18: self.dy = y-ref
    def update(self,f):
        if self.end is not None: return
        v = f.area(int(self.x>=60),self.y,self.x) if self.wide else f.peak(self.y,self.x,11)
        if v>=self.thr: self.off = None
        elif self.off is None: self.off = f.t
        elif f.t-self.off>=.04: self.end = self.off
    def repeats(self,p):
        if p is None or p.side!=self.side or p.end is None: return False
        dt = self.t-p.t
        reg = self.dy is not None and p.dy is not None and abs(self.dy-p.dy)<=8
        return (.47<=dt<=1.05 and max(.14,.20*dt)<=p.end-p.t<=.77*dt
                and (reg or abs(self.y-p.y)<=(11 if self.wide and p.wide else 8))
                and abs(self.dx-p.dx)<=8 and abs(self.x-p.x)<=16)
def rear(h,s,y,x,wide):
    a,b,_,f,g,k = h[:6]; (c,l,r,e),(C,L,R,E) = f.car(),k.car()
    if wide:
        ii = np.nonzero(k.patch(s,y,x,10,7)>=18)[1]
        if not ii.size: return
        X = max(x-10,12+48*s)+float(ii.mean())
    else: X = x-10+int(k.l[max(0,y-5):y+6,x-10:x+11].argmax())%21
    if wide and f.area(s,y,x)>=15:
        ca,cb = a.car()[0],b.car()[0]
        if (abs(ca-cb)<=5 and max(a.car()[3],b.car()[3])<=13
                and min(tails(a,y,ca)[0],tails(b,y,cb)[0])>=24):
            c = C = (ca+cb+1)//2; (l,r,e),(L,R,E) = a.car()[1:],b.car()[1:]
    dx,dX = (x-c+.5)*(2*s-1),(X-C+.5)*(2*s-1)
    near,far,margin = (18,43,2) if f.large else (11,32,1)
    if not wide and f.d>=45 and dx<=30: margin = 3
    if abs(dx-dX)>10 or not near<=dx<=min(far,(r if s else l)+margin): return
    if not near<=dX<=min(far,(R if s else L)+margin): return
    e = max(e,E); t = max([0]+[tails(u,y,u.car()[0])[1] for u in (a,b) if abs(u.car()[0]-c)<=10])
    if t<18 and not (e<=10 and t>=9 or f.d>=65 and e<=8 and t>=4): return
    if e>18 or e>14 and t<36 or dx>28 and t<16 and f.d<65: return
    if central(a,y) and central(b,y): return
    a1,a2 = tails(f,y,c)[1],tails(k,y,C)[1]
    if (min(a1,a2)<9 if f.d<65 else max(a1,a2)<4) or max(a1,a2)*2<t: return
    return c,dx,dX,t
def validate(h,s,y,x,lo,hi,wide):
    a,b,_,f,g,k = h[:6]
    v = [int(u.patch(s,y,x).max()) for u in h[3:]]; q,z = sorted(v)[-2:]
    if v[0]<12 or q<18: return
    off = max(int(u.patch(s,y,x,11,7).max()) for u in (a,b))
    if z<max(24,off+10) or q<off+5:
        clipped = min(a.peak(y,x,12),b.peak(y,x,12))>=252
        if not (wide and (lo<=5 or clipped) and hi-lo>=16 and q>=42): return
    if not (geom:=rear(h,s,y,x,wide)): return
    c,dx,dX,t = geom; p = a.p[::3,::3]
    if p[:,:,0].mean()<55 and p[:,:,1].mean()<120:
        if not (wide and hi-lo>=20 and t>=50 and q>=48 and dx>=16): return
    Y,U,V = a.p[5:46,max(0,c-42):c+18].astype(np.int16).transpose(2,0,1); B,R = 128-U,V-128
    paint = (B>=20)&(R>=5)&(R<=1.5*B)&(Y>=65)
    if (yellow:=N(paint)>=80):
        if dx>26 and N((B>18)&(R>17)&(R<58))>65: return
        ref = np.minimum(B,2*B-R)[paint]; j = -(len(ref)//10); level = int(np.partition(ref,j)[j])
        if q<max(level+8,off+5) or z<max(level+12,off+10): return
        if max(u.p[max(0,y-9):y+2,max(0,x-19):x-4,0].max() for u in (f,g,k))<180: return
    near,far = (22,39) if f.large else (12,27)
    strong = (not wide and not yellow and t>=16 and min(hi,k.peak(y,x))-lo>=70
              and q>=33 and near<=dx<=far and dX<=far and hi>=145 and h[-1].peak(y,x,10)>=lo+45
              and max(u.l[max(0,y-13):y+14,x-12:x+13].max() for u in (a,b))<hi-40)
    if strong: strong = tails(k,y,k.car()[0])[1]>=16 and not central(f,y) and (dx>=16 or q>=55)
    if f.large and (dx<30 or y>24 or t<25 or q<45): return
    u = Pulse(f,s,y,x,dx,lo,hi,wide,strong)
    u.extra = (not yellow or hi-lo>=78 and q>=45) and bright(h,s,y,x,c,dx,dX,t)
    if f.large and t<38: u.strong = u.extra = False
    return u
def burst(h,s):
    a,b,_,f,g,k = h[:6]
    if f.pk[s]<130 or N(f.z[s]>=112)<7: return
    n = f.broad(s)
    if n<5.5 or n<max(a.broad(s),b.broad(s))+4: return
    yy,xx = np.nonzero(f.amber(s)>=18)
    if not yy.size: return
    y,x = int(yy.mean()+.5)+f.top,int(xx.mean()+.5)+12+48*s
    hi = f.area(s,y,x); lo = max(a.area(s,y,x),b.area(s,y,x))
    if not max(.60*n,5.5,lo+4.5,1.55*lo)<=hi<=200 or min(g.area(s,y,x),k.area(s,y,x))<lo+4: return
    return validate(h,s,y,x,lo,hi,True)
def spot(h,s):
    a,b,_,f,g,k = h[:6]; hi = f.pk[s]
    if min(hi,g.pk[s],k.pk[s])<88: return
    y,x = divmod(int(f.z[s].argmax()),48); y,x = y+f.top,x+12+48*s
    lo = max(42,a.peak(y,x,12),b.peak(y,x,12))
    if hi-lo<29 or min(g.peak(y,x),k.peak(y,x))<lo+23: return
    cut = lo+.6*(hi-lo); area = N(f.z[s]>=cut)
    if area>90 or 2*N(f.l[y-4:y+5,x-7:x+8]>=cut)<area: return
    return validate(h,s,y,x,lo,hi,False)
def candidate(h,s):
    return u if (u:=burst(h,s)) and u.rise>=20 else spot(h,s) or u
def veto(h,u):
    s,y,x = u.side,u.y,u.x; c = int(x+.5-(2*s-1)*u.dx)
    near,far = (16,46) if h[0].large else (10,34)
    cols = slice(max(0,c-far),c-near) if s else slice(c+near,c+far)
    if u.wide and u.rise>=24 and h[0].p[::3,::3,0].mean()<65:
        def core(f,i): return N(f.p[max(0,y-13):y+6,max(0,i-23):i,0]>=230)
        j = 2*c-1-x
        if min(tails(f,y,c)[0] for f in h[:2])>=55 and min(core(f,x) for f in h[3:6])>=20:
            return max(core(f,j) for f in h[3:])>=5 or max(f.area(1-s,y,j) for f in h[3:])>=.6*u.rise
    if u.strong and any(f.l[max(0,y-10):y+11,cols].max()>=165 for f in h[3:]): u.strong = False
    if not u.wide:
        j = 2*c-1-x
        def hue(f): return int(f.patch(1-s,y,j,11,7).max(initial=0))
        b = min(hue(h[0]),hue(h[1]))
        if sum(hue(f)>=max(33,b+10) for f in h[3:])>=2: return True
    def red(f):
        p = f.p[max(0,y-12):y+5,max(0,cols.start-12):cols.stop-12]
        return N((p[:,:,2]>=180)&(p[:,:,0]>=95))
    def amber(f):
        o,row = 12+48*(1-s),y-f.top
        return N(f.amber(1-s)[max(0,row-8):row+9,max(0,cols.start-o):max(0,cols.stop-o)]>=18)
    def pk(f): return int(f.l[max(0,y-5):y+6,cols].max())
    for fn,n,r,k in ((red,10,.6,3),(amber,4,.5,2)):
        b = max(fn(h[0]),fn(h[1]))
        if sum(fn(f)>=b+max(n,b*r) for f in h[3:])>=k: return True
    b = max(45,pk(h[0]),pk(h[1]))
    return sum(pk(f)>=b+max(32,45 if u.wide else .45*u.rise) for f in h[3:])>=2
def clipped(head,p):
    # Match two falling edges when the track begins mid-flash.
    if len(head)<3 or p.t-head[0].t>1 or not .20<=p.end-p.t<=.51: return False
    for i,f in enumerate(head):
        if energy(f,p.y,p.x,3)[0]<32: break
        if energy(f,p.y,round(p.x-2*(2*p.side-1)*p.dx),3)[0]>30: return False
    else: return False
    return (i>=2 and .21<=p.t-f.t<=.51 and .48<=p.end-f.t<=1.02
            and all(energy(g,p.y,p.x,3)[0]<32 for g in head[i:] if g.t<p.t-.08))
def retry(h,p):
    s,x,y = p.side,p.x,p.y
    if max(energy(f,y,x,9)[0] for f in h[:2])>14 or min(energy(f,y,x,9)[0] for f in h[3:])<25: return
    hi = min(int(g.l[max(0,y-17):y+18,x-12:x+13].max()) for g in h[3:])
    c = int(x+.5-(2*s-1)*p.dx)
    if max(energy(g,y,2*c-1-x,9)[0] for g in h[3:])>18: return
    if hi<165 or max(tails(g,y,g.car()[0])[1] for g in h[4:])<18: return
    return Pulse(h[3],s,y,x,p.dx,0,hi,False,False)
class CarDetector:
    def __init__(self,profile='car'):
        if profile not in ('car','large'): raise ValueError(profile)
        self.large = profile=='large'
        self.h,self.head,self.last,self.mute = [],[],None,-np.inf
    def step(self,t,P,Lamp,d):
        t,h = float(t),self.h
        if h and not 0<t-h[-1].t<=.13:
            h.clear(); self.head,self.last,self.mute = [],None,-np.inf
        if len(h)==7: h.pop(0)
        h.append(Frame(t,P,Lamp,d,False))
        if self.head is not None:
            if len(self.head)<10: self.head.append(h[-1])
            elif t-self.head[0].t>1.8: self.head = None
        if len(h)<5: return
        if len(h)<7: h = h[:2]+h[1:]
        f,prev = h[3],self.last
        if prev is not None:
            closing = prev.end is None; prev.update(f)
            if (closing and prev.end and prev.strong and prev.side<2 and not prev.sent
                    and self.head and clipped(self.head,prev)):
                prev.sent = True; return prev.side,'confirmed'
            if f.t-prev.t<.38: return
        l,r = (candidate(h,0),candidate(h,1)) if len(h)==7 else (None,None)
        if self.large and len(h)==7 and not (l or r) and f.l[4:26,12:108].max()>=150:
            b = [Frame(v.t,v.p,v.l,v.d,True) for v in h]
            l,r = candidate(b,0),candidate(b,1)
            if l or r: h = b
        u = l or r
        if (not u and prev and not prev.sent and prev.strong and prev.side<2 and prev.end
                and .55<=f.t-prev.t<=.85 and .18<=prev.end-prev.t<=.47):
            u = retry(h,prev)
        if not u:
            if prev and f.t-prev.t<=1.15 or t<=self.mute: return
            b = self.h[-6:] if len(self.h)>=6 else h; l,r = b[3].pk
            if max(l,r)<155 or min(l,r)>140: return
            u = spot(b,int(r>l))
            if not u or veto(b,u) or not u.strong or not u.extra and (u.dy is None or abs(u.dy)>5): return
        elif l and r:
            self.mute = f.t+1.05
            if abs(l.y-r.y)>5: return
            u.side = 2
        elif f.t<=self.mute or veto(h,u): return
        if u.side<2: u.strong = u.strong or u.extra
        self.last = u
        if u.repeats(prev):
            u.sent = True
            if u.side<2: return u.side,'confirmed'
            if not prev.sent: return 0,'hazard'
        elif u.side<2 and u.strong and (not prev or f.t-prev.t>1.15 or not (prev.sent or prev.strong)
                or prev.side==u.side and f.t-prev.t>.95):
            return u.side,'first'
def detect3(t,P,Lamp,d,profile='car'):
    det = CarDetector(profile)
    return [(i,*e) for i,x in enumerate(t)
            if (e:=det.step(x,P[i],None if Lamp is None else Lamp[i],d[i]))]

def _yuv(p):
    b,g,r = p.transpose(2,0,1).astype(np.int16)
    y = (15*b + 75*g + 38*r + 64) >> 7
    return y, ((y-b)*63)>>7, ((r-y)*112)>>7

class ScooterDetector:
    def __init__(self,size=128):
        self.scale = k = size/128
        self.top,self.bottom,self.left,self.right = [round(i*k) for i in (36,122,8,120)]
        x = (np.arange(self.left,self.right)+.5)/k-64
        y = np.arange(self.top,self.bottom,2)/k-82
        self.bias = (x*x/85+y[:,None]**2/120).astype(np.int16)
        self.rad,self.rx,self.ry = [round(i*k) for i in (32,16,10)]
        self.reset()
    def reset(self):
        self.run,self.prev,self.last,self.start,self.off = [],None,None,None,None
        self.invalid = self.block = 0
    def feature(self,p):
        q = p[self.top:self.bottom:2,self.left:self.right]
        b,g,r = q.transpose(2,0,1).astype(np.int16)
        red = (35*r-42*g+7*b)>>6
        h,w = divmod(int((red-self.bias).argmax()),red.shape[1])
        if red[h,w]<50: return
        w,h = self.left+w,self.top+2*h
        j,i = max(0,w-self.rad),max(0,h-self.rad)
        y,u,v = _yuv(p[i:h+self.rad,j:w+self.rad])
        a,b = max(h-i-self.ry,0),max(w-j-self.rx,0)
        win = np.s_[a:h-i+self.ry+1,b:w-j+self.rx+1]
        yy,xx = np.nonzero((v[win]-(u[win]>>1)>=55)&(y[win]+v[win]>=125))
        k = self.scale
        if len(xx)<9*k*k: return
        x,z = xx.mean()+b,yy.mean()+a
        if not 14*k<=x+j+.5<=114*k: return
        yy,xx = np.nonzero((y>=140)&(u>=35)&(v>=8)&(v<=u))
        if not len(xx): return 0
        dx,dy = (xx-x)/k,(yy-z)/k
        mask = (abs(dy)<=13)&(abs(dx)<=23)
        L,R = mask&(dx<=-5),mask&(dx>=5)
        l,r = N(L),N(R)
        if max(l,r)<8*k*k: return 0
        if min(l,r)*3>=max(l,r): return -1
        side = int(r>l)
        m = R if side else L
        ex,ey = dx[m],dy[m]
        X,Y = float(ex.mean()),float(ey.mean())
        if not (6<=abs(X)<=20 and abs(Y)<=8 and np.ptp(ex)<=13 and np.ptp(ey)<=16): return
        return side,X,Y,(x+j)/k,(z+i)/k,max(l,r)/(k*k),y[yy[m],xx[m]].mean()

    def step(self,t,S):
        t = float(t)
        if S.shape[0]!=128*self.scale: self.__init__(S.shape[0])
        if self.last is None or not 0<t-self.last<=.13:
            self.reset()
            self.start = t
        self.last,f = t,self.feature(S)
        if f is None or f == -1:
            self.off,self.invalid = None,self.invalid+1
            if f==-1: self.block = 1
            if f==-1 or self.invalid>=3: self.run,self.prev = [],None
            return
        self.invalid = 0
        if f:
            self.off = None
            if self.block: return
            if (self.run and f[0]!=self.run[-1][1]) or len(self.run)>=14:
                self.run,self.prev,self.block = [],None,1
                return
            self.run.append((t,*f))
            return
        if self.off is None:
            self.off = t
            return
        self.block = 0
        if not self.run: return
        run,self.run = self.run,[]
        on,side = run[0][:2]
        off,dur,partial = self.off,self.off-on,on==self.start
        if len(run)<(3 if partial else 5) or not (.12<=dur<=.62 and len(run)>=16*dur): return
        s = np.array(run)[:,2:]
        dx,dy,x,y,area,level = np.median(s,axis=0)
        if level<180 or N((abs(s[:,0]-dx)<=4)&(abs(s[:,1]-dy)<=6))<.8*len(run): return
        prev,self.prev = self.prev,(on,off,side,dx,dy,x,y,partial)
        if prev:
            a,b,d,X,Y,c,r,clip = prev
            dt = off-b if clip else on-a
            if (d==side and .48<=dt<=1.05 and .35*dt<=on-b<=.62
                and .27*dt<=dur<=.65*dt and b-a<=.65*dt
                and abs(dx-X)<=4 and abs(dy-Y)<=5 and abs(x-c)<=20 and abs(y-r)<=20):
                return side,'confirmed'
            if on-b<=1.05: return
        if not partial and abs(dx)>=10 and .23<=dur<=.41 and area>=20: return side,'first'
def detect_scooter(t,S):
    det = ScooterDetector()
    return [(i,*e) for i,x in enumerate(t) if (e:=det.step(x,S[i]))]
