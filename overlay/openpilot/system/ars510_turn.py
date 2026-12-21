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
Revision 12 (cars and lorries): a second look at every arrow before it is shown (the lamp must sit at the height of the
vehicle's own rear lamps and inside its body; a rise that looks like braking waits until the lamp goes off again), and a
slower "rhythm" test that finds dim, glaring or distant signals over two or three flashes. Checked on a larger set: every
followed vehicle of the same day's 334 minutes including the lead in my own lane (615 vehicle-minutes), 1,190 labelled
events. Shown arrows that were real / not real: 286 / 45 before, 317 / 11 now; on the half of the labels that was kept
away from tuning 98 / 20 before, 110 / 10 now. 16 real signals shown before are no longer shown, 40 new ones are.
"faint" events are returned for the log only and are not displayed.
Revision 14: at close range a steadily lit brake lamp could cross the amber colour test as the picture moved, and two
arrows appeared on the car directly ahead at 6-9 m. Every arrow on a car now also needs light that the lamp's steady
state does not have, measured in the plain picture on that corner while the other corner and the high-mount lamp stay as
they were. Steady-lamp pictures shifted by up to 3 px and brightened or darkened by 10 % give no arrow in 2,054 trials
(revision 12: 11). Also finds more dim, low-mounted and glaring signals. On the 1,200 labelled events: arrows that were
real / not real 317 / 11 -> 337 / 10; on the half kept away from tuning 110 / 10 -> 114 / 9; no real signal lost.
An optional argument `others` (where neighbouring vehicles are in the picture) exists but is not used yet.
Revision 18: the steadily lit red area of each side is remembered; amber or bright growth beside it counts as evidence even
while the brake lamp itself is saturated (a car braking and signalling at once), and a few missing pictures are treated
as unknown instead of as "lamp off". Same labelled results as revision 14 (337 real / 10 not real arrows; 114 / 9 on the
labels kept away from tuning), one more real signal found there, signalled lane changes seen by radar 98 -> 101 of 111,
no more disagreement under +-1 pixel-value noise than before (59 vs 61), no arrow on steady lamps under picture jitter.
Revision 22: a signal flashing while the brake lamps are lit. Two additions, both needing the other corner and the
high-mount lamp to stay as they are: the changing warm light beside a lit red lamp over two flash cycles (the lamp's peak
can stay saturated all the time), and a faster "pulse train" of three compact amber crests with troughs between them.
Developed on a public set this module had never seen (UC Merced Vehicle Rear Signal, 655 hand-cropped daytime sequences
turned into the same two pictures) and judged on this car's recordings. Public set, shown / sequences: signal with brake
22 -> 52 of 94, without brake 95 -> 97 of 137, arrows on the 405 sequences without a signal 0 -> 0. This car, random
3.5 s windows of followed vehicles labelled by eye: 197 -> 205 of 250 signals shown, none lost, none on the wrong side;
windows without a signal that show an arrow 19 -> 20 of 2,985 (the new one is a neighbour's flash). Steady-lamp jitter
trials still give no arrow.
Revision 23: the flash's light growth is measured over the strongest 4, 8 and 16 pixels instead of 8 only (a small emitter
was diluted, a large saturated one hid its flashing rim); a signal on a vehicle whose tail lamps are not lit no longer
needs a red lamp pair when its rear outline is steady between the flashes; a flashing blob must belong to this vehicle's
own pair of lamp housings, which removes an arrow that came from the neighbouring vehicle's signal; the search for the
housings no longer prefers one side (one arrow appeared on a mirrored picture before). Public set: 149 -> 160 of 231
signals shown (with brake 52 -> 57 of 94, without 97 -> 103 of 137), still no arrow on the 405 sequences without a signal,
mirrored or not. This car: the same 205 of 250 signal windows, windows without a signal that show an arrow 20 -> 19
of 2,985.
Revision 24: besides the rhythm of the whole lamp, single rising and falling edges of the flash are measured (three
matching edges with a return to the dark level between them confirm), which finds signals whose flash shape is imperfect.
Revision 25: a small amber spot above and outside the vehicle's own red lamp housing has to repeat before an arrow is
shown (2026-12-21 on the road: the signal of a car further ahead, half hidden, flashed beside the left lamp of the car
directly in front and gave it a "left" arrow), and an apparent falling edge while the opposite lamp moves in the picture
is no first flash (a lamp hidden and uncovered by something passing). Public set: 160 -> 168 of 231 signals shown, no
arrow on the 405 sequences without a signal, mirrored or not, and the one wrong-side arrow there is gone. This car: the
same 205 of 250 signal windows and 19 of 2,985 windows without a signal; the road case above is silent, the arrows on the
vehicles around it stay.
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

D0,D1 = np.arange(26,40),np.arange(34,46); W0,W1 = 1/(1+.012*(D0-31)**2),1/(1+.012*(D1-40)**2)
PR = 1+.0005*(np.arange(41)-20)**2; N,windows = np.count_nonzero,np.lib.stride_tricks.sliding_window_view
def body(p,large,far=False):
    D,W,lo,hi = (D1,W1,52,84) if large else (D0,W0,39,55)
    a = p[3:45:3].astype(np.int16).transpose(0,2,1).copy(); w = windows(a,56,axis=2)
    e = abs(w[...,:28:2]-w[...,55:27:-2]).clip(0,50).sum((0,1,3)); c = int((PR*e).argmin())+28
    def red(x):
        v = (p if large else p[8:46])[:,x:x+48,2]; i,j = divmod(int(v.argmax()),48); return i,j+x,int(v[i,j])
    (y,x,u),(z,q,v) = red(0),red(48)
    if min(u,v)>=(160 if far else 200) and abs(y-z)<=3 and lo<=q-x<=hi: c = (x+q+1)//2
    g = abs(a[...,4:]-a[...,:-4]).clip(0,50).sum((0,1))
    def edge(sign):
        i = c-2+sign*D; s = W*g[i.clip(0,91)]*((i>=0)&(i<92)); return int(D[s.argmax()]) if s.max() else (40 if large else 30)
    return c+12,edge(-1),edge(1),float(e.min())/588
def score(p):
    y,u,v = p.transpose(2,0,1).astype(np.int16); b,r = 128-u,v-128; s = np.minimum(y+2*b+r-128,4*(b+r)-80)
    return np.pad(np.minimum(s,2*y-96).clip(0,255).astype('u1'),((4,4),(12,12)))
# Compute the shared colour tests once. Bits 0..7 hold the original
# amber strength. The upper bits select steady red, normal and gold
# cores, and bright pixels. Keep the Y and UV cutoffs independent.
_RED, _CORE, _GOLD, _HOT = 256,512,1024,2048
def _uv(u,v):
    b,r = 128-u,v-128
    ok = (r>=7)&(5*r>=2*b)&(2*r<=3*b)&(b>=16)
    strength = np.where(ok,np.minimum(b,2*b-r),0).astype(np.uint16)
    normal = (b>=32)&(r>=12)&(20*r<=23*b)
    gold = (b>=45)&(r>=5)&(4*r<=3*b)
    return strength | ((v>=168)*_RED) | (normal*_CORE) | (gold*_GOLD) | _HOT
def _luma(y):
    return ((y>=115)*255) | ((y>=55)*_RED) | ((y>=160)*_CORE) | ((y>=180)*_GOLD) | ((y>230)*_HOT)
def _tables():
    v,u = np.ogrid[:256,:256]
    return _uv(u,v).astype(np.uint16).ravel(),_luma(v[:,0]).astype(np.uint16)
_UV, _Y = _tables()
def _colours(p):
    if p.dtype==np.uint8:
        # Pixel order is Y,U,V. Interpret the last two bytes as U+256*V.
        return _UV[p[:,:,1:].view('<u2')[:,:,0]] & _Y[p[:,:,0]]
    y,u,v = p.astype(np.int16).transpose(2,0,1)
    return (_uv(u,v)&_luma(y)).astype(np.uint16)
class Frame:
    __slots__ = ('large','top','t','p','d','l','z','pk','geom','am','count','mask','others')
    def __init__(self,t,p,l,d,large):
        self.top,bottom = (4,52) if large else (10,50); self.t,self.p,self.d,self.large = t,p.copy(),d,large
        self.l = score(p) if l is None else l.copy()
        self.z = self.l[self.top:bottom,12:60],self.l[self.top:bottom,60:108]; self.pk = tuple(int(z.max()) for z in self.z)
        self.others = ()
        self.mask = _colours(self.p)
        # Casting to a byte extracts the low eight bits for each fixed half.
        strength = self.mask if large else self.mask[6:46]
        self.am = strength.reshape(-1,2,48).transpose(1,0,2).astype(np.uint8,order='C')
        self.geom,self.count = None,[None,None]
    def car(self):
        if self.geom is None: self.geom = body(self.p,self.large,self.d>=55 and not self.large)
        return self.geom
    def peak(self,y,x,w=8): return int(self.l[max(0,y-5):y+6,max(0,x-w):x+w+1].max())
    def amber(self,s): return self.am[s]
    def patch(self,s,y,x,w=8,h=5):
        j,i = y-self.top,x-12-48*s; return self.amber(s)[max(0,j-h):j+h+1,max(0,i-w):i+w+1]
    def area(self,s,y,x): a = self.patch(s,y,x,11,7); return (N(a>=15)+N(a>=21))*.5
    def broad(self,s):
        if self.count[s] is None: self.count[s] = .5*(N(self.amber(s)>=15)+N(self.amber(s)>=21))
        return self.count[s]
def tails(f,y,c):
    p = f.p[max(0,y-14):y+7].astype(np.int16); r = p[:,:,2]-128-(128-p[:,:,1]).clip(0)//2
    def peak(a): return windows(a.max(1),5).max(1)
    a,b,d,e = (56,34,10,32) if f.large else (44,26,2,20)
    z = np.minimum(peak(r[:,max(0,c-a):c-b]),peak(r[:,c+d:c+e])); pair = int(z.max())
    return pair,min(pair,pair-int(np.median(r[:,c-22:c-2]))-4),max(0,y-14)+6+int(z.argmax())
def central(f,y):
    red = f.p[max(24,y+1):,:,2]>=180
    def mass(i): return N(red[:,i:i+20])
    return mass(38)>max(10,(mass(14)+mass(62))//2)
def energy(f,y,x,w=0):
    p = f.p[max(0,y-10-w):y+3+w,max(0,x-21-w):max(0,x-2+w)]
    if p.size<12: return 0,0,0
    Y,U,V = p.astype(np.int16).transpose(2,0,1); b,r = 128-U,V-128; a = np.minimum(np.minimum(b,2*b-r),np.minimum(2*r,Y-85)).clip(0)
    return np.partition(a.ravel(),-4)[-4:].sum()/4,int((a-15).clip(0).sum()),int(Y.max())
def bright(h,s,y,x,c,dx,dX,t):
    if abs(dx-dX)>(5 if t<28 else 8) or central(h[3],y) or y>45: return False
    on,j = h[3:],2*c-1-x; pair = sorted(tails(f,y,f.car()[0])[1] for f in on)[1]
    if pair<.48*t or t<18 and dx>27: return False
    pk = sorted(f.peak(y,x) for f in on)[1]; base,e,Y = map(max,zip(*(energy(f,y,x,3) for f in h[:2])))
    q,a,z = (sorted(v)[1] for v in zip(*(energy(f,y,x) for f in on)))
    mirror = [energy(f,y,j,3) for f in on]; b,o,v = (sorted(v)[-2] for v in zip(*mirror))
    if v>max(165,max(energy(f,y,j,2)[2] for f in h[:2])+32): return False
    rise = pk-max(f.peak(y,x,14) for f in h[:2]); opp = sorted(f.peak(y,j,14) for f in on)[-2]
    if min(pair,t)<14 and (a<160 or opp>=90 or q<34): return False
    if q<30 and min(t,pair)<25 or max(mirror)[0]>max(.70*q,32) and (a<320 or dx>25 and a<500): return False
    if h[3].d>=50 and min(t,pair)>=40 and q>=max(19,base+9) and rise>=80 and pk-opp>=60: return True
    if dx>27 and t<32 and h[3].d<50: return False
    if min(t,pair)>=22 and pk>=200 and rise>=70 and q>=max(base+12,38) and pk-opp>=60: return True
    if max(f.broad(1-s) for f in on)>20 and a<900 or q<base+12 and e>350: return False
    if rise<75 and h[-1].peak(y,x)<pk-45 and (a<150 or dx>27 and pk>215): return False
    if q<34 and dx>=28 or dx<18 and opp>=210 and a<960 or opp>205 and b>.65*q and a<310: return False
    return (q>=max(25,base+6) and rise>=30 and pk>=max(117,opp+48) and a>=1.7*o and (a>65 or pk>=185 or h[3].d>=50) and (y>=20 or z>=Y-10)
            or dx>=15 and q>=max(40,base+8) and a>max(120,1.6*e,2*o) and (z>=Y+22 or a-e>=245) and max(f.broad(1-s) for f in on)<=14)
class Pulse:
    def __init__(self,f,s,y,x,dx,lo,hi,wide,strong):
        self.t,self.side,self.y,self.x,self.dx = f.t,s,y,x,dx; self.wide,self.strong,self.sent,self.extra = wide,strong,False,False
        self.glare = self.compact = False; self.rise,self.thr = hi-lo,lo+.43*(hi-lo); self.dy = self.off = self.end = None
        _,level,ref = tails(f,y,f.car()[0])
        if level>=18: self.dy = y-ref
    def update(self,f):
        if self.end is not None: return
        v = f.area(int(self.x>=60),self.y,self.x) if self.wide else f.peak(self.y,self.x,11)
        if v>=self.thr+(1 if self.off is not None else -1): self.off = None
        elif self.off is None: self.off = f.t
        elif f.t-self.off>=.04: self.end = self.off
    def repeats(self,p):
        if p is None or p.side!=self.side or p.end is None: return False
        dt = self.t-p.t; reg = self.dy is not None and p.dy is not None and abs(self.dy-p.dy)<=8
        return (.47<=dt<=1.05 and max(.14,.20*dt)<=p.end-p.t<=.77*dt
                and (reg and abs(self.y-p.y)<=12 or abs(self.y-p.y)<=(11 if self.wide and p.wide else 8))
                and abs(self.dx-p.dx)<=(9 if self.wide and p.strong and abs(self.x-p.x)<=5 else 8) and abs(self.x-p.x)<=16)
def rear(h,s,y,x,wide):
    a,b,_,f,g,k = h[:6]; (c,l,r,e),(C,L,R,E) = f.car(),k.car()
    if wide:
        if not (ii:=np.nonzero(k.patch(s,y,x,10,7)>=18)[1]).size: return
        X = max(x-10,12+48*s)+float(ii.mean())
    else: X = x-10+int(k.l[max(0,y-5):y+6,x-10:x+11].clip(0,253).argmax())%21
    if wide and f.area(s,y,x)>=10:
        ca,cb = a.car()[0],b.car()[0]
        if abs(ca-cb)>8 and tails(a,y,ca)[1]>=70 and tails(b,y,ca)[1]>=70: cb = ca
        small = f.area(s,y,x)<15 and a.p[::3,::3,0].mean()<60 and not f.large
        if (abs(ca-cb)<=8 and (not small or abs(c-C)>3 and abs(ca+cb-2*c)<=12) and max(a.car()[3],b.car()[3])<=13 and min(tails(a,y,ca)[0],tails(b,y,cb)[0])>=24):
            c = C = (ca+cb+1)//2; (l,r,e),(L,R,E) = a.car()[1:],b.car()[1:]
    # A transient symmetry minimum can move just one frame by half a car.
    if not wide and abs(c-C)>.35*PX:
        ca,cb = a.car()[0],b.car()[0]
        if max(abs(ca-C),abs(cb-C))<=.15*PX:
            c = (ca+cb+C+1)//3
    dx,dX = (x-c+.5)*(2*s-1),(X-C+.5)*(2*s-1); near,far,margin = (18,43,2) if f.large else (11,32,1)
    if not wide and f.d>=45 and dx<=30: margin = 3
    if wide and max(e,E)<=7 and f.pk[s]>=245 and abs(dx-dX)<=2 and a.p[::3,::3,0].mean()<60: margin = 2
    if abs(dx-dX)>10 or not near<=dx<=min(far,(r if s else l)+margin): return
    if not near<=dX<=min(far,(R if s else L)+margin): return
    e = max(e,E); t = max([0]+[tails(u,y,u.car()[0])[1] for u in (a,b) if abs(u.car()[0]-c)<=11])
    if t<18 and not (e<=10 and t>=9 or f.d>=65 and e<=8 and t>=4): return
    if e>18 or e>14 and t<36 or dx>28 and t<16 and f.d<65: return
    if central(a,y) and central(b,y): return
    a1,a2 = tails(f,y,c)[1],tails(k,y,C)[1]
    if (min(a1,a2)<9 if f.d<65 else max(a1,a2)<4) or max(a1,a2)*2<t: return
    return c,dx,dX,t
def validate(h,s,y,x,lo,hi,wide):
    a,b,_,f,g,k = h[:6]; v = [int(u.patch(s,y,x).max()) for u in h[3:]]; q,z = sorted(v)[-2:]
    if v[0]<14 or q<19 or f.large and wide and hi-lo<9 and v[0]<40: return
    off = max(int(u.patch(s,y,x,11,7).max()) for u in (a,b))
    if z<max(24,off+10) or q<off+5:
        clipped = min(a.peak(y,x,12),b.peak(y,x,12))>=252
        steady = clipped and min(v)>=55 and q>=65 and (f.large or lo<=4 and max(v.broad(1-s) for v in h[3:])<=10)
        steady = steady and min(v.area(s,y,x) for v in h[3:])>=lo+(7 if f.large else 4)
        if not (wide and (steady or (lo<=5 or clipped) and hi-lo>=13 and q>=42)): return
    if not (geom:=rear(h,s,y,x,wide)): return
    c,dx,dX,t = geom; p = a.p[::3,::3]
    if p[:,:,0].mean()<55 and p[:,:,1].mean()<120 and not (wide and hi-lo>=20 and t>=50 and q>=48 and dx>=16): return
    Y,U,V = a.p[5:46,max(0,c-42):c+18].astype(np.int16).transpose(2,0,1); B,R = 128-U,V-128
    paint = (B>=20)&(R>=5)&(R<=1.5*B)&(Y>=65)
    if (yellow:=N(paint)>=75):
        if not wide and hi-lo<48: return
        if (dx>26 or wide and dx>24) and N((B>18)&(R>17)&(R<58))>65: return
        ref = np.minimum(B,2*B-R)[paint]; j = -(len(ref)//10); level = int(np.partition(ref,j)[j])
        if q<max(level+8,off+5) or z<max(level+12,off+10): return
        if max(u.p[max(0,y-9):y+2,max(0,x-19):x-4,0].max() for u in (f,g,k))<180: return
    near,far = (22,39) if f.large else (12,27)
    strong = (not wide and not yellow and t>=16 and min(hi,k.peak(y,x))-lo>=70 and q>=33 and near<=dx<=far and dX<=far and hi>=145 and h[-1].peak(y,x,10)>=lo+45
              and max(u.l[max(0,y-13):y+14,x-12:x+13].max() for u in (a,b))<hi-40)
    if strong: strong = tails(k,y,k.car()[0])[1]>=16 and not central(f,y) and (dx>=16 or q>=55)
    if f.large and (dx<30 or y>24 or t<25 or q<45): return
    u = Pulse(f,s,y,x,dx,lo,hi,wide,strong)
    # Measure the surroundings before the rise. Clipped peaks carry little contrast.
    dark = wide and (p[:,:,0].mean()<60 or np.median(a.p[max(0,y-18):y+11,max(0,x-30):x+6,0])<55)
    sat = wide and min(v.peak(y,x,12) for v in (a,b))>=252
    u.glare = (dark and y<=43 and t>=60 and q>=55 and f.pk[s]>=230 and (hi-lo>=19 or max(v.broad(1-s) for v in h[3:])<=20))
    u.compact = u.glare or sat and t>=60 and q>=55 and abs(a.car()[0]-b.car()[0])<=6
    surge = (wide and p[:,:,0].mean()<75 and t>=65 and q>=50 and hi-lo>=16 and h[-1].area(s,y,x)>lo+70
             and min(v.area(s,y,x) for v in (g,k))>=lo+45 and max(f.broad(1-s) for f in h[3:])<30)
    u.extra = surge or (not yellow or hi-lo>=78 and q>=45) and bright(h,s,y,x,c,dx,dX,t)
    # A high source beyond the usual first-pulse radius may be
    # above another vehicle. The body axis is a half-pixel boundary:
    # edge() samples one phase of the gradient. For a single elevated
    # flash require support in the reflected phase too. Retain the
    # original pulse for pairing even if promotion fails.
    if u.extra and not f.large and dx>27 and (u.dy or 0)<-.175*PX:
        C,L,R,_ = body(f.p[:,::-1],False,f.d>=55)
        offset = (119.5-x-C)*(1-2*s)
        margin = 3 if not wide and f.d>=45 and offset<=30 else 1
        if not 11<=offset<=min(32,(L if s else R)+margin): u.extra = False
    if f.large and t<38 or wide and hi-lo<12 and abs(a.car()[0]-b.car()[0])>20: u.strong = u.extra = False
    return u
def burst(h,s,m=None):
    a,b,_,f,g,k = h[:6]
    if m is not None: m.update(peak=f.pk[s]-125, normal_peak=f.pk[s]-135, pixels=N(f.z[s]>=112)-7)
    if f.pk[s]<125 or N(f.z[s]>=112)<7: return
    n = f.broad(s); growth = n-max(a.broad(s),b.broad(s))
    if m is not None: m.update(area=n-6, normal_area=n-7, ceiling=125-n, growth=growth-2)
    if n<6 or growth<2: return
    yy,xx = np.nonzero(f.amber(s)>=18)
    if not yy.size: return
    y,x = int(yy.mean()+.5)+f.top,int(xx.mean()+.5)+12+48*s; hi = f.area(s,y,x); lo = max(a.area(s,y,x),b.area(s,y,x))
    margin = hi-max(.57*n,10,lo+8,1.45*lo); hold = min(g.area(s,y,x),k.area(s,y,x))-lo
    if m is not None: m.update(local=hi-.57*n, rise=hi-lo-8, hold=hold-3, margin=margin+3)
    if hi>200 or hold<3: return
    late = h[-1].area(s,y,x)-lo
    if m is not None: m.update(fourth=late-6, glare_fourth=late-3, immediate=margin-2, far_hold=hold-6)
    normal = f.pk[s]>=135 and n<=125 and n>=7 and margin>=-3 and (margin>=2 or late>=6)
    far = f.d>=65 and lo<=2 and hi>=8 and hi>=.75*n and hold>=6 and h[2].area(s,y,x)>=lo+3
    if n>125:
        low,high = sorted(u.peak(y,x,12) for u in (a,b))
        if high<245 or low<245 and h[2].area(s,y,x)<.5*hi: return
    if not (normal or far or f.pk[s]>=230 and hi>=.55*n and hi-lo>=3 and late>=3): return
    if hi-lo<14 and lo>6 and growth<8: return
    u = validate(h,s,y,x,lo,hi,True)
    if u and (normal or far or u.glare and (u.extra or hi-lo>=4)): return u
def spot(h,s,m=None):
    a,b,_,f,g,k = h[:6]; hi = f.pk[s]
    if m is not None: m.update(peak=min(hi,g.pk[s],k.pk[s])-88)
    if min(hi,g.pk[s],k.pk[s])<88: return
    y,x = divmod(int(f.z[s].clip(0,253).argmax()),48); y,x = y+f.top,x+12+48*s
    lo = max(42,a.peak(y,x,12),b.peak(y,x,12))
    if m is not None:
        m.update(rise=hi-lo-32, hold=min(g.peak(y,x),k.peak(y,x))-lo-23, immediate=hi-lo-38)
        if len(h)==7: m.update(fourth=h[-1].peak(y,x)-lo-34)
    if hi-lo<32 or min(g.peak(y,x),k.peak(y,x))<lo+23: return
    if hi-lo<38 and (len(h)<7 or h[-1].peak(y,x)<lo+34): return
    cut = lo+.6*(hi-lo); area = N(f.z[s]>=cut); local = 2*N(f.l[y-4:y+5,x-7:x+8]>=cut)-area
    if m is not None: m.update(ceiling=90-area,local=local)
    if area>90 or local<0: return
    return validate(h,s,y,x,lo,hi,False)
def halo(h,s,m=None):
    # Find a concentrated high-chroma core inside a broad, persistent halo.
    a,b,_,f,g,k,d = h
    if m is not None: m.update(off=min(a.pk[s],b.pk[s])-245,area=f.broad(s)-65)
    if f.large or min(a.pk[s],b.pk[s])<245 or f.broad(s)<65 or a.p[::3,::3,0].mean()>=60: return
    yy,xx = np.nonzero(k.amber(s)>=50)
    if len(yy)<10 or max(N(v.amber(1-s)>=50) for v in h[3:])>4: return
    y,x = int(yy.mean()+.5)+f.top,int(xx.mean()+.5)+12+48*s
    lo = max(v.area(s,y,x) for v in (a,b)); hi = f.area(s,y,x); hold = min(v.area(s,y,x) for v in (g,k,d))-lo
    if m is not None: m.update(core=len(yy)-10,base=12-lo,rise=hi-lo-10,hold=hold-13)
    if lo>12 or hi-lo<10 or hold<13: return
    if max(N(v.patch(s,y,x,11,7)>=50) for v in (a,b))>4: return
    if not (geom:=rear(h,s,y,x,True)) or geom[3]<65 or central(f,y): return
    u = Pulse(f,s,y,x,geom[1],lo,hi,True,False); u.glare = True; return u
def candidate(h,s,audit=None,quick=False):
    for fn in ((spot,) if quick else (spot,burst,halo)):
        if audit is None: u = fn(h,s)
        else:
            margins = {}; u = fn(h,s,margins)
            audit(h[3].t,s,h[3].large,'quick' if quick else fn.__name__,u is not None,margins)
        if u: return u
def crowded(h,u):
    # Two off-state red clusters flanking the flash can belong to different vehicles.
    def mass(f,x):
        return N(f.p[max(0,u.y-13):u.y+5,max(0,x):max(0,x+12),2]>=190)
    return min(mass(f,i) for f in h[:2] for i in (u.x-28,u.x-7))>=9
def veto(h,u):
    s,y,x = u.side,u.y,u.x; c = int(x+.5-(2*s-1)*u.dx); near,far = (16,46) if h[0].large else (10,34)
    cols = slice(max(0,c-far),c-near) if s else slice(c+near,c+far)
    if u.wide and u.rise>=17 and h[0].p[::3,::3,0].mean()<65:
        def core(f,i): return N(f.p[max(0,y-13):y+6,max(0,i-23):i,0]>=230)
        j = 2*c-1-x
        if min(tails(f,y,c)[0] for f in h[:2])>=55 and min(core(f,x) for f in h[3:6])>=20:
            base = max(f.area(1-s,y,j) for f in h[:2])
            return max(core(f,j) for f in h[3:])>=5 or max(f.area(1-s,y,j) for f in h[3:])>=base+.52*u.rise
    if u.strong and any(f.l[max(0,y-10):y+11,cols].max()>=170 for f in h[3:]): u.strong = False
    if not u.wide:
        j = 2*c-1-x
        def hue(f): return int(f.patch(1-s,y,j,11,7).max(initial=0))
        b = min(hue(h[0]),hue(h[1]))
        if sum(hue(f)>=max(35,b+10) for f in h[3:])>=2: return True
    def red(f):
        p = f.p[max(0,y-12):y+5,max(0,cols.start-12):cols.stop-12]; return N((p[:,:,2]>=180)&(p[:,:,0]>=95))
    def amber(f):
        o,row = 12+48*(1-s),y-f.top
        return N(f.amber(1-s)[max(0,row-8):row+9,max(0,cols.start-o):max(0,cols.stop-o)]>=18)
    def pk(f): return int(f.l[max(0,y-5):y+6,max(0,cols.start-2):cols.stop+2].max())
    for fn,n,r,k in ((red,10,.6,3),(amber,4,.5,2)):
        b = max(fn(h[0]),fn(h[1])); limit = b+max(n,b*r)
        if fn==amber and b>=10 and not u.wide and max(hue(f) for f in h[3:])<33: limit += 2
        if sum(fn(f)>=limit for f in h[3:])>=k: return True
    b = max(45,pk(h[0]),pk(h[1]))
    return sum(pk(f)>=b+max(32,45 if u.wide else .45*u.rise) for f in h[3:])>=2
def clipped(head,p):
    if len(head)<3 or p.t-head[0].t>1 or not .20<=p.end-p.t<=.51: return False
    for i,f in enumerate(head):
        if energy(f,p.y,p.x,3)[0]<34: break
        if energy(f,p.y,round(p.x-2*(2*p.side-1)*p.dx),3)[0]>30: return False
    else: return False
    return (i>=2 and .21<=p.t-f.t<=.51 and .48<=p.end-f.t<=1.02 and all(energy(g,p.y,p.x,3)[0]<34 for g in head[i:] if g.t<p.t-.08))
def sweep(h,p):
    s,f = p.side,h[3]
    if len(h)<7 or f.pk[s]<115 or max(u.pk[s] for u in h[:2])>=75: return
    widths,inner,outer = [],[],[]
    for u in h[3:]:
        y,x = np.nonzero(u.z[s]>=max(105,.62*u.pk[s]))
        if not x.size or np.ptp(y)>6 or abs(y.mean()+u.top-p.y)>5: return
        c = u.car()[0]; z = (x+12+48*s-c+.5)*(2*s-1)
        inner.append(z.min()); outer.append(z.max()); widths.append(np.ptp(x))
    if (np.ptp(inner)>3 or min(inner)<11 or max(outer)>32 or min(np.diff(widths))<0 or widths[-1]-widths[0]<5 or outer[-1]-outer[0]<5): return
    if abs(outer[-1]-p.dx)>8 or abs(c+(2*s-1)*p.dx-p.x)>10: return
    if min(tails(u,p.y,u.car()[0])[1] for u in h[4:])<12 or central(f,p.y): return
    if min(u.patch(s,p.y,p.x).max(initial=0) for u in h[4:])<32: return
    return Pulse(f,s,p.y,p.x,p.dx,42,f.pk[s],False,False)
def retry(h,p):
    s,x,y = p.side,p.x,p.y
    if max(energy(f,y,x,9)[0] for f in h[:2])>14 or min(energy(f,y,x,9)[0] for f in h[3:])<25: return
    hi = min(int(g.l[max(0,y-17):y+18,x-12:x+13].max()) for g in h[3:]); c = int(x+.5-(2*s-1)*p.dx)
    if max(energy(g,y,2*c-1-x,9)[0] for g in h[3:])>18: return
    if hi<165 or max(tails(g,y,g.car()[0])[1] for g in h[4:])<18: return
    return Pulse(h[3],s,y,x,p.dx,0,hi,False,False)
class LockIn:
    def __init__(self):
        self.buf,self.ts = np.empty((40,62),'f'),np.empty(40); self.n,self.until = 0,-np.inf
    def step(self,f,p,mute,event):
        i = self.n%40; self.n += 1; self.ts[i] = f.t
        a = f.l[10:50,12:108].reshape(5,8,12,8).transpose(0,2,1,3).reshape(60,64)
        self.buf[i,:60] = np.partition(a,-4,axis=1)[:,-4:].mean(1)
        self.buf[i,60:] = f.broad(0),f.broad(1)
        if event: self.until = f.t+2; return event
        if self.n<40 or self.n%4 or f.t<=self.until or p is None or p.side>1 or p.sent or p.t<=mute: return
        if p.end is None or not .55<=f.t-p.t<=1.9 or f.d>95: return
        s,dur = p.side,p.end-p.t; freq = np.arange(1,2.01,.125)[:,None]; q = self.buf-self.buf.mean(0)
        z = np.exp(-2j*np.pi*freq*(self.ts-p.t-.5*dur))@q/20
        amp = abs(z); rho = amp/np.maximum(1e-5,np.sqrt(2*(q*q).mean(0)))
        r,c = np.divmod(np.arange(60),12); side = c//6==s
        near = side & (abs(c*8+15.5-p.x)<=12) & (abs(r*8+13.5-p.y)<=10)
        opp = np.column_stack((amp[:,:60][:,~side].max(1),amp[:,61-s]))
        ids = np.r_[np.flatnonzero(near),60+s]
        ok = (rho>=.80)&(amp>=18)&(z.real>=.55*amp)&(.18<=dur*freq)&(dur*freq<=.76)
        if np.any(ok[:,ids]&(amp[:,ids]>=1.35*opp[:,(ids>=60).astype(int)])):
            self.until = f.t+2; return s,'faint'
class Rhythm:
    # Four-frame averages, staggered by half a cycle. At most one rescue per continuous track.
    def __init__(self):
        self.raw,self.avg,self.done = [],[],False
    def step(self,f,large,mute,event):
        if event: self.done = True
        if self.done or f.t<=mute:
            self.raw.clear(); self.avg.clear(); return event
        def features(s):
            a = f.amber(s); y,x = divmod(int(a.argmax()),48); j,i = divmod(int(f.z[s].argmax()),48)
            return f.pk[s],a[y,x],N(a>=50),x+12+48*s,y+10,i+12+48*s,j+10,N(a>=18),f.p[j+6,i+48*s,1]
        r,h = self.raw,self.avg
        r.append(np.array([features(0),features(1)],dtype=np.float32))
        if len(r)>32: r.pop(0)
        if len(r)<4: return
        h.append((f.t,(r[-4]+r[-3]+r[-2]+r[-1])*.25))
        if len(h)>29: h.pop(0)
        if len(h)<15 or not .59<f.t-h[-15][0]<.82 or f.d>95: return
        a,b,c = h[-15][1],h[-8][1],h[-1][1]
        self.lag = 14
        def match(s):
            o = 1-s; p,u,m = np.minimum(a[s,:3],c[s,:3]); P,U,M = b[s,:3]
            op,ou,om = np.maximum(a[o,:3],c[o,:3])
            def inside(i,dx,dy):
                if not all(10<=abs(v[s,i]-59.5)<=34 and 15<=v[s,i+1]<=45 for v in (a,c)): return False
                z = np.array([v[s] for v in r[-18:-14]+r[-4:]])
                if np.ptp(z[:,i])>dx or np.ptp(z[:,i+1])>dy: return False
                return i!=3 or np.min(abs(z[:,3]-59.5))>=9
            if p>=175 and p-P>=78 and u>=32 and u-U>=20 and p>=op+32 and ou<=24 and abs(a[s,4]-c[s,4])<=11 and inside(3,13,23): return True
            if op>=235 and 23<=m<=100 and M<=.34*m and u>=80 and om<=.45*m and abs(a[s,3]-c[s,3])<=8 and inside(3,13,23): return True
            if large and c[s,1]<=15 and c[s,0]>=125:
                for lag in (11,14):
                    v = h[-1-lag][1]; peak = min(v[s,0],c[s,0])
                    if v[s,1]>15 or peak<max(125,h[-1-lag//2][1][s,0]+40,v[o,0]+20,c[o,0]+20) or max(v[o,1],c[o,1])>=22: continue
                    if abs(v[s,6]-c[s,6])>7 or not all(13<=abs(t[s,5]-59.5)<=37 and 16<=t[s,6]<=46 for t in (v,c)): continue
                    z = np.array([t[s] for t in r[-4-lag:-lag]+r[-4:]])
                    if np.max(z[:,8])<=103 and np.ptp(z[:,5])<=17 and np.ptp(z[:,6])<=12:
                        self.lag = lag
                        return True
            if p>=228 and p-P>=55 and p>=op+40 and u>=58 and min(a[s,7],c[s,7])>=100 and inside(5,14,13): return True
            if len(h)<29 or f.t-h[0][0]>1.53 or u<60 or (min(a[s,7],c[s,7])-b[s,7]<4.5 and m<11): return False
            v = np.array([h[0][1],a,c]); z = v[:,s]; y = z[:,7]; d = y.min()-max(b[s,7],h[7][1][s,7])
            core = z[:,2].min()
            if (core>=11 and z[:,2].max()<=60 and max(M,h[7][1][s,2])<=.5*core and v[:,o,2].max()<.55*core
                and v[:,o,0].min()>=228 and z[:,1].min()>=70 and 14<=abs(z[:,3].mean()-59.5)<=39
                and np.ptp(z[:,3])<=12 and np.ptp(z[:,4])<=16): return True
            if d<4.5 or z[:,1].min()<60 or not 14<=abs(z[:,3].mean()-59.5)<=34: return False
            if np.ptp(z[:,3])>10 or np.ptp(z[:,4])>10 or z[:,4].min()<16: return False
            opp = v[:,o,7].max()
            if large and y.max()<18 and opp<4: return True
            return (y.max()<=75 and y.min()>=18 and z[:,1].min()>=68 and np.ptp(y)<=max(4,.35*d) and d>=12
                    and (z[:,2].max()<26 or d>=20) and opp-min(b[o,7],h[7][1][o,7])<=17)
        left,right = match(0),match(1)
        if left!=right:
            self.done = True
            return int(right),'confirmed'
# Both pictures use the same scale. Convert lengths in the rear plane to pixels.
PX = 120/3.5
def isolated(on,off,s,x,y,d,first=False):
    """Separate a new amber emitter from red clipping, motion and brake changes."""
    if len(on)<3 or len(off)<2: return False
    close = d<15
    if not close and min(min(f.pk) for f in off)<120: return True
    c = int(np.median([f.car()[0] for f in off+on]))
    # At longer range also protect bright pairs with a central stop lamp.
    if not close and np.median([N(f.p[:max(6,y-8),c-22:c-2,2]>=170) for f in off])<6: return True
    k = min(1.,max(0.,(15-d)/5))
    patch = np.s_[max(0,y-13):y+6,max(0,x-22):x-1]
    left,right = (-38,-10) if s else (10,38)
    mirror = np.s_[max(0,y-20):y+12,max(0,c-12+left):c-12+right]
    centre = np.s_[:max(6,y-8),c-22:c-2]
    def sample(f):
        Y,U,V = f.p.astype(np.int16).transpose(2,0,1)
        b,r = 128-U,V-128
        # Continuous yellow support with red and neutral pixels suppressed.
        a = np.minimum(np.minimum(b,2*b-r),np.minimum(3*r,Y-90))
        amber = (a-15).clip(0)
        red = np.minimum(Y,2*r).clip(0)
        def top(v,n=6):
            return np.partition(v.ravel(),-n)[-n:].mean() if v.size>=n else 0.
        return (amber[patch].sum(),a[patch].max(),top(Y[patch],12),
                (Y[patch]-210).clip(0).sum(),f.peak(y,x,13),
                amber[mirror].sum(),top(red[mirror]),top(red[centre]),
                Y[6:42:2,12:84:2].mean(),(red[centre]-90).clip(0).sum(),
                (red[mirror]-90).clip(0).sum(),(Y[mirror]-210).clip(0).sum())
    readings = np.array([sample(f) for f in on+off])
    hi = np.median(readings[:len(on)],0)
    lo = np.median(readings[len(on):],0)
    amber,hue,bright,white,peak,other,tail,stop,exposure,mount,red,glint = range(12)
    delta = hi-lo
    if hi[hue]<32+4*k or delta[amber]<max(28+16*k,.4*lo[amber]): return False
    # The top twelve samples and the bright tail are independent of U,V.
    # Saturated peaks carry no evidence even when their hue flickers.
    scale = min(1.2,max(.8,hi[exposure]/max(lo[exposure],20)))
    light = hi[bright]-scale*lo[bright]>=16+10*k or delta[white]>=max(40+40*k,.2*lo[white])
    if not close:
        return light or hi[hue]>=48 and delta[amber]>=140 and (delta[peak]>=80 or hi[white]>=100)
    # A second vehicle's corner can overlap the target. Compare the
    # horizontal extent of bright red columns before the proposed flash.
    def crowded_side(f):
        lit = (f.p[max(0,y-14):y+7,:,2]>=195).sum(0)>=2
        spans = lit.reshape(2,48).sum(1)
        return spans[s]>=.4*PX and spans[s]>2*spans[1-s]
    if sum(map(crowded_side,off))*2>len(off): return False
    if not light and delta[peak]<60+10*k: return False
    # Both directions matter. A stop lamp turning off can also expose
    # a yellow fringe. A large transition at a window boundary may
    # occupy just one sample and disappear in the plateau medians.
    high = np.maximum(hi,lo)
    change = abs(delta)
    if np.ptp(readings[:,stop])>=75 and np.ptp(readings[:,mount])>max(600,.8*readings[:,mount].max()): return False
    if change[stop]>45-10*k and high[stop]>90: return False
    if change[mount]>max(260-60*k,.65*high[mount]): return False
    if change[tail]>50-10*k or change[red]>max(500-100*k,.6*high[red]): return False
    if change[glint]>max(110-30*k,.5*high[glint]) and high[other]>60: return False
    if change[other]>max(90-20*k,.4*high[other],min(240,.4*delta[amber])): return False
    if first and min(hi[other],lo[other])>75 and min(hi[glint],lo[glint])>85: return False
    return True

def steady_marker(history,on,s,x,y):
    # Require an actual valley lasting at least three frames at the lamp,
    # even if a few pixels cross the amber threshold on a steady marker.
    before = [f for f in history if .09<=on[0].t-f.t<=.60]
    if len(before)<3: return False
    def sample(f):
        # Include the upper six rows used by the large-profile candidate.
        if y<18 and not f.large: f = Frame(f.t,f.p,f.l,f.d,True)
        return f.peak(y,x,12),f.area(s,y,x),int(f.patch(s,y,x,11,7).max(initial=0))
    peak,area,hue = np.median([sample(f) for f in on],0)
    values = np.array([sample(f) for f in before])
    base,level,colour = windows(values,3,axis=0).mean(2).min(0)
    if base<.75*peak or base<110: return False
    if area>=max(level+4,1.6*level) or hue>=colour+16: return False
    return True
def ownership(h,s,u,large,first,x,y,gap,edge,contrast,dy,pair,area,dx):
    # Prefer the registered pulse, then the red pair, then the radar centre.
    # A single source pixel spans about (d+1.52)/2650 m in these recordings.
    tol = max(.03,(h[-1].d+1.52)/2650)
    width = 1.30 if large else 1.
    sign = 2*s-1
    offset = (x+.5-60)*sign/PX
    reference = u.dx/PX if u else (dx/PX if pair>=18 else offset)
    if reference>width+tol+.5/PX: return 'width'
    if u is None and contrast>=400 and (gap/PX>.18 or gap>0 and pair<20 and area<8): return 'outside'
    # Require a projected corner of a distinct neighbour on the same side,
    # sustained over the ON frames, plus independent optical disagreement.
    def conflict(f):
        c = f.car()[0]
        return any((b-c)*sign>.85*PX and .5*w<=abs(x+.5-b)<=1.15*w
                   for b,w in f.others if w>0)
    if (gap/PX>-.15 and (edge/PX>tol or abs(dy)/PX>.23 or pair<18)
        and sum(map(conflict,h))*2>len(h)): return 'neighbour'
    if u is None and pair<18 and contrast>=1000 and min(gap,edge)/PX>tol: return 'edge'
    if large: return
    if first and edge/PX>tol and contrast>=1000 and pair>=65 and gap/PX>=-.15 and area<15: return 'edge'
    # Near the silhouette a small patch above the paired lamps often belongs
    # to a more distant vehicle. Allow low bumper repeaters.
    high = dy/PX<-.175 and (y-28)/PX<.145
    elevated = not u or (u.dy or 0)/PX<=-.08 or first and area<4
    if high and elevated and pair>=12 and gap/PX>=-.18:
        if area<12 or pair>=40 or dy/PX<-.27: return 'height'
    if first and dy/PX>.235 and pair>=50 and gap/PX>=-.15 and area<16: return 'height'

class CoreRepeat:
    """Pair two compact, bright amber cores separated by a local OFF plateau."""
    def __init__(self):
        # Samples store a Frame and (pixel count, x, y) for each side.
        self.bufs,self.until = ([],[]),-np.inf
    @staticmethod
    def core(f,s):
        if f.pk[s]<150: return ((0,0,0),)*2
        # Normal amber and a yellower mask for saturated tail lamps.
        flags = f.mask[9:47,48*s:48*s+48]
        def patch(mask):
            j,i = np.nonzero(mask)
            if not len(i): return 0,0,0
            return len(i),float(i.mean())+12+48*s,float(j.mean())+13
        return patch(flags&_CORE),patch(flags&_GOLD)
    def finished(self,f,b,large,u):
        # A single completed bright pulse against a stable opposite lamp.
        if u is None or u.sent or u.strong or u.side>1 or not u.wide or u.end is None: return
        if not (.22<=u.end-u.t<=.51 and .17<=f.t-u.end<=.22 and u.rise>=20): return
        if not (.45<=u.dx/PX<=1.0 and u.dy is not None and abs(u.dy)/PX<=.23): return
        s = u.side
        on = [v for v in b if u.t<=v[0].t<u.end]
        edges = [v for v in b if u.t-.21<=v[0].t<u.t-.075 or v[0].t>=u.end+.025]
        if len(on)<5 or len(edges)<6: return
        if min(a[1+s][0] for a in on)<6 or max(a[1+s][0] for a in edges)>2: return
        if any(abs(a[1+s][1]-u.x)>.25*PX or abs(a[1+s][2]-u.y)>.25*PX for a in on): return
        if min(v[0].pk[s] for v in on)<215 or max(v[0].pk[s] for v in edges)>=165: return
        other = [v[0].pk[1-s] for v in edges+on]
        if min(other)<160 or max(other)-min(other)>70: return
        if not isolated([v[0] for v in on],[v[0] for v in edges],s,u.x,u.y,f.d,True): return
        if not screen([a[0] for a in on],s,None,large,True,point_xy=(u.x,u.y)): return s,'first'
    def step(self,f,h,large,mute,event,u):
        if event and event[1]!='faint': self.until = f.t+1.7
        if f.t<=self.until or f.d>95:
            for b in self.bufs: b.clear()
            return
        l,r = self.core(f,0),self.core(f,1)
        for i,b in enumerate(self.bufs):
            b.append((f,l[i],r[i]))
            if len(b)>20: b.pop(0)
        if f.t<=mute: return
        pulse = self.finished(f,self.bufs[0],large,u)
        if pulse:
            self.until = f.t+1.7
            return pulse
        for i,b in enumerate(self.bufs):
            pulse = self.match(f,h,large,b,i)
            if pulse:
                self.until = f.t+1.7
                return pulse
    def match(self,f,h,large,b,gold):
        if len(b)<16: return
        for s in (0,1):
            if not b[-1][1+s][0]: continue
            now = b[-4:]
            def level(v,i=s): return sum(a[1+i][0] for a in v)
            n = level(now)
            if n<(24 if gold else 7) or min(a[1+s][0] for a in now)==0: continue
            # Four samples per plateau. Check the actual clock as well as the lag.
            for lag in (14,12,16):
                if len(b)<lag+4 or not .53<=f.t-b[-lag-1][0].t<=.88: continue
                prev = b[-lag-4:-lag]
                off = b[-lag//2-4:-lag//2]
                m = level(prev)
                if gold:
                    if min(m,n)<max(24,.40*max(m,n),2*level(off)+8): continue
                elif min(m,n)<max(7,.35*max(m,n),3*level(off)+4): continue
                if min(a[1+s][0] for a in prev)==0: continue
                opp = max(level(now,1-s),level(prev,1-s))
                low = not gold and min(m,n)>=36 and level(off)<=1 and all(a[1+s][2]>=42 for a in prev+now)
                if not low and opp>max((.9 if gold else .65)*min(m,n),level(off,1-s)+.25*min(m,n)): continue
                def centre(v,j): return sum(a[1+s][j] for a in v)/4
                x,y = centre(now,1),centre(now,2)
                X,Y = centre(prev,1),centre(prev,2)
                if abs(x-X)>.36*PX or abs(y-Y)>.34*PX: continue
                if not all((.24 if gold else .31)*PX<=(u-59.5)*(2*s-1)<=(1.32 if large else 1.08)*PX for u in (x,X)): continue
                if any(abs(a[1+s][1]-cx)>.26*PX or abs(a[1+s][2]-cy)>.24*PX for v,cx,cy in ((prev,X,Y),(now,x,y)) for a in v): continue
                # Estimate the displacement in each flash independently. A bad
                # symmetry fit gets less weight than the radar centre.
                def describe(v,x):
                    c,l,r,e = np.median([a[0].car() for a in v],0)
                    dx = (x+.5-c)*(2*s-1)
                    if e>10: dx = (dx+(x-59.5)*(2*s-1))*.5
                    peak,opp,hue = np.median([(a[0].pk[s],a[0].pk[1-s],a[0].amber(s).max()) for a in v],0)
                    return dx,dx-(r if s else l),peak,opp,hue
                dx,g,p,q,u = describe(now,x)
                dX,G,P,Q,U = describe(prev,X)
                if min(dx,dX)<.36*PX or max(dx,dX)>(1.24 if large else 1.)*PX: continue
                if max(g,G)>.04*PX or abs(dx-dX)>.24*PX: continue
                # A centroid of separate bright markers can fall on blank
                # paint. Check that the clipped core exists at the centroid.
                if min(p,P)>=245 and not gold:
                    def local(v,i,j):
                        return sum(a[0].area(s,round(j),round(i)) for a in v)
                    if min(local(now,x,y)/n,local(prev,X,Y)/m)<.35: continue
                valley = [v[0] for v in off]
                if not all(isolated([v[0] for v in group],valley,s,round(i),round(j),f.d)
                           for group,i,j in ((now,x,y),(prev,X,Y))): continue
                # Low bumper lamps sit below steady red clusters.
                if (low and opp<min(m,n) and opp-level(off,1-s)<.4*min(m,n)
                    and min(p,P)>=220 and abs(y-Y)<.10*PX and max(g,G)<=0 and abs(dx-dX)<.20*PX):
                    if not screen(h,s,None,large,False,point_xy=(round(x),round(y))):return s,'confirmed'
                    continue
                if gold:
                    if min(y,Y)<20 or min(p,P)<220 or min(tails(a[0],round(y),a[0].car()[0])[1] for a in now)<32: continue
                    if opp>.55*min(m,n):
                        if min(m,n)<40 or max(g,G)>-.06*PX: continue
                        if level(now,1-s)>.7*n and level(prev,1-s)>.7*m: continue
                        if min(y,Y)>40 and level(off,1-s)<.3*opp: continue
                    # Reject changes in hue alone. In glare require both ON
                    # windows to add a bright core above the intervening valley.
                    def light(v):
                        def counts(frame):
                            y,u,r = frame.p[9:47,48*s:48*s+48].transpose(2,0,1)
                            return N(y>240),N((y>=210)&(r<150)&(u<100))
                        return np.mean([counts(a[0]) for a in v],0)
                    white,yellow = np.minimum(light(now),light(prev))-light(off)
                    if white<6 and yellow<5: continue
                    if screen([a[0] for a in prev],s,None,large,False,point_xy=(round(X),round(Y))): continue
                    if not screen(h,s,None,large,False,point_xy=(round(x),round(y))):
                        return s,'confirmed'
                    continue
                trough = np.median([a[0].pk[s] for a in off])
                colour = np.median([a[0].amber(s).max() for a in off])
                clear = min(y,Y)>20 and max(q,Q)<150 and min(p,P)>max(160,trough+75,q+60,Q+60) and min(u,U)>=max(38,colour+15)
                clipped = not clear and min(p,P)>=245 and min(u,U)>=max(40,colour+20)
                if clipped and (opp>.65*min(m,n) or trough<180 or level(off,1-s)>min(m,n)): continue
                # Two clipped peaks can come from oncoming headlamps. Require a rear reference.
                if min(p,P)>=245 and max(np.median([tails(a[0],round(cy),a[0].car()[0])[1] for a in v])
                                   for v,cy in ((prev,Y),(now,y)))<18: continue
                # A pitch change can sweep BOTH illuminated corners out of a
                # crop. Their simultaneous disappearance is not a local OFF.
                if clipped:
                    other = min(level(prev,1-s),level(now,1-s))
                    if other>=max(16,.35*min(m,n)) and level(off,1-s)<=.25*other: continue
                if clipped and min(m,n)<36:
                    if colour>12 and (min(m,n)<10 or min(u,U)<50): continue
                    clipped = (colour<32 and abs(x-X)<.18*PX and abs(y-Y)<.2*PX and
                               np.median([tails(a[0],round(y),a[0].car()[0])[1] for a in now])>=32)
                if not (clear or clipped): continue
                if not screen(h,s,None,large,False,point_xy=(round(x),round(y))):
                    return s,'confirmed'
                return

def lamp_point(on,s):
    def point(f):
        a = f.amber(s) if f.amber(s).max()>=20 else f.z[s]
        j,i = divmod(int(a.argmax()),48)
        return i+12+48*s,j+10
    return np.median([point(f) for f in on],0).astype(int)

def _above_tail(on,s,x,y):
    # Localise the small amber spot and the two red lenses in the SAME
    # frame. Pitch and radar centring errors move all three together.
    def separate(f):
        p = f.p[5:45].astype(np.int16)
        left,right = _tail_pair(p,[p])
        if not (left and right and PX<=right[0]-left[0]<=1.9*PX
                and abs(left[1]-right[1])<=.15*PX): return False
        tx,ty = right if s else left
        j,i = np.nonzero(f.patch(s,y,x,6,5)>=16)
        if not len(i): return False
        # From the clipped Lamp patch to the P[5:45] lens coordinates.
        ax = i.mean()+max(x-6,12+48*s)-12
        ay = j.mean()+max(y-5,f.top)-9
        return ay<ty-4 and (ax-tx)*(2*s-1)>=2
    return sum(map(separate,on))*2>len(on)

def screen(h,s,u,large,first,prev=None,point_xy=None,history=None,anchor=None):
    # Recheck the actual luminous patch, including rhythm-only rescues.
    on = h[-4:] if u is None else [f for f in h if f.t>=u.t]
    off = h[:2]
    if len(on)>4:
        # The opening pulse has already closed. Use its stored rise window.
        on,off = u.views
    if u is None:
        x,y = point_xy or lamp_point(on,s)
    else: x,y = u.x,u.y
    def measure(f):
        c,l,r,_ = f.car()
        a = f.amber(s); j,i = np.nonzero(a>=18)
        j,i = j+10,i+12+48*s
        m = (abs(i-x)<=14)&(abs(j-y)<=14)
        X,Y = (i[m].mean(),j[m].mean()) if m.any() else (x,y)
        p = f.p.astype(np.int16); z = p[:,:,2]-128-(128-p[:,:,1]).clip(0)//2
        def line(sign):
            d = (np.arange(96)+12.5-c)*sign
            return np.convolve(z[:,(d>=.29*PX)&(d<=.94*PX)].max(1).clip(0),np.ones(4)*.25,'valid')
        pair = np.minimum(line(-1),line(1))
        v = p[:,:,0]; g = abs(v[:,2:]-v[:,:-2]).clip(0,50).sum(0)
        d = np.arange(round(.525*PX),round(PX)+1); a = g[(c-13+(2*s-1)*d).clip(0,93)]
        dx = (X-c+.5)*(2*s-1)
        return dx-(r if s else l),dx-d[a.argmax()],a.max(),Y-pair.argmax()-5.5,pair.max(),f.area(s,y,x),dx
    gap,edge,contrast,dy,pair,area,dx = np.median([measure(f) for f in on],0)
    if large and history and steady_marker(history,on,s,x,y): return 'marker'
    if point_xy and not large and pair>=30 and dy/PX<-.175 and gap/PX>-.20: return 'height'
    # A rhythm detection can coincide with a valid but weak registered
    # pulse. Use its OFF-frame centre when glare corrupts ON symmetry.
    if (u is None and anchor and anchor.side==s and anchor.wide and anchor.rise>=20
        and on[0].t<=anchor.t<=on[-1].t and abs(anchor.x-x)<=6 and abs(anchor.y-y)<=6
        and pair>=40 and area>=20):
        dx = anchor.dx
    reason = ownership(on,s,u,large,first,x,y,gap,edge,contrast,dy,pair,area,dx)
    if reason: return reason
    if not large:
        if u and prev and not (u.strong or prev.strong) and pair<25 and area<4 and y<=28: return 'speck'
    if u is None:
        if min(f.broad(s) for f in on)>150 and area<75: return 'flood'
        return
    if not first and prev and u.dy is None and prev.dy is None:
        shift = abs(u.dx-prev.dx)/PX
        if abs(u.x-prev.x)>.30*PX and shift>.15: return 'drift'
        if shift>.11 and dy/PX<-.15 and pair<18: return 'drift'
    if not isolated(on,off,s,x,y,h[-1].d,first): return 'light'
    base = min(f.area(s,y,x) for f in off)
    if not u.wide and min(f.pk[1-s] for f in off)>=175 and area<=base+2 and gap>=-8: return 'steady'
    if first and not large:
        # A small flash above and outboard of an established red pair
        # may be a more distant car. Leave the pulse available to repeat.
        if pair>=40 and area<8 and dy<-.10*PX and _above_tail(on,s,x,y): return 'height'
        c = int(x+.5-(2*s-1)*u.dx)
        def high(f):
            b = f.p[:max(6,y-8),c-22:c-2]
            return N((b[:,:,2]>=165)&(b[:,:,0]>=92))
        red = max(map(high,off)); opp = max(f.pk[1-s] for f in off)
        # A small first displaced vertically by pitch or an upper
        # reflection needs repetition when there is already a red pair.
        if pair>=40 and area<6:
            if dy<-.25*PX and (u.dy or 0)<-.15*PX: return 'height'
            if min(min(v.pk) for v in off)>=120 and len(on)<4: return 'wait'
        if min(map(high,on))>=red+7: return 'stop'
        if min(map(high,on))>=8 and area<12 or min(f.pk[1-s] for f in off)>=180 and area<5:
            u.wait = opp,red,high
            return 'brake'
def release(f,u):
    if u is None or u.sent or not getattr(u,'wait',None): return
    opp,red,high = u.wait
    if f.pk[1-u.side]>opp+35 or high(f)>=red+7 or f.t-u.t>.75:
        u.wait = None
    elif u.end is not None:
        u.wait = None
        if .22<=u.end-u.t<=.55 and (f.d>=15 or isolated(*u.views,u.side,u.x,u.y,f.d,True)):
            return u.side,'first'
class Adjacent:
    """Repeated light next to a continuously lit red housing, in native pixels.

    Each side uses a fixed 32 x 32 crop. Update red occupancy once per
    observed frame. Buffer entries are (Frame, (left, right)). Each side
    stores exterior amber and hot counts, total amber and hot counts,
    amber strength, and an exterior centroid in Lamp coordinates.
    A missing side measurement is unknown, including during the trough.
    """
    def __init__(self):
        self.red = np.zeros((2,32,32),'f')
        self.buf = []
        self.phase = [None,None]
        self.period = [.70,.70]
        self.until = -np.inf
    def measure(self,f,s):
        x0 = 8+48*s
        flags = f.mask[8:40,x0:x0+32]
        if f.pk[s]<180: return
        steady = self.red[s]>=.55
        if N(steady)<3: return
        amber = (flags&_CORE)!=0
        hot = (flags&_HOT)!=0
        outside = ~steady
        n,h = N(amber&outside),N(hot&outside)
        cx = cy = 0
        if max(n,h)>=2:
            j,i = np.nonzero((hot if h>n else amber)&outside)
            cx,cy = round(float(i.mean())),round(float(j.mean()))
            if not steady[max(0,cy-5):cy+6,max(0,cx-6):cx+7].any(): return
            cx,cy = cx+x0+12,cy+12
        return n,h,N(amber),N(hot),int(f.amber(s).max()),cx,cy
    def step(self,f,event,mute):
        if event and event[1]!='faint': self.until = f.t+1.7
        b = self.buf
        regions = f.mask[8:40].reshape(32,2,48)[:,:,8:40].transpose(1,0,2)
        self.red += .12*(((regions&_RED)!=0)-self.red)
        z = (self.measure(f,0),self.measure(f,1))
        b.append((f,z))
        if len(b)>26: b.pop(0)
        for s,v in enumerate(z):
            if not v or max(v[:2])<3 or not v[5]: continue
            phase = self.phase[s]
            if phase is None or f.t-phase>.47:
                if phase is not None and .51<=f.t-phase<=.99: self.period[s] = f.t-phase
                self.phase[s] = f.t
            if f.t<=max(self.until,mute) or f.d<10 or len(b)<10: continue
            if self.match(b,s):
                self.until = f.t+1.7
                return s,'confirmed'
    def match(self,b,s):
        f = b[-1][0]
        now = b[-4:]
        def on(v):
            return (len(v)==4 and v[-1][0].t-v[0][0].t<=.18 and
                    all(z[s] and z[s][5] and a.pk[s]>=225 for a,z in v))
        if not on(now): return
        # Match actual times, carrying a tentative period across dropped pictures.
        order = [(abs(f.t-a.t-self.period[s]),i) for i,(a,z) in enumerate(b)
                 if .54<=f.t-a.t<=.88 and i>=3]
        for _,i in sorted(order):
            prev = b[i-3:i+1]
            if not on(prev): continue
            mid = .5*(prev[-1][0].t+now[0][0].t)
            off = [(a,z) for a,z in b if abs(a.t-mid)<=.12 and z[s]]
            if len(off)<2 or off[-1][0].t-off[0][0].t<.045: continue
            pts = [z[s] for a,z in prev+now]
            x,y = zip(*[(p[5],p[6]) for p in pts])
            if max(x)-min(x)>7 or max(y)-min(y)>5: continue
            X,Y = round(sum(x)/8),round(sum(y)/8)
            if not 11<=(X-59.5)*(2*s-1)<=34 or not 16<=Y<=41: continue
            # Do not interpret an unmeasurable opposite lamp as zero.
            if not all(z[1-s] for a,z in prev+off+now): continue
            def level(g,j,k=s): return sum(z[k][j] for a,z in g)/len(g)
            def gain(j): return min(level(prev,j),level(now,j))-level(off,j)
            # Leave dark troughs to CoreRepeat. Even a clipped core must
            # gain amber area in both ON plateaus.
            if level(off,4)<32 or gain(2)<max(2,.5*level(off,2)): continue
            color = gain(0)>=max(1.75,.5*level(off,0)) and gain(4)>=12
            bright = gain(1)>=max(2.5,.5*level(off,1)) and gain(3)>=max(3,.5*level(off,3))
            # A single flash edge straddling the presumed trough is
            # ambiguous. Require both plateaus above every measured low.
            def distinct(j):
                return min(level(prev,j),level(now,j))>max(z[s][j] for a,z in off)
            color = color and distinct(0)
            bright = bright and distinct(1)
            if not (color or bright) or min(level(now,4),level(prev,4))<48: continue
            # Veto both the application and the release of paired brakes.
            if max(abs(level(g,3,1-s)-level(off,3,1-s)) for g in (prev,now))>1.5: continue
            if max(abs(level(g,2,1-s)-level(off,2,1-s)) for g in (prev,now))>1.5: continue
            # The side peak used for the colour test must belong to the
            # same lamp. Otherwise it can come from a second light source.
            def local(g):
                return sum(int(a.patch(s,Y,X).max()) for a,z in g)/len(g)
            if any(local(g)<.9*level(g,4) for g in (prev,off,now)): continue
            # Verify that the change is locally supported at the same housing.
            def lamp(g):
                return sum(N(a.l[Y-5:Y+6,X-7:X+8]>=180) for a,z in g)/len(g)
            if not bright and min(lamp(now),lamp(prev))-lamp(off)<3: continue
            # When a single exposure gain explains the rise, do not count
            # pixels crossing 230 as new light. Compare after compensating
            # the scalar exposure only. All measurements are native.
            def exposure(g):
                return sum(a.p[6:42:2,12:84:2,0].mean() for a,z in g)/len(g)
            baseline = max(12.,exposure(off))
            def independent(g):
                scale = min(1.25,max(1.,exposure(g)/baseline))
                if color and level(g,4)>=level(off,4)*scale+8: return True
                def tops(group):
                    def energy(a):
                        y = a.p[Y-9:Y+2,X-19:X-4,0].ravel()
                        return np.partition(y,-10)[-10:].mean()
                    return sum(energy(a) for a,z in group)/len(group)
                return bright and tops(g)>=scale*tops(off)+16
            if not independent(prev) or not independent(now): continue
            c = int(np.median([a.car()[0] for a,z in prev+now]))
            if not 11<=(X+.5-c)*(2*s-1)<=33: continue
            def stop(g):
                return sum(N(a.p[:max(6,Y-8),c-22:c-2,2]>=170) for a,z in g)/len(g)
            if max(abs(stop(g)-stop(off)) for g in (prev,now))>6: continue
            if any(screen([a for a,z in g],s,None,False,False,point_xy=(X,Y)) for g in (prev,now)): continue
            if f.d<15 and not all(isolated([a for a,z in g],[a for a,z in off],s,X,Y,f.d) for g in (prev,now)): continue
            self.period[s] = f.t-prev[-1][0].t
            self.phase[s] = f.t
            return True

def _warm_table():
    v,u = np.ogrid[:256,:256]
    b,r = 128-u,v-128
    return np.minimum(np.minimum(2*(b+r-32),3*b-r),5*r).clip(0,105).astype('u1').ravel()

_WARM = _warm_table()
_LIGHT = (np.arange(256)-150).clip(0).astype('u1')

def _warm_light(p):
    # Soft intersection of brightness and warm colour. A pure red
    # fringe, white clipping or dark yellow paint contributes little.
    if p.dtype!=np.uint8: p = p.clip(0,255).astype('u1')
    uv = p[...,1:].view('<u2')[...,0]
    return np.minimum(_LIGHT[p[...,0]],_WARM[uv])

def _outboard(s,x,tx):
    # tx is the centre of an eight-pixel tail housing. Allow the
    # indicator to sit next to it, with room for motion between phases.
    return (x-tx)*(2*s-1)>.20*PX

def _tail_pair(off,troughs):
    red = np.minimum(off[...,0]-32,off[...,2]-150).clip(0)
    def tail(k):
        start = 4+48*k
        z = np.pad(red[:,start:start+40],((1,0),(1,0))).cumsum(0).cumsum(1)
        mass = z[6:,8:]-z[:-6,8:]-z[6:,:-8]+z[:-6,:-8]
        # Equal maxima are common on clipped lamps. Break ties
        # from the outside of the vehicle on both sides.
        y,x = divmod(int((mass[:,::-1] if k else mass).argmax()),mass.shape[1])
        if k: x = mass.shape[1]-1-x
        x += start
        if mass.max()<4*48: return
        if min(g[y:y+6,x:x+8,2].max() for g in troughs)<165: return
        return x+3.5,y+2.5
    return tail(0),tail(1)

class RedCycles:
    """Confirm a local emitter through two complete cycles over lit tails."""
    def __init__(self):
        self.buf = []
        self.until = -np.inf
        self.levels = []

    @staticmethod
    def local(b,j,s):
        # Five plateaus, four native pictures per plateau. Use the three
        # troughs as a rear reference independent of the proposed flashes.
        p = np.array([[f.p[8:42] for f,_ in b[k*j:k*j+4]] for k in range(5)])
        avg = p.mean(1,dtype=np.float32)
        off = avg[::2].mean(0)
        left,right = _tail_pair(off,avg[::2])
        if not left or not right: return False
        if not PX<=right[0]-left[0]<=1.9*PX or abs(left[1]-right[1])>.24*PX: return False
        # Compare both rises to the same OFF image. Require compact
        # positive residuals at the housing and actual added light.
        tx,ty = right if s else left
        x0 = 4+48*s
        w = _warm_light(p[:,:,:,x0:x0+40]).mean(1)
        low = w[::2].mean(0)
        yy,xx = np.ogrid[:34,:40]
        for k in (1,3):
            z = (w[k]-low).clip(0)
            total = z.sum()
            if total<=0: return False
            x,y = (xx*z).sum()/total,(yy*z).sum()/total
            if _outboard(s,x+x0,tx) or abs(x+x0-tx)>.30*PX or abs(y-ty)>.24*PX: return False
            z *= (abs(xx-x)<=7)&(abs(yy-y)<=5)
            if z.sum()<.70*total: return False
            dy,du,dv = ((avg[k]-off)[:,x0:x0+40]*z[...,None]).sum((0,1))/z.sum()
            if dy<20 or du>-6 or dv>dy*.5: return False
            on = [f for f,_ in b[k*j:k*j+4]]
            if any(f.others for f in on):
                point = (round(x+x0)+12,round(y)+12)
                if screen(on,s,None,False,False,point_xy=point): return False
        return True

    def step(self,f,event,mute):
        b = self.buf
        if event and event[1]!='faint': self.until = f.t+1.7
        if f.t<=mute or f.d>95 or b and f.t-b[-1][0].t>.11:
            b.clear()
            self.levels.clear()
        if f.t<=mute or f.d>95: return
        w = _warm_light(f.p[8:42]).reshape(34,2,48)[:,:,4:44].sum((0,2),dtype=np.int32)
        b.append((f,w))
        if len(b)>44: b.pop(0)
        if len(b)<4: return
        levels = self.levels
        z = w+b[-2][1]+b[-3][1]+b[-4][1]
        levels.append((int(z[0]),int(z[1])))
        if len(levels)>41: levels.pop(0)
        if len(b)<24 or f.t<=self.until or event: return
        if any(sum(g.pk[s] for g,_ in b[-4:])<4*120 for s in (0,1)): return
        # At 20 Hz a half-period is 5..10 samples. Check actual time
        # and the signed cosine projection after a cheap plateau test.
        for j in range(5,min(10,(len(b)-4)//4)+1):
            a,p,c,q,e = levels[-1-4*j::j]
            def contrast(s):
                high = min(p[s],q[s])
                low = max(a[s],c[s],e[s])
                gap = high-low
                # Four-frame sums. A 100-unit per-frame gain is about
                # two extra pixels 50 luma levels above the floor.
                if gap<400 or 6*gap<a[s]+c[s]+e[s] or gap<low-min(a[s],c[s],e[s]): return 0
                return gap
            left,right = contrast(0),contrast(1)
            if not left and not right: continue
            s = int(right>left)
            group = b[-4*j-4:]
            period = (f.t-group[3][0].t)/2
            if not .48<=period<=1.02: continue
            if any(min(sum(g.pk[h] for g,_ in group[k:k+4]) for h in (0,1))<4*120
                   for k in (0,2*j)): continue
            t = np.array([g.t for g,_ in group])
            wave = -np.cos((2*np.pi/period)*(t-t[:4].mean()))
            wave -= wave.mean()
            v = np.array([q for _,q in group])
            d = v-v.mean(0)
            z = wave@d
            if z[s]<.80*np.sqrt((wave@wave)*(d[:,s]@d[:,s])) or abs(z[1-s])>.35*z[s]: continue
            if self.local(group,j,s):
                self.until = f.t+1.7
                return s,'confirmed'

# A softer luma floor than RedCycles. Count bright amber inside a red
# housing without asking for a change in the maximum Lamp pixel.
def _signal_table():
    v,u = np.ogrid[:256,:256]
    b,r = 128-u,v-128
    return np.minimum(np.minimum(2*b-30,3*b-1.5*r-20),4*r-12).clip(0,105).astype('u1').ravel()

_SIGNAL = _signal_table()
_GAIN = (np.arange(256)-105).clip(0,105).astype('u1')

def _signal(p):
    if p.dtype!=np.uint8: p = p.clip(0,255).astype('u1')
    return np.minimum(_GAIN[p[...,0]],_SIGNAL[p[...,1:].view('<u2')[...,0]])

class FlashEdges:
    """Check a strong flash or two matching transitions independently of phase.

    Read the contiguous, unmuted PulseTrain history. Each entry holds
    (frame, left, right, two-frame left sum, two-frame right sum). Never
    feed these extra arrows back into the original pulse trackers.
    """
    def __init__(self):
        self.last = [[],[]]
        self.until = self.first_until = -np.inf

    def step(self,b):
        if len(b)<4:
            self.last = [[],[]]
            return
        f = b[-1][0]
        if f.t<=self.until: return
        for s in (0,1):
            h = self.last[s]
            # The ON timestamp of a falling edge can lag the newest
            # frame. Expire by observation time, keeping history bounded.
            while h and (f.t-h[0][0]>2.4 or h[0][0]<b[0][0].t): h.pop(0)
            if len(h)>=56: h.pop(0)
            # Two native frames per plateau, skipping 0..2 transition
            # pictures. Prefer one skipped picture at a gradual edge.
            for lag in (3,2,4):
                if len(b)<lag+2: continue
                diff = b[-1][3+s]-b[-1-lag][3+s]
                if abs(diff)<100: continue
                rise = diff>0
                x,y = (-1,-1-lag) if rise else (-1-lag,-1)
                if min(b[x][1+s],b[x-1][1+s])<max(b[y][1+s],b[y-1][1+s])+25: continue
                if abs(b[x][4-s]-b[y][4-s])>.4*abs(diff): continue
                if min(b[x][0].pk[s],b[x-1][0].pk[s])<140: continue
                on = [b[x-1][0],b[x][0]]
                off = [b[y-1][0],b[y][0]]
                if abs(on[-1].t-off[-1].t)>.28: continue
                result = self.measure(on,off,s)
                if not result: continue
                X,Y,strong = result
                t = on[-1].t
                peak = b[x][3+s]
                low = b[y][3+s]
                # Check an actual return between the two bright intervals.
                for u,i,j,up,hi,lo in h:
                    if up!=rise or not .26<=t-u<=1.05: continue
                    if abs(X-i)>4 or abs(Y-j)>4: continue
                    if min(hi,peak)-max(lo,low)<max(100,.4*abs(diff),.4*(hi-lo)): continue
                    interval = [v for v in b if v[0].t>=u]
                    # Demand two contiguous plateaus that actually differ
                    # across the interval. Ignore isolated extrema.
                    samples = [v[3+s] for v in interval if v[0].t<=t]
                    mid = .5*(min(hi,peak)+max(lo,low))
                    bright = [v>=mid for v in samples]
                    if not .25<=sum(bright)/len(bright)<=.80: continue
                    if sum(a!=c for a,c in zip(bright,bright[1:]))!=2: continue
                    if len(interval)<5: continue
                    if not any(v[0].t<on[0].t and v[3+s]<=max(low,lo) for v in interval[2:]): continue
                    opposite = [v[4-s] for v in interval]
                    if max(opposite)-min(opposite)>max(100,.5*min(abs(diff),hi-lo)): continue
                    lamps = [v[0].pk[1-s] for v in interval]
                    smooth = [a+c for a,c in zip(lamps,lamps[1:])]
                    if max(smooth)-min(smooth)>120: continue
                    # A third matching edge provides an independent
                    # period. A single dip in a steady lamp cannot qualify.
                    if not any(up2==rise and abs(a-X)<=4 and abs(bx-Y)<=4
                               and .75*(t-u)<=u-v<=1.25*(t-u)
                               and min(p,peak,hi)-max(q,low,lo)>=100
                               for v,a,bx,up2,p,q in h): continue
                    self.until = f.t+1.7
                    return s,'confirmed'
                h.append((t,X,Y,rise,peak,low))
                # A single flash needs three ON frames at one paired
                # housing. If the track opens lit, require a short,
                # uninterrupted plateau back to its very first picture.
                if not strong or f.t<=self.first_until: break
                if rise:
                    if lag<3: break
                elif (len(b)<lag+3 or t-b[0][0].t>.45 or
                      min(v[1+s] for v in b[:-lag])<low*.5+100): break
                third = b[x-2][0]
                if b[x-2][1+s]>=low*.5+100 and .075<=t-third.t<=.18:
                    start = self.measure([third,on[0]],off,s)
                    if start and start[2] and abs(start[0]-X)<=2 and abs(start[1]-Y)<=2:
                        # Without a rise, motion can mimic a fall if the
                        # low plateau still contains enough amber for a
                        # whole edge (the 100-unit minimum above).
                        # Use the opposite lens as an independent reference
                        # for registration across the edge, with the same
                        # two-pixel tolerance as within the bright plateau.
                        if not rise and low>=100 and not self.registered(on,off,s): break
                        self.first_until = f.t+1.7
                        return s,'first'
                break

    @staticmethod
    def registered(on,off,s):
        def reference(frames):
            p = np.array([f.p[5:45] for f in frames])
            return _tail_pair(p.mean(0,dtype=np.float32),p)[1-s]
        a,b = reference(on),reference(off)
        return a and b and abs(a[0]-b[0])<=2 and abs(a[1]-b[1])<=2

    @staticmethod
    def measure(on,off,s):
        p = np.array([f.p[5:45] for f in off+on])
        a = p[:2].mean(0,dtype=np.float32)
        d = p[2:].mean(0,dtype=np.float32)
        x0 = 5+48*s
        roi = np.s_[:,x0:x0+38]
        # Require a net gain, not just positive residuals from motion.
        sig = _signal(p[:,:,x0:x0+38]).astype(np.float32)
        z = sig[2:].mean(0)-sig[:2].mean(0)
        net = z.sum()
        z = z.clip(0)
        mass = z.sum()
        if mass<60 or net<.60*mass: return
        yy,xx = np.ogrid[:40,:38]
        x,y = (xx*z).sum()/mass,(yy*z).sum()/mass
        if not 14<=(x+x0-47.5)*(2*s-1)<=30 or not 6<=y<=35: return
        z *= (abs(xx-x)<=6)&(abs(yy-y)<=5)
        if z.sum()<.78*mass: return
        dy,du,dv = ((d[roi]-a[roi])*z[...,None]).sum((0,1))/z.sum()
        if dy<40 or du>-12 or dv>.55*dy: return
        if ((d[roi][...,2]-128)*z).sum()>1.25*((128-d[roi][...,1])*z).sum(): return
        x += x0
        X,Y = round(x),round(y)
        if min(f.peak(Y+9,X+12,6) for f in on)<140: return
        def top(u,n=4):
            return np.partition(u.reshape(4,-1),-n,axis=1)[:,-n:].mean(1)
        # Order statistics can move inside a housing. Compensate
        # illumination before comparing chroma and emitted light.
        exp = p[:,::2,12:84,0].mean((1,2))
        scale = exp.mean()/exp.clip(25)
        def gain(u):
            v = top(u)*scale
            return v[2:].mean()-v[:2].mean()
        crop = p[:,max(0,Y-8):Y+9,X-10:X+11].astype(np.float32)
        lum,u,v = crop.transpose(3,0,1,2)
        amber = np.minimum(128-u,2*(128-u)-(v-128)).clip(0)
        color = gain(amber)
        light = gain((lum-105).clip(0)*amber)
        if color<12 or light<1500: return
        # Hue alone is unstable over saturated brakes. Require a rise
        # in actual luminance or in the independent native Lamp peak.
        brightness = top(lum,16)*scale
        delta = brightness[2:].mean()-brightness[:2].mean()
        peak = min(f.peak(Y+9,X+12,7) for f in on)-max(f.peak(Y+9,X+12,7) for f in off)
        # A saturated core may only grow in area.
        area = (lum*scale[:,None,None]-150).clip(0).sum((1,2))
        if delta<8 and peak<40 and area[2:].mean()-area[:2].mean()<200: return
        if np.ptp(exp)>.12*exp.mean(): return
        other = p[:,:,53-48*s:91-48*s]
        stop = np.array([f.p[:max(6,Y+1),38:58] for f in off+on])
        def change(q):
            v = top(q,8)
            return abs(v[:2].mean()-v[2:].mean())
        if change(other[...,0])>24: return
        for q in (other,stop):
            if change((q[...,2].astype(np.float32)-150).clip(0))>18: return
        if min(f.pk[1-s] for f in on)-max(f.pk[1-s] for f in off)>32: return
        # Without a reliable pair, only repeated flashes can qualify.
        # A single visible opposite lens can corroborate the body axis.
        l,r = _tail_pair(a,p[:2])
        paired = l and r and PX<=r[0]-l[0]<=1.9*PX and abs(l[1]-r[1])<=.24*PX
        if paired:
            tx,ty = r if s else l
            if _outboard(s,x,tx) or abs(x-tx)>9 or not -6<=y-ty<=10: return
        else:
            if color<20 or light<2000: return
            for f in off:
                c,L,R,e = f.car()
                dx = (x+12.5-c)*(2*s-1)
                lens = l if s else r
                aligned = lens and abs(2*c-25-lens[0]-x)<5 and abs(lens[1]-y)<7
                if not 12<=dx<=(R if s else L) or e>10 and not aligned: return
        strong = (paired and net>=220 and color>=25 and light>=3000 and dy>=65 and du<=-22
                  and (delta>=24 or peak>=60) and abs(x-tx)<=6 and abs(y-ty)<=5 and change(other[...,0])<=12
                  and np.ptp([f.pk[1-s] for f in off+on])<=35
                  and np.ptp(top(stop[...,2],8))<=15 and np.ptp(top(other[...,2],8))<=15)
        if screen(on,s,None,False,bool(strong),point_xy=(X+12,Y+9)): return
        return x,y,strong

class PulseTrain:
    """Three compact amber crests and two intervening returns to baseline."""
    def __init__(self):
        self.buf = []
        self.until = -np.inf

    def step(self,f,event,mute):
        b = self.buf
        if event and event[1]!='faint':
            b.clear()
            self.until = f.t+1.7
        if f.t<=mute or f.d>95 or b and f.t-b[-1][0].t>.11: b.clear()
        if f.t<=mute or f.d>95 or f.t<=self.until: return
        a = _signal(f.p[5:45]).reshape(40,2,48)[:,:,5:43].sum((0,2),dtype=np.int32)
        # Store the per-frame energy and the sum of two consecutive frames.
        x,y = int(a[0]),int(a[1])
        b.append((f,x,y,x+b[-1][1] if b else x,y+b[-1][2] if b else y))
        if len(b)>56: b.pop(0)
        if event or len(b)<17: return
        for s in (0,1):
            hi = b[-1][3+s]
            if hi<180 or f.pk[s]<125: continue
            # n spans two periods. Half-frame periods matter on sparse video.
            # The rapid end (5-8 frames) is ambiguous at an unknown rate.
            for n in range(10,min(len(b)-1,37)):
                t = f.t-b[-1-n][0].t
                if t<.48 or t>2: continue
                mid = (n+1)//2
                p,q = b[-1-n][3+s],b[-1-mid][3+s]
                high = min(hi,p,q)
                if high<180 or high<.45*max(hi,p,q): continue
                j,k = (n+2)//4,(3*n+2)//4
                l,r = b[-1-j][3+s],b[-1-k][3+s]
                gap = high-max(l,r)
                if gap<150 or gap<.3*max(l,r) or gap<abs(l-r): continue
                o = 4-s
                opp = [b[-1-i][o] for i in (0,j,mid,k,n)]
                if max(opp)-min(opp)>.55*gap: continue
                # At the fast end a pair of apparent cycles is easily
                # aliased. Require an earlier crest and valley as well.
                if t<.96:
                    first = n+mid
                    if first+2>len(b): continue
                    prev = b[-1-first][3+s]
                    trough = b[-1-n-j][3+s]
                    if min(prev,high)-max(l,r,trough)<.75*gap: continue
                    if abs(b[-1-first][0].t-(f.t-1.5*t))>.12: continue
                group = b[-n-2:]
                if self.check(group,s,t*.5,(0,j,mid,k,n)):
                    self.until = f.t+1.7
                    b.clear()
                    return s,'confirmed'

    @staticmethod
    def check(g,s,period,idx):
        ts = np.array([a[0].t for a in g])
        w = np.cos((ts-ts[-2:].mean())*(2*np.pi/period))
        w -= w.mean()
        v = np.array([a[1:3] for a in g],float)
        v -= v.mean(0)
        dot = w@v
        if dot[s]<.75*np.sqrt((w@w)*(v[:,s]@v[:,s])) or abs(dot[1-s])>.25*dot[s]: return False
        # Reject even a dimmer synchronized flasher on the other side.
        if dot[1-s]>.50*np.sqrt((w@w)*(v[:,1-s]@v[:,1-s])): return False
        pairs = [g[-i-2:len(g)-i] for i in idx]
        # A dim hazard can modulate Lamp even when its colour is washed out.
        other = [sum(a[0].pk[1-s] for a in pair) for pair in pairs]
        if min(other[::2])-max(other[1::2])>=60: return False
        p = np.array([[a[0].p[5:45] for a in pair] for pair in pairs])
        avg = p.mean(1,dtype=np.float32)
        off = avg[1::2].mean(0)
        start = 5+48*s
        roi = np.s_[:,start:start+38]
        sig = _signal(p[:,:,:,start:start+38]).mean(1,dtype=np.float32)
        low = sig[1::2].mean(0)
        yy,xx = np.ogrid[:40,:38]
        xy = []
        # Motion shifts energy between neighbouring pixels. Require net
        # gain as well as a compact positive difference on every crest.
        for i in (0,2,4):
            z = (sig[i]-low).clip(0)
            mass = z.sum()
            if mass<75 or sig[i].sum()-low.sum()<.65*mass: return False
            x,y = (xx*z).sum()/mass,(yy*z).sum()/mass
            if not 13<=(x+start-47.5)*(2*s-1)<=31 or not 9<=y+5<=41: return False
            z *= (abs(xx-x)<=6)&(abs(yy-y)<=5)
            if z.sum()<.78*mass: return False
            patch = avg[i][roi]
            dy,du,dv = ((patch-off[roi])*z[...,None]).sum((0,1))/z.sum()
            if dy<40 or du>-12 or dv>.55*dy: return False
            if ((patch[...,2]-128)*z).sum()>1.25*((128-patch[...,1])*z).sum(): return False
            xy.append((x+start,y))
        if np.ptp(xy,0).max()>5: return False
        x,y = np.mean(xy,0)
        X,Y = round(x),round(y)
        # A steady clipped lamp that moves can leave a large positive
        # residual. Compare the brightest warm pixels anywhere in the
        # housing, independently in each picture, with exposure normalized.
        # A shift within the aperture cannot increase these order statistics.
        def top(a,n=8):
            v = a.reshape(5,2,-1)
            return np.partition(v,-n,axis=-1)[:,:,-n:].mean(-1)
        def rise(v):
            level = (v*scale).mean(1)
            return level[::2].min()-level[1::2].max()
        exposure = p[:,:,::2,12:84,0].mean((2,3))
        scale = exposure.mean()/exposure.clip(25)
        crop = p[:,:,max(0,Y-8):Y+9,X-10:X+11].astype(np.float32)
        lum,u,v = crop.transpose(4,0,1,2,3)
        amber = np.minimum(128-u,2*(128-u)-(v-128)).clip(0)
        # Sample the same area in all five phases. A small emitter
        # dilutes at eight pixels, a wide one can clip the brightest
        # eight while the adjacent pixels still gain light and colour.
        light = (lum-105).clip(0)*amber
        def added(n):
            return rise(top(amber,n))>=12 and rise(top(light,n))>=1500
        if not any(added(n) for n in (8,4,16)): return False
        # The high stop lamp and opposite corner must stay stable too.
        stop = p[:,:,:max(6,Y-4),38:58,2].astype(np.float32)
        opposite = p[:,:,:,53-48*s:91-48*s,0]
        if np.ptp(top((stop-155).clip(0)).mean(1))>20: return False
        if np.ptp(top(opposite).mean(1))>24: return False
        def tail(i):
            a = off[max(0,Y-8):Y+9,5+48*i:43+48*i]
            red = np.minimum(a[...,0]-25,a[...,2]-142).clip(0)
            if i==s:
                red *= abs(np.arange(5+48*i,43+48*i)-x)<=10
            return float(np.partition(red.ravel(),-6)[-6:].mean())
        # Use the same OFF-state housing reference as RedCycles.
        # A reliable pair constrains the outer boundary on both paths.
        left,right = _tail_pair(off,avg[1::2])
        paired = (left and right and PX<=right[0]-left[0]<=1.9*PX and abs(left[1]-right[1])<=.24*PX)
        if paired and any(_outboard(s,a,(right if s else left)[0]) for a,_ in xy): return False
        if min(tail(0),tail(1))<10:
            # In daylight the two unlit lenses can have no red core.
            # Require a strong colour change, a stable rear silhouette
            # across the troughs and a source inside its outer edge.
            if paired or rise(top(amber,4))<24 or rise(top(light,4))<2000: return False
            cars = [a[0].car() for pair in pairs[1::2] for a in pair]
            if max(c[3] for c in cars)>10 or np.ptp([c[0] for c in cars])>4: return False
            for c,l,r,_ in cars:
                if not 12<=(x+12.5-c)*(2*s-1)<=(r if s else l): return False
        on = [a[0] for pair in pairs[::2] for a in pair]
        if min(a.pk[s] for a in on)<120: return False
        for window in (on[:4],on[2:]):
            if screen(window,s,None,False,False,point_xy=(X+12,Y+9)): return False
        return True

class CarDetector:
    def __init__(self,profile='car',audit=None):
        if profile not in ('car','large'): raise ValueError(profile)
        self.large,self.audit = profile=='large',audit
        self.reset()
    def reset(self):
        self.h,self.head,self.last,self.mute = [],[],None,-np.inf
        self.adj = Adjacent()
        self.cycles = RedCycles()
        self.train = PulseTrain()
        self.edges = FlashEdges()
        self.lock,self.rhythm = LockIn(),Rhythm()
        self.repeat,self.history = CoreRepeat(),[]
    def step(self,t,P,Lamp,d,others=None):
        if P is None: return
        prev = self.last
        e = self.primary(t,P,Lamp,d); f = self.h[-1]
        if len(self.h)==1: prev = None
        if others is not None: f.others = tuple(others)
        self.history.append(f)
        if len(self.history)>24: self.history.pop(0)
        event = self.rhythm.step(f,self.large,self.mute,e)
        if event and event[1] in ('first','confirmed'):
            u = self.last if e else None
            if screen(self.h,event[0],u,self.large,event[1]=='first',prev,history=self.history,anchor=self.last):
                event = None
            elif not u:
                lag = self.rhythm.lag
                h,s = self.history,event[0]
                half = lag//2
                off = h[-half-4:-half]
                for on in (h[-4:],h[-lag-4:-lag]):
                    if not isolated(on,off,s,*lamp_point(on,s),f.d):
                        event = None
                        break
        elif not event: event = release(f,self.last)
        rescue = self.repeat.step(f,self.h,self.large,self.mute,event,self.last)
        event = self.lock.step(f,self.last,self.mute,event or rescue)
        extra = self.adj.step(f,event,self.mute)
        confirm = self.cycles.step(f,event or extra,self.mute)
        event = event or extra or confirm
        train = self.train.step(f,event,self.mute) if not self.large else None
        return event or train or (None if self.large else self.edges.step(self.train.buf))
    def primary(self,t,P,Lamp,d):
        t,h = float(t),self.h
        if h and not 0<t-h[-1].t<=.30+1e-9:
            self.reset()
            h = self.h
        if h and t-h[-1].t>.13:
            # Do not span a hole with an assumed continuous ON or OFF plateau.
            # Keep last pulse, lock-in timestamps, red mask and phase.
            self.h = h = []
            self.head = []
            self.rhythm.raw.clear()
            self.rhythm.avg.clear()
            for buf in self.repeat.bufs: buf.clear()
        if len(h)==7: h.pop(0)
        h.append(Frame(t,P,Lamp,d,False))
        if self.head is not None:
            if len(self.head)<10: self.head.append(h[-1])
            elif t-self.head[0].t>1.8: self.head = None
        if len(h)<5: return
        if len(h)<7: h = h[:2]+h[1:]
        f,prev = h[3],self.last
        # After a gap retain a pulse only through its pairing interval.
        if prev and self.head and prev.t<self.head[0].t and f.t-prev.t>1.05:
            self.last = prev = None
        if prev is not None:
            closing = prev.end is None; prev.update(f)
            if (closing and prev.end and prev.strong and prev.side<2 and not prev.sent and self.head and clipped(self.head,prev)):
                prev.sent = True; return prev.side,'confirmed'
            if f.t-prev.t<.38: return
        l,r = (candidate(h,0,self.audit),candidate(h,1,self.audit)) if len(h)==7 else (None,None)
        if self.large and len(h)==7 and not (l or r) and f.l[4:26,12:108].max()>=150:
            b = [Frame(v.t,v.p,v.l,v.d,True) for v in h]; l,r = candidate(b,0,self.audit),candidate(b,1,self.audit)
            if l or r: h = b
        u = l or r
        if (not u and prev and not prev.sent and prev.strong and prev.side<2 and prev.end and .55<=f.t-prev.t<=.85 and .18<=prev.end-prev.t<=.47):
            u = sweep(h,prev) or retry(h,prev)
        if not u:
            if prev and f.t-prev.t<=1.15 or t<=self.mute: return
            b = self.h[-6:] if len(self.h)>=6 else h; l,r = b[3].pk
            if max(l,r)<155 or min(l,r)>140: return
            u = candidate(b,int(r>l),self.audit,True)
            if not u or veto(b,u) or not u.strong or not u.extra and (u.dy is None or abs(u.dy)>5): return
        elif l and r:
            self.mute = f.t+1.05
            if abs(l.y-r.y)>5: return
            u.side = 2
        elif u.wide and not (prev and prev.sent and prev.side==u.side and f.t-prev.t<1.1) and u.y>=18 and u.rise<32 and (u.dy or 0)>0 and h[0].p[::3,::3,0].mean()<55 and crowded(h,u):
            self.mute = max(self.mute,f.t+.25); return
        elif f.t<=self.mute or veto(h,u): return
        if u.side<2: u.strong = (u.strong or u.extra) and f.broad(1-u.side)<110 and (not u.wide or 16<=u.x<=103) and (u.y>=16 or u.extra)
        u.views = [v for v in self.h if v.t>=u.t],self.h[:2]
        self.last = u
        if u.repeats(prev):
            if u.side<2 and u.wide and prev.wide and max(u.rise,prev.rise)<19 and not (u.strong and prev.strong or u.glare and prev.glare and .22<=prev.end-prev.t<=.62):
                fixed = (self.large and min(u.rise,prev.rise)>=5 and .23<=prev.end-prev.t<=.5
                         and abs(u.x-prev.x)<=.15*PX and abs(u.y-prev.y)<=.12*PX
                         and min(v.patch(u.side,u.y,u.x).max(initial=0) for v in h[3:])>=55)
                if not fixed and not getattr(prev,'weak',False):
                    u.weak = True
                    return
            u.sent = True
            if u.side<2: return u.side,'confirmed'
            if not prev.sent: return 0,'hazard'
        elif u.side<2 and u.strong and (not u.wide or u.rise>=9 or u.compact) and (not prev or f.t-prev.t>1.5 or not (prev.sent or prev.strong)): return u.side,'first'
def detect3(t,P,Lamp,d,profile='car',others=None):
    det = CarDetector(profile)
    return [(i,*e) for i,x in enumerate(t) if (e:=det.step(x,P[i],None if Lamp is None else Lamp[i],d[i],None if others is None else others[i]))]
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
