import numpy as np, math, itertools
from scipy import ndimage as ndi
import hand as H

def make(pxmm, fingers, rng, noise=0.04, round_palm=True):
    half=int(260*pxmm); S=2*half+1
    ys,xs=np.mgrid[-half:half+1,-half:half+1]; X=xs/pxmm; Y=ys/pxmm
    if round_palm: m=((X/42)**2+(Y/48)**2)**1.0<=1.0
    else: m=(np.abs(X)<=40)&(np.abs(Y)<=45)
    m|=(np.abs(X)<=28)&(Y>=40)&(Y<=300)
    F={'index':(-24,-38,-12,72,17),'middle':(-6,-44,-2,80,17),'ring':(12,-42,9,73,16),
       'pinky':(28,-34,22,57,14),'thumb':(-38,-8,-62,55,20)}
    for n in fingers:
        bx,by,ang,L,w=F[n]; a=math.radians(ang)
        m|=H.seg_dist(X,Y,bx,by,bx+L*math.sin(a),by-L*math.cos(a))<=w/2
    # boundary noise: flip random boundary pixels
    edge=m^ndi.binary_erosion(m)
    flip=(rng.random(m.shape)<noise)&(edge|ndi.binary_dilation(edge))
    return m^flip, S

def analyze(m,pxmm,thr_k,prom_k,smooth_k,win):
    dt=ndi.distance_transform_edt(m); mx=dt.max()
    ys,xs=np.nonzero(dt>=0.85*mx); Py,Px=ys.mean(),xs.mean(); R=mx
    S=m.shape[0]; yy,xx=np.mgrid[0:S,0:S]
    comp=m&(((yy-Py)*-1)>=-1.25*R)   # fingers up, forearm cut below
    lab,_=ndi.label(comp); comp=lab==lab[int(round(Py)),int(round(Px))]
    N=144; maxR=min(S//2-2,int(4.0*R)); rad=np.zeros(N)
    for i in range(N):
        a=2*math.pi*i/N; ux,uy=math.cos(a),math.sin(a)
        if -uy < -0.48: continue
        far=0; r=1.0; miss=0
        while r<=maxR:
            x=int(round(Px+ux*r)); y=int(round(Py+uy*r))
            if x<0 or y<0 or x>=S or y>=S: break
            if comp[y,x]: far=r; miss=0
            else:
                miss+=1
                if miss>2: break      # contiguous walk (new)
            r+=0.75
        rad[i]=far
    sm=np.zeros(N)
    for i in range(N):
        s=w=0
        for k in range(-smooth_k,smooth_k+1):
            ww=smooth_k+1-abs(k); s+=rad[(i+k)%N]*ww; w+=ww
        sm[i]=s/w
    thr=thr_k*R; prom=max(1.8,prom_k*R); cand=[]
    for i in range(N):
        v=sm[i]
        if v<thr or v<sm[i-1] or v<sm[(i+1)%N]: continue
        lm=min(sm[(i+k)%N] for k in range(-win,win+1))
        if v-lm>=prom: cand.append((v-lm+0.08*v,i))
    cand.sort(reverse=True); sel=[]
    for h,i in cand:
        if len(sel)>=5: break
        if all(min(abs(i-j),N-abs(i-j))>=4 for j in sel): sel.append(i)
    return len(sel)

poses={0:[], 1:['index'], 2:['index','middle'], 3:['index','middle','ring'],5:['index','middle','ring','pinky','thumb']}
def score(thr_k,prom_k,smooth_k,win,trials=6):
    res={}
    for dist in (1.0,1.5,2.0):
        pxmm=285.63/(dist*1000)
        for want,f in poses.items():
            ok=0
            for t in range(trials):
                rng=np.random.default_rng(100*t+want)
                m,S=make(pxmm,f,rng)
                ok+= analyze(m,pxmm,thr_k,prom_k,smooth_k,win)==want
            res[(dist,want)]=ok/trials
    return res
best=[]
for thr_k,prom_k,sk,win in itertools.product((1.5,1.7,1.9,2.1),(0.2,0.3,0.4),(1,2,3),(5,7,9)):
    r=score(thr_k,prom_k,sk,win,trials=4)
    # weight 0/1/2 (what matters for clicking) higher
    s=sum(v*(3 if k[1] in (0,1,2) else 1) for k,v in r.items())
    best.append((s,thr_k,prom_k,sk,win))
best.sort(reverse=True)
for b in best[:6]: print(b)
mx=sum((3 if w in (0,1,2) else 1) for d in (1,1.5,2) for w in poses)
print('max score',mx)
s,tk,pk,sk,win=best[0]
r=score(tk,pk,sk,win,trials=10)
print('chosen',tk,pk,sk,win)
for dist in (1.0,1.5,2.0):
    print(dist,'m',{w:r[(dist,w)] for w in poses})
