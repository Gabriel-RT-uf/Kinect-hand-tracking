import numpy as np, math
from scipy import ndimage as ndi

def seg_dist(X,Y,ax,ay,bx,by):
    dx,dy=bx-ax,by-ay; l2=dx*dx+dy*dy
    t=np.clip(((X-ax)*dx+(Y-ay)*dy)/l2,0,1)
    return np.hypot(X-(ax+t*dx),Y-(ay+t*dy))

def make_hand(pxmm, fingers, rng, noise_mm=0.0):
    # mm-space hand, fingers up (-y). returns bool mask grid centred on palm
    half=int(260*pxmm); S=2*half+1
    ys,xs=np.mgrid[-half:half+1,-half:half+1]
    X=xs/pxmm; Y=ys/pxmm
    m=np.zeros_like(X,bool)
    # palm: rounded box 80 x 90
    m|=(np.abs(X)<=40)&(np.abs(Y)<=45)
    # forearm
    m|=(np.abs(X)<=28)&(Y>=40)&(Y<=300)
    # fingers: (name, base x, base y, angle deg from up, length, width)
    F={'index':(-27,-45,-5,70,17),'middle':(-9,-45,0,78,17),'ring':(9,-45,4,72,16),
       'pinky':(27,-42,10,56,14),'thumb':(-38,-5,-50,55,20)}
    for name in fingers:
        bx,by,ang,L,w=F[name]; a=math.radians(ang)
        tx,ty=bx+L*math.sin(a),by-L*math.cos(a)
        m|=seg_dist(X,Y,bx,by,tx,ty)<=w/2
    return m,S

def analyze(m,pxmm,thr_k,prom_k,verbose=False):
    R_exp=42*pxmm
    dt=ndi.distance_transform_edt(m)
    mx=dt.max(); ys,xs=np.nonzero(dt>=0.85*mx); Py,Px=ys.mean(),xs.mean()
    R=mx
    dirX,dirY=0,-1
    S=m.shape[0]
    # cut forearm
    yy,xx=np.mgrid[0:S,0:S]
    proj=(xx-Px)*dirX+(yy-Py)*dirY
    comp=m&(proj>=-1.25*R)
    N=144; maxR=min(S//2-2,int(4.0*R))
    rad=np.zeros(N)
    for i in range(N):
        a=2*math.pi*i/N; ux,uy=math.cos(a),math.sin(a)
        if ux*dirX+uy*dirY < -0.48: continue
        far=0
        r=1.0
        while r<=maxR:
            x=int(round(Px+ux*r)); y=int(round(Py+uy*r))
            if x<0 or y<0 or x>=S or y>=S: break
            if comp[y,x]: far=r
            r+=0.75
        rad[i]=far
    sm=np.zeros(N)
    for i in range(N):
        s=w=0
        for k in range(-4,5):
            ww=5-abs(k); s+=rad[(i+k)%N]*ww; w+=ww
        sm[i]=s/w
    thr=max(R+2,thr_k*R); prom=max(1.8,prom_k*R)
    cand=[]
    for i in range(N):
        v=sm[i]
        if v<thr or v<sm[i-1] or v<sm[(i+1)%N]: continue
        lm=min(sm[(i+k)%N] for k in range(-9,10))
        p=v-lm
        if p>=prom: cand.append((p+0.08*v,i))
    cand.sort(reverse=True); sel=[]
    for h,i in cand:
        if len(sel)>=5: break
        if all(min(abs(i-j),N-abs(i-j))>=7 for j in sel): sel.append(i)
    return len(sel), R/R_exp, thr/R

