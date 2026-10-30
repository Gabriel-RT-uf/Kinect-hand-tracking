import numpy as np, math
from collections import deque
from scipy import ndimage as ndi

W,H=320,240; F=285.63; CU,CV=W/2,H/2
ARM_FRONT=90; FWD_MIN=150; HAND_REACH=185; MIN_COMP=40

def render(parts, blind_z=800):
    """parts: list of (points Nx3 mm, playerflag). returns mm depth, player mask."""
    zbuf=np.full((H,W),np.inf); pl=np.zeros((H,W),np.uint8)
    for pts,flag in parts:
        z=pts[:,2]; ok=z>1
        u=np.round(CU+pts[ok,0]*F/z[ok]).astype(int); v=np.round(CV+pts[ok,1]*F/z[ok]).astype(int); zz=z[ok]
        m=(u>=0)&(u<W)&(v>=0)&(v<H)
        for uu,vv,z1 in zip(u[m],v[m],zz[m]):
            if z1<zbuf[vv,uu]: zbuf[vv,uu]=z1; pl[vv,uu]=1 if flag else 0
    mm=np.where(np.isfinite(zbuf),zbuf,0).astype(int)
    mm[(mm<blind_z)|(mm>4000)]=0           # Kinect v1: nada <0,8 m
    pl[mm==0]=0
    return mm,pl

def capsule(a,b,r,step=3.0):
    a=np.array(a,float); b=np.array(b,float); L=np.linalg.norm(b-a); n=max(2,int(L/step))
    pts=[]
    d=(b-a)/L
    # two perpendicular axes
    t=np.array([1,0,0]) if abs(d[0])<0.9 else np.array([0,1,0])
    e1=np.cross(d,t); e1/=np.linalg.norm(e1); e2=np.cross(d,e1)
    for s in np.linspace(0,1,n):
        c=a+(b-a)*s
        for ang in np.arange(0,2*math.pi,step/r):
            pts.append(c+r*(math.cos(ang)*e1+math.sin(ang)*e2))
    return np.array(pts)

def box_front(x0,x1,y0,y1,z,step=4.0):
    xs=np.arange(x0,x1,step); ys=np.arange(y0,y1,step)
    X,Y=np.meshgrid(xs,ys); return np.stack([X.ravel(),Y.ravel(),np.full(X.size,z)],1)

def scene(hand_z=1450, fingers=1, shelf=True, wrist=None):
    parts=[]
    parts.append((box_front(-190,190,-250,350,2000),True))              # torso
    parts.append((capsule((0,-380,2000),(0,-380,2000.1),95,2.0),True))  # head
    # right arm = image left (x<0). upper arm, forearm, hand
    sh=(-190,-230,2000); el=(-240,30,1900)
    wr=(-215,-120,hand_z+190) if wrist is None else wrist
    parts.append((capsule(sh,el,40),True)); parts.append((capsule(el,wr,32),True))
    hand_dir=np.array([0,-1,-0.35]); hand_dir/=np.linalg.norm(hand_dir)
    wr=np.array(wr,float); palm_end=wr+hand_dir*100
    parts.append((capsule(wr,palm_end,40),True))
    for k in range(fingers):
        off=np.array([-27+18*k,0,0])
        parts.append((capsule(palm_end+off,palm_end+off+hand_dir*85,9,2.0),True))
    # left arm resting at the side (same depth as body)
    parts.append((capsule((190,-230,2000),(235,60,1990),40),True))
    parts.append((capsule((235,60,1990),(215,300,1960),32),True))
    if shelf:   # NOT a player; nearer than torso
        parts.append((box_front(330,700,-420,320,1500),False))
    return parts, dict(shoulder=(sh), palm=palm_end, tip=palm_end+hand_dir*85)

def xyz(u,v,z): return np.stack([(u-CU)*z/F,(v-CV)*z/F,z],-1)

def track(mm,pl,sh_px,body_z,right_sign,target_side,prev=None):
    cont=lambda z:18+z//100
    front=body_z-ARM_FRONT
    cand=(pl>0)&(mm>0)&(mm<=front)
    seen=np.zeros_like(cand); comps=[]
    S3=xyz(sh_px[0],sh_px[1],body_z)
    for v0 in range(H):
        for u0 in range(W):
            if not cand[v0,u0] or seen[v0,u0]: continue
            q=deque([(u0,v0)]); seen[v0,u0]=True; pix=[]
            while q:
                u,v=q.popleft(); pix.append((u,v)); d=mm[v,u]
                for du in(-1,0,1):
                    for dv in(-1,0,1):
                        if du==0 and dv==0: continue
                        a,b=u+du,v+dv
                        if 0<=a<W and 0<=b<H and cand[b,a] and not seen[b,a] and abs(int(mm[b,a])-int(d))<=cont(d):
                            seen[b,a]=True; q.append((a,b))
            if len(pix)>=MIN_COMP: comps.append(np.array(pix))
    best=None
    for pix in comps:
        us,vs=pix[:,0],pix[:,1]; zs=mm[vs,us]; P=xyz(us,vs,zs)
        dist=np.linalg.norm(P-S3,axis=1)
        # farthest-from-shoulder cluster (robust to flying pixels)
        order=np.sort(dist)[::-1]
        dtip=order[min(5,len(order)-1)]          # 6th farthest
        sel=dist>=dtip-5
        tip3=P[dist>=dtip-40].mean(0) if (dist>=dtip-40).sum()>=3 else P[sel].mean(0)
        fwd=body_z-tip3[2]
        if fwd<FWD_MIN or not(200<=dtip<=900): continue
        lateral=(tip3[0]-S3[0])*right_sign
        if target_side and lateral*target_side < -120: continue
        score=dtip
        if prev is not None:
            dp=np.linalg.norm(tip3-prev); score+= 300 if dp<=150 else (-400 if dp>300 else 0)
        if best is None or score>best[0]: best=(score,pix,P,dist,tip3,lateral)
    if best is None: return None
    _,pix,P,dist,tip3,lateral=best
    dt=np.linalg.norm(P-tip3,axis=1)
    hand=pix[dt<=HAND_REACH]; fore=pix[dt>HAND_REACH]
    return dict(tip3=tip3,hand=hand,fore=fore,lateral=lateral,ncomp=len(comps))

if __name__=='__main__':
    for hz in (1700,1450,1250):
        for tgt,name in ((+1,'right'),(-1,'left'),(0,'auto')):
            parts,gt=scene(hand_z=hz)
            mm,pl=render(parts)
            r=track(mm,pl,(CU-190*F/2000,CV-230*F/2000),2000,right_sign=-1,target_side=tgt)
            if r is None: print(hz,name,'-> none'); continue
            err=np.linalg.norm(r['tip3']-gt['tip'])
            print(f"hand z={hz} target={name:5s} comps={r['ncomp']} tip err={err:5.0f} mm  lateral={r['lateral']:+.0f}  hand px={len(r['hand'])} fore px={len(r['fore'])}")
