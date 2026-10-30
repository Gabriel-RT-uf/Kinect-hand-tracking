import numpy as np, math
from collections import deque
from arm import render, capsule, box_front, xyz, W,H,F,CU,CV

ARM_FRONT=90; FWD_MIN=150; REACH=200.0; MIN_COMP=40

def analyze(mm,pl,sh_px,body_z,right_sign,target,blind_check=True):
    front=body_z-ARM_FRONT; cont=lambda z:18+z//100
    S3=xyz(sh_px[0],sh_px[1],body_z)
    seen=np.zeros((H,W),bool); comps=[]
    for v0 in range(H):
        for u0 in range(W):
            d0=mm[v0,u0]
            if d0<=0 or pl[v0,u0]==0 or d0>front or seen[v0,u0]: continue
            q=deque([(u0,v0)]); seen[v0,u0]=True; pix=[]
            while q:
                u,v=q.popleft(); pix.append((u,v)); d=mm[v,u]
                for dv in(-1,0,1):
                    for du in(-1,0,1):
                        if du==dv==0: continue
                        a,b=u+du,v+dv
                        if 0<=a<W and 0<=b<H and not seen[b,a]:
                            dq=mm[b,a]
                            if dq>0 and dq<=front and pl[b,a]!=0 and abs(int(dq)-int(d))<=cont(d):
                                seen[b,a]=True; q.append((a,b))
            if len(pix)>=MIN_COMP: comps.append(np.array(pix))
    if not comps: return dict(reason='no comps')
    best=None; why=None
    for pix in comps:
        P=xyz(pix[:,0],pix[:,1],mm[pix[:,1],pix[:,0]].astype(float))
        dist=np.linalg.norm(P-S3,axis=1)
        bins=(dist/10).astype(int).clip(0,139); hist=np.bincount(bins,minlength=140)
        cum=0;cut=0
        for b in range(139,-1,-1):
            cum+=hist[b]
            if cum>=6: cut=b*10.0; break
        sel=dist>=cut
        tip=P[sel].mean(0); tuv=pix[sel].mean(0)
        if body_z-tip[2]<FWD_MIN: why='not forward'; continue
        if cut<200 or cut>950: why='reach'; continue
        lat=(tip[0]-S3[0])*right_sign
        if target and lat*target<-120: why='other side'; continue
        if best is None or cut>best[0]: best=(cut,pix,P,tip,tuv,lat)
    if best is None: return dict(reason=why)
    _,pix,P,tip,tuv,lat=best
    dt=np.linalg.norm(P-tip,axis=1); isH=dt<=REACH
    hand=pix[isH]; fore=pix[~isH]
    # growth into non-player pixels (same surface, within reach+15)
    comp=np.zeros((H,W),bool); comp[hand[:,1],hand[:,0]]=True
    q=deque(map(tuple,hand)); grown=0
    while q:
        u,v=q.popleft(); d=mm[v,u]
        for dv in(-1,0,1):
            for du in(-1,0,1):
                if du==dv==0: continue
                a,b=u+du,v+dv
                if 0<=a<W and 0<=b<H and not comp[b,a]:
                    dq=mm[b,a]
                    if dq>0 and dq<=front and abs(int(dq)-int(d))<=cont(d):
                        p3=xyz(a,b,float(dq))
                        if np.linalg.norm(p3-tip)<=REACH+15:
                            comp[b,a]=True; q.append((a,b)); grown+=1
    foreC=fore.mean(0) if len(fore)>=12 else None
    ppm=F/tip[2]
    # blind check
    d2=(tuv-foreC) if foreC is not None else (tuv-np.array(sh_px))
    n=np.linalg.norm(d2); d2=d2/n if n>=1 else np.array([0,-1.0])
    rb=max(4,int(round(70*ppm))); c=(tuv+d2*rb)
    unk=tot=0
    for dy in range(-rb,rb+1):
        for dx in range(-rb,rb+1):
            if dx*dx+dy*dy>rb*rb: continue
            x,y=int(round(c[0]))+dx,int(round(c[1]))+dy
            if 0<=x<W and 0<=y<H:
                tot+=1; unk+= mm[y,x]<=0
    blind = tot>=12 and unk>=0.30*tot and tip[2]<980
    return dict(tip=tip,lat=lat,hand=int(comp.sum()),grown=grown,fore=len(fore),blind=blind,unk=unk/max(tot,1),
                foreC=foreC,tuv=tuv)

def run(name,parts,gt,target=+1,**kw):
    mm,pl=render(parts,**kw.get('r',{}))
    if kw.get('strip_fingers_player'):
        # simulate PlayerIndex failing on thin fingers: clear player flag above the palm
        vs,us=np.nonzero((pl>0)); 
    r=analyze(mm,pl,(CU,CV-230*F/2000),2000,-1,target)
    if 'tip' not in r: print(f"{name:34s} -> {r['reason']}"); return r
    err=np.linalg.norm(r['tip']-gt['tip'])
    print(f"{name:34s} tip err={err:4.0f}mm side={'R' if r['lat']>0 else 'L'} hand px={r['hand']:4d} (grown {r['grown']:3d}) blind={r['blind']} unk={r['unk']:.2f}")
    return r

if __name__=='__main__':
    parts,gt=scene=None,None
    from arm import scene
    print("== cenário normal, mão a diferentes distâncias (alvo = direita)")
    for hz in (1400,1250,1100):
        parts,gt=scene(hand_z=hz,fingers=2); run(f"mão a ~{hz/1000:.2f} m, sem estante",parts,gt) if False else None
        parts,gt=scene(hand_z=hz,fingers=2); run(f"mão z={hz}, com estante",parts,gt)
    print("== zona cega (mão recua para <0,8 m)")
    for hz in (1000,850,700,600):
        parts,gt=scene(hand_z=hz,fingers=2); mm,pl=render(parts)
        r=analyze(mm,pl,(CU,CV-230*F/2000),2000,-1,+1)
        if 'tip' not in r: print(f"hand z={hz}: {r['reason']}"); continue
        print(f"hand z={hz}: blind={r['blind']} unk={r['unk']:.2f} tipZ={r['tip'][2]:.0f}  (true palm z={gt['palm'][2]:.0f}, true tip z={gt['tip'][2]:.0f})")
    print("== alvo errado: esquerda com braço direito estendido")
    parts,gt=scene(hand_z=1300,fingers=2); mm,pl=render(parts)
    for tgt,name in ((+1,'direita'),(-1,'esquerda'),(0,'auto')):
        r=analyze(mm,pl,(CU,CV-230*F/2000),2000,-1,tgt); print(f"alvo {name:8s}:",'achou' if 'tip' in r else r['reason'])
    print("== estante que se sobrepõe ao braço na imagem (mesma coluna, mais perto que o tronco, sem PlayerIndex)")
    parts,gt=scene(hand_z=1300,fingers=2,shelf=False)
    parts.append((box_front(-330,-120,-300,200,1650),False))   # objeto não-pessoa na frente do braço, z=1,65 m
    mm,pl=render(parts); r=analyze(mm,pl,(CU,CV-230*F/2000),2000,-1,+1)
    print('achou' if 'tip' in r else r['reason'], '' if 'tip' not in r else f"tip err={np.linalg.norm(r['tip']-gt['tip']):.0f} mm hand px={r['hand']}")
    print("== PlayerIndex falhando nos dedos (cresce a máscara)")
    parts,gt=scene(hand_z=1300,fingers=2); mm,pl=render(parts)
    ys,xs=np.nonzero(pl>0); top=np.nonzero((pl>0)&(np.arange(H)[:,None]< (np.where(pl>0)[0].min()+10)))   # remove 10 linhas do topo (dedos)
    pl2=pl.copy(); pl2[:np.where(pl>0)[0].min()+10,:]=0
    r=analyze(mm,pl2,(CU,CV-230*F/2000),2000,-1,+1); print(f"hand px={r['hand']} grown={r['grown']} tip err={np.linalg.norm(r['tip']-gt['tip']):.0f}")
