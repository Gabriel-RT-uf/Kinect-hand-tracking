import numpy as np, math
from arm import render, capsule, box_front, xyz, W,H,F,CU,CV
import arm2

def unit(v): v=np.array(v,float); return v/np.linalg.norm(v)

def scene2(body_z, wall=True, fingers=2):
    """Braço com proporções reais: braço 300, antebraço 250, mão 190 (palma 100 + dedos 85)."""
    parts=[]
    parts.append((box_front(-190,190,-250,350,body_z),True))
    parts.append((capsule((0,-380,body_z),(0,-380,body_z+0.1),95,2.0),True))
    S=np.array([-190,-230,body_z],float)
    E=S+unit((-0.07,0.38,-0.92))*300
    Wr=E+unit((0.05,-0.30,-0.95))*250
    hd=unit((0,-0.85,-0.5)); PE=Wr+hd*100
    parts.append((capsule(S,E,40),True)); parts.append((capsule(E,Wr,32),True))
    parts.append((capsule(Wr,PE,40),True))
    for k in range(fingers):
        off=np.array([-27+18*k,0,0]); parts.append((capsule(PE+off,PE+off+hd*85,9,2.0),True))
    parts.append((capsule((190,-230,body_z),(235,60,body_z-10),40),True))   # braço esquerdo em repouso
    if wall: parts.append((box_front(-1500,1500,-1200,1200,3200,step=14.0),False))
    gt=dict(palm=PE-hd*50, tip=PE+hd*85, nearest=min(Wr[2],PE[2],(PE+hd*85)[2]))
    return parts,gt

def analyze_fixed(mm,pl,body_z,target=+1):
    sh=(CU, CV-230*F/body_z)
    r=arm2.analyze(mm,pl,sh,body_z,-1,target)
    return r

# Referência sincronizada com o detector C#: desconhecidos >= 30% e ponta < 980 mm.
def verdict(r):
    if 'tip' not in r: return r['reason']
    return f"tipZ={r['tip'][2]:.0f} unk={r['unk']:.2f} blind(C# <980)={r['blind']}  blind(recalculado)={ (r['unk']>=0.30) and r['tip'][2]<980 }"

for wall in (True,False):
    print(f"== {'com parede ao fundo (3,2 m)' if wall else 'sem fundo válido (quarto grande / >4 m)'}")
    for body_z in (2000,1700,1500,1300,1150):
        parts,gt=scene2(body_z,wall=wall); mm,pl=render(parts)
        r=analyze_fixed(mm,pl,body_z)
        print(f"  tronco a {body_z/1000:.2f} m | parte mais próxima da mão: {gt['nearest']:.0f} mm | {verdict(r)}")
