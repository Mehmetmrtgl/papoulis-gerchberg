"""Yön hatası (koşu − GT, işaretli): yol boyunca mı birikiyor (a), dönüşle mi (b)?  y = a*yol + b*dönüş + c.  yon.py <dizi> <kol> ..."""
import sys,glob,os; V="/home/mehmet/papoulis-gerchberg-version-claude"; sys.path.insert(0,V+"/vc")
import numpy as np, hoca_yorunge as hy
ko=hy.ko; Rq=lambda q: ko.quat_matris(np.asarray(q,float)); yon=lambda R: np.degrees(np.arctan2(R[...,1,0],R[...,0,0]))
dz=sys.argv[1]; D=ko.Dizi(dz); G=D.gt(); yol=np.r_[0,np.cumsum(np.linalg.norm(np.diff(G[:,:3,3],axis=0),axis=1))]
th=np.unwrap(np.radians(yon(G[:,:3,:3]))); th=np.degrees(th)
print(f"== {dz}: yol {yol[-1]:.0f} m, toplam dönüş (net) {th[-1]-th[0]:+.0f}°, mutlak {abs(np.diff(th)).sum():.0f}°")
for k in sys.argv[2:]:
    for y in sorted(glob.glob(f"{V}/sonuc/fl/{k}_{dz}_f*")):
        if not os.path.exists(y+"/olcu.json"): continue
        P,ok=hy.yukle(y,D); i=np.flatnonzero(ok); R=Rq(P[i,4:8]); e=np.unwrap(np.radians(yon(np.einsum("nij,nkj->nik",R,G[i,:3,:3])))); e=np.degrees(e)   # R Rg^T: dünya çerçevesinde yön farkı
        # dünya çerçeveleri arası sabit dönme düşey eksene yakın değilse küçük bir sızıntı olur; c ona gider
        A=np.c_[yol[i]/100,(th[i]-th[i[0]])/360,np.ones(len(i))]; c,*_=np.linalg.lstsq(A,e,rcond=None); r=e-A@c
        import json; o=json.load(open(y+"/olcu.json"))
        print(f"{os.path.basename(y):12s} APE {o['ape_yatay']:.2f} | sonda yön hatası {e[-1]-e[0]:+.2f}° | yolla {c[0]:+.3f} °/100 m | dönüşle {c[1]:+.2f} °/tur | kalan {r.std():.2f}°")
