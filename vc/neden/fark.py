"""Kolların yön hatası yolun neresinde ayrılıyor? 100 m'lik dilimlerde yön hatasındaki değişim (°), fazların ortalaması; <taban> koluna göre fark.  fark.py <dizi> <taban> <kol> ..."""
import sys,glob; V="/home/mehmet/papoulis-gerchberg-version-claude"; sys.path.insert(0,V+"/vc")
import numpy as np, hoca_yorunge as hy
ko=hy.ko; dz=sys.argv[1]; D=ko.Dizi(dz); G=D.gt(); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(G[:,:3,3],axis=0),axis=1))]; yon=lambda R: np.degrees(np.unwrap(np.arctan2(R[...,1,0],R[...,0,0]))); X=np.arange(0,s[-1],100.0); yg=yon(G[:,:3,:3])
def eg(k):
    o=[]
    for y in sorted(glob.glob(f"{V}/sonuc/fl/{k}_{dz}_f*/olcu.json")):
        P,ok=hy.yukle(y[:-10],D); i=np.flatnonzero(ok); e=yon(np.einsum("nij,nkj->nik",ko.quat_matris(P[i,4:8]),G[i,:3,:3])); o.append(np.interp(X,s[i],e)-e[0])
    return np.array(o)
kol=sys.argv[2:]; E={k:eg(k) for k in kol}; print("yol   dönüş  "+" ".join(f"{k:>9s}" for k in kol)+"   (100 m'deki yön hatası değişimi, °)")
for j in range(len(X)-1):
    d=np.abs(np.diff(np.interp(np.arange(X[j],X[j+1]+1,5.0),s,yg))).sum(); print(f"{X[j]:5.0f} {d:5.0f}° "+" ".join(f"{np.mean(E[k][:,j+1]-E[k][:,j]):+9.2f}" for k in kol))
print("toplam       "+" ".join(f"{np.mean(E[k][:,-1]):+9.2f}" for k in kol)); print("dilim std    "+" ".join(f"{np.std(np.diff(E[k].mean(0))):9.2f}" for k in kol))
