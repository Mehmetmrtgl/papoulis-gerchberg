"""APE'nin ne kadarı yön hatasından? Koşunun adımları (araç çerçevesinde) ve yönü ayrı ayrı GT'ninkiyle değiştirilir, yol yeniden toplanır, yatay APE (en iyi oturtma) ölçülür.  ayir.py <dizi> <kol> ...
  olduğu gibi | yalnız yön hatası (GT adımları + koşunun yönü) | yalnız adım hatası (koşunun adımları + GT yönü)"""
import sys,json,glob; V="/home/mehmet/papoulis-gerchberg-version-claude"; sys.path.insert(0,V+"/vc")
import numpy as np, hoca_yorunge as hy
ko=hy.ko; dz=sys.argv[1]; D=ko.Dizi(dz); G=D.gt()
def ape(p,g):
    a,b=p-p.mean(0),g-g.mean(0); H=a.T@b; u,_,vt=np.linalg.svd(H); d=np.sign(np.linalg.det(vt.T@u.T)); R=vt.T@np.diag([1,d])@u.T; return np.sqrt((((a@R.T)-b)**2).sum(1).mean())
rot=lambda y: np.stack([np.stack([np.cos(y),-np.sin(y)],-1),np.stack([np.sin(y),np.cos(y)],-1)],-2)
for k in sys.argv[2:]:
    for y in sorted(glob.glob(f"{V}/sonuc/fl/{k}_{dz}_f*/olcu.json")):
        r=y[:-10]; P,ok=hy.yukle(r,D); i=np.flatnonzero(ok); p=P[i,1:3]; g=G[i,:2,3]; yk=lambda R: np.unwrap(np.arctan2(R[...,1,0],R[...,0,0])); a=yk(ko.quat_matris(P[i,4:8])); b=yk(G[i,:3,:3])
        o=np.mean((a-b)[:5]); a=a-o; c,s=np.cos(-o),np.sin(-o); p=p@np.array([[c,-s],[s,c]]).T
        am,bm=(a[1:]+a[:-1])/2,(b[1:]+b[:-1])/2; dp,dg=np.diff(p,axis=0),np.diff(g,axis=0); bp=np.einsum("nji,nj->ni",rot(am),dp); bg=np.einsum("nji,nj->ni",rot(bm),dg); top=lambda x: np.r_[[[0,0]],np.cumsum(x,axis=0)]
        yon=top(np.einsum("nij,nj->ni",rot(am),bg)); adim=top(np.einsum("nij,nj->ni",rot(bm),bp)); print(f"{r.rsplit('/',1)[1]:16s} olduğu gibi {ape(p,g):.2f} | yalnız yön hatası {ape(yon,g):.2f} | yalnız adım hatası {ape(adim,g):.2f} | adım boyu oranı {np.linalg.norm(bp,axis=1).sum()/np.linalg.norm(bg,axis=1).sum()-1:+.4f}")
