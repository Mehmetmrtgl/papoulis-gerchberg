"""Algoritmanın kazancı yolun neresinde oluşuyor? Bir kolun yön hatası eğrisinde [a,b] m arasındaki değişim, başka kolunkiyle değiştirilip yol GT adımlarıyla yeniden toplanır; yalnız yön hatasından gelen APE.  donus.py <dizi> <a> <b> <kol> <yerine>"""
import sys,glob; V="/home/mehmet/papoulis-gerchberg-version-claude"; sys.path[:0]=[V+"/vc",V+"/vc/neden"]
import numpy as np, hoca_yorunge as hy
ko=hy.ko; dz,a,b,k1,k2=sys.argv[1],float(sys.argv[2]),float(sys.argv[3]),sys.argv[4],sys.argv[5]; D=ko.Dizi(dz); G=D.gt(); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(G[:,:3,3],axis=0),axis=1))]; yk=lambda R: np.unwrap(np.arctan2(R[...,1,0],R[...,0,0])); yg=yk(G[:,:3,:3])
def ape(p,g):
    x,y=p-p.mean(0),g-g.mean(0); u,_,vt=np.linalg.svd(x.T@y); R=vt.T@np.diag([1,np.sign(np.linalg.det(vt.T@u.T))])@u.T; return np.sqrt((((x@R.T)-y)**2).sum(1).mean())
def eg(k,f):
    P,ok=hy.yukle(f"{V}/sonuc/fl/{k}_{dz}_f{f}",D); i=np.flatnonzero(ok); e=yk(np.einsum("nij,nkj->nik",ko.quat_matris(P[i,4:8]),G[i,:3,:3])); return np.interp(s,s[i],e)
def yol(e): m=yg+e; m=(m[1:]+m[:-1])/2; bm=(yg[1:]+yg[:-1])/2; d=np.diff(G[:,:2,3],axis=0); c,q=np.cos(m-bm),np.sin(m-bm); return ape(np.r_[[[0,0]],np.cumsum(np.c_[c*d[:,0]-q*d[:,1],q*d[:,0]+c*d[:,1]],0)],G[:,:2,3])
for f in (0,1,2):
    try: e1,e2=eg(k1,f),eg(k2,f)
    except Exception: continue
    ia,ib=np.searchsorted(s,a),np.searchsorted(s,b); y=e1.copy(); fark=(e2[ib]-e2[ia])-(e1[ib]-e1[ia]); y[ia:ib]=e1[ia]+(e2[ia:ib]-e2[ia]); y[ib:]=e1[ib:]+fark; print(f"{dz} f{f} yön hatasından gelen APE: {k1} {yol(e1):.2f} | {k2} {yol(e2):.2f} | {k1}, yalnız {a:.0f}-{b:.0f} m arası {k2} gibi: {yol(y):.2f} (oradaki fark {np.degrees(-fark):+.2f}°)")
