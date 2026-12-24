"""Gerçek 64 kanallı LiDAR'ın kendi içindeki düzenli açı/uzaklık hatası: tarama çiftleri (i, i+K), dönüş GT'den sabit, öteleme+roll+pitch her çiftte serbest.
Bilinmeyenler: 24 azimut dilimi ve 64 halka için (azimut, uzaklık, düşey açı) düzeltmesi.  kalib.py <süreç> <çift sayısı> <çıktı.npz> <dizi> ... [--on eski.npz]"""
import sys; V="/home/mehmet/papoulis-gerchberg-version-claude"; sys.path[:0]=[V+"/vc",V+"/lvio/kitti",V+"/scripts/kitti"]
import numpy as np, hoca_girdi as h
from scipy.spatial import cKDTree
from multiprocessing import Pool
ko=h.ko; NA=24; NP=3*(NA+64)
def uygula(xyz,ring,c):
    """c: (NA+64)x3 düzeltme (rad, m, rad); azimutta dilimler arası doğrusal ara değer."""
    x=xyz.astype(float); r=np.linalg.norm(x,axis=1); az=np.arctan2(x[:,1],x[:,0]); el=np.arcsin(np.clip(x[:,2]/np.maximum(r,1e-9),-1,1)); u=(az/(2*np.pi)*NA)%NA; k=np.floor(u).astype(int)%NA; f=(u-np.floor(u))[:,None]; d=(1-f)*c[k]+f*c[(k+1)%NA]+c[NA+ring]
    az,r,el=az+d[:,0],r+d[:,1],el+d[:,2]; return np.c_[r*np.cos(el)*np.cos(az),r*np.cos(el)*np.sin(az),r*np.sin(el)]
def yer(p,ring):
    r=np.linalg.norm(p,axis=1); az=np.arctan2(p[:,1],p[:,0]); rh=np.hypot(p[:,0],p[:,1]); u=(az/(2*np.pi)*NA)%NA; k=np.floor(u).astype(int)%NA; f=u-np.floor(u)
    return k,f,np.stack([np.c_[-p[:,1],p[:,0],0*r],p/r[:,None],np.c_[-p[:,0]*p[:,2]/rh,-p[:,1]*p[:,2]/rh,rh]],1)
def is_(a):
    dz,liste,c=a; D=ko.Dizi(dz); G=D.gt(); P=ko.PozTablosu.matrislerden(D.t_tetik,G); H,g=np.zeros((NP,NP)),np.zeros(NP); n0=0; ist=[]
    def al(i,f):
        x=next(h.akis(f"{h.V}/veri/bag/{dz}/lidar_64.bag",i,i+1))[2]; x=x[f::2]; s=D.t_bas[i]+x["time"].astype(float)
        if not P.kapsar([s.min(),s.max()]).all(): return None
        rr=x["ring"].astype(int); q=x["xyz"].astype(float) if c is None else uygula(x["xyz"],rr,c); m=(np.linalg.norm(q,axis=1)>3)&(np.linalg.norm(q,axis=1)<45); q,rr,s=q[m],rr[m],s[m]; return ko.sensore(ko.dunyaya(q,s,P),P,D.t_tetik[i]),rr
    for i,K in liste:
        A,B=al(i,0),al(i+K,1)
        if A is None or B is None: continue
        (A,ra),(B,rb)=A,B; dT=np.linalg.inv(G[i])@G[i+K]; R,t=dT[:3,:3],dT[:3,3]; sec=np.random.default_rng(i).choice(len(B),min(14000,len(B)),False); B,rb=B[sec],rb[sec]; W=B@R.T+t; T=cKDTree(A); dd,nn=T.query(W,k=8,distance_upper_bound=0.6); ok=np.isfinite(dd).all(1); B,rb,W,nn=B[ok],rb[ok],W[ok],nn[ok]
        N=A[nn]; m=N.mean(1); Q=N-m[:,None]; w,v=np.linalg.eigh(np.einsum("nki,nkj->nij",Q,Q)/8); n=v[:,:,0]; e0=np.einsum("ni,ni->n",W-m,n); z=(w[:,0]<0.0009)&(w[:,1]>0.003)&(abs(e0)<0.3); B,rb,W,nn,n,e0=B[z],rb[z],W[z],nn[z],n[z],e0[z]
        if len(B)<800: continue
        J=np.zeros((len(B),NP)); ii=np.arange(len(B)); k,f,U=yer(B,rb); d=np.einsum("ni,nji->nj",n@R,U)           # yeni taramadaki noktanın payı
        for j in range(3): np.add.at(J,(ii,3*k+j),(1-f)*d[:,j]); np.add.at(J,(ii,3*((k+1)%NA)+j),f*d[:,j]); np.add.at(J,(ii,3*(NA+rb)+j),d[:,j])
        for q in range(0,8,2):                                                                                   # eski taramadaki düzlem noktalarının payı
            l=nn[:,q]; k,f,U=yer(A[l],ra[l]); d=-np.einsum("ni,nji->nj",n,U)/4
            for j in range(3): np.add.at(J,(ii,3*k+j),(1-f)*d[:,j]); np.add.at(J,(ii,3*((k+1)%NA)+j),f*d[:,j]); np.add.at(J,(ii,3*(NA+ra[l])+j),d[:,j])
        C=np.cross(W,n); S=np.c_[C[:,:2],n]; x=np.zeros(5)
        for _ in range(3): e=e0+S@x; ag=1/(1+(e/0.03)**2); x=x-np.linalg.solve((S*ag[:,None]).T@S+1e-6*np.eye(5),(S*ag[:,None]).T@e)
        e=e0; SW=S*ag[:,None]; Hss=np.linalg.inv(SW.T@S+1e-6*np.eye(5)); JS=J.T@SW; H+=(J*ag[:,None]).T@J-JS@Hss@JS.T; g+=(J*ag[:,None]).T@e-JS@Hss@(SW.T@e); n0+=1
        yw=np.c_[C[:,2],S]; hy=(yw*ag[:,None]).T@yw; ist.append((np.linalg.norm(t),np.degrees(-np.linalg.solve(hy+1e-6*np.eye(6),(yw*ag[:,None]).T@e)[0])))
    return H,g,n0,ist
if __name__=="__main__":
    a=sys.argv[1:]; on=None
    if "--on" in a: j=a.index("--on"); on=np.load(a[j+1])["c"]; del a[j:j+2]
    n,m,ck,dl=int(a[0]),int(a[1]),a[2],a[3:]; J=[]
    for dz in dl:
        N=ko.Dizi(dz).n; L=[(int(i),K) for K in (5,12) for i in np.linspace(5,N-K-5,m//2)]; J+=[(dz,L[k::n],on) for k in range(n)]
    with Pool(n) as p: S=p.map(is_,J,chunksize=1)
    H,g=sum(s[0] for s in S),sum(s[1] for s in S); say=sum(s[2] for s in S); I=np.array([q for s in S for q in s[3]]); o=np.degrees([0.02,0,0.02])*0; ol=np.tile([1/np.radians(0.1)**2,1/0.02**2,1/np.radians(0.1)**2],NA+64)*0.03**2*20
    x=-np.linalg.solve(H+np.diag(ol),g); c=x.reshape(-1,3); c0=c if on is None else on+c; np.savez(ck,c=c0,ist=I); u=I[(I[:,0]>3)&(abs(I[:,1])<0.6)]
    print(dl,"çift",say,"| bu düzeltmeyle ham taramaların yön eğilimi: %+.3f ± %.3f °/100 m"%(u[:,1].sum()/u[:,0].sum()*100,u[:,1].std()*np.sqrt(len(u))/u[:,0].sum()*100)); f=lambda v,b: " ".join(f"{b*q:+.2f}" for q in v)
    print("azimut dilimi (0°=ön, sola artar; 15°): açı m°:",f(c0[:NA,0],np.degrees(1e3)/1)); print("   uzaklık cm:",f(c0[:NA,1],100)); print("   düşey m°:",f(c0[:NA,2],np.degrees(1e3))); print("halka: açı m° std %.1f | uzaklık cm std %.2f | düşey m° std %.1f"%(np.degrees(1e3)*c0[NA:,0].std(),100*c0[NA:,1].std(),np.degrees(1e3)*c0[NA:,2].std()))
