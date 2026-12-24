"""Teşhis: düz yüzeylerdeki PG noktaları gerçek yüzeyin önünde mi arkasında mı? menzil_kayma.py <dizi> <kare sayısı>   (container, GPU)
Gizli 48 halka yalnız teşhis için: yüzeyin yeri ve normali 64 halkanın tamamından. Girdi tek tarama. Karşılaştırılan: stereo (başlangıç değeri),
PG uzaklık üzerinde, PG 1/uzaklık üzerinde; düşey σ 0,16 ve 0,48. "ileri kayma": yalnız bu noktalarla güncellenen aracın ileri yönde ne kadar
kayacağı (dik hatası 15 cm'den küçük noktalar, en küçük kareler; eksi = geriye)."""
import sys, numpy as np, warnings; warnings.filterwarnings("ignore")
import os
V=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0]=[V+"/vc"]
import menzil_ortak as mo, pgd
from pgd import ko, xp
dz,n=sys.argv[1],int(sys.argv[2]); D=ko.Dizi(dz); BAZ=1317340800.0 if D.surus.startswith("2011_09_30") else 1317600000.0
q=np.loadtxt(f"{V}/sonuc/fl/k16_{dz}_f0/fastlivo2_poz.txt").reshape(-1,8); q=q[np.argsort(q[:,0])]
poz=ko.PozTablosu(q[:,0]-BAZ,q[:,1:4],q[:,4:8],T_ek=np.linalg.inv(D.kal["T_velo_imu"])); P=pgd.PG(D,poz)
hiz=np.linalg.norm(np.gradient(q[:,1:4],q[:,0],axis=0),axis=1); I=[i for i in np.linspace(100,len(D.t_kam)-20,3*n).astype(int) if np.interp(D.t_kam[i],q[:,0]-BAZ,hiz)>3][:3*n:3][:n]
M={"0,16":xp.asarray(mo.maske(.16)),"0,48":xp.asarray(mo.maske(.48))}; T={}
def topla(ad,x,gec,gz,N,sec):
    s=sec&gec&np.isfinite(gz)&np.isfinite(N[...,0]); e=(x-gz)[s]; nn=N[s]; un=(mo.DIR[s]*nn).sum(1); d=e*un; k=abs(d)<0.15; f=nn[k,0]
    T.setdefault(ad,[]).append((-(d[k]*f).sum(),(f*f).sum(),k.mean(),np.median(abs(d)),np.median(e),(d[k]*np.sign(un[k])*1.0).mean(),len(d)))
for i in I:
    p=np.fromfile(f"{D.kok}/velodyne_points/data/{D.bas+i:010d}.bin",np.float32).reshape(-1,4)[:,:3].astype(float); r=ko.halkalar(p); tn=ko.nokta_zamani(p,D.t_bas[i],D.t_son[i])
    X=ko.sensore(ko.dunyaya(p,tn,poz),poz,D.t_kam[i]-0.0005); m=r%4==0; S=P.stereo(i).astype(float); S[S>80]=np.nan
    K=mo.Kare(X[m],S,D.kal); GA,_,_=mo.izgara(X); gz=np.where(K.olc,np.nan,GA); C=mo.ORG+mo.DIR*mo.t_rho(np.where(np.isfinite(GA),GA,1.0))[...,None]; C[~np.isfinite(GA)]=np.nan
    a=np.full_like(C,np.nan); a[1:-1]=C[2:]-C[:-2]; b=np.roll(C,-3,1)-np.roll(C,3,1); N=np.cross(a,b); N/=np.linalg.norm(N,axis=-1,keepdims=True); N*=np.sign((N*mo.DIR).sum(-1))[...,None]
    ort=np.full_like(C,np.nan); ort[1:-1]=(C[2:]+C[:-2])/2; duz=(abs(((C-ort)*N).sum(-1))<0.05)&(abs(((C-(np.roll(C,-3,1)+np.roll(C,3,1))/2)*N).sum(-1))<0.05)&((N*mo.DIR).sum(-1)>0.1)
    N[~duz]=np.nan; gec=K.san
    topla("stereo (başlangıç)",K.kam,gec,gz,N,gec)
    for ad,mm in M.items():
        x,_,_=K.coz(mm,5,xp); topla(f"PG, uzaklık, {ad}",x,gec,gz,N,gec)
        y,_,_=K.coz(mm,5,xp,ters=True); topla(f"PG, 1/uzaklık, {ad}",y,gec,gz,N,gec&np.isfinite(y))
for ad,R in T.items():
    R=np.array(R); w=R[:,6]/R[:,6].sum(); print(f"{dz} {ad:22s} ileri kayma {1e3*R[:,0].sum()/R[:,1].sum():+6.1f} mm | düzleme dik |hata| ortanca {1e3*(R[:,3]*w).sum():5.0f} mm | uzaklık hatası ortanca {1e3*(R[:,4]*w).sum():+5.0f} mm | 15 cm içinde %{100*(R[:,2]*w).sum():.0f} | kare {len(R)}")
