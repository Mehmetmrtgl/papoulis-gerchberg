# Aracın gidiş yönü IMU çerçevesinde nerede? (1) GT konumunun türevi, (2) LiDAR zemin düzlemi (GPS'siz). Ayrıca koşunun GT'ye zaman kayması.
import sys, os, numpy as np
KOK="/home/mehmet/papoulis-gerchberg-version-claude"; sys.path[:0]=[f"{KOK}/lvio/kitti",f"{KOK}/scripts/kitti"]
import keval as kv
from keval import kd, ko
d=sys.argv[1]; D=ko.Dizi(d); G,t=D.gt(),D.t_tetik; Tvi=D.kal["T_velo_imu"]; I=G@Tvi
v=(I[2:,:3,3]-I[:-2,:3,3])/(t[2:]-t[:-2])[:,None]; vb=np.einsum("nji,nj->ni",I[1:-1,:3,:3],v); h=np.linalg.norm(v,axis=1); w=h>4
yon=np.degrees(np.arctan2(vb[w,2],vb[w,0])); yan=np.degrees(np.arctan2(vb[w,1],vb[w,0]))
q1=np.percentile(yon,[16,50,84])
eg=[]; rng=np.random.default_rng(0)
for i in np.linspace(5,D.n-5,40).astype(int):
    p=np.fromfile(f"{D.kok}/velodyne_points/data/{D.bas+i:010d}.bin",np.float32).reshape(-1,4)[:,:3].astype(float); r=np.hypot(p[:,0],p[:,1]); s=(r>4)&(r<25)&(abs(p[:,1])<6)&(p[:,2]<-1.2)&(p[:,2]>-2.3); X=p[s]
    if len(X)<500: continue
    en,N=0,None
    for _ in range(150):
        a,b,c=X[rng.choice(len(X),3,replace=False)]; n=np.cross(b-a,c-a); L=np.linalg.norm(n)
        if L<1e-6: continue
        n/=L; k=(abs((X-a)@n)<0.04).sum()
        if k>en: en,N,A=k,n,a
    J=abs((X-A)@N)<0.05; C=X[J]-X[J].mean(0); n=np.linalg.svd(C,full_matrices=False)[2][2]; n*=np.sign(n[2]); ni=Tvi[:3,:3].T@n
    eg.append(np.degrees(np.arctan2(-ni[0],ni[2])))       # zemin düzlemi içindeki ileri yönün IMU x eksenine göre açısı
E=np.linalg.inv; R,q=ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{d}.tum",T_ek=np.eye(4)).poz(t); ve=(q[2:]-q[:-2])/(t[2:]-t[:-2])[:,None]; vbe=np.einsum("nji,nj->ni",R[1:-1],ve); ye=np.degrees(np.arctan2(vbe[w,2],vbe[w,0]))
print(f"{d}: gidiş yönünün IMU x eksenine göre dikey açısı: GT %+.2f° (%%16–84: %+.2f … %+.2f) | LiDAR zemin düzlemi %+.2f° (%%16–84: %+.2f … %+.2f, {len(eg)} tarama) | EKF'nin varsaydığı %+.2f° | yatay açı GT %+.2f°"%(q1[1],q1[0],q1[2],*np.percentile(eg,[50,16,84]),np.median(ye),np.median(yan)))
y=f"{KOK}/sonuc/fl/k16_{d}_f0/fastlivo2_poz.txt"; e=np.loadtxt(y).reshape(-1,8); e[:,0]-=86400*np.floor(e[0,0]/86400); e=e[np.argsort(e[:,0])]
hz=lambda T,P:(0.5*(T[2:]+T[:-2])*0+T[1:-1],np.linalg.norm(P[2:]-P[:-2],axis=1)/(T[2:]-T[:-2])); tl,vl=hz(e[:,0],e[:,1:4]); L=np.arange(-0.15,0.151,0.005); vg=h[20:-20]; tm=t[1:-1][20:-20]
f=[np.std(np.interp(tm+s,tl,vl)-vg) for s in L]; print(f"   düz 16 FAST-LIVO2'nin hızı GT'ye göre en iyi kayma {1e3*L[int(np.argmin(f))]:+.0f} ms")
