#!/usr/bin/env python3
"""Duruşta ölçülen jiroskop sapması gerçek mi? ekf_durus.py <dizi ...>. k_oxts_sapma.py'nin duruş saydığı aralıklarda (yatay hız < 0,05 m/s, en az 2 s) OXTS wz'nin toplamı,
OXTS'nin kendi yönelimi ve FAST-LIVO2'nin (LiDAR + kamera) ölçtüğü dönme yan yana; altında hareket hâlindeki wz farkı. Üçü aynıysa ölçülen, sapma değil aracın gerçek dönüşüdür (07)."""
import sys, numpy as np
KOK="/home/mehmet/papoulis-gerchberg-version-claude"; sys.path[:0]=[f"{KOK}/lvio/kitti",f"{KOK}/scripts/kitti",f"{KOK}/vc"]
from keval import ko
from ekf_duzelt import don
for d in sys.argv[1:]:
    D=ko.Dizi(d); o=D.oxts(); t=np.asarray(D.t_oxts); e=np.loadtxt(f"{KOK}/sonuc/fl/k16_{d}_f0/fastlivo2_poz.txt").reshape(-1,8); e[:,0]-=86400*np.floor(e[0,0]/86400); e=e[np.argsort(e[:,0])]; lv=ko.PozTablosu(e[:,0],e[:,1:4],e[:,4:8])
    v=np.hypot(o[:,6],o[:,7]); s=v<0.05; b=np.flatnonzero(np.diff(np.r_[0,s,0])); A=[(i,j) for i,j in zip(b[::2],b[1::2]) if j-i>=20]
    yaw=np.degrees(np.unwrap(o[:,5])); ic=lambda x:(x>e[0,0]+1)&(x<e[-1,0]-1)
    def lvdon(i,j):
        if not (ic(t[i]) and ic(t[j-1])): return np.nan
        R=lv.poz(np.array([t[i],t[j-1]]))[0]; r=R[0].T@R[1]; return np.degrees(np.arctan2(r[1,0],r[0,0]))
    for i,j in A:
        T=t[j-1]-t[i]; w=np.degrees(o[i:j,19]); print(f"{d} duruş {t[i]-t[0]:6.1f}–{t[j-1]-t[0]:6.1f} s: hız {v[i:j].mean():.3f} m/s | wz ortalama {w.mean():+.4f} °/s (ilk/son saniye {w[:10].mean():+.3f}/{w[-10:].mean():+.3f}) -> {w.mean()*T:+.2f}° | OXTS yaw değişimi {yaw[j-1]-yaw[i]:+.2f}° | FAST-LIVO2 {lvdon(i,j):+.2f}°")
    # hareket hâlinde, 10 s'lik dilimlerde wz ile FAST-LIVO2 dönmesinin farkı
    R0=lv.poz; q=[]
    for a in np.arange(e[0,0]+3,e[-1,0]-12,10.0):
        k=(t>=a+0.075)&(t<a+10.075); tt=np.arange(a,a+10.01,0.1); Rm=R0(tt)[0]; dR=np.einsum("nji,njk->nik",Rm[:-1],Rm[1:]); wl=np.degrees(np.arctan2(dR[:,1,0],dR[:,0,0])).sum()/10; q.append((a-t[0],np.degrees(o[k,19]).mean()-wl,v[k].mean()))
    q=np.array(q); print(f"{d} hareket hâlinde wz − FAST-LIVO2, 10 s'lik dilimler: ortanca {np.median(q[:,1]):+.4f} °/s, çeyrekler {np.percentile(q[:,1],25):+.4f} / {np.percentile(q[:,1],75):+.4f}, {len(q)} dilim")
