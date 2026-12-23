#!/usr/bin/env python3
"""0.9 s (9 tarama) pencerede göreli poz hatası, GT'ye karşı: EKF ve algoritmanın kendi (düz 16) pozları. GT yalnız ölçümde.
  pencere_hata.py <dizi> ..."""
import os, sys
import numpy as np
KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, f"{KOK}/lvio/kitti"); sys.path.insert(0, f"{KOK}/scripts/kitti")
import keval as kv
from keval import ko
def aci(R): return np.degrees(np.arccos(np.clip((np.trace(R, axis1=1, axis2=2) - 1) / 2, -1, 1)))
def T4(E):
    """TUM satırları -> n×4×4; geçersiz (sıfır dördey) satırlar NaN."""
    ok = np.linalg.norm(E[:, 4:8], axis=1) > 0
    T = np.full((len(E), 4, 4), np.nan); T[ok] = kv.kd.matris(E[ok]); return T
def yukle(y, Tvi):
    e = np.loadtxt(y).reshape(-1, 8)
    if e[0, 0] > 1e6: e[:, 0] -= 86400.0 * np.floor(e[0, 0] / 86400.0)
    return kv.velo_cercevesi(e[np.argsort(e[:, 0])], "imu", Tvi)
for dz in sys.argv[1:]:
    D = ko.Dizi(dz); G, t = D.gt(), D.t_tetik; Tvi = D.kal["T_velo_imu"]
    for ad, y in (("EKF", f"{ko.CIKTI}/ekf/{dz}.tum"), ("kendi (düz 16)", f"{KOK}/sonuc/fl/k16_{dz}_f0/fastlivo2_poz.txt")):
        if not os.path.exists(y): continue
        E = T4(kv.ara_deger(yukle(y, Tvi), t))
        i = np.arange(len(t) - 9); j = i + 9
        ok = np.isfinite(E[i]).all((1, 2)) & np.isfinite(E[j]).all((1, 2)); i, j = i[ok], j[ok]
        dE, dG = np.linalg.inv(E[i]) @ E[j], np.linalg.inv(G[i]) @ G[j]
        X = np.linalg.inv(dG) @ dE
        tr, ro = np.linalg.norm(X[:, :3, 3], axis=1), aci(X[:, :3, :3])
        don = aci(dG[:, :3, :3]) > 8
        print(f"{dz} {ad:15s} öteleme ortanca {np.median(tr):.3f} p95 {np.percentile(tr, 95):.3f} m | dönme ortanca {np.median(ro):.3f} p95 {np.percentile(ro, 95):.3f}° | "
              f"dönüşlerde (> 8°/0.9 s, n={don.sum()}) {np.median(tr[don]):.3f} m {np.median(ro[don]):.3f}°")
