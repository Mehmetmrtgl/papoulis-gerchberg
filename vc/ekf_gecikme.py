#!/usr/bin/env python3
"""EKF'nin (OXTS hızı ve açısal hızı) sensörlere göre gecikmesi, GT'siz: 0,9 s'deki dönüşü, düz 16 FAST-LIVO2'nin aynı penceredeki dönüşüyle en iyi örtüşen kayma. ekf_gecikme.py <dizi ...>
Denetim için GT'nin aynı ölçüsü de yazılır (GT 0 ms çıkmalı: sensörlerle eş zamanlı)."""
import os, sys
import numpy as np
KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [f"{KOK}/lvio/kitti", f"{KOK}/scripts/kitti", f"{KOK}/vc"]
from keval import ko  # noqa: E402
from ekf_duzelt import don  # noqa: E402
for d in sys.argv[1:]:
    D = ko.Dizi(d); Tiv = np.linalg.inv(D.kal["T_velo_imu"]); e = np.loadtxt(f"{KOK}/sonuc/fl/k16_{d}_f0/fastlivo2_poz.txt").reshape(-1, 8); e[:, 0] -= 86400 * np.floor(e[0, 0] / 86400); e = e[np.argsort(e[:, 0])]
    lv = ko.PozTablosu(e[:, 0], e[:, 1:4], e[:, 4:8], T_ek=Tiv); ek = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{d}.tum", T_ek=Tiv); gt = ko.PozTablosu.matrislerden(D.t_tetik, D.gt())
    t = np.arange(e[0, 0] + 3, e[-1, 0] - 1.5, 0.1); dn = lambda P, s: np.einsum("nji,njk->nik", P.poz(t + s)[0], P.poz(t + 0.9 + s)[0])  # noqa: E731
    A = dn(lv, 0.0); S = np.arange(-0.10, 0.1601, 0.005); y = np.degrees(np.arctan2(A[:, 1, 0], A[:, 0, 0])); w = abs(y) > 2
    def en(P):
        f = [np.sqrt(np.mean((np.degrees(np.arctan2(B[w, 1, 0], B[w, 0, 0])) - y[w]) ** 2)) for B in (dn(P, s) for s in S)]; k = int(np.argmin(f)); return 1e3 * S[k], f[k], f[int(np.argmin(abs(S)))]
    a, b = en(ek), en(gt); print(f"{d}: dönüşlü pencere {w.sum()} | EKF en iyi kayma {a[0]:+.0f} ms (dönme farkı RMS {a[2]:.3f}° -> {a[1]:.3f}°) | GT {b[0]:+.0f} ms ({b[2]:.3f}° -> {b[1]:.3f}°)")
