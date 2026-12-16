#!/usr/bin/env python3
"""EKF birikim pozlarının denetimi: 1 s'lik pencerelerde (10 tarama) velo'nun göreli hareketi, EKF'ye karşı GT.
Dönme hatası (°) ve öteleme hatası (m, ve hareketin yüzdesi). Kullanım: k_ekf_denetim.py <dizi>[=<tum>] [...]"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import k_ortak as ko  # noqa: E402

for arg in sys.argv[1:]:
    d, yol = (arg.split("=") + [None])[:2]
    D = ko.Dizi(d)
    G = D.gt()
    ekf = ko.PozTablosu.tum(yol or f"{ko.CIKTI}/ekf/{d}.tum", T_ek=np.linalg.inv(D.kal["T_velo_imu"]))
    R, p = ekf.poz(D.t_tetik)
    E = np.tile(np.eye(4), (D.n, 1, 1))
    E[:, :3, :3], E[:, :3, 3] = R, p
    dr, dt, yol, rp = [], [], [], []
    for i in range(10, D.n):
        Ag = np.linalg.inv(G[i - 9]) @ G[i]
        Ae = np.linalg.inv(E[i - 9]) @ E[i]
        F = np.linalg.inv(Ag) @ Ae
        dr.append(np.degrees(np.arccos(np.clip((np.trace(F[:3, :3]) - 1) / 2, -1, 1))))
        dt.append(np.linalg.norm(F[:3, 3]))
        yol.append(np.linalg.norm(Ag[:3, 3]))
        # roll/pitch payı: yerçekimi yönünün farkı
        rp.append(np.degrees(np.arccos(np.clip(F[2, 2], -1, 1))))
    dr, dt, yol, rp = map(np.array, (dr, dt, yol, rp))
    print(f"{d}: 0.9 s pencere (10 tarama), {len(dr)} pencere: dönme hatası ortanca {np.median(dr):.3f}° p95 "
          f"{np.percentile(dr, 95):.3f}°; eğim (roll/pitch) ortanca {np.median(rp):.3f}°; öteleme ortanca {np.median(dt):.3f} m "
          f"p95 {np.percentile(dt, 95):.3f} m (hareket ortancası {np.median(yol):.2f} m, oran %{100 * np.median(dt / np.maximum(yol, 0.1)):.2f})")
