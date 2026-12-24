#!/usr/bin/env python3
"""Koşu EKF'nin hareketini mi izliyor? (yalnız okur)   ekf_izleme.py <dizi> <kol> [kol ...]
0,9 s'lik (9 kare) pencerede göreli hareket hatası, velodyne çerçevesinde: koşunun hatası = b x EKF'nin hatası + kalan. b = 0: bağımsız, b = 1: EKF'yi izliyor.
Ayrıca koşunun GT'ye ve EKF'ye uzaklığı, toplam yol oranı."""
import glob, os, sys
import numpy as np
KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [f"{KOK}/lvio/kitti", f"{KOK}/scripts/kitti"]
import keval as kv  # noqa: E402
from keval import kd, ko  # noqa: E402
import json  # noqa: E402
d = sys.argv[1]; D = ko.Dizi(d); G, t = D.gt(), D.t_tetik; Tiv = np.linalg.inv(D.kal["T_velo_imu"])


def quat(q):
    q = q / np.linalg.norm(q, axis=1)[:, None]; x, y, z, w = q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1), np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1), np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], 1)


def gor(T, k=9): return np.linalg.inv(T[:-k]) @ T[k:]
def hata(T):
    F = np.linalg.inv(gor(G)) @ gor(T); R = F[:, :3, :3]
    return np.c_[100 * F[:, :3, 3], np.degrees(np.arctan2(R[:, 1, 0], R[:, 0, 0])), np.degrees(np.arctan2(-R[:, 2, 0], R[:, 2, 2]))]


R, q = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{d}.tum", T_ek=Tiv).poz(t); E = np.tile(np.eye(4), (len(t), 1, 1)); E[:, :3, :3], E[:, :3, 3] = R, q; eE = hata(E)
yg = np.linalg.norm(np.diff(G[:, :3, 3], axis=0), axis=1)
print(f"{d}: EKF'nin 0,9 s hatası, standart sapma: ileri {eE[20:, 0].std():.1f} yana {eE[20:, 1].std():.1f} dikey {eE[20:, 2].std():.1f} cm, sapma (yaw) {eE[20:, 3].std():.3f}°, yunuslama {eE[20:, 4].std():.3f}°")
for a in sys.argv[2:]:
    for y in sorted(glob.glob(f"{KOK}/sonuc/fl/{a}_{d}_f[0-9]/fastlivo2_poz.txt")):
        e = np.loadtxt(y).reshape(-1, 8); e[:, 0] -= 86400 * np.floor(e[0, 0] / 86400); e = e[np.argsort(e[:, 0])]
        P = kv.ara_deger(kv.velo_cercevesi(e, "imu", D.kal["T_velo_imu"]), t); ok = ~kd.bos(P); T = np.tile(np.eye(4), (len(t), 1, 1)); T[ok, :3, 3] = P[ok, 1:4]; T[ok, :3, :3] = quat(P[ok, 4:8])
        s = (ok[:-9] & ok[9:]); s[:20] = False; eA = hata(T)[s]; x = eE[s]
        b = [np.cov(x[:, k], eA[:, k])[0, 1] / x[:, k].var() for k in range(5)]; r = [np.corrcoef(x[:, k], eA[:, k])[0, 1] for k in range(5)]
        o = json.load(open(os.path.dirname(y) + "/olcu.json")); okk = ok[:-1] & ok[1:]; yol = np.linalg.norm(np.diff(T[:, :3, 3], axis=0), axis=1)[okk].sum() / yg[okk].sum()
        print(f"  {os.path.basename(os.path.dirname(y)):14s} APE {o['ape_yatay']:.2f} | b (ilinti): ileri {b[0]:+.2f} ({r[0]:+.2f}) yana {b[1]:+.2f} ({r[1]:+.2f}) dikey {b[2]:+.2f} ({r[2]:+.2f}) sapma {b[3]:+.2f} ({r[3]:+.2f}) yunuslama {b[4]:+.2f} ({r[4]:+.2f})"
              f" | ortalama dikey {eA[:, 2].mean():+.1f} cm, ileri {eA[:, 0].mean():+.1f} cm | yol oranı {yol:.4f}")
print(f"  {'EKF':14s} ortalama dikey {eE[20:, 2].mean():+.1f} cm, ileri {eE[20:, 0].mean():+.1f} cm")
