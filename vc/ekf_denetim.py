#!/usr/bin/env python3
"""EKF pozu neden iyi: hatadan mı, GT ile ortak kaynaktan mı? (ana makine, yalnız okur)   ekf_denetim.py [dizi ...]
1. GT ile OXTS'nin kendi konum çözümü aynı mı (OXTS lat/lon/alt + roll/pitch/yaw -> poz; velodyne çerçevesi, ilk kareye göre)
2. EKF'ye giren hız (vf) ile GT'nin konum türevi ne kadar aynı (en iyi zaman kayması, ölçek, fark)
3. EKF yörüngesinin kendisi: APE, yol uzunluğu oranı, 0,9 s'lik penceredeki işaretli hata"""
import os
import sys
import numpy as np
KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [f"{KOK}/lvio/kitti", f"{KOK}/scripts/kitti"]
from keval import kd, ko  # noqa: E402


def oxts_poz(o):
    r = 6378137.0; s = np.cos(np.radians(o[0, 0])); T = np.tile(np.eye(4), (len(o), 1, 1))
    T[:, 0, 3] = s * r * np.radians(o[:, 1]); T[:, 1, 3] = s * r * np.log(np.tan(np.radians(90 + o[:, 0]) / 2)); T[:, 2, 3] = o[:, 2]
    a, b, c = o[:, 3], o[:, 4], o[:, 5]; ca, sa, cb, sb, cc, sc = np.cos(a), np.sin(a), np.cos(b), np.sin(b), np.cos(c), np.sin(c)
    T[:, :3, :3] = np.stack([np.stack([cc * cb, cc * sb * sa - sc * ca, cc * sb * ca + sc * sa], -1), np.stack([sc * cb, sc * sb * sa + cc * ca, sc * sb * ca - cc * sa], -1), np.stack([-sb, cb * sa, cb * ca], -1)], 1)
    return T


def goreli(T, k): return np.linalg.inv(T[:-k]) @ T[k:]
def ac(R): return np.degrees(np.arccos(np.clip((np.trace(R, axis1=1, axis2=2) - 1) / 2, -1, 1)))
def yatay_ape(p, g):
    a, b = p - p.mean(0), g - g.mean(0); U, _, Vt = np.linalg.svd(a.T @ b); S = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]); e = a @ (U @ S @ Vt) - b
    return np.sqrt((e[:, :2] ** 2).sum(1).mean()), np.sqrt((e ** 2).sum(1).mean())


if __name__ == "__main__":
    for d in sys.argv[1:] or ["05", "07", "09", "10", "08"]:
        D = ko.Dizi(d); G, t, o = D.gt(), D.t_tetik, D.oxts(); Tiv = np.linalg.inv(D.kal["T_velo_imu"]); X = oxts_poz(o) @ Tiv; X = np.linalg.inv(X[0]) @ X
        yol = np.linalg.norm(np.diff(G[:, :3, 3], axis=0), axis=1).sum(); F = np.linalg.inv(goreli(G, 9)) @ goreli(X, 9)
        print(f"== {d}  yol {yol:.0f} m | OXTS örneği tetikten {1e3 * np.median(D.t_oxts - t):+.1f} ms")
        print("  1. OXTS konumu, GT'ye karşı: APE yatay %.3f, 3B %.3f m | 0,9 s'de öteleme farkı ortanca %.1f cm, dönme farkı ortanca %.3f°" % (*yatay_ape(X[:, :3, 3], G[:, :3, 3]), 100 * np.median(np.linalg.norm(F[:, :3, 3], axis=1)), np.median(ac(F[:, :3, :3]))))
        I = G @ np.linalg.inv(Tiv); p = I[:, :3, 3]; vg = np.linalg.norm(p[2:] - p[:-2], axis=1) / (t[2:] - t[:-2]); tm = t[1:-1]; L = np.arange(-0.2, 0.2001, 0.005)
        f = [np.std(np.interp(tm + s, D.t_oxts, o[:, 8]) - vg) for s in L]; s = L[int(np.argmin(f))]; v = np.interp(tm + s, D.t_oxts, o[:, 8]); v0 = np.interp(tm, D.t_oxts, o[:, 8])
        print("  2. vf, GT'nin konum türevine karşı: fark RMS %.3f m/s (hız ortalaması %.1f), ölçek %.4f, ilinti %.5f | en iyi kayma %+.0f ms, o zaman RMS %.3f m/s" % (np.sqrt(np.mean((v0 - vg) ** 2)), vg.mean(), v0.sum() / vg.sum(), np.corrcoef(v0, vg)[0, 1], 1e3 * s, np.sqrt(np.mean((v - vg) ** 2))))
        R, q = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{d}.tum", T_ek=Tiv).poz(t); E = np.tile(np.eye(4), (len(t), 1, 1)); E[:, :3, :3], E[:, :3, 3] = R, q
        ok = np.arange(len(t)) > 3; e = (np.linalg.inv(goreli(G, 9)) @ goreli(E, 9))[4:]; h = np.linalg.norm(goreli(G, 9)[4:, :3, 3], axis=1); Eb = np.linalg.norm(goreli(E, 9)[4:, :3, 3], axis=1)
        print("  3. EKF: APE yatay %.2f, 3B %.2f m | yol oranı %.4f | 0,9 s'de |öteleme hatası| ortanca %.1f cm; ileri %+.1f, yana %+.1f, dikey %+.1f cm (ortanca, işaretli); uzunluk oranı %.4f; dönme ortanca %.3f°" % (
            *yatay_ape(E[ok, :3, 3], G[ok, :3, 3]), np.linalg.norm(np.diff(E[ok, :3, 3], axis=0), axis=1).sum() / np.linalg.norm(np.diff(G[ok, :3, 3], axis=0), axis=1).sum(),
            100 * np.median(np.linalg.norm(e[:, :3, 3], axis=1)), *(100 * np.median(e[:, k, 3]) for k in range(3)), Eb.sum() / h.sum(), np.median(ac(e[:, :3, :3]))))
