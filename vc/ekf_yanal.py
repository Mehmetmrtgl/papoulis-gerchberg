#!/usr/bin/env python3
"""EKF'nin hiç hesaplamadığı yana hareket, GT'siz: ekf_yanal.py <dizi ...>
EKF aracı tam IMU x ekseni yönünde gidiyor sayıyor. Düz 16 FAST-LIVO2'nin kendi yörüngesinden IMU çerçevesindeki yana hız ölçülüp şu modele uyduruluyor:
  vy = a * vx + l * wz + k * wz * vx^2      a: LiDAR çerçevesindeki gidiş yönü ile IMU x ekseninin açısı; l: IMU'nun arka aksa uzaklığı; k: dönüşte lastik kayması
Her dizi için ayrı ve dizi dışarıda bırakılarak (öteki dört dizinin ortancası) yazılır; --yaz ile veri/ekf/yanal.json. GT yalnız yanına denetim olarak basılır."""
import json, os, sys
import numpy as np
KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [f"{KOK}/lvio/kitti", f"{KOK}/scripts/kitti", f"{KOK}/vc"]
from keval import ko  # noqa: E402
from ekf_duzelt import don  # noqa: E402


def hiz(t, p, R, n=2):                                                            # 2n karelik pencerede IMU çerçevesinde hız ve dönme hızı
    dt = (t[2 * n:] - t[:-2 * n])[:, None]; v = np.einsum("nji,nj->ni", R[n:-n], (p[2 * n:] - p[:-2 * n]) / dt); dR = np.einsum("nji,njk->nik", R[:-2 * n], R[2 * n:]); return v, np.arctan2(dR[:, 1, 0], dR[:, 0, 0]) / dt[:, 0]


def uydur(v, w):
    s = v[:, 0] > 3; A = np.c_[v[s, 0], w[s], w[s] * v[s, 0] ** 2]; y = v[s, 1]; i = np.ones(len(y), bool)
    for _ in range(8):
        x = np.linalg.lstsq(A[i], y[i], rcond=None)[0]; r = y - A @ x; i = abs(r) < 3 * 1.4826 * np.median(abs(r[i])) + 1e-9
    return x, y.std(), r[i].std(), len(y)


if __name__ == "__main__":
    X = {}
    for d in [x for x in sys.argv[1:] if x[0] != "-"]:
        D = ko.Dizi(d); e = np.loadtxt(f"{KOK}/sonuc/fl/k16_{d}_f0/fastlivo2_poz.txt").reshape(-1, 8); e = e[np.argsort(e[:, 0])]; G = D.gt() @ D.kal["T_velo_imu"]
        x, s0, s1, n = uydur(*hiz(e[:, 0], e[:, 1:4], don(e[:, 4:8]))); g, g0, g1, _ = uydur(*hiz(D.t_tetik, G[:, :3, 3], G[:, :3, :3])); X[d] = x.tolist()
        print(f"{d} a {np.degrees(x[0]):+.3f}° l {x[1]:+.3f} m k {1e3 * x[2]:+.2f} ms²/m | yana hız std {100 * s0:.1f} -> {100 * s1:.1f} cm/s, {n} kare || GT (denetim): a {np.degrees(g[0]):+.3f}° l {g[1]:+.3f} m k {1e3 * g[2]:+.2f}, {100 * g0:.1f} -> {100 * g1:.1f}")
    if "--yaz" in sys.argv:
        Y = {d: np.median([X[k] for k in X if k != d], 0).tolist() for d in X}; json.dump({"kendi": X, "oteki": Y}, open(f"{KOK}/veri/ekf/yanal.json", "w"), indent=1); print({d: [round(np.degrees(v[0]), 3), round(v[1], 3), round(1e3 * v[2], 2)] for d, v in Y.items()})
