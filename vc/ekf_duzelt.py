#!/usr/bin/env python3
"""EKF yörüngesinin düzeltilmiş kopyası (özgün dosyaya dokunmaz): ekf_duzelt.py <dizi> [--egim 0.69] [--gecikme_ms 75] [--sapma_geri] [--yanal] [--olcek 1.0] [--ad d]   -> veri/ekf/<dizi>_<ad>.tum
Eğim: EKF her adımda p += R [v dt, 0, 0] hesaplıyor, araç tam IMU x ekseni yönünde gidiyor sayılıyor. KITTI'de gidiş yönü bu eksenden yukarıda (vc/ekf_egim.py: LiDAR'ın zemin
düzleminden +0,69°, beş dizinin ortancası). Aynı yönelim ve hızla p += R [v dt cos e, 0, v dt sin e] yeniden toplanır.
Gecikme: OXTS'nin hızı ve açısal hızı sensörlerden geç (vc/ekf_gecikme.py: 75 ms, GT'siz); damgalar bu kadar geri alınır.
Sapma: EKF'nin çıkardığı duruş sapması (oxts_sapma.json) sapma değil: 07'nin duruş sayılan 5,2 saniyesinde araç gerçekten 0,45° dönüyor (vc/ekf_durus.py); çıkarılınca sahte dönüş ekleniyor (vc/ekf_sapma.py). --sapma_geri onu geri ekler.
Yana hareket: EKF hiç hesaplamıyor; --yanal, vc/ekf_yanal.py'nin GT'siz modelini ekler (katsayılar öteki dört diziden). Ölçek: hız ölçek hatası denetimi."""
import argparse
import json
import os
import sys
import numpy as np
from scipy.spatial.transform import Rotation as Rot
KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [f"{KOK}/lvio/kitti", f"{KOK}/scripts/kitti", f"{KOK}/vc"]
from keval import ko  # noqa: E402
from ekf_denetim import goreli, ac, yatay_ape  # noqa: E402


def don(q):
    q = q / np.linalg.norm(q, axis=1)[:, None]; x, y, z, w = q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1), np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1), np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], 1)


def ustel(v): return Rot.from_rotvec(v).as_matrix()


def ozet(ad, d, yol):
    D = ko.Dizi(d); G, t = D.gt(), D.t_tetik; R, q = ko.PozTablosu.tum(yol, T_ek=np.linalg.inv(D.kal["T_velo_imu"])).poz(t); E = np.tile(np.eye(4), (len(t), 1, 1)); E[:, :3, :3], E[:, :3, 3] = R, q
    e = (np.linalg.inv(goreli(G, 9)) @ goreli(E, 9))[4:]; n = np.linalg.norm(e[:, :3, 3], axis=1)
    print("%s %-26s APE yatay %6.2f 3B %6.2f m | 0,9 s: |öteleme hatası| ortanca %5.1f %%95 %5.1f cm, dikey %+5.1f cm, dönme ortanca %.3f° %%95 %.3f°" % (d, ad, *yatay_ape(E[4:, :3, 3], G[4:, :3, 3]), 100 * np.median(n), 100 * np.percentile(n, 95), 100 * np.median(e[:, 2, 3]), np.median(ac(e[:, :3, :3])), np.percentile(ac(e[:, :3, :3]), 95)))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("dizi"); ap.add_argument("--egim", type=float, default=0.69); ap.add_argument("--gecikme_ms", type=float, default=75.0)
    ap.add_argument("--olcek", type=float, default=1.0); ap.add_argument("--ad", default="d"); ap.add_argument("--sapma_geri", action="store_true"); ap.add_argument("--yanal", action="store_true"); g = ap.parse_args(); d, s, e = g.dizi, g.olcek, np.radians(g.egim)
    Y = f"{ko.CIKTI}/ekf/{d}.tum"; a = np.loadtxt(Y); a = a[np.argsort(a[:, 0], kind="stable")]; R = don(a[:, 4:8])
    if g.sapma_geri:                                                              # küçük dönüşlere sapma * dt eklenip yönelim yeniden toplanır
        b = np.array(json.load(open(f"{ko.CIKTI}/oxts_sapma.json"))[d]["sapma"]); dR = np.einsum("nji,njk->nik", R[:-1], R[1:]) @ ustel(b * np.diff(a[:, 0])[:, None]); dP = np.einsum("nji,nj->ni", R[:-1], np.diff(a[:, 1:4], axis=0)); Q = [R[0]]
        for x in dR:
            u, _, vt = np.linalg.svd(Q[-1] @ x); Q.append(u @ vt)
        R = np.stack(Q); a[:, 1:4] = a[0, 1:4] + np.r_[np.zeros((1, 3)), np.cumsum(np.einsum("nij,nj->ni", R[:-1], dP), 0)]; a[:, 4:8] = ko.Rotation.from_matrix(R).as_quat() if hasattr(ko, "Rotation") else Rot.from_matrix(R).as_quat()
    M = np.array([[np.cos(e), 0, -np.sin(e)], [0, 1, 0], [np.sin(e), 0, np.cos(e)]]); dB = np.einsum("nji,nj->ni", R[:-1], np.diff(a[:, 1:4], axis=0))
    dY = dB @ M.T
    if g.yanal:                                                                   # vy = a vx + l wz + k wz vx^2
        x = json.load(open(f"{KOK}/veri/ekf/yanal.json"))["oteki"][d]; dt = np.maximum(np.diff(a[:, 0]), 1e-4); dR = np.einsum("nji,njk->nik", R[:-1], R[1:]); w = np.arctan2(dR[:, 1, 0], dR[:, 0, 0]); dY[:, 1] += x[0] * dB[:, 0] + x[1] * w + x[2] * w * (dB[:, 0] / dt) ** 2
    p = a[0, 1:4] + np.r_[np.zeros((1, 3)), np.cumsum(s * np.einsum("nij,nj->ni", R[:-1], dY), 0)]
    C = f"{KOK}/veri/ekf/{d}_{g.ad}.tum"; os.makedirs(os.path.dirname(C), exist_ok=True)
    np.savetxt(C, np.c_[a[:, 0] - 1e-3 * g.gecikme_ms, p, a[:, 4:8]], fmt=["%.9f"] + ["%.6f"] * 3 + ["%.9f"] * 4)
    ozet("EKF (özgün)", d, Y); ozet(f"{g.ad}: {g.egim:.2f}° {g.gecikme_ms:.0f} ms x{s:.2f}", d, C)
