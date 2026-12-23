#!/usr/bin/env python3
"""Hibrit LiDAR bulutları (A2, A3) -> ROS1 bag (pg_claude container'ında, CPU):
  python3 hibrit.py <04|01> [--kap 15] [--son S]
Girdi: results/lvio/bag/<D>/temel.bag (/points_raw, /camera/camera_info), onhesap.bag (/points_acc10, /depth/fused).
Kamera görüş alanı içi (LiDAR çerçevesinde |azimut| < 51°): birleşik derinlik görüntüsünden geri izdüşürülen noktalar.
  - Kare: başvuru anına en yakın birleşik kare (<= 0.1 s; yoksa tarama yalnız arka bölümle yazılır, sayılır).
  - Piksel -> kamera (rektifiye, K camera_info'dan, derinlik optik eksen boyunca) -> LiDAR (T_velo_cam) -> başvuru anındaki
    LiDAR çerçevesi (kare anı ile başvuru anı arasındaki hareket EKF pozlarıyla, birikimle aynı kaynak; LiDAR ofseti
    0.04, 0, 0.3787).
  - Menzil sınırı --kap m (LiDAR'a uzaklık). |azimut| < 51° dışı atılır.
  - Yapay halka: yükselme açısı 1° kutularla, -35°..35° (70 kutu), halka = 16 + kutu; N_SCAN = 86. Yatayda 0.2° (1800 sütun);
    (halka, sütun) hücresi başına en yakın nokta. time = 0, intensity = 0.
Görüş alanı dışı (|azimut| >= 51°):
  - A2 (/points_hyb_a2): ham tarama (temel.bag /points_raw) noktaları, nokta zamanı ve intensity korunur; başlık damgası ham
    taramanınki (süpürme başı), birleşik noktalar bu ana taşınır (time = 0).
  - A3 (/points_hyb_a3): 10 tarama birikimi (onhesap.bag /points_acc10), time = 0; başlık damgası birikiminki (tarama damgası).
Sıra: birleşik noktalar önde, sonra arka bölüm (A2'de zamana göre artan).
Çıktı results/lvio/bag/<D>/hibrit<kap>.bag; sayılar hibrit<kap>_kayit.npz."""
import os
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")   # BLAS iş parçacıkları bütün çekirdekleri kaplamasın
os.environ.setdefault("OMP_NUM_THREADS", "1")
import argparse
import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, "/app/ros_ws/src/sfitc")
sys.path.insert(0, "/app/lvio/onhesap")
import ortak as o  # noqa: E402
import sfitc.ideal_lidar as il  # noqa: E402
from rosbags.rosbag1 import Reader  # noqa: E402

AZ_FOV = 51.0
EL_MIN, EL_ADIM, EL_N = -35.0, 1.0, 70
AZ_ADIM = 0.2
N_HAM = 16
T_BV = np.array([0.04, 0.0, 0.3787])            # base_link -> velodyne öteleme (dönme birim)


def mesajlar(yol, konu):
    with Reader(yol) as r:
        con = [c for c in r.connections if c.topic == konu]
        for c, tb, raw in r.messages(connections=con):
            yield tb, o.TS.deserialize_ros1(raw, c.msgtype)


def damga(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def bulut_oku(m):
    f = {x.name: x.offset for x in m.fields}
    dt = np.dtype({"names": ["x", "y", "z", "i", "r", "t"], "formats": ["<f4", "<f4", "<f4", "<f4", "<u2", "<f4"],
                   "offsets": [f["x"], f["y"], f["z"], f["intensity"], f["ring"], f["time"]], "itemsize": m.point_step})
    a = np.frombuffer(np.asarray(m.data).tobytes(), dt, m.width * m.height)
    return np.stack([a["x"], a["y"], a["z"]], 1), a["i"], a["r"], a["t"]


class Kareler:
    """Birleşik karelerin akışı; başvuru anına en yakını (<= 0.1 s)."""

    def __init__(self, yol):
        self.g = mesajlar(yol, "/depth/fused")
        self.tampon = []
        self.bitti = False

    def en_yakin(self, t):
        while not self.bitti and (not self.tampon or self.tampon[-1][0] < t + 0.1):
            try:
                _, m = next(self.g)
                self.tampon.append((damga(m.header), m))
            except StopIteration:
                self.bitti = True
        self.tampon = [k for k in self.tampon if k[0] >= t - 0.3]
        if not self.tampon:
            return None
        k = min(self.tampon, key=lambda k: abs(k[0] - t))
        return k if abs(k[0] - t) <= 0.1 else None


def on_bolum(kare, t_ref, K, T_vc, poz, kap):
    s, m = kare
    d = np.frombuffer(np.asarray(m.data).tobytes(), np.uint16).reshape(m.height, m.width)
    v, u = np.nonzero(d)
    z = d[v, u].astype(np.float64) / 1000.0
    pc = np.stack([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z], 1)
    pv = pc @ T_vc[:3, :3].T + T_vc[:3, 3]                      # LiDAR çerçevesi, kare anında
    R, p = poz.poz([s, t_ref])                                   # base pozları (dünyada)
    pw = (pv + T_BV) @ R[0].T + p[0]
    pv = (pw - p[1]) @ R[1] - T_BV                               # başvuru anındaki LiDAR çerçevesi
    rng = np.linalg.norm(pv, axis=1)
    az = np.degrees(np.arctan2(pv[:, 1], pv[:, 0]))
    el = np.degrees(np.arctan2(pv[:, 2], np.hypot(pv[:, 0], pv[:, 1])))
    kb = np.floor((el - EL_MIN) / EL_ADIM).astype(np.int64)
    ok = (np.abs(az) < AZ_FOV) & (rng <= kap) & (rng > 0.3) & (kb >= 0) & (kb < EL_N)
    pv, rng, az, kb = pv[ok], rng[ok], az[ok], kb[ok]
    sut = np.floor((az + 180.0) / AZ_ADIM).astype(np.int64)
    hucre = kb * 1800 + sut
    sira = np.lexsort((rng, hucre))
    _, ilk = np.unique(hucre[sira], return_index=True)
    sec = sira[ilk]
    return pv[sec].astype(np.float32), (N_HAM + kb[sec]).astype(np.uint16)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dizi")
    ap.add_argument("--kap", type=float, default=15.0)
    ap.add_argument("--son", type=float, default=1e9)
    ap.add_argument("--klasor", default=None)
    a = ap.parse_args()
    kl = a.klasor or f"/app/results/lvio/bag/{a.dizi}"
    cik = f"{kl}/hibrit{a.kap:g}.bag"
    if os.path.exists(cik):
        os.remove(cik)
    D = json.load(open("/app/results/lvio/disparam.json"))["T_velo_cam"]
    T_vc = np.eye(4)
    T_vc[:3, :3], T_vc[:3, 3] = np.array(D["R"]), np.array(D["t"])
    poz = il.PozTablosu(*il.tum_oku(o.EKF[a.dizi]))
    K = None
    for _, m in mesajlar(f"{kl}/temel.bag", "/camera/camera_info"):
        K = np.array(m.K).reshape(3, 3)
        break
    b = o.Bag1(cik)
    say = dict(a2=0, a3=0, a2_onsuz=0, a3_onsuz=0)
    kay = dict(a2_on=[], a2_arka=[], a3_on=[], a3_arka=[])
    bas = time.time()
    for kol, yol, konu in (("a2", f"{kl}/temel.bag", "/points_raw"), ("a3", f"{kl}/onhesap.bag", "/points_acc10")):
        kareler = Kareler(f"{kl}/onhesap.bag")
        t0 = None
        for tb, m in mesajlar(yol, konu):
            t0 = t0 or tb
            if (tb - t0) * 1e-9 > a.son:
                break
            hs = damga(m.header)
            p, inten, ring, tn = bulut_oku(m)
            arka = np.abs(np.degrees(np.arctan2(p[:, 1], p[:, 0]))) >= AZ_FOV
            p, inten, ring, tn = p[arka], inten[arka], ring[arka], tn[arka]
            if kol == "a2":
                sira = np.argsort(tn, kind="stable")
                p, inten, ring, tn = p[sira], inten[sira], ring[sira], tn[sira]
            k = kareler.en_yakin(hs)
            if k is None:
                pf, rf = np.zeros((0, 3), np.float32), np.zeros(0, np.uint16)
                say[f"{kol}_onsuz"] += 1
            else:
                pf, rf = on_bolum(k, hs, K, T_vc, poz, a.kap)
            P = np.concatenate([pf, p])
            msg = o.bulut_msg(hs, "velodyne", P, np.concatenate([np.zeros(len(pf), np.float32), inten]),
                              np.concatenate([rf, ring]), np.concatenate([np.zeros(len(pf), np.float32), tn]), say[kol])
            b.yaz(f"/points_hyb_{kol}", msg, tb)
            say[kol] += 1
            kay[f"{kol}_on"].append(len(pf)); kay[f"{kol}_arka"].append(len(p))
            if say[kol] % 1000 == 0:
                print(f"{kol}: {say[kol]} tarama, {time.time() - bas:.0f} s", flush=True)
    b.kapat()
    np.savez_compressed(cik.replace(".bag", "_kayit.npz"), **{k: np.array(v) for k, v in kay.items()})
    print(f"bitti {time.time() - bas:.0f} s: {say}; ön nokta medyanı A2 {np.median(kay['a2_on']):.0f}, A3 {np.median(kay['a3_on']):.0f}; "
          f"arka medyanı A2 {np.median(kay['a2_arka']):.0f}, A3 {np.median(kay['a3_arka']):.0f} -> {cik}", flush=True)


if __name__ == "__main__":
    main()
