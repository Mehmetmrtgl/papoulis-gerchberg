#!/usr/bin/env python3
"""Kamera derinliğinin hatası, gerçek 64 kanala göre (koşusuz). pg_claude imajında:
  python3 kamera_derinlik.py <dizi> [--kare_sayisi N]
Derinlikler (~/veri/kitti/bag/<dizi>, damga = tetik): stereo (/kitti/derinlik/stereo, SGBM), pg_16_1 (PG, 16 kanal + SGBM, tek tarama).
Başvuru: 64 kanal taramasının r % 4 != 0 halkalarındaki noktalar, EKF (~/veri/kitti/ekf/<dizi>.tum) ile tetik zamanına
  deskew'li (zbag.py ile aynı), cam2'ye düşürülmüş; görüntü içinde, kamera önünde.
Her başvuru noktası için: g = deskew'li uzaklık, d = yön; kamera derinliği Z = görüntü[v, u] geçerliyse (sonlu, > 0)
  s = (Z − t_z) / (R d)_z (aynı ışın üzerinde kamera z'si Z olan nokta; zbag.py doğrulamasıyla aynı), e = s − g.
Kutular g'ye göre. Kapsam = geçerli derinliği olan (s > 0) / görüntüdeki başvuru noktası.
Çıktı results/lvio/kitti_arama/kamera_derinlik/<dizi>.json. --dok: ayrıca <dizi>_nokta.npz (kare başına başvuru noktalarının
64 kanal taramasındaki indisi ve iki derinliğin s'si; geçersizde nan; hata_turu.py için)."""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, "/home/mehmet/papoulis-gerchberg-version-claude/scripts/kitti")
import k_ortak as ko  # noqa: E402
import rosbag2_py  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
KUTU = [("0-10", 0, 10), ("10-20", 10, 20), ("20-40", 20, 40), ("40+", 40, 1e9), ("tum", 0, 1e9)]
KENAR = np.logspace(-5, 1, 601)


class Olcu:
    def __init__(self):
        self.v = {k[0]: np.zeros(6 + len(KENAR) + 1) for k in KUTU}   # n_kamera, n, Σ|e|, Σe, n(|e|>1), Σ|e|/g, hist

    def ekle(self, g_tum, s, g):
        e = s - g
        for ad, lo, hi in KUTU:
            v = self.v[ad]
            v[0] += ((g_tum >= lo) & (g_tum < hi)).sum()
            m = (g >= lo) & (g < hi)
            if not m.any():
                continue
            em, gm = e[m], g[m]
            v[1] += m.sum(); v[2] += np.abs(em).sum(); v[3] += em.sum(); v[4] += (np.abs(em) > 1.0).sum()
            v[5] += (np.abs(em) / gm).sum()
            v[6:] += np.bincount(np.searchsorted(KENAR, np.abs(em) / gm), minlength=len(KENAR) + 1)

    def ozet(self):
        out = {}
        for ad, v in self.v.items():
            n = v[1]
            if n == 0:
                out[ad] = dict(n_kamera=int(v[0]), n=0)
                continue
            k = int(np.searchsorted(np.cumsum(v[6:]), n / 2))
            out[ad] = dict(n_kamera=int(v[0]), n=int(n), kapsam=float(n / v[0]), ortanca_bagil=float(KENAR[min(k, len(KENAR) - 1)]),
                           ortalama_abs_m=float(v[2] / n), isaretli_m=float(v[3] / n), pay_abs_gt_1m=float(v[4] / n))
        return out


def okuyucu(dz, konu):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=f"{ko.CIKTI}/bag/{dz}", storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=[f"/kitti/derinlik/{konu}"]))
    while r.has_next():
        _, veri, _ = r.read_next()
        m = deserialize_message(veri, Image)
        assert m.encoding == "32FC1"
        yield m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, np.asarray(m.data, np.uint8).view(np.float32).reshape(m.height, m.width)


def sonraki(it, tk):
    ts, I = next(it)
    while ts < tk - 1e-4:
        ts, I = next(it)
    assert abs(ts - tk) < 1e-4, f"damga {ts} ≠ tetik {tk}"
    return I


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dizi")
    ap.add_argument("--kare_sayisi", type=int, default=0)
    ap.add_argument("--dok", action="store_true")
    a = ap.parse_args()
    dok = dict(kare=[], idx=[], stereo=[], pg_16_1=[])
    dz = a.dizi
    D = ko.Dizi(dz)
    kal = D.kal
    H, W, K = kal["H"], kal["W"], kal["K"]
    Tc = kal["T_cam2_velo"]
    Rc, tc = Tc[:3, :3], Tc[:3, 3]
    ekf = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{dz}.tum", T_ek=np.linalg.inv(kal["T_velo_imu"]))
    konular = ("stereo", "pg_16_1")
    it = {k: okuyucu(dz, k) for k in konular}
    olc = {k: Olcu() for k in konular}
    n = D.n if not a.kare_sayisi else min(D.n, a.kare_sayisi)
    for i in range(n):
        p = np.fromfile(f"{D.kok}/velodyne_points/data/{D.bas + i:010d}.bin", np.float32).reshape(-1, 4)[:, :3].astype(np.float64)
        r = ko.halkalar(p)
        assert r is not None, f"halka denetimi: kare {i}"
        tn = ko.nokta_zamani(p, D.t_bas[i], D.t_son[i])
        tk = D.t_tetik[i]
        L = ko.sensore(ko.dunyaya(p, tn, ekf), ekf, tk)[r % 4 != 0]
        Pc = L @ Rc.T + tc
        with np.errstate(divide="ignore", invalid="ignore"):
            u = np.round(Pc[:, 0] * K[0, 0] / Pc[:, 2] + K[0, 2])
            v = np.round(Pc[:, 1] * K[1, 1] / Pc[:, 2] + K[1, 2])
        ic = (Pc[:, 2] > 0) & (u >= 0) & (u < W) & (v >= 0) & (v < H)
        L, u, v = L[ic], u[ic].astype(int), v[ic].astype(int)
        if a.dok:
            idx_ = np.flatnonzero(r % 4 != 0)[ic]
            dok["kare"].append(np.full(len(idx_), i, np.int32)); dok["idx"].append(idx_.astype(np.int32))
        g = np.linalg.norm(L, axis=1)
        dz_ = (L / g[:, None]) @ Rc[2]
        for k in konular:
            Z = sonraki(it[k], tk)[v, u].astype(np.float64)
            with np.errstate(divide="ignore", invalid="ignore"):
                s = (Z - tc[2]) / dz_
            iyi = np.isfinite(Z) & (Z > 0) & np.isfinite(s) & (s > 0)
            olc[k].ekle(g, s[iyi], g[iyi])
            if a.dok:
                dok[k].append(np.where(iyi, s, np.nan).astype(np.float32))
        if i % 500 == 0:
            print(f"{dz} {i}/{n}", flush=True)
    out = dict(dizi=dz, kare=n, **{k: olc[k].ozet() for k in konular})
    yol = f"{KOK}/results/lvio/kitti_arama/kamera_derinlik"
    os.makedirs(yol, exist_ok=True)
    if a.dok:
        np.savez_compressed(f"{yol}/{dz}_nokta.npz", **{k: np.concatenate(v) for k, v in dok.items()})
    else:
        json.dump(out, open(f"{yol}/{dz}.json", "w"), indent=1)
    print("bitti", dz, json.dumps(out["pg_16_1"]["tum"]), json.dumps(out["stereo"]["tum"]), flush=True)


if __name__ == "__main__":
    main()
