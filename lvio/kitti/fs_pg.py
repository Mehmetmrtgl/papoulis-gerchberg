#!/usr/bin/env python3
"""FoundationStereo derinliği ve PG (16 kanal + FoundationStereo) için kamera_derinlik.py --dok eşi (koşusuz; pg_claude, GPU):
  python3 fs_pg.py <dizi> --fs <FS fark klasörü> [--kare_sayisi N]
  python3 fs_pg.py <dizi> --denetim N    (girdi SGBM = /kitti/derinlik/stereo; çıkan PG'yi pg_16_1 konusuyla karşılaştırır)
FS: <klasör>/<kare:06d>.png, fark × 256 (uint16; 0 geçersiz). Z = fx · B / d (k_derinlik.py'deki SGBM ile aynı fx, B).
PG: k_derinlik.py'nin pg_16_1 kolu (zbag.py --pg_hesap ekf --pg_n 1 ile aynı yol): bu taramanın 16 kanal noktaları (r % 4 == 0)
  EKF ile tetik zamanına deskew, kapi (x > 0, |azimut| < 51°), izdusum (z-tampon) cam2'ye; pg_calistir(S, zed_preproc(S), LiDAR,
  "B", "lidar", maskeli, zed_agirlik 0.25, iterasyon 5).
Başvuru noktaları ve s = (Z − t_z) / (R d)_z kamera_derinlik.py ile aynı. Çıktı kamera_derinlik/<dizi>_nokta_fs.npz
(kare, idx, fs, pg_fs; geçersizde nan) ve <dizi>_fs_sure.json (kare başına PG süresi)."""
import argparse
import json
import os
import sys
import time
from types import SimpleNamespace

import cv2
import numpy as np

sys.path.insert(0, "/home/mehmet/papoulis-gerchberg-version-claude/scripts/pg_harness")
sys.path.insert(0, "/home/mehmet/papoulis-gerchberg-version-claude/scripts/kitti")
import pg_harness as h  # noqa: E402
import k_ortak as ko  # noqa: E402
import k_derinlik as kd  # noqa: E402
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from kamera_derinlik import okuyucu, sonraki  # noqa: E402

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
Y = f"{KOK}/results/lvio/kitti_arama/kamera_derinlik"
xp = h.xp


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dizi")
    ap.add_argument("--fs", default="")
    ap.add_argument("--kare_sayisi", type=int, default=0)
    ap.add_argument("--denetim", type=int, default=0)
    a = ap.parse_args()
    assert h.GPU, "HARNESS_GPU=1 gerekli"
    dz = a.dizi
    D = ko.Dizi(dz)
    kal = D.kal
    H, W, K = kal["H"], kal["W"], kal["K"]
    fx, B = kal["fx"], kal["taban"]
    Tc = kal["T_cam2_velo"]
    Rc, tc = Tc[:3, :3], Tc[:3, 3]
    ekf = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{dz}.tum", T_ek=np.linalg.inv(kal["T_velo_imu"]))
    CI = SimpleNamespace(k=[K[0, 0], 0.0, K[0, 2], 0.0, K[1, 1], K[1, 2], 0.0, 0.0, 1.0])
    T_X = (xp.asarray(Rc.astype(np.float32)), xp.asarray(tc.astype(np.float32)))
    hm = ko.halka_kumesi("16")
    n = D.n if not a.kare_sayisi else min(D.n, a.kare_sayisi)
    if a.denetim:
        n = min(n, a.denetim)
        st_it, pg_it = okuyucu(dz, "stereo"), okuyucu(dz, "pg_16_1")
    dok = dict(kare=[], idx=[], fs=[], pg_fs=[])
    sure, fark = [], []
    for i in range(n):
        p = np.fromfile(f"{D.kok}/velodyne_points/data/{D.bas + i:010d}.bin", np.float32).reshape(-1, 4)[:, :3].astype(np.float64)
        r = ko.halkalar(p)
        assert r is not None
        tn = ko.nokta_zamani(p, D.t_bas[i], D.t_son[i])
        tk = D.t_tetik[i]
        L = ko.sensore(ko.dunyaya(p, tn, ekf), ekf, tk)
        if a.denetim:
            S = sonraki(st_it, tk).astype(np.float32)
        else:
            d = cv2.imread(f"{a.fs}/{i:06d}.png", cv2.IMREAD_UNCHANGED)
            assert d is not None and d.shape == (H, W), f"FS kare {i}"
            d = d.astype(np.float32) / 256.0
            S = np.where(d > 0, fx * B / np.maximum(d, 1e-6), np.nan).astype(np.float32)
        t0 = time.time()
        pts = L[hm[r]]
        pts = pts[kd.kapi(pts)].astype(np.float32)
        vlp = kd.izdusum(xp.asarray(pts), CI, (H, W), T_X)
        S_x = xp.asarray(S)
        S_pre = h.pgm.zed_preproc(S_x.copy(), h.ZED_MAX)
        yay, _, _, _ = h.pg_calistir(S_x.copy(), S_pre.copy(), vlp.copy(), "B", "lidar", **kd.PG_AYAR)
        PG = h.np_(yay).astype(np.float32)
        sure.append(time.time() - t0)
        if a.denetim:
            P0 = sonraki(pg_it, tk)
            fa, fb = np.isfinite(P0) & (P0 > 0), np.isfinite(PG) & (PG > 0)
            fark.append((int((fa != fb).sum()), float(np.max(np.abs(P0[fa & fb] - PG[fa & fb]))) if (fa & fb).any() else 0.0))
            continue
        Lh = L[r % 4 != 0]
        idx_ = np.flatnonzero(r % 4 != 0)
        Pc = Lh @ Rc.T + tc
        with np.errstate(divide="ignore", invalid="ignore"):
            u = np.round(Pc[:, 0] * K[0, 0] / Pc[:, 2] + K[0, 2])
            v = np.round(Pc[:, 1] * K[1, 1] / Pc[:, 2] + K[1, 2])
        ic = (Pc[:, 2] > 0) & (u >= 0) & (u < W) & (v >= 0) & (v < H)
        Lh, u, v, idx_ = Lh[ic], u[ic].astype(int), v[ic].astype(int), idx_[ic]
        g = np.linalg.norm(Lh, axis=1)
        dz_ = (Lh / g[:, None]) @ Rc[2]
        dok["kare"].append(np.full(len(idx_), i, np.int32)); dok["idx"].append(idx_.astype(np.int32))
        for k, I in (("fs", S), ("pg_fs", PG)):
            Z = I[v, u].astype(np.float64)
            with np.errstate(divide="ignore", invalid="ignore"):
                s = (Z - tc[2]) / dz_
            iyi = np.isfinite(Z) & (Z > 0) & np.isfinite(s) & (s > 0)
            dok[k].append(np.where(iyi, s, np.nan).astype(np.float32))
        if i % 500 == 0:
            print(f"{dz} {i}/{n}", flush=True)
    if a.denetim:
        print("denetim (geçerlilik farkı piksel, en büyük |fark| m):", fark, flush=True)
        return
    np.savez_compressed(f"{Y}/{dz}_nokta_fs.npz", **{k: np.concatenate(v) for k, v in dok.items()})
    json.dump(dict(pg_s_ortanca=float(np.median(sure)), pg_s_ortalama=float(np.mean(sure)), kare=n),
              open(f"{Y}/{dz}_fs_sure.json", "w"))
    print("bitti", dz, n, flush=True)


if __name__ == "__main__":
    main()
