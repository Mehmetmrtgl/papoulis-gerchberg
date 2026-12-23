#!/usr/bin/env python3
"""RTAB-Map koşularının yatay APE'si (scripts/kitti/k_odom_degerlendir.py'nin aynı fonksiyonuyla): rtab_deger.py <dizi> <ad öneki> [--kok klasör]
Koşu başına kol değerleri, sonra kol başına ortalama ± std; ilk 3 saniyedeki açılış boşluğu dışında kare atlayan ya da izi kaybeden koşular ortalamaya girmez, işaretlenir."""
import argparse, glob, json, os, sys
import numpy as np
V = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, f"{V}/scripts/kitti"); sys.path.insert(0, f"{V}/scripts")
import k_odom_degerlendir as kd  # noqa: E402
ap = argparse.ArgumentParser(); ap.add_argument("dizi"); ap.add_argument("on"); ap.add_argument("--kok", default=f"{V}/veri/rtab/odom"); ap.add_argument("--json", default="")
a = ap.parse_args()
D = kd.ko.Dizi(a.dizi); G = D.gt(); t = D.t_tetik; gt = np.c_[t, G[:, :3, 3]]; Tr = D.kal["T_cam0_velo"]
T, hep = {}, {}
for b in sorted(glob.glob(f"{a.kok}/{a.on}*/bitti")):
    d = os.path.dirname(b); s = []
    for f in sorted(glob.glob(f"{d}/*.tum")):
        k = os.path.basename(f)[:-4]
        if not os.path.getsize(f): s.append(f"{k} boş"); continue
        e = kd.bd.tum_oku(f); o = kd.kol_degerlendir(e, G, t, Tr, gt)
        b_ = np.diff(e[:, 0]); y = e[:-1, 0] - t[0]                                  # kare boşlukları ve yerleri
        sonra = int(((b_ > 0.35) & (y > 3)).sum()) + int((np.abs(e[e[:, 0] - t[0] > 3, 1:8]).sum(1) == 0).sum())
        acilis = float(b_[y <= 3].max(initial=0))
        hep.setdefault(os.path.basename(d), {})[k] = o
        iyi = sonra == 0 and o["kare_orani"] >= 0.98
        if iyi: T.setdefault(k, []).append((o["ape_yatay"], o["kitti_t_yuzde"], o["yol_orani"]))
        s.append(f"{k} {o['ape_yatay']:.2f}" + ("" if iyi else f" (ELENDİ: kare {o['kare_orani']:.3f}, 3 s'den sonra kayıp {sonra})"))
    print(os.path.basename(d), " | ".join(s), f" açılış boşluğu {acilis:.2f} s")
for k, v in T.items():
    v = np.array(v, float); print(f"{k:14s} yatay APE {v[:, 0].mean():.2f} ± {v[:, 0].std(ddof=1) if len(v) > 1 else 0:.2f}  t_err {v[:, 1].mean():.2f} %  yol oranı {v[:, 2].mean():.4f}  ({len(v)} koşu)")
if a.json: json.dump(hep, open(a.json, "w"))
