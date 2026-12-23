#!/usr/bin/env python3
"""Yörüngelerin ilk S saniyesi için aynı ölçüler: kismi.py <dizi> <S> <koşu klasörü> ...   (velodyne çerçeveli tum.txt ya da fastlivo2_poz.txt)"""
import os, sys
import numpy as np
KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, f"{KOK}/lvio/kitti")
import keval as kv
from keval import kd, ko
dz, S = sys.argv[1], float(sys.argv[2])
D = ko.Dizi(dz); G, t = D.gt(), D.t_tetik
for rd in sys.argv[3:]:
    y, cer = (f"{rd}/tum.txt", "velodyne") if os.path.exists(f"{rd}/tum.txt") and not os.path.exists(f"{rd}/fastlivo2_poz.txt") else (f"{rd}/fastlivo2_poz.txt", "imu")
    e = np.loadtxt(y).reshape(-1, 8); e[:, 0] -= 86400.0 * np.floor(e[0, 0] / 86400.0); e = e[np.argsort(e[:, 0])]
    e = kv.velo_cercevesi(e, cer, D.kal["T_velo_imu"])
    m = t <= t[0] + S
    E = kv.ara_deger(e, t[m]); o = kd.kol_degerlendir(E, G[m], t[m], D.kal["T_cam0_velo"], np.c_[t[m], G[m][:, :3, 3]])
    f = lambda k: "–" if o.get(k) is None else f"{o[k]:.3f}"
    print(f"{os.path.basename(rd):28s} ilk {S:.0f} s: yatay {f('ape_yatay')} 3B {f('ape_3b')} t_err {f('kitti_t_yuzde')} r_err {o.get('kitti_r_derece_m') or 0:.5f}")
