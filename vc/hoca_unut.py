#!/usr/bin/env python3
"""PG başlangıcını ne kadar unutuyor: hoca_unut.py  (stereo başlangıç ile aynı hücrelerde LiDAR ara değeri başlangıcı yan yana)
Yineleme sayısı arttıkça: stereonun sonuçtaki payı, iki başlangıcın sonuç farkı, gerçek 64 kanala göre hatalar."""
import json, os, sys; os.environ["OPENBLAS_NUM_THREADS"] = "1"
import numpy as np, hoca_girdi as h
from multiprocessing import Pool
mo, ko = h.mo, h.ko; N = [5, 10, 20, 50, 100, 300]
def is_(a):
    dz, i = a; y_ = f"{h.V}/veri/unut/{dz}_{i:04d}.json"
    if os.path.exists(y_): return json.load(open(y_))
    D = ko.Dizi(dz); ekf, M = h.hazirla(D); Y = h.YOL[dz]; B = f"{h.V}/veri/bag/{dz}"; al = lambda y: next(h.akis(y, i, i + 1))[2]
    x16, x64, bir = al(f"{B}/lidar_16.bag"), al(f"{B}/lidar_64.bag"), al(Y[0]); n = len(x16) - np.load(Y[1])["ac_yeni_atilan"][i]
    K, X, s, p, eski, g, giz, GH, _ = h.coz(D, ekf, M, i, x64, bir, n); A = h.ara_deger(K.G)
    ok = s & np.isfinite(GH) & (GH > 1) & (GH <= 80); z = np.zeros_like(K.G); r = []
    for sg in (1.0, 0.16):
        a_, b_, w = K.ilk, np.where(K.san & np.isfinite(A), A, K.dolgu), K.san * 1.0; o = 0
        for m in N:                                                  # kaldığı yerden sürer
            a_, b_, w = mo.pg(a_, K.olc, K.G, M[sg], m - o), mo.pg(b_, K.olc, K.G, M[sg], m - o), mo.pg(w, K.olc, z, M[sg], m - o); o = m
            ea, eb = (a_ - GH)[ok], (b_ - GH)[ok]
            r.append([float(v) for v in (w[s].mean(), np.median(abs(a_ - b_)[s]), np.median(abs(ea)), np.median(abs(eb)), np.sqrt((ea ** 2).mean()), np.sqrt((eb ** 2).mean()))])
    json.dump(r, open(y_, "w")); return r
if __name__ == "__main__":
    J = [(d, int(i)) for d in ("05", "07", "09") for i in np.linspace(50, ko.Dizi(d).n - 50, 4)]
    with Pool(2) as q: R = np.array(q.map(is_, J, chunksize=1)).mean(0)
    k = 0
    for sg in (1.0, 0.16):
        for m in N:
            print(f"sv {sg} n {m:4d} | stereo payı %{100*R[k][0]:.0f} | iki başlangıç farkı {100*R[k][1]:.1f} cm | ortanca hata stereo/LiDAR {100*R[k][2]:.1f} / {100*R[k][3]:.1f} cm | RMSE {R[k][4]:.2f} / {R[k][5]:.2f} m"); k += 1
