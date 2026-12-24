#!/usr/bin/env python3
"""16 kanaldan PG ile doldurulmuş 64 kanallı tarama: odometri girdisi + gerçek 64 kanala göre hata.  tam64_uret.py <dizi> <parça> <parça sayısı> [--uzaklik] [--yalniz_olc]
Bulut (veri/bag/<dizi>/tp<parça>.bag; --uzaklik ile tu): ham taramanın bırakılan 16 halkası aynen + PG'nin doldurduğu hücreler, gerçek 64 kanallı taramayla aynı biçimde
(halka numarası, sütunun ateşleme anı, zaman sırası, işaretsiz). Eski tarama, poz, GPS kullanılmaz. Ölçüm: veri/hoca/tam64[u]_<dizi>_<parça>.npz"""
import json
import os
import sys
import time

import numpy as np
from scipy.spatial import cKDTree

import tam64 as t

h, ko, mo = t.h, t.ko, t.mo


def main():
    dz, p, n = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]); UZ, YO = "--uzaklik" in sys.argv, "--yalniz_olc" in sys.argv; D = ko.Dizi(dz); b0, b1 = D.n * p // n, D.n * (p + 1) // n; ay = {**t.AYAR, "ters": not UZ}
    y = f"{t.V}/veri/bag/{dz}/{'tu' if UZ else 'tp'}{p}.bag"; W = None if YO else h.o.Bag1(y + ".yarim"); L, U, say, t0 = [], [], dict(kare=0, gizli=0, dolan=0, pg48=0, karsiliksiz=0, pg16=0, ham=0, girdi=0, zaman_fark=0.0), time.time()
    for i, (m, tt, x) in enumerate(h.akis(f"{t.V}/veri/bag/{dz}/lidar_64.bag", b0, b1), b0):
        G, _ = t.matris(x); M = t.maskele(G); X, s = t.doldur(M, t.stereo(D, i), D.kal, **ay); T = D.t_son[i] - D.t_bas[i]; say["zaman_fark"] = max(say["zaman_fark"], float(np.abs(np.mod(ko.nokta_zamani(x["xyz"].astype(float), 0.0, T) - x["time"] + T / 2, T) - T / 2).max()))
        giz = np.isfinite(G) & (G > 1) & (G <= 80); giz[t.BIRAK] = False; s48 = s.copy(); s48[t.BIRAK] = False; o = s48 & giz; r, c = np.nonzero(o)
        A, _, _ = t.baslangic(M, "dogrusal"); B, _, _ = t.baslangic(M, "yakin"); Q = np.concatenate([x["xyz"][x["ring"] % 4 == 3].astype(float), t.noktalar(X, s)])
        L.append(np.stack([np.full(len(r), i, np.float32), r, c, G[o], X[o] - G[o], A[o] - G[o], B[o] - G[o]], 1).astype(np.float32))
        for k, v in dict(kare=1, gizli=giz.sum(), dolan=o.sum(), pg48=s48.sum(), karsiliksiz=(s48 & ~np.isfinite(G)).sum(), pg16=(s & ~s48).sum(), ham=np.isfinite(G).sum(), girdi=np.isfinite(M).sum()).items(): say[k] += int(v)
        if i % 10 == 0:                                                              # 3B: üretilen noktadan en yakın gerçek noktaya, gizli gerçek noktadan üretilen buluta ve yalnız 16 kanala uzaklık
            g = x["xyz"].astype(float); u = np.linalg.norm(g, axis=1); gg = g[(x["ring"] % 4 != 3) & (u > 1) & (u <= 80)]; U.append((cKDTree(g).query(t.noktalar(X, s48))[0], cKDTree(Q).query(gg)[0], cKDTree(g[x["ring"] % 4 == 3]).query(gg)[0]))
        if YO: continue
        q = np.zeros(int(s.sum()), h.NOKTA); q["xyz"] = t.noktalar(X, s); q["ring"] = 63 - np.nonzero(s)[0]; q["time"] = ko.nokta_zamani(q["xyz"].astype(float), 0.0, T); z = np.concatenate([x[x["ring"] % 4 == 3], q]); z = z[np.argsort(z["time"], kind="stable")]; assert np.isfinite(z["xyz"]).all()
        m.width = len(z); m.row_step = m.width * m.point_step; m.data = z.view(np.uint8); W.yaz("/points_raw", m, tt)
    if W: W.kapat(); os.replace(y + ".yarim", y)
    np.savez(f"{t.V}/veri/hoca/tam64{'u' * UZ}_{dz}_{p}.npz", L=np.concatenate(L), **{f"U{j}": np.concatenate([q[j] for q in U]).astype(np.float32) for j in range(3) if U}, say=json.dumps(say)); print(dz, p, say, f"{time.time() - t0:.0f} s", flush=True)


if __name__ == "__main__":
    main()
