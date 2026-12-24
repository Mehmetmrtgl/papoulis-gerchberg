#!/usr/bin/env python3
"""tam64 PG'sinin ayarı, deneme dizilerinden ayrı bir dizide (KITTI 10): tam64_ara.py [dizi] [kare sayısı] [küme: 1 süzgeç, 2 yakınsayana kadar yineleme ve başlangıcın etkisi]"""
import itertools
import sys
from multiprocessing import Pool

import numpy as np

import tam64 as t

h, ko = t.h, t.ko; DZ = sys.argv[1] if len(sys.argv) > 1 else "10"; N = int(sys.argv[2]) if len(sys.argv) > 2 else 48; D = ko.Dizi(DZ); KUME = int(sys.argv[3]) if len(sys.argv) > 3 else 1
AY = {"doğrusal (1/uzaklık), PG yok": None, "en yakın kanal, PG yok": None, "kamera + doğrusal, PG yok": None}
K1 = [(0, 1.0, .16, 5, "yakin", 0), (0, 1.0, .16, 5, "yakin", 1), (1, 1.0, .16, 5, "yakin", 1), (0, 1.0, .16, 5, "dogrusal", 0), (1, 1.0, .16, 5, "dogrusal", 0), (1, 1.0, .16, 5, "dogrusal", 1), (0, .16, .16, 5, "yakin", 1), (1, .16, .16, 5, "dogrusal", 1),
                                 *[(1, sv, su, n, "dogrusal", k) for sv, su, n, k in itertools.product((.25, .5), (.16, .5, 1.0), (20,), (0, 1))], (1, .25, .5, 100, "yakin", 0), (1, .5, .5, 100, "yakin", 0), (0, .25, .5, 100, "yakin", 0)]
K2 = [(1, .35, 1.0, 100, "yakin", 0), (1, .5, 1.0, 20, "yakin", 0), (1, .5, 1.0, 50, "yakin", 0), (1, .5, 1.0, 100, "yakin", 0), (1, .5, 1.0, 100, "dogrusal", 0), (1, .5, 1.0, 100, "yakin", 1), (1, 1.0, 1.0, 100, "yakin", 0), (1, .5, 3.0, 100, "yakin", 0), (0, .5, 1.0, 100, "yakin", 0), (0, .5, 1.0, 100, "yakin", 1)]
for ters, sv, su, n, tur, kam in (K1 if KUME == 1 else K2):
    AY[f"{'1/uzaklık' if ters else 'uzaklık '} σv {sv:g} σy {su:g} n {n} {tur}{' + kamera' if kam else ''}"] = dict(ters=bool(ters), sv=sv, su=su, n=n, tur=tur, kam=kam)


def is_(i):
    x = next(h.akis(f"{t.V}/veri/bag/{DZ}/lidar_64.bag", i, i + 1))[2]; G, _ = t.matris(x); M = t.maskele(G); S = t.stereo(D, i); x0, alan, iki = t.baslangic(M, "dogrusal"); giz = np.isfinite(G) & (G > 1) & (G <= 80); giz[t.BIRAK] = False; T = D.kal["T_cam2_velo"]; Q = {}
    kam = t.mo.kamera_baslangic(S, t.bos_doldur(np.where(np.isfinite(M), M, x0)), T[:3, :3], T[:3, 3], D.kal["K"])
    for ad, a in AY.items():
        if a is None: X = x0 if ad.startswith("doğ") else (t.baslangic(M, "yakin")[0] if ad.startswith("en") else np.where(np.isfinite(kam), kam, x0)); s = alan & np.isfinite(X) & (X > 1) & (X <= 80)
        else: b = dict(a); k = b.pop("kam"); X, s = t.doldur(M, S if k else None, D.kal, **b)
        o = s & giz; e = X[o] - G[o]; Q[ad] = (e, np.isfinite(kam)[o], iki[o], int(s.sum()), int(giz.sum()), int((s & ~np.isfinite(G)).sum()), int((giz & iki).sum()))
    return Q


if __name__ == "__main__":
    with Pool(12) as p: R = p.map(is_, np.linspace(5, D.n - 6, N).astype(int), chunksize=1)
    print(f"KITTI {DZ}, {N} kare | gerçek dönüşü olan gizli hücrelerin dolan payı, dolan ama gerçekte dönüşü olmayan pay, sonra hata (bütün çevre) ve kamera alanı")
    for ad in AY:
        e, k, z = (np.concatenate([r[ad][j] for r in R]) for j in range(3)); s, g, y, gi = (sum(r[ad][j] for r in R) for j in (3, 4, 5, 6)); o, c, b = t.olcu(e), t.olcu(e[k]), t.olcu(e[z])
        print(f"{ad:52s} dolan %{100 * len(e) / g:.1f} karşılıksız %{100 * y / s:.1f} | ortanca {100 * o['ortanca']:5.1f} cm ≤20 %{o['a20']:.1f} ≤1m %{o['a100']:.1f} RMSE {o['rmse']:.2f} | kamera alanı {100 * c['ortanca']:5.1f} ≤20 %{c['a20']:.1f} ≤1m %{c['a100']:.1f} RMSE {c['rmse']:.2f} | iki komşusu dolu {100 * b['ortanca']:5.1f} RMSE {b['rmse']:.2f}")
