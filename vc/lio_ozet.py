#!/usr/bin/env python3
"""lio.txt özeti: gerçek / işaretli (sanal ya da eski tarama) noktalar: giren, güncellemede kullanılan pay, ortalama işaretli ve mutlak artık,
bilgi payı, kare başına süre.  lio_ozet.py <koşu> ..."""
import os, sys
import numpy as np
V = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
print(f"{'koşu':16s} | gerçek: nokta  kullanılan  art.ort  |art|  | işaretli: nokta  kullanılan  art.ort  |art|  bilgi payı | LIO ms  toplam ms | yatay APE")
import json
for a in sys.argv[1:]:
    p = f"{V}/sonuc/fl/{a}/lio.txt"
    if not os.path.exists(p): continue
    R = [x.split() for x in open(p)]; n = max(len(x) for x in R)
    L = np.array([x for x in R if len(x) == n], float)[20:]
    g, m = L[:, 1:6], L[:, 6:11]
    t = lambda q: (q[:, 0].mean(), q[:, 1].sum() / max(q[:, 0].sum(), 1), (q[:, 2] * q[:, 1]).sum() / max(q[:, 1].sum(), 1), (q[:, 3] * q[:, 1]).sum() / max(q[:, 1].sum(), 1))
    G, M = t(g), t(m)
    pay = np.median(m[:, 4] / np.maximum(g[:, 4] + m[:, 4], 1e-9))
    o = json.load(open(f"{V}/sonuc/fl/{a}/olcu.json"))
    print(f"{a:16s} | {G[0]:12.0f} {100*G[1]:9.0f}% {1000*G[2]:+8.1f} {1000*G[3]:6.1f} mm | {M[0]:13.0f} {100*M[1]:9.0f}% {1000*M[2]:+8.1f} {1000*M[3]:6.1f} mm {100*pay:6.0f}% | {1000*L[:, -2].mean():6.0f} {1000*L[:, -1].mean():8.0f} | {o['ape_yatay']:.2f}")
