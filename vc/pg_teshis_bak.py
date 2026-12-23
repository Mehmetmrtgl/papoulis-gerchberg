#!/usr/bin/env python3
"""Teşhis örneklerinin özeti (ana makine). Dik hata: |s − g| · |n·d|, n = tam 64 kanal taramasında noktanın 12 komşusunun
düzlem normali. Yalnız teşhis içindir; saklı halkalarla yöntem sıralanmaz, karar odometriyle verilir."""
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from scipy.spatial import cKDTree

KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def normaller(a):
    L, X = a
    t = cKDTree(L)
    _, j = t.query(X, k=12)
    P = L[j].astype(np.float64)
    c = P.mean(1, keepdims=True)
    C = np.einsum("nki,nkj->nij", P - c, P - c) / 12
    w, V = np.linalg.eigh(C)
    return V[:, :, 0].astype(np.float32), np.sqrt(np.maximum(w[:, 0], 0)).astype(np.float32)


def yukle(dz):
    z = np.load(f"{KOK}/sonuc/teshis/{dz}.npz")
    q = {k: z[k] for k in z.files if k not in ("L", "Ln", "r", "no")}
    b = np.r_[0, np.cumsum(z["Ln"])]
    L = z["L"]
    X = q["d"] * q["g"][:, None]
    is_ = [(L[b[k]:b[k + 1]], X[q["kare"] == k]) for k in range(len(b) - 1)]
    with ProcessPoolExecutor(8) as ex:
        s = list(ex.map(normaller, is_))
    q["n"] = np.concatenate([x[0] for x in s])
    q["puruz"] = np.concatenate([x[1] for x in s])
    q["cos"] = np.abs(np.einsum("ni,ni->n", q["n"], q["d"]))
    return q


def satir(ad, e, dik, m, n0):
    k = m & np.isfinite(e)
    a, b = np.abs(e[k]), dik[k]
    return (f"  {ad:10s} kapsam {k.sum() / n0:5.2f}  |e| ort {a.mean():6.2f} ortanca {np.median(a):5.2f} >1m %{100 * (a > 1).mean():4.1f} sapma {e[k].mean():+6.2f} | "
            f"dik ort {b.mean():5.3f} ortanca {np.median(b):5.3f} p90 {np.percentile(b, 90):5.2f} >0.2m %{100 * (b > 0.2).mean():4.1f}")


if __name__ == "__main__":
    for dz in sys.argv[1:] or ["05", "07", "09"]:
        q = yukle(dz)
        np.savez(f"{KOK}/sonuc/teshis/{dz}_n.npz", n=q["n"], puruz=q["puruz"])
        g, c = q["g"], q["cos"]
        print(f"== {dz}  ({len(g)} nokta)")
        # LiDAR etkisi
        et = np.abs(1 / q["s_pg"] - 1 / q["s_suz"])
        ger = np.abs(1 / q["s_ara"] - 1 / q["s_suz"])
        ort = np.isfinite(et) & np.isfinite(ger)
        for a, b in ((0, 1.5), (1.5, 3), (3, 5), (5, 8), (8, 12), (12, 30)):
            k = ort & (q["uz_px"] >= a) & (q["uz_px"] < b)
            if k.sum() > 100:
                print(f"  LiDAR pikseline {a}-{b} px: nokta payı {k.sum() / ort.sum():.2f}, PG'nin LiDAR yüzünden değişimi / LiDAR-stereo farkı = {np.median(et[k]) / np.median(ger[k]):.3f}")
        for lo, hi in ((0, 1e9), (0, 10), (10, 20), (20, 40), (40, 1e9)):
            m = (g >= lo) & (g < hi)
            print(f" uzaklık {lo}-{hi if hi < 1e8 else '…'} m: {m.sum()}")
            for k in ("s_st", "s_suz", "s_pg", "s_pgt", "s_f0", "s_f1", "s_f2", "s_f3", "s_f4", "s_f5", "s_ara"):
                if lo or hi < 1e8:
                    if k in ("s_f1", "s_f2", "s_f3", "s_f4", "s_f5", "s_suz"):
                        continue
                e = q[k] - g
                print(satir(k, e, np.abs(e) * c, m, m.sum()))
