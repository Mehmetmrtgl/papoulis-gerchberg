#!/usr/bin/env python3
"""Kaynak birleşimleri: halka ara değeri ile kameranın (stereo) birbirini doğrulaması. Yalnız teşhis."""
import sys, os
import numpy as np
KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FB = {"05": 379.8, "07": 379.8, "09": 379.8}
for dz in ("05", "07", "09"):
    z = np.load(f"{KOK}/sonuc/teshis/{dz}.npz"); n = np.load(f"{KOK}/sonuc/teshis/{dz}_n.npz")["n"]
    q = {k: z[k] for k in z.files if k not in ("L", "Ln", "r", "no")}
    g = q["g"]; c = np.abs(np.einsum("ni,ni->n", n, q["d"]))
    def yaz(ad, s, m):
        m = m & np.isfinite(s); e = s[m] - g[m]; b = np.abs(e) * c[m]
        print(f"  {ad:34s} kapsam {m.mean():.2f}  |e| ort {np.abs(e).mean():5.2f} ortanca {np.median(np.abs(e)):.2f} >1m %{100*(np.abs(e)>1).mean():4.1f} sapma {e.mean():+.2f} | dik ort {b.mean():.3f} p90 {np.percentile(b,90):.2f} >0.2m %{100*(b>0.2).mean():4.1f}")
    print("==", dz)
    ara, st = q["s_ara"], q["s_st"]
    hep = np.ones(len(g), bool)
    yaz("PG (final)", q["s_pg"], hep); yaz("ara deger", ara, hep)
    for k in range(6): yaz(f"fark PG f{k}", q[f"s_f{k}"], hep)
    f = q["s_f4"]
    for t in (0.5, 1, 2):
        ok = np.abs(1/ara - 1/st) * 379.8 < t
        yaz(f"ara, stereo dogruladi < {t} px", ara, ok)
        yaz(f"stereo, ayni kume", st, ok)
        yaz(f"  fark PG, ayni kume", f, ok)
    red = np.isfinite(ara) & np.isfinite(st) & ~(np.abs(1/ara - 1/st) * 379.8 < 1)
    yaz("celisen: ara", ara, red); yaz("celisen: fark PG", f, red); yaz("celisen: final PG", q["s_pg"], red)
    arasi = (q["s_pg"] >= np.minimum(q["gu"], q["gl"])) & (q["s_pg"] <= np.maximum(q["gu"], q["gl"]))
    yaz("final PG, halka arasi", q["s_pg"], arasi)
