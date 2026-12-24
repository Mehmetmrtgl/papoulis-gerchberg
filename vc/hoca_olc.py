#!/usr/bin/env python3
"""hoca_girdi.py ölçümlerinin özeti (gerçek 64 kanal doğru kabul edilerek): hoca_olc.py [--oz]  -> docs/hoca/olcum.json ve ekrana tablo
Hata = üretilen uzaklık - aynı açısal hücredeki gizli gerçek ölçüm. Gizli 48 halka hiçbir girdiye girmez."""
import glob
import json
import os
import sys

import numpy as np

V = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); OZ = "_oz" if "--oz" in sys.argv else ""
KAY = ["PG (son sürüm)", "yalnız kamera başlangıcı", "yalnız LiDAR ara değeri", "PG, düşey 0,16", "PG, düşey 0,48"]; KUTU = [(1, 10), (10, 20), (20, 40), (40, 80)]


def oz(e, g=None):
    a = np.abs(e); r = dict(n=int(len(e)), ortanca=float(np.median(a)), ortalama=float(a.mean()), rmse=float(np.sqrt((a.astype(float) ** 2).mean())), p90=float(np.quantile(a, .9)), yan=float(np.median(e)), **{f"alti_{int(100 * x)}cm": float((a <= x).mean() * 100) for x in (.1, .2, .5, 1)})
    if g is not None: r["bagil_yuzde"] = float(np.median(a / g) * 100)
    return r


J = {}
for dz in ("05", "07", "09"):
    F = sorted(glob.glob(f"{V}/veri/hoca/olcum{OZ}_{dz}_*.npz"));
    if not F: continue
    Z = [np.load(f) for f in F]; L = np.concatenate([z["L"] for z in Z]); O = np.concatenate([z["O"] for z in Z]); S = {}
    for z in Z:
        for k, v in json.loads(str(z["say"])).items(): S[k] = S.get(k, 0) + v
    r, g = L[:, 1], L[:, 2]; j = dict(say=S, kaynak={}, birikim=oz(O[:, 3], O[:, 2]))
    ok = np.isfinite(L[:, 3:8]).all(1); assert ok.mean() > 0.999; L, r, g = L[ok], r[ok], g[ok]
    for q, ad in enumerate(KAY): j["kaynak"][ad] = oz(L[:, 3 + q], g)
    e, ka, li = L[:, 3], L[:, 4], L[:, 5]
    j["uzaklik"] = {f"{a}-{b}": dict(pay=float(((g >= a) & (g < b)).mean() * 100), pg=oz(e[(g >= a) & (g < b)], g[(g >= a) & (g < b)]), lidar=oz(li[(g >= a) & (g < b)]), kamera=oz(ka[(g >= a) & (g < b)])) for a, b in KUTU}
    j["blok"] = {"üst 32 halka": oz(e[r < 32], g[r < 32]), "alt 32 halka": oz(e[r >= 32], g[r >= 32])}; j["blok_lidar"] = {"üst 32 halka": oz(li[r < 32]), "alt 32 halka": oz(li[r >= 32])}
    U = [np.concatenate([z[f"U{i}"] for z in Z]) for i in range(7)]; es = U[6] > 0.5; f = lambda u: dict(ortanca=float(np.median(u)), p90=float(np.quantile(u, .9)), alti_10=float((u <= .1).mean() * 100), alti_20=float((u <= .2).mean() * 100), alti_50=float((u <= .5).mean() * 100), ortalama=float(u.mean()))
    j["b3"] = dict(pg_gercege=f(U[0]), pg_karsiliksiz=f(U[0][~es]), pg_karsilikli=f(U[0][es]), karsiliksiz_pay=float((~es).mean() * 100), hucre_siniri=f(U[1]), gizli_uretilene=f(U[2]), gizli_1610a=f(U[3]), gizli_16ya=f(U[4]), eski_gercege=f(U[5]))
    p, t = j["b3"]["pg_gercege"]["alti_20"], j["b3"]["gizli_uretilene"]["alti_20"]; j["b3"]["F20"] = 2 * p * t / (p + t); j["pay"] = [float(x) for x in np.concatenate([z["P"] for z in Z if z["P"].size]).mean(0)]; J[dz] = j
os.makedirs(f"{V}/docs/hoca", exist_ok=True); json.dump(J, open(f"{V}/docs/hoca/olcum{OZ}.json", "w"), indent=1, ensure_ascii=False)
for dz, j in J.items():
    s = j["say"]; print(f"\n== {dz}: {s['kare']} kare (Codex'in bulutuyla bire bir aynı: {s['esit']}) | PG noktası {s['pg']:,}, karşılaştırılan {j['kaynak'][KAY[0]]['n']:,}")
    print(f"   gizli hücre {s['hucre']:,}: kamera içinde %{100 * s['hucre_kamera'] / s['hucre']:.1f}; kamera içinde PG'nin doldurduğu %{100 * s['dolu'] / s['hucre_kamera']:.1f}, birikimin {100 * s['birikim_dolu_kamera'] / s['hucre_kamera']:.1f}; bütün çevrede PG %{100 * s['dolu'] / s['hucre']:.1f}, birikim %{100 * s['birikim_dolu'] / s['hucre']:.1f}")
    for k, v in j["kaynak"].items(): print(f"   {k:26s} ortanca {100 * v['ortanca']:5.1f} cm  ort {100 * v['ortalama']:5.1f}  RMSE {v['rmse']:.2f} m  p90 {v['p90']:.2f}  <=10 {v['alti_10cm']:.1f}  <=20 {v['alti_20cm']:.1f}  <=50 {v['alti_50cm']:.1f}  <=1m {v['alti_100cm']:.1f}  yan {100 * v['yan']:+.1f}  bağıl %{v['bagil_yuzde']:.2f}")
    v = j["birikim"]; print(f"   10 taramanın gizli hücresi    ortanca {100 * v['ortanca']:5.1f} cm  ort {100 * v['ortalama']:5.1f}  <=20 {v['alti_20cm']:.1f}  <=1m {v['alti_100cm']:.1f}  n {v['n']:,}")
    for k, v in j["uzaklik"].items(): print(f"   {k:6s} m pay %{v['pay']:.1f}  PG {100 * v['pg']['ortanca']:.1f} cm (bağıl %{v['pg']['bagil_yuzde']:.2f}, >1m %{100 - v['pg']['alti_100cm']:.1f})  LiDAR ara {100 * v['lidar']['ortanca']:.1f}  kamera {100 * v['kamera']['ortanca']:.1f}")
    for k in j["blok"]: print(f"   {k}: PG {100 * j['blok'][k]['ortanca']:.1f} cm, LiDAR ara {100 * j['blok_lidar'][k]['ortanca']:.1f} cm")
    for k, v in j["b3"].items(): print(f"   3B {k}: " + (f"{v:.1f}" if isinstance(v, float) else f"ortanca {100 * v['ortanca']:.1f} cm, <=20 cm %{v['alti_20']:.1f}, <=50 %{v['alti_50']:.1f}, p90 {v['p90']:.2f}"))
    print("   PG'de ağırlık: kamera / ölçüm / dolgu", np.round(j["pay"], 3))
