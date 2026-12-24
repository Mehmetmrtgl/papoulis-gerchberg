#!/usr/bin/env python3
"""tam64_uret.py ölçümlerinin özeti (gerçek 64 kanal doğru kabul edilerek): tam64_olc.py [--uzaklik] [dizi ...]  -> docs/hoca/tam64/olcum.json
Parçalar ayrı ayrı 0,5 mm'lik histograma indirgenir (yüz milyonlarca nokta belleğe birlikte alınmaz); ortanca bu yüzden en çok 0,5 mm oynar, öteki değerler tam."""
import glob
import json
import os
import re
import sys
from multiprocessing import Pool

import numpy as np

import tam64 as t

mo, ko, kamerada = t.mo, t.ko, t.h.kamerada
V = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); KN = np.r_[np.arange(0, 3, 0.0005), np.geomspace(3, 200, 3000)]; BN = np.arange(0, 0.5, 0.0001); UZK = ((1, 10), (10, 20), (20, 40), (40, 80)); ESIK = np.logspace(-2, 1, 61)


def biriktir(e):
    f = np.abs(e.astype(np.float64)); return np.r_[len(f), f.sum(), (f ** 2).sum(), [(f <= x).sum() for x in (.1, .2, .5, 1.0)], np.histogram(f, KN)[0]], np.histogram(np.clip(e, -2.9999, 2.9999), np.r_[-3:3:12001j])[0]


def ort(h, k):
    c = np.cumsum(h); y = c[-1] / 2; j = int(np.searchsorted(c, y)); return float(k[j] + (k[j + 1] - k[j]) * (y - (c[j - 1] if j else 0)) / max(h[j], 1))


def bitir(T):
    a, s = T; n = a[0]; return dict(n=int(n), ortanca=ort(a[7:], KN), ort=float(a[1] / n), rmse=float(np.sqrt(a[2] / n)), **{f"a{k}": float(100 * a[3 + j] / n) for j, k in enumerate((10, 20, 50, 100))}, yan=ort(s, np.r_[-3:3:12001j]), dagilim=[round(float(x), 2) for x in 100 * np.interp(ESIK, KN, np.r_[0, np.cumsum(a[7:])]) / n])


def parca(y):
    z = np.load(y); L = z["L"]; g, e, r = L[:, 3], L[:, 4], L[:, 1].astype(np.int16) % 4; Q = {"pg": biriktir(e), "dogrusal": biriktir(L[:, 5]), "yakin": biriktir(L[:, 6]), "ortadaki": biriktir(e[r == 2]), "bitisik": biriktir(e[r != 2])}
    dz = re.findall(r"tam64u?_(\d\d)_", y)[0]; R, C = L[:, 1].astype(int), L[:, 2].astype(int); KAM = []; k_ = ko.kalibrasyon(dz)
    for a in range(0, len(g), 4_000_000):                                            # gerçek nokta kameranın görüntüsüne düşüyor mu (önceki sürümün doldurduğu bölge)
        i = slice(a, a + 4_000_000); o, v = mo.ORG[R[i], C[i]], mo.DIR[R[i], C[i]]; q = np.einsum("ni,ni->n", o, v); KAM.append(kamerada(o + v * (-q + np.sqrt(np.maximum(q ** 2 - np.einsum("ni,ni->n", o, o) + g[i].astype(float) ** 2, 0)))[:, None], k_))
    m = np.concatenate(KAM); Q["kamera"], Q["kamera_dogrusal"] = biriktir(e[m]), biriktir(L[m, 5])
    for a, b in UZK: m = (g > a) & (g <= b); Q[f"pg {a}-{b}"], Q[f"dogrusal {a}-{b}"], Q[f"yakin {a}-{b}"] = biriktir(e[m]), biriktir(L[m, 5]), biriktir(L[m, 6])
    f = L[:, 0].astype(int); k = np.flatnonzero(np.r_[True, np.diff(f) != 0, True]); return Q, np.histogram(np.abs(e) / g, BN)[0], [float(np.median(np.abs(e[a:b]))) for a, b in zip(k[:-1], k[1:])], [z[f"U{j}"] for j in range(3)] if "U0" in z.files else None, json.loads(str(z["say"]))


if __name__ == "__main__":
    UZ = "u" if "--uzaklik" in sys.argv else ""; dl = [a for a in sys.argv[1:] if len(a) == 2 and a.isdigit()] or ["05", "07", "09"]; S = {}
    for d in dl:
        P = sorted(glob.glob(f"{V}/veri/hoca/tam64{UZ}_{d}_*.npz"), key=lambda y: int(re.findall(r"_(\d+)\.npz", y)[0]))
        with Pool(8) as p: R = p.map(parca, P, chunksize=1)
        B = {k: bitir((sum(r[0][k][0] for r in R), sum(r[0][k][1] for r in R))) for k in R[0][0]}; say = {k: (max if k == "zaman_fark" else sum)(r[4][k] for r in R) for k in R[0][4]}
        o = dict(say=say, dolan=100 * say["dolan"] / say["gizli"], karsiliksiz=100 * say["karsiliksiz"] / say["pg48"], pg=B["pg"], dogrusal=B["dogrusal"], yakin=B["yakin"], bagil=100 * ort(sum(r[1] for r in R), BN), satir=dict(ortadaki=B["ortadaki"], bitisik=B["bitisik"]), kamera=B["kamera"], kamera_dogrusal=B["kamera_dogrusal"])
        o["uzaklik"] = {f"{a}-{b}": dict(pay=100 * B[f"pg {a}-{b}"]["n"] / B["pg"]["n"], pg=B[f"pg {a}-{b}"], dogrusal=B[f"dogrusal {a}-{b}"], yakin=B[f"yakin {a}-{b}"]) for a, b in UZK}; o["kare_ortanca"] = [float(x) for x in np.percentile(sum((r[2] for r in R), []), [0, 5, 50, 95, 100])]
        for j, k in enumerate(("pg_gercege", "gercek_uretilene", "gercek_16ya")): u = np.concatenate([r[3][j] for r in R if r[3]]); o[k] = dict(ortanca=float(np.median(u)), a20=float(100 * (u <= .2).mean()), a50=float(100 * (u <= .5).mean()))
        a, b = o["pg_gercege"]["a20"], o["gercek_uretilene"]["a20"]; o["F20"] = 2 * a * b / (a + b); S[d] = o
        w = lambda x: f"ortanca {100 * x['ortanca']:.1f} cm, ort {100 * x['ort']:.1f}, RMSE {x['rmse']:.2f} m, ≤10 %{x['a10']:.1f} ≤20 %{x['a20']:.1f} ≤50 %{x['a50']:.1f} ≤1m %{x['a100']:.1f}, yan {100 * x['yan']:.1f}"
        print(f"\nKITTI {d}: {say['kare']} kare, {len(P)} parça, karşılaştırılan {B['pg']['n'] / 1e6:.1f} M | dolan %{o['dolan']:.1f}, karşılıksız %{o['karsiliksiz']:.1f} | bağıl %{o['bagil']:.2f} | kare ortancası en az/5/50/95/en çok: {[round(100 * x, 1) for x in o['kare_ortanca']]}"); [print(f"  {k:10s}", w(o[k])) for k in ("pg", "dogrusal", "yakin", "kamera", "kamera_dogrusal")]
        [print(f"  {k:8s} m pay %{v['pay']:.0f}  PG", w(v["pg"])) for k, v in o["uzaklik"].items()]; [print(f"  {k}", w(v)) for k, v in o["satir"].items()]; print("  3B:", {k: {a: round(b, 3) for a, b in o[k].items()} for k in ("pg_gercege", "gercek_uretilene", "gercek_16ya")}, "F20", round(o["F20"], 1), "zaman farkı", say["zaman_fark"], flush=True)
    y = f"{V}/docs/hoca/tam64/olcum{'_uzaklik' if UZ else ''}.json"; E = json.load(open(y)) if os.path.exists(y) else {}; E.update(S); json.dump(E, open(y, "w"), indent=1, ensure_ascii=False)
