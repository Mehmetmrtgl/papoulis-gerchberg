#!/usr/bin/env python3
"""SGBM'nin saklı halkalara karşı pozitif sapması başvurudan mı (kenar / karışık pikseller) geliyor? Düz zemin noktalarında
yeniden ölçüm. Girdi: k_derinlik.py --dok dökümü (karede kaynak pikselleri, kaynak derinliği, stereo ve kol derinlikleri).
Karede: kaynak noktaları cam2'de 3B'ye; aday zemin = kameranın 1.0 m'den fazla altında ve 40 m'den yakın; RANSAC düzlemi
(300 deneme, 5 cm eşik), içindekiler zemin. Kenar dışı: kaynağın 5x5 SGBM komşuluğunda derinlik aralığı < %5 ve kaynağın
aynı halka komşularıyla (yatay ±3 px içindeki kaynaklar) farkı < %5. Kümeler: tüm kaynaklar, zemin dışı, zemin, zemin kenar
dışı; her biri derinlik kutularında. Ölçüler: SGBM ve PG (pg_16_1) için ortalama d − g, ortanca, fark uzayında ortalama
(fB/d − fB/g, px); kuyruk (e > 1 m payı ve sapmaya katkısı, |e| ≤ 1 m kırpılmış sapma); başvurunun düzlem artığı (zemin içindekilerin RMS'i). %95 aralık: kare bootstrap'ı (2000).
Ana makinede. Kullanım: k_sgbm_zemin.py <dok.npz> [--dizi 09] [--json …]"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import k_ortak as ko  # noqa: E402

KUTU = [(0, 10), (10, 20), (20, 40)]


def ransac(P, rng, n=300, esik=0.05):
    if len(P) < 30:
        return None
    en, en_n = None, 0
    for _ in range(n):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        nv = np.cross(b - a, c - a)
        nn = np.linalg.norm(nv)
        if nn < 1e-9:
            continue
        nv /= nn
        if abs(nv[1]) < 0.9:                      # zemin normali kameranın y eksenine yakın
            continue
        r = np.abs((P - a) @ nv)
        k = int((r < esik).sum())
        if k > en_n:
            en, en_n = (nv, a), k
    if en is None:
        return None
    nv, a = en
    ic = np.abs((P - a) @ nv) < esik
    # en küçük kareler ile incelt
    Q = P[ic]
    c = Q.mean(0)
    nv = np.linalg.svd(Q - c)[2][-1]
    r = (P - c) @ nv
    return np.abs(r) < esik, r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dok")
    ap.add_argument("--dizi", default="09")
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    kal = ko.kalibrasyon(a.dizi)
    K = kal["K"]
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    fB = fx * kal["taban"]
    Z = np.load(a.dok)
    kareler = sorted({int(k.split("|")[0]) for k in Z.files})
    rng = np.random.default_rng(0)
    kayit = {}                                     # küme -> liste (kare, g, stereo, pg)
    artik = []
    for i in kareler:
        vu = Z[f"{i}|kaynak"].astype(int)
        g = Z[f"{i}|kaynak_g"].astype(np.float64)
        S = Z[f"{i}|stereo"].astype(np.float64)
        Pg = Z[f"{i}|pg_16_1"].astype(np.float64)
        v, u = vu
        s, pg = S[v, u], Pg[v, u]
        X = np.c_[(u - cx) * g / fx, (v - cy) * g / fy, g]
        aday = (X[:, 1] > 1.0) & (g < 40)
        zemin = np.zeros(len(g), bool)
        r = ransac(X[aday], rng)
        if r is not None:
            ic, res = r
            zemin[np.flatnonzero(aday)[ic]] = True
            artik.append(res[ic])
        # kenar dışı: 5x5 SGBM komşuluk aralığı ve yatay kaynak komşuları
        H, W = S.shape
        Sp = np.pad(np.where(np.isfinite(S) & (S > 0), S, np.nan), 2, constant_values=np.nan)
        win = np.stack([Sp[v + dy, u + dx] for dy in range(5) for dx in range(5)])
        with np.errstate(invalid="ignore", all="ignore"):
            aralik = (np.nanmax(win, 0) - np.nanmin(win, 0)) / g
        sira = np.lexsort((u, v))
        komsu_ok = np.ones(len(g), bool)
        vs, us, gs = v[sira], u[sira], g[sira]
        for d in (-1, 1):
            j = np.clip(np.arange(len(g)) + d, 0, len(g) - 1)
            ayni = (vs[j] == vs) & (np.abs(us[j] - us) <= 3)
            fark = np.abs(gs[j] - gs) / gs
            komsu_ok[sira[ayni & (fark > 0.05)]] = False
        kenar_disi = (aralik < 0.05) & komsu_ok
        kume = {"tum": np.ones(len(g), bool), "zemin_disi": ~zemin, "zemin": zemin, "zemin_kenar_disi": zemin & kenar_disi,
                "kenar_disi": kenar_disi}
        for kk, m in kume.items():
            for lo, hi in [(0, 40)] + KUTU:
                mm = m & (g >= lo) & (g < hi)
                kayit.setdefault(f"{kk}|{lo}-{hi}", []).append((np.full(mm.sum(), i), g[mm], s[mm], pg[mm]))
    out = {}
    kn = np.array(kareler)
    B = rng.integers(0, len(kn), size=(2000, len(kn)))
    for kk, L in kayit.items():
        fr, g, s, pg = (np.concatenate([x[j] for x in L]) for j in range(4))
        fi = np.searchsorted(kn, fr)
        res = {"n_kaynak": int(len(g))}
        for ad, d in (("stereo", s), ("pg_16_1", pg)):
            ok = np.isfinite(d) & (d > 0)
            e = d[ok] - g[ok]
            ed = fB / d[ok] - fB / g[ok]
            f = fi[ok]
            if len(e) < 50:
                res[ad] = None
                continue
            n_k = np.bincount(f, minlength=len(kn)).astype(float)
            s_e = np.bincount(f, weights=e, minlength=len(kn))
            s_ed = np.bincount(f, weights=ed, minlength=len(kn))
            W = np.stack([np.bincount(b, minlength=len(kn)) for b in B[:500]]).astype(float)
            bs_e = (W @ s_e) / (W @ n_k)
            bs_ed = (W @ s_ed) / (W @ n_k)
            res[ad] = dict(n=int(len(e)), kapsam=float(ok.mean()), sapma=float(e.mean()),
                           sapma_ga=[float(np.percentile(bs_e, 2.5)), float(np.percentile(bs_e, 97.5))],
                           ortanca=float(np.median(e)), ort_mutlak=float(np.abs(e).mean()),
                           fark_px=float(ed.mean()), fark_px_ga=[float(np.percentile(bs_ed, 2.5)), float(np.percentile(bs_ed, 97.5))],
                           goreli_sapma=float(np.mean(e / g[ok])), pay_e_ust1=float(np.mean(e > 1.0)), pay_e_alt1=float(np.mean(e < -1.0)),
                           kuyruk_payi=float(e[e > 1.0].sum() / e.sum()) if e.sum() > 0 else None,
                           kirpik_sapma=float(e[np.abs(e) <= 1.0].mean()))
        out[kk] = res
    A = np.concatenate(artik) if artik else np.array([np.nan])
    S = dict(dizi=a.dizi, kare=len(kareler), fB=fB, zemin_duzlem_artik_rms=float(np.sqrt(np.mean(A ** 2))), kumeler=out)
    yol = a.json or os.path.splitext(a.dok)[0] + "_sgbm_zemin.json"
    json.dump(S, open(yol, "w"), indent=1)
    print(f"{a.dizi}: {len(kareler)} kare; zemin düzlemi artığı (başvuru, RMS) {S['zemin_duzlem_artik_rms']:.3f} m -> {yol}")
    print("SGBM kuyruğu (küme: e > 1 m payı, e < −1 m payı, sapmadaki e > 1 m katkısı, |e| ≤ 1 m kırpılmış sapma):")
    for kk in ("tum|0-40", "zemin|0-40", "zemin_kenar_disi|0-40", "zemin_disi|0-40"):
        x = out[kk]["stereo"]
        print(f"  {kk}: {x['pay_e_ust1']:.3f}, {x['pay_e_alt1']:.3f}, {x['kuyruk_payi']}, {x['kirpik_sapma']:+.3f}")
    print("küme | n | SGBM sapma m [GA] | SGBM ortanca | SGBM fark px [GA] | PG sapma m [GA] | PG fark px")
    for kk, r in out.items():
        st, pg = r["stereo"], r["pg_16_1"]
        f = lambda x: "—" if x is None else (f"{x['sapma']:+.3f} [{x['sapma_ga'][0]:+.3f}, {x['sapma_ga'][1]:+.3f}] | {x['ortanca']:+.3f} | "  # noqa: E731
                                              f"{x['fark_px']:+.3f} [{x['fark_px_ga'][0]:+.3f}, {x['fark_px_ga'][1]:+.3f}]")
        print(f"{kk} | {r['n_kaynak']} | {f(st)} | " + ("—" if pg is None else f"{pg['sapma']:+.3f} [{pg['sapma_ga'][0]:+.3f}, {pg['sapma_ga'][1]:+.3f}] | {pg['fark_px']:+.3f}"))


if __name__ == "__main__":
    main()
