#!/usr/bin/env python3
"""SGBM'nin saklı halkalara karşı pozitif sapması başvurudan mı (kenar / karışık pikseller) geliyor? Düz zemin noktalarında
yeniden ölçüm. Girdi: k_derinlik.py --dok dökümü (karede kaynak pikselleri, kaynak derinliği, stereo ve kol derinlikleri).
Karede: kaynak noktaları cam2'de 3B'ye; aday zemin = kameranın 1.0 m'den fazla altında ve 40 m'den yakın; RANSAC düzlemi
(300 deneme, 5 cm eşik), içindekiler zemin. Kenar dışı: kaynağın 5x5 SGBM komşuluğunda derinlik aralığı < %5 ve kaynağın
aynı halka komşularıyla (yatay ±3 px içindeki kaynaklar) farkı < %5. Kümeler: tüm kaynaklar, zemin dışı, zemin, zemin kenar
dışı; her biri derinlik kutularında. Ölçüler: SGBM ve PG (pg_16_1) için ortalama d − g, ortanca, fark uzayında ortalama
(fB/d − fB/g, px); kuyruk (e > 1 m payı ve sapmaya katkısı, |e| ≤ 1 m kırpılmış sapma); başvurunun düzlem artığı (zemin içindekilerin RMS'i). %95 aralık: kare bootstrap'ı (2000).
--kollar: dökümdeki kollar (varsayılan stereo,pg_16_1); her kol için kendi ORB kümesi (kolun derinlik maskesiyle ORB 2000,
noktaya <= 2 px; k_derinlik.py gibi) ve onun zemin / zemin kenar dışı / zemin dışı alt kümeleri. Kaba hata: |e| > 1 m ve
|e|/g > %10. Ortanca aralığı 200 kare bootstrap'ı.
Ana makinede. Kullanım: k_sgbm_zemin.py <dok.npz> [--dizi 09] [--kollar …] [--json …]"""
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
    ap.add_argument("--kollar", default="stereo,pg_16_1")   # dökümdeki kollar; her biri için kendi ORB kümesi
    a = ap.parse_args()
    import cv2
    ORB = cv2.ORB_create(2000, 2.0, 3, 19, 0, 2, cv2.ORB_HARRIS_SCORE, 31, 20)   # pg_harness.ORB ile aynı
    kollar = a.kollar.split(",")
    kal = ko.kalibrasyon(a.dizi)
    K = kal["K"]
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    fB = fx * kal["taban"]
    Z = np.load(a.dok)
    kareler = sorted({int(k.split("|")[0]) for k in Z.files})
    rng = np.random.default_rng(0)
    kayit = {}                                     # (küme, kol) -> liste (kare, g, d)
    artik = []
    for i in kareler:
        vu = Z[f"{i}|kaynak"].astype(int)
        g = Z[f"{i}|kaynak_g"].astype(np.float64)
        S = Z[f"{i}|stereo"].astype(np.float64)
        v, u = vu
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
        gri = cv2.cvtColor(np.ascontiguousarray(Z[f"{i}|rgb"]), cv2.COLOR_RGB2GRAY)
        for kol in kollar:
            Dm = Z[f"{i}|{kol}"].astype(np.float64)
            dk = Dm[v, u]
            # kolun ORB kümesi (k_derinlik.py gibi): kolun derinlik maskesiyle ORB 2000, noktaya <= 2 px (5x5)
            maske = (np.isfinite(Dm) & (Dm > 0)).astype(np.uint8) * 255
            kp = ORB.detect(gri, maske)
            if len(kp) > 2000:
                kp = sorted(kp, key=lambda q: -q.response)[:2000]
            yak = np.zeros((H, W), np.uint8)
            for q in kp:
                yak[min(max(int(round(q.pt[1])), 0), H - 1), min(max(int(round(q.pt[0])), 0), W - 1)] = 1
            orb = cv2.dilate(yak, np.ones((5, 5), np.uint8)).astype(bool)[v, u]
            km = dict(kume)
            km.update({"orb": orb, "orb_zemin": orb & zemin, "orb_zemin_kenar_disi": orb & zemin & kenar_disi,
                       "orb_zemin_disi": orb & ~zemin})
            for kk, m in km.items():
                for lo, hi in [(0, 40)] + KUTU:
                    mm = m & (g >= lo) & (g < hi)
                    kayit.setdefault((f"{kk}|{lo}-{hi}", kol), []).append((np.full(mm.sum(), i), g[mm], dk[mm]))
    out = {}
    kn = np.array(kareler)
    B = rng.integers(0, len(kn), size=(500, len(kn)))
    W = np.stack([np.bincount(b, minlength=len(kn)) for b in B]).astype(float)
    for (kk, kol), L in kayit.items():
        fr, g, d = (np.concatenate([x[j] for x in L]) for j in range(3))
        fi = np.searchsorted(kn, fr)
        res = out.setdefault(kk, {"n_kaynak": int(len(g))})
        ok = np.isfinite(d) & (d > 0)
        e = d[ok] - g[ok]
        ed = fB / d[ok] - fB / g[ok]
        f = fi[ok]
        if len(e) < 50:
            res[kol] = None
            continue
        n_k = np.bincount(f, minlength=len(kn)).astype(float)
        s_e = np.bincount(f, weights=e, minlength=len(kn))
        s_ed = np.bincount(f, weights=ed, minlength=len(kn))
        with np.errstate(invalid="ignore", divide="ignore"):
            bs_e = (W @ s_e) / (W @ n_k)
            bs_ed = (W @ s_ed) / (W @ n_k)
        # ortanca için kare bootstrap'ı (200 tekrar)
        sira_f = np.argsort(f)
        sinir = np.searchsorted(f[sira_f], np.arange(len(kn) + 1))
        meds = []
        for b in B[:200]:
            idx = np.concatenate([sira_f[sinir[k]:sinir[k + 1]] for k in b])
            meds.append(np.median(e[idx]) if len(idx) else np.nan)
        res[kol] = dict(n=int(len(e)), kapsam=float(ok.mean()), sapma=float(e.mean()),
                        sapma_ga=[float(np.nanpercentile(bs_e, 2.5)), float(np.nanpercentile(bs_e, 97.5))],
                        ortanca=float(np.median(e)), ortanca_ga=[float(np.nanpercentile(meds, 2.5)), float(np.nanpercentile(meds, 97.5))],
                        ort_mutlak=float(np.abs(e).mean()),
                        fark_px=float(ed.mean()), fark_px_ga=[float(np.nanpercentile(bs_ed, 2.5)), float(np.nanpercentile(bs_ed, 97.5))],
                        goreli_sapma=float(np.mean(e / g[ok])), pay_e_ust1=float(np.mean(e > 1.0)), pay_e_alt1=float(np.mean(e < -1.0)),
                        pay_kaba=float(np.mean(np.abs(e) > 1.0)), pay_kaba_goreli=float(np.mean(np.abs(e) / g[ok] > 0.1)),
                        kuyruk_payi=float(e[e > 1.0].sum() / e.sum()) if e.sum() > 0 else None,
                        kirpik_sapma=float(e[np.abs(e) <= 1.0].mean()))
    A = np.concatenate(artik) if artik else np.array([np.nan])
    S = dict(dizi=a.dizi, kare=len(kareler), fB=fB, kollar=kollar, zemin_duzlem_artik_rms=float(np.sqrt(np.mean(A ** 2))),
             kumeler=out)
    yol = a.json or os.path.splitext(a.dok)[0] + "_sgbm_zemin.json"
    json.dump(S, open(yol, "w"), indent=1)
    print(f"{a.dizi}: {len(kareler)} kare; zemin düzlemi artığı (başvuru, RMS) {S['zemin_duzlem_artik_rms']:.3f} m -> {yol}")
    print("küme | kol | n | sapma m [GA] | ortanca m [GA] | kaba |e| > 1 m payı | |e|/g > %10 payı | kırpılmış sapma")
    for kk in [k for k in out if k.endswith("|0-40")]:
        for kol in kollar:
            x = out[kk].get(kol)
            if x is None:
                continue
            print(f"{kk} | {kol} | {x['n']} | {x['sapma']:+.3f} [{x['sapma_ga'][0]:+.3f}, {x['sapma_ga'][1]:+.3f}] | "
                  f"{x['ortanca']:+.3f} [{x['ortanca_ga'][0]:+.3f}, {x['ortanca_ga'][1]:+.3f}] | {x['pay_kaba']:.3f} | "
                  f"{x['pay_kaba_goreli']:.3f} | {x['kirpik_sapma']:+.3f}")


if __name__ == "__main__":
    main()
