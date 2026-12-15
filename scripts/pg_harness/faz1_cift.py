#!/usr/bin/env python3
"""Aşama 1 kayıtlarında (faz1.py) seçilen sütun çiftlerinin eşleştirilmiş karşılaştırması: aynı noktalarda ortalama |hata|
farkı (A − B, m) ve A'nın daha iyi olduğu nokta payı; düz ve dönüş bölümleri ayrı; saklanan halkalar, ana düzen (her 4.
halka); %95 aralık 10 karelik bloklarla bootstrap (h8_ozet.Olcu ile aynı yeniden örnekleme). Kaynak saklanan LiDAR (GT değil).
Bölümler h8_ozet.bolum_turu'dan (başka dizide PG_BOLUM_GPS ve PG_BAG_BAS ile).
Kullanım: faz1_cift.py '<kayıt glob>' A:B [A:B ...] [--tekrar 1000] [--json çıktı]
  ör. H1s_M_a25_i5:H1s_nn H1s_M_a25_i5:zed H10s_M_a25_i5:H1s_M_a25_i5
"""
import argparse
import glob
import json

import numpy as np

from h8_ozet import Olcu, bolum_turu


def main():
    p = argparse.ArgumentParser()
    p.add_argument("desen")
    p.add_argument("cift", nargs="+")
    p.add_argument("--tekrar", type=int, default=1000)
    p.add_argument("--blok", type=int, default=10)
    p.add_argument("--json")
    a = p.parse_args()
    dos = sorted(f for f in glob.glob(a.desen) if not f.endswith("_kare.npz"))
    gerek = {"t", "duzen", "z_ref"} | {c for x in a.cift for c in x.split(":")}
    par = [{k: v for k, v in np.load(f).items() if k in gerek} for f in dos]
    d = {k: np.concatenate([x[k] for x in par]) for k in par[0]}
    m = d["duzen"] < 4
    d = {k: v[m] for k, v in d.items()}
    tk = np.unique(d["t"])
    ki = np.searchsorted(tk, d["t"]).astype(np.int32)
    nk = len(tk)
    tur = bolum_turu(tk)
    ol = Olcu(ki, nk, a.blok, np.random.default_rng(0), a.tekrar)
    z = d["z_ref"]
    out = {}
    print(f"{nk} kare (düz {int((tur == 'duz').sum())}, dönüş {int((tur == 'donus').sum())}); ana düzen; A − B ortalama |hata| (m) [%95]")
    for c in a.cift:
        A, B = c.split(":")
        s = np.isfinite(d[A]) & np.isfinite(d[B])
        fa = np.abs(d[A][s] - z[s]) - np.abs(d[B][s] - z[s])
        k = ki[s]
        s1 = np.bincount(k, weights=fa, minlength=nk)
        sb = np.bincount(k, weights=(fa < 0).astype(float), minlength=nk)
        cn = np.bincount(k, minlength=nk).astype(float)
        for g in ("duz", "donus"):
            w = (tur == g).astype(float)
            b1, b2, bc = ol.blok(s1, w), ol.blok(sb, w), ol.blok(cn, w)
            bo = (ol.W @ b1) / np.maximum(ol.W @ bc, 1)
            lo, hi = np.percentile(bo, [2.5, 97.5])
            r = dict(fark=float(b1.sum() / bc.sum()), alt=float(lo), ust=float(hi), iyi_pay=float(b2.sum() / bc.sum()),
                     n=int(bc.sum()))
            out[f"{c}:{g}"] = r
            print(f"  {A:15s} − {B:15s} {g:5s} n = {r['n']:7d}: {r['fark']:+.3f} [{r['alt']:+.3f}, {r['ust']:+.3f}]; "
                  f"A iyi %{100 * r['iyi_pay']:.1f}")
    if a.json:
        json.dump(out, open(a.json, "w"), indent=1, ensure_ascii=False)


if __name__ == "__main__":
    main()
