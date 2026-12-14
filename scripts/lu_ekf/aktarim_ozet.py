#!/usr/bin/env python3
"""LU aktarım denemesinin özeti (faz1.py kayıtlarından; ana makinede). Saklanan halkalar (kaynak saklanan LiDAR, GT değil),
ana düzen (her 4. halka), son PG ayarı (M_a25_i5). Düz ve dönüş bölümleri ayrı; %95 aralıklar 10 karelik bloklarla bootstrap.

Girdi başına:
  - medyan |göreli hata|, ortalama |hata| (m), kapsama;
  - H1s'ye göre eşleştirilmiş ortalama |hata| farkı (aynı noktalar) ve girdinin daha iyi olduğu nokta payı;
  - PG − ZED eşleştirilmiş ortalama |hata| farkı (ZED-geçerli noktalar);
  - görünür (saklanmamış) LiDAR pikseline uzaklık kutularında medyan |göreli hata| (girdinin kendi LiDAR görüntüsüyle);
  - görünür LiDAR'a ≤ 3 px noktalarda işaretli medyan göreli sapma: PG ve halkalar arası doğrusal ara değer;
  - kare başına LiDAR pikseli ve gökyüzüne düşen LiDAR pikseli payı (_kare.npz, --kare_ek).
Kullanım: python3 aktarim_ozet.py '<kayıt glob>' [--json çıktı] [--tekrar 1000]
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(KOK, "scripts", "pg_harness"))
from h8_ozet import Olcu, bolum_turu  # noqa: E402

VA = "M_a25_i5"
KUTU = [(0, 3), (3, 5), (5, 10), (10, 20), (20, 1e9)]


def yukle(desen):
    dos = sorted(f for f in glob.glob(desen) if not f.endswith("_kare.npz"))
    par = [dict(np.load(f)) for f in dos]
    d = {k: np.concatenate([x[k] for x in par]) for k in par[0]}
    K = [dict(np.load(f.replace(".npz", "_kare.npz"))) for f in dos]
    K = {k: np.concatenate([x[k] for x in K]) for k in K[0]}
    return d, K


def eslesik(A, B, z, sec, ki, nk, W, bas):
    s = sec & np.isfinite(A) & np.isfinite(B)
    fa = np.abs(A[s] - z[s]) - np.abs(B[s] - z[s])
    k = ki[s]
    b1 = np.add.reduceat(np.bincount(k, weights=fa, minlength=nk), bas)
    b2 = np.add.reduceat(np.bincount(k, weights=(fa < 0).astype(float), minlength=nk), bas)
    bc = np.add.reduceat(np.bincount(k, minlength=nk).astype(float), bas)
    bo = (W @ b1) / np.maximum(W @ bc, 1)
    lo, hi = np.percentile(bo, [2.5, 97.5])
    return dict(fark=float(b1.sum() / bc.sum()), alt=float(lo), ust=float(hi), iyi_pay=float(b2.sum() / bc.sum()), n=int(bc.sum()))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("desen")
    p.add_argument("--json")
    p.add_argument("--tekrar", type=int, default=1000)
    a = p.parse_args()
    d, K = yukle(a.desen)
    m = d["duzen"] < 4
    d = {k: v[m] for k, v in d.items()}
    tk = np.unique(d["t"])
    ki = np.searchsorted(tk, d["t"]).astype(np.int32)
    nk = len(tk)
    tur_k = bolum_turu(tk)
    tur = tur_k[ki]
    girdiler = sorted({c[:-len("_" + VA)] for c in d if c.endswith("_" + VA)}, key=lambda x: (x != "H1s", x))
    rng = np.random.default_rng(0)
    ol = Olcu(ki, nk, 10, rng, a.tekrar)
    bas = ol.bas
    W = ol.W.astype(float)
    z = d["z_ref"]
    kt = np.searchsorted(tk, K["t"])
    out = dict(kare=nk, duz_kare=int((tur_k == "duz").sum()), donus_kare=int((tur_k == "donus").sum()), girdi={})
    for gi in girdiler:
        P, dl = d[f"{gi}_{VA}"], d[f"{gi}_d_lid"]
        o = {}
        for grup in ("duz", "donus"):
            gm = tur_k == grup
            sec = tur == grup
            S = ol.topla(sec, P, z)
            r = ol.grup(S, gm)
            o[grup] = dict(medyan_goreli=r["medyan_goreli"], mae=r["mae"], kapsama=r["kapsama"], n=r["n"],
                           h1s_fark=eslesik(P, d[f"H1s_{VA}"], z, sec, ki, nk, W, bas) if gi != "H1s" else None,
                           zed_fark=eslesik(P, d["zed"], z, sec & d["zed_gecerli"], ki, nk, W, bas),
                           lidar_uzakligi={}, yakin_sapma={})
            for k0, k1 in KUTU:
                s2 = sec & ((dl > k0) & (dl <= k1) if k0 > 0 else (dl <= k1))
                r2 = ol.grup(ol.topla(s2, P, z), gm)
                o[grup]["lidar_uzakligi"][f"{k0}-{k1:g}"] = dict(medyan_goreli=r2["medyan_goreli"], n=r2["n"],
                                                                pay=float(s2.sum() / max(sec.sum(), 1)))
            s3 = sec & (dl <= 3)
            for ad, X in (("pg", P), ("ara", d[f"{gi}_ara"]), ("zed", d["zed"])):
                r3 = ol.grup(ol.topla(s3, X, z), gm)
                o[grup]["yakin_sapma"][ad] = dict(isaretli_goreli=r3["isaretli_goreli"], n=r3["n"])
            if f"{gi}_lidar_px" in K:
                km = tur_k[kt] == grup
                o[grup]["lidar_px_kare"] = float(np.mean(K[f"{gi}_lidar_px"][km]))
                o[grup]["gok_payi"] = float(np.nanmean(K[f"{gi}_gok_payi"][km]))
        out["girdi"][gi] = o
    # yazdır
    print(f"{nk} kare (düz {out['duz_kare']}, dönüş {out['donus_kare']}); ana düzen; son PG ayarı; [%95]")
    for grup in ("duz", "donus"):
        print(f"\n=== {'DÜZ' if grup == 'duz' else 'DÖNÜŞ'} ===")
        print(f"{'girdi':12s} {'medyan |göreli|':>22s} {'ort. |hata| m':>22s} {'− H1s (m)':>27s} {'iyi pay':>7s} "
              f"{'PG − ZED (m)':>27s} {'≤3px sapma PG / ara':>20s} {'LiDAR px':>8s} {'gök %':>6s}")
        for gi, o in out["girdi"].items():
            x = o[grup]
            f1 = x["h1s_fark"]
            f1s = f"{f1['fark']:+.4f} [{f1['alt']:+.4f}, {f1['ust']:+.4f}]" if f1 else "—"
            ip = f"{100 * f1['iyi_pay']:.1f}" if f1 else "—"
            fz = x["zed_fark"]
            ys = x["yakin_sapma"]
            print(f"{gi:12s} {100 * x['medyan_goreli'][0]:6.2f} [{100 * x['medyan_goreli'][1]:5.2f}, {100 * x['medyan_goreli'][2]:5.2f}]% "
                  f"{x['mae'][0]:7.3f} [{x['mae'][1]:.3f}, {x['mae'][2]:.3f}] {f1s:>27s} {ip:>7s} "
                  f"{fz['fark']:+.4f} [{fz['alt']:+.4f}, {fz['ust']:+.4f}] "
                  f"{100 * ys['pg']['isaretli_goreli'][0]:+5.1f} / {100 * ys['ara']['isaretli_goreli'][0]:+5.1f}% "
                  f"{x.get('lidar_px_kare', float('nan')):8.0f} {100 * x.get('gok_payi', float('nan')):6.2f}")
        print("  LiDAR'a uzaklık kutularında medyan |göreli| % (pay %):")
        for gi, o in out["girdi"].items():
            lu = o[grup]["lidar_uzakligi"]
            print(f"  {gi:12s} " + "  ".join(f"{k}: {100 * v['medyan_goreli'][0]:5.2f} ({100 * v['pay']:4.1f})" for k, v in lu.items()))
    if a.json:
        json.dump(out, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
