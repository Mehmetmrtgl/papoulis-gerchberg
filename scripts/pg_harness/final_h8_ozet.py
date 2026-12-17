#!/usr/bin/env python3
"""Final yöntemin CitrusFarm saklı halka derinlik özeti (final_h8.sh çıktısı). Ana makinede (yalnız numpy).

Kollar (aynı girdi: 10 tarama, tekerlek + IMU EKF, deskew, görünürlük denetimi):
  zed    Stereo (ZED), ham ZED derinliği
  seyrek Sparse LiDAR 10 tarama: girdi LiDAR görüntüsünün kaynak pikselindeki değeri (yalnız LiDAR pikseli, d_lid == 0)
  final  Fused 10 scans (wheel+IMU): maskeli PG M_a25_i5
Kümeler: tum (ana düzen: her 4. halka saklı, duzen 0-3), uzak (girdi LiDAR pikseline > 2 px), orb (görüntünün ORB
noktasına <= 2 px). Ölçüler: kapsam (kaynak noktalarında geçerli derinlik payı), |e|/z medyanı, ortalama |e|, sapma
(ortalama d - z). %95 aralık: 10 ardışık karelik (10 s) bloklarla bootstrap, 2000 tekrar; medyan bootstrap'te 0.01 %'lik
histogramdan. Saklı LiDAR başvurudur, yer gerçeği değil.
Kullanım: final_h8_ozet.py [kök=results/cf_final_derinlik]
"""
import glob
import json
import os
import sys

import numpy as np

KOK = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../results/cf_final_derinlik")
G = "H10@ti"
KOLLAR = {"zed": "Stereo (ZED)", "seyrek": "Sparse LiDAR (10 scans)", "final": "Fused 10 scans (wheel+IMU)"}
KUMELER = {"tum": "all points", "uzak": "> 2 px from LiDAR", "orb": "ORB keypoints"}
BLOK, TEKRAR = 10, 2000
KENAR = np.arange(0, 200.0001, 0.01)       # |e|/z (%) histogramı


def yukle(d):
    P = [dict(np.load(f)) for f in sorted(glob.glob(os.path.join(KOK, d, "p[0-9].npz")))]
    Z = {k: np.concatenate([p[k] for p in P]) for k in P[0]}
    m = Z["duzen"] <= 3
    return {k: v[m] for k, v in Z.items()}


def degerler(Z):
    nn, dl = Z[f"{G}_nn"], Z[f"{G}_d_lid"]
    return {"zed": Z["zed"], "seyrek": np.where(dl == 0, nn, np.nan), "final": Z[f"{G}_M_a25_i5"]}


def ozet(Z):
    z, kare = Z["z_ref"].astype(np.float64), np.round(Z["t"], 3)      # kare no her parçada 0'dan başlar: zaman kimlik
    D = degerler(Z)
    kume = {"tum": np.ones(len(z), bool), "uzak": Z[f"{G}_d_lid"] > 2.0, "orb": Z["kp_yakin"].astype(bool)}
    ukare, inv = np.unique(kare, return_inverse=True)
    blok = inv // BLOK
    nb = blok.max() + 1
    rng = np.random.default_rng(0)
    secim = rng.integers(0, nb, size=(TEKRAR, nb))
    say = np.stack([np.bincount(s, minlength=nb) for s in secim])            # TEKRAR x nb: blok ağırlıkları
    out = {}
    for kk, km in kume.items():
        for kol, d in D.items():
            n_k = np.bincount(blok[km], minlength=nb).astype(np.float64)
            ok = km & np.isfinite(d) & (d > 0)
            e = (d - z)[ok]
            ae = np.abs(e)
            rel = 100 * ae / z[ok]
            b = blok[ok]
            S = lambda w: np.bincount(b, weights=w, minlength=nb)  # noqa: E731
            n_ok, s_ae, s_e = S(np.ones(len(e))), S(ae), S(e)
            H = np.zeros((nb, len(KENAR)))
            hi = np.clip(np.searchsorted(KENAR, rel, side="right") - 1, 0, len(KENAR) - 1)
            np.add.at(H, (b, hi), 1)

            def stat(w):
                N, No = w @ n_k, w @ n_ok
                med = []
                for i in range(0, len(w), 100):                     # 100 tekrarlık parçalar (bellek)
                    c = np.cumsum(w[i:i + 100] @ H, axis=-1)
                    med.append(KENAR[np.argmax(c >= 0.5 * c[:, -1:], axis=-1)] + 0.005)
                med = np.concatenate(med)
                return dict(kapsam=100 * No / N, medyan=med, ort=(w @ s_ae) / No, sapma=(w @ s_e) / No)
            nokta = dict(kapsam=100 * ok.sum() / km.sum(), medyan=float(np.median(rel)) if len(rel) else np.nan,
                         ort=float(ae.mean()) if len(ae) else np.nan, sapma=float(e.mean()) if len(e) else np.nan)
            bs = stat(say.astype(np.float64))
            out[f"{kol}|{kk}"] = {m: [float(nokta[m]), float(np.nanpercentile(bs[m], 2.5)), float(np.nanpercentile(bs[m], 97.5))]
                                  for m in nokta} | {"n": int(ok.sum()), "n_kume": int(km.sum())}
    return out, len(ukare)


def main():
    R, md = {}, ["# CitrusFarm saklı halka derinliği: final yöntem, Stereo (ZED), Sparse LiDAR 10 tarama", "",
                 "Saklı LiDAR halkaları (her 4. halka, dört düzen) başvurudur, yer gerçeği değil. [%95 blok bootstrap, 10 s bloklar]", ""]
    for d in ("04", "01"):
        if not glob.glob(os.path.join(KOK, d, "p[0-9].npz")):
            continue
        o, nk = ozet(yukle(d))
        R[d] = dict(kare=nk, sonuc=o)
        md += [f"## {d} ({nk} kare)", "", "| küme | kol | kapsam (%) | |e|/z medyanı (%) | ortalama |e| (m) | sapma (m) | n |",
               "|---|---|---|---|---|---|---|"]
        for kk in KUMELER:
            for kol in KOLLAR:
                v = o[f"{kol}|{kk}"]
                f = lambda m, s="{:.2f}": ("—" if not np.isfinite(v[m][0]) else  # noqa: E731
                                           f"{s.format(v[m][0])} [{s.format(v[m][1])}, {s.format(v[m][2])}]")
                md.append(f"| {KUMELER[kk]} | {KOLLAR[kol]} | {f('kapsam', '{:.1f}')} | {f('medyan')} | {f('ort', '{:.3f}')} | "
                          f"{f('sapma', '{:+.3f}')} | {v['n']} |")
        md.append("")
    json.dump(R, open(os.path.join(KOK, "ozet.json"), "w"), indent=1)
    open(os.path.join(KOK, "ozet.md"), "w").write("\n".join(md))
    print("\n".join(md))


if __name__ == "__main__":
    main()
