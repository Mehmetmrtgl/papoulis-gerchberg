#!/usr/bin/env python3
"""tg_pg.py çıktılarını (.npz, bir ya da birçok yörünge) toplayıp Markdown tablolarına döker. Yörüngeler piksel
sayısıyla ağırlıklı toplanır (toplamlar ve histogramlar birleşir; medyan birleşik histogramdan).
Kullanım: tg_ozet.py <npz> ... [--kutu 0-40] [--ayri]
Sütunlar: kapsam (kolun geçerli olduğu küme payı; orb'da kusursuz derinlikle (GT maske) seçilen nokta sayısına oran), medyan göreli hata
(|e|/GT, %), ortalama |e| (m), yanlılık (ortalama e = kol − GT, m), kare başına piksel/nokta."""
import argparse
import os
from collections import defaultdict

import numpy as np

KIP_AD = {"son": "1 tarama", "birikim": "10 tarama", "birikim_gor": "10 tarama + görünürlük", "-": ""}
UZ = ["0", "0-1", "1-2", "2-3", "3-5", "5-10", "10-20", ">20"]


def oku(yollar, ayri):
    t, kenar, bilgi = defaultdict(lambda: 0), None, []
    for y in yollar:
        z = np.load(y)
        kenar = z["kenar"]
        bilgi.append(str(z["bilgi"]))
        ad = os.path.basename(y).replace(".npz", "") if ayri else "hepsi"
        for k, v in zip(z["anahtar"], z["deger"]):
            t[(ad,) + tuple(str(k).split("|"))] = t[(ad,) + tuple(str(k).split("|"))] + v
    return t, kenar, bilgi


def medyan(v, kenar):
    hist = v[4:]
    n = hist.sum()
    if n == 0:
        return np.nan
    c = np.cumsum(hist)
    j = int(np.searchsorted(c, n / 2))
    if j == 0:
        return 0.0
    if j >= len(kenar):
        return float(kenar[-1])
    once = c[j - 1]
    f = (n / 2 - once) / max(hist[j], 1)
    return float(np.exp(np.log(kenar[j - 1]) + f * (np.log(kenar[j]) - np.log(kenar[j - 1]))))


def satir(v, kenar, kapsam_payda, kare):
    n, ma, isr, kn = v[:4]
    if n == 0:
        return None
    return (100 * n / max(kapsam_payda if kapsam_payda is not None else kn, 1), 100 * medyan(v, kenar), ma / n, isr / n,
            n / max(kare, 1))


def tablo(t, kenar, ad, kume, kutu):
    kare = t.get((ad, "orb_ref", "-", "-", "-", "-"), np.zeros(4))[0]
    orb_ref = t.get((ad, "orb_ref", "-", "-", "-", "-"), np.zeros(4))[1]
    print(f"\n#### Küme: {kume} (GT {kutu} m) — {ad}\n")
    print("| Yöntem | Halka | Kip | Kapsam % | Medyan göreli % | Ort. \\|e\\| (m) | Yanlılık (m) | Kare başına |")
    print("|---|---|---|---:|---:|---:|---:|---:|")
    sira = [("sgbm", "-", "-")]
    for kol in ("pg", "pg_ic", "lidar", "en_yakin"):
        for d in ("r16", "r32", "r64", "r128"):
            for kip in ("son", "birikim", "birikim_gor"):
                sira.append((kol, d, kip))
    for kol, d, kip in sira:
        if kume == "lidarsiz" and kol == "sgbm":
            continue
        k = (ad, kol, d, kip, kume, kutu)
        if k not in t:
            continue
        s = satir(t[k], kenar, orb_ref if kume == "orb" else None, kare)
        if s is None:
            continue
        print(f"| {kol} | {d} | {KIP_AD[kip]} | {s[0]:.1f} | {s[1]:.2f} | {s[2]:.3f} | {s[3]:+.3f} | {s[4]:.0f} |")
        if kume == "lidarsiz" and kol in ("pg", "pg_ic", "en_yakin"):
            ks = (ad, "sgbm", d, kip, kume, kutu)
            if ks in t and kol == "pg":
                s2 = satir(t[ks], kenar, None, kare)
                print(f"| sgbm (aynı pikseller) | {d} | {KIP_AD[kip]} | {s2[0]:.1f} | {s2[1]:.2f} | {s2[2]:.3f} | "
                      f"{s2[3]:+.3f} | {s2[4]:.0f} |")


def erim(t, kenar, ad, d, kip):
    print(f"\n#### Erim: {d}, {KIP_AD[kip]} — {ad} (GT ve SGBM'nin geçerli olduğu pikseller; medyan göreli % / ort. |e| m)\n")
    kollar = ["sgbm", "en_yakin", "pg", "pg_ic"]
    print("| LiDAR'a uzaklık (px) | Piksel payı % | " + " | ".join(kollar) + " |")
    print("|---|---:|" + "---:|" * len(kollar))
    toplam = sum(t.get((ad, "sgbm", d, kip, "uzak_" + u, "0-40"), np.zeros(4))[0] for u in UZ)
    for u in UZ:
        hucre = []
        for kol in kollar:
            v = t.get((ad, kol, d, kip, "uzak_" + u, "0-40"))
            if v is None or v[0] == 0:
                hucre.append("–")
            else:
                hucre.append(f"{100 * medyan(v, kenar):.2f} / {v[1] / v[0]:.3f}")
        ns = t.get((ad, "sgbm", d, kip, "uzak_" + u, "0-40"), np.zeros(4))[0]
        print(f"| {u} | {100 * ns / max(toplam, 1):.1f} | " + " | ".join(hucre) + " |")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("npz", nargs="+")
    p.add_argument("--kutu", default="0-40")
    p.add_argument("--ayri", action="store_true")
    p.add_argument("--erim", default="r16:son,r16:birikim,r16:birikim_gor,r32:son,r64:son")
    a = p.parse_args()
    t, kenar, bilgi = oku(a.npz, a.ayri)
    for ad in sorted({k[0] for k in t}):
        kare = t[(ad, "orb_ref", "-", "-", "-", "-")][0]
        print(f"\n### {ad}: {kare:.0f} değerlendirme karesi")
        for k, v in sorted(t.items()):
            if k[0] == ad and k[1] == "gorunurluk":
                print(f"- görünürlük {k[2]}: biriken noktaların %{100 * v[1] / v[0]:.1f}'i tutuldu")
        for k, v in sorted(t.items()):
            if k[0] == ad and k[1] == "lidar_piksel":
                print(f"- LiDAR pikseli/kare {k[2]} {KIP_AD[k[3]]}: {v[1] / v[0]:.0f}")
        for kume in ("tum", "lidarsiz", "orb"):
            tablo(t, kenar, ad, kume, a.kutu)
        for e in a.erim.split(","):
            d, kip = e.split(":")
            erim(t, kenar, ad, d, kip)


if __name__ == "__main__":
    main()
