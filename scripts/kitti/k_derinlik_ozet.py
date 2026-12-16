#!/usr/bin/env python3
"""KITTI derinlik değerlendirmesinin özeti (adım 4): k_derinlik.py'nin <dizi>.npz'lerinden, diziler birleşik ve ayrı ayrı.
Ölçüler (saklı halka kaynaklarında): kapsam (kolun geçerli olduğu kaynak payı), |e|/g ortancası (log ızgara histogramından,
bölme genişliği ~%2.3), ortalama |e| (m), işaretli sapma (m, kol − kaynak). %95 güven aralıkları: kare bloklarının
(--blok kare, varsayılan 20 = 2 s) yeniden örneklemesiyle bootstrap (2000 tekrar; diziler kendi içinde örneklenir).
Kullanım: k_derinlik_ozet.py [--diziler 05,07,09] [--json …] [--md …]"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import k_ortak as ko  # noqa: E402

KOL_SIRA = ["stereo", "seyrek_16_1", "seyrek_32_1", "seyrek_64_1", "seyrek_16_2", "seyrek_16_5", "seyrek_16_10",
            "seyrek_16_10_gt", "pg_16_1", "pg_32_1", "pg_64_1", "pg_16_2", "pg_16_5", "pg_16_10", "pg_16_10_gt"]
AD = {"stereo": "Stereo (SGBM)", "seyrek_16_1": "Sparse 16, 1 scan", "seyrek_32_1": "Sparse 32, 1 scan",
      "seyrek_64_1": "Sparse 64 (56), 1 scan", "seyrek_16_2": "Sparse 16 + 2 scans", "seyrek_16_5": "Sparse 16 + 5 scans",
      "seyrek_16_10": "Sparse 16 + 10 scans", "seyrek_16_10_gt": "Sparse 16 + 10 scans (GT poses, reference)",
      "pg_16_1": "Fused 16, 1 scan", "pg_32_1": "Fused 32, 1 scan", "pg_64_1": "Fused 64 (56), 1 scan",
      "pg_16_2": "Fused 16 + 2 scans", "pg_16_5": "Fused 16 + 5 scans", "pg_16_10": "Fused 16 + 10 scans",
      "pg_16_10_gt": "Fused 16 + 10 scans (GT poses, reference)"}
UZ = ["0", "0-1", "1-2", "2-3", "3-5", "5-10", "10-20", ">20"]


def olcu(v, kenar):
    """v: (NV,) toplamlar -> kapsam, medyan |e|/g, ort |e|, sapma."""
    n = v[0]
    if n <= 0:
        return dict(kapsam=0.0 if v[4] > 0 else np.nan, medyan=np.nan, ort=np.nan, sapma=np.nan, n=0)
    h = v[5:]
    c = np.cumsum(h)
    i = int(np.searchsorted(c, c[-1] / 2))
    med = float(np.sqrt(kenar[max(i - 1, 0)] * kenar[min(i, len(kenar) - 1)]))
    return dict(kapsam=float(n / v[4]) if v[4] > 0 else np.nan, medyan=med, ort=float(v[1] / n), sapma=float(v[2] / n), n=int(n))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--diziler", default="05,07,09")
    ap.add_argument("--tekrar", type=int, default=2000)
    ap.add_argument("--json", default=f"{ko.CIKTI}/derinlik/ozet.json")
    ap.add_argument("--md", default=f"{ko.CIKTI}/derinlik/ozet.md")
    a = ap.parse_args()
    rng = np.random.default_rng(1)
    veri = {}
    kenar = None
    bilgi = {}
    for d in a.diziler.split(","):
        z = np.load(f"{ko.CIKTI}/derinlik/{d}.npz")
        kenar = z["kenar"]
        bilgi[d] = json.loads(str(z["bilgi"]))
        for k, v in zip(z["anahtar"], z["deger"]):
            veri.setdefault(str(k), {})[d] = v.astype(np.float64)       # (n_blok, NV)
    diziler = a.diziler.split(",")

    def hesap(anahtar, dz):
        bloklar = [veri[anahtar][d] for d in dz if d in veri.get(anahtar, {})]
        if not bloklar:
            return None
        nokta = olcu(sum(b.sum(axis=0) for b in bloklar), kenar)
        boot = {m: [] for m in ("kapsam", "medyan", "ort", "sapma")}
        for _ in range(a.tekrar):
            v = sum(b[rng.integers(0, len(b), len(b))].sum(axis=0) for b in bloklar)
            o = olcu(v, kenar)
            for m in boot:
                boot[m].append(o[m])
        for m, x in boot.items():
            x = np.array(x, float)
            x = x[np.isfinite(x)]
            nokta[m + "_ga"] = [float(np.percentile(x, 2.5)), float(np.percentile(x, 97.5))] if len(x) else [np.nan, np.nan]
        return nokta

    sonuc = {}
    satir = ["# KITTI derinlik değerlendirmesi (saklı halkalar, r % 8 == 7)", ""]
    for b in bilgi.values():
        satir.append(f"- dizi {b['dizi']}: {b['kare']} kare; kaynak noktası {b['istatistik']['kaynak']} "
                     f"(örtülü diye çıkan {b['istatistik']['kaynak_ortulu']}); görünürlük ile atılan pay " +
                     ", ".join(f"{k} %{100 * v[0] / max(v[1], 1):.2f}" for k, v in b["istatistik"]["gor_atilan"].items()) +
                     "; en yeni taramadan atılan " + ", ".join(f"{k} {v[0]}" for k, v in b["istatistik"]["gor_yeni_atilan"].items()))
        satir.append("  ORB geçerli nokta (kare ortancası): " + ", ".join(f"{k} {v:.0f}" for k, v in b["orb_gecerli_ortanca"].items()))
    satir.append("")
    for grup, dz in [("birleşik", diziler)] + [(d, [d]) for d in diziler]:
        sonuc[grup] = {}
        for kume in ("tum", "uzak", "orb"):
            satir += [f"## {grup}: küme {kume}", "",
                      "| kol | kapsam | |e|/g ortancası (%) | ortalama |e| (m) | sapma (m) | n |", "|---|---|---|---|---|---|"]
            for kol in KOL_SIRA:
                an = f"{kol}|{kume}"
                if kol == "stereo" and kume == "uzak":
                    continue
                o = hesap(an, dz)
                if o is None:
                    continue
                sonuc[grup][an] = o

                def ga(m, f=1.0, fmt="{:.2f}"):
                    lo, hi = o[m + "_ga"]
                    return f"{fmt.format(o[m] * f)} [{fmt.format(lo * f)}, {fmt.format(hi * f)}]"
                satir.append(f"| {AD[kol]} | {ga('kapsam', 1, '{:.3f}')} | {ga('medyan', 100)} | {ga('ort')} | {ga('sapma', 1, '{:+.3f}')} | {o['n']} |")
            satir.append("")
        # stereo, her girdi kümesinin "uzak" kümesinde
        satir += [f"## {grup}: Stereo, her girdinin uzak kümesinde (girdi LiDAR'ına > 2 px)", "",
                  "| girdi | kapsam | |e|/g ortancası (%) | ortalama |e| (m) | sapma (m) | n |", "|---|---|---|---|---|---|"]
        for an in sorted(k for k in veri if k.startswith("stereo|uzak_")):
            o = hesap(an, dz)
            if o is None:
                continue
            sonuc[grup][an] = o
            satir.append(f"| {an.split('uzak_')[1]} | {o['kapsam']:.3f} | {100 * o['medyan']:.2f} | {o['ort']:.2f} | {o['sapma']:+.3f} | {o['n']} |")
        satir.append("")
        # uzaklık kutuları
        satir += [f"## {grup}: en yakın girdi LiDAR pikseline uzaklığa göre (stereo-geçerli ortak kaynaklar; ortalama |e| m, |e|/g ortancası %)", "",
                  "| kol | " + " | ".join(UZ) + " |", "|---|" + "---|" * len(UZ)]
        for kol in [k for k in KOL_SIRA if k.startswith("pg")]:
            for ad_, onek in ((AD[kol], kol), ("  Stereo, aynı pikseller", "stereo@" + kol)):
                h = []
                for u in UZ:
                    o = hesap(f"{onek}|uzaklik_{u}", dz) if f"{onek}|uzaklik_{u}" in veri else None
                    if o is not None:
                        sonuc[grup][f"{onek}|uzaklik_{u}"] = o
                    h.append("—" if o is None or not o["n"] else f"{o['ort']:.2f} / {100 * o['medyan']:.1f}")
                satir.append(f"| {ad_} | " + " | ".join(h) + " |")
        satir.append("")
    json.dump(dict(sonuc=sonuc, bilgi=bilgi), open(a.json, "w"), indent=1, default=float)
    open(a.md, "w").write("\n".join(satir) + "\n")
    print("\n".join(satir))


if __name__ == "__main__":
    main()
