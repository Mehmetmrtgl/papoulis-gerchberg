#!/usr/bin/env python3
"""KITTI kanal deneyi özeti (ana makinede): kozet.py [--md çıktı.md] [--json çıktı.json] [--sekil çıktı.png]
Satırlar (algoritma, kanal), sütunlar dizi × ölçü; hücre: ortalama [en az, en çok] (n). Başarısız ve ıraksayan koşular
tablodadır (sayıları ayrı sütunda; ölçüsü olan her koşu ortalamaya girer). Eşli testler yalnız aynı algoritmanın içinde:
her kanal sayısı 64 kanala karşı, aynı dizi ve aynı koşu sırası (k ↔ k): fark, kaç koşuda daha iyi, işaret testi ve kesin
permütasyon p (scripts/faz2_ozet.py). Grafik: kanal sayısına karşı t_err, algoritma başına bir çizgi, dizi başına bir panel."""
import argparse
import glob
import json
import os
import sys

import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(KOK, "scripts"))
from faz2_ozet import isaret_p, permutasyon_p  # noqa: E402

RUNS = f"{KOK}/results/lvio/kitti_kanal/runs"
ALG = {"lvisam": "LVI-SAM", "fastlivo2": "FAST-LIVO2"}
KANAL = [64, 48, 32, 24, 16]
DIZI = ["05", "07", "09"]
OLCU = [("ape_yatay", "yatay APE (m)", "{:.2f}"), ("ape_3b", "3B APE (m)", "{:.2f}"), ("kitti_t_yuzde", "t_err (%)", "{:.2f}"),
        ("kitti_r_derece_m", "r_err (°/m)", "{:.4f}"), ("yol_orani", "yol oranı", "{:.3f}"), ("kayip_bolum", "iz kaybı bölümü", "{:.1f}"),
        ("kayip_pay", "iz kaybı payı", "{:.3f}"), ("cpu_ms_tarama", "CPU (ms/tarama)", "{:.0f}")]
TEST = [("ape_yatay", "yatay APE"), ("kitti_t_yuzde", "t_err"), ("kitti_r_derece_m", "r_err")]


def yukle():
    O = {}
    for f in glob.glob(f"{RUNS}/kk_*/olcu.json"):
        o = json.load(open(f))
        if "maske" in o:                  # kaydırılmış maskeler ayrı tabloda (kek.py)
            continue
        k = int(o["ad"].rsplit("_", 1)[1])
        O.setdefault((o["alg"], o["kanal"], o["dizi"]), {})[k] = o
    return O


def hucre(R, m, fmt):
    v = [o.get(m) for o in R.values() if o.get(m) is not None]
    if not v:
        return "–"
    s = f"{fmt.format(np.mean(v))} [{fmt.format(min(v))}, {fmt.format(max(v))}]"
    return s + (f" (n={len(v)})" if len(v) != len(R) else "")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--md")
    ap.add_argument("--json")
    ap.add_argument("--sekil")
    ap.add_argument("--kisa", action="store_true", help="terminal için: hücrede yatay APE ve t_err ortalaması, koşu / ıraksayan")
    a = ap.parse_args()
    O = yukle()
    if a.kisa:
        print("| algoritma | kanal | " + " | ".join(f"{d}: yatay APE (m) / t_err (%) [koşu, ıraksayan]" for d in DIZI) + " |")
        print("|---|---|" + "---|" * len(DIZI))
        for alg in ALG:
            for c in KANAL:
                if not any((alg, c, d) in O for d in DIZI):
                    continue
                h = []
                for d in DIZI:
                    R = O.get((alg, c, d), {})
                    if not R:
                        h.append("–")
                        continue
                    ap_ = [o["ape_yatay"] for o in R.values() if o.get("ape_yatay") is not None]
                    te = [o["kitti_t_yuzde"] for o in R.values() if o.get("kitti_t_yuzde") is not None]
                    ir = sum(o["iraksadi"] or o["basarisiz"] for o in R.values())
                    h.append(f"{np.mean(ap_):.2f} / {np.mean(te):.2f} [{len(R)}, {ir}]" if ap_ and te else f"– [{len(R)}, {ir}]")
                print(f"| {ALG[alg]} | {c} | " + " | ".join(h) + " |")
    S = ["## Koşu sayıları", "", "| algoritma | kanal | " + " | ".join(f"{d}: koşu / başarısız / ıraksayan" for d in DIZI) + " |",
         "|---|---|" + "---|" * len(DIZI)]
    for alg in ALG:
        for c in KANAL:
            if not any((alg, c, d) in O for d in DIZI):
                continue
            h = []
            for d in DIZI:
                R = O.get((alg, c, d), {})
                h.append(f"{len(R)} / {sum(o['basarisiz'] for o in R.values())} / {sum(o['iraksadi'] for o in R.values())}")
            S.append(f"| {ALG[alg]} | {c} | " + " | ".join(h) + " |")
    for d in DIZI:
        S += ["", f"## Dizi {d}", "", "| algoritma | kanal | " + " | ".join(ad for _, ad, _ in OLCU) + " |",
              "|---|---|" + "---|" * len(OLCU)]
        for alg in ALG:
            for c in KANAL:
                R = O.get((alg, c, d))
                if R:
                    S.append(f"| {ALG[alg]} | {c} | " + " | ".join(hucre(R, m, f) for m, _, f in OLCU) + " |")
    S += ["", "## Eşli testler: kanal − 64 kanal (aynı algoritma, aynı dizi, koşu sırasıyla eşli; negatif: daha az kanal daha iyi)", "",
          "| algoritma | dizi | kanal | ölçü | eşli koşu | ort. fark | az kanal daha iyi | işaret p | kesin perm. p |", "|---|---|---|---|---|---|---|---|---|"]
    J = {"testler": {}}
    for alg in ALG:
        for d in DIZI:
            B = O.get((alg, 64, d), {})
            for c in KANAL[1:]:
                A = O.get((alg, c, d))
                if not A or not B:
                    continue
                for m, ad in TEST:
                    ks = sorted(k for k in set(A) & set(B) if A[k].get(m) is not None and B[k].get(m) is not None)
                    f = [A[k][m] - B[k][m] for k in ks]
                    if not f:
                        continue
                    r = dict(n=len(f), ort_fark=float(np.mean(f)), iyi=int(sum(x < 0 for x in f)), isaret_p=isaret_p(f), perm_p=permutasyon_p(f))
                    J["testler"][f"{alg}_{d}_{c}_{m}"] = r
                    S.append(f"| {ALG[alg]} | {d} | {c} | {ad} | {r['n']} | {r['ort_fark']:+.4f} | {r['iyi']}/{r['n']} | "
                             f"{r['isaret_p']:.3f} | {r['perm_p']:.4f} |")
    metin = "\n".join(S)
    if not a.kisa:
        print(metin)
    if a.md:
        open(a.md, "w").write(metin + "\n")
    if a.json:
        J["kosular"] = {f"{k[0]}_{k[1]}_{k[2]}": {str(i): o for i, o in v.items()} for k, v in O.items()}
        json.dump(J, open(a.json, "w"), indent=1, default=float)
    if a.sekil:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        renk = {"lvisam": "#257de0", "fastlivo2": "#f47230"}
        fig, ax = plt.subplots(1, 3, figsize=(12, 3.8), sharey=False)
        for a_, d in zip(ax, DIZI):
            for alg in ALG:
                xs, ys, lo, hi = [], [], [], []
                for c in KANAL:
                    v = [o["kitti_t_yuzde"] for o in O.get((alg, c, d), {}).values() if o.get("kitti_t_yuzde") is not None]
                    if v:
                        xs.append(c); ys.append(np.mean(v)); lo.append(min(v)); hi.append(max(v))
                if xs:
                    xs, ys, lo, hi = map(np.array, (xs, ys, lo, hi))
                    o_ = np.argsort(xs)
                    a_.plot(xs[o_], ys[o_], "-o", color=renk[alg], lw=2, ms=6, label=ALG[alg])
                    a_.vlines(xs[o_], lo[o_], hi[o_], color=renk[alg], lw=1.2, alpha=0.6)
            a_.set_title(f"Dizi {d}", fontsize=10, color="#191919")
            a_.set_xticks(KANAL)
            a_.set_xlabel("kanal sayısı", fontsize=9, color="#666666")
            a_.grid(axis="y", color="#e6e6e6", lw=0.8)
            a_.tick_params(labelsize=8, colors="#666666")
            for s_ in a_.spines.values():
                s_.set_color("#d0d0d0")
        ax[0].set_ylabel("t_err (%) — ortalama, çubuk: en az–en çok", fontsize=9, color="#666666")
        ax[0].legend(fontsize=8, frameon=False)
        fig.tight_layout()
        fig.savefig(a.sekil, dpi=130)
        print(a.sekil)


if __name__ == "__main__":
    main()
