#!/usr/bin/env python3
"""KITTI zengin deneyi özeti (ana makinede): zozet.py [--md çıktı.md] [--json çıktı.json]
Satırlar (algoritma; gerçek 64, gerçek 32, gerçek 16 = K3 koşuları; pg64; z16x10), sütunlar diziler.
Ana tablo hücresi: yatay APE ortalama [en az, en çok] / t_err ortalaması, ıraksayan sayısı (koşu sayısı). Ölçüsü olan her koşu
(ıraksayan dahil) ortalamaya girer; başarısız ve ıraksayan koşular ayrıca sayılır. Ek tablolar: 3B APE, r_err, yol oranı.
Testler yalnız aynı algoritmanın içinde: her kol, K3'teki gerçek 64 / 32 / 16 kanal koşularına karşı eşsiz kesin
permütasyon testi (iki yönlü, ortalama farkı; bütün ayrışımlar): fark = kol − başvuru, p."""
import argparse
import glob
import itertools
import json
import os

import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
K3 = f"{KOK}/results/lvio/kitti_kanal/runs"
ZR = f"{KOK}/results/lvio/kitti_zengin/runs"
ALG = {"lvisam": "LVI-SAM", "fastlivo2": "FAST-LIVO2"}
SATIR = [("64", "gerçek 64"), ("32", "gerçek 32"), ("16", "gerçek 16"), ("pg64", "pg64"), ("z16x10", "16 + 10 tarama")]
DIZI = ["05", "07", "09"]
EK = [("ape_3b", "3B APE (m)", "{:.2f}"), ("kitti_r_derece_m", "r_err (°/m)", "{:.4f}"), ("yol_orani", "yol oranı", "{:.3f}")]
TEST = [("ape_yatay", "yatay APE (m)", "{:+.2f}"), ("kitti_t_yuzde", "t_err (%)", "{:+.2f}"), ("kitti_r_derece_m", "r_err (°/m)", "{:+.4f}")]


def yukle():
    O = {}
    for f in glob.glob(f"{K3}/kk_*/olcu.json"):
        o = json.load(open(f))
        if "maske" in o or str(o["kanal"]) not in ("64", "32", "16"):
            continue
        O.setdefault((o["alg"], str(o["kanal"]), o["dizi"]), {})[o["ad"]] = o
    for f in glob.glob(f"{ZR}/kz_*/kol.txt"):
        rd = os.path.dirname(f)
        ad = os.path.basename(rd)
        alg, _, dz, _, kol = open(f).read().split()[:5]
        o = json.load(open(f"{rd}/olcu.json")) if os.path.exists(f"{rd}/olcu.json") else dict(ad=ad, basarisiz=True, iraksadi=False)
        O.setdefault((alg, kol, dz), {})[ad] = o
    return O


_KOMB = {}


def eslesmemis_p(x, y):
    """İki yönlü kesin permütasyon p, |ortalama farkı|; bütün C(n+m, n) ayrışımlar."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    z = np.r_[x, y]
    n, N = len(x), len(z)
    if n == 0 or len(y) == 0:
        return float("nan")
    gozlem = abs(x.mean() - y.mean())
    if (n, N) not in _KOMB:
        _KOMB[(n, N)] = np.array(list(itertools.combinations(range(N), n)), np.int16)
    sx = z[_KOMB[(n, N)]].sum(axis=1)
    d = np.abs(sx / n - (z.sum() - sx) / (N - n))
    return float(np.mean(d >= gozlem - 1e-12))


def degerler(R, m):
    return [o[m] for o in R.values() if o.get(m) is not None]


def hucre_ana(R):
    if not R:
        return "–"
    a, t = degerler(R, "ape_yatay"), degerler(R, "kitti_t_yuzde")
    ir = sum(bool(o.get("iraksadi")) for o in R.values())
    bs = sum(bool(o.get("basarisiz")) for o in R.values())
    s = "–" if not a else f"{np.mean(a):.2f} [{min(a):.2f}, {max(a):.2f}]"
    s += " / " + ("–" if not t else f"{np.mean(t):.2f}")
    s += f", ıraksayan {ir} ({len(R)})"
    if bs:
        s += f", başarısız {bs}"
    return s


def hucre(R, m, fmt):
    v = degerler(R, m)
    return "–" if not v else f"{fmt.format(np.mean(v))} [{fmt.format(min(v))}, {fmt.format(max(v))}]"


def dogrulama_md():
    """bag/<D>/dogrulama.npz ve kayit.json -> pg64 derinlik doğrulaması ve z16x10 sayıları (dizi başına ve toplam)."""
    BAG = f"{KOK}/results/lvio/kitti_zengin/bag"
    V, KY, kenar, kutular = {}, {}, None, None
    for d in DIZI:
        if not os.path.exists(f"{BAG}/{d}/dogrulama.npz"):
            continue
        z = np.load(f"{BAG}/{d}/dogrulama.npz")
        V[d], kenar, kutular = z["deger"], z["kenar"], list(z["kutu"])
        KY[d] = json.load(open(f"{BAG}/{d}/kayit.json"))
    if not V:
        return []
    V["toplam"] = sum(V[d] for d in DIZI if d in V)
    L = ["## pg64 derinlik doğrulaması: sanal nokta uzaklığı s, aynı ışındaki gerçek 64 kanal uzaklığı g, e = s − g", "",
         "| dizi | g kutusu (m) | nokta | ortanca |e|/g | ortalama |e| (m) | işaretli sapma (m) | |e| > 1 m payı |",
         "|---|---|---|---|---|---|---|"]
    for d, v in V.items():
        for b, ad in enumerate(kutular):
            x = v[b]
            n = x[0]
            if n == 0:
                continue
            c = np.cumsum(x[5:])
            med = kenar[min(int(np.searchsorted(c, n / 2)), len(kenar) - 1)]
            L.append(f"| {d} | {ad} | {int(n)} | {100 * med:.2f} % | {x[1] / n:.2f} | {x[2] / n:+.2f} | {100 * x[3] / n:.1f} % |")
    L += ["", "## Kamera alanındaki gizlenen halka noktaları ve bulut boyutları", "",
          "| dizi | kare | gizlenen halkaların görüntüye düşen noktası | doldurulan | doldurma oranı | PG derinliği yok | "
          "pg64 nokta medyanı (sanal) | z16x10 nokta medyanı | görünürlükle atılan | en yeni taramadan atılan |",
          "|---|---|---|---|---|---|---|---|---|---|"]
    for d, k in KY.items():
        p, a = k["pg64"], k["z16x10"]
        L.append(f"| {d} | {k['kare']} | {p['gizli_kamera_toplam']} | {p['dolu_toplam']} | {100 * p['doldurma_orani']:.1f} % | "
                 f"{100 * p['pg_yok_orani']:.1f} % | {p['nokta_medyan']} ({p['sanal_medyan']}) | {a['nokta_medyan']} | "
                 f"{100 * a['gor_atilan_orani']:.1f} % | {a['yeni_tarama_atilan_toplam']} |")
    return L + [""]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--md")
    ap.add_argument("--json")
    a = ap.parse_args()
    O = yukle()
    L = ["## Tek tablo: yatay APE ortalama [en az, en çok] (m) / t_err ortalaması (%), ıraksayan (koşu sayısı)", "",
         "| algoritma | girdi | " + " | ".join(DIZI) + " |", "|---|---|" + "---|" * len(DIZI)]
    for alg, an in ALG.items():
        for k, kn in SATIR:
            L.append(f"| {an} | {kn} | " + " | ".join(hucre_ana(O.get((alg, k, d), {})) for d in DIZI) + " |")
    for m, mn, fmt in EK:
        L += ["", f"## {mn}: ortalama [en az, en çok]", "", "| algoritma | girdi | " + " | ".join(DIZI) + " |",
              "|---|---|" + "---|" * len(DIZI)]
        for alg, an in ALG.items():
            for k, kn in SATIR:
                L.append(f"| {an} | {kn} | " + " | ".join(hucre(O.get((alg, k, d), {}), m, fmt) for d in DIZI) + " |")
    J = {"test": []}
    for m, mn, fmt in TEST:
        L += ["", f"## Eşsiz kesin permütasyon testi, {mn}: fark (kol − başvuru), p (n kol / n başvuru)", "",
              "| algoritma | kol | başvuru | " + " | ".join(DIZI) + " |", "|---|---|---|" + "---|" * len(DIZI)]
        for alg, an in ALG.items():
            for k, kn in SATIR[3:]:
                for b, bn in SATIR[:3]:
                    h = []
                    for d in DIZI:
                        x, y = degerler(O.get((alg, k, d), {}), m), degerler(O.get((alg, b, d), {}), m)
                        if not x or not y:
                            h.append("–")
                            continue
                        p = eslesmemis_p(x, y)
                        f = float(np.mean(x) - np.mean(y))
                        J["test"].append(dict(alg=alg, kol=k, basvuru=b, dizi=d, olcu=m, fark=f, p=p, n_kol=len(x), n_basvuru=len(y)))
                        h.append(f"{fmt.format(f)}, p {p:.3f} ({len(x)}/{len(y)})")
                    L.append(f"| {an} | {kn} | {bn} | " + " | ".join(h) + " |")
    # koşu başına
    L += ["", "## Koşu başına (pg64, 16 + 10 tarama)", "",
          "| koşu | yatay APE (m) | 3B APE (m) | t_err (%) | r_err (°/m) | yol oranı | kapsam | başarısız | ıraksadı |",
          "|---|---|---|---|---|---|---|---|---|"]
    g = lambda o, k, f: "–" if o.get(k) is None else f.format(o[k])  # noqa: E731
    for (alg, k, d), R in sorted(O.items()):
        if k not in ("pg64", "z16x10"):
            continue
        for ad in sorted(R, key=lambda s: int(s.rsplit("_", 1)[1])):
            o = R[ad]
            L.append(f"| {ad} | {g(o, 'ape_yatay', '{:.2f}')} | {g(o, 'ape_3b', '{:.2f}')} | {g(o, 'kitti_t_yuzde', '{:.2f}')} | "
                     f"{g(o, 'kitti_r_derece_m', '{:.4f}')} | {g(o, 'yol_orani', '{:.3f}')} | {g(o, 'kapsam', '{:.3f}')} | "
                     f"{o.get('basarisiz')} | {o.get('iraksadi')} |")
    md = "\n".join(dogrulama_md() + L) + "\n"
    print(md)
    if a.md:
        open(a.md, "w").write(md)
    if a.json:
        J["kosular"] = {"|".join(k): {ad: {m: o.get(m) for m in ("ape_yatay", "ape_3b", "kitti_t_yuzde", "kitti_r_derece_m",
                                                                     "yol_orani", "basarisiz", "iraksadi")} for ad, o in R.items()}
                        for k, R in O.items()}
        json.dump(J, open(a.json, "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
