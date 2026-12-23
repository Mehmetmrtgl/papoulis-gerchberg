#!/usr/bin/env python3
"""LVIO serisinin özeti (ana makinede): ozet.py <önek> [--md çıktı.md] [--json çıktı.json]
Kol başına (dizi, algoritma, kol): koşu sayısı, başarısız / ıraksayan, yatay APE, 3B APE, yol oranı, RPE (10 m: öteleme %,
yön °/10 m), CPU ms/tarama, LVI-SAM çıktı gecikmesi. Ortalama ve [en az, en çok]; başarısız koşular ölçülerin dışında.
Testler (yatay APE): kolun A0'a göre farkı (aynı algoritma, aynı dizi) ve makalenin yöntemine (Fused 10 scans + RTAB-Map,
son<D>_k, pg_ideal_ti10) göre farkı. Koşular ayrı oynatmalar: eşleme koşu sırasıyla (k ↔ k) yapılır; işaret testi ve
kesin eşli permütasyon p'si (scripts/faz2_ozet.py) bu eşlemeyle verilir; eşlemeden bağımsız iki örneklem kesin permütasyon
p'si (scripts/final_ozet.py iki_orneklem_p) de verilir."""
import argparse
import glob
import json
import os
import sys

import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(KOK, "scripts"))
import cozunurluk_ozet as co  # noqa: E402
from faz2_ozet import isaret_p, permutasyon_p  # noqa: E402
from final_ozet import iki_orneklem_p  # noqa: E402

ANA = "/home/mehmet/papoulis-gerchberg-version-claude/results"
ALG = {"lvisam": "LVI-SAM", "fastlivo2": "FAST-LIVO2"}
KOL_AD = {"A0": "A0 ham tarama", "A1": "A1 10 tarama birikimi", "A2": "A2 hibrit (ön birleşik, arka ham)",
          "A3": "A3 hibrit (ön birleşik, arka birikim)", "V1": "V1 görsel derinlik stereo", "V2": "V2 görsel derinlik birleşik"}


def yontem(dz):
    """Makalenin final koşuları: son<D>_k, kol pg_ideal_ti10 (yatay APE ham, yol oranı, RPE)."""
    out = {}
    for k in range(1, 11):
        kl = f"{ANA}/son{dz}_{k}"
        if not os.path.isdir(kl):
            continue
        m = co.kosu(kl, ["pg_ideal_ti10"]).get("pg_ideal_ti10")
        if m and m.get("ape_ham") is not None:
            out[k] = dict(ape_yatay=m["ape_ham"], yol_orani=m.get("yol"), rpe=m.get("rpe"))
    return out


def oz(v, f="{:.2f}"):
    v = [x for x in v if x is not None]
    if not v:
        return "–"
    return f"{f.format(np.mean(v))} [{f.format(min(v))}, {f.format(max(v))}]"


def test(a, b):
    """a, b: {k: değer}. Ortak k'lerde fark a − b."""
    ort = sorted(set(a) & set(b))
    fark = [a[k] - b[k] for k in ort]
    r = dict(n=len(ort), ort_fark=float(np.mean(fark)) if fark else None,
             isaret_p=isaret_p(fark) if fark else None, eşli_perm_p=permutasyon_p(fark) if fark else None,
             a_iyi=int(sum(f < 0 for f in fark)))
    if len(a) >= 2 and len(b) >= 2 and len(a) + len(b) <= 24:
        r["iki_orneklem_p"] = iki_orneklem_p(list(a.values()), list(b.values()))
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("onek")
    ap.add_argument("--md", default=None)
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    O = [json.load(open(f)) for f in sorted(glob.glob(f"{KOK}/results/lvio/deg/{a.onek}_*/olcu.json"))]
    grup = {}
    for o in O:
        son = o["ad"].rsplit("_", 1)[1]
        if not son.isdigit():
            continue
        k = int(son)
        grup.setdefault((o["dizi"], o["alg"], o["kol"]), {})[k] = o
    satir, J = [], {"gruplar": {}, "testler": {}}
    for dz in sorted({g[0] for g in grup}, reverse=True):
        Y = yontem(dz)
        satir += [f"\n## Dizi {dz}\n",
                  f"Makalenin yöntemi (Fused 10 scans + RTAB-Map, {len(Y)} koşu): yatay APE {oz([y['ape_yatay'] for y in Y.values()])} m, "
                  f"yol oranı {oz([y['yol_orani'] for y in Y.values()], '{:.3f}')}\n",
                  "| algoritma | kol | koşu | başarısız | ıraksayan | yatay APE (m) | 3B APE (m) | yol oranı | RPE öteleme (%) | RPE yön (°/10 m) | CPU (ms/tarama) | gecikme medyanı (ms) |",
                  "|---|---|---|---|---|---|---|---|---|---|---|---|"]
        for alg in ("lvisam", "fastlivo2"):
            for kol in KOL_AD:
                R = grup.get((dz, alg, kol))
                if not R:
                    continue
                iyi = {k: o for k, o in R.items() if not o["basarisiz"]}
                g = lambda f: [f(o) for o in iyi.values()]  # noqa: E731
                satir.append(
                    f"| {ALG[alg]} | {KOL_AD[kol]} | {len(R)} | {sum(o['basarisiz'] for o in R.values())} | "
                    f"{sum(o['iraksadi'] for o in iyi.values())} | {oz(g(lambda o: o['ape_yatay']))} | {oz(g(lambda o: o['ape_3b']))} | "
                    f"{oz(g(lambda o: o['yol_orani']), '{:.3f}')} | {oz(g(lambda o: (o['rpe'] or {}).get('ot')))} | "
                    f"{oz(g(lambda o: (o['rpe'] or {}).get('yon')))} | {oz(g(lambda o: o['cpu_ms_tarama']), '{:.0f}')} | "
                    f"{oz(g(lambda o: (o.get('gecikme') or {}).get('gecikme_ms_medyan')), '{:.0f}')} |")
                J["gruplar"][f"{dz}_{alg}_{kol}"] = {str(k): o for k, o in R.items()}
        satir += ["", "Testler (yatay APE, fark = kol − karşılaştırılan; negatif: kol daha iyi):", "",
                  "| algoritma | kol | karşı | eşli koşu | ort. fark (m) | kol iyi | işaret p | eşli perm. p | iki örneklem p |",
                  "|---|---|---|---|---|---|---|---|---|"]
        for alg in ("lvisam", "fastlivo2"):
            A0 = {k: o["ape_yatay"] for k, o in grup.get((dz, alg, "A0"), {}).items() if not o["basarisiz"] and o["ape_yatay"] is not None}
            for kol in KOL_AD:
                R = grup.get((dz, alg, kol))
                if not R:
                    continue
                X = {k: o["ape_yatay"] for k, o in R.items() if not o["basarisiz"] and o["ape_yatay"] is not None}
                for karsi, B in ((("A0", A0),) if kol != "A0" else ()) + (("yöntem", {k: y["ape_yatay"] for k, y in Y.items()}),):
                    t = test(X, B)
                    J["testler"][f"{dz}_{alg}_{kol}_vs_{karsi}"] = t
                    f = lambda v, s="{:.3f}": "–" if v is None else s.format(v)  # noqa: E731
                    satir.append(f"| {ALG[alg]} | {kol} | {karsi} | {t['n']} | {f(t['ort_fark'], '{:+.2f}')} | {t['a_iyi']}/{t['n']} | "
                                 f"{f(t['isaret_p'])} | {f(t['eşli_perm_p'])} | {f(t.get('iki_orneklem_p'))} |")
    metin = "\n".join(satir)
    print(metin)
    if a.md:
        open(a.md, "w").write(f"# LVIO özeti: {a.onek}\n" + metin + "\n")
    if a.json:
        json.dump(J, open(a.json, "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
