#!/usr/bin/env python3
"""Makalenin final CitrusFarm koşularının özeti (gece serisi, scripts/son_gece.sh): son{04,01}_1..10, kollar zed (Stereo),
seyrek_ti1 (seyrek LiDAR 1 tarama), seyrek_ti10 (seyrek LiDAR 10 tarama), pg_ideal_ti10 (final yöntem). Ana makinede.
Kol-koşu ölçüleri cozunurluk_ozet.kosu'dan (bolumler.csv yatay APE, yol oranı, iz kaybı, RPE). Kayıp payı > %5 olan kol-koşunun
APE'si "ape" sütununda boş kalır; eşli testler ham APE'yi (geçerli pozlar üstünde) de verir ve kayıplı koşuları sayar.
Eşli testler (aynı oynatma, koşu başına A − B; işaret testi ve kesin permütasyon p'si):
  final − zed, final − seyrek_ti1, final − seyrek_ti10, seyrek_ti10 − seyrek_ti1;
  ölçüler: yatay APE (ham), yol oranı |1 − oran| ve oran, kayıp süresi, RPE öteleme ve yön (iki kolun ortak geçerli
  bölümlerinde).
Tutarlılık: yeni zed ve final APE'si önceki ızgara koşularıyla (ti{04,01}_1..6, aynı kollar) karşılaştırılır: ortalamalar,
aralıklar ve iki örneklem kesin permütasyon p'si (eşsiz; farklı oynatmalar).
Kullanım: final_ozet.py [--json results/final/ozet.json] [--md results/final/ozet.md]"""
import argparse
import itertools
import json
import os
import sys

import numpy as np

B = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, B)
import cozunurluk_ozet as co  # noqa: E402
from faz2_ozet import isaret_p, permutasyon_p  # noqa: E402

RES = os.path.join(B, "..", "results")
KOLLAR = ["zed", "seyrek_ti1", "seyrek_ti10", "pg_ideal_ti10"]
AD = {"zed": "Stereo (ZED)", "seyrek_ti1": "Sparse LiDAR, 1 scan", "seyrek_ti10": "Sparse LiDAR, 10 scans",
      "pg_ideal_ti10": "Fused 10 scans (final)"}
CIFT = [("pg_ideal_ti10", "zed"), ("pg_ideal_ti10", "seyrek_ti1"), ("pg_ideal_ti10", "seyrek_ti10"),
        ("seyrek_ti10", "seyrek_ti1")]


def iki_orneklem_p(x, y):
    """Ortalama farkı için kesin permütasyon p'si (iki yönlü, bütün atamalar)."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    z = np.r_[x, y]
    g = abs(x.mean() - y.mean())
    n, say, top = len(x), 0, 0
    for idx in itertools.combinations(range(len(z)), n):
        m = np.zeros(len(z), bool)
        m[list(idx)] = True
        say += abs(z[m].mean() - z[~m].mean()) >= g - 1e-12
        top += 1
    return say / top


def rpe_ortak(x, y):
    if not (x.get("rpe") and y.get("rpe")):
        return None
    ort = sorted(set(x["_s"].tolist()) & set(y["_s"].tolist()))
    if len(ort) < 5:
        return None
    mx, my = np.isin(x["_s"], ort), np.isin(y["_s"], ort)
    return float(x["_ot"][mx].mean()), float(x["_yo"][mx].mean()), float(y["_ot"][my].mean()), float(y["_yo"][my].mean()), len(ort)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", default=os.path.join(RES, "final", "ozet.json"))
    ap.add_argument("--md", default=os.path.join(RES, "final", "ozet.md"))
    ap.add_argument("--n", type=int, default=10)
    a = ap.parse_args()
    os.makedirs(os.path.dirname(a.json), exist_ok=True)
    out, satir = {}, ["# CitrusFarm final koşuları (gece serisi)", ""]
    for s in ("04", "01"):
        kosular = [f"son{s}_{i}" for i in range(1, a.n + 1)
                   if os.path.isfile(os.path.join(RES, f"son{s}_{i}", "degerlendirme", "bolumler.csv"))]
        R = {k: co.kosu(os.path.join(RES, k), KOLLAR) for k in kosular}
        o = dict(kosular=kosular, kol={}, cift={}, tutarlilik={})
        satir += [f"## Dizi {s}: {len(kosular)} koşu", "",
                  "| kol | yatay APE (m) | ham APE (m) | yol oranı | kayıp bölümü | kayıp süresi (s) | RPE öteleme (%) | RPE yön (°/10 m) | kare oranı |",
                  "|---|---|---|---|---|---|---|---|---|"]
        for kol in KOLLAR:
            x = [R[k][kol] for k in kosular if kol in R[k]]

            def oz(f):
                v = [f(y) for y in x]
                v = [q for q in v if q is not None]
                return co.ozetle(v)

            d = dict(ape=oz(lambda y: y.get("ape")), ape_ham=oz(lambda y: y.get("ape_ham")), yol=oz(lambda y: y.get("yol")),
                     kayip_bolum=oz(lambda y: y.get("kayip_bolum")), kayip_sure_s=oz(lambda y: y.get("kayip_sure_s")),
                     rpe_ot=oz(lambda y: y["rpe"]["ot"] if y.get("rpe") else None),
                     rpe_yon=oz(lambda y: y["rpe"]["yon"] if y.get("rpe") else None),
                     kare_orani=oz(lambda y: y.get("kare_orani")),
                     ape_kosular=[y.get("ape_ham") for y in x], kare_eksik=[k for k in kosular if R[k].get(kol, {}).get("kare_eksik")])
            o["kol"][kol] = d

            def h(v, fmt="{:.2f}"):
                return "—" if v is None else f"{fmt.format(v['ort'])} [{fmt.format(v['en_az'])}–{fmt.format(v['en_cok'])}]" + (f" (n={v['n']})" if v["n"] != len(kosular) else "")
            satir.append(f"| {AD[kol]} | {h(d['ape'])} | {h(d['ape_ham'])} | {h(d['yol'], '{:.3f}')} | {h(d['kayip_bolum'], '{:.1f}')} | "
                         f"{h(d['kayip_sure_s'], '{:.1f}')} | {h(d['rpe_ot'])} | {h(d['rpe_yon'], '{:.3f}')} | {h(d['kare_orani'], '{:.3f}')} |")
        satir += ["", "Eşli testler (koşu başına A − B):", "",
                  "| A − B | ölçü | ortalama fark | A < B | n | işaret p | permütasyon p | not |", "|---|---|---|---|---|---|---|---|"]
        for A_, B_ in CIFT:
            c = {}
            ok = [k for k in kosular if A_ in R[k] and B_ in R[k]]
            olc = {
                "yatay APE (ham)": [(R[k][A_].get("ape_ham"), R[k][B_].get("ape_ham")) for k in ok],
                "yol oranı": [(R[k][A_].get("yol"), R[k][B_].get("yol")) for k in ok],
                "|1 − yol oranı|": [(abs(1 - R[k][A_]["yol"]) if R[k][A_].get("yol") else None,
                                     abs(1 - R[k][B_]["yol"]) if R[k][B_].get("yol") else None) for k in ok],
                "kayıp süresi (s)": [(R[k][A_].get("kayip_sure_s"), R[k][B_].get("kayip_sure_s")) for k in ok],
            }
            ro = [rpe_ortak(R[k][A_], R[k][B_]) for k in ok]
            olc["RPE öteleme (%, ortak bölüm)"] = [(r[0], r[2]) if r else (None, None) for r in ro]
            olc["RPE yön (°/10 m, ortak bölüm)"] = [(r[1], r[3]) if r else (None, None) for r in ro]
            for m, ciftler in olc.items():
                f = [x - y for x, y in ciftler if x is not None and y is not None]
                if not f:
                    satir.append(f"| {AD[A_]} − {AD[B_]} | {m} | — | — | 0 | — | — | |")
                    continue
                kayipli = sum(1 for k in ok if max(R[k][A_].get("kayip_pay") or 0, R[k][B_].get("kayip_pay") or 0) > co.KAYIP_ESIK)
                not_ = f"kayıp payı > %5 koşu: {kayipli}" if m.startswith("yatay") and kayipli else ""
                if m.startswith("RPE"):
                    not_ = "ortak bölüm sayısı " + ", ".join(str(r[4]) for r in ro if r)
                ip = isaret_p(f) if any(x != 0 for x in f) else 1.0      # bütün farklar sıfırsa işaret testi tanımsız
                c[m] = dict(fark=f, ort=float(np.mean(f)), a_kucuk=int(sum(x < 0 for x in f)), n=len(f), isaret_p=ip,
                            perm_p=permutasyon_p(f))
                satir.append(f"| {AD[A_]} − {AD[B_]} | {m} | {np.mean(f):+.3f} | {c[m]['a_kucuk']}/{len(f)} | {len(f)} | "
                             f"{c[m]['isaret_p']:.3f} | {c[m]['perm_p']:.4f} | {not_} |")
            o["cift"][f"{A_}-{B_}"] = c
        # tutarlılık: önceki ızgara koşuları
        eski = [f"ti{s}_{i}" for i in range(1, 7) if os.path.isfile(os.path.join(RES, f"ti{s}_{i}", "degerlendirme", "bolumler.csv"))]
        RE = {k: co.kosu(os.path.join(RES, k), ["zed", "pg_ideal_ti10"]) for k in eski}
        satir += ["", f"Tutarlılık: önceki ızgara koşuları ({len(eski)} koşu, ti{s}_*) ile yeni koşular, yatay APE (ham):", "",
                  "| kol | yeni ortalama [aralık] | önceki ortalama [aralık] | fark (yeni − önceki) | iki örneklem permütasyon p | önceki ortalama yeni aralıkta mı |",
                  "|---|---|---|---|---|---|"]
        for kol in ("zed", "pg_ideal_ti10"):
            y = [R[k][kol]["ape_ham"] for k in kosular if R[k].get(kol, {}).get("ape_ham") is not None]
            e = [RE[k][kol]["ape_ham"] for k in eski if RE[k].get(kol, {}).get("ape_ham") is not None]
            if not y or not e:
                continue
            p = iki_orneklem_p(y, e)
            ic = min(y) <= np.mean(e) <= max(y)
            o["tutarlilik"][kol] = dict(yeni=y, eski=e, p=p, eski_ort_yeni_aralikta=bool(ic))
            satir.append(f"| {AD[kol]} | {np.mean(y):.2f} [{min(y):.2f}–{max(y):.2f}] | {np.mean(e):.2f} [{min(e):.2f}–{max(e):.2f}] | "
                         f"{np.mean(y) - np.mean(e):+.2f} | {p:.3f} | {'evet' if ic else 'hayır'} |")
        # önceki koşulardaki final − zed eşli farkı ile yenisi
        fy = [R[k]["pg_ideal_ti10"]["ape_ham"] - R[k]["zed"]["ape_ham"] for k in kosular
              if R[k].get("pg_ideal_ti10", {}).get("ape_ham") is not None and R[k].get("zed", {}).get("ape_ham") is not None]
        fe = [RE[k]["pg_ideal_ti10"]["ape_ham"] - RE[k]["zed"]["ape_ham"] for k in eski
              if RE[k].get("pg_ideal_ti10", {}).get("ape_ham") is not None and RE[k].get("zed", {}).get("ape_ham") is not None]
        if fy and fe:
            o["tutarlilik"]["final-zed"] = dict(yeni=fy, eski=fe, p=iki_orneklem_p(fy, fe))
            satir.append(f"| final − zed (eşli fark) | {np.mean(fy):+.2f} [{min(fy):+.2f}–{max(fy):+.2f}] | {np.mean(fe):+.2f} "
                         f"[{min(fe):+.2f}–{max(fe):+.2f}] | {np.mean(fy) - np.mean(fe):+.2f} | {iki_orneklem_p(fy, fe):.3f} | |")
        satir.append("")
        for r in R.values():
            for v in r.values():
                for k_ in ("_s", "_ot", "_yo"):
                    v.pop(k_, None)
        out[s] = o
    json.dump(out, open(a.json, "w"), indent=1, default=float)
    open(a.md, "w").write("\n".join(satir) + "\n")
    print("\n".join(satir))


if __name__ == "__main__":
    main()
