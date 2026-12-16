#!/usr/bin/env python3
"""Tarama sayısı x poz kaynağı ızgarası odometri koşularının özeti (ana makinede; önce citrusfarm_degerlendir.sh).

Kollar (hepsi ideal_lidar + maskeli PG, pg_son ayarı, görünürlük denetimi açık): pg_ideal_teker / pg_ideal_ti / pg_ideal
(5 tarama; tekerlek, tekerlek + Microstrain IMU EKF'si, başvuru ref_C) ve pg_ideal_teker10 / pg_ideal_ti10 / pg_ideal10
(10 tarama), artı zed.
Kol başına, koşu başına (scripts/cozunurluk_ozet.py'nin kosu()'su; aynı kurallar): yatay APE (kayıp > %5 ise yok), yol oranı,
iz kaybı (bölüm, süre), RPE öteleme % ve yön °/10 m (10 m'lik bölümler), kare oranı (< 0.95 ise kol o koşuda geçersiz).
Görünürlük: PG düğümü günlüğünün son "Görünürlük:" satırı (atılan nokta payı, birikmiş bulutun).
Eşli testler (aynı koşu, n = koşu sayısı): işaret testi ve tam permütasyon testi (iki yanlı), APE ile ortak bölümlerde RPE.
- İstenen: yeni − şimdiki (ti10 − teker10), yeni − ZED, yeni − I16 (ti10 − ideal 5).
- Izgara: tarama sayısının etkisi (10 − 5, her poz kaynağında; ana etki kaynakların ortalaması) ve poz kaynağının etkisi
  (aynı tarama sayısında; ana etki iki tarama sayısının ortalaması), etkileşim.
Kullanım: python3 scripts/lu_ekf/izgara_ozet.py results/ti04_1 ... --cikti results/teker_imu/ozet04 [--baslik 04_13D]
"""
import argparse
import json
import os
import re
import sys

import numpy as np

BURASI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(BURASI))
from cozunurluk_ozet import kosu, ozetle  # noqa: E402
from faz2_ozet import isaret_p, permutasyon_p  # noqa: E402

KOK = os.path.dirname(os.path.dirname(BURASI))
IZ = {("teker", 5): "pg_ideal_teker", ("ti", 5): "pg_ideal_ti", ("ref", 5): "pg_ideal",
      ("teker", 10): "pg_ideal_teker10", ("ti", 10): "pg_ideal_ti10", ("ref", 10): "pg_ideal10"}
ZINCIR = {"pg_ideal_teker": "iw16", "pg_ideal_ti": "iti16", "pg_ideal": "i16",
          "pg_ideal_teker10": "iw16n10", "pg_ideal_ti10": "iti16n10", "pg_ideal10": "i16n10"}
KAYNAK = {"teker": "tekerlek", "ti": "tekerlek + IMU", "ref": "başvuru"}
KOLLAR = ["zed"] + list(IZ.values())
ACIKLAMA = {"zed": "ZED derinliği"} | {v: f"PG, {n} tarama, {KAYNAK[k]}" for (k, n), v in IZ.items()}


def gorunurluk(kosu_ad, kol):
    f = os.path.join(KOK, "results", f"{kosu_ad}.{ZINCIR[kol]}.pg.log")
    if not os.path.isfile(f):
        return None
    s = [ln for ln in open(f, errors="ignore") if "karede noktaların" in ln]
    m = re.search(r"Görünürlük: (\d+) karede noktaların %([\d.]+)'i atıldı; en yeni taraması bulunamayan kare (\d+)", s[-1]) if s else None
    return dict(kare=int(m.group(1)), atilan=float(m.group(2)), eksik=int(m.group(3))) if m else None


def rpe_ortak(x, y):
    if not (x.get("rpe") and y.get("rpe")):
        return None
    ort = sorted(set(x["_s"].tolist()) & set(y["_s"].tolist()))
    if len(ort) < 5:
        return None
    mx, my = np.isin(x["_s"], ort), np.isin(y["_s"], ort)
    return float(x["_ot"][mx].mean()), float(x["_yo"][mx].mean()), float(y["_ot"][my].mean()), float(y["_yo"][my].mean())


def fark_kosu(r, A, B):
    """Bir koşuda A − B: (APE farkı, RPE öteleme farkı, RPE yön farkı). A ve B kol adı ya da [(ağırlık, kol), ...]."""
    def dog(t):
        return [(1.0, t)] if isinstance(t, str) else t
    a, o, y = 0.0, 0.0, 0.0
    ape_ok, rpe_ok = True, True
    # doğrusal birleşim: sum_i w_i (A_i − B_i) çiftleri
    for (wa, ka), (wb, kb) in zip(dog(A), dog(B)):
        x, z = r.get(ka), r.get(kb)
        if x is None or z is None or x.get("kare_eksik") or z.get("kare_eksik"):
            return None, None, None
        if x["ape"] is None or z["ape"] is None:
            ape_ok = False
        else:
            a += wa * (x["ape"] - z["ape"])
        q = rpe_ortak(x, z)
        if q is None:
            rpe_ok = False
        else:
            o += wa * (q[0] - q[2]); y += wa * (q[1] - q[3])
    return (a if ape_ok else None), (o if rpe_ok else None), (y if rpe_ok else None)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("kosular", nargs="+")
    ap.add_argument("--cikti", required=True)
    ap.add_argument("--baslik", default="")
    a = ap.parse_args()
    R = {os.path.basename(os.path.normpath(k)): kosu(k, KOLLAR) for k in a.kosular}
    G = {ad: {kol: gorunurluk(ad, kol) for kol in IZ.values()} for ad in R}
    tablo = {}
    for kol in KOLLAR:
        hepsi = [r[kol] for r in R.values() if kol in r]
        if not hepsi:
            continue
        rs = [x for x in hepsi if not x.get("kare_eksik")]
        gv = [G[ad][kol]["atilan"] for ad in R if kol in G[ad] and G[ad][kol]]
        tablo[kol] = dict(n_kosu=len(rs), ape=ozetle([x["ape"] for x in rs]), ape_kosular=[x["ape"] for x in rs],
                          yol=ozetle([x["yol"] for x in rs]), kayip_bolum=ozetle([x["kayip_bolum"] for x in rs]),
                          kayip_sure_s=ozetle([x["kayip_sure_s"] for x in rs]),
                          rpe_ot=ozetle([x["rpe"]["ot"] if x.get("rpe") else None for x in rs]),
                          rpe_yon=ozetle([x["rpe"]["yon"] if x.get("rpe") else None for x in rs]),
                          kare_orani=ozetle([x.get("kare_orani") for x in hepsi]),
                          gecersiz=[ad for ad, r in R.items() if kol in r and r[kol].get("kare_eksik")],
                          gor_atilan=ozetle(gv))
    # karşılaştırmalar: (ad, A, B); A, B kol ya da ağırlıklı kol listesi (A ve B aynı uzunlukta, eşleşen terimler)
    C = [("yeni − şimdiki: tekerlek + IMU 10 − tekerlek 10", IZ["ti", 10], IZ["teker", 10]),
         ("yeni − ZED: tekerlek + IMU 10 − ZED", IZ["ti", 10], "zed"),
         ("yeni − I16: tekerlek + IMU 10 − başvuru 5 (pg_ideal)", IZ["ti", 10], IZ["ref", 5])]
    for k in ("teker", "ti", "ref"):
        C.append((f"tarama sayısı, {KAYNAK[k]}: 10 − 5", IZ[k, 10], IZ[k, 5]))
    C.append(("tarama sayısı ana etkisi: 10 − 5 (kaynakların ortalaması)",
              [(1 / 3, IZ[k, 10]) for k in ("teker", "ti", "ref")], [(1 / 3, IZ[k, 5]) for k in ("teker", "ti", "ref")]))
    for n in (5, 10):
        for k1, k0 in (("ti", "teker"), ("ref", "teker"), ("ti", "ref")):
            C.append((f"poz, {n} tarama: {KAYNAK[k1]} − {KAYNAK[k0]}", IZ[k1, n], IZ[k0, n]))
    for k1, k0 in (("ti", "teker"), ("ref", "teker"), ("ti", "ref")):
        C.append((f"poz ana etkisi: {KAYNAK[k1]} − {KAYNAK[k0]} (tarama sayılarının ortalaması)",
                  [(0.5, IZ[k1, 5]), (0.5, IZ[k1, 10])], [(0.5, IZ[k0, 5]), (0.5, IZ[k0, 10])]))
    C.append(("etkileşim: (başvuru − tekerlek) 10 taramada − 5 taramada",
              [(1.0, IZ["ref", 10]), (-1.0, IZ["ref", 5])], [(1.0, IZ["teker", 10]), (-1.0, IZ["teker", 5])]))
    ciftler = []
    for ad, A, B in C:
        fa, fo, fy = [], [], []
        for r in R.values():
            x, o, y = fark_kosu(r, A, B)
            if x is not None:
                fa.append(x)
            if o is not None:
                fo.append(o); fy.append(y)
        ciftler.append(dict(ad=ad, ape=fa, rpe_ot=fo, rpe_yon=fy,
                            ape_isaret_p=isaret_p(fa) if fa else None, ape_perm_p=permutasyon_p(fa) if fa else None,
                            ot_isaret_p=isaret_p(fo) if fo else None, ot_perm_p=permutasyon_p(fo) if fo else None,
                            yon_isaret_p=isaret_p(fy) if fy else None, yon_perm_p=permutasyon_p(fy) if fy else None))
    json.dump(dict(kosular=list(R), tablo=tablo, ciftler=ciftler, gorunurluk=G), open(a.cikti + ".json", "w"),
              indent=1, ensure_ascii=False)

    def ar(o, fmt="{:.2f}"):
        return "—" if o is None else fmt.format(o["ort"]) + (
            f" [{fmt.format(o['en_az'])}–{fmt.format(o['en_cok'])}]" if o["n"] > 1 else "")

    L = [f"# Tarama sayısı x poz kaynağı ızgarası {a.baslik}".rstrip(), "", f"Koşular: {', '.join(R)}.", "",
         "Ortalama [en az–en çok] koşular üstünden. APE yatay (m), kayıp süresi koşunun %5'ini aşarsa yok. RPE 10 m'lik "
         "sıfırlamasız bölümlerde, kolun kendi geçerli bölümleri. Görünürlük: birikmiş buluttan atılan nokta payı.", "",
         "| Kol | Açıklama | Koşu | Yatay APE (m) | Yol oranı | İz kaybı (bölüm) | Kayıp (s) | RPE öteleme (%) | "
         "RPE yön (°/10 m) | Kare oranı | Görünürlüğün attığı % | Geçersiz |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for kol, t in tablo.items():
        L.append(f"| `{kol}` | {ACIKLAMA[kol]} | {t['n_kosu']} | {ar(t['ape'])} | {ar(t['yol'], '{:.3f}')} | "
                 f"{ar(t['kayip_bolum'], '{:.0f}')} | {ar(t['kayip_sure_s'], '{:.1f}')} | {ar(t['rpe_ot'])} | "
                 f"{ar(t['rpe_yon'])} | {ar(t['kare_orani'], '{:.3f}')} | {ar(t['gor_atilan'], '{:.1f}')} | "
                 f"{', '.join(t['gecersiz']) or '—'} |")
    L += ["", "## Eşli farklar (A − B, koşu başına; negatif = A daha iyi). p: işaret / tam permütasyon, iki yanlı", "",
          "| Karşılaştırma | APE farkı (m), koşular | ort. | p | RPE öteleme farkı (puan) | p | RPE yön farkı (°/10 m) | p |",
          "|---|---|---|---|---|---|---|---|"]

    def fl(v):
        return ", ".join(f"{x:+.2f}" for x in v) if v else "—"

    def pp(a_, b_):
        return "—" if a_ is None else f"{a_:.3f} / {b_:.3f}"
    for c in ciftler:
        L.append(f"| {c['ad']} | {fl(c['ape'])} | {np.mean(c['ape']):+.2f} | {pp(c['ape_isaret_p'], c['ape_perm_p'])} | "
                 if c["ape"] else f"| {c['ad']} | — | — | — | ")
        L[-1] += (f"{np.mean(c['rpe_ot']):+.2f} | {pp(c['ot_isaret_p'], c['ot_perm_p'])} | {np.mean(c['rpe_yon']):+.3f} | "
                  f"{pp(c['yon_isaret_p'], c['yon_perm_p'])} |" if c["rpe_ot"] else "— | — | — | — |")
    open(a.cikti + ".md", "w").write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
