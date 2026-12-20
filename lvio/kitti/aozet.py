#!/usr/bin/env python3
"""KITTI arama deneyi özeti (ana makinede): aozet.py [--md çıktı.md] [--json çıktı.json]
Koşular: results/lvio/kitti_arama/runs/<alg>_<kol>_<dizi>_<k>/ (alg: fl = FAST-LIVO2, lv = LVI-SAM); başvurular K3
(kitti_kanal, gerçek 64 / 32 / 16) ve Aşama 1 + kontrol (kitti_zengin kz_*: pg64, pg64m20, z16x10, z16x10oz, ...).
Tablolar: ana tablo (hücre: yatay APE ortalama [en az, en çok] / t_err, ıraksayan (koşu)), ek ölçüler, testler (eşsiz kesin
permütasyon, yatay APE: kol − başvuru, p) ve derinlik doğrulaması (bag kayıtları, kayit_<bag>.json)."""
import argparse
import glob
import json
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import zozet as zo  # noqa: E402

KOK = zo.KOK
A = f"{KOK}/results/lvio/kitti_arama"
ZB = f"{KOK}/results/lvio/kitti_zengin/bag"
DIZI = ["05", "07", "09"]
ALG = {"fl": "fastlivo2", "lv": "lvisam"}
B64 = "64 yer"
OX = "OXTS (EKF: deskew, PG)"
# kol -> (açıklama, kod değişikliği, bilgi kaynağı, bag adı (doğrulama kaydı), bag kökü)
META = {
    "64": ("gerçek 64 (K3)", "yok", "–", None, None),
    "32": ("gerçek 32 (K3)", "yok", "–", None, None),
    "16": ("gerçek 16 (K3)", "yok", "–", None, None),
    "pg64": ("pg64 (Aşama 1)", "yok", f"{B64}, {OX}", "pg64", "zengin"),
    "pg64m20": ("B1 pg64_20 (kontrol)", "yok", f"{B64}, {OX}", "pg64m20", "zengin"),
    "z16x10": ("16 + 10 tarama (Aşama 1)", "yok", OX, None, None),
    "z16x10oz": ("16 + 10 tarama, K3 16 pozlarıyla (kontrol)", "yok", "K3 gerçek 16 odometrisi", None, None),
    "z16x10vox": ("16 + 10 tarama, voxel 0.065 (kontrol)", "yok", OX, None, None),
    "pg64kopya": ("B9 pg64_kopya (zengin teşhis)", "yok", "gerçek 64 uzaklığı (teşhis)", "pg64kopya", "zengin"),
    "k64kontrol": ("arama yaması (C dahil), bayrak kapalı, gerçek 64", "var (kapalı)", "–", None, None),
    "isr": ("pg64, sanal işaretli, yama kapalı (A denetimi)", "var (kapalı)", f"{B64}, {OX}", "isr", "arama"),
    "haritasiz": ("A pg64_haritasiz", "var", f"{B64}, {OX}", "isr", "arama"),
    "b9_k360_kendi": ("B9 kopya: bütün gizli halkalar (360°), kendi zamanı", "yok", "gerçek 64 uzaklığı (teşhis)", "b9_k360_kendi", "arama"),
    "b9_kh_kendi": ("B9 kopya: kameradaki bütün gizli noktalar, kendi zamanı", "yok", "gerçek 64 uzaklığı (teşhis)", "b9_kh_kendi", "arama"),
    "b9_kh_tetik": ("B9 kopya: kameradaki bütün gizli noktalar, tetik zamanı", "yok", "gerçek 64 uzaklığı (teşhis)", "b9_kh_tetik", "arama"),
    "b9_kopya_kendi": ("B9 kopya: doldurulan noktalar, kendi zamanı", "yok", "gerçek 64 uzaklığı (teşhis)", "b9_kopya_kendi", "arama"),
    "b1_10": ("B1 sanal ≤ 10 m", "yok", f"{B64}, {OX}", "b1_10", "arama"),
    "b1_15": ("B1 sanal ≤ 15 m", "yok", f"{B64}, {OX}", "b1_15", "arama"),
    "b2a_3": ("B2a gerçek LiDAR pikseline ≤ 3 px", "yok", f"{B64}, {OX}", "b2a_3", "arama"),
    "b2a_6": ("B2a gerçek LiDAR pikseline ≤ 6 px", "yok", f"{B64}, {OX}", "b2a_6", "arama"),
    "b2b": ("B2b SGBM geçerli (sol-sağ denetimi)", "yok", f"{B64}, {OX}", "b2b", "arama"),
    "b2c_01": ("B2c yerel düzlem ≤ 0.1 m", "yok", f"{B64}, {OX}", "b2c_01", "arama"),
    "b2c_2y": ("B2c yerel düzlem ≤ %2 uzaklık", "yok", f"{B64}, {OX}", "b2c_2y", "arama"),
    "b2d": ("B2d iki gerçek halka arasında", "yok", f"{B64}, {OX}", "b2d", "arama"),
    "b3_13": ("B3 sanal halkalar r % 4 ∈ {1, 3}", "yok", f"{B64}, {OX}", "b3_13", "arama"),
    "b3_2": ("B3 sanal halkalar r % 4 = 2 (sanal 32)", "yok", f"{B64}, {OX}", "b3_2", "arama"),
    "b4_2": ("B4 azimutta her 2. sanal nokta", "yok", f"{B64}, {OX}", "b4_2", "arama"),
    "b4_4": ("B4 azimutta her 4. sanal nokta", "yok", f"{B64}, {OX}", "b4_4", "arama"),
    "b5_ort_fl": ("B5 3 kare ortancası", "yok", f"{B64}, {OX}, K3 FL 16 odometrisi", "b5_ort_fl", "arama"),
    "b5_tut_fl": ("B5 3 karede tutarlı (< %3)", "yok", f"{B64}, {OX}, K3 FL 16 odometrisi", "b5_tut_fl", "arama"),
    "b6_ekf": ("B6 PG 16 + 10 tarama (EKF pozları)", "yok", f"{B64}, {OX}", "b6_ekf", "arama"),
    "b6_fl": ("B6 PG 16 + 10 tarama (K3 FL 16 pozları)", "yok", f"{B64}, {OX} (deskew, PG 1 tarama içi), K3 FL 16 odometrisi", "b6_fl", "arama"),
    "b7": ("B7 sabit desen", "yok", OX, "b7", "arama"),
    "ref_ara": ("referans: kamera yok (halkalar arası doğrusal)", "yok", f"{B64}, {OX} (deskew)", "ref_ara", "arama"),
    "c1": ("C1 haritaya eklenmez + uzaklık std'si (öbür iki dizinin PG hatası)", "var", f"{B64}, {OX}; std: 64 uzaklığı (öbür diziler)", "isr", "arama"),
    "c2": ("C2 doğrulanmış ekleme (düzleme 3σ)", "var", f"{B64}, {OX}", "isr", "arama"),
    "c3": ("C3 gecikmeli ekleme (3 ardışık kare)", "var", f"{B64}, {OX}", "isr", "arama"),
    "c4": ("C4 düzlem uydurmada ağırlık 0.1", "var", f"{B64}, {OX}", "isr", "arama"),
    "b8_d_10": ("B8 B2d + B1 10 m", "yok", f"{B64}, {OX}", "b8_d_10", "arama"),
    "b8_c01_10": ("B8 B2c 0.1 m + B1 10 m", "yok", f"{B64}, {OX}", "b8_c01_10", "arama"),
    "b8_tut_10": ("B8 B5 tutarlı + B1 10 m", "yok", f"{B64}, {OX}, K3 FL 16 odometrisi", "b8_tut_10", "arama"),
    "b8_d_tut": ("B8 B2d + B5 tutarlı", "yok", f"{B64}, {OX}, K3 FL 16 odometrisi", "b8_d_tut", "arama"),
    "b8_d_tut_10": ("B8 B2d + B5 tutarlı + B1 10 m", "yok", f"{B64}, {OX}, K3 FL 16 odometrisi", "b8_d_tut_10", "arama"),
    "b8_a3_d": ("B8 B2a 3 px + B2d", "yok", f"{B64}, {OX}", "b8_a3_d", "arama"),
    "b7_d": ("B7 sabit desen + B2d", "yok", OX, "b7_d", "arama"),
    "b7_10": ("B7 sabit desen + B1 10 m", "yok", OX, "b7_10", "arama"),
    "b7_d_10": ("B7 sabit desen + B2d + B1 10 m", "yok", OX, "b7_d_10", "arama"),
    "b7_tut": ("B7 sabit desen + B5 tutarlı", "yok", f"{OX}, K3 FL 16 odometrisi", "b7_tut", "arama"),
    "b5_tut_lv": ("B5 3 karede tutarlı (< %3), LV 16 pozları", "yok", f"{B64}, {OX}, K3 LV 16 odometrisi", "b5_tut_lv", "arama"),
    "b8_tut_10_lv": ("B8 B5 tutarlı + B1 10 m, LV 16 pozları", "yok", f"{B64}, {OX}, K3 LV 16 odometrisi", "b8_tut_10_lv", "arama"),
    "b8_d_tut_lv": ("B8 B2d + B5 tutarlı, LV 16 pozları", "yok", f"{B64}, {OX}, K3 LV 16 odometrisi", "b8_d_tut_lv", "arama"),
    "b8_d_tut_10_lv": ("B8 B2d + B5 tutarlı + B1 10 m, LV 16 pozları", "yok", f"{B64}, {OX}, K3 LV 16 odometrisi", "b8_d_tut_10_lv", "arama"),
    "b7_tut_lv": ("B7 sabit desen + B5 tutarlı, LV 16 pozları", "yok", f"{OX}, K3 LV 16 odometrisi", "b7_tut_lv", "arama"),
}


def meta(kol):
    if kol in META:
        return META[kol]
    return (kol, "yok", f"{B64}, {OX}", kol, "arama")


def yukle():
    O = zo.yukle()                                               # (alg, kol, dizi) -> {ad: olcu}
    for f in glob.glob(f"{A}/runs/*/kol.txt"):
        rd = os.path.dirname(f)
        ad = os.path.basename(rd)
        m = re.match(r"^(fl|lv)_(.+)_(\d\d)_(\d+)$", ad)
        if not m:
            continue
        o = json.load(open(f"{rd}/olcu.json")) if os.path.exists(f"{rd}/olcu.json") else dict(ad=ad, basarisiz=True, iraksadi=False)
        O.setdefault((ALG[m.group(1)], m.group(2), m.group(3)), {})[ad] = o
    return O


def kayit(kol, dz):
    _, _, _, bag, kok = meta(kol)
    if not bag:
        return None
    f = f"{ZB}/{dz}/kayit_{bag}.json" if kok == "zengin" else f"{A}/bag/{dz}/kayit_{bag}.json"
    if bag == "pg64" and kok == "zengin":
        f = f"{ZB}/{dz}/kayit.json"
    return json.load(open(f)) if os.path.exists(f) else None


def derinlik_ozet(k):
    if not k or "dogrulama" not in k:
        return "–", "–"
    t = k["dogrulama"]["tum"]
    p = k.get("pg64", {})
    sk = f"{p.get('sanal_medyan', '–')}"
    return sk, f"{t.get('ortalama_abs_m', float('nan')):.2f} / {t.get('isaretli_m', float('nan')):+.2f}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--md", default="")
    ap.add_argument("--json", default="")
    ap.add_argument("--kollar", default="", help="virgüllü kol sırası (boşsa hepsi)")
    a = ap.parse_args()
    O = yukle()
    sira = ["64", "32", "16", "pg64", "pg64m20", "z16x10", "z16x10oz", "z16x10vox"]
    arama = sorted({k[1] for k in O if k[1] not in sira})
    sira += [k for k in arama if k in META] + [k for k in arama if k not in META]
    if a.kollar:
        sira = a.kollar.split(",")
    md = []
    for alg, an in (("fastlivo2", "FAST-LIVO2"), ("lvisam", "LVI-SAM")):
        satir = [k for k in sira if any((alg, k, d) in O for d in DIZI)]
        if not satir:
            continue
        md += [f"#### {an}: yatay APE (m) ortalama [en az, en çok] / t_err (%), ıraksayan (koşu)", "",
               "| kol | kod değişikliği | bilgi kaynağı | sanal/kare (07) | derinlik \\|e\\| / sapma, tüm (07, m) | " +
               " | ".join(DIZI) + " |", "|---" * (5 + len(DIZI)) + "|"]
        for k in satir:
            ac, kod, bil, _, _ = meta(k)
            sk, de = derinlik_ozet(kayit(k, "07"))
            md.append(f"| {ac} | {kod} | {bil} | {sk} | {de} | " + " | ".join(zo.hucre_ana(O.get((alg, k, d), {})) for d in DIZI) + " |")
        md.append("")
        md += [f"#### {an}: 3B APE (m) / r_err (°/m) / yol oranı / CPU (ms/tarama), ortalama", "",
               "| kol | " + " | ".join(DIZI) + " |", "|---" * (1 + len(DIZI)) + "|"]
        for k in satir:
            h = []
            for d in DIZI:
                R = O.get((alg, k, d), {})
                if not R:
                    h.append("–")
                    continue
                v = [zo.degerler(R, m) for m in ("ape_3b", "kitti_r_derece_m", "yol_orani")]
                c = [x for x in zo.degerler(R, "cpu_ms_tarama") if x > 0]
                h.append(" / ".join("–" if not x else f"{np.mean(x):.{n}f}" for x, n in zip(v, (2, 4, 3))) +
                         (f" / {np.mean(c):.0f}" if c else " / –"))
            md.append(f"| {meta(k)[0]} | " + " | ".join(h) + " |")
        md.append("")
        md += [f"#### {an}: eşsiz kesin permütasyon testi, yatay APE: fark (kol − başvuru, m), p", "",
               "| kol | başvuru | " + " | ".join(DIZI) + " |", "|---" * (2 + len(DIZI)) + "|"]
        for k in satir:
            if k in ("64", "32", "16"):
                continue
            for b in ("64", "32", "16", "pg64"):
                if b == k:
                    continue
                h = []
                for d in DIZI:
                    x = zo.degerler(O.get((alg, k, d), {}), "ape_yatay")
                    y = zo.degerler(O.get((alg, b, d), {}), "ape_yatay")
                    h.append("–" if not x or not y else f"{np.mean(x) - np.mean(y):+.2f} (p {zo.eslesmemis_p(x, y):.3f}; {len(x)}/{len(y)})")
                md.append(f"| {meta(k)[0]} | {meta(b)[0]} | " + " | ".join(h) + " |")
        md.append("")
    # derinlik doğrulaması
    md += ["#### Derinlik doğrulaması (sanal nokta uzaklığı − aynı yöndeki gerçek 64 uzaklığı; kutu gerçek uzaklığa göre)", "",
           "| kol | dizi | sanal/kare ortanca (ortalama) | kutu | n | ortanca bağıl (%) | ortalama \\|e\\| (m) | sapma (m) | \\|e\\| > 1 m (%) |",
           "|---|---|---|---|---|---|---|---|---|"]
    for k in sira:
        for d in DIZI:
            kk = kayit(k, d)
            if not kk or "dogrulama" not in kk:
                continue
            p = kk.get("pg64", {})
            for kutu, v in kk["dogrulama"].items():
                if not v.get("n"):
                    continue
                md.append(f"| {meta(k)[0]} | {d} | {p.get('sanal_medyan', '–')} ({p.get('sanal_ortalama', float('nan')):.0f}) | {kutu} | "
                          f"{v['n']} | {100 * v['ortanca_bagil']:.2f} | {v['ortalama_abs_m']:.2f} | {v['isaretli_m']:+.2f} | "
                          f"{100 * v['pay_abs_gt_1m']:.1f} |")
    md.append("")
    metin = "\n".join(md)
    print(metin)
    if a.md:
        open(a.md, "w").write(metin + "\n")
    if a.json:
        json.dump({f"{k[0]}|{k[1]}|{k[2]}": v for k, v in O.items()}, open(a.json, "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
