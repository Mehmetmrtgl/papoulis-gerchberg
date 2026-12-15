#!/usr/bin/env python3
"""Çözünürlük deneyinin özeti (results/plan_cozunurluk.md). Host'ta; önce citrusfarm_degerlendir.sh koşmuş olmalı.

Kol başına, koşu başına:
  yatay APE ve yatay yol oranı: degerlendirme/bolumler.csv 'hepsi' satırı (bolum_degerlendir.py; evo -a --project_to_plane xy
    ile aynı). Kayıp süresi koşunun %5'ini aşan kolda APE tabloda verilmez (sıfırlamalı yörüngede anlamı yok), yalnız kayıp.
  iz kaybı: TUM'daki boş poz bölümleri (rpe_ozet.kayiplar): bölüm sayısı, kayıp süresi.
  RPE (rpe_ozet.rpe; GPS yolunda 10 m'lik, sıfırlamasız bölümler): öteleme % ve yön °/10 m, kolun kendi geçerli bölümlerinde.
Karşılaştırmalar (eşli, aynı koşu): bir çiftin iki kolunun da geçerli olduğu bölümlerde RPE; APE (ikisinde de tablo kuralı
geçerliyse); kayıp süresi. Karar kuralı (planda koşudan önce yazıldı, 2f):
  "A daha iyi": koşuların hepsinde aynı işaret ve APE'de ortalama fark ≥ 0.5 m; RPE'de hepsinde aynı işaret ve göreli fark ≥ %10.
  Karışık işaret ve |fark| < 1 m (APE) / < %10 (RPE): "gürültü içinde". Öteki durumlar: "belirsiz".
  Ek (ilk koşulardan sonra, sonuçlara bakmadan eklendi): 5'ten az koşuda karar verilmez ("az koşu").
Görsel kollar iki oturumda koşuyor (A: 16 halka ve ideal, B: 8 ve 4 halka). Oturumlar arası çiftlerde fark, her kolun aynı
koşudaki zed'e göre farkı üzerinden: (A − zed) − (B − zed); aynı sıra numaralı koşular (…_A_3 ↔ …_B_3) eşlenir.
Görsel ↔ ICP / kamerasız kollar eşsiz: dağılımlar yan yana verilir.

Kullanım: python3 scripts/cozunurluk_ozet.py --gorsel results/cz04_1 ... [--lidar results/cz04L_1 ...] --cikti results/cozunurluk/ozet04
  Çıktılar: <cikti>.json, <cikti>.md
"""
import argparse
import csv
import json
import os
import sys

import numpy as np

BURASI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BURASI)
import bolum_degerlendir as bd  # noqa: E402
import rpe_ozet as ro  # noqa: E402
from faz2_ozet import isaret_p  # noqa: E402

GORSEL = ["zed", "pg", "seyrek1", "seyrek1_maskesiz", "pg_son", "pg_teker",
          "seyrek1_r8_maskesiz", "pg_son_r8", "pg_teker_r8",
          "seyrek1_r4_maskesiz", "pg_son_r4", "pg_teker_r4",
          "seyrek_ideal_maskesiz", "pg_ideal", "pg_ideal_r8", "pg_ideal_r4", "pg_ideal_teker"]
LIDAR = ["icp_r16", "icp_r8", "icp_r4", "kamerasiz_r16", "kamerasiz_r8", "kamerasiz_r4"]
ACIKLAMA = {
    "zed": "ZED derinliği (başvuru)", "pg": "PG varsayılan (ana hat, LU = 10, eski ayar)",
    "seyrek1": "seyrek R16, maskeli", "seyrek1_maskesiz": "seyrek R16, maskesiz",
    "pg_son": "PG, R16, 1 tarama", "pg_teker": "PG, R16, 10 tarama, tekerlek",
    "seyrek1_r8_maskesiz": "seyrek R8, maskesiz", "pg_son_r8": "PG, R8, 1 tarama", "pg_teker_r8": "PG, R8, 10 tarama, tekerlek",
    "seyrek1_r4_maskesiz": "seyrek R4, maskesiz", "pg_son_r4": "PG, R4, 1 tarama", "pg_teker_r4": "PG, R4, 10 tarama, tekerlek",
    "seyrek_ideal_maskesiz": "seyrek I16, maskesiz", "pg_ideal": "PG, I16 (5 tarama, referans poz)",
    "pg_ideal_r8": "PG, I8 (5 tarama, referans poz)", "pg_ideal_r4": "PG, I4 (5 tarama, referans poz)",
    "pg_ideal_teker": "PG, 5 tarama, tekerlek pozu (aynı düğüm)",
    "icp_r16": "ICP, R16", "icp_r8": "ICP, R8", "icp_r4": "ICP, R4",
    "kamerasiz_r16": "kamerasız ICP+IMU+tekerlek, R16", "kamerasiz_r8": "kamerasız, R8", "kamerasiz_r4": "kamerasız, R4",
}
# (A, B, soru)
CIFTLER = [
    ("pg_son_r8", "seyrek1_maskesiz", "K1: PG R8 (1 tarama) ↔ seyrek R16"),
    ("pg_son_r8", "seyrek1", "K1: PG R8 (1 tarama) ↔ seyrek R16 maskeli"),
    ("pg_teker_r8", "seyrek1_maskesiz", "K1: PG R8 (10 tarama) ↔ seyrek R16"),
    ("pg_son_r8", "pg_son", "K1: PG R8 ↔ PG R16 (1 tarama)"),
    ("pg_teker_r8", "pg_teker", "K1: PG R8 ↔ PG R16 (10 tarama)"),
    ("pg_son", "seyrek_ideal_maskesiz", "K2: PG R16 (1 tarama) ↔ seyrek I16"),
    ("pg_teker", "seyrek_ideal_maskesiz", "K2: PG R16 (10 tarama) ↔ seyrek I16"),
    ("pg_son", "pg_ideal", "K2: PG R16 (1 tarama) ↔ PG I16"),
    ("pg_teker", "pg_ideal", "K2/poz: PG 10 tarama tekerlek ↔ PG I16"),
    ("pg_ideal_teker", "pg_ideal", "poz: aynı düğüm 5 tarama, tekerlek ↔ referans"),
    ("pg_teker_r8", "pg_ideal_r8", "poz: R8, 10 tarama tekerlek ↔ I8"),
    ("pg_teker_r4", "pg_ideal_r4", "poz: R4, 10 tarama tekerlek ↔ I4"),
    ("pg_son_r4", "pg_son", "K3: PG R4 ↔ R16 (1 tarama)"),
    ("pg_teker_r4", "pg_teker", "K3: PG R4 ↔ R16 (10 tarama)"),
    ("pg_son", "seyrek1_maskesiz", "K4: PG ↔ seyrek, R16"),
    ("pg_son_r8", "seyrek1_r8_maskesiz", "K4: PG ↔ seyrek, R8"),
    ("pg_son_r4", "seyrek1_r4_maskesiz", "K4: PG ↔ seyrek, R4"),
    ("pg_ideal", "seyrek_ideal_maskesiz", "K4: PG ↔ seyrek, I16"),
    ("pg_son", "zed", "başvuru: PG R16 1 tarama ↔ ZED"),
    ("pg_teker", "zed", "başvuru: PG R16 10 tarama ↔ ZED"),
    ("pg_ideal", "zed", "başvuru: PG I16 ↔ ZED"),
]
KAYIP_ESIK = 0.05
KARE_ESIK = 0.95  # kol poz sayısı / aynı koşudaki zed poz sayısı; altı geçersiz (B_5'teki aktarım kaybından sonra konuldu)
EN_AZ_KOSU = 5  # karar için en az koşu: 6 koşunun hepsi aynı işaretteyse işaret testi p = 0.03, 5'inde 0.06


def kosu(klasor, kollar):
    d = os.path.join(klasor, "degerlendirme")
    gps = bd.tum_oku(os.path.join(d, "gps_fix_odometry.tum"))
    sure = float(gps[-1, 0] - gps[0, 0])
    tam = {}
    f = os.path.join(d, "bolumler.csv")
    if os.path.isfile(f):
        for r in csv.DictReader(open(f)):
            if r["tur"] == "hepsi":
                tam[r["kol"]] = (float(r["ape_yatay"]), float(r["yol_orani"]))
    out = {}
    for kol in kollar:
        f = os.path.join(d, f"rtabmap_{kol}_odom.tum")
        if not os.path.isfile(f) or os.path.getsize(f) == 0:
            continue
        e = bd.tum_oku(f)
        if (~np.all(e[:, 1:4] == 0.0, axis=1)).sum() < 10:
            out[kol] = dict(kayip_bolum=None, kayip_sure_s=sure, ape=None, yol=None, rpe=None, _s=np.zeros(0, int))
            continue
        K = ro.kayiplar(e, gps)
        ks = float(sum(b - a for a, b, _, _ in K))
        r = ro.rpe(e, gps, K)
        a, y = tam.get(kol, (None, None))
        out[kol] = dict(kayip_bolum=len(K), kayip_sure_s=ks, kayip_pay=ks / sure,
                        ape=a if ks / sure <= KAYIP_ESIK else None, ape_ham=a, yol=y,
                        rpe=dict(n=r["n"], ot=r["oteleme_ort"], yon=r["yon_ort"]),
                        _s=r["_s"], _ot=r["_ot"], _yo=r["_yo"], n_poz=len(e))
    # Kare geçerliliği: PG kolunun poz sayısı aynı koşudaki zed'inkinin KARE_ESIK'inden azsa (aktarımda kare kaybı) kol bu
    # koşuda dışarıda. Seyrek kollar kendiliğinden gerçek zamandan yavaş (VO kare başına p90 ~135–180 ms): işaretlenir, atılmaz.
    if "zed" in out and out["zed"].get("n_poz"):
        nz = out["zed"]["n_poz"]
        for kol, v in out.items():
            if kol == "zed" or not v.get("n_poz"):
                continue
            v["kare_orani"] = v["n_poz"] / nz
            if v["kare_orani"] < KARE_ESIK and not kol.startswith("seyrek"):
                v.update(kare_eksik=True, ape=None, rpe=None, _s=np.zeros(0, int), _ot=np.zeros(0), _yo=np.zeros(0))
    return out


def ozetle(vals):
    v = [x for x in vals if x is not None]
    if not v:
        return None
    return dict(ort=float(np.mean(v)), en_az=float(np.min(v)), en_cok=float(np.max(v)), n=len(v))


def karar(f, mutlak_esik, goreli=None):
    """f: koşu başına A − B. goreli: B'nin değerleri (RPE için göreli fark)."""
    if len(f) == 0:
        return "veri yok"
    if len(f) < EN_AZ_KOSU:
        return f"az koşu (n={len(f)})"
    f = np.array(f)
    ayni = np.all(f < 0) or np.all(f > 0)
    if goreli is not None:
        rel = float(np.mean(f) / np.mean(goreli)) if np.mean(goreli) else 0.0
        if ayni and abs(rel) >= 0.10:
            return "A daha iyi" if rel < 0 else "B daha iyi"
        if not ayni and abs(rel) < 0.10:
            return "gürültü içinde"
        return "belirsiz"
    m = float(np.mean(f))
    if ayni and abs(m) >= mutlak_esik:
        return "A daha iyi" if m < 0 else "B daha iyi"
    if not ayni and abs(m) < 1.0:
        return "gürültü içinde"
    return "belirsiz"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gorsel", nargs="*", default=[])
    ap.add_argument("--lidar", nargs="*", default=[])
    ap.add_argument("--cikti", required=True)
    ap.add_argument("--baslik", default="")
    a = ap.parse_args()
    RG = {os.path.basename(os.path.normpath(k)): kosu(k, GORSEL) for k in a.gorsel}
    RL = {os.path.basename(os.path.normpath(k)): kosu(k, LIDAR) for k in a.lidar}
    tablo = {}
    for kollar, R in ((GORSEL, RG), (LIDAR, RL)):
        for kol in kollar:
            hepsi = [r[kol] for r in R.values() if kol in r]
            if not hepsi:
                continue
            rs = [x for x in hepsi if not x.get("kare_eksik")]  # geçersiz kol-koşular hiçbir sütuna girmez
            tablo[kol] = dict(
                n_kosu=len(rs), ape=ozetle([x["ape"] for x in rs]), ape_ham=ozetle([x.get("ape_ham") for x in rs]),
                yol=ozetle([x["yol"] for x in rs]),
                kayip_bolum=ozetle([x["kayip_bolum"] for x in rs]), kayip_sure_s=ozetle([x["kayip_sure_s"] for x in rs]),
                rpe_ot=ozetle([x["rpe"]["ot"] if x["rpe"] else None for x in rs]),
                rpe_yon=ozetle([x["rpe"]["yon"] if x["rpe"] else None for x in rs]),
                rpe_n=ozetle([x["rpe"]["n"] if x["rpe"] else None for x in rs]),
                ape_kosular=[x["ape"] for x in rs],
                kare_orani=ozetle([x.get("kare_orani") for x in hepsi]),
                kare_eksik=[ad for ad, r in R.items() if kol in r and r[kol].get("kare_eksik")])
    def rpe_ortak(x, y):
        """x ve y'nin ikisinin de geçerli olduğu bölümlerde ortalama RPE (öteleme, yön) ve bölüm sayısı."""
        if not (x["rpe"] and y["rpe"]):
            return None
        ort = sorted(set(x["_s"].tolist()) & set(y["_s"].tolist()))
        if len(ort) < 5:
            return None
        mx, my = np.isin(x["_s"], ort), np.isin(y["_s"], ort)
        return (float(x["_ot"][mx].mean()), float(x["_yo"][mx].mean()), float(y["_ot"][my].mean()),
                float(y["_yo"][my].mean()), len(ort))

    # Oturumlar arası eşleme: koşu adının sonundaki sıra numarası (…_A_3 ↔ …_B_3).
    def sira(ad):
        try:
            return int(ad.rsplit("_", 1)[1])
        except (ValueError, IndexError):
            return None

    ciftler = []
    for A_, B_, soru in CIFTLER:
        fa, fo, fy, fk, bo, by = [], [], [], [], [], []
        nseg = []
        tur = "eşli (aynı koşu)"
        ayni = [r for r in RG.values() if A_ in r and B_ in r]
        if ayni:
            for r in ayni:
                x, y = r[A_], r[B_]
                if x["ape"] is not None and y["ape"] is not None:
                    fa.append(x["ape"] - y["ape"])
                if not (x.get("kare_eksik") or y.get("kare_eksik")):
                    fk.append(x["kayip_sure_s"] - y["kayip_sure_s"])
                o = rpe_ortak(x, y)
                if o:
                    fo.append(o[0] - o[2]); fy.append(o[1] - o[3]); bo.append(o[2]); by.append(o[3]); nseg.append(o[4])
        else:
            # farklı oturumlar: her kol aynı koşudaki zed'e göre; fark = (A − zed)_A koşusu − (B − zed)_B koşusu
            tur = "oturumlar arası, zed'e göre (aynı sıra numarası)"
            ka = {sira(ad): r for ad, r in RG.items() if A_ in r and "zed" in r}
            kb = {sira(ad): r for ad, r in RG.items() if B_ in r and "zed" in r}
            for i in sorted(set(ka) & set(kb) - {None}):
                x, zx, y, zy = ka[i][A_], ka[i]["zed"], kb[i][B_], kb[i]["zed"]
                if None not in (x["ape"], zx["ape"], y["ape"], zy["ape"]):
                    fa.append((x["ape"] - zx["ape"]) - (y["ape"] - zy["ape"]))
                if not (x.get("kare_eksik") or y.get("kare_eksik")):
                    fk.append((x["kayip_sure_s"] - zx["kayip_sure_s"]) - (y["kayip_sure_s"] - zy["kayip_sure_s"]))
                o1, o2 = rpe_ortak(x, zx), rpe_ortak(y, zy)
                if o1 and o2:
                    fo.append((o1[0] - o1[2]) - (o2[0] - o2[2])); fy.append((o1[1] - o1[3]) - (o2[1] - o2[3]))
                    bo.append(o2[0]); by.append(o2[1]); nseg.append(min(o1[4], o2[4]))
        if not (fa or fo or fk):
            continue
        ciftler.append(dict(
            A=A_, B=B_, soru=soru, tur=tur,
            ape_fark=fa, ape_karar=karar(fa, 0.5) if fa else "APE yok (kayıp > %5)",
            ape_p=isaret_p(fa) if fa else None,
            rpe_ot_fark=fo, rpe_ot_karar=karar(fo, None, bo) if fo else "ortak bölüm yok",
            rpe_yon_fark=fy, rpe_yon_karar=karar(fy, None, by) if fy else "ortak bölüm yok",
            rpe_ot_B=float(np.mean(bo)) if bo else None, rpe_yon_B=float(np.mean(by)) if by else None,
            ortak_bolum=nseg, kayip_fark_s=fk))
    J = dict(gorsel_kosular=list(RG), lidar_kosular=list(RL), tablo=tablo, ciftler=ciftler)
    json.dump(J, open(a.cikti + ".json", "w"), indent=1, ensure_ascii=False)

    def f(o, k="ort", fmt="{:.2f}"):
        return "—" if o is None else fmt.format(o[k])

    def ar(o, fmt="{:.2f}"):
        return "—" if o is None else (fmt.format(o["ort"]) + (f" [{fmt.format(o['en_az'])}–{fmt.format(o['en_cok'])}]"
                                                              if o["n"] > 1 else ""))
    L = [f"# Çözünürlük deneyi özeti {a.baslik}".rstrip(), "",
         f"Görsel koşular: {', '.join(RG) or '—'}. LiDAR koşuları: {', '.join(RL) or '—'}.", "",
         "Ortalama [en az–en çok] koşular üstünden. APE: yatay, m; kayıp süresi koşunun %5'ini aşan kolda verilmez. "
         "RPE: 10 m'lik sıfırlamasız bölümlerde, kolun kendi geçerli bölümleri (kollar arası doğrudan karşılaştırma için "
         "aşağıdaki eşli tablo).", "",
         f"Kare oranı: kolun poz sayısı / aynı koşudaki zed'in poz sayısı. {KARE_ESIK:.0%}'in altındaki PG kolu o koşuda "
         "geçersiz (APE ve RPE'ye girmez; 'geçersiz' sütunu). Seyrek kollar gerçek zamandan yavaş, işaretlenmez.", "",
         "| Kol | Açıklama | Koşu | Yatay APE (m) | Yol oranı | İz kaybı (bölüm) | Kayıp süresi (s) | RPE öteleme (%) | RPE yön (°/10 m) | RPE bölüm | Kare oranı | Geçersiz |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for kol, t in tablo.items():
        L.append(f"| `{kol}` | {ACIKLAMA.get(kol, '')} | {t['n_kosu']} | {ar(t['ape'])} | {ar(t['yol'], '{:.3f}')} | "
                 f"{ar(t['kayip_bolum'], '{:.0f}')} | {ar(t['kayip_sure_s'], '{:.1f}')} | {ar(t['rpe_ot'])} | "
                 f"{ar(t['rpe_yon'])} | {f(t['rpe_n'], fmt='{:.0f}')} | {ar(t['kare_orani'], '{:.3f}')} | "
                 f"{', '.join(t['kare_eksik']) or '—'} |")
    L += ["", "## Eşli karşılaştırmalar (A − B, koşu başına; negatif = A daha iyi)", "",
          "Oturumlar arası çiftlerde (A ile B ayrı oturumda) fark, her kolun aynı koşudaki zed'e göre farkı üzerinden: "
          "(A − zed) − (B − zed), aynı sıra numaralı koşular eşlenir; RPE'de her kol zed'le ortak bölümlerinde.", "",
          "| Soru | A | B | APE farkı (m) | APE kararı | RPE öteleme farkı (puan) | karar | RPE yön farkı (°/10 m) | karar | ortak bölüm | kayıp süresi farkı (s) |",
          "|---|---|---|---|---|---|---|---|---|---|---|"]

    def fl(v, fmt="{:+.2f}"):
        return "—" if not v else ", ".join(fmt.format(x) for x in v) + f" (ort. {fmt.format(np.mean(v))})"
    for c in ciftler:
        L.append(f"| {c['soru']}{' (oturumlar arası)' if c['tur'].startswith('oturumlar') else ''} | `{c['A']}` | `{c['B']}` | {fl(c['ape_fark'])} | {c['ape_karar']} | {fl(c['rpe_ot_fark'])} | "
                 f"{c['rpe_ot_karar']} | {fl(c['rpe_yon_fark'])} | {c['rpe_yon_karar']} | "
                 f"{', '.join(map(str, c['ortak_bolum'])) or '—'} | {fl(c['kayip_fark_s'], '{:+.0f}')} |")
    open(a.cikti + ".md", "w").write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
