#!/usr/bin/env python3
"""F: özet tablo (Markdown ve CSV) ve results/sunum/INDEX.md (dizin.json'dan: dosya, Türkçe alt yazı, çıkarım, veri kaynağı).
Sayılar kaynaklardan yeniden okunur/hesaplanır: Aşama 1 kayıtları ve özet JSON'ları, Aşama 2 koşuları, yon_ayristir.json,
imu.npz, bisection_ozet.log, bolum_ozet.csv."""
import json
import os
import re
import sys

import numpy as np

import stil
import sekil_b
import sekil_e

sys.path.insert(0, os.path.join(stil.KOK, "scripts"))
from faz2_ozet import isaret_p, permutasyon_p  # noqa: E402

R_ = os.path.join(stil.KOK, "results")


def satirlar():
    S = []

    def ekle(bolum, olcu, deger, aralik, n, p, kaynak):
        S.append(dict(bolum=bolum, olcu=olcu, deger=deger, aralik=aralik, n=n, p=p, kaynak=kaynak))

    # --- Derinlik (Aşama 1, saklanan halkalar; sınama yarısı, düz bölümler, her 4. halka)
    Js = sekil_b.ozet_json("sinama/sinama_sinama.json")
    for sut, ad in (("H1s_nn", "LiDAR only (nearest, LU=1)"), ("H1s_M_a25_i5", "PG final"), ("H10_V0", "PG default"),
                    ("zed", "ZED"), ("H1s_ara", "linear interpolation (reference)")):
        v = sekil_b.deger(Js, "sinama", sut, "medyan_goreli")
        k = sekil_b.deger(Js, "sinama", sut, "kapsama")
        ekle("Depth (held-out rings, test half)", f"median |relative error|, {ad}", f"{100 * v[0]:.2f}%",
             f"[{100 * v[1]:.2f}, {100 * v[2]:.2f}]; coverage {100 * k[0]:.0f}%", "631 frames", "", "results/faz1/sinama")
    E = Js["eslestirilmis"]["sinama"]["ana"]["duz"]["H1s"]["hepsi"]["M_a25_i5"]
    ekle("Depth (held-out rings, test half)", "paired mean |error|, PG final − LiDAR only (same points)", f"{E[0]:+.3f} m",
         f"[{E[1]:+.3f}, {E[2]:+.3f}]; PG better at {100 * E[3]:.1f}% of points", f"{E[6]:,} points", "CI excludes 0",
         "results/faz1/sinama")
    for A, B, ad in (("H1s_M_a25_i5", "zed", "PG final − ZED"), ("H1s_M_a25_i5", "H10_V0", "PG final − PG default")):
        r = sekil_b._eslesik("sinama", [(A, B)], bolum="sinama")[0]
        ekle("Depth (held-out rings, test half)", f"paired mean |error|, {ad}", f"{r[2]:+.4f} m", f"[{r[3]:+.4f}, {r[4]:+.4f}]",
             f"{r[5]:,} points", "", "results/faz1/sinama")
    # --- Odometri (Aşama 2, 6 eşli koşu)
    J = {k: sekil_e.faz2_json(k)["kollar"] for k in sekil_e.F2}
    for kol, ad in (("seyrek1", "Sparse LiDAR LU=1"), ("seyrek10", "Sparse LiDAR LU=10")):
        c = [J[k][kol]["cokus_s"] for k in sekil_e.F2]
        y = [J[k][kol]["cokus_yol_m"] for k in sekil_e.F2]
        ekle("Odometry (Phase 2)", f"{ad}: track lost", "6/6 runs", f"at {np.mean(c):.1f} s, {np.mean(y):.1f} m (identical in all runs)",
             "6 runs", "", "results/faz2_*/degerlendirme/faz2.json")
    O = {k: sekil_e.faz2_json(k)["ortak"]["seyrek10"]["kollar"] for k in sekil_e.F2}
    for kol, ad in (("seyrek10", "Sparse LiDAR LU=10"), ("pg_son", "PG final"), ("zed", "ZED"), ("pg", "PG default")):
        v = [O[k][kol]["ape_yatay"] for k in sekil_e.F2]
        ekle("Odometry (Phase 2)", f"horizontal APE on the common 44 m (before LU=10 fails), {ad}", f"{np.mean(v):.3f} m",
             "replays identical: one effective observation", "6 runs", "", "faz2.json 'ortak'")
    V = {k: sekil_e.bolumler_csv(k) for k in sekil_e.F2}
    for kol, ad in (("pg_son", "PG final"), ("zed", "ZED"), ("pg", "PG default")):
        a = np.array([float(V[k][kol]["ape_yatay"]) for k in sekil_e.F2])
        r = np.array([float(V[k][kol]["yol_orani"]) for k in sekil_e.F2])
        ekle("Odometry (Phase 2)", f"full-run horizontal APE, {ad}", f"{a.mean():.2f} m", f"[{a.min():.2f}, {a.max():.2f}]",
             "6 runs", "", "bolumler.csv")
        ekle("Odometry (Phase 2)", f"horizontal path-length ratio, {ad}", f"{r.mean():.3f}", f"[{r.min():.3f}, {r.max():.3f}]",
             "6 runs", "", "bolumler.csv")
    for A, B in (("pg_son", "pg"), ("pg_son", "zed"), ("pg", "zed")):
        f = [float(V[k][A]["ape_yatay"]) - float(V[k][B]["ape_yatay"]) for k in sekil_e.F2]
        g = [abs(float(V[k][A]["yol_orani"]) - 1) - abs(float(V[k][B]["yol_orani"]) - 1) for k in sekil_e.F2]
        ad = {"pg_son": "PG final", "pg": "PG default", "zed": "ZED"}
        ekle("Odometry (Phase 2)", f"paired horizontal APE, {ad[A]} − {ad[B]}", f"{np.mean(f):+.2f} m",
             f"[{min(f):+.2f}, {max(f):+.2f}]; {ad[A]} better in {sum(x < 0 for x in f)}/6", "6 runs",
             f"sign {isaret_p(f):.3f} / perm {permutasyon_p(f):.3f}", "bolumler.csv")
        ekle("Odometry (Phase 2)", f"paired |path ratio − 1|, {ad[A]} − {ad[B]}", f"{np.mean(g):+.4f}",
             f"{ad[A]} closer to 1 in {sum(x < 0 for x in g)}/6", "6 runs", f"sign {isaret_p(g):.3f} / perm {permutasyon_p(g):.3f}",
             "bolumler.csv")
    Y = json.load(open(os.path.join(R_, "faz2", "yon_ayristir.json")))["kollar"]
    for kol, ad in (("pg_son", "PG final"), ("zed", "ZED"), ("pg", "PG default")):
        b = np.array([x["b"] for x in Y if x["kol"] == kol])
        se = np.array([x["b_se"] for x in Y if x["kol"] == kol])
        ekle("Odometry (Phase 2)", f"direction-independent heading error per U-turn (dphi = s·Γ + b), {ad}", f"{b.mean():+.2f}°/turn",
             f"[{b.min():+.2f}, {b.max():+.2f}]; within-run SE {se.mean():.2f}", "6 runs × 36 turns", "", "yon_ayristir.json")
    # --- IMU (H5)
    z = np.load(os.path.join(stil.VERI, "imu.npz"))
    f = (z["f_ara"] * z["n_ara"][:, None]).sum(0) / z["n_ara"].sum()
    aci = [float(np.degrees(np.arccos(np.clip((R @ f)[2] / np.linalg.norm(R @ f), -1, 1)))) for R in (z["R_eski"], z["R_yeni"])]
    g = np.degrees(z["gps_hiz"])
    rr = []
    for R in (z["R_eski"], z["R_yeni"]):
        wz = np.degrees((z["w_par"] @ R.T)[:, 2])
        ok = np.isfinite(wz) & np.isfinite(g)
        rr.append(float(np.corrcoef(g[ok], wz[ok])[0, 1]))
    ekle("IMU fix (H5)", "specific force while stationary: angle to +z, old → fixed", f"{aci[0]:.1f}° → {aci[1]:.1f}°", "",
         "2 stationary intervals", "", "imu.npz (input bag)")
    ekle("IMU fix (H5)", "gyro z (base_link) vs GPS yaw rate: correlation, old → fixed", f"{rr[0]:.3f} → {rr[1]:.3f}", "",
         f"{int(np.isfinite(g).sum())} segments", "", "imu.npz (input bag)")
    for kol, ad in (("zed", "ZED"), ("pg", "PG default")):
        e = [float(sekil_e.bolumler_csv(k)[kol]["ape_yatay"]) for k in ("tam_duz_1", "tam_duz_2", "tam_duz_3")]
        y = [float(sekil_e.bolumler_csv(k)[kol]["ape_yatay"]) for k in ("imu_govde_1", "imu_govde_2")]
        ekle("IMU fix (H5)", f"horizontal APE, {ad}: old chain → fixed", f"{np.mean(e):.2f} → {np.mean(y):.2f} m",
             "difference < 1 m with 3 and 2 runs: not interpreted", "3 + 2 runs", "", "tam_duz_1–3, imu_govde_1–2")
    # --- Bisection (H1)
    sat = {}
    for s in open(os.path.join(R_, "bisection_ozet.log")):
        # sekil_c.c3 ile aynı: art arda iki "zed/pg |" grubu = yatay ve 3B yol oranı; burada pg yatay
        m = re.match(r"^(\S+)\s+(.+?)\s+\|.*\|\s+([\d.]+)/([\d.]+)\s+\|\s+([\d.]+)/([\d.]+)\s+\|", s)
        if m:
            sat[m.group(1)] = float(m.group(4))
    B = np.mean([sat["imu_govde_1"], sat["imu_govde_2"]])
    for a, b, ad in (("bis_A", "bis_d3", "none → only 3"), ("bis_d4578", "bis_d34578", "{4,5,7,8} → +3"),
                     ("bis_d1245678", None, "all except 3 → all")):
        v1 = sat[b] if b else B
        ekle("Bisection (H1)", f"PG arm horizontal path ratio, adding fix 3 (PG_HOLE_FILL=lidar): {ad}",
             f"{sat[a]:.4f} → {v1:.4f} ({v1 - sat[a]:+.3f})", "", "1 run per step (all: 2)", "", "bisection_ozet.log")
    m1 = [float(sekil_e.bolumler_csv(k)["pg"]["yol_orani"]) for k in ("maskeli_1", "maskeli_2")]
    ekle("Bisection (H1)", "PG default + masked filter: horizontal path ratio (vs 1.0374 / 1.0373)",
         f"{m1[0]:.4f} / {m1[1]:.4f}", "drop 0.006 / 0.008: 'undecided' under the pre-set rule (≥ 0.010)", "2 runs",
         "perm 0.333 (minimum for 2 vs 2)", "maskeli_1–2, imu_govde_1–2")
    # --- ICP (sınırlılık)
    A = sekil_e._ozet_csv()
    f = [A[(k, "pg_derinlik")][0] - A[(k, "lidar")][0] for k in sekil_e.ICP_11]
    ekle("ICP (limitation)", "horizontal APE, ICP on PG depth − LiDAR ICP", f"{np.mean(f):+.2f} m",
         f"PG variant better in {sum(x < 0 for x in f)}/11", "11 runs", f"sign {isaret_p(f):.3f}", "bolum_ozet.csv")
    f = [A[(k, "d_eslesme")][0] - A[(k, "d_eslesme_kontrol")][0] for k in sekil_e.ESLESME_2]
    ekle("ICP (limitation)", "horizontal APE, raw scan + PG fill − raw scan (ICP)", f"{np.mean(f):+.2f} m",
         f"PG fill better in {sum(x < 0 for x in f)}/2", "2 runs", f"sign {isaret_p(f):.3f}", "bolum_ozet.csv")
    return S


def tablo_yaz(S):
    stil.tablo_yaz("F_ozet", ["bolum", "olcu", "deger", "aralik", "n", "p", "kaynak"],
                   [[s[k] for k in ("bolum", "olcu", "deger", "aralik", "n", "p", "kaynak")] for s in S])
    md = ["# F. Summary table (main numbers)", "",
          "Depth: held-out LiDAR rings (distance to held-out LiDAR, not ground truth), test half, straight segments, every 4th "
          "ring held out; 95% CIs from 10-frame block bootstrap. Odometry: 6 paired runs of the same recording (replays), "
          "two-sided exact sign test and exact permutation test (2^6 sign flips; minimum p = 0.031).", "",
          "| Section | Measure | Value | Range / CI | n | p | Source |", "|---|---|---|---|---|---|---|"]
    for s in S:
        md.append(f"| {s['bolum']} | {s['olcu']} | {s['deger']} | {s['aralik']} | {s['n']} | {s['p']} | {s['kaynak']} |")
    open(os.path.join(stil.SUNUM, "26_F_summary_table.md"), "w").write("\n".join(md) + "\n")
    return md


def dizin_yaz(md_f):
    kayit = json.load(open(stil.KAYIT))
    tab = sorted(f for f in os.listdir(stil.TABLO) if f.endswith(".csv"))
    L = ["# Sunum şekil paketi (results/sunum)", "",
         "Danışman toplantısı ve makale için. Bütün şekiller var olan sonuçlardan; yeni odometri koşusu yok. Kayıtlı olmayan "
         "derinlik görüntüleri ve noktaları PG harness'ıyla çevrimdışı yeniden üretildi (`scripts/sunum/kareler.py`, GPU, canlı "
         "düğümle bit bit aynı). Eksen ve lejantlar İngilizce; her şekil PNG (300 dpi) ve PDF.", "",
         "Renkler bütün şekillerde aynı: PG final mavi, PG default kırmızı, ZED su yeşili, seyrek LiDAR LU = 1 sarı (derinlik "
         "şekillerinde 'LiDAR only (nearest)'), seyrek LiDAR LU = 10 yeşil, LiDAR ICP mor, GPS-RTK siyah; doğrusal ara değer ve "
         "öteki değişkenler gri. Beşli renk takımı bütün çiftlerde renk körlüğüne göre doğrulandı. Derinlik: komşu tonlu "
         "sıralı rampa (yakın koyu, beyaz = derinlik yok); hata büyüklüğü turuncu; işaretli fark mavi ↔ gri ↔ kırmızı.", "",
         "Yeniden üretme (ana makinede, `scripts/sunum` içinde): `python3 sekil_a.py` … `sekil_e.py`, sonra `ozet_f.py`. "
         "Container'da çıkarılan veri: `kareler.py` (kareler), `konteyner_veri.py imu` ve `odom` (results/sunum/veri).", ""]
    for ad in sorted(kayit):
        k = kayit[ad]
        L += [f"## {ad}", "", f"- Dosya: `{ad}.png`, `{ad}.pdf`", f"- Alt yazı: {k['baslik']}", f"- Çıkarım: {k['cikarim']}",
              f"- Veri: {k['kaynak']}"]
        if k.get("notlar"):
            L.append(f"- Not: {k['notlar']}")
        L.append("")
    L += ["## 26_F_summary_table", "", "- Dosya: `26_F_summary_table.md`, `tablolar/F_ozet.csv`",
          "- Alt yazı: Derinlik (H8 düzeneği, Aşama 1), odometri (Aşama 2), IMU düzeltmesi, bisection ve ICP için ana sayılar, n ve "
          "p değerleriyle.", "- Çıkarım: tablo aşağıda.", "- Veri: satırlardaki kaynak sütunu.", ""] + md_f[2:] + ["",
          "## Tablolar (CSV, results/sunum/tablolar)", ""] + [f"- `{t}`" for t in tab] + [""]
    open(os.path.join(stil.SUNUM, "INDEX.md"), "w").write("\n".join(L))
    print("yazıldı: INDEX.md,", len(kayit), "şekil,", len(tab), "tablo")


def main():
    stil.kur()
    S = satirlar()
    md = tablo_yaz(S)
    dizin_yaz(md)


if __name__ == "__main__":
    main()
