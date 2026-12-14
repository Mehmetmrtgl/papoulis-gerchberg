#!/usr/bin/env python3
"""E: odometri (E1–E8). Aşama 2: faz2_1..6 (aynı koşuda 5 kol; IMU düzeltmesi açık, hız 1.0, Odom/ResetCountdown=0).
Temsilî koşu faz2_3 (üç izde kalan kolun yatay APE'si 6 koşu ortalamasına en yakın). E7–E8 önceki koşular (bolum_ozet.csv).
Veri: results/faz2_*/degerlendirme (TUM, bolumler.csv, bolum_listesi.csv, faz2.json), results/faz2/yon_ayristir.json,
results/sunum/veri/odom_faz2_3.npz (konteyner_veri.py odom), results/bolum_ozet.csv."""
import csv
import json
import math
import os
import sys

import numpy as np
from matplotlib.lines import Line2D

import stil
from stil import CIZGI, ETIKET, INK, ISARET, RENK, kaydet, plt

sys.path.insert(0, os.path.join(stil.KOK, "scripts"))
import bolum_degerlendir as bd  # noqa: E402

R_ = os.path.join(stil.KOK, "results")
F2 = [f"faz2_{i}" for i in range(1, 7)]
TEMSIL = "faz2_3"
IZDE = ["pg_son", "zed", "pg"]
SEYREK = ["seyrek1", "seyrek10"]


def isaret_p(farklar):
    f = [x for x in farklar if x != 0]
    n, k = len(f), sum(x > 0 for x in f)
    q = sum(math.comb(n, i) for i in range(0, min(k, n - k) + 1)) / 2 ** n
    return min(1.0, 2 * q)


def tum(kosu, kol):
    e = bd.tum_oku(os.path.join(R_, kosu, "degerlendirme", f"rtabmap_{kol}_odom.tum"))
    return e[~np.all(e[:, 1:4] == 0.0, axis=1)]


def gps(kosu):
    return bd.tum_oku(os.path.join(R_, kosu, "degerlendirme", "gps_fix_odometry.tum"))


def hizala(g, e, aralik=None):
    gg, ee = g, e
    if aralik is not None:
        gg = g[(g[:, 0] >= aralik[0]) & (g[:, 0] <= aralik[1])]
        ee = e[(e[:, 0] >= aralik[0]) & (e[:, 0] <= aralik[1])]
    i, j = bd.eslestir(gg[:, 0], ee[:, 0], 0.05)
    return bd.umeyama(ee[j, 1:4], gg[i, 1:4])


def uygula(T, e):
    R, t = T
    return (R @ e[:, 1:4].T).T + t


def faz2_json(kosu):
    return json.load(open(os.path.join(R_, kosu, "degerlendirme", "faz2.json")))


def bolumler_csv(kosu):
    return {r["kol"]: r for r in csv.DictReader(open(os.path.join(R_, kosu, "degerlendirme", "bolumler.csv")))
            if r["tur"] == "hepsi"}


def e1():
    g = gps(TEMSIL)
    J = faz2_json(TEMSIL)["kollar"]
    t0 = g[0, 0]
    cs = J["seyrek10"]["cokus_t"]
    T_ortak = hizala(g, tum(TEMSIL, "pg_son"), (t0, cs))
    fig = plt.figure(figsize=(stil.GENIS, 4.3))
    gs = fig.add_gridspec(2, 2, width_ratios=[0.42, 1], height_ratios=[1, 0.62], wspace=0.08, hspace=0.25, left=0.06,
                          right=0.99, top=0.94, bottom=0.08)
    ax = fig.add_subplot(gs[:, 0])
    az = fig.add_subplot(gs[0, 1])
    alej = fig.add_subplot(gs[1, 1])
    alej.axis("off")
    ax.plot(g[:, 1], g[:, 2], color=RENK["gps"], lw=1.6, label=ETIKET["gps"], zorder=1)
    P_tam = {}
    for kol in IZDE:
        e = tum(TEMSIL, kol)
        P_tam[kol] = uygula(hizala(g, e), e)
        ax.plot(P_tam[kol][:, 0], P_tam[kol][:, 1], color=RENK[kol], lw=0.8, ls=CIZGI[kol], label=ETIKET[kol], zorder=2)
    # yakınlaştırma: GPS yolunun ilk ~55 m'si; bütün kollar ortak bölümün dönüşümüyle (PG son, ilk 46 s)
    yol = np.r_[0, np.cumsum(np.hypot(np.diff(g[:, 1]), np.diff(g[:, 2])))]
    gz = g[yol <= 58]
    az.plot(gz[:, 1], gz[:, 2], color=RENK["gps"], lw=2.0, zorder=1)
    for kol in IZDE + SEYREK:
        e = tum(TEMSIL, kol)
        e = e[e[:, 0] <= gz[-1, 0]]
        P = uygula(T_ortak, e)
        az.plot(P[:, 0], P[:, 1], color=RENK[kol], lw=1.2 if kol in SEYREK else 1.0, ls=CIZGI[kol], zorder=3 if kol in SEYREK else 2)
        if kol in SEYREK:
            j = J[kol]
            son = P[np.searchsorted(e[:, 0], j["cokus_t"]) - 1] if len(P) else None
            if son is not None:
                for a in (ax, az):
                    a.scatter(son[0], son[1], marker="X", s=46 if a is az else 30, color=RENK[kol], edgecolors="white",
                              linewidths=0.8, zorder=5)
                az.annotate(f"{ETIKET[kol]}\ntrack lost at {j['cokus_s']:.1f} s ({j['cokus_yol_m']:.1f} m)", (son[0], son[1]),
                            xytext=(8, 10) if kol == "seyrek1" else (8, -18), textcoords="offset points", fontsize=6.5,
                            color=INK)
    for a in (ax, az):
        a.set_aspect("equal")
        a.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.set_title(f"Run {TEMSIL}, full sequence\n(1287 s, 1.5 km)", fontsize=8)
    az.set_title("First ~58 m (all arms, common alignment)", fontsize=8)
    pad = 4
    az.set_xlim(gz[:, 1].min() - pad, gz[:, 1].max() + pad)
    az.set_ylim(gz[:, 2].min() - pad, gz[:, 2].max() + pad)
    ax.add_patch(plt.Rectangle((gz[:, 1].min() - pad, gz[:, 2].min() - pad), np.ptp(gz[:, 1]) + 2 * pad,
                               np.ptp(gz[:, 2]) + 2 * pad, fill=False, ec=INK, lw=0.6))
    h = [Line2D([], [], color=RENK["gps"], lw=1.6, label=ETIKET["gps"])] + \
        [Line2D([], [], color=RENK[k], lw=1.1, ls=CIZGI[k], label=ETIKET[k]) for k in IZDE] + \
        [Line2D([], [], color=RENK[k], lw=1.1, ls=CIZGI[k], marker="X", ms=5, mec="white", label=ETIKET[k] + " (lost)")
         for k in SEYREK]
    alej.legend(handles=h, loc="center", ncol=2, fontsize=7, handlelength=2.6, frameon=False)
    A = bolumler_csv(TEMSIL)
    kaydet(fig, "18_E1_trajectories",
           f"E1. Temsilî koşuda ({TEMSIL}) yukarıdan yörüngeler: GPS-RTK ve izde kalan üç kol (her biri bütün koşuda SE(3) Umeyama "
           "ile hizalı, yatay izdüşüm). Sağda ilk ~58 m: bütün kollar aynı dönüşümle (PG son kolunun ilk 46 s'lik ortak bölümü) "
           "hizalı; × iz kaybı noktası.",
           (f"Seyrek LiDAR kolları dizinin başında izini kaybediyor (LU = 1 robot neredeyse kıpırdamadan, LU = 10 44 m sonra), "
            f"PG son, ZED ve varsayılan PG ise bütün diziyi izliyor (bu koşuda yatay APE {float(A['pg_son']['ape_yatay']):.2f} / "
            f"{float(A['zed']['ape_yatay']):.2f} / {float(A['pg']['ape_yatay']):.2f} m)."),
           f"{TEMSIL} (6 koşudan biri; seçim: üç izde kalan kolun APE'si ortalamaya en yakın).")


def e2():
    V = {k: bolumler_csv(k) for k in F2}
    fig, ax = plt.subplots(figsize=(stil.TEK + 0.4, 2.7))
    xs = {k: i for i, k in enumerate(IZDE)}
    sat = []
    for kosu in F2:
        y = [float(V[kosu][k]["ape_yatay"]) for k in IZDE]
        ax.plot(range(len(IZDE)), y, color=stil.GRI3, lw=0.8, zorder=1)
        for k, yy in zip(IZDE, y):
            ax.scatter(xs[k], yy, color=RENK[k], marker=ISARET[k], s=22, zorder=3, edgecolors="white", linewidths=0.6)
            sat.append((kosu, k, yy))
    for k in IZDE:
        m = np.mean([float(V[kk][k]["ape_yatay"]) for kk in F2])
        ax.hlines(m, xs[k] - 0.22, xs[k] + 0.22, color=INK, lw=1.4, zorder=4)
        ax.text(xs[k] + 0.26, m, f"{m:.2f}", va="center", fontsize=7, color=INK)
    ax.set_xticks(range(len(IZDE)))
    ax.set_xticklabels([ETIKET[k] for k in IZDE])
    ax.set_xlim(-0.5, len(IZDE) - 0.2)
    ax.set_ylabel("Horizontal APE (m)")
    ax.set_ylim(0, None)
    ax.grid(axis="x", visible=False)
    ax.text(0.02, 0.04, "Sparse LiDAR (LU=1, LU=10): track lost in 6/6 runs,\nno full-run APE", transform=ax.transAxes,
            fontsize=6.5, color=stil.INK2)
    f1 = [float(V[k]["pg_son"]["ape_yatay"]) - float(V[k]["pg"]["ape_yatay"]) for k in F2]
    f2 = [float(V[k]["pg_son"]["ape_yatay"]) - float(V[k]["zed"]["ape_yatay"]) for k in F2]
    kaydet(fig, "19_E2_ape_paired",
           "E2. Aşama 2'nin 6 koşusunda yatay APE; aynı koşunun kolları gri çizgiyle bağlı, kısa siyah çizgi ortalama.",
           (f"Varsayılan PG 6 koşunun hepsinde en düşük yatay APE'yi veriyor (PG son − varsayılan PG {np.mean(f1):+.2f} m, "
            f"işaret p = {isaret_p(f1):.3f}) ve PG son ZED'in biraz gerisinde kalıyor ({np.mean(f2):+.2f} m, "
            f"{sum(x > 0 for x in f2)}/6)."),
           "faz2_1..6 (bolumler.csv, 'hepsi' satırı), n = 6 eşli koşu.")
    stil.tablo_yaz("E2_yatay_ape", ["kosu", "kol", "yatay_ape_m"], sat)


def e3():
    g = gps(TEMSIL)
    yol = np.r_[0, np.cumsum(np.hypot(np.diff(g[:, 1]), np.diff(g[:, 2])))]
    fig, ax = plt.subplots(figsize=(stil.GENIS, 2.4))
    L = [r for r in csv.DictReader(open(os.path.join(R_, TEMSIL, "degerlendirme", "bolum_listesi.csv"))) if r["kol"] == "zed"]
    for r in L:
        if r["tur"] == "donus":
            a, b = (np.interp(float(r[x]) + g[0, 0], g[:, 0], yol) / 1000 for x in ("t_bas", "t_son"))
            ax.axvspan(a, b, color="#f2f2f2", lw=0, zorder=0)
    for kol in IZDE:
        e = tum(TEMSIL, kol)
        P = uygula(hizala(g, e), e)
        i, j = bd.eslestir(g[:, 0], e[:, 0], 0.05)
        h = np.hypot(P[j, 0] - g[i, 1], P[j, 1] - g[i, 2])
        ax.plot(yol[i] / 1000, h, color=RENK[kol], lw=0.9, ls=CIZGI[kol], label=f"{ETIKET[kol]} (APE {np.sqrt(np.mean(h ** 2)):.2f} m)")
    ax.set_xlabel("Distance along the GPS-RTK path (km); grey bands = turns")
    ax.set_ylabel("Horizontal error (m)")
    ax.set_xlim(0, yol[-1] / 1000)
    ax.set_ylim(0, None)
    ax.legend(loc="upper left", fontsize=6.5, ncol=3)
    kaydet(fig, "20_E3_ape_over_distance",
           f"E3. Temsilî koşuda ({TEMSIL}) yol boyunca yatay hata (bütün koşuda SE(3) hizalama sonrası); gri bantlar dönüşler.",
           "PG son ve ZED yol boyunca neredeyse aynı hata eğrisini izliyor, varsayılan PG'nin hatası ise koşunun ortasında " \
           "(0.4–1.1 km) belirgin düşük.",
           f"{TEMSIL}; dönüş bölümleri bolum_listesi.csv.")


def e4():
    z = np.load(os.path.join(stil.VERI, f"odom_{TEMSIL}.npz"))
    t0 = float(z["gps_t0"])
    J = faz2_json(TEMSIL)["kollar"]
    fig = plt.figure(figsize=(stil.GENIS, 3.6))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.6], wspace=0.12, hspace=0.14, left=0.08, right=0.99, top=0.93, bottom=0.2)
    kollar = SEYREK + IZDE
    for c, (bas, son, ozet) in enumerate(((0, 60, False), (0, 1290, True))):
        for r_, (sutun, ylab) in enumerate(((2, "Valid-depth keypoints / frame"), (3, "Inliers / frame"))):
            ax = fig.add_subplot(gs[r_, c])
            for kol in kollar:
                o = z[kol]
                t = o[:, 0] - t0
                y = o[:, sutun].astype(float)
                if sutun == 3:
                    y = np.where(o[:, 1] > 0, np.nan, y)          # iz kaybı: boşluk
                m = (t >= bas) & (t <= son)
                if ozet:
                    kut = np.floor(t[m] / 10).astype(int)
                    u = np.unique(kut)
                    tt = (u + 0.5) * 10
                    yy = np.array([np.median(y[m][kut == k]) if np.isfinite(y[m][kut == k]).mean() > 0.5 else np.nan
                                   for k in u])
                else:
                    tt, yy = t[m], y[m]
                ax.plot(tt, yy, color=RENK[kol], lw=0.9 if ozet else 0.7, ls=CIZGI[kol] if kol in IZDE else "-",
                        label=ETIKET[kol])
                if kol in SEYREK and bas <= J[kol]["cokus_s"] <= son:
                    ax.axvline(J[kol]["cokus_s"], color=RENK[kol], lw=0.8, ls=(0, (2, 2)))
            ax.set_yscale("log")
            if sutun == 2:
                ax.set_ylim(20, 3000)
            else:
                ax.axhline(10, color=INK, lw=0.7, ls=(0, (3, 2)))
                ax.text(son, 12.5, "Vis/MinInliers = 10 ", ha="right", va="bottom", fontsize=6, color=INK)
                ax.set_ylim(3, 3000)
            if r_ == 1:
                ax.set_xlabel("Time (s)" + ("; 10-s medians" if ozet else "; every frame"))
            else:
                ax.set_xticklabels([])
            if c == 0:
                ax.set_ylabel(ylab)
            ax.set_xlim(bas, son)
            if r_ == 0:
                ax.set_title("First 60 s" if not ozet else "Whole run", fontsize=8)
    h = [Line2D([], [], color=RENK[k], lw=1.2, ls=CIZGI[k] if k in IZDE else "-", label=ETIKET[k]) for k in kollar] + \
        [Line2D([], [], color=stil.GRI1, lw=0.8, ls=(0, (2, 2)), label="track lost (sparse arms)")]
    fig.legend(handles=h, loc="lower center", ncol=6, fontsize=6.5, bbox_to_anchor=(0.53, 0.0))
    kaydet(fig, "21_E4_keypoints_inliers",
           f"E4. Temsilî koşuda ({TEMSIL}) kare başına derinliği geçerli ORB noktası (log) ve inlier: solda ilk 60 s (her kare), "
           "sağda bütün koşu (10 s'lik medyanlar). Kesik dikey çizgiler seyrek kolların iz kaybı; yatay kesik çizgi RTAB-Map'in "
           "en az inlier eşiği. İz kaybındaki kareler çizilmedi (boşluk).",
           (f"Derinlik maskesiyle seyrek LiDAR'da kullanılabilir nokta 1–2 büyüklük basamağı az (LU = 1 "
            f"~{J['seyrek1']['ozellik_ort']:.0f}, LU = 10 ~{J['seyrek10']['ozellik_ort']:.0f}, PG ve ZED ~1700) ve inlier'lar eşiğin "
            f"yakınında dolaşıp robot hareket edince altına düşüyor (LU = 1 {J['seyrek1']['cokus_s']:.1f} s, LU = 10 "
            f"{J['seyrek10']['cokus_s']:.1f} s)."),
           f"{TEMSIL}, odom_info_lite (ODOM_BILGI=true); konteyner_veri.py odom.")


def e5():
    V = {k: bolumler_csv(k) for k in F2}
    fig, ax = plt.subplots(figsize=(stil.TEK + 0.4, 2.3))
    sat = []
    for i, k in enumerate(IZDE):
        y = np.array([float(V[kk][k]["yol_orani"]) for kk in F2])
        ax.hlines(i, y.min(), y.max(), color=RENK[k], lw=2.2)
        ax.scatter(y, [i] * len(y), color=RENK[k], marker=ISARET[k], s=18, zorder=3, edgecolors="white", linewidths=0.6)
        ax.text(y.max() + 0.0015, i, f"{y.mean():.3f} [{y.min():.3f}, {y.max():.3f}]", va="center", fontsize=7, color=INK)
        sat += [(kk, k, float(V[kk][k]["yol_orani"])) for kk in F2]
    ax.axvline(1.0, color=INK, lw=0.8)
    ax.text(1.0005, -0.45, "GPS-RTK", fontsize=6.5, color=INK, va="center")
    ax.set_yticks(range(len(IZDE)))
    ax.set_yticklabels([ETIKET[k] for k in IZDE])
    ax.set_ylim(len(IZDE) - 0.5, -0.7)
    ax.set_xlim(0.995, 1.06)
    ax.set_xlabel("Horizontal path-length ratio (odometry / GPS-RTK)")
    ax.grid(axis="y", visible=False)
    kaydet(fig, "22_E5_path_ratio",
           "E5. Aşama 2'nin 6 koşusunda yatay yol oranı: noktalar koşular, çubuk en az–en çok, sayı ortalama [en az, en çok].",
           (f"PG son yatay yol uzamasını yarıya indiriyor ({np.mean([float(V[k]['pg_son']['yol_orani']) for k in F2]):.3f}; "
            f"varsayılan PG {np.mean([float(V[k]['pg']['yol_orani']) for k in F2]):.3f}, 6/6) ve ZED'e "
            f"({np.mean([float(V[k]['zed']['yol_orani']) for k in F2]):.3f}) yaklaşıyor."),
           "faz2_1..6 (bolumler.csv), n = 6. Seyrek kolların tam koşu değeri yok (ortak 44 m'de LU = 10: 1.013).")
    stil.tablo_yaz("E5_yol_orani", ["kosu", "kol", "yatay_yol_orani"], sat)


def e6():
    Y = json.load(open(os.path.join(R_, "faz2", "yon_ayristir.json")))["kollar"]
    fig = plt.figure(figsize=(stil.GENIS, 2.75))
    gs = fig.add_gridspec(1, 2, width_ratios=[1, 1.45], wspace=0.25, left=0.08, right=0.99, top=0.9, bottom=0.17)
    a1 = fig.add_subplot(gs[0, 0])
    a2 = fig.add_subplot(gs[0, 1])
    turler = [("ort_sol", "Left U-turns\n(17 per run)"), ("ort_sag", "Right U-turns\n(17 per run)"), ("ort_duz", "Straights\n(37 per run)")]
    sat = []
    for i, (alan, ad) in enumerate(turler):
        for j, kol in enumerate(IZDE):
            v = np.array([x[alan] for x in Y if x["kol"] == kol])
            xx = i + (j - 1) * 0.22
            a1.scatter([xx] * len(v), v, color=RENK[kol], marker=ISARET[kol], s=12, alpha=0.75, linewidths=0, zorder=3)
            a1.hlines(v.mean(), xx - 0.09, xx + 0.09, color=INK, lw=1.2, zorder=4)
            sat.append((ad.replace("\n", " "), kol, round(float(v.mean()), 3), round(float(v.min()), 3), round(float(v.max()), 3)))
    a1.axhline(0, color=stil.AXIS, lw=0.8)
    a1.set_xticks(range(3))
    a1.set_xticklabels([t[1] for t in turler], fontsize=7)
    a1.set_ylabel("Mean heading error per segment (°)\n+ = counter-clockwise")
    a1.grid(axis="x", visible=False)
    a1.set_title("Per-segment heading error (6 runs)", fontsize=8)
    for kol in IZDE:
        for x in [x for x in Y if x["kol"] == kol]:
            b = x["bolumler"]
            mesafe = np.cumsum([bb["yol"] for bb in b]) / 1000
            phi = np.cumsum([bb["dphi"] for bb in b])
            temsil = x["kosu"] == TEMSIL
            a2.step(np.r_[0, mesafe], np.r_[0, phi], where="post", color=RENK[kol], lw=1.2 if temsil else 0.5,
                    alpha=1.0 if temsil else 0.35, ls=CIZGI[kol] if temsil else "-")
    x0 = [x for x in Y if x["kol"] == "zed" and x["kosu"] == TEMSIL][0]["bolumler"]
    m = np.cumsum([bb["yol"] for bb in x0]) / 1000
    for bb, mm in zip(x0, m):
        if bb["tur"] in ("sol", "sag"):
            a2.text(mm - bb["yol"] / 2000, 1.0, "L" if bb["tur"] == "sol" else "R", transform=a2.get_xaxis_transform(),
                    ha="center", va="top", fontsize=4.5, color=stil.INK2)
    a2.axhline(0, color=stil.AXIS, lw=0.8)
    a2.set_xlabel("Distance along the GPS-RTK path (km)")
    a2.set_ylabel("Cumulative heading error (°)")
    a2.set_title(f"Accumulated heading error (thick: {TEMSIL}; thin: other runs)", fontsize=8)
    h = [Line2D([], [], color=RENK[k], marker=ISARET[k], ls=CIZGI[k], lw=1.2, ms=4, label=ETIKET[k]) for k in IZDE]
    a2.legend(handles=h, loc="upper left", fontsize=6.5)
    kaydet(fig, "23_E6_heading_error",
           "E6. Solda bölüm başına ortalama yön hatası: sol U dönüşleri, sağ U dönüşleri ve düzler (6 koşu; kısa çizgi ortalama). "
           "Sağda yol boyunca biriken yön hatası (bölüm sonlarında); üstteki L/R harfleri U dönüşlerinin yönü (sırayla). Son "
           "düz bölümde (son 35 m) bazı koşularda büyük negatif yön hatası var (ör. faz2_3'te PG son −17°, ZED −9.5°); E1'de "
           "yörüngelerin sonda sapması.",
           "PG son ve ZED, hepsi tarlanın aynı ucunda olan sol U dönüşlerinde ~1° fazla dönüp 17 dönüşte +15–17° " \
           "biriktiriyor; varsayılan PG ise iki yönde de az dönüyor ve sırayla değişen dönüşlerde hatası götürüşüyor.",
           "results/faz2/yon_ayristir.json (scripts/yon_ayristir.py; bölümler bolum_degerlendir.py'ninki), 6 koşu.")
    stil.tablo_yaz("E6_yon_hatasi", ["bolum_turu", "kol", "ortalama_derece", "en_az", "en_cok"], sat)


GORSEL_11 = [f"tam_duz_{i}" for i in (1, 2, 3)] + ["tam_icp_1", "tam_icp_2"] + [f"tam_pgbulut_{i}" for i in (1, 2, 3)] + \
    ["tam_deney_1", "eslesme_tam_1", "eslesme_tam_2"]
ICP_11 = ["tam_icp_1", "tam_icp_2"] + [f"tam_ofset_{i}" for i in (1, 2, 3)] + [f"tam_pgbulut_{i}" for i in (1, 2, 3)] + \
    ["tam_deney_1", "eslesme_tam_1", "eslesme_tam_2"]
ESLESME_2 = ["eslesme_tam_1", "eslesme_tam_2"]


def _ozet_csv():
    R = [r for r in csv.DictReader(open(os.path.join(R_, "bolum_ozet.csv"))) if r["tur"] == "hepsi"]
    return {(r["kosu"], r["kol"]): (float(r["ape_yatay"]), float(r["ape_dikey"])) for r in R}


E7_KOLLAR = [("zed", "ZED (visual)", RENK["zed"], "D", "full", GORSEL_11),
             ("pg", "PG default (visual)", RENK["pg"], "s", "full", GORSEL_11),
             ("lidar", "LiDAR ICP", RENK["lidar_icp"], "P", "full", ICP_11),
             ("pg_derinlik", "ICP on PG depth cloud", RENK["lidar_icp"], "P", "none", ICP_11),
             ("d_eslesme_kontrol", "ICP, raw scan (control)", stil.GRI2, "o", "full", ESLESME_2),
             ("d_eslesme", "ICP, raw scan + PG fill", stil.GRI1, "o", "full", ESLESME_2)]


def _fark(A, kos, a, b, bilesen):
    """Aynı koşularda a − b (bilesen 0 yatay, 1 dikey): ortalama ve a'nın daha iyi olduğu koşu sayısı."""
    f = np.array([A[(k, a)][bilesen] - A[(k, b)][bilesen] for k in kos])
    return float(f.mean()), int((f < 0).sum())


def e7():
    A = _ozet_csv()
    fig, axs = plt.subplots(1, 2, figsize=(stil.GENIS, 2.6), sharey=True, gridspec_kw=dict(wspace=0.06))
    sat = []
    for c, (ax, ad) in enumerate(zip(axs, ("Horizontal APE (m)", "Vertical APE (m)"))):
        for i, (kol, et, renk, mk, dolgu, kos) in enumerate(E7_KOLLAR):
            v = np.array([A[(k, kol)][c] for k in kos])
            ax.scatter(v, [i] * len(v), color=renk if dolgu == "full" else "none", edgecolors=renk, marker=mk, s=18,
                       linewidths=0.9, zorder=3, alpha=0.85)
            ax.vlines(v.mean(), i - 0.3, i + 0.3, color=INK, lw=1.3, zorder=4)
            ax.text(v.max() + 0.4, i, f"{v.mean():.2f} (n={len(v)})", va="center", fontsize=6.5, color=INK)
            sat.append((et, "yatay" if c == 0 else "dikey", round(float(v.mean()), 3), round(float(v.min()), 3),
                        round(float(v.max()), 3), len(v)))
        ax.set_xlabel(ad)
        ax.set_xlim(0, None)
        ax.grid(axis="y", visible=False)
    axs[0].set_yticks(range(len(E7_KOLLAR)))
    axs[0].set_yticklabels([k[1] for k in E7_KOLLAR], fontsize=7)
    axs[0].set_ylim(len(E7_KOLLAR) - 0.5, -0.5)
    axs[0].set_xlim(0, 23)
    axs[1].set_xlim(0, 15)
    kaydet(fig, "24_E7_t6_decomposition",
           "E7. Önceki koşularda (eski IMU zinciri, PG 1–8 açık) yatay ve dikey APE: görsel kollar (11 koşu), ICP kolları (11 koşu), "
           "eşleşme deneyi (2 koşu); noktalar koşular, dikey çizgi ortalama. APE² = yatay² + dikey².",
           (f"Görsel kollarda varsayılan PG'nin toplam APE'deki üstünlüğü dikeyden geliyor (pg − zed dikey "
            f"{_fark(A, GORSEL_11, 'pg', 'zed', 1)[0]:+.2f} m, {_fark(A, GORSEL_11, 'pg', 'zed', 1)[1]}/11; yatay "
            f"{_fark(A, GORSEL_11, 'pg', 'zed', 0)[0]:+.2f} m, {_fark(A, GORSEL_11, 'pg', 'zed', 0)[1]}/11), ICP kollarında ise hata "
            "yatayda büyük.").replace("-", "−"),
           "results/bolum_ozet.csv (bolum_degerlendir.py); görsel: tam_duz_1–3, tam_icp_1–2, tam_pgbulut_1–3, tam_deney_1, "
           "eslesme_tam_1–2; ICP: tam_icp_1–2, tam_ofset_1–3, tam_pgbulut_1–3, tam_deney_1, eslesme_tam_1–2. son_ozet.md §1'in "
           "8 koşuluk tablosu bu 11 görsel koşudan tam_duz_1–3 çıkarılmış hali.")
    stil.tablo_yaz("E7_yatay_dikey", ["kol", "bilesen", "ortalama_m", "en_az", "en_cok", "n"], sat)


def e8():
    A = _ozet_csv()
    fig, ax = plt.subplots(figsize=(stil.TEK + 0.5, 2.7))
    ciftler = [(("lidar", "LiDAR ICP", RENK["lidar_icp"], "full"), ("pg_derinlik", "ICP on\nPG depth", RENK["lidar_icp"], "none"),
                ICP_11, 0), (("d_eslesme_kontrol", "Raw scan\n(control)", stil.GRI2, "full"),
                             ("d_eslesme", "Raw scan\n+ PG fill", stil.GRI1, "full"), ESLESME_2, 2.6)]
    sat = []
    et, xs = [], []
    for (a, b, kos, x0) in ciftler:
        va = np.array([A[(k, a[0])][0] for k in kos])
        vb = np.array([A[(k, b[0])][0] for k in kos])
        for y1, y2 in zip(va, vb):
            ax.plot([x0, x0 + 1], [y1, y2], color=stil.GRI3, lw=0.8, zorder=1)
        for (kol, ad, renk, dolgu), v, x in ((a, va, x0), (b, vb, x0 + 1)):
            ax.scatter([x] * len(v), v, color=renk if dolgu == "full" else "white", edgecolors=renk, s=22, zorder=3,
                       linewidths=0.9)
            ax.hlines(v.mean(), x - 0.18, x + 0.18, color=INK, lw=1.3, zorder=4)
            et.append(ad)
            xs.append(x)
        f = vb - va
        ax.text(x0 + 0.5, max(va.max(), vb.max()) + 1.2,
                f"{f.mean():+.2f} m; PG variant better\nin {int((f < 0).sum())}/{len(f)} runs, sign test p = {isaret_p(list(f)):.3f}"
                .replace("-", "−"),
                ha="center", fontsize=6.5, color=INK)
        sat.append((b[1].replace("\n", " ") + " − " + a[1].replace("\n", " "), round(float(f.mean()), 3), int((f < 0).sum()),
                    len(f), round(isaret_p(list(f)), 4)))
    ax.set_xticks(xs)
    ax.set_xticklabels(et, fontsize=7)
    ax.set_ylabel("Horizontal APE (m)")
    ax.set_ylim(0, None)
    ax.grid(axis="x", visible=False)
    kaydet(fig, "25_E8_icp_arms",
           "E8. ICP kolları (sınırlılık): LiDAR ICP ile PG derinlik bulutundan ICP (11 eşli koşu) ve ham tarama ile ham tarama + PG "
           "dolgusu (2 eşli koşu); aynı koşunun kolları gri çizgiyle bağlı.",
           (f"PG dolgusu ICP'yi kötüleştiriyor: PG derinliğiyle ICP, LiDAR ICP'den ortalama {sat[0][1]:.2f} m kötü (11 koşunun "
            f"{sat[0][2]} tanesinde iyi, işaret p = {sat[0][4]:.3f}) ve ham taramaya PG dolgusu eklemek {sat[1][1]:.2f} m "
            f"kötüleştiriyor ({sat[1][3]}/{sat[1][3]})."),
           "results/bolum_ozet.csv; ICP: tam_icp_1–2, tam_ofset_1–3, tam_pgbulut_1–3, tam_deney_1, eslesme_tam_1–2; eşleşme: "
           "eslesme_tam_1–2.")
    stil.tablo_yaz("E8_icp", ["karsilastirma", "ortalama_fark_m", "daha_iyi", "n", "isaret_p"], sat)


def main():
    stil.kur()
    e1()
    e2()
    e3()
    e4()
    e5()
    e6()
    e7()
    e8()


if __name__ == "__main__":
    main()
