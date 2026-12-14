#!/usr/bin/env python3
"""C: mekanizma (C1–C3). Veri: results/h8/h1_varyant.npz (240 kare: 40 parça × 6 kare; h1_mekanizma.py ve sizinti_yamasi.py),
results/bisection_ozet.log (bisection koşuları)."""
import os
import re
import sys

import numpy as np
from matplotlib.lines import Line2D

import stil
from stil import INK, RENK, kaydet, plt

sys.path.insert(0, os.path.join(stil.KOK, "scripts", "pg_harness"))
from h8_ozet import KUT_A, medyan_hist  # noqa: E402

DEGISKEN = [("L", "PG default (LiDAR init)", RENK["pg"], "-", "s"),
            ("M", "Masked filter", stil.GRI1, "-", "o"),
            ("Z", "Nearest-ZED init", stil.GRI2, (0, (4, 1.5)), "D")]


def _medyan_ci(r, parca, rng, tekrar=300):
    """r: |göreli fark| örnekleri, parca: örneğin parçası (40 parça). Parçalarla bootstrap, histogramla medyan."""
    up, pi = np.unique(parca, return_inverse=True)
    b = np.clip(np.searchsorted(KUT_A, r, side="right") - 1, 0, len(KUT_A) - 2)
    H = np.zeros((len(up), len(KUT_A) - 1))
    np.add.at(H, (pi, b), 1)
    med = float(medyan_hist(H.sum(0), KUT_A))
    W = np.zeros((tekrar, len(up)))
    for i in range(tekrar):
        np.add.at(W[i], rng.integers(0, len(up), len(up)), 1)
    bs = medyan_hist(W @ H, KUT_A)
    return med, float(np.percentile(bs, 2.5)), float(np.percentile(bs, 97.5))


def c1():
    z = np.load(os.path.join(stil.KOK, "results", "h8", "h1_varyant.npz"))
    zed = z["px_zed"]
    parca = z["px_kare"] // 6
    rng = np.random.default_rng(0)
    kutu_b = [(0, 1), (1, 2), (2, 3), (3, 5), (5, 10), (10, 20), (20, 1e9)]
    kutu_l = [(-1, 0), (0, 1), (1, 3), (3, 5), (5, 10), (10, 20), (20, 1e9)]
    fig, axs = plt.subplots(1, 2, figsize=(stil.GENIS, 2.7), sharey=True, gridspec_kw=dict(wspace=0.08))
    sat = []
    for ax, (uz, kutu, xlab, et) in zip(axs, ((z["px_d_bos"], kutu_b, "Distance to the nearest ZED-invalid pixel (px)",
                                                ["0–1", "1–2", "2–3", "3–5", "5–10", "10–20", "> 20"]),
                                               (z["px_d_lid"], kutu_l, "Distance to the nearest LiDAR pixel (px)",
                                                ["LiDAR px", "0–1", "1–3", "3–5", "5–10", "10–20", "> 20"]))):
        xs = np.arange(len(kutu))
        for i, (k, ad, renk, ls, mk) in enumerate(DEGISKEN):
            with np.errstate(all="ignore"):
                r = np.abs(z[f"px_{k}"] - zed) / zed
            y, lo, hi = [], [], []
            for k0, k1 in kutu:
                sec = (uz == 0) if k0 < 0 else ((uz > k0) & (uz <= k1))
                sec &= np.isfinite(r)
                m, a, b = _medyan_ci(r[sec], parca[sec], rng)
                y.append(100 * m), lo.append(100 * a), hi.append(100 * b)
                sat.append(("hole" if kutu is kutu_b else "lidar", ad, f"{k0}-{k1:g}", round(100 * m, 2), round(100 * a, 2),
                            round(100 * b, 2), int(sec.sum())))
            dx = (i - 1) * 0.06
            ax.fill_between(xs + dx, lo, hi, color=renk, alpha=0.2, linewidth=0)
            ax.plot(xs + dx, y, color=renk, ls=ls, marker=mk, ms=3.5, label=ad)
        ax.set_xticks(xs)
        ax.set_xticklabels(et, fontsize=7)
        ax.set_xlabel(xlab)
        ax.set_ylim(0, None)
    axs[0].set_ylabel("Median |PG − ZED| / ZED (%)")
    axs[0].legend(loc="upper right", fontsize=7)
    axs[0].set_title("Hole leakage (ZED-valid published pixels)", fontsize=8)
    axs[1].set_title("LiDAR influence", fontsize=8)
    d = {(s_[0], s_[1], s_[2]): s_[3] for s_ in sat}
    kaydet(fig, "12_C1_leakage_vs_distance",
           "C1. ZED-geçerli yayın piksellerinde |PG − ZED| / ZED medyanı: solda en yakın ZED-geçersiz piksele (boşluğa), sağda en "
           "yakın LiDAR pikseline uzaklığa göre; varsayılan PG (LiDAR başlangıcı), yalnız maskeli süzgeç, yalnız en yakın ZED "
           "başlangıcı (öteki ayarlar varsayılan, LU = 10). Gölge %95 güven aralığı (40 parçayla bootstrap).",
           (f"Boşluğa 0–1 px uzaklıkta varsayılan PG ZED'den %{d[('hole', DEGISKEN[0][1], '0-1')]:.1f} ayrılırken iki düzeltmede "
            f"bu fark %{d[('hole', DEGISKEN[2][1], '0-1')]:.1f}–{d[('hole', DEGISKEN[1][1], '0-1')]:.1f} düzeyine iniyor; LiDAR'a "
            "yakın değişim üçünde de aynı kalıyor."),
           "results/h8/h1_varyant.npz: 240 kare (40 parça × 6), kare başına 20 000 ZED-geçerli yayın pikseli (4.8 milyon).")
    stil.tablo_yaz("C1_sizinti_uzaklik", ["eksen", "degisken", "kutu_px", "medyan_yuzde", "alt_95", "ust_95", "piksel"], sat)


def c2():
    z = np.load(os.path.join(stil.KOK, "results", "h8", "h1_varyant.npz"))
    zg = z["kp_zed_gecerli"]
    kp = z["kp_d_bos"][zg]
    px = z["px_d_bos"]
    kutu = [(0, 1), (1, 2), (2, 3), (3, 5), (5, 10), (10, 20), (20, 1e9)]
    et = ["≤ 1", "1–2", "2–3", "3–5", "5–10", "10–20", "> 20"]
    pk = np.array([((kp > a) & (kp <= b)).mean() for a, b in kutu])
    pp = np.array([((px > a) & (px <= b)).mean() for a, b in kutu])
    fig, ax = plt.subplots(figsize=(stil.TEK + 0.6, 2.5))
    xs = np.arange(len(kutu))
    w = 0.38
    ax.bar(xs - w / 2, 100 * pk, width=w * 0.92, color=RENK["pg"], label=f"ORB keypoints of the PG default arm (n = {len(kp):,})")
    ax.bar(xs + w / 2, 100 * pp, width=w * 0.92, color=stil.GRI3, label="all published ZED-valid pixels (sample)")
    ax.set_xticks(xs)
    ax.set_xticklabels(et)
    ax.set_xlabel("Distance to the nearest ZED-invalid pixel (px)")
    ax.set_ylabel("Share (%)")
    ax.grid(axis="x", visible=False)
    ax.legend(loc="upper right", fontsize=6.5)
    ic = float((~zg).mean())
    ax.set_ylim(0, 37)
    ax.text(0.98, 0.7, f"+ {100 * ic:.1f}% of all keypoints lie on\nZED-invalid LiDAR pixels (not shown)", transform=ax.transAxes,
            ha="right", fontsize=6.5, color=stil.INK2)
    hepsi = np.where(zg, z["kp_d_bos"], 0.0)
    kaydet(fig, "13_C2_keypoint_hole_distance",
           "C2. Varsayılan PG kolunun ORB noktalarının (RTAB-Map ayarları, maske = yayınlanan derinlik) en yakın ZED-geçersiz piksele "
           "uzaklığı, bütün ZED-geçerli yayın piksellerinin dağılımıyla karşılaştırma; 240 kare.",
           (f"Noktaların %{100 * (hepsi <= 2).mean():.0f} kadarı bir boşluğa ≤ 2 px uzaklıkta (ZED-geçerli piksellerde bu pay "
            f"%{100 * (px <= 2).mean():.0f}): köşe bulucu boşluk kenarlarını seçiyor ve sızıntı odometrinin kullandığı noktalara "
            "düşüyor."),
           "results/h8/h1_varyant.npz (240 kare; 411 821 nokta, 4.8 milyon piksel örneği).")
    stil.tablo_yaz("C2_nokta_bosluk_uzakligi", ["kutu_px", "nokta_payi", "piksel_payi"],
                   [(e, round(float(a), 4), round(float(b), 4)) for e, a, b in zip(et, pk, pp)] +
                   [("ZED-gecersiz LiDAR pikseli", round(ic, 4), "")])


def c3():
    sat = []
    for s in open(os.path.join(stil.KOK, "results", "bisection_ozet.log")):
        m = re.match(r"^(\S+)\s+(.+?)\s+\|.*\|\s+([\d.]+)/([\d.]+)\s+\|\s+([\d.]+)/([\d.]+)\s+\|", s)
        if m:
            sat.append(dict(kosu=m.group(1), acik=m.group(2).strip(), zy=float(m.group(3)), py=float(m.group(4)),
                            z3=float(m.group(5)), p3=float(m.group(6))))
    S = {s["kosu"]: s for s in sat}
    B = [S["imu_govde_1"], S["imu_govde_2"]]
    ciftler = [("none (thesis)", S["bis_A"], "only 3", [S["bis_d3"]]),
               ("4, 5, 7, 8", S["bis_d4578"], "3, 4, 5, 7, 8", [S["bis_d34578"]]),
               ("all except 3", S["bis_d1245678"], "all (default)", B)]
    fig, ax = plt.subplots(figsize=(stil.GENIS, 2.6))
    x = 0
    etiket, xs, farklar = [], [], []
    for ad0, s0, ad1, s1 in ciftler:
        for (ad, ss), dx in (((ad0, [s0]), 0), ((ad1, s1), 1)):
            for s in ss:
                ax.scatter(x + dx, s["py"], color=RENK["pg"], s=26, zorder=3, edgecolors="white", linewidths=0.8)
                ax.scatter(x + dx, s["p3"], facecolors="none", edgecolors=RENK["pg"], s=26, zorder=3, linewidths=1.0)
                ax.scatter(x + dx, s["zy"], color=RENK["zed"], marker="D", s=16, zorder=3, edgecolors="white", linewidths=0.6)
            etiket.append(ad)
            xs.append(x + dx)
        a = np.mean([s["py"] for s in [s0]])
        b = np.mean([s["py"] for s in s1])
        farklar.append(b - a)
        ax.annotate("", xy=(x + 0.86, b), xytext=(x + 0.14, a), arrowprops=dict(arrowstyle="->", color=INK, lw=0.8))
        ax.text(x + 0.6, (a + b) / 2, f"+ fix 3\n{b - a:+.3f}".replace("-", "−"), ha="left", va="center", fontsize=6.5,
                color=INK)
        x += 2.6
    s3 = S["bis_d345678"]
    ax.scatter(x, s3["py"], color=RENK["pg"], s=26, zorder=3, edgecolors="white", linewidths=0.8)
    ax.scatter(x, s3["p3"], facecolors="none", edgecolors=RENK["pg"], s=26, zorder=3, linewidths=1.0)
    ax.scatter(x, s3["zy"], color=RENK["zed"], marker="D", s=16, zorder=3, edgecolors="white", linewidths=0.6)
    etiket.append("3, 4, 5, 6, 7, 8")
    xs.append(x)
    ax.axhline(1.0, color=stil.AXIS, lw=0.8)
    ax.set_xticks(xs)
    ax.set_xticklabels(etiket, fontsize=7)
    ax.set_xlabel("PG fixes enabled (fix 3 = PG_HOLE_FILL=lidar: ZED-invalid pixels start from the nearest LiDAR pixel)")
    ax.set_ylabel("Path-length ratio (odometry / GPS)")
    ax.grid(axis="x", visible=False)
    h = [Line2D([], [], ls="", marker="o", color=RENK["pg"], ms=5, label="PG arm, horizontal"),
         Line2D([], [], ls="", marker="o", mfc="none", mec=RENK["pg"], ms=5, label="PG arm, 3D (no alignment)"),
         Line2D([], [], ls="", marker="D", color=RENK["zed"], ms=4, label="ZED arm, horizontal")]
    ax.legend(handles=h, loc="lower right", fontsize=6.5, ncol=3)
    ax.set_ylim(0.96, 1.06)
    kaydet(fig, "14_C3_bisection_path_ratio",
           "C3. 1–8. PG düzeltmelerinin bisection'ı: PG kolunun yatay (dolu) ve 3B (boş) yol oranı, ZED kolunun yatay yol oranı; "
           "oklar aynı düzeltme kümesine 3. düzeltmenin eklenmesi. IMU düzeltmesi açık, hız 1.0, her adım bir koşu ('all' 2 koşu).",
           ("3. düzeltme (PG_HOLE_FILL=lidar) eklendiği her çiftte PG kolunun yatay yol oranını artırıyor (" +
            ", ".join(f"{f:+.3f}" for f in farklar) + "), ZED kolu ise bütün koşularda 1.012–1.013'te kalıyor."),
           "results/bisection_ozet.log; koşular bis_A, bis_d3, bis_d4578, bis_d34578, bis_d1245678, bis_d345678, imu_govde_1/2 "
           "(n = 1 adım başına, varsayılan 2).")
    stil.tablo_yaz("C3_bisection", ["kosu", "acik_duzeltmeler", "zed_yatay", "pg_yatay", "zed_3b", "pg_3b"],
                   [(s["kosu"], s["acik"], s["zy"], s["py"], s["z3"], s["p3"]) for s in sat])


def main():
    stil.kur()
    c1()
    c2()
    c3()


if __name__ == "__main__":
    main()
