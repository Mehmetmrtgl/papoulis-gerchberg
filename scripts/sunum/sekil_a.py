#!/usr/bin/env python3
"""A: derinlik görselleri (A1–A5). Veri: results/sunum/veri/kare_*.npz (kareler.py, PG harness'ı, çevrimdışı)."""
import os

import numpy as np
from matplotlib.colors import Normalize
from matplotlib.lines import Line2D
from scipy import ndimage

import stil
from stil import INK, RENK, kaydet, plt

KARELER = [("Straight row", 699), ("U-turn", 791), ("Close range, edge-rich", 979), ("Far range", 1151)]


def yukle(t):
    return dict(np.load(os.path.join(stil.VERI, f"kare_{t:04d}.npz")))


def soluk(ax, z, guc=0.55):
    """Arka plan: gri tonlu, kontrastı azaltılmış görüntü."""
    g = z["rgb"].mean(axis=2) / 255.0
    ax.imshow(1 - guc + guc * g, cmap="gray", vmin=0, vmax=1, interpolation="bilinear")
    stil.bos_eksen(ax)


def a1():
    fig = plt.figure(figsize=(stil.GENIS, 3.55))
    gs = fig.add_gridspec(len(KARELER), 6, width_ratios=[1, 1, 1, 1, 1, 0.05], wspace=0.04, hspace=0.06,
                          left=0.085, right=0.94, top=0.93, bottom=0.02)
    sutun = ["RGB", "ZED depth", "Sparse LiDAR (LU=1)", "PG default", "PG final"]
    im = None
    zaman = []
    for i, (ad, t) in enumerate(KARELER):
        z = yukle(t)
        zaman.append(f"{ad.lower()} t = {float(z['t']):.1f} s")
        for j in range(5):
            ax = fig.add_subplot(gs[i, j])
            if j == 0:
                ax.imshow(z["rgb"], interpolation="bilinear")
                stil.bos_eksen(ax)
                ax.text(-0.04, 0.5, f"{ad}\nt = {float(z['t']):.1f} s", transform=ax.transAxes, ha="right", va="center",
                        fontsize=7, color=INK)
            else:
                D = {1: z["zed"], 2: stil.genislet(z["lid1"], 1), 3: z["pg_def"], 4: z["pg_son"]}[j]
                im = stil.derinlik_goster(ax, D)
            if i == 0:
                ax.set_title(sutun[j], fontsize=7.5, loc="center", color=INK, fontweight="bold")
    cax = fig.add_subplot(gs[:, 5])
    stil.derinlik_renk_cubugu(fig, im, cax)
    kaydet(fig, "01_A1_depth_panels",
           "A1. Dört temsilî karede RGB, ZED derinliği, seyrek LiDAR izdüşümü (LU = 1), varsayılan PG ve son PG; aynı renk ölçeği "
           "(logaritmik 1–25 m, beyaz = derinlik yok). Seyrek LiDAR pikselleri yalnız görünürlük için 3×3 büyütüldü. Kareler: "
           + "; ".join(zaman) + " (kayıt başından).",
           "Seyrek LiDAR görüntünün çok küçük bir payını kaplarken iki PG de ZED'in geçerli olduğu her yeri dolduruyor ve ZED'in " \
           "ölçmediği bölgelerde yalnız LiDAR piksellerini yayınlıyor.",
           "Giriş kaydı 01_13B_Jackal, 4 kare (Aşama 1 sınama yarısının kare kuralı: saniyenin ilk ZED karesi); PG harness'ı GPU'da "
           "(canlı düğümle bit bit aynı). Kare seçimi: sınama yarısında düz bölümlerde medyan LiDAR derinliği ve yakın kenar sayısı "
           "medyana en yakın kare (düz sıra), süresi medyan olan U dönüşünün ortası, görüntünün üst yarısında 4 m'den yakın LiDAR "
           "noktası en çok olan ilk 5 adaydan ağaçların iki yanda yakın olduğu kare (yakın), medyan LiDAR derinliği en büyük kare (uzak).")


def _fark(P, Z):
    with np.errstate(all="ignore"):
        f = 100 * (P - Z) / Z
    gec = np.isfinite(Z) & (Z > 0) & np.isfinite(P)
    return np.where(gec, f, np.nan)


def a2():
    satirlar = (("pg_def", "PG default − ZED"), ("pg_m10", "PG default, masked\nfilter only − ZED"), ("pg_son", "PG final − ZED"))
    fig = plt.figure(figsize=(stil.GENIS, 3.45))
    gs = fig.add_gridspec(len(satirlar), len(KARELER) + 1, width_ratios=[1] * len(KARELER) + [0.045], wspace=0.04, hspace=0.08,
                          left=0.1, right=0.93, top=0.93, bottom=0.02)
    norm = Normalize(-15, 15)
    im = None
    ozet = []
    for j, (ad, t) in enumerate(KARELER):
        z = yukle(t)
        zv = np.isfinite(z["zed"]) & (z["zed"] > 0)
        bos = ~zv
        yakin = zv & (z["d_bos"].astype(np.float32) <= 3)
        lidar = np.isfinite(z["lid10"]) | np.isfinite(z["lid1"])
        for i, (anah, sat) in enumerate(satirlar):
            ax = fig.add_subplot(gs[i, j])
            F = _fark(z[anah], z["zed"])
            im = ax.imshow(F, cmap=stil.FARK_CMAP, norm=norm, interpolation="nearest")
            ax.contour(bos.astype(float), levels=[0.5], colors=[stil.GRI1], linewidths=0.15)
            stil.bos_eksen(ax)
            if i == 0:
                ax.set_title(f"{ad}, t = {float(z['t']):.0f} s", fontsize=7, loc="center", color=INK, fontweight="bold")
            if j == 0:
                ax.text(-0.04, 0.5, sat, transform=ax.transAxes, ha="right", va="center", fontsize=7, color=INK)
            # LiDAR piksellerinden uzak (> 3 px) olanlarda: yalnız boşluk sızıntısı
            uzak_l = ~ndimage.binary_dilation(lidar, iterations=3)
            ozet.append((ad, sat.replace("\n", " "), float(np.nanmedian(np.abs(F[yakin & uzak_l]))),
                         float(np.nanmedian(np.abs(F[zv & ~yakin & uzak_l])))))
    cax = fig.add_subplot(gs[:, -1])
    cb = fig.colorbar(im, cax=cax, extend="both")
    cb.set_label("(PG − ZED) / ZED (%)", color=stil.INK2)
    cb.outline.set_visible(False)
    cb.ax.tick_params(labelsize=7)
    d = {(a, s_): (y, u) for a, s_, y, u in ozet}
    med = {s_.replace("\n", " "): np.median([d[(a, s_.replace("\n", " "))][0] for a, _ in KARELER]) for _, s_ in satirlar}
    adlar = [s_.replace("\n", " ") for _, s_ in satirlar]
    kaydet(fig, "02_A2_difference_maps",
           "A2. Aynı karelerde (PG − ZED)/ZED farkı: üstte varsayılan PG, ortada yalnız maskeli süzgeç eklenmiş varsayılan PG (LU = 10, "
           "öteki ayarlar aynı), altta son PG (LU = 1, maskeli süzgeç, ZED ağırlığı 0.25, 5 yineleme). Gri çizgiler ZED'in ölçmediği "
           "bölgelerin sınırı (içleri beyaz: ZED başvurusu yok). Renk ±%15'te doyuyor.",
           (f"Boşluğa ≤ 3 px ve LiDAR'dan > 3 px uzak ZED-geçerli piksellerde |PG − ZED|/ZED medyanı varsayılan PG'de "
            f"%{med[adlar[0]]:.1f}, yalnız maskeli süzgeçle %{med[adlar[1]]:.1f}, son PG'de %{med[adlar[2]]:.1f}: sızıntıyı maskeli "
            "süzgeç kaldırıyor, son PG'de kalan ince çizgiler LiDAR pikselleri (PG = LiDAR)."),
           "A1'in 4 karesi (kareler.py, PG harness'ı).")
    stil.tablo_yaz("A2_sizinti_kare", ["kare", "satir", "medyan_mutlak_fark_bosluga_le3px_lidara_gt3px_yuzde",
                                       "medyan_mutlak_fark_bosluga_gt3px_lidara_gt3px_yuzde"],
                   [(a, s_, round(y, 3), round(u, 3)) for a, s_, y, u in ozet])


def gokyuzu(z):
    """Gökyüzü pikselleri (mavi baskın, parlak, görüntünün üst kısmı), kenardan 3 px içerisi."""
    rgb = z["rgb"].astype(int)
    r, b = rgb[..., 0], rgb[..., 2]
    g = (b > r + 40) & (b > 110)
    g[400:] = False
    g = ndimage.binary_opening(g, iterations=2)
    return ndimage.binary_erosion(g, iterations=3)


def _gok_payi(t):
    """Karedeki LU = 1 ve LU = 10 (sınırsız) noktalarının gökyüzü piksellerine düşen payı."""
    z = yukle(t)
    gk = gokyuzu(z)
    return {a: float(gk[z[f"{a}_v"].astype(int), z[f"{a}_u"].astype(int)].mean()) for a in ("lu1", "lu10s")}


def a3():
    t = 791
    z = yukle(t)
    gk = gokyuzu(z)
    pay = {}
    for anah in ("lu1", "lu10s"):
        u, v = z[f"{anah}_u"].astype(int), z[f"{anah}_v"].astype(int)
        pay[anah] = float(gk[v, u].mean())
    # yakınlaştırma: LU = 10 noktalarının gökyüzüne en yoğun düştüğü bölge
    kw, kh = 300, 170
    u, v = z["lu10s_u"].astype(int), z["lu10s_v"].astype(int)
    yog = np.zeros(gk.shape)
    np.add.at(yog, (v[gk[v, u]], u[gk[v, u]]), 1)
    yog = ndimage.uniform_filter(yog, size=(kh, kw))
    yog[:kh // 2] = yog[-kh // 2:] = 0
    yog[:, :kw // 2] = yog[:, -kw // 2:] = 0
    vy, ux = np.unravel_index(np.argmax(yog), yog.shape)
    x0, y0 = ux - kw // 2, vy - kh // 2
    fig = plt.figure(figsize=(stil.GENIS, 4.55))
    gs = fig.add_gridspec(2, 2, height_ratios=[1, 1.0], wspace=0.03, hspace=0.1, left=0.005, right=0.995, top=0.94, bottom=0.11)
    yas_norm = Normalize(-9, 0)
    yesil = stil.LinearSegmentedColormap.from_list("yas", ["#b7e2bd", "#4fb35f", "#008a17", "#00500d"])
    for j, (baslik, anah) in enumerate(((f"LU = 1 (newest scan only): {100 * pay['lu1']:.1f}% of points on sky", "lu1"),
                                        (f"LU = 10 (10 scans, odometry-compensated): {100 * pay['lu10s']:.1f}% on sky",
                                         "lu10s"))):
        u, v, k = z[f"{anah}_u"], z[f"{anah}_v"], z[f"{anah}_k"]
        for i in range(2):
            ax = fig.add_subplot(gs[i, j])
            soluk(ax, z)
            if i == 1:
                ax.contour(gk.astype(float), levels=[0.5], colors=[stil.GRI1], linewidths=0.5)
            if anah == "lu1":
                ax.scatter(u, v, s=0.25 if i == 0 else 3.0, c=RENK["seyrek1"], linewidths=0, rasterized=True)
            else:
                o = np.argsort(k)                        # eski önce, yeni üstte
                ax.scatter(u[o], v[o], s=0.25 if i == 0 else 3.0, c=k[o], cmap=yesil, norm=yas_norm, linewidths=0,
                           rasterized=True)
            if i == 0:
                ax.add_patch(plt.Rectangle((x0, y0), kw, kh, fill=False, ec=INK, lw=0.6))
                ax.set_title(baslik, fontsize=7.5, loc="left", color=INK, fontweight="bold")
            else:
                ax.set_xlim(x0, x0 + kw)
                ax.set_ylim(y0 + kh, y0)
    cax = fig.add_axes([0.56, 0.055, 0.38, 0.016])
    cb = fig.colorbar(plt.cm.ScalarMappable(norm=yas_norm, cmap=yesil), cax=cax, orientation="horizontal")
    cb.set_ticks([-9, -6, -3, 0])
    cb.set_label("Scan age in the LU=10 cloud (scans, 0 = newest; 0.1 s per scan)", color=stil.INK2, fontsize=7)
    cb.outline.set_visible(False)
    cb.ax.tick_params(labelsize=7)
    fig.text(0.005, 0.03, "Zoom: grey line = sky boundary (3 px inside). LiDAR cannot return from the sky.", fontsize=7,
             color=stil.INK2)
    kaydet(fig, "03_A3_lidar_overlay_uturn",
           f"A3. U dönüşü ortasında (t = {float(z['t']):.1f} s) LiDAR noktaları RGB üstünde: solda yalnız en yeni tarama (LU = 1), "
           "sağda tekerlek odometrisiyle hareket telafili 10 tarama (LU = 10, nokta sınırı yok), renk taramanın yaşı. Alt sıra: "
           "LU = 10 noktalarının gökyüzüne en yoğun düştüğü bölgenin büyütmesi; gri çizgi gökyüzü sınırı (kenardan 3 px içeride).",
           (f"Dönüşte eski taramalar ağaç kenarından gökyüzüne taşıyor: gökyüzüne düşen nokta payı LU = 10'da "
            f"%{100 * pay['lu10s']:.1f}, LU = 1'de %{100 * pay['lu1']:.1f} (düz sıradaki karede %{100 * _gok_payi(699)['lu10s']:.1f} "
            f"ve %{100 * _gok_payi(699)['lu1']:.1f})."),
           "Giriş kaydı, 1 kare (kareler.py; LU kopyası lu.cpp ile aynı, H8'de doğrulandı). Gökyüzü: mavi baskın parlak pikseller, "
           "görüntünün üst 400 satırı.")


def a4():
    t = 525
    z = yukle(t)
    m10 = np.isfinite(z["lid10"])
    m10s = np.isfinite(z["lid10s"])
    eksik = m10s & ~m10
    fig = plt.figure(figsize=(stil.GENIS, 2.38))
    gs = fig.add_gridspec(1, 2, wspace=0.03, left=0.005, right=0.995, top=0.88, bottom=0.1)
    for j, (baslik, M, ek) in enumerate(((f"Live per-scan cap (P = {int(z['p_canli'])}), default pipeline", m10, None),
                                         ("No cap (LU_MAX_NOKTA)", m10s, eksik))):
        ax = fig.add_subplot(gs[0, j])
        soluk(ax, z)
        v, u = np.nonzero(M & ~(ek if ek is not None else np.zeros_like(M)))
        ax.scatter(u, v, s=0.2, c=RENK["seyrek10"], linewidths=0, rasterized=True)
        if ek is not None:
            v, u = np.nonzero(ek)
            ax.scatter(u, v, s=0.2, c=INK, linewidths=0, rasterized=True)
        ax.set_title(f"{baslik}: {int(M.sum()):,} LiDAR pixels", fontsize=7.5, loc="left", color=INK, fontweight="bold")
    h1 = Line2D([], [], ls="", marker="s", ms=4, color=RENK["seyrek10"], label="LiDAR pixel (LU=10)")
    h2 = Line2D([], [], ls="", marker="s", ms=4, color=INK, label="only without the cap (blind slice)")
    fig.legend(handles=[h1, h2], loc="lower center", ncol=2, frameon=False, fontsize=7, bbox_to_anchor=(0.5, -0.01))
    kaydet(fig, "04_A4_lu_blind_slice",
           f"A4. LU kör dilimi (t = {float(z['t']):.1f} s): canlı hattın tarama başına nokta sınırıyla (solda) ve sınırsız "
           "(LU_MAX_NOKTA, sağda) LU = 10 LiDAR pikselleri; siyah, yalnız sınırsızda olan pikseller.",
           (f"Canlı hattın nokta sınırı her taramadan dönen bir dilimi atıyor ve bu karede LiDAR piksellerinin "
            f"%{100 * eksik.sum() / m10s.sum():.0f} kadarı kayboluyor."),
           "Giriş kaydı, 1 kare (kareler.py).")
    return eksik.sum() / m10s.sum()


def a5():
    t = 979
    z = yukle(t)
    zv = np.isfinite(z["zed"]) & (z["zed"] > 0)
    x, y = z["kp_def_x"], z["kp_def_y"]
    ui = np.clip((x + 0.5).astype(int), 0, zv.shape[1] - 1)
    vi = np.clip((y + 0.5).astype(int), 0, zv.shape[0] - 1)
    db = z["d_bos"].astype(np.float32)
    dk = np.where(zv[vi, ui], db[vi, ui], 0.0)
    yakin = dk <= 2
    maske = np.isfinite(z["pg_def"]) & (z["pg_def"] > 0)          # pg kolunun öznitelik maskesi (yayın)
    taban = float((np.where(zv, db, 0.0)[maske] <= 2).mean())
    # yakınlaştırma: noktaların en yoğun olduğu boşluk kenarı bölgesi
    yog = np.zeros(zv.shape)
    np.add.at(yog, (vi[yakin], ui[yakin]), 1)
    yog = ndimage.uniform_filter(yog, size=(150, 260))
    yog[:75] = yog[-75:] = 0
    yog[:, :130] = yog[:, -130:] = 0
    vy, ux = np.unravel_index(np.argmax(yog), yog.shape)
    x0, y0, kw, kh = ux - 130, vy - 75, 260, 150
    fig = plt.figure(figsize=(stil.GENIS, 2.45))
    gs = fig.add_gridspec(1, 2, width_ratios=[1.0, 1.0], wspace=0.03, left=0.005, right=0.995, top=0.88, bottom=0.12)
    for j in range(2):
        ax = fig.add_subplot(gs[0, j])
        soluk(ax, z, 0.3)
        bos = np.ma.masked_where(zv, np.ones(zv.shape))
        ax.imshow(bos, cmap=stil.LinearSegmentedColormap.from_list("b", [stil.GRI2, stil.GRI2]), alpha=0.9, vmin=0, vmax=1,
                  interpolation="nearest")
        s = 3 if j == 0 else 14
        ax.scatter(x[~yakin], y[~yakin], s=s, facecolors="none", edgecolors=RENK["pg"], linewidths=0.4 if j == 0 else 0.8)
        ax.scatter(x[yakin], y[yakin], s=s, c=RENK["pg"], linewidths=0)
        if j == 0:
            ax.add_patch(plt.Rectangle((x0, y0), kw, kh, fill=False, ec=INK, lw=0.6))
            ax.set_title(f"t = {float(z['t']):.1f} s, PG default arm: {len(x)} ORB keypoints", fontsize=7.5, loc="left",
                         color=INK, fontweight="bold")
        else:
            ax.set_xlim(x0, x0 + kw)
            ax.set_ylim(y0 + kh, y0)
            ax.set_title("Zoom", fontsize=7.5, loc="left", color=INK, fontweight="bold")
    h = [Line2D([], [], ls="", marker="s", ms=5, color=stil.GRI2, label="ZED-invalid pixels (holes)"),
         Line2D([], [], ls="", marker="o", ms=4, color=RENK["pg"], label=f"keypoint ≤ 2 px from a hole ({100 * yakin.mean():.0f}%)"),
         Line2D([], [], ls="", marker="o", ms=4, mfc="none", mec=RENK["pg"], label="keypoint > 2 px from a hole")]
    fig.legend(handles=h, loc="lower center", ncol=3, frameon=False, fontsize=7, bbox_to_anchor=(0.5, -0.01))
    kaydet(fig, "05_A5_orb_hole_edges",
           f"A5. Varsayılan PG kolunun ORB noktaları (RTAB-Map ayarları, maske = yayınlanan derinlik) ve ZED'in ölçmediği pikseller "
           f"(gri), t = {float(z['t']):.1f} s; sağda büyütme.",
           (f"Varsayılan PG kolunun ORB noktalarının %{100 * yakin.mean():.0f} kadarı bir ZED boşluğuna ≤ 2 px uzaklıkta, "
            f"maskedeki piksellerde bu pay %{100 * taban:.0f}: köşe bulucu boşluk kenarlarını seçtiği için sızıntı tam bu "
            "noktalara düşüyor."),
           "Giriş kaydı, 1 kare (kareler.py).")


def main():
    stil.kur()
    a1()
    a2()
    a3()
    a4()
    a5()


if __name__ == "__main__":
    main()
