#!/usr/bin/env python3
"""B: derinlik doğruluğu, saklanan LiDAR halkaları (H8 düzeneği, Aşama 1). Kaynak saklanan LiDAR'ın kendisi, gerçek değer değil.
Veri: results/faz1/{g1,g2,g3,sinama}/p*.npz ve özet JSON'ları (faz1.py, faz1_ozet.py), results/h8/h1_varyant.npz,
results/bisection_ozet.log ve koşuların bolumler.csv'si; B5 için results/sunum/veri/kare_*.npz."""
import csv
import glob
import json
import os
import sys

import numpy as np
from matplotlib.patches import Patch

import stil
from stil import INK, RENK, kaydet, plt

sys.path.insert(0, os.path.join(stil.KOK, "scripts", "pg_harness"))
from h8_ozet import Olcu, bolum_turu  # noqa: E402

F1 = os.path.join(stil.KOK, "results", "faz1")
YARI = 1286.9055 / 2
YONTEM = [  # (anahtar, etiket, renk, girdi sütunu)
    ("nn", "LiDAR only\n(LU=1)", RENK["seyrek1"], "H1s_nn"),
    ("pg_son", "PG final", RENK["pg_son"], "H1s_M_a25_i5"),
    ("pg", "PG default", RENK["pg"], "H10_V0"),
    ("zed", "ZED", RENK["zed"], "zed"),
    ("ara", "Linear interp.\n(reference)", RENK["ara"], "H1s_ara"),
]
SATIR = {"H1s_nn": ("H1s", "tek başına LiDAR (en yakın)"), "H1s_M_a25_i5": ("H1s", "PG M_a25_i5"), "H10_V0": ("H10", "PG V0"),
         "zed": ("H1s", "ZED (başvuru)"), "H1s_ara": ("H1s", "doğrusal ara (başvuru)")}


def ozet_json(dosya):
    return json.load(open(os.path.join(F1, dosya)))


def deger(J, bolum, sut, metrik, grup="duz", ayrim="hepsi"):
    gi, sat = SATIR[sut]
    try:
        return J["metrik"][bolum]["ana"][grup][gi][ayrim][sat][metrik]
    except KeyError:
        return None


def npz_yukle(grup, anahtarlar):
    dos = sorted(f for f in glob.glob(os.path.join(F1, grup, "p*.npz")) if not f.endswith("_kare.npz"))
    return {k: np.concatenate([np.load(f)[k] for f in dos]) for k in anahtarlar}


def b1():
    Jg = {"g1": ozet_json("g1/g1_gelistirme.json"), "g3": ozet_json("g3/g3_gelistirme.json")}
    Js = ozet_json("sinama/sinama_sinama.json")
    sat = []
    fig, axs = plt.subplots(1, 2, figsize=(stil.GENIS, 2.6), gridspec_kw=dict(wspace=0.28))
    x = np.arange(len(YONTEM))
    w = 0.38
    for ax, (metrik, ylab, olcek) in zip(axs, (("medyan_goreli", "Median |relative error| (%)", 100),
                                              ("mae", "Mean |error| (m)", 1))):
        for i, (anah, ad, renk, sut) in enumerate(YONTEM):
            gel = deger(Jg["g3"] if sut in ("H1s_M_a25_i5", "H1s_nn", "zed", "H1s_ara") else Jg["g1"], "gelistirme", sut, metrik)
            sin = deger(Js, "sinama", sut, metrik)
            for k, (v, alfa, ad2) in enumerate(((gel, 0.45, "development"), (sin, 1.0, "test"))):
                if v is None:
                    continue
                xx = x[i] + (k - 0.5) * w
                tar = "////" if anah == "ara" else None
                ax.bar(xx, olcek * v[0], width=w * 0.92, color=renk, alpha=alfa, hatch=tar, edgecolor="white" if tar else None,
                       linewidth=0)
                ax.errorbar(xx, olcek * v[0], yerr=[[olcek * (v[0] - v[1])], [olcek * (v[2] - v[0])]], fmt="none", ecolor=INK,
                            elinewidth=0.7, capsize=1.8)
                if metrik == "medyan_goreli":
                    sat.append((ad.replace("\n", " "), ad2, round(100 * v[0], 2), round(100 * v[1], 2), round(100 * v[2], 2)))
                else:
                    sat.append((ad.replace("\n", " ") + " [m]", ad2, round(v[0], 3), round(v[1], 3), round(v[2], 3)))
        ax.set_xticks(x)
        ax.set_xticklabels([y[1] for y in YONTEM], fontsize=7)
        ax.set_ylabel(ylab)
        ax.grid(axis="x", visible=False)
    h = [Patch(color=stil.GRI1, alpha=0.45, label="development half (642 frames)"),
         Patch(color=stil.GRI1, label="test half (631 frames)")]
    axs[0].legend(handles=h, loc="upper right", fontsize=7)
    fig.suptitle("Depth error at held-out LiDAR rings (straight segments, every 4th ring held out; 95% block-bootstrap CI)",
                 fontsize=8, x=0.01, ha="left", y=1.0, color=INK, fontweight="bold")
    s_ = {r[0] + "|" + r[1]: r for r in sat}
    kaydet(fig, "06_B1_depth_accuracy_bars",
           "B1. Saklanan LiDAR halkalarına uzaklık: düz bölümler, her 4. halka saklı; geliştirme (açık) ve sınama (koyu) yarıları, "
           "%95 güven aralığı (10 karelik bloklarla bootstrap). Doğrusal ara değer yalnız başvuru (taralı; LiDAR'dan ara değer "
           "PG'ye girdi değil). PG ve ZED kendi kapsamalarında (%64–70), LiDAR %100.",
           (f"Sınama yarısında medyan |göreli hata| PG sonda %{s_['PG final|test'][2]:.2f}, tek başına LiDAR'da "
            f"%{s_['LiDAR only (LU=1)|test'][2]:.2f}, ZED'de %{s_['ZED|test'][2]:.2f} ve varsayılan PG'de "
            f"%{s_['PG default|test'][2]:.2f}."),
           "Aşama 1 harness kayıtları (results/faz1): geliştirme 642 kare (t < 643.5 s), sınama 631 kare; yaklaşık 1.1 milyon "
           "saklanan nokta / yarı (düz, ana düzen). Özet faz1_ozet.py.")
    stil.tablo_yaz("B1_derinlik_dogrulugu", ["yontem", "yari", "deger", "alt_95", "ust_95"], sat)


def _olcu_hazir(d, bolum):
    bm = (d["t"] < YARI) if bolum == "gelistirme" else (d["t"] >= YARI)
    bm &= d["duzen"] < 4
    d = {k: v[bm] for k, v in d.items()}
    tk = np.unique(d["t"])
    d["kare"] = np.searchsorted(tk, d["t"]).astype(np.int32)
    duz = bolum_turu(tk) == "duz"
    ol = Olcu(d["kare"], len(tk), 10, np.random.default_rng(0), 400)
    return d, ol, duz


def b2():
    anah = ["t", "duzen", "z_ref", "H1s_nn", "H1s_M_a25_i5", "H10_V0", "zed", "H1s_ara", "H1s_d_lid", "H10_d_lid"]
    d, ol, duz = _olcu_hazir(npz_yukle("sinama", anah), "sinama")
    z = d["z_ref"]
    # B2: uzaklık kutuları
    kutu = [(0, 2), (2, 4), (4, 8), (8, 16), (16, 60)]
    fig, ax = plt.subplots(figsize=(stil.TEK + 0.6, 2.6))
    sat = []
    xs = np.arange(len(kutu))
    for i, (a_, ad, renk, sut) in enumerate(YONTEM):
        y, lo, hi = [], [], []
        for k0, k1 in kutu:
            sec = (z >= k0) & (z < k1)
            r = ol.grup(ol.topla(sec, d[sut], z), duz)["medyan_goreli"]
            y.append(100 * r[0]), lo.append(100 * r[1]), hi.append(100 * r[2])
            sat.append((ad.replace("\n", " "), f"{k0}-{k1}", round(100 * r[0], 2), round(100 * r[1], 2), round(100 * r[2], 2)))
        y, lo, hi = map(np.array, (y, lo, hi))
        dx = (i - 2) * 0.07
        ax.fill_between(xs + dx, lo, hi, color=renk, alpha=0.18, linewidth=0)
        ax.plot(xs + dx, y, color=renk, ls=":" if a_ == "ara" else "-", marker={"nn": "v", "pg_son": "o", "pg": "s", "zed": "D",
                                                                               "ara": None}[a_], ms=3.5, label=ad.replace("\n", " "))
    ax.set_xticks(xs)
    ax.set_xticklabels([f"{a}–{b}" if b < 60 else f"> {a}" for a, b in kutu])
    ax.set_xlabel("Held-out LiDAR range (m)")
    ax.set_ylabel("Median |relative error| (%)")
    ax.set_ylim(0, None)
    ax.legend(loc="upper left", fontsize=6.5, ncol=1)
    kaydet(fig, "07_B2_error_vs_range",
           "B2. Saklanan LiDAR noktasının uzaklığına göre medyan |göreli hata|, sınama yarısı, düz bölümler; gölge %95 güven aralığı.",
           (f"Tek başına LiDAR yakında (0–2 m %{_b2(sat, 'LiDAR only', '0-2'):.1f}, 2–4 m %{_b2(sat, 'LiDAR only', '2-4'):.1f}) ve "
            f"16 m ötesinde en kötü, ama 4–16 m arasında PG ve ZED kadar iyi ya da daha iyi (8–16 m: %{_b2(sat, 'LiDAR only', '8-16'):.1f}, "
            f"PG son %{_b2(sat, 'PG final', '8-16'):.1f}); PG son her uzaklıkta ZED'le birlikte gidiyor."),
           "Aşama 1 sınama yarısı (631 kare; düz kareler), results/faz1/sinama.")
    stil.tablo_yaz("B2_hata_uzaklik", ["yontem", "uzaklik_m", "medyan_goreli_yuzde", "alt_95", "ust_95"], sat)


def b3():
    anah = ["t", "duzen", "z_ref", "zed", "H1s_nn", "H1s_M_a25_i5", "H1s_V0", "H1s_d_lid", "H10_nn", "H10_M_a25_i5", "H10_V0",
            "H10_d_lid"]
    d, ol, duz = _olcu_hazir(npz_yukle("sinama", anah), "sinama")
    z = d["z_ref"]
    kutu = [(0, 5), (5, 10), (10, 20), (20, 1e9)]
    fig, axs = plt.subplots(1, 2, figsize=(stil.GENIS, 2.75), sharey=True, gridspec_kw=dict(wspace=0.08))
    sat = []
    xs = np.arange(len(kutu))
    for ax, gi, baslik, lid_anah in ((axs[0], "H1s", "LU = 1 input (PG final's input)", "seyrek1"),
                                     (axs[1], "H10", "LU = 10 input, live cap (PG default's input)", "seyrek10")):
        dl = d[f"{gi}_d_lid"]
        paylar = []
        for i, (a_, ad, renk, sut, isaret) in enumerate((
                ("nn", "LiDAR only (nearest pixel)", RENK[lid_anah], f"{gi}_nn", "v"),
                ("pg_son", "PG final filter", RENK["pg_son"], f"{gi}_M_a25_i5", "o"),
                ("pg", "PG default filter", RENK["pg"], f"{gi}_V0", "s"),
                ("zed", "ZED", RENK["zed"], "zed", "D"))):
            y, lo, hi = [], [], []
            for k0, k1 in kutu:
                sec = (dl > k0) & (dl <= k1) if k0 > 0 else (dl <= k1)
                if i == 0:
                    paylar.append(100 * sec[np.isin(d["kare"], np.flatnonzero(duz))].mean())
                    sat.append((gi, "nokta payı (%)", f"{k0}-{k1:g}", round(paylar[-1], 2), "", ""))
                r = ol.grup(ol.topla(sec, d[sut], z), duz)["medyan_goreli"]
                y.append(100 * r[0]), lo.append(100 * r[1]), hi.append(100 * r[2])
                sat.append((gi, ad, f"{k0}-{k1:g}", round(100 * r[0], 2), round(100 * r[1], 2), round(100 * r[2], 2)))
            y, lo, hi = map(np.array, (y, lo, hi))
            dx = (i - 1.5) * 0.06
            ax.fill_between(xs + dx, lo, hi, color=renk, alpha=0.18, linewidth=0)
            ax.plot(xs + dx, y, color=renk, marker=isaret, ms=3.5, label=ad)
        ax.set_yscale("log")
        ax.set_xticks(xs)
        ax.set_xticklabels([f"{'≤ 5' if a == 0 else (f'{a}–{b:g}' if b < 1e8 else f'> {a}')}\n{p_:.1f}%"
                            for (a, b), p_ in zip(kutu, paylar)], fontsize=7)
        ax.set_xlabel("Distance to the nearest visible LiDAR pixel (px)")
        ax.set_title(baslik, fontsize=8)
        ax.legend(loc="upper right", fontsize=6.5)
    axs[0].set_ylabel("Median |relative error| (%, log)")
    axs[0].set_yticks([2, 5, 10, 20, 50, 100, 200])
    axs[0].set_yticklabels(["2", "5", "10", "20", "50", "100", "200"])
    kaydet(fig, "08_B3_error_vs_lidar_distance",
           "B3. Saklanan noktanın görünür (saklanmamış) en yakın LiDAR pikseline uzaklığına göre medyan |göreli hata|, sınama yarısı, "
           "düz bölümler, %95 güven aralığı; solda LU = 1, sağda LU = 10 (canlı nokta sınırı) girdisi. Her panelde bütün yöntemler "
           "aynı girdi ve aynı noktalarla: PG son süzgeci ve varsayılan PG süzgeci aynı LiDAR görüntüsünü alıyor (solda PG son "
           "gerçek ayarında, sağda varsayılan PG). Kutu etiketinin altındaki yüzde, noktaların o kutudaki payı.",
           (f"LU = 1 girdisinde noktaların %{_b3(sat, 'pay>10'):.0f} kadarı LiDAR'dan 10 px'ten uzakta ve orada tek başına LiDAR "
            f"%{_b3(sat, 'H1s', 'LiDAR only (nearest pixel)', '20-1e+09'):.1f}–{_b3(sat, 'H1s', 'LiDAR only (nearest pixel)', '10-20'):.1f}, "
            f"PG son %{_b3(sat, 'H1s', 'PG final filter', '20-1e+09'):.1f}–{_b3(sat, 'H1s', 'PG final filter', '10-20'):.1f}, ZED "
            f"%{_b3(sat, 'H1s', 'ZED', '20-1e+09'):.1f}–{_b3(sat, 'H1s', 'ZED', '10-20'):.1f} hata veriyor; LiDAR'a çok yakın kutular "
            "ufuk ve derinlik süreksizliklerinden oluşuyor."),
           "Aşama 1 sınama yarısı (results/faz1/sinama).")
    stil.tablo_yaz("B3_hata_lidar_uzakligi", ["girdi", "yontem", "uzaklik_px", "medyan_goreli_yuzde", "alt_95", "ust_95"], sat)


def _b2(sat, yontem, kutu):
    return next(r[2] for r in sat if r[0].startswith(yontem) and r[1] == kutu)


def _b3(sat, *anah):
    if anah[0] == "pay>10":
        return sum(r[3] for r in sat if r[0] == "H1s" and r[1] == "nokta payı (%)" and r[2] in ("10-20", "20-1e+09"))
    gi, ad, kutu = anah
    return next(r[3] for r in sat if r[0] == gi and r[1] == ad and r[2] == kutu)


def _kosu_yol(kosu, kol):
    for r in csv.DictReader(open(os.path.join(stil.KOK, "results", kosu, "degerlendirme", "bolumler.csv"))):
        if r["kol"] == kol and r["tur"] == "hepsi":
            return float(r["yol_orani"])
    return None


def b4():
    z = np.load(os.path.join(stil.KOK, "results", "h8", "h1_varyant.npz"))
    zg = z["kp_zed_gecerli"]
    kare = z["kp_kare"][zg]
    ref = z["kp_dZ"][zg]
    ayar = [("kp_T", "Thesis init\n(inpaint)", stil.GRI1), ("kp_L", "LiDAR init\n(PG default)", RENK["pg"]),
            ("kp_M", "Masked filter", stil.GRI2), ("kp_Z", "Nearest-ZED init", stil.GRI3)]
    rng = np.random.default_rng(0)
    uk = np.unique(kare)
    sat = []
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(stil.GENIS, 2.5), gridspec_kw=dict(width_ratios=[1, 1], wspace=0.45))
    for i, (k, ad, renk) in enumerate(ayar):
        r = 100 * (z[k][zg] - ref) / ref
        med = float(np.median(r))
        # 10 karelik bloklarla bootstrap (240 kare = 40 parça × 6)
        bl = uk // 6
        ub = np.unique(bl)
        idx = {b: np.flatnonzero(np.isin(kare, uk[bl == b])) for b in ub}
        bs = []
        for _ in range(300):
            s_ = rng.choice(ub, len(ub))
            bs.append(np.median(r[np.concatenate([idx[b] for b in s_])]))
        lo, hi = np.percentile(bs, [2.5, 97.5])
        a1.barh(i, med, color=renk, height=0.6)
        a1.errorbar(med, i, xerr=[[med - lo], [hi - med]], fmt="none", ecolor=INK, elinewidth=0.7, capsize=1.8)
        a1.text(hi + 0.35 if med >= 0 else lo - 0.35, i, f"{med:+.1f}%".replace("-", "−"), va="center", ha="left" if med >= 0 else "right",
                fontsize=7, color=INK)
        sat.append((ad.replace("\n", " "), "keypoint bias (%)", round(med, 2), round(lo, 2), round(hi, 2)))
    a1.axvline(0, color=RENK["zed"], lw=1.2)
    a1.text(0.2, -0.42, "ZED = 0", color=INK, fontsize=7, va="center")
    a1.set_yticks(range(len(ayar)))
    a1.set_yticklabels([a[1] for a in ayar], fontsize=7)
    a1.set_ylim(len(ayar) - 0.5, -0.6)
    a1.set_xlim(-13, 6)
    a1.set_xlabel("Signed median depth bias at ORB keypoints vs ZED (%)")
    a1.grid(axis="y", visible=False)
    a1.set_title("Depth bias at the PG arm's keypoints (240 frames)", fontsize=8)
    # yol oranı: koşular
    yol = [("Thesis init\n(inpaint)", stil.GRI1, [("bis_d1245678", "pg")]),
           ("LiDAR init\n(PG default)", RENK["pg"], [("imu_govde_1", "pg"), ("imu_govde_2", "pg")]),
           ("Masked filter", stil.GRI2, [("maskeli_1", "pg"), ("maskeli_2", "pg")]),
           ("Nearest-ZED init", stil.GRI3, [])]
    for i, (ad, renk, kos) in enumerate(yol):
        v = [_kosu_yol(k, c) for k, c in kos]
        if v:
            a2.scatter(v, [i] * len(v), color=renk, s=22, zorder=3, edgecolors="white", linewidths=0.8)
            a2.text(max(v) + 0.003, i, f"{np.mean(v):.3f} (n={len(v)})", va="center", fontsize=7, color=INK)
            for k_, vv in zip(kos, v):
                sat.append((ad.replace("\n", " "), f"horizontal path ratio {k_[0]}", round(vv, 4), "", ""))
        else:
            a2.text(0.968, i, "no odometry run", va="center", fontsize=7, color=stil.INK2)
    zv = [_kosu_yol(k, "zed") for k in ("imu_govde_1", "imu_govde_2", "maskeli_1", "maskeli_2", "bis_d1245678")]
    a2.axvline(np.mean(zv), color=RENK["zed"], lw=1.2)
    a2.text(np.mean(zv) + 0.001, -0.42, f"ZED arm {np.mean(zv):.3f}", color=INK, fontsize=7, va="center")
    a2.axvline(1.0, color=stil.AXIS, lw=0.8)
    a2.set_yticks(range(len(yol)))
    a2.set_yticklabels([y[0] for y in yol], fontsize=7)
    a2.set_ylim(len(yol) - 0.5, -0.6)
    a2.set_xlim(0.965, 1.06)
    a2.set_xlabel("Horizontal path-length ratio (odometry / GPS)")
    a2.grid(axis="y", visible=False)
    a2.set_title("Path length of the PG visual-odometry arm", fontsize=8)
    kaydet(fig, "09_B4_keypoint_bias_path_ratio",
           "B4. Solda: PG kolunun ORB noktalarında (ZED-geçerli, 341 354 nokta, 240 kare) boşluk başlangıcına göre PG derinliğinin "
           "ZED'e işaretli medyan sapması, %95 güven aralığı (karelerden bloklarla bootstrap). Sağda: aynı ayarlarla PG görsel "
           "odometrisinin yatay yol oranı (koşu başına nokta; IMU düzeltmesi açık, hız 1.0); dikey çizgi aynı koşulardaki ZED kolu.",
           "Tez başlangıcı nokta derinliğini %9.2 küçültüp yolu kısaltıyor (0.976), LiDAR başlangıcı %2.7 büyütüp uzatıyor " \
           "(1.037), ama maskeli süzgeç sapmayı ZED düzeyine indirdiği halde (+%0.5) yol uzun kalıyor (1.030): uzamanın yalnız " \
           "küçük bir kısmı bu sapmayla açıklanıyor.",
           "Sol: results/h8/h1_varyant.npz (h1_mekanizma.py ve sizinti_yamasi.py; 40 parça × 6 kare). Sağ: bis_d1245678 (1 koşu), "
           "imu_govde_1/2, maskeli_1/2 (bolumler.csv); ZED başlangıcıyla odometri koşulmadı.")
    stil.tablo_yaz("B4_nokta_sapmasi_yol", ["ayar", "olcu", "deger", "alt_95", "ust_95"], sat)


def b5():
    d = npz_yukle("sinama", ["t", "duzen", "u", "v", "z_ref", "H1s_nn", "H1s_M_a25_i5"])
    fig = plt.figure(figsize=(stil.GENIS, 3.75))
    gs = fig.add_gridspec(2, 3, width_ratios=[1, 1, 0.03], wspace=0.03, hspace=0.28, left=0.115, right=0.935, top=0.91, bottom=0.01)
    from matplotlib.colors import Normalize
    norm = Normalize(0, 30)
    sat = []
    im = None
    for i, (ad, t) in enumerate((("Straight row", 699), ("Close range, edge-rich", 979))):
        kz = np.load(os.path.join(stil.VERI, f"kare_{t:04d}.npz"))
        m = (np.abs(d["t"] - float(kz["t"])) < 1e-3) & (d["duzen"] < 4)
        u, v, zr = d["u"][m], d["v"][m], d["z_ref"][m]
        kapsanan = np.isfinite(d["H1s_M_a25_i5"][m])
        for j, (sut, bas) in enumerate((("H1s_nn", "LiDAR only (nearest, LU=1)"), ("H1s_M_a25_i5", "PG final"))):
            ax = fig.add_subplot(gs[i, j])
            g = kz["rgb"].mean(axis=2) / 255.0
            ax.imshow(0.55 + 0.45 * g, cmap="gray", vmin=0, vmax=1)
            stil.bos_eksen(ax)
            e = 100 * np.abs(d[sut][m] - zr) / zr
            ok = np.isfinite(e)
            if (~ok).any():
                ax.scatter(u[~ok], v[~ok], s=0.15, c=stil.GRI2, linewidths=0, rasterized=True)
            o = np.argsort(e[ok])
            im = ax.scatter(u[ok][o], v[ok][o], s=0.35, c=np.clip(e[ok][o], 0, 30), cmap=stil.HATA_CMAP, norm=norm, linewidths=0,
                            rasterized=True)
            ek = (f", coverage {100 * ok.mean():.0f}%" if j == 1 else
                  f" ({np.nanmedian(e[kapsanan]):.1f}% on PG-covered points)")
            ax.set_title(f"{bas}\nmedian {np.nanmedian(e):.1f}%{ek}", fontsize=7, loc="left", color=INK, fontweight="bold")
            if j == 0:
                ax.text(-0.03, 0.5, f"{ad}\nt = {float(kz['t']):.0f} s", transform=ax.transAxes, ha="right", va="center", fontsize=7)
            sat.append((ad, bas, round(float(np.nanmedian(e)), 2), round(float(np.nanmedian(e[kapsanan])), 2),
                        round(100 * float(ok.mean()), 1), int(ok.sum())))
    cax = fig.add_subplot(gs[:, 2])
    cb = fig.colorbar(im, cax=cax, extend="max")
    cb.set_label("|relative error| (%)", color=stil.INK2)
    cb.outline.set_visible(False)
    cb.ax.tick_params(labelsize=7)
    kaydet(fig, "10_B5_error_maps",
           "B5. İki sınama karesinde saklanan halka noktalarında |göreli hata| (her 4. halka sırayla saklandı; nokta, saklandığı "
           "çalıştırmanın tahmini): solda tek başına LiDAR (en yakın LiDAR pikseli), sağda PG son. Gri noktalar PG'nin yayınlamadığı "
           "yerler (ZED-geçersiz).",
           "Tek başına LiDAR'ın büyük hataları yakın zemin halkalarında ve sıranın uzak ucundaki derinlik kenarlarında " \
           "toplanırken PG son aynı noktalarda belirgin daha küçük hata veriyor.",
           "Aşama 1 sınama kayıtları (results/faz1/sinama), 2 kare; arka plan kareler.py.")
    stil.tablo_yaz("B5_hata_haritalari", ["kare", "yontem", "medyan_goreli_yuzde", "medyan_goreli_pg_kapsaminda_yuzde",
                                          "kapsama_yuzde", "nokta"], sat)


def _eslesik(grup, ciftler, ek=(), bolum="gelistirme"):
    """faz1_secim.py ile aynı: geliştirme (ya da sınama) yarısı, düz, ana düzen; A − B ortalama |hata| farkı, 10 karelik
    bloklarla bootstrap."""
    gerek = {"t", "duzen", "z_ref"} | {x for c in ciftler for x in c} | set(ek)
    d = npz_yukle(grup, gerek)
    m = ((d["t"] < YARI) if bolum == "gelistirme" else (d["t"] >= YARI)) & (d["duzen"] < 4)
    m &= bolum_turu(d["t"]) == "duz"
    tk = np.unique(d["t"][m])
    ki = np.searchsorted(tk, d["t"])
    nk = len(tk)
    bas = np.arange(0, nk, 10)
    rng = np.random.default_rng(0)
    W = np.zeros((1000, len(bas)))
    for i in range(1000):
        np.add.at(W[i], rng.integers(0, len(bas), len(bas)), 1)
    z = d["z_ref"]
    out = []
    for A, B in ciftler:
        s = m & np.isfinite(d[A]) & np.isfinite(d[B])
        fa = np.abs(d[A][s] - z[s]) - np.abs(d[B][s] - z[s])
        k = ki[s]
        b1 = np.add.reduceat(np.bincount(k, weights=fa, minlength=nk), bas)
        bc = np.add.reduceat(np.bincount(k, minlength=nk).astype(float), bas)
        bo = (W @ b1) / (W @ bc)
        lo, hi = np.percentile(bo, [2.5, 97.5])
        out.append((A, B, b1.sum() / bc.sum(), lo, hi, int(bc.sum())))
    return out


def b6():
    adim = []
    r = _eslesik("g1", [("H1s_M", "H10_M")])[0]
    adim.append(("1. LU = 1, no cap\n(vs LU = 10 live)", r, True))
    r = _eslesik("g1", [("H1s_M_a25", "H1s_M")])[0]
    adim.append(("2. ZED soft re-imposition\nα = 0.25", r, True))
    rr = _eslesik("g2", [(f"H1s_M_a25_R{a}e{b}", "H1s_M_a25") for a in (2, 4, 8) for b in (2, 3)])
    en_iyi = min(rr, key=lambda x: x[2])
    adim.append((f"3. Guided filter (best of 6:\nr = {en_iyi[0].split('_')[-1][1]}, eps = 1e-{en_iyi[0].split('_')[-1][3]})",
                 en_iyi, False))
    r = _eslesik("g3", [("H1s_M_a25_i5", "H1s_M_a25")])[0]
    adim.append(("4. 5 iterations\n(vs 10)", r, True))
    fig, ax = plt.subplots(figsize=(stil.TEK + 0.9, 2.5))
    sat = []
    for i, (ad, (A, B, f, lo, hi, n), kabul) in enumerate(adim):
        renk = RENK["pg_son"] if kabul else stil.GRI2
        ax.barh(i, f, color=renk, height=0.55)
        ax.errorbar(f, i, xerr=[[f - lo], [hi - f]], fmt="none", ecolor=INK, elinewidth=0.7, capsize=1.8)
        ax.text(min(f, lo) - 0.004, i, f"{f:+.4f} m".replace("-", "−"), va="center", ha="right", fontsize=7, color=INK)
        ax.text(0.004, i, "added" if kabul else "rejected", va="center", ha="left", fontsize=7, color=stil.INK2)
        sat.append((ad.replace("\n", " "), A, B, round(f, 5), round(lo, 5), round(hi, 5), n, "eklendi" if kabul else "eklenmedi"))
    for A, B, f, lo, hi, n in rr:
        sat.append(("3. guided filter (hepsi)", A, B, round(f, 5), round(lo, 5), round(hi, 5), n, "eklenmedi"))
    ax.axvline(0, color=stil.AXIS, lw=0.8)
    ax.set_yticks(range(len(adim)))
    ax.set_yticklabels([a[0] for a in adim], fontsize=7)
    ax.invert_yaxis()
    ax.set_xlim(-0.26, 0.05)
    ax.set_xlabel("Paired change in mean |error| (m), development half")
    ax.grid(axis="y", visible=False)
    kaydet(fig, "11_B6_phase1_steps",
           "B6. Aşama 1'in adım adım seçimi: her adımın önceki en iyiye göre eşleştirilmiş ortalama |hata| değişimi (aynı saklanan "
           "noktalar), geliştirme yarısı, düz bölümler, %95 güven aralığı (10 karelik bloklarla bootstrap). Başlangıç maskeli "
           "süzgeç. Kural (önceden yazıldı): fark < 0 ve aralık 0'ı içermiyorsa eklenir.",
           (f"Kazancın neredeyse tamamı LU = 1'den geliyor ({adim[0][1][2]:+.3f} m); ZED'in yumuşak geri konması küçük ama "
            f"anlamlı ({adim[1][1][2]:+.4f} m), rehberli süzgeç kötüleştirdi (en iyisi {en_iyi[2]:+.4f} m) ve 5 yineleme hatayı "
            "değiştirmeden süreyi 18'den 11 ms'ye indirdi.").replace("-", "−"),
           "Aşama 1 geliştirme kayıtları results/faz1/g1, g2, g3 (642 kare); faz1_secim.py ile aynı hesap.")
    stil.tablo_yaz("B6_faz1_adimlar", ["adim", "A", "B", "ort_mutlak_hata_farki_m", "alt_95", "ust_95", "nokta", "karar"], sat)


def main():
    stil.kur()
    b1()
    b2()
    b3()
    b4()
    b5()
    b6()


if __name__ == "__main__":
    main()
