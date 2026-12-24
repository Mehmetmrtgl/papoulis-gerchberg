#!/usr/bin/env python3
"""Hoca raporunun grafikleri: hoca_sekil.py dogruluk | tam | kontrol
  dogruluk  önceki sürüm (Codex) -> docs/hoca/dogruluk.png      tam  PG'nin doldurduğu 64 satır -> docs/hoca/tam64/dogruluk.png      kontrol  APE denetimleri -> docs/hoca/kontrol.png"""
import glob
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.ticker import FuncFormatter  # noqa: E402

V = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); C = f"{V}/docs/hoca"; INK, INK2, IZ = "#191919", "#666666", "#e4e4e4"; MAVI, TUR, YES, MOR = "#257de0", "#f47230", "#00a383", "#6a4ce2"
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10.5, "text.color": INK, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2, "axes.edgecolor": "#c9c9c9", "axes.spines.top": False, "axes.spines.right": False}); vg = lambda x, n=1: f"{x:.{n}f}".replace(".", ",")
KAY = ((3, "PG (son sürüm)", TUR), (5, "Yalnız LiDAR ara değeri", YES), (4, "Yalnız kamera başlangıcı", MOR))


def dogruluk():
    fig, A = plt.subplots(2, 3, figsize=(14.2, 7.9), dpi=140, facecolor="white", gridspec_kw=dict(left=0.055, right=0.985, top=0.845, bottom=0.075, wspace=0.16, hspace=0.42)); kut = [(1, 10), (10, 20), (20, 40), (40, 80)]; x = np.logspace(-2, 1, 121)
    for a, b, dz in zip(A[0], A[1], ("05", "07", "09")):
        L = np.concatenate([np.load(f)["L"][:, 2:6] for f in sorted(glob.glob(f"{V}/veri/hoca/olcum_{dz}_*.npz"))]); g = L[:, 0]
        for q, ad, r in KAY:
            e = np.abs(L[:, q - 2]); a.plot(x, [(e <= t).mean() * 100 for t in x], color=r, lw=2); m = [np.median(e[(g >= s) & (g < t)]) * 100 for s, t in kut]; b.plot(range(4), m, "-o", color=r, lw=2, ms=7.5, mec="white", mew=1.4)
            if q == 3: [b.annotate(vg(v, 0), (i, v), xytext=(0, 10) if i < 3 else (9, -3.5), textcoords="offset points", ha="center" if i < 3 else "left", fontsize=9.5, zorder=9) for i, v in enumerate(m)]
        a.set_xscale("log"); a.set_xlim(0.01, 10); a.set_ylim(0, 100); a.minorticks_off(); a.set_xticks([.01, .1, 1, 10]); a.set_xticklabels(["1 cm", "10 cm", "1 m", "10 m"]); b.set_yscale("log"); b.set_ylim(4, 700); b.minorticks_off(); b.set_yticks([5, 10, 20, 50, 100, 200, 500]); b.set_yticklabels(["5", "10", "20", "50", "100", "200", "500"]); b.set_xticks(range(4)); b.set_xticklabels([f"{s}–{t} m\n%{vg(((g >= s) & (g < t)).mean() * 100, 0)}" for s, t in kut]); b.set_xlim(-0.25, 3.42)
        for q in (a, b): q.grid(color=IZ, lw=0.8, axis="both" if q is a else "y"); q.set_axisbelow(True); q.tick_params(length=0)
        a.set_title(f"KITTI {dz}: hatası bundan küçük noktalar (%)", loc="left", fontsize=11, fontweight="bold"); b.set_title("Ortanca hata (cm), uzaklığa göre", loc="left", fontsize=11, fontweight="bold")
    fig.text(0.055, 0.955, "Üretilen noktaların uzaklık hatası, gerçek 64 kanala göre", fontsize=14.5, fontweight="bold"); fig.legend([plt.Line2D([], [], color=r, lw=2.4) for _, _, r in KAY], [a for _, a, _ in KAY], loc="upper left", bbox_to_anchor=(0.047, 0.945), ncol=3, frameon=False, fontsize=11, handlelength=1.8); fig.savefig(f"{C}/dogruluk.png"); plt.close(fig)


def tam():
    T = json.load(open(f"{C}/tam64/olcum.json")); K = (("yakin", "En yakın kanalı kopyala", "#8c8c8c"), ("dogrusal", "İki kanal arasında doğrusal ara değer", INK), ("pg", "PG", TUR)); x = np.logspace(-2, 1, 61); kut = ("1-10", "10-20", "20-40", "40-80")
    fig, A = plt.subplots(2, 3, figsize=(14.2, 7.9), dpi=140, facecolor="white", gridspec_kw=dict(left=0.055, right=0.985, top=0.845, bottom=0.075, wspace=0.16, hspace=0.42))
    for a, b, dz in zip(A[0], A[1], ("05", "07", "09")):
        o = T[dz]
        for k, ad, r in K:
            z = "--" if k == "dogrusal" else "-"; a.plot(x, o[k]["dagilim"], z, color=r, lw=2, zorder=4 if z == "--" else 3); m = [100 * o["uzaklik"][u][k]["ortanca"] for u in kut]; b.plot(range(4), m, z, marker="o", color=r, lw=2, ms=7.5, mec="white", mew=1.4, zorder=4 if z == "--" else 3)
            if k == "pg": [b.annotate(vg(v, 0), (i, v), xytext=[(0, 9), (-7, 4), (-7, 4), (9, -3.5)][i], textcoords="offset points", ha=["center", "right", "right", "left"][i], fontsize=9.5, zorder=9) for i, v in enumerate(m)]
        a.set_xscale("log"); a.set_xlim(0.01, 10); a.set_ylim(0, 100); a.minorticks_off(); a.set_xticks([.01, .1, 1, 10]); a.set_xticklabels(["1 cm", "10 cm", "1 m", "10 m"]); b.set_yscale("log"); b.set_ylim(2.5, 900); b.minorticks_off(); b.set_yticks([5, 10, 20, 50, 100, 200, 500]); b.set_yticklabels(["5", "10", "20", "50", "100", "200", "500"]); b.set_xticks(range(4)); b.set_xticklabels([f"{u.replace('-', '–')} m\n%{vg(o['uzaklik'][u]['pay'], 0)}" for u in kut]); b.set_xlim(-0.25, 3.42)
        for q in (a, b): q.grid(color=IZ, lw=0.8, axis="both" if q is a else "y"); q.set_axisbelow(True); q.tick_params(length=0)
        a.set_title(f"KITTI {dz}: hatası bundan küçük noktalar (%)", loc="left", fontsize=11, fontweight="bold"); b.set_title("Ortanca hata (cm), uzaklığa göre", loc="left", fontsize=11, fontweight="bold")
    fig.text(0.055, 0.955, "PG'nin doldurduğu 48 kanalın hatası, gerçek 64 kanala göre", fontsize=14.5, fontweight="bold"); fig.legend([plt.Line2D([], [], color=r, lw=2.4, ls="--" if k == "dogrusal" else "-") for k, _, r in K[::-1]], [a for _, a, _ in K[::-1]], loc="upper left", bbox_to_anchor=(0.047, 0.945), ncol=3, frameon=False, fontsize=11, handlelength=2.2); fig.savefig(f"{C}/tam64/dogruluk.png"); plt.close(fig)


# satır: kol, etiket, renk. İkinci öbekte girdi hep aynı (16 kanal + önceki 9 tarama), öndeki boş hücrelere konan uzaklığın kaynağı değişir
KOLLAR = (("k16", "16 kanal", "#00a383"), ("tam", "PG yalnız 16 kanaldan (ayrı yapı)", "#8c8c8c"), ("k64", "Gerçek 64 kanal", MAVI), ("hk", "Gerçek 64 kanal + önceki 9 tarama", MAVI), None,
          ("ht", "boş bırakıldı", "#8c8c8c"), ("hi", "yalnız LiDAR ara değeri", "#8c8c8c"), ("hg", "gerçek 64 kanalın ölçümü", "#8c8c8c"), ("hc", "yalnız kamera derinliği (PG yok)", "#8c8c8c"), ("hp", "PG + kamera başlangıcı (algoritma)", TUR), ("hq", "algoritma, eski taramalar GPS'siz pozla", "#8c8c8c"))


def degerler(kol, dz, k="ape_yatay"): return [json.load(open(y))[k] for f in range(3) if os.path.exists(y := f"{V}/sonuc/fl/{kol}_{dz}_f{f}/olcu.json")]


def kontrol():
    fig, A = plt.subplots(1, 3, figsize=(14.2, 6.6), dpi=140, facecolor="white", gridspec_kw=dict(left=0.235, right=0.985, top=0.865, bottom=0.065, wspace=0.10)); yer, y = [], 0.0
    for q in KOLLAR: y += 1.05 if q is None else 1.0; yer.append(y)
    for a, dz in zip(A, ("05", "07", "09")):
        enb = max(max(v) for q in KOLLAR if q and (v := degerler(q[0], dz)))
        for q, y in zip(KOLLAR, yer):
            if q is None: continue
            v = degerler(q[0], dz)
            if not v: a.text(enb * 0.01, y, "koşu yok", va="center", fontsize=9.5, color=INK2); continue
            m = float(np.median(v)); a.barh(y, m, height=0.56, color=q[2], zorder=3); u = m
            if len(v) > 1: a.plot([min(v), max(v)], [y, y], color=INK, lw=1.3, zorder=5, solid_capstyle="butt"); [a.plot([w, w], [y - 0.13, y + 0.13], color=INK, lw=1.3, zorder=5) for w in (min(v), max(v))]; u = max(v)
            a.text(u + enb * 0.018, y, vg(m, 2), va="center", fontsize=10.5)
        a.set_ylim(yer[-1] + 0.55, yer[0] - 0.55); a.set_xlim(0, enb * 1.17); a.set_yticks([p for p, q in zip(yer, KOLLAR) if q]); a.set_yticklabels([q[1] for q in KOLLAR if q] if dz == "05" else [], fontsize=10.5, color=INK); a.tick_params(length=0); a.grid(color=IZ, lw=0.8, axis="x"); a.set_axisbelow(True); [a.spines[k].set_visible(False) for k in ("bottom", "left")]; a.xaxis.set_major_formatter(FuncFormatter(lambda x, _: f"{x:g}".replace(".", ","))); a.set_title(f"KITTI {dz}", loc="left", fontsize=11.5, fontweight="bold", pad=8)
        if dz == "05": a.text(-0.012, yer[[q and q[0] for q in KOLLAR].index("ht")] - 0.60, "16 kanal + önceki 9 tarama; öndeki boş hücreler:", fontsize=10.5, color=INK2, va="bottom", ha="left", transform=a.get_yaxis_transform(), clip_on=False)
    fig.text(0.012, 0.945, "Yatay APE (m): kazanç hangi bilgiden geliyor", fontsize=14.5, fontweight="bold"); fig.text(0.985, 0.948, "Çubuk: tekrarların ortancası. Siyah çizgi: en küçük ve en büyük tekrar.", fontsize=10, color=INK2, ha="right"); fig.savefig(f"{C}/kontrol.png"); plt.close(fig)


if __name__ == "__main__": globals()[sys.argv[1]]()
