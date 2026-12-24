#!/usr/bin/env python3
"""Üç matris alt alta: ham 64 kanal, bırakılan 16 kanal, PG'nin doldurduğu 64 kanal (bütün çevre) + yakın plan + 3B: tam64_kare.py [dizi ...] [--kare no,...] [--uc: yalnız üç matris, büyük] [--dort: esas yapının matrisi de]
-> docs/hoca/tam64/<dizi>_<kare>.png, KITTI_<dizi>_5_kare.pdf, kareler.json. Kareler hoca_kare.py ile aynı tek çekiliş."""
import json
import os
import sys
from multiprocessing import Pool

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap, ListedColormap, LogNorm  # noqa: E402

import tam64 as t  # noqa: E402

h, ko, mo = t.h, t.ko, t.mo; CIK = f"{t.V}/docs/hoca/tam64"; INK, INK2, BOS = "#191919", "#5f5f5f", "#ececec"
UZ = ListedColormap(plt.get_cmap("viridis")(np.linspace(0, 0.95, 256))); UZ.set_bad(BOS); UN = LogNorm(3.5, 60); FARK = LinearSegmentedColormap.from_list("f", ["#0e3d7e", "#257de0", "#9dc8f7", "#f2f2f2", "#f6b3b0", "#ec4647", "#8f1d1f"]); FARK.set_bad("white")
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 11, "text.color": INK, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2, "axes.edgecolor": "#bdbdbd"}); V_ = lambda x, n=1: f"{x:.{n}f}".replace(".", ","); BIN = lambda x: f"{x:,}".replace(",", ".")


def bakis(X):
    """Arkadan ve yukarıdan sanal bakış: (u, v, derinlik)."""
    o, hed = np.array([-17.0, 0, 13.0]), np.array([9.0, 0, -2.0]); ile = (hed - o) / np.linalg.norm(hed - o); sag = np.cross(ile, [0, 0, 1.0]); sag /= np.linalg.norm(sag); yuk = np.cross(sag, ile); d = X - o; z = d @ ile; z = np.where(z > 1, z, np.nan)
    return d @ sag / z, d @ yuk / z, z


def onceki(D, i):
    """Esas yapının (Codex'in son sürümü) aynı karedeki 64 satırlı matrisi: 16 kanal + önceki 9 tarama + yalnız kameranın gördüğü yerde PG."""
    ekf, M = h.hazirla(D); Y = h.YOL[D.dizi]; B = f"{t.V}/veri/bag/{D.dizi}"; al = lambda y: next(h.akis(y, i, i + 1))[2]; x16, x64, bir = al(f"{B}/lidar_16.bag"), al(f"{B}/lidar_64.bag"), al(Y[0]); n = len(x16) - np.load(Y[1])["ac_yeni_atilan"][i]
    K, X, s, p, *_ = h.coz(D, ekf, M, i, x64, bir, n); R, C = [q[mo.araligi(p)] for q in np.nonzero(s)]; G = K.G.copy(); G[R, C] = X[R, C]; return G


def uc(is_, dort=False):
    """Yalnız matrisler (rapor için): docs/hoca/tam64/uc_matris_<dizi>_<kare>.png; dort: esas yapının matrisi de (dort_matris_...)"""
    dz, i = is_; D = ko.Dizi(dz); G, _ = t.matris(next(h.akis(f"{t.V}/veri/bag/{dz}/lidar_64.bag", i, i + 1))[2]); M = t.maskele(G); X, s = t.doldur(M, t.stereo(D, i), D.kal, **t.AYAR)
    P = [("1. Ham LiDAR: 64 kanal", G), ("2. Maskelenmiş ham LiDAR: 64 kanalın 16'sı (1/4)", M)] + ([("3. Esas yapı: 16 kanal + önceki 9 tarama, PG yalnız kameranın gördüğü yerde (ön)", onceki(D, i)), ("4. Ayrı yapı: yalnız 16 kanaldan, PG boş satırları 360° doldurur", X)] if dort else [("3. PG'nin doldurduğu 64 kanal", X)])
    H = 0.55 + 2.82 * len(P) + 0.62; fig = plt.figure(figsize=(15.2, H), dpi=130, facecolor="white"); sol, gen, yk = 0.048, 0.94, 2.23 / H
    for j, (ad, A) in enumerate(P):
        a = fig.add_axes([sol, 1 - (0.43 + 2.23 + j * 2.82) / H, gen, yk]); a.imshow(np.ma.masked_invalid(A[:, ::-1]), aspect="auto", interpolation="nearest", cmap=UZ, norm=UN); a.set_title(ad, loc="left", fontsize=14.5, fontweight="bold", pad=6); a.set_yticks([0, 15, 31, 47, 63]); a.set_yticklabels(["1", "16", "32", "48", "64"], fontsize=10); a.set_ylabel("kanal", fontsize=11); a.tick_params(length=0, pad=3); son = j == len(P) - 1; a.set_xticks([0, 502, 1004, 1506, 2007] if son else [])
        if son: a.set_xticklabels(["arka", "sol", "ön", "sağ", "arka"], fontsize=11.5)
    ca = fig.add_axes([sol + 0.32, 0.36 / H, 0.30, 0.11 / H]); cb = fig.colorbar(plt.cm.ScalarMappable(UN, UZ), cax=ca, orientation="horizontal", ticks=[4, 6, 10, 20, 40]); cb.outline.set_visible(False); ca.set_xticklabels(["4", "6", "10", "20", "40 m uzaklık"], fontsize=10.5); ca.minorticks_off(); ca.tick_params(length=0); fig.text(sol, 0.36 / H, f"KITTI {dz}, kare {i}. Gri: değer yok.", fontsize=11, color=INK2)
    fig.savefig(f"{CIK}/{'dort' if dort else 'uc'}_matris_{dz}_{i:04d}.png"); plt.close(fig); return dz, i


def ciz(is_):
    dz, i = is_; D = ko.Dizi(dz); x = next(h.akis(f"{t.V}/veri/bag/{dz}/lidar_64.bag", i, i + 1))[2]; G, _ = t.matris(x); M = t.maskele(G); X, s = t.doldur(M, t.stereo(D, i), D.kal, **t.AYAR); giz = np.isfinite(G) & (G > 1) & (G <= 80); giz[t.BIRAK] = False
    e = np.where(s & giz, X - G, np.nan); o = t.olcu(e[np.isfinite(e)]); oz = dict(dizi=dz, kare=int(i), ham=int(np.isfinite(G).sum()), girdi=int(np.isfinite(M).sum()), pg=int(s.sum()), dolan=float(100 * (s & giz).sum() / giz.sum()), karsiliksiz=float(100 * (s & ~np.isfinite(G)).sum() / s.sum()), **o)
    fig = plt.figure(figsize=(20.4, 20.2), dpi=110, facecolor="white"); sol, gen = 0.045, 0.94
    fig.text(sol, 0.978, f"KITTI {dz}, kare {i}", fontsize=20, fontweight="bold")
    fig.text(sol, 0.962, f"Eksik 48 kanaldaki gerçek noktalardan dolan: %{V_(oz['dolan'], 0)}. Ortanca hata: {V_(100 * o['ortanca'], 0)} cm. Hatası 20 cm'den küçük: %{V_(o['a20'], 0)}; 1 m'den küçük: %{V_(o['a100'], 0)}.", fontsize=13.5, color=INK2)
    P = [("1. Ham LiDAR, 64 kanal", G, f"{BIN(oz['ham'])} dolu hücre"), ("2. Maskelenmiş ham LiDAR: 64 kanalın 16'sı (1/4)", M, f"{BIN(oz['girdi'])} dolu hücre"), ("3. PG'nin doldurduğu 64 kanal", X, f"16 kanal ölçüm + 48 kanal PG, {BIN(oz['girdi'] + oz['pg'])} dolu hücre")]; y0, yk, ara = 0.9265, 0.100, 0.0330
    for j, (ad, A, alt) in enumerate(P + [("PG'nin hatası: PG − ham LiDAR", e, "beyaz: ölçülen 16 kanal ya da ham taramada dönüş yok")]):
        a = fig.add_axes([sol, y0 - yk - j * (yk + ara), gen, yk]); f = j == 3; a.imshow(np.ma.masked_invalid(A[:, ::-1]), aspect="auto", interpolation="nearest", cmap=FARK if f else UZ, **(dict(vmin=-1, vmax=1) if f else dict(norm=UN)))
        a.set_title(ad, loc="left", fontsize=14, fontweight="bold", pad=6); a.set_title(alt, loc="right", fontsize=11.5, color=INK2, pad=6); a.set_yticks([0, 15, 31, 47, 63]); a.set_yticklabels(["1", "16", "32", "48", "64"], fontsize=9.5); a.set_ylabel("kanal", fontsize=10.5); a.tick_params(length=0, pad=3)
        if j == 3: a.set_xticks([0, 502, 1004, 1506, 2007]); a.set_xticklabels(["arka", "sol", "ön", "sağ", "arka"], fontsize=11)
        else: a.set_xticks([])
        if j < 3: q0, q1 = 1004 - 120, 1004 + 120; a.add_patch(plt.Rectangle((q0, -0.5), q1 - q0, 64, fill=False, ec="#ec4647", lw=1.6))
    y1 = y0 - 4 * yk - 3 * ara; ca = fig.add_axes([sol + 0.10, y1 - 0.024, 0.30, 0.0055]); cb = fig.colorbar(plt.cm.ScalarMappable(UN, UZ), cax=ca, orientation="horizontal", ticks=[4, 6, 10, 20, 40]); cb.outline.set_visible(False); ca.set_xticklabels(["4", "6", "10", "20", "40 m uzaklık"], fontsize=10); ca.minorticks_off(); ca.tick_params(length=0)
    ca = fig.add_axes([sol + 0.56, y1 - 0.024, 0.30, 0.0055]); cb = fig.colorbar(plt.cm.ScalarMappable(plt.Normalize(-1, 1), FARK), cax=ca, orientation="horizontal", ticks=[-1, -.5, 0, .5, 1], extend="both"); cb.outline.set_visible(False); ca.set_xticklabels(["1 m yakın", "0,5", "0", "0,5", "1 m uzak"], fontsize=10); ca.tick_params(length=0)
    g3 = (gen - 2 * 0.012) / 3; yz = y1 - 0.024 - 0.036 - 0.148; fig.text(sol, yz + 0.148 + 0.006, "Kırmızı çerçeve yakından: her satır bir kanal", fontsize=12.5, color=INK2); yb = yz - 0.030 - 0.176; fig.text(sol, yb + 0.176 + 0.006, "Aynı noktalar 3B, aracın arkasından ve yukarıdan", fontsize=12.5, color=INK2)
    dolu = np.isfinite(G); B = [(t.noktalar(np.where(dolu, G, 1), dolu), "#257de0"), (t.noktalar(np.where(np.isfinite(M), M, 1), np.isfinite(M)), "#00b894"), (t.noktalar(np.where(s, X, 1), s), "#f47230")]
    for j, (ad, A, _) in enumerate(P):
        a = fig.add_axes([sol + j * (g3 + 0.012), yz, g3, 0.148]); a.imshow(np.ma.masked_invalid(A[:, ::-1][:, q0:q1]), aspect="auto", interpolation="nearest", cmap=UZ, norm=UN); a.set_xticks([]); a.tick_params(length=0, pad=3); a.set_yticks([0, 15, 31, 47, 63] if j == 0 else []); a.set_yticklabels(["1", "16", "32", "48", "64"] if j == 0 else [], fontsize=9.5)
        a = fig.add_axes([sol + j * (g3 + 0.012), yb, g3, 0.176]); a.set_facecolor("#fafafa"); a.set_xticks([]); a.set_yticks([]); K = [B[0]] if j == 0 else ([B[1]] if j == 1 else [B[2], B[1]]); U = np.concatenate([np.stack(bakis(b), 1) for b, _ in K]); col = np.concatenate([np.repeat(np.array([matplotlib.colors.to_rgb(z)]), len(b), 0) for b, z in K])
        sis = np.clip((np.nan_to_num(U[:, 2]) - 18) / 60, 0, 0.7)[:, None]; col = col * (1 - sis) + 0.98 * sis; so = np.argsort(-np.nan_to_num(U[:, 2])); a.scatter(U[so, 0], U[so, 1], c=col[so], s=1.5, lw=0, rasterized=True); a.set_xlim(-0.80, 0.80); a.set_ylim(-0.42, 0.33)
        a.text(0.015, 0.955, ("ham 64 kanal", "16 kanal", "16 kanal (yeşil) + PG'nin 48 kanalı (turuncu)")[j], transform=a.transAxes, va="top", fontsize=11.5)
    fig.savefig(f"{CIK}/{dz}_{i:04d}.png"); plt.close(fig); return oz


if __name__ == "__main__":
    os.makedirs(CIK, exist_ok=True); dl = [a for a in sys.argv[1:] if len(a) == 2 and a.isdigit()] or ["05", "07", "09"]; sec = {d: sorted(int(x) for x in np.random.default_rng(20261224 + int(d)).choice(ko.Dizi(d).n, 5, replace=False)) for d in dl}
    if "--kare" in sys.argv: sec = {dl[0]: [int(x) for x in sys.argv[sys.argv.index("--kare") + 1].split(",")]}
    isler = [(d, i) for d in sec for i in sec[d]]
    if "--uc" in sys.argv or "--dort" in sys.argv: print([uc(x, "--dort" in sys.argv) for x in isler]); sys.exit()
    with Pool(min(8, len(isler))) as p: S = p.map(ciz, isler, chunksize=1)
    for z in S: print(z)
    if "--kare" not in sys.argv:
        from PIL import Image
        for d in sec: Q = [Image.open(f"{CIK}/{d}_{i:04d}.png").convert("RGB") for i in sec[d]]; Q[0].save(f"{CIK}/KITTI_{d}_5_kare.pdf", save_all=True, append_images=Q[1:], resolution=110)
        json.dump(S, open(f"{CIK}/kareler.json", "w"), indent=1, ensure_ascii=False)
