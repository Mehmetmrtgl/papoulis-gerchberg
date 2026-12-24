#!/usr/bin/env python3
"""Esas yapı (PG yalnız kameranın gördüğü yerde): rastgele karelerde üç matris alt alta: ham 64 kanal, bırakılan 16 kanal (1/4), PG'nin doldurduğu 64 kanal + hata + 3B.
hoca_kare.py [dizi ...] [--kare no,...]  -> docs/hoca/kareler/<dizi>_<kare>.png, KITTI_<dizi>_5_kare.pdf, kareler.json
Kareler tek çekilişle seçilir (numpy default_rng(20261224 + dizi), 5 kare, değiştirmesiz); sonuca bakılıp değiştirilmedi. Bulut Codex'in son sürümünün aynısı (hoca_girdi.coz).
Matrisin satırı LiDAR kanalı (64), sütunu yön; kameranın gördüğü yön aralığı çizilir, kırmızı çizgi kameranın gördüğü bölgenin sınırıdır."""
import json
import os
import sys
from multiprocessing import Pool

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap, ListedColormap, LogNorm  # noqa: E402

V = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, f"{V}/vc")
import hoca_girdi as h  # noqa: E402
import tam64 as t6  # noqa: E402

mo, ko = h.mo, h.ko; CIK = f"{V}/docs/hoca/kareler"; INK, INK2, BOS, KIR = "#191919", "#5f5f5f", "#ececec", "#ec4647"; MAVI, TUR, YES, GRI = "#257de0", "#f47230", "#00a383", "#191919"
UZ = ListedColormap(plt.get_cmap("viridis")(np.linspace(0, 0.95, 256))); UZ.set_bad(BOS); UN = LogNorm(3.5, 60); FARK = LinearSegmentedColormap.from_list("f", ["#0e3d7e", "#257de0", "#9dc8f7", "#f2f2f2", "#f6b3b0", "#ec4647", "#8f1d1f"]); FARK.set_bad("white")
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 11, "text.color": INK, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2, "axes.edgecolor": "#bdbdbd"}); V_ = lambda x, n=0: f"{x:.{n}f}".replace(".", ","); BIN = lambda x: f"{x:,}".replace(",", ".")


def bakis(X):
    """Arkadan-yukarıdan sanal bakış: (u, v, derinlik)."""
    o, hed = np.array([-9.0, 0, 6.5]), np.array([20.0, 0, -1.0]); ile = (hed - o) / np.linalg.norm(hed - o); sag = np.cross(ile, [0, 0, 1.0]); sag /= np.linalg.norm(sag); yuk = np.cross(sag, ile); d = X - o; z = d @ ile
    return d @ sag / z, d @ yuk / z, z


def ciz(is_):
    dz, i = is_; D = ko.Dizi(dz); ekf, M = h.hazirla(D); k = D.kal; Y = h.YOL[dz]; B = f"{V}/veri/bag/{dz}"; al = lambda y: next(h.akis(y, i, i + 1))[2]
    x16, x64, bir = al(f"{B}/lidar_16.bag"), al(f"{B}/lidar_64.bag"), al(Y[0]); n = len(x16) - np.load(Y[1])["ac_yeni_atilan"][i]; K, X, s, p, eski, g, giz, GH, _ = h.coz(D, ekf, M, i, x64, bir, n)
    yeni, eski = bir["xyz"][:n].astype(float), eski["xyz"].astype(float); m = mo.araligi(p); p = p[m]; R, C = [q[m] for q in np.nonzero(s)]
    # bu taramanın noktaları kendi halka numarasıyla (kanal = satır), eski taramaların noktaları açılarıyla, PG kendi hücreleriyle
    G64 = t6.matris(x64)[0]; G16 = t6.maskele(G64); GA = mo.izgara(eski)[0]; GA[R, C] = X[R, C]; GA = np.where(np.isfinite(G16), G16, GA); e = np.full((64, mo.AZB), np.nan); e[R, C] = X[R, C] - GH[R, C]; es = np.isfinite(e[R, C]) & (GH[R, C] > 1) & (GH[R, C] <= 80); f = np.abs(e[R, C][es])
    gor = h.kamerada((mo.ORG + mo.DIR * 20.0).reshape(-1, 3), k).reshape(64, mo.AZB); hk = np.isfinite(GH) & gor; dolu = np.zeros_like(hk); dolu[R, C] = True
    kam = lambda q: q[h.kamerada(q, k)]; ya, ye, yg = kam(yeni), kam(eski), kam(g); oz = dict(dizi=dz, kare=int(i), pg=int(len(p)), olculen=int(len(ya)), eski=int(len(ye)), gercek=int(len(yg)), n=int(es.sum()), dolan=float(100 * (dolu & hk).sum() / hk.sum()), ortanca=float(np.median(f)), alti_20=float((f <= .2).mean() * 100), alti_100=float((f <= 1).mean() * 100))
    fig = plt.figure(figsize=(17.4, 20.0), dpi=110, facecolor="white"); sol, gen = 0.045, 0.93; c0, c1 = 1004 - 238, 1004 + 238; kes = lambda A: A[:, c0:c1][:, ::-1]
    fig.text(sol, 0.978, f"KITTI {dz}, kare {i}", fontsize=19, fontweight="bold")
    fig.text(sol, 0.961, f"Kameranın gördüğü boş hücrelerden PG ile dolan: %{V_(oz['dolan'])}. Ortanca hata: {V_(100 * oz['ortanca'])} cm. Hatası 20 cm'den küçük: %{V_(oz['alti_20'])}; 1 m'den küçük: %{V_(oz['alti_100'])}.", fontsize=13, color=INK2)
    P = [("1. Ham LiDAR: 64 kanal", G64), ("2. Maskelenmiş ham LiDAR: 64 kanalın 16'sı (1/4)", G16), ("3. PG'nin doldurduğu 64 kanal (yalnız kameranın gördüğü yer)", GA), ("PG'nin hatası: PG − ham LiDAR", e)]; y0, yk, ara = 0.932, 0.128, 0.0290
    for j, (ad, A) in enumerate(P):
        a = fig.add_axes([sol, y0 - yk - j * (yk + ara), gen, yk]); son = j == 3; a.imshow(np.ma.masked_invalid(kes(A)), aspect="auto", interpolation="nearest", cmap=FARK if son else UZ, **(dict(vmin=-1, vmax=1) if son else dict(norm=UN))); a.contour(kes(gor).astype(float), levels=[0.5], colors=[KIR], linewidths=1.5)
        a.set_title(ad, loc="left", fontsize=14, fontweight="bold", pad=6); a.set_title(("kırmızı çizgi: kameranın gördüğü bölge; gri: değer yok", "", "", "beyaz: PG noktası yok ya da ham taramada dönüş yok")[j], loc="right", fontsize=11, color=INK2, pad=6); a.set_yticks([0, 15, 31, 47, 63]); a.set_yticklabels(["1", "16", "32", "48", "64"], fontsize=9.5); a.set_ylabel("kanal", fontsize=10.5); a.tick_params(length=0, pad=3); a.set_xticks([0, 119, 238, 357, 475] if son else [])
        if son: a.set_xticklabels(["43° sol", "21° sol", "ön", "21° sağ", "43° sağ"], fontsize=10.5)
    y1 = y0 - 4 * yk - 3 * ara
    for x, cm, nm, t_, l, w in ((sol + 0.02, UZ, UN, [4, 6, 10, 20, 40], ["4", "6", "10", "20", "40 m uzaklık"], 0.32), (sol + 0.56, FARK, plt.Normalize(-1, 1), [-1, -.5, 0, .5, 1], ["1 m yakın", "0,5", "0", "0,5", "1 m uzak"], 0.32)):
        ca = fig.add_axes([x, y1 - 0.030, w, 0.0060]); cb = fig.colorbar(plt.cm.ScalarMappable(nm, cm), cax=ca, orientation="horizontal", ticks=t_, extend="both" if cm is FARK else "neither"); cb.outline.set_visible(False); ca.set_xticklabels(l, fontsize=10); ca.minorticks_off(); ca.tick_params(length=0)
    g3, yb = (gen - 2 * 0.012) / 3, y1 - 0.030 - 0.042 - 0.236; fig.text(sol, yb + 0.236 + 0.006, "Aynı noktalar 3B, aracın arkasından ve yukarıdan (kameranın gördüğü bölge)", fontsize=12.5, color=INK2)
    for j, (B_, ad) in enumerate((([(yg, MAVI)], "ham 64 kanal"), ([(ya, YES)], "16 kanal"), ([(p, TUR), (ye, GRI), (ya, YES)], ""))):
        a = fig.add_axes([sol + j * (g3 + 0.012), yb, g3, 0.236]); a.set_facecolor("#fafafa"); a.set_xticks([]); a.set_yticks([]); U = np.concatenate([np.stack(bakis(b), 1) for b, _ in B_]); col = np.concatenate([np.repeat(np.array([matplotlib.colors.to_rgb(z)]), len(b), 0) for b, z in B_])
        sis = np.clip((U[:, 2] - 12) / 70, 0, 0.62)[:, None]; col = col * (1 - sis) + 0.98 * sis; so = np.argsort(-U[:, 2]); a.scatter(U[so, 0], U[so, 1], c=col[so], s=np.clip(46 / U[so, 2], 0.5, 4), lw=0, rasterized=True); a.set_xlim(-0.52, 0.50); a.set_ylim(-0.30, 0.27)
        if ad: a.text(0.02, 0.955, ad, transform=a.transAxes, va="top", fontsize=11.5)
        else:
            for t_, (z, l) in enumerate(((YES, "bu taramanın 16 kanalı (ölçüm)"), (GRI, "önceki 9 tarama (ölçüm)"), (TUR, "PG (tahmin)"))): a.plot([0.026], [0.945 - 0.062 * t_], "o", ms=6, color=z, transform=a.transAxes); a.text(0.05, 0.945 - 0.062 * t_, l, transform=a.transAxes, va="center", fontsize=10.5)
    fig.savefig(f"{CIK}/{dz}_{i:04d}.png"); plt.close(fig); return oz


if __name__ == "__main__":
    os.makedirs(CIK, exist_ok=True); dl = [a for a in sys.argv[1:] if len(a) == 2 and a.isdigit()] or ["05", "07", "09"]
    sec = {d: sorted(int(x) for x in np.random.default_rng(20261224 + int(d)).choice(ko.Dizi(d).n, 5, replace=False)) for d in dl}
    if "--kare" in sys.argv: sec = {dl[0]: [int(x) for x in sys.argv[sys.argv.index("--kare") + 1].split(",")]}
    isler = [(d, i) for d in sec for i in sec[d]]
    with Pool(min(8, len(isler))) as q: S = q.map(ciz, isler, chunksize=1)
    for z in S: print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in z.items()})
    if "--kare" not in sys.argv:
        from PIL import Image
        for d in sec: Q = [Image.open(f"{CIK}/{d}_{i:04d}.png").convert("RGB") for i in sec[d]]; Q[0].save(f"{CIK}/KITTI_{d}_5_kare.pdf", save_all=True, append_images=Q[1:], resolution=110)
        json.dump(S, open(f"{CIK}/kareler.json", "w"), indent=1, ensure_ascii=False)
