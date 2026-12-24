#!/usr/bin/env python3
"""Algoritma neden gerçek 64 kanaldan düşük APE veriyor? Yön hatası yol boyunca, LiDAR'ın açı hatası dururken ve düzeltilince: hoca_neden.py -> docs/hoca/neden.png, docs/hoca/neden.json
Yön hatası, APE'de kullanılan en iyi oturtmadan sonra ölçülür (0 = doğru yön; eksi = sağa kayma). Çizgi: faz b (f1) koşusu."""
import glob, json, os, sys
V = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [f"{V}/vc"]
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import hoca_yorunge as hy
ko = hy.ko; INK, INK2, IZ = "#191919", "#666666", "#e4e4e4"; R64, RPG = hy.RENK["k64"], hy.RENK["pg"]; vg = lambda x, n=2: f"{x:.{n}f}".replace(".", ",")
SAT = (("LiDAR'ın açı hatası dururken (bugüne kadarki koşular)", ("k64", "hp")), ("LiDAR'ın açı hatası düzeltilince", ("nk64kalyat", "ndp"))); DZ = ("05", "07", "09")
yk = lambda R: np.unwrap(np.arctan2(R[..., 1, 0], R[..., 0, 0]))


def egri(kol, dz, D, G, s):
    P, ok = hy.yukle(f"{V}/sonuc/fl/{kol}_{dz}_f1", D); i = np.flatnonzero(ok); p, g = P[i, 1:3], G[i, :2, 3]; a, b = p - p.mean(0), g - g.mean(0); u, _, vt = np.linalg.svd(a.T @ b); R = vt.T @ np.diag([1, np.sign(np.linalg.det(vt.T @ u.T))]) @ u.T
    e = yk(ko.quat_matris(P[i, 4:8])) - yk(G[i, :3, :3]); e = np.degrees((e + np.arctan2(R[1, 0], R[0, 0]) + np.pi) % (2 * np.pi) - np.pi); return s[i], e


def olc(kol, dz, D, G, s):
    """Fazların hepsi için: yolla biriken yön kayması (°/100 m; yol ve dönüş açısı birlikte oturtulur, vc/neden/yon.py) ve yön GT'den alınınca kalan yatay APE (vc/neden/ayir.py)."""
    O = dict(ape=ape(kol, dz), kayma=[], yonsuz=[]); yg = yk(G[:, :3, :3])
    for y in sorted(glob.glob(f"{V}/sonuc/fl/{kol}_{dz}_f*/olcu.json")):
        P, ok = hy.yukle(y[:-10], D); i = np.flatnonzero(ok); a, b = yk(ko.quat_matris(P[i, 4:8])), yg[i]; e = np.degrees(a - b); A = np.c_[s[i] / 100, (b - b[0]) / (2 * np.pi), np.ones(len(i))]; O["kayma"].append(float(np.linalg.lstsq(A, e, rcond=None)[0][0]))
        a = a - np.mean((a - b)[:5]); dp = np.diff(P[i, 1:3], axis=0); o = np.radians(np.mean(e[:5])); q = (a[1:] + a[:-1]) / 2 + o - (b[1:] + b[:-1]) / 2; c, z = np.cos(-q), np.sin(-q); O["yonsuz"].append(float(oturt(np.r_[[[0, 0]], np.cumsum(np.c_[c * dp[:, 0] - z * dp[:, 1], z * dp[:, 0] + c * dp[:, 1]], 0)], G[i, :2, 3])))
    return O


def oturt(p, g):
    a, b = p - p.mean(0), g - g.mean(0); u, _, vt = np.linalg.svd(a.T @ b); R = vt.T @ np.diag([1, np.sign(np.linalg.det(vt.T @ u.T))]) @ u.T; return np.sqrt((((a @ R.T) - b) ** 2).sum(1).mean())


def ape(kol, dz): return [json.load(open(y))["ape_yatay"] for y in sorted(glob.glob(f"{V}/sonuc/fl/{kol}_{dz}_f*/olcu.json"))]


def main():
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10.5, "text.color": INK, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2, "axes.edgecolor": "#c9c9c9", "axes.spines.top": False, "axes.spines.right": False})
    fig, A = plt.subplots(2, 3, figsize=(14.2, 7.9), dpi=140, facecolor="white", sharey=True, gridspec_kw=dict(left=0.055, right=0.985, top=0.80, bottom=0.075, wspace=0.07, hspace=0.42)); O = {}
    for j, dz in enumerate(DZ):
        D = ko.Dizi(dz); G = D.gt(); s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(G[:, :3, 3], axis=0), axis=1))]
        for i, (_, K) in enumerate(SAT):
            a = A[i, j]; a.axhline(0, color=INK, lw=1.1, zorder=2); m = [float(np.median(ape(k, dz))) for k in K]
            for k, r in zip(K, (R64, RPG)): x, e = egri(k, dz, D, G, s); a.plot(x, np.convolve(np.pad(e, 10, "edge"), np.ones(21) / 21, "valid"), color=r, lw=2, zorder=3)
            a.text(0, 1.035, f"{dz}   APE:", transform=a.transAxes, fontsize=10.5, fontweight="bold"); a.text(0.24, 1.035, f"gerçek 64 {vg(m[0])} m", transform=a.transAxes, fontsize=10.5, color=INK); a.text(0.62, 1.035, f"algoritma {vg(m[1])} m", transform=a.transAxes, fontsize=10.5, color=INK)
            a.plot([0.205, 0.23], [1.05] * 2, transform=a.transAxes, color=R64, lw=3, clip_on=False); a.plot([0.585, 0.61], [1.05] * 2, transform=a.transAxes, color=RPG, lw=3, clip_on=False)
            a.set_ylim(-3, 3); a.set_xlim(0, s[-1]); a.grid(color=IZ, lw=0.8); a.set_axisbelow(True); a.tick_params(length=0); a.set_xlabel("gidilen yol (m)" if i else "")
            if j == 0: a.set_ylabel("yön hatası (°)")
    for dz in DZ: D = ko.Dizi(dz); G = D.gt(); s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(G[:, :3, 3], axis=0), axis=1))]; O[dz] = {k: olc(k, dz, D, G, s) for k in ("k16", "k64", "ht", "hg", "hp", "nk16kal", "nk64kalyat", "ndt", "ndg", "ndp", "nk64yan", "nk64agir", "nk64uc", "nk64alti", "nk64on")}
    fig.text(0.055, 0.957, "Aracın yön hatası yol boyunca: çizgi 0'dan ne kadar uzaklaşırsa APE o kadar büyür", fontsize=14.5, fontweight="bold")
    for i, (b, _) in enumerate(SAT): fig.text(0.055, A[i, 0].get_position().y1 + 0.05, b, fontsize=12, color=INK2)
    fig.legend([plt.Line2D([], [], color=c, lw=2.4) for c in (R64, RPG)], ["Gerçek 64 kanal", "Algoritma (16 kanal + önceki 9 tarama + PG)"], loc="upper left", bbox_to_anchor=(0.047, 0.945), ncol=2, frameon=False, fontsize=10.5)
    fig.savefig(f"{V}/docs/hoca/neden.png"); json.dump(O, open(f"{V}/docs/hoca/neden.json", "w"), indent=1); print(json.dumps(O))


if __name__ == "__main__": main()
