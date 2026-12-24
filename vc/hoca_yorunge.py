#!/usr/bin/env python3
"""Her dizide yörüngeler (kuşbakışı) ve yol boyunca yatay hata: hoca_yorunge.py [dizi ...]  -> docs/hoca/yorunge_<dizi>.png, docs/hoca/yorunge.json
Koşular Codex'in FAST-LIVO2 sonuçları (salt okunur). --tam: PG'nin 64 satırın tamamını doldurduğu biçim (sonuc/fl/tam_*), düz 16, gerçek 64 ve esas yapı (sonuc/fl/hp_*) ile; her kolda üç koşunun ortancası -> docs/hoca/tam64/
Hizalama APE'dekiyle aynı: tek katı dönüşüm, ölçeksiz, bütün yol."""
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import FuncFormatter, MaxNLocator  # noqa: E402
import numpy as np  # noqa: E402

V = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [f"{V}/lvio/kitti", f"{V}/scripts/kitti", f"{V}/vc"]
import keval as kv  # noqa: E402
from keval import kd, ko  # noqa: E402

SG, KN = "/home/mehmet/papoulis-gerchberg-lvio/results/pg_sigma07", "/home/mehmet/papoulis-gerchberg-lvio/results/lvio/kitti_kanal/runs"
KOSU = {"05": dict(k16=f"{KN}/kk_fl_16_05_7", k64=f"{SG}/d05-k64/results/sigma05_d05-k64_1", t=f"{SG}/d05-pgsiz/results/sigma05_d05-pgsiz_1", pg=f"{SG}/d05-s100/results/sigma05_d05-s100_1"),
        "07": dict(k16=f"{KN}/kk_fl_16_07_2", k64=f"{SG}/d07-k64/results/sigma07_d07-k64_1", t=f"{SG}/pgsiz/results/sigma07_pgsiz_2", pg=f"{SG}/s100/results/sigma07_s100_1"),
        "09": dict(k16=f"{KN}/kk_fl_16_09_4", k64=f"{SG}/d09-k64/results/sigma09_d09-k64_1", pg=f"{SG}/d09-s100/results/sigma09_d09-s100_1")}
AD = dict(gt="Referans (GPS/INS)", k16="16 kanal, tek tarama", k64="Gerçek 64 kanal", pg="Algoritma: 16 kanal + 10 tarama + PG")
CIK, KISA, KOLLAR = f"{V}/docs/hoca", ["16 kanal", "Gerçek 64", "Algoritma"], ["k16", "k64", "pg"]


def ortanca(kol, dz):
    """Kolun koşuları içinde yatay APE'si ortanca olan (çiftse iyi olmayan) koşunun klasörü."""
    L = sorted((json.load(open(o))["ape_yatay"], os.path.dirname(o)) for o in (f"{V}/sonuc/fl/{kol}_{dz}_f{f}/olcu.json" for f in range(3)) if os.path.exists(o)); return L[len(L) // 2][1] if L else None


if "--tam" in sys.argv:
    sys.argv.remove("--tam"); CIK += "/tam64"; KISA[:] = ["16 kanal", "PG ile dolu 64", "Gerçek 64", "Esas yapı"]; KOLLAR[:] = ["k16", "pg", "k64", "esk"]; AD.update(k16="16 kanal", pg="PG ile dolu 64 kanal", k64="Gerçek 64 kanal", esk="Esas yapı (PG yalnız önde + 9 eski tarama)")
    KOSU = {dz: q for dz in ("05", "07", "09") for q in [{k: ortanca(kol, dz) for k, kol in (("k16", "k16"), ("pg", "tam"), ("k64", "k64"), ("esk", "hp"))}] if all(q.values())}
RENK = dict(gt="#191919", k64="#257de0", pg="#f47230", k16="#00a383", esk="#b03a9c"); INK, INK2, IZ = "#191919", "#666666", "#e4e4e4"
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.edgecolor": "#c9c9c9", "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2, "text.color": INK, "axes.spines.top": False, "axes.spines.right": False})


VIRGUL = FuncFormatter(lambda x, _: f"{x:g}".replace(".", ",").replace("-", "−"))
# yakın plan: (eksen içindeki yeri, merkez: yolun son yüzdesi, yarı genişlik m); etiket yerleri: başlangıç, bitiş (nokta cinsinden kayma)
YAKIN = {"05": ([0.60, 0.62, 0.39, 0.32], 0.965, 30, (-4, -20), (-24, 14)), "07": ([0.62, 0.045, 0.37, 0.30], 0.94, 8, (-22, 14), (8, 8)), "09": ([0.56, 0.72, 0.43, 0.27], 0.93, 26, (-74, 12), (12, -14))}


def yukle(yol, D):
    e = np.loadtxt(f"{yol}/fastlivo2_poz.txt" if os.path.exists(f"{yol}/fastlivo2_poz.txt") else f"{yol}/tum.txt").reshape(-1, 8); e[:, 0] -= 86400 * np.floor(e[0, 0] / 86400); e = e[np.argsort(e[:, 0])]
    P = kv.ara_deger(kv.velo_cercevesi(e, "imu", D.kal["T_velo_imu"]), D.t_tetik); return P, ~kd.bos(P)


def hizala(P, Q):
    """Q = R P + t (ölçeksiz en küçük kareler)."""
    a, b = P.mean(0), Q.mean(0); U, _, W = np.linalg.svd((Q - b).T @ (P - a)); S = np.diag([1, 1, np.sign(np.linalg.det(U @ W))]); R = U @ S @ W; return R, b - R @ a


SOLA, ALTA = {"05": 0.25, "07": 0.35, "09": 0.5}, {"05": 0.5, "07": 0.9, "09": 0.35}


def coz(dz):
    D = ko.Dizi(dz); G = D.gt()[:, :3, 3]; yol = np.r_[0, np.cumsum(np.linalg.norm(np.diff(G, axis=0), axis=1))]; S = {}
    for k, y in KOSU[dz].items():
        P, ok = yukle(y, D); R, t = hizala(P[ok, 1:4], G[ok]); X = np.full_like(G, np.nan); X[ok] = P[ok, 1:4] @ R.T + t; f = X - G; h = np.hypot(f[:, 0], f[:, 1]); S[k] = dict(X=X, h=h, ape=float(np.sqrt(np.nanmean(h ** 2))), ape3=float(np.sqrt(np.nanmean((f ** 2).sum(1)))), enb=float(np.nanmax(h)), ok=ok)
    return D, G, yol, S


def ciz(dz):
    D, G, yol, S = coz(dz); KM = yol / 1000; fig = plt.figure(figsize=(13.2, 7.4), dpi=150, facecolor="white"); g = fig.add_gridspec(2, 2, width_ratios=[1.32, 1], height_ratios=[1, 1], left=0.055, right=0.975, top=0.86, bottom=0.085, wspace=0.17, hspace=0.36)
    a = fig.add_subplot(g[:, 0]); b, c = fig.add_subplot(g[0, 1]), fig.add_subplot(g[1, 1])
    dik = np.ptp(G[:, 1]) > 1.25 * np.ptp(G[:, 0]); u, v = (1, 0) if dik else (0, 1)
    a.plot(G[:, u], G[:, v], color=RENK["gt"], lw=2.6, solid_capstyle="round", zorder=2)
    for j, k in enumerate(KOLLAR): a.plot(S[k]["X"][:, u], S[k]["X"][:, v], color=RENK[k], lw=1.5, solid_capstyle="round", zorder=3 + j)
    a.plot(*G[0, [u, v]], "o", ms=9, mfc="white", mec=INK, mew=1.8, zorder=9); a.plot(*G[-1, [u, v]], "s", ms=8, mfc=INK, mec="white", mew=1.5, zorder=9)
    yer, pay, yg, e0, e1 = YAKIN[dz]; a.annotate("başlangıç", G[0, [u, v]], xytext=e0, textcoords="offset points", fontsize=9, color=INK2); a.annotate("bitiş", G[-1, [u, v]], xytext=e1, textcoords="offset points", fontsize=9, color=INK2)
    z = a.inset_axes(yer); m = G[np.searchsorted(yol, pay * yol[-1])][[u, v]]; z.plot(G[:, u], G[:, v], color=RENK["gt"], lw=3.2)
    for k in KOLLAR: z.plot(S[k]["X"][:, u], S[k]["X"][:, v], color=RENK[k], lw=2)
    z.set_aspect("equal"); z.set_xlim(m[0] - yg, m[0] + yg); z.set_xticks([]); z.set_yticks([]); [q.set_visible(True) for q in z.spines.values()]; [q.set_color("#9a9a9a") for q in z.spines.values()]
    a.set_aspect("equal", adjustable="box"); a.margins(0.05); lx, ly = a.get_xlim(), a.get_ylim(); kutu = a.get_position(); fw, fh = fig.get_size_inches(); hed = (kutu.width * fw) / (kutu.height * fh); gx, gy = lx[1] - lx[0], ly[1] - ly[0]
    if gx / gy < hed: gx2 = gy * hed; lx = (lx[0] - (gx2 - gx) * SOLA[dz], lx[1] + (gx2 - gx) * (1 - SOLA[dz])); gx = gx2
    else: gy2 = gx / hed; ly = (ly[0] - (gy2 - gy) * ALTA[dz], ly[1] + (gy2 - gy) * (1 - ALTA[dz])); gy = gy2
    a.set_xlim(lx); a.set_ylim(ly); zy = yg * (yer[3] * kutu.height * fh) / (yer[2] * kutu.width * fw); z.set_ylim(m[1] - zy, m[1] + zy); [q.set_visible(False) for q in a.indicate_inset_zoom(z, edgecolor="#7a7a7a", alpha=1, lw=1.2)[1]]
    z.text(0.03, 0.05, f"kutudaki yer, yakından ({2 * yg} m)", transform=z.transAxes, va="bottom", fontsize=8.5, color=INK2, bbox=dict(fc="white", ec="none", pad=1.5, alpha=0.85))
    a.grid(color=IZ, lw=0.8); a.set_axisbelow(True); a.set_xlabel("m"); a.set_ylabel("m"); a.set_title("Yörüngeler, kuşbakışı", loc="left", fontsize=11, fontweight="bold")
    for k in KOLLAR: b.plot(KM, S[k]["h"], color=RENK[k], lw=2, solid_capstyle="round")
    [q.set_major_formatter(VIRGUL) for q in (b.xaxis, b.yaxis, a.xaxis, a.yaxis, c.xaxis)]; b.set_ylim(0, None); b.set_xlim(0, KM[-1]); b.grid(color=IZ, lw=0.8, axis="y"); b.set_axisbelow(True); b.set_xlabel("yol (km)"); b.set_title("Referanstan yatay uzaklık (m), yol boyunca", loc="left", fontsize=11, fontweight="bold")
    ks = KOLLAR; y = np.arange(len(ks))[::-1]; w = [S[k]["ape"] for k in ks]; c.barh(y, w, height=0.42, color=[RENK[k] for k in ks]); c.set_yticks(y); c.set_yticklabels(KISA, color=INK, fontsize=10); c.tick_params(axis="y", length=0); c.set_xlim(0, max(w) * 1.18); c.grid(color=IZ, lw=0.8, axis="x"); c.set_axisbelow(True); c.spines["bottom"].set_visible(False)
    for yy, ww in zip(y, w): c.text(ww + max(w) * 0.015, yy, f"{ww:.2f} m".replace(".", ","), va="center", fontsize=10.5, color=INK)
    c.set_title("Yatay APE (bütün yolun karesel ortalaması)", loc="left", fontsize=11, fontweight="bold")
    fig.text(0.055, 0.955, f"KITTI {dz}: {yol[-1]/1000:.1f} km, {D.n} kare".replace(".", ","), fontsize=14.5, fontweight="bold"); h = [plt.Line2D([], [], color=RENK[k], lw=2.6 if k == "gt" else 2.2) for k in ("gt", *KOLLAR)]
    fig.legend(h, [AD[k] for k in ("gt", *KOLLAR)], loc="upper left", bbox_to_anchor=(0.047, 0.948), ncol=5, frameon=False, fontsize=10.5, handlelength=1.6, columnspacing=1.6)
    fig.savefig(f"{CIK}/yorunge_{dz}.png"); plt.close(fig)
    P = S["pg"]; Q = S["k64"]; o = P["ok"] & Q["ok"]; R, t = hizala(P["X"][o], Q["X"][o]); f = P["X"][o] @ R.T + t - Q["X"][o]
    return dict(dizi=dz, yol_m=float(yol[-1]), kosular={k: KOSU[dz][k].split("/")[-1] for k in S}, ape_yatay={k: S[k]["ape"] for k in S}, ape_3b={k: S[k]["ape3"] for k in S}, en_buyuk_yatay={k: S[k]["enb"] for k in S}, pg_gercek64_yatay=float(np.sqrt((f[:, :2] ** 2).sum(1).mean())), pg_gercek64_3b=float(np.sqrt((f ** 2).sum(1).mean())))


if __name__ == "__main__":
    J = {d: ciz(d) for d in (sys.argv[1:] or KOSU)}; json.dump(J, open(f"{CIK}/yorunge.json", "w"), indent=1, ensure_ascii=False)
    for d, j in J.items(): print(d, {k: round(v, 3) for k, v in j["ape_yatay"].items()}, "3B", {k: round(v, 3) for k, v in j["ape_3b"].items()}, "| algoritma-gerçek 64 farkı yatay", round(j["pg_gercek64_yatay"], 3), "3B", round(j["pg_gercek64_3b"], 3))
