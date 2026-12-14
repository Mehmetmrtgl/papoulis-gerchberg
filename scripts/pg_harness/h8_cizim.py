#!/usr/bin/env python3
"""H8 grafikleri (h8_ozet.py'nin h8_metrik.json'u ve h8_dogruluk.py kayıtlarından). PNG'ler --cikti dizinine.
1. h8_uzaklik.png: medyan |göreli hata| – uzaklık (düz bölümler; LU = 1 ve LU = 10 yan yana, aynı ölçek)
2. h8_bosluk.png: ZED-geçerli / boşluğa yakın / boşluktan uzak / ZED-geçersiz (düz; ZED-geçersizde PG iç değeriyle);
   varsayılan, (a) maskeli, (b) ZED başlangıcı, tez başlangıcı ve ZED
2b. h8_lidar_uzaklik.png: en yakın görünür LiDAR pikseline uzaklığa göre (düz; ZED, varsayılan, (a), (b), doğrusal ara)
3. h8_kenar.png: düz yüzey / kenar / tek yanlı (düz bölümler)
4. h8_orb_sapma.png: işaretli göreli medyan hata, pg kolunun ORB noktalarına ≤ 2 px ve bütün noktalar (düz bölümler)
5. h8_duz_donus.png: düz bölümler ve dönüşler
6. h8_ornek_N.png: örnek karelerde kaynak noktaların işaretli göreli hatası; ZED, PG varsayılan ve (a) yan yana
Kullanım: h8_cizim.py [--cikti DİZİN] [--kayit 'h8_p*.npz']
"""
import argparse
import glob
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

KOK = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "results")
# Yöntem başına sabit renk ve işaret (Okabe–Ito; renk körlüğüne dayanıklı, ayrıca işaret şekli ikinci kodlama)
RENK = {"zed": ("ZED ham", "#0072B2", "o"), "pg_L": ("PG varsayılan", "#D55E00", "s"),
        "pg_T": ("PG varsayılan, tez başl.", "#CC79A7", "D"), "pg_tez": ("PG tez", "#E69F00", "^"),
        "nn": ("en yakın LiDAR", "#009E73", "v"), "ara": ("halkalar arası doğrusal", "#56B4E9", "P"),
        "pg_M": ("PG (a) maskeli süzgeç", "#000000", "X"), "pg_Z": ("PG (b) ZED başlangıcı", "#F0E442", "*")}
ANA = ["zed", "pg_L", "pg_T", "pg_tez", "nn", "ara"]
VARY = ["zed", "pg_L", "pg_M", "pg_Z", "pg_T"]
VARY_L = ["zed", "pg_L", "pg_M", "pg_Z", "ara"]
Y = [(y,) + RENK[y] for y in ANA]


def seri(liste):
    return [(y,) + RENK[y] for y in liste]
MUREKKEP, IZGARA = "#333333", "#DDDDDD"
plt.rcParams.update({"font.size": 10, "text.color": MUREKKEP, "axes.labelcolor": MUREKKEP, "xtick.color": MUREKKEP,
                     "ytick.color": MUREKKEP, "axes.edgecolor": "#888888", "axes.spines.top": False,
                     "axes.spines.right": False, "axes.grid": True, "grid.color": IZGARA, "grid.linewidth": 0.6,
                     "savefig.dpi": 130, "figure.dpi": 130})
IRAK = LinearSegmentedColormap.from_list("irak", ["#0072B2", "#BBBBBB", "#D55E00"])  # yakın (−) / 0 / uzak (+)


def deger(M, duzen, girdi, grup, ayrim, y, metrik, ic_gecersiz=False):
    yk = y
    if ic_gecersiz and y.startswith("pg") and ayrim == "ZED-geçersiz":
        yk = y + "_ic"
    try:
        return M[duzen][girdi][grup][ayrim][yk][metrik]
    except KeyError:
        return [np.nan, np.nan, np.nan]


def nokta_grafik(ax, M, kategoriler, girdi, grup, metrik, yuzde=True, ic_gecersiz=False, sifir=False, yontem=None,
                 sinir=None):
    """Kategoriler y ekseninde; her yöntem bir renkte nokta ve %95 aralık. sinir: x ekseninin üst sınırı; ötesindeki
    noktalar sınırda üçgenle ve değeriyle gösterilir."""
    YY = seri(yontem) if yontem else Y
    n = len(YY)
    def kaynak_sayisi(k):
        """kategorideki kaynak sayısı = geçerli tahmin / kapsama (kapsaması olan bir yöntemden)"""
        for yk in ("nn", "pg_L_ic", "zed", "pg_L"):
            try:
                x = M["ana"][girdi][grup][k][yk]
            except KeyError:
                continue
            if x["kapsama"][0] > 0:
                return int(round(x["n"] / x["kapsama"][0]))
        return 0
    for i, (y, ad, renk, isaret) in enumerate(YY):
        for j, k in enumerate(kategoriler):
            v, lo, hi = deger(M, "ana", girdi, grup, k, y, metrik, ic_gecersiz)
            if not np.isfinite(v):
                continue
            c = 100 if yuzde else 1
            yy = j + (i - (n - 1) / 2) * 0.12
            if sinir is not None and c * v > sinir:
                ax.plot(sinir, yy, marker=">", color=renk, ms=7, mec="#333333" if renk == "#F0E442" else "white", mew=0.6,
                        label=ad if j == 0 else None, clip_on=False)
                ax.annotate(f"{c * v:.0f}", (sinir, yy), xytext=(-4, 0), textcoords="offset points", ha="right",
                            va="center", fontsize=7, color=MUREKKEP)
                continue
            ax.errorbar(c * v, yy, xerr=[[c * (v - lo)], [c * (hi - v)]], fmt=isaret, color=renk, ms=7, lw=1.2,
                        capsize=0, label=ad if j == 0 else None, mec="#333333" if renk == "#F0E442" else "white", mew=0.6)
    ax.set_yticks(range(len(kategoriler)))
    ax.set_yticklabels(kategoriler, fontsize=8)
    for j, k in enumerate(kategoriler):
        ax.text(0.99, j - 0.42, f"n = {kaynak_sayisi(k):,}".replace(",", " "), transform=ax.get_yaxis_transform(),
                ha="right", va="center", fontsize=7, color="#666666")
    ax.invert_yaxis()
    ax.grid(axis="y", visible=False)
    if sinir is not None:
        ax.set_xlim(0, sinir)
    if sifir:
        ax.axvline(0, color="#888888", lw=0.8)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--cikti", default=os.path.join(KOK, "h8"))
    p.add_argument("--kayit", default=os.path.join(KOK, "h8", "h8_p*.npz"))
    a = p.parse_args()
    J = json.load(open(os.path.join(a.cikti, "h8_metrik.json")))
    M = J["metrik"]
    nd = J["kare_tur"]

    # 1. uzaklık
    fig, axs = plt.subplots(1, 2, figsize=(10, 4), sharey=True)
    bins = ["0–5 m", "5–10 m", "10–20 m", "20+ m"]
    for ax, gi in zip(axs, ("H1", "H10")):
        for y, ad, renk, isaret in Y:
            v = np.array([deger(M, "ana", gi, "duz", b, y, "medyan_goreli") for b in bins]) * 100
            ax.errorbar(np.arange(4), v[:, 0], yerr=[v[:, 0] - v[:, 1], v[:, 2] - v[:, 0]], color=renk, marker=isaret,
                        ms=6, lw=1.6, capsize=0, label=ad, mec="white", mew=0.6)
        ax.set_xticks(range(4))
        ax.set_xticklabels(bins)
        ax.set_title(f"{'LU = 1' if gi == 'H1' else 'LU = 10'} (canlı)", fontsize=10)
        ax.set_xlabel("kaynak noktanın derinliği")
    axs[0].set_ylabel("medyan |göreli hata| (%)")
    axs[1].legend(frameon=False, fontsize=8, loc="upper left")
    fig.suptitle(f"Saklanan LiDAR'a uzaklık, düz bölümler ({nd['duz']} kare); çubuk: bootstrap %95", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(a.cikti, "h8_uzaklik.png"))
    plt.close(fig)

    # 2. boşluk ayrımları, 3. kenar, 5. düz / dönüş
    LB = ["görünür LiDAR'a ≤3 px", "görünür LiDAR'a 3–5 px", "görünür LiDAR'a 5–10 px", "görünür LiDAR'a 10–20 px",
          "görünür LiDAR'a >20 px"]
    for ad_dosya, kategoriler, baslik, yontem in (
            ("h8_bosluk.png", ["ZED-geçerli", "boşluğa yakın (ZED-geçerli, ≤3 px)", "boşluktan uzak (ZED-geçerli, >3 px)",
                               "boşluğa yakın ve LiDAR'a >5 px", "ZED-geçersiz"],
             "ZED geçerliliğine göre (ZED-geçersizde PG'nin iç değeri: yayında yok)", VARY),
            ("h8_lidar_uzaklik.png", LB, "En yakın görünür LiDAR pikseline uzaklığa göre", VARY_L),
            ("h8_kenar.png", ["düz yüzey", "kenar", "tek yanlı"], "Girdi LiDAR'ına göre kenar / düz yüzey", ANA)):
        fig, axs = plt.subplots(1, 2, figsize=(12, 0.95 * len(kategoriler) + 2.0), sharey=True)
        for ax, gi in zip(axs, ("H1", "H10")):
            nokta_grafik(ax, M, kategoriler, gi, "duz", "medyan_goreli", ic_gecersiz=True, yontem=yontem, sinir=20)
            ax.set_title(f"{'LU = 1' if gi == 'H1' else 'LU = 10'} (canlı)", fontsize=10)
            ax.set_xlabel("medyan |göreli hata| (%)")
        h_, l_ = axs[0].get_legend_handles_labels()
        fig.legend(h_, l_, frameon=False, fontsize=8, loc="lower center", ncol=len(l_))
        fig.suptitle(f"{baslik}; düz bölümler, LU = 1 ve LU = 10", fontsize=10)
        fig.tight_layout(rect=[0, 0.06, 1, 1])
        fig.savefig(os.path.join(a.cikti, ad_dosya))
        plt.close(fig)

    fig, axs = plt.subplots(1, 2, figsize=(11, 3.2), sharey=True)
    for ax, gi in zip(axs, ("H1", "H10")):
        for i, (y, ad, renk, isaret) in enumerate(Y):
            for j, g in enumerate(("duz", "donus")):
                v, lo, hi = M["ana"][gi][g]["hepsi"].get(y, {}).get("medyan_goreli", [np.nan] * 3)
                yy = j + (i - 2.5) * 0.12
                ax.errorbar(100 * v, yy, xerr=[[100 * (v - lo)], [100 * (hi - v)]], fmt=isaret, color=renk, ms=6, lw=1.2,
                            label=ad if j == 0 else None, mec="white", mew=0.6)
        ax.set_yticks([0, 1])
        ax.set_yticklabels([f"düz ({nd['duz']} kare)", f"dönüş ({nd['donus']} kare)"])
        ax.invert_yaxis()
        ax.grid(axis="y", visible=False)
        ax.set_title(f"{'LU = 1' if gi == 'H1' else 'LU = 10'} (canlı)", fontsize=10)
        ax.set_xlabel("medyan |göreli hata| (%)")
    h_, l_ = axs[0].get_legend_handles_labels()
    fig.legend(h_, l_, frameon=False, fontsize=8, loc="lower center", ncol=len(l_))
    fig.suptitle("Düz bölümler ve dönüşler, bütün kaynaklar", fontsize=10)
    fig.tight_layout(rect=[0, 0.1, 1, 1])
    fig.savefig(os.path.join(a.cikti, "h8_duz_donus.png"))
    plt.close(fig)

    # 4. ORB noktalarında işaretli sapma
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.2), sharey=True)
    for ax, gi in zip(axs, ("H1", "H10")):
        nokta_grafik(ax, M, ["pg ORB ≤2 px", "boşluğa yakın (ZED-geçerli, ≤3 px)", "hepsi"], gi, "duz", "isaretli_goreli",
                     sifir=True, yontem=VARY)
        ax.set_title(f"{'LU = 1' if gi == 'H1' else 'LU = 10'} (canlı)", fontsize=10)
        ax.set_xlabel("işaretli medyan göreli hata (%)  (− yakın, + uzak)")
    h_, l_ = axs[0].get_legend_handles_labels()
    fig.legend(h_, l_, frameon=False, fontsize=8, loc="lower center", ncol=len(l_))
    fig.suptitle("Derinlik sapması (işaretli medyan göreli hata): pg kolunun ORB noktalarına ≤ 2 px, boşluğa yakın ve bütün "
                 "kaynaklar; düz bölümler", fontsize=10)
    fig.tight_layout(rect=[0, 0.08, 1, 1])
    fig.savefig(os.path.join(a.cikti, "h8_orb_sapma.png"))
    plt.close(fig)

    # 6. örnek kareler
    kayit = sorted(f for f in glob.glob(a.kayit) if not f.endswith("_ornek.npz"))
    say = 0
    for f in kayit:
        orn = f.replace(".npz", "_ornek.npz")
        if not os.path.exists(orn):
            continue
        d = np.load(f)
        o = np.load(orn)
        for k in sorted(int(x.split("_")[1]) for x in o.files if x.startswith("gri_")):
            if k == 0 or say >= 4:
                continue
            t = float(o[f"t_{k}"])
            m = (np.abs(d["t"] - t) < 1e-6) & (d["duzen"] < 4)
            if m.sum() < 100:
                continue
            paneller = [("zed", "ZED ham"), ("H1_pg_L", "PG varsayılan (LU = 1)")] + \
                ([("H1_pg_M", "PG (a) maskeli (LU = 1)")] if "H1_pg_M" in d.files else [])
            fig, axs = plt.subplots(1, len(paneller), figsize=(6.5 * len(paneller), 4.0))
            for ax, (y, ad) in zip(axs, paneller):
                ax.imshow(o[f"gri_{k}"], cmap="gray", vmin=0, vmax=255)
                pr = d[y][m]
                ok = np.isfinite(pr)
                r = (pr - d["z_ref"][m]) / d["z_ref"][m]
                ax.scatter(d["u"][m][~ok], d["v"][m][~ok], s=1.5, c="#FFFFFF", alpha=0.35, linewidths=0)
                sc = ax.scatter(d["u"][m][ok], d["v"][m][ok], s=3, c=100 * r[ok], cmap=IRAK, vmin=-20, vmax=20, linewidths=0)
                ax.set_title(f"{ad}: kapsama %{100 * ok.mean():.0f}, medyan |göreli| %{100 * np.median(np.abs(r[ok])):.1f}",
                             fontsize=9)
                ax.axis("off")
            cb = fig.colorbar(sc, ax=axs, fraction=0.02, pad=0.01)
            cb.set_label("göreli hata (%), beyaz: değer yok")
            fig.suptitle(f"t = {t:.0f} s: saklanan halkaların noktaları, tahmin − LiDAR", fontsize=10)
            fig.savefig(os.path.join(a.cikti, f"h8_ornek_{say + 1}.png"), bbox_inches="tight")
            plt.close(fig)
            say += 1
    print("grafikler:", a.cikti)


if __name__ == "__main__":
    main()
