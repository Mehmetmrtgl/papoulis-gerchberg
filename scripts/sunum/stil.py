"""Sunum ve makale şekilleri için ortak stil: kol renkleri, etiketler (İngilizce), renk haritaları, kaydetme ve dizin kaydı.

Renkler (dataviz başvuru paleti, açık yüzey). Aşama 2'nin beş kolu birlikte çizildiği için beşli, bütün çiftlerde
(--pairs all) doğrulandı: normal görüş ΔE >= 17.2, renk körlüğü ΔE >= 8.3 (scripts/validate_palette.js). Kol renkleri bütün
şekillerde aynı; sarı ve su yeşili beyazda 3:1'in altında, bu yüzden çizgiler doğrudan etiketli ya da işaretçili.
Bu kollar dışındaki değişkenler (tez başlangıcı, maskeli süzgeç, ZED başlangıcı, ICP türevleri, doğrusal ara değer)
gri tonları, çizgi biçimi ve tarama deseniyle ayrılır; yeni renk üretilmez.
Sürekli değerler: derinlik komşu tonlu sıralı rampa (lacivert → yeşil → açık sarı; yakın koyu, uzak açık, geçersiz beyaz);
hata büyüklüğü tek renkli turuncu rampa; işaretli fark mavi ↔ gri ↔ kırmızı.
"""
import json
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SUNUM = os.path.join(KOK, "results", "sunum")
VERI = os.path.join(SUNUM, "veri")
TABLO = os.path.join(SUNUM, "tablolar")
KAYIT = os.path.join(SUNUM, "dizin.json")

# Mürekkepler ve çerçeve (palette.md, açık yüzey)
INK = "#191919"
INK2 = "#666666"
GRID = "#e7e7e7"
AXIS = "#c2c2c2"
GRI1, GRI2, GRI3 = "#666666", "#9c9c9c", "#c2c2c2"

# Kol ve yöntem renkleri: her şekilde aynı
RENK = {
    "seyrek1": "#f2a600",    # sparse LiDAR, LU = 1 (ve "nearest LiDAR")
    "seyrek10": "#008a17",   # sparse LiDAR, LU = 10
    "pg_son": "#257de0",     # PG final
    "pg": "#ec4647",         # PG default
    "zed": "#00b894",        # ZED
    "gps": INK,              # GPS-RTK (başvuru)
    "lidar_icp": "#6a4ce2",  # LiDAR ICP
    "ara": GRI2,             # doğrusal ara değer (başvuru, taralı)
}
ETIKET = {
    "seyrek1": "Sparse LiDAR (LU=1)",
    "seyrek10": "Sparse LiDAR (LU=10)",
    "pg_son": "PG final",
    "pg": "PG default",
    "zed": "ZED",
    "gps": "GPS-RTK",
    "lidar_icp": "LiDAR ICP",
    "nn": "LiDAR only (nearest, LU=1)",
    "ara": "Linear interp. (reference)",
}
CIZGI = {"seyrek1": (0, (1, 1.2)), "seyrek10": (0, (3, 1.5)), "pg_son": "-", "pg": (0, (5, 2)), "zed": (0, (5, 1.5, 1, 1.5)),
         "gps": "-", "lidar_icp": "-"}
ISARET = {"seyrek1": "v", "seyrek10": "^", "pg_son": "o", "pg": "s", "zed": "D", "gps": None, "lidar_icp": "P"}

# Derinlik: komşu tonlu sıralı rampa (lacivert → mavi → yeşil → açık sarı; YlGnBu'nun 0.2–1 aralığı, ters), yakın koyu, uzak
# açık; geçersiz beyaz. Tek renkli mavi rampa 2–10 m'yi ayırt ettirmiyordu (dataviz: komşu tonlar sıralı rampada serbest).
DERINLIK_CMAP = LinearSegmentedColormap.from_list(
    "derinlik", [matplotlib.cm.get_cmap("YlGnBu")(x) for x in np.linspace(1.0, 0.2, 12)])
DERINLIK_CMAP.set_bad("#ffffff")
DERINLIK_ARALIK = (1.0, 25.0)        # m, logaritmik
# Hata büyüklüğü: tek renkli turuncu
HATA_CMAP = LinearSegmentedColormap.from_list("hata", ["#fde0c5", "#f9b48a", "#f47230", "#c4501a", "#7a2e0b"])
# İşaretli fark: mavi ↔ gri ↔ kırmızı (palette.md ayrışan çift, nötr orta)
FARK_CMAP = LinearSegmentedColormap.from_list("fark", ["#1757ac", "#519ced", "#b6d5f8", "#efefef", "#f6b8b8", "#ec4647",
                                                       "#a32223"])
FARK_CMAP.set_bad("#ffffff")

GENIS = 7.16     # in, çift sütun
TEK = 3.5        # in, tek sütun


def kur():
    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["Liberation Sans", "DejaVu Sans"],
        "font.size": 8,
        "axes.titlesize": 9,
        "axes.labelsize": 8,
        "xtick.labelsize": 7.5,
        "ytick.labelsize": 7.5,
        "legend.fontsize": 7.5,
        "legend.frameon": False,
        "axes.edgecolor": AXIS,
        "axes.linewidth": 0.6,
        "axes.labelcolor": INK2,
        "axes.titlecolor": INK,
        "axes.titleweight": "bold",
        "axes.titlelocation": "left",
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "axes.axisbelow": True,
        "grid.color": GRID,
        "grid.linewidth": 0.5,
        "grid.linestyle": "-",
        "xtick.color": INK2,
        "ytick.color": INK2,
        "xtick.major.width": 0.6,
        "ytick.major.width": 0.6,
        "xtick.major.size": 2.5,
        "ytick.major.size": 2.5,
        "text.color": INK,
        "lines.linewidth": 1.4,
        "lines.markersize": 4.5,
        "savefig.dpi": 300,
        "savefig.bbox": "tight",
        "savefig.pad_inches": 0.03,
        "pdf.fonttype": 42,
        "ps.fonttype": 42,
        "figure.dpi": 100,
    })


def kaydet(fig, ad, baslik, cikarim, kaynak, notlar=""):
    """PNG (300 dpi) ve PDF yazar; dizin kaydına (dizin.json) ekler. ad: '07_B1_...' gibi numaralı dosya adı (uzantısız)."""
    os.makedirs(SUNUM, exist_ok=True)
    for uz in ("png", "pdf"):
        fig.savefig(os.path.join(SUNUM, f"{ad}.{uz}"))
    plt.close(fig)
    kayit = json.load(open(KAYIT)) if os.path.isfile(KAYIT) else {}
    kayit[ad] = dict(baslik=baslik, cikarim=cikarim, kaynak=kaynak, notlar=notlar)
    json.dump(kayit, open(KAYIT, "w"), ensure_ascii=False, indent=1)
    print(f"yazıldı: {ad}.png / .pdf")


def tablo_yaz(ad, basliklar, satirlar):
    """CSV tablo: results/sunum/tablolar/<ad>.csv"""
    import csv
    os.makedirs(TABLO, exist_ok=True)
    with open(os.path.join(TABLO, f"{ad}.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(basliklar)
        for s in satirlar:
            w.writerow(s)


def etiket_sonuna(ax, x, y, metin, renk, dx=4, dy=0, **kw):
    """Çizginin sonuna doğrudan etiket (metin mürekkep renginde; yanında kolun rengiyle küçük bir çizgi)."""
    ax.annotate(metin, (x, y), xytext=(dx, dy), textcoords="offset points", va="center", ha="left", fontsize=7,
                color=INK, **kw)


def derinlik_goster(ax, D, baslik=None):
    from matplotlib.colors import LogNorm
    D = np.where(np.isfinite(D) & (D > 0), D, np.nan)
    im = ax.imshow(np.clip(D, *DERINLIK_ARALIK), cmap=DERINLIK_CMAP, norm=LogNorm(*DERINLIK_ARALIK), interpolation="nearest")
    ax.set_xticks([])
    ax.set_yticks([])
    ax.grid(False)
    for s in ax.spines.values():
        s.set_visible(False)
    if baslik:
        ax.set_title(baslik, fontsize=8, loc="left")
    return im


def derinlik_renk_cubugu(fig, im, cax, etiket="Depth (m)"):
    cb = fig.colorbar(im, cax=cax)
    cb.set_ticks([1, 2, 5, 10, 20])
    cb.set_ticklabels(["1", "2", "5", "10", "20"])
    cb.set_label(etiket, color=INK2)
    cb.outline.set_visible(False)
    cb.ax.tick_params(labelsize=7, color=INK2)
    return cb


def bos_eksen(ax):
    ax.set_xticks([])
    ax.set_yticks([])
    ax.grid(False)
    for s in ax.spines.values():
        s.set_visible(False)


def genislet(M, r=1):
    """Seyrek piksel maskesini/görüntüsünü yalnız gösterim için büyütür (en yakın değer, (2r+1)²)."""
    from scipy import ndimage
    if M.dtype == bool:
        return ndimage.binary_dilation(M, iterations=r)
    V = np.where(np.isfinite(M), M, np.inf)
    V = ndimage.grey_erosion(V, size=(2 * r + 1, 2 * r + 1))   # en yakın (küçük derinlik) öne
    return np.where(np.isfinite(V), V, np.nan)
