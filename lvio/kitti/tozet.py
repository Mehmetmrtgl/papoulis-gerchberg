#!/usr/bin/env python3
"""KITTI zengin deneyi, FAST-LIVO2 teşhis özeti (ana makinede): tozet.py <dizi ...> [--md çıktı.md] [--json çıktı.json]
Tek tablo: satırlar başvuru kolları (K3 gerçek 64 / 16, Aşama 1 pg64, kontrol pg64_20, 16x10_vox) ve teşhis kolları
(kt_fl_<kol>_<dizi>_<k>), sütunlar diziler. Hücre: yatay APE ortalama [en az, en çok] (m) / t_err (%), ıraksayan,
başarısız (koşu), en yüksek RSS (MiB; bellek_<günlük>.log, yoksa –), CPU (ms/tarama). Harita istatistiği:
koşu klasöründeki harita.txt (FAST-LIVO2_teshis.patch, 50 LIO güncellemesinde bir); şekil sekil/harita_<dizi>.png."""
import argparse
import glob
import json
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import zozet as zo  # noqa: E402

KOK = zo.KOK
Z = f"{KOK}/results/lvio/kitti_zengin"
K3 = f"{KOK}/results/lvio/kitti_kanal/runs"
BASVURU = [("k64", "gerçek 64 (K3)", f"{K3}/kk_fl_64_{{d}}_*"), ("k16", "gerçek 16 (K3)", f"{K3}/kk_fl_16_{{d}}_*"),
           ("pg64", "pg64 (Aşama 1)", f"{Z}/runs/kz_fl_pg64_{{d}}_*"), ("pg64m20", "pg64_20 (kontrol)", f"{Z}/runs/kz_fl_pg64m20_{{d}}_*"),
           ("z16x10vox", "16x10_vox (kontrol)", f"{Z}/runs/kz_fl_z16x10vox_{{d}}_*")]
TESHIS = [("k64", "gerçek 64, harita istatistiğiyle (B2)"), ("k16", "gerçek 16, harita istatistiğiyle (B2)"),
          ("z16x10vox", "16x10_vox, harita istatistiğiyle (B2)"),
          ("pg64kopya", "A1 pg64_kopya"), ("pg64sapma", "A2 pg64_sapma"), ("pg64gurultu", "A2 pg64_gurultu"),
          ("k16lio", "A3 gerçek 16, görsel kapalı"), ("pg64lio", "A3 pg64, görsel kapalı"),
          ("pg64isr", "A4/A5 denetimi: pg64, sanal işaretli, yama kipi kapalı"),
          ("pg64haritayok", "A4a sanal yalnız güncellemede"), ("pg64guncyok", "A4b sanal yalnız haritada"),
          ("pg64agirlik", "A5 pg64_agirlik"), ("pg64kenar", "A6 pg64_kenar"), ("16x10gt", "B1 16x10_gt"),
          ("16x10eski", "B3 denetimi: 16x10_vox, eski taramalar işaretli, yama kipi kapalı"), ("16x10yeni", "B3 16x10_yeni")]
HSUT = ["t", "kok_voxel", "uc_dugum", "saklanan_nokta", "duzlem", "doymus", "eklenen", "ozd_p10", "ozd_p50", "ozd_p90",
        "iz_p10", "iz_p50", "iz_p90"]


def bellek():
    tepe = {}
    for f in glob.glob(f"{Z}/bellek_*.log"):
        for l in open(f):
            m = re.match(r"\S+ \S+ (\S+) rss_mb=(\d+)", l)
            if m and m.group(1) != "-":
                tepe[m.group(1)] = max(tepe.get(m.group(1), 0), int(m.group(2)))
    return tepe


def kosular(desen):
    R = {}
    for rd in glob.glob(desen):
        f = f"{rd}/olcu.json"
        if os.path.exists(f):
            R[os.path.basename(rd)] = json.load(open(f))
    return R


def hucre(R, tepe):
    if not R:
        return "–"
    a, t = zo.degerler(R, "ape_yatay"), zo.degerler(R, "kitti_t_yuzde")
    c = [x for x in zo.degerler(R, "cpu_ms_tarama") if x > 0]
    ir = sum(bool(o.get("iraksadi")) for o in R.values())
    bs = sum(bool(o.get("basarisiz")) for o in R.values())
    m = [tepe[n] for n in R if n in tepe]
    s = "–" if not a else (f"{a[0]:.2f}" if len(a) == 1 else f"{np.mean(a):.2f} [{min(a):.2f}, {max(a):.2f}]")
    s += " / " + ("–" if not t else f"{np.mean(t):.2f}")
    s += f", ıraks. {ir}, başarısız {bs} ({len(R)})"
    s += ", RSS " + ("–" if not m else f"{max(m)}")
    s += ", CPU " + ("–" if not c else f"{np.mean(c):.0f}")
    return s


def harita(rd):
    f = f"{rd}/harita.txt"
    if not os.path.exists(f) or not os.path.getsize(f):
        return None
    return np.loadtxt(f, ndmin=2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("diziler", nargs="+")
    ap.add_argument("--md")
    ap.add_argument("--json")
    a = ap.parse_args()
    DZ = a.diziler
    tepe = bellek()
    J = {"satir": {}}
    L = ["#### Tek tablo: yatay APE (m) [en az, en çok] / t_err (%), ıraksayan, başarısız (koşu sayısı), en yüksek RSS (MiB), "
         "CPU (ms/tarama)", "", "| kol | " + " | ".join(DZ) + " |", "|---|" + "---|" * len(DZ)]
    for k, ad, desen in BASVURU:
        h = []
        for d in DZ:
            R = kosular(desen.format(d=d))
            h.append(hucre(R, tepe))
            J["satir"][f"{k}|{d}"] = {n: {m: o.get(m) for m in ("ape_yatay", "kitti_t_yuzde", "iraksadi", "basarisiz", "cpu_ms_tarama")}
                                      for n, o in R.items()}
        L.append(f"| {ad} | " + " | ".join(h) + " |")
    for k, ad in TESHIS:
        h = []
        for d in DZ:
            R = kosular(f"{Z}/runs/kt_fl_{k}_{d}_*")
            h.append(hucre(R, tepe))
            J["satir"][f"kt_{k}|{d}"] = {n: {m: o.get(m) for m in ("ape_yatay", "kitti_t_yuzde", "iraksadi", "basarisiz",
                                                                    "cpu_ms_tarama", "basarisiz_neden")} for n, o in R.items()}
        L.append(f"| {ad} | " + " | ".join(h) + " |")
    # harita istatistiği: son satır ve yarı süre
    L += ["", "#### FAST-LIVO2 haritası (harita.txt; son kayıt, 50 LIO güncellemesinde bir)", "",
          "| koşu | kayıt | kök voxel | uç düğüm | saklanan nokta | düzlem | doymuş uç düğüm | haritaya verilen toplam nokta | "
          "düzlem min özdeğer %10 / %50 / %90 | plane_var izi %10 / %50 / %90 |", "|---|---|---|---|---|---|---|---|---|---|"]
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    for d in DZ:
        fig, ax = plt.subplots(1, 3, figsize=(14, 4), constrained_layout=True)
        for k, ad in TESHIS:
            for rd in sorted(glob.glob(f"{Z}/runs/kt_fl_{k}_{d}_*")):
                H = harita(rd)
                if H is None:
                    continue
                x = H[-1]
                L.append(f"| {os.path.basename(rd)} | {len(H)} | {int(x[1])} | {int(x[2])} | {int(x[3])} | {int(x[4])} | {int(x[5])} | "
                         f"{int(x[6])} | {x[7]:.2e} / {x[8]:.2e} / {x[9]:.2e} | {x[10]:.2e} / {x[11]:.2e} / {x[12]:.2e} |")
                J.setdefault("harita", {})[os.path.basename(rd)] = H.tolist()
                if k in ("k64", "k16", "z16x10vox", "pg64isr", "16x10yeni", "16x10gt"):
                    tt = H[:, 0] - H[0, 0]
                    ax[0].plot(tt, H[:, 2], label=ad.split(",")[0])
                    ax[1].plot(tt, H[:, 6] / 1e6)
                    ax[2].plot(tt, H[:, 11])
        ax[0].set_ylabel("uç düğüm (voxel)")
        ax[1].set_ylabel("haritaya verilen toplam nokta (milyon)")
        ax[2].set_ylabel("plane_var izi, ortanca")
        ax[2].set_yscale("log")
        for x in ax:
            x.set_xlabel("zaman (s)")
            x.grid(color="#e6e6e6", lw=0.6)
            for s in ("top", "right"):
                x.spines[s].set_visible(False)
        ax[0].legend(frameon=False, fontsize=8)
        fig.suptitle(f"FAST-LIVO2 haritası, dizi {d}", x=0.01, ha="left")
        fig.savefig(f"{Z}/sekil/harita_{d}.png", dpi=120)
        plt.close(fig)
    md = "\n".join(L) + "\n"
    print(md)
    if a.md:
        open(a.md, "w").write(md)
    if a.json:
        J["bellek_tepe_mib"] = {k: v for k, v in tepe.items() if k.startswith("kt_")}
        json.dump(J, open(a.json, "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
