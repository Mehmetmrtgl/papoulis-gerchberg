#!/usr/bin/env python3
"""KITTI kanal deneyi, ek tablolar (ana makinede): kek.py [--md çıktı.md]
  1. LVI-SAM, dizi 05: kanal başına koşu / başarısız / ıraksayan sayısı; ıraksamayan (ve başarısız olmayan) koşuların yatay
     APE'si: ortalama, en az, en çok, ortanca; ayrıca tüm koşuların yatay APE ortancası.
  2. 24 kanal maskeleri, FAST-LIVO2: {0, 3, 5} (kk_fl_24_*), {1, 4, 6} (kk_fl_24b_*), {2, 5, 7} (kk_fl_24c_*); dizi başına yatay
     APE ve t_err (ortalama [en az, en çok]), koşu / ıraksayan. {0, 3, 5} için tüm koşular ve yalnız 1–3. koşular.
  3. Üç 24 kanal maskesinin halka listesi ve dikey açıları (k_ortak.KACIK_THETA, 0 = en üst).
Iraksayan ve başarısız koşular sayılıyor, tablodan çıkarılmıyor (1. tabloda APE sütunları ıraksamayanlardan)."""
import argparse
import glob
import json
import os
import sys

import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, "/home/mehmet/papoulis-gerchberg-version-claude/scripts/kitti")
import k_ortak as ko  # noqa: E402

RUNS = f"{KOK}/results/lvio/kitti_kanal/runs"
DIZI = ["05", "07", "09"]
MASKE24 = [("24", [0, 3, 5]), ("24b", [1, 4, 6]), ("24c", [2, 5, 7])]


def kosular(onek):
    """onek_<dizi>_<k> koşularının olcu.json'ları: {dizi: {k: o}}."""
    R = {}
    for f in glob.glob(f"{RUNS}/{onek}_*_*/olcu.json"):
        o = json.load(open(f))
        _, dz, k = o["ad"].rsplit("_", 2)
        if o["ad"] != f"{onek}_{dz}_{k}":
            continue
        R.setdefault(dz, {})[int(k)] = o
    return R


def f2(v):
    return "–" if v is None else f"{v:.2f}"


def lv05():
    S = ["## LVI-SAM, dizi 05: ıraksamayan koşuların yatay APE'si (m)", "",
         "| kanal | koşu | başarısız | ıraksayan | ıraksamayan | ortalama | en az | en çok | ortanca | tüm koşuların ortancası |",
         "|---|---|---|---|---|---|---|---|---|---|"]
    for c in [64, 48, 32, 24, 16]:
        R = kosular(f"kk_lv_{c}").get("05", {})
        if not R:
            continue
        bas = sum(bool(o["basarisiz"]) for o in R.values())
        ira = sum(bool(o["iraksadi"]) for o in R.values())
        iyi = [o["ape_yatay"] for o in R.values() if not o["iraksadi"] and not o["basarisiz"] and o.get("ape_yatay") is not None]
        hep = [o["ape_yatay"] for o in R.values() if o.get("ape_yatay") is not None]
        st = (np.mean(iyi), min(iyi), max(iyi), np.median(iyi)) if iyi else (None,) * 4
        S.append(f"| {c} | {len(R)} | {bas} | {ira} | {len(iyi)} | " + " | ".join(f2(v) for v in st)
                 + f" | {f2(np.median(hep) if hep else None)} |")
    return S


def hucre(R):
    if not R:
        return "–"
    a = [o["ape_yatay"] for o in R.values() if o.get("ape_yatay") is not None]
    t = [o["kitti_t_yuzde"] for o in R.values() if o.get("kitti_t_yuzde") is not None]
    ira = sum(bool(o["iraksadi"]) for o in R.values())
    bas = sum(bool(o["basarisiz"]) for o in R.values())
    s = (f"{np.mean(a):.2f} [{min(a):.2f}, {max(a):.2f}] / {np.mean(t):.2f} [{min(t):.2f}, {max(t):.2f}] "
         f"[{len(R)}, {ira}]") if a and t else f"– [{len(R)}, {ira}]"
    return s + (f", başarısız {bas}" if bas else "")


def maske24():
    S = ["## FAST-LIVO2, 24 kanal maskeleri: yatay APE (m) / t_err (%), ortalama [en az, en çok] [koşu, ıraksayan]", "",
         "| maske (r % 8) | koşular | " + " | ".join(DIZI) + " |", "|---|---|" + "---|" * len(DIZI)]
    for ad, h in MASKE24:
        R = kosular(f"kk_fl_{ad}")
        S.append(f"| {{{', '.join(map(str, h))}}} | tümü | " + " | ".join(hucre(R.get(d, {})) for d in DIZI) + " |")
        if ad == "24":
            S.append(f"| {{{', '.join(map(str, h))}}} | 1–3 | "
                     + " | ".join(hucre({k: o for k, o in R.get(d, {}).items() if k <= 3}) for d in DIZI) + " |")
    return S


def acilar():
    S = ["## 24 kanal maskeleri: halkalar ve dikey açılar (k_ortak.KACIK_THETA, 0 = en üst)", "",
         "| maske (r % 8) | halkalar | dikey açılar (°, aynı sırayla) | açı aralığı (°) | en büyük ardışık aralık (°) |",
         "|---|---|---|---|---|"]
    for _, h in MASKE24:
        r = np.flatnonzero(np.isin(np.arange(64) % 8, h))
        th = ko.KACIK_THETA[r]
        S.append(f"| {{{', '.join(map(str, h))}}} | {', '.join(map(str, r))} | {', '.join(f'{x:.2f}' for x in th)} | "
                 f"{th.min():.2f} .. {th.max():.2f} | {np.max(-np.diff(th)):.2f} |")
    return S


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--md")
    a = ap.parse_args()
    metin = "\n".join(lv05() + [""] + maske24() + [""] + acilar()) + "\n"
    print(metin)
    if a.md:
        open(a.md, "w").write(metin)


if __name__ == "__main__":
    main()
