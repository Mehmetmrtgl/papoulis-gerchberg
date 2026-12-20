#!/usr/bin/env python3
"""KITTI arama deneyi değerlendirmesi: keval.py'nin aynısı (ölçüler, başarısızlık ve ıraksama kuralları), koşular
results/lvio/kitti_arama/runs/ altında. olcu.json'a kol adı (pg64 / z16x10 / ...) eklenir; bellek_asimi.json varsa
(bellek_bekci.sh) koşu "başarısız: bellek".
  zeval.py <koşu adı ...> | zeval.py --hepsi"""
import glob
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import keval  # noqa: E402

keval.RUNS = f"{keval.KOK}/results/lvio/kitti_arama/runs"


def main():
    adlar = sys.argv[1:]
    if adlar == ["--hepsi"]:
        adlar = sorted(os.path.basename(os.path.dirname(p)) for p in glob.glob(f"{keval.RUNS}/*/kol.txt"))
    for ad in adlar:
        keval.degerlendir(ad)
        rd = f"{keval.RUNS}/{ad}"
        o = json.load(open(f"{rd}/olcu.json"))
        o["kol"] = open(f"{rd}/kol.txt").read().split()[4]
        o["algoritma"] = open(f"{rd}/kol.txt").read().split()[0]
        if os.path.exists(f"{rd}/bellek_asimi.json"):          # bellek_bekci.sh düğümü durdurdu
            o["bellek_asimi"] = json.load(open(f"{rd}/bellek_asimi.json"))
            o["basarisiz"] = True
            o["basarisiz_neden"] = "bellek"
        if os.path.exists(f"{rd}/basarisiz_neden.txt"):     # elle yazılan neden (ör. düğümler başlamadı)
            o["basarisiz"] = True
            o["basarisiz_neden"] = open(f"{rd}/basarisiz_neden.txt").read().strip()
        json.dump(o, open(f"{rd}/olcu.json", "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
