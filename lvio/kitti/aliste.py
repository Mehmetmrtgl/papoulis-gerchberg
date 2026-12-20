#!/usr/bin/env python3
"""aseri.sh listesi üretir: her kol ve dizi için BAG satırı, koşular, sonra SIL (bag silinir; yeniden üretilebilir).
aliste.py --kollar k1,k2 --diziler 07 --kosular 1-3 --alg fl|lv [--ek "zbag argümanları"] [--param ad=değer ...] [--ad_ek _x]
[--bag_yok] (bag varsa üretme/silme satırı yazma). Kol tanımları arama_kollar.txt."""
import argparse
import os

B = os.path.dirname(os.path.abspath(__file__))
KOK = os.path.dirname(os.path.dirname(B))


def kollar():
    K = {}
    for l in open(f"{B}/arama_kollar.txt"):
        l = l.strip()
        if l and not l.startswith("#"):
            k, _, r = l.partition(" ")
            K[k] = r
    return K


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kollar", required=True)
    ap.add_argument("--diziler", default="07")
    ap.add_argument("--kosular", default="1")
    ap.add_argument("--alg", default="fl")
    ap.add_argument("--ek", default="")
    ap.add_argument("--param", action="append", default=[])
    ap.add_argument("--ad", default="", help="koşu adındaki kol adı (boşsa bag kolu)")
    ap.add_argument("--bag_yok", action="store_true")
    a = ap.parse_args()
    K = kollar()
    b, _, s = a.kosular.partition("-")
    kos = range(int(b), int(s or b) + 1)
    alg = {"fl": "fastlivo2", "lv": "lvisam"}[a.alg]
    for kol in a.kollar.split(","):
        for d in a.diziler.split(","):
            arg = (K[kol] + " " + a.ek).strip().format(D=d, FL16=f"{KOK}/results/lvio/kitti_kanal/runs/kk_fl_16_{d}_1/tum.txt",
                                                       LV16=f"{KOK}/results/lvio/kitti_kanal/runs/kk_lv_16_{d}_1/tum.txt")
            if not a.bag_yok:
                print(f"BAG {d} {kol} {arg}")
            for k in kos:
                p = " ".join(f"--lvio_param {x}" for x in a.param)
                print(f"{a.alg}_{a.ad or kol}_{d}_{k} {alg} {d} {kol} 64 {p}".rstrip())
            if not a.bag_yok:
                print(f"SIL {d} {kol}")


if __name__ == "__main__":
    main()
