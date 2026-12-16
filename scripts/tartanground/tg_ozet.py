#!/usr/bin/env python3
"""tg_pg.py CSV'lerini (bir ya da birçok yörünge) toplayıp tabloya döker. Yörüngeler piksel sayısıyla ağırlıklı toplanır;
--ayri ile her yörünge ayrı satır.
Kullanım: tg_ozet.py <csv> ... [--kume lidarsiz] [--kutu 0-40] [--kip son] [--ayri]
Sütunlar: kapsam (kolun geçerli olduğu küme payı), MAE, RMSE (m), AbsRel (ortalama |e|/GT), δ<1.05, δ<1.25 (%), yanlılık
(ortalama e, m)."""
import argparse
import csv
import os
from collections import defaultdict

import numpy as np

SIRA_KOL = ["lidar_girdi", "sgbm", "en_yakin", "pg_ic", "pg"]
SIRA_DESEN = ["r4", "r8", "r16", "r32", "r64", "r128", "k8", "k16", "k32", "k64"]


def oku(yollar):
    t = defaultdict(lambda: np.zeros(8))
    for y in yollar:
        for s in csv.DictReader(open(y)):
            v = np.array([float(s[k]) for k in ("n", "top_mutlak", "top_kare", "top_goreli", "d105", "d125",
                                                  "top_isaretli", "kume_n")])
            t[(os.path.basename(y), s["kol"], s["desen"], s["kip"], s["kume"], s["kutu"])] += v
    return t


def main():
    p = argparse.ArgumentParser()
    p.add_argument("csv", nargs="+")
    p.add_argument("--kume", default="lidarsiz")
    p.add_argument("--kutu", default="0-40")
    p.add_argument("--kip", default="son,birikim")
    p.add_argument("--ayri", action="store_true")
    a = p.parse_args()
    t = oku(a.csv)
    top = defaultdict(lambda: np.zeros(8))
    for (dosya, kol, desen, kip, kume, kutu), v in t.items():
        top[((dosya if a.ayri else "hepsi"), kol, desen, kip, kume, kutu)] += v
    dosyalar = sorted({k[0] for k in top})
    for kip in a.kip.split(","):
        for dosya in dosyalar:
            print(f"\n## {dosya} — kip {kip}, küme {a.kume}, kutu {a.kutu} m")
            print(f"{'kol':12s}{'desen':7s}{'kapsam%':>8s}{'MAE':>8s}{'RMSE':>8s}{'AbsRel':>8s}{'δ1.05%':>8s}{'δ1.25%':>8s}"
                  f"{'yanlılık':>9s}{'n/kare':>9s}")
            for kol in SIRA_KOL:
                for desen in SIRA_DESEN:
                    k = (dosya, kol, desen, kip, a.kume if kol != "lidar_girdi" else "lidar_pikseli", a.kutu)
                    if k not in top or top[k][0] == 0:
                        continue
                    n, ma, ka, go, d1, d2, isr, kn = top[k]
                    kare = top.get((dosya, "pg", desen, kip, "orb_sayi", "-"), np.ones(8))[0] or 1
                    print(f"{kol:12s}{desen:7s}{100 * n / max(kn, 1):8.1f}{ma / n:8.3f}{np.sqrt(ka / n):8.3f}{go / n:8.4f}"
                          f"{100 * d1 / n:8.1f}{100 * d2 / n:8.1f}{isr / n:9.3f}{n / kare:9.0f}")


if __name__ == "__main__":
    main()
