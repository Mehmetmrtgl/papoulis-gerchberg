#!/usr/bin/env python3
"""LVIO yörünge panelleri (ana makinede): cizim.py <önek> <koşu sırası k> <çıktı klasörü>
Dizi ve algoritma başına bir şekil; kol başına ayrı panel (hepsi tek grafikte değil): GPS-RTK gri, kolun k. koşusu renkli
(SE(3) hizalı, yatay), panel başlığında yatay APE. Makalenin yöntemi (son<D>_k) ayrı panelde. Renkler kol kimliği, sabit sıra."""
import glob
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(KOK, "scripts"))
import bolum_degerlendir as bd  # noqa: E402

RENK = {"A0": "#257de0", "A1": "#f47230", "A2": "#00b894", "A3": "#f2a600", "V1": "#ee7fac", "V2": "#6a4ce2", "yontem": "#191919"}
KOL_AD = {"A0": "A0 ham", "A1": "A1 birikim", "A2": "A2 hibrit/ham", "A3": "A3 hibrit/birikim", "V1": "V1 stereo derinlik",
          "V2": "V2 birleşik derinlik", "yontem": "Fused 10 scans + RTAB-Map"}
ALG = {"lvisam": "LVI-SAM", "fastlivo2": "FAST-LIVO2"}


def hizali(e, g):
    e = e[~np.all(e[:, 1:4] == 0, axis=1)]
    i, j = bd.eslestir(g[:, 0], e[:, 0], 0.05)
    R, t = bd.umeyama(e[j, 1:4], g[i, 1:4])
    return (R @ e[:, 1:4].T).T + t


def main():
    onek, k, cik = sys.argv[1], int(sys.argv[2]), sys.argv[3]
    os.makedirs(cik, exist_ok=True)
    O = [json.load(open(f)) for f in glob.glob(f"{KOK}/results/lvio/deg/{onek}_*_{k}/olcu.json")]
    for dz in sorted({o["dizi"] for o in O}):
        for alg in ALG:
            S = sorted([o for o in O if o["dizi"] == dz and o["alg"] == alg], key=lambda o: list(KOL_AD).index(o["kol"]))
            if not S:
                continue
            g = bd.tum_oku(f"{KOK}/results/lvio/deg/{S[0]['ad']}/degerlendirme/gps_fix_odometry.tum")
            paneller = [(o["kol"], f"{KOK}/results/lvio/deg/{o['ad']}/degerlendirme/rtabmap_{alg}_{o['kol']}_odom.tum", o["ape_yatay"])
                        for o in S]
            y = f"/home/mehmet/papoulis-gerchberg-version-claude/results/son{dz}_{k}/degerlendirme/rtabmap_pg_ideal_ti10_odom.tum"
            if os.path.exists(y):
                paneller.append(("yontem", y, None))
            n = len(paneller)
            fig, ax = plt.subplots(1, n, figsize=(3.2 * n, 3.6), sharex=True, sharey=True)
            ax = np.atleast_1d(ax)
            for a_, (kol, yol, ape) in zip(ax, paneller):
                a_.plot(g[:, 1], g[:, 2], color="#b0b0b0", lw=2.0, label="GPS-RTK")
                if os.path.exists(yol) and os.path.getsize(yol):
                    P = hizali(bd.tum_oku(yol), g)
                    a_.plot(P[:, 0], P[:, 1], color=RENK[kol], lw=1.2)
                    if ape is None:
                        G = g
                        e = bd.tum_oku(yol); e = e[~np.all(e[:, 1:4] == 0, axis=1)]
                        i, j = bd.eslestir(G[:, 0], e[:, 0], 0.05)
                        R, t = bd.umeyama(e[j, 1:4], G[i, 1:4])
                        f = (R @ e[j, 1:4].T).T + t - G[i, 1:4]
                        ape = float(np.sqrt(np.mean(np.sum(f[:, :2] ** 2, 1))))
                a_.set_title(f"{KOL_AD[kol]}\nyatay APE {ape:.2f} m" if ape is not None else KOL_AD[kol], fontsize=9, color="#191919")
                a_.set_aspect("equal")
                a_.tick_params(labelsize=7, colors="#666666")
                for s in a_.spines.values():
                    s.set_color("#d0d0d0")
            ax[0].set_ylabel("y (m)", fontsize=8, color="#666666")
            for a_ in ax:
                a_.set_xlabel("x (m)", fontsize=8, color="#666666")
            fig.suptitle(f"{ALG[alg]}, dizi {dz}, koşu {k} (gri: GPS-RTK)", fontsize=10, color="#191919")
            fig.tight_layout()
            fig.savefig(f"{cik}/yorunge_{onek}_{dz}_{alg}_k{k}.png", dpi=130)
            plt.close(fig)
            print(f"{cik}/yorunge_{onek}_{dz}_{alg}_k{k}.png")


if __name__ == "__main__":
    main()
