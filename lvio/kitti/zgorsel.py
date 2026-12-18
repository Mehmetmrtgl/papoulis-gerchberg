#!/usr/bin/env python3
"""KITTI zengin deneyi örnek görselleri (ana makinede): zgorsel.py <çıktı klasörü>
Her örnek kare (zbag.py --ornek; bag/<D>/ornek_<kare>.npz) için bir şekil: sütunlar gerçek 64, gerçek 16, pg64, 16 + 10 tarama;
üst satır üstten görünüm (velo çerçevesi, x ileri, y sol; renk = yükseklik z), alt satır cam2 görüntüsüne izdüşüm (renk =
kamera derinliği). Bütün bulutlar tetik zamanındaki velo çerçevesinde (deskew'li; pg64'ün gerçek 16 kanal noktaları da
görselde deskew'li gösteriliyor, bag'de hamdır)."""
import glob
import os
import sys

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
BAG = f"{KOK}/results/lvio/kitti_zengin/bag"


def main():
    cik = sys.argv[1]
    os.makedirs(cik, exist_ok=True)
    for f in sorted(glob.glob(f"{BAG}/*/ornek_*.npz")):
        dz = f.split("/")[-2]
        kare = int(f.rsplit("_", 1)[1].split(".")[0])
        z = np.load(f)
        bulut = [("gerçek 64", z["gercek64"]), ("gerçek 16", z["gercek16"]),
                 ("pg64 (sanal noktalar turuncu)", np.r_[z["pg_gercek16"], z["pg_sanal"]]), ("16 + 10 tarama", z["z16x10"])]
        Rc, tc, K = z["Rc"], z["tc"], z["K"]
        H, W = int(z["H"]), int(z["W"])
        im = cv2.cvtColor(cv2.imread(str(z["goruntu"]), cv2.IMREAD_GRAYSCALE), cv2.COLOR_GRAY2RGB)
        fig, ax = plt.subplots(2, 4, figsize=(24, 9.5), gridspec_kw=dict(height_ratios=[1.6, 1]))
        for j, (ad, P) in enumerate(bulut):
            a = ax[0, j]
            m = (np.abs(P[:, 0]) < 50) & (np.abs(P[:, 1]) < 35)
            sc = a.scatter(-P[m, 1], P[m, 0], c=np.clip(P[m, 2], -2.5, 2.0), s=0.15, cmap="Blues", vmin=-3.5, vmax=2.0,
                           linewidths=0, rasterized=True)
            a.set_aspect("equal")
            a.set_xlim(-35, 35)
            a.set_ylim(-50, 50)
            a.set_title(f"{ad}: {len(P)} nokta", fontsize=12)
            a.set_xlabel("−y (m, sağ)")
            if j == 0:
                a.set_ylabel("x (m, ileri)")
            if j == 2:
                S = z["pg_sanal"]
                a.scatter(-S[:, 1], S[:, 0], s=0.15, c="#d9822b", linewidths=0, rasterized=True)
            b = ax[1, j]
            Pc = P @ Rc.T + tc
            ok = Pc[:, 2] > 0.5
            u = Pc[ok, 0] * K[0, 0] / Pc[ok, 2] + K[0, 2]
            v = Pc[ok, 1] * K[1, 1] / Pc[ok, 2] + K[1, 2]
            ic = (u >= 0) & (u < W) & (v >= 0) & (v < H)
            b.imshow((0.55 * im + 0.45 * 255).astype(np.uint8))
            sc2 = b.scatter(u[ic], v[ic], c=np.clip(Pc[ok][ic, 2], 0, 40), s=0.6, cmap="Oranges_r", vmin=0, vmax=40,
                            linewidths=0, rasterized=True)
            b.set_xlim(0, W)
            b.set_ylim(H, 0)
            b.set_xticks([])
            b.set_yticks([])
            b.set_title(f"kameradan: {int(ic.sum())} nokta", fontsize=11)
        fig.colorbar(sc, ax=ax[0, :], shrink=0.6, label="z (m)", pad=0.01)
        fig.colorbar(sc2, ax=ax[1, :], shrink=0.8, label="kamera derinliği (m)", pad=0.01)
        fig.suptitle(f"KITTI {dz}, kare {kare}", fontsize=14)
        fig.savefig(f"{cik}/ornek_{dz}_{kare}.png", dpi=110, bbox_inches="tight")
        plt.close(fig)
        print(f"{cik}/ornek_{dz}_{kare}.png")


if __name__ == "__main__":
    main()
