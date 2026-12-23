#!/usr/bin/env python3
"""SGBM derinliğini (/kitti/derinlik/stereo, k_derinlik.py) FoundationStereo çıktısıyla aynı biçimde dışa aktarır (pg_claude):
  python3 sgbm_png.py <dizi>  -> results/lvio/kitti_arama/sgbm_png/<dizi>/<kare:06d>.png, fark × 256 (uint16, 0 geçersiz),
  d = fx · B / Z. Sonda her karede geri dönüşün (Z' = fx · B / d') en büyük bağıl farkı yazılır."""
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, "/home/mehmet/papoulis-gerchberg-version-claude/scripts/kitti")
import k_ortak as ko  # noqa: E402
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from kamera_derinlik import okuyucu, sonraki  # noqa: E402

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def main():
    dz = sys.argv[1]
    D = ko.Dizi(dz)
    fx, B = D.kal["fx"], D.kal["taban"]
    cik = f"{KOK}/results/lvio/kitti_arama/sgbm_png/{dz}"
    os.makedirs(cik, exist_ok=True)
    it = okuyucu(dz, "stereo")
    fark, tasma = 0.0, 0
    for i in range(D.n):
        Z = sonraki(it, D.t_tetik[i]).astype(np.float64)
        v = np.isfinite(Z) & (Z > 0)
        d = np.zeros(Z.shape)
        d[v] = fx * B / Z[v]
        q = np.round(d * 256.0)
        tasma += int((q > 65535).sum())
        q = np.clip(q, 0, 65535).astype(np.uint16)
        cv2.imwrite(f"{cik}/{i:06d}.png", q)
        Z2 = np.where(q > 0, fx * B / np.maximum(q / 256.0, 1e-9), np.nan)
        if v.any():
            fark = max(fark, float(np.nanmax(np.abs(Z2[v] - Z[v]) / Z[v])))
        assert ((q > 0) == v).all(), f"kare {i}: geçerlilik değişti"
        if i % 500 == 0:
            print(dz, i, D.n, flush=True)
    print("bitti", dz, D.n, "en büyük bağıl fark", fark, "taşma", tasma, flush=True)


if __name__ == "__main__":
    main()
