#!/usr/bin/env python3
"""Final yöntemin nitel derinlik kareleri (CitrusFarm, çevrimdışı, PG harness'ı, GPU). faz1.py'nin kare döngüsü; faz1.kare_isle
yerine buradaki işlev (faz1.py değişmez). Final koşunun zinciri: ideal_lidar gibi deskew + LiDAR ofseti (--deskew), tekerlek +
Microstrain IMU EKF pozları, görünürlük denetimi tau 0.2, maskeli PG M_a25_i5.
Karede bir npz: rgb, zed (ham ZED), seyrek1 / seyrek10 (görünürlük denetiminden sonra izdüşürülmüş LiDAR, 1 / 10 tarama:
seyrek_ti1 / seyrek_ti10 kollarının girdisi), final (PG yayını, 10 tarama).
Kullanım (container): HARNESS_GPU=1 PG_BAG=/citrus/01_13B_Jackal python3 final_kareler.py --dizi 01 --t 699 791 979 1151 \
  --cikti /app/results/cf_final_derinlik/kareler
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import faz1  # noqa: E402

h, xp = faz1.h, faz1.xp
_SON = {}
_gri_asil = h.gri


def _gri(m):
    _SON["rgb"] = faz1.renkli(m)
    return _gri_asil(m)


h.gri = _gri


def kare_isle(no, s, zed_raw, g, tarama, lu_c, lu_s, odom_c, odom_s, girdiler, varyantlar, F):
    F.append(dict(kare=no, t=s))
    if _SON.get("bitti"):
        return []
    zed_raw_x = xp.asarray(zed_raw)
    zed_pre = faz1.pgm.zed_preproc(zed_raw_x, h.ZED_MAX)
    gri_x = xp.asarray(g, dtype=xp.float32) / 255.0
    lu = faz1.EK_LU["ti"][1]
    v = {}
    for H in (1, 10):
        pts, _ = faz1.gorunurluk(*lu.bulut(H))
        v[H] = h.lidar_goruntu(pts, faz1.CI, faz1.HW, "B")
    yay, _, _, _ = faz1.pg_kos(zed_raw_x, zed_pre, v[10], gri_x, faz1.varyant_coz("M_a25_i5"))
    np.savez_compressed(_SON["cikti"], t=np.float64(s), rgb=_SON["rgb"], zed=zed_raw.astype(np.float32),
                        seyrek1=h.np_(v[1]).astype(np.float32), seyrek10=h.np_(v[10]).astype(np.float32),
                        final=h.np_(yay).astype(np.float32))
    print(f"kaydedildi: {_SON['cikti']} (t = {s:.3f} s)", flush=True)
    _SON["bitti"] = True
    return []


faz1.kare_isle = kare_isle


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--dizi", required=True)
    p.add_argument("--t", type=int, nargs="+", required=True)
    p.add_argument("--cikti", required=True)
    a = p.parse_args()
    os.makedirs(a.cikti, exist_ok=True)
    for t in a.t:
        _SON.clear()
        _SON["cikti"] = os.path.join(a.cikti, f"{a.dizi}_{t:04d}.npz")
        sys.argv = ["faz1", "/tmp/final_kare.npz", "--varyant", "M_a25_i5", "--girdi", "H10@ti",
                    "--poz", f"ti=/app/results/microstrain/ekf/{a.dizi}.tum", "--deskew", "ti", "--gorunurluk", "0.2",
                    "--bas", str(t), "--son", str(t + 1), "--adim", "1"]
        faz1.main()


if __name__ == "__main__":
    main()
