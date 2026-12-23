#!/usr/bin/env python3
"""KITTI kanal deneyi: LVI-SAM / FAST-LIVO2 yapılandırması. CitrusFarm üreticisini (lvio/kos/yapilandir.py) aynen kullanır;
yalnız sensöre bağlı değerler değişir:
  - dış kalibrasyon: tarih kalibrasyonu (k_ortak.kalibrasyon: T_velo_imu, düzeltilmiş cam2);
  - kamera: image_02 düzeltilmiş, P_rect_02 (D = 0), görüntü boyutu bag'den (kayit.json);
  - N_SCAN (LVI-SAM) / scan_line (FAST-LIVO2) = kanal sayısı. Kanal sayısına göre değişen başka ayar yok.
Geri kalan her ayar CitrusFarm koşularıyla aynı (algoritmaların kendi örnekleri; döngü kapama kapalı; GPS yok).
  kyapilandir.py <lvisam|fastlivo2> <64|48|32|24|16|24b|24c> <05|07|09> <çıktı klasörü> --ad <koşu adı> [--sifir_zaman]
  [--gorsel_kapali] [--lvio_param ad=değer ...] (FAST-LIVO2 teşhis, varsayılan kapalı)"""
import argparse
import json
import os
import sys

import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(KOK, "lvio", "kos"))
import yapilandir as y  # noqa: E402

ESLEME = {"05": "2011_09_30_drive_0018", "07": "2011_09_30_drive_0027", "09": "2011_09_30_drive_0033",
          "04": "2011_09_30_drive_0016", "06": "2011_09_30_drive_0020", "08": "2011_09_30_drive_0028", "10": "2011_09_30_drive_0034",
          "00": "2011_10_03_drive_0027", "01": "2011_10_03_drive_0042", "02": "2011_10_03_drive_0034"}


def kalibrasyon(dz):
    """k_ortak.kalibrasyon ile aynı (container'da k_ortak yok: tarih kalibrasyonu worktree'deki kopyadan, kal.json)."""
    return json.load(open(f"{KOK}/veri/bag/{dz}/kal.json"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("alg", choices=["lvisam", "fastlivo2"])
    ap.add_argument("kanal", choices=["64", "48", "32", "24", "16", "24b", "24c"],
                    help="24b / 24c: kaydırılmış 24 kanal maskeleri (kbag.EK_MASKE); N_SCAN / scan_line = 24")
    ap.add_argument("dizi", choices=list(ESLEME))
    ap.add_argument("cikti")
    ap.add_argument("--ad", default="kosu")
    ap.add_argument("--sifir_zaman", action="store_true",
                    help="FAST-LIVO2 zero_time_given: time = 0 bulut (zengin deneyi z16x10); varsayılan kapalı")
    ap.add_argument("--gorsel_kapali", action="store_true",
                    help="FAST-LIVO2 teşhis: img_en 0 (yalnız LiDAR-IMU); varsayılan kapalı")
    ap.add_argument("--lvio_param", action="append", default=[],
                    help="FAST-LIVO2 teşhis yaması parametresi, ad=değer (yaml'a lvio: bölümü); varsayılan yok")
    a = ap.parse_args()
    os.makedirs(a.cikti, exist_ok=True)
    k = kalibrasyon(a.dizi)
    T_vi, T_c2v = np.array(k["T_velo_imu"]), np.array(k["T_cam2_velo"])
    T_vc = np.linalg.inv(T_c2v)
    T_ic = np.linalg.inv(T_vi) @ T_vc
    D = {ad: {"R": M[:3, :3].tolist(), "t": M[:3, 3].tolist()} for ad, M in
         (("T_velo_imu", T_vi), ("T_velo_cam", T_vc), ("T_imu_cam", T_ic))}
    Kc = np.array(k["K"])
    y.K = dict(fx=float(Kc[0, 0]), fy=float(Kc[1, 1]), cx=float(Kc[0, 2]), cy=float(Kc[1, 2]), w=int(k["W"]), h=int(k["H"]))
    kol = f"K{a.kanal}"
    y.KOL[kol] = ("/points_raw", int(a.kanal.rstrip("bc")), a.sifir_zaman, "", "kamera")
    (y.lvisam(kol, a.cikti, D) if a.alg == "lvisam" else y.fastlivo2(kol, a.cikti, D, a.ad))
    if a.alg == "fastlivo2" and (a.gorsel_kapali or a.lvio_param):
        yol = f"{a.cikti}/fastlivo2.yaml"
        m = open(yol).read()
        if a.gorsel_kapali:
            assert m.count("  img_en: 1\n") == 1
            m = m.replace("  img_en: 1\n", "  img_en: 0   # lvio teşhis: görsel güncelleme kapalı\n")
        if a.lvio_param:
            m += "lvio:   # lvio teşhis (FAST-LIVO2_teshis.patch)\n" + "".join(
                f"  {x.split('=', 1)[0]}: {x.split('=', 1)[1]}\n" for x in a.lvio_param)
        open(yol, "w").write(m)
    if a.alg == "lvisam" and a.lvio_param:          # LVI-SAM arama yaması (LVI_SAM_arama.patch): /lvio/... parametreleri
        assert not a.gorsel_kapali
        yol = f"{a.cikti}/params_lidar.yaml"
        open(yol, "a").write("\nlvio:\n" + "".join(f"  {x.split('=', 1)[0]}: {x.split('=', 1)[1]}\n" for x in a.lvio_param))
    open(f"{a.cikti}/konular.txt", "w").write("/imu_raw /camera/image_raw /camera/camera_info /points_raw\nkamera\n")


if __name__ == "__main__":
    main()
