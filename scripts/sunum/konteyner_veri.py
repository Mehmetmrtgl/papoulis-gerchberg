#!/usr/bin/env python3
"""Sunum şekilleri için container'da (rosbag2_py) çıkarılan veri; çizim ana makinede (sekiller.py).

  imu  (D1, D2): ZED IMU'su, tekerlek odometrisi, GPS (giriş kaydından). Dururken (imu_kontrol.py ile aynı tanım) aralık başına
       ortalama ivmeölçer (IMU çerçevesi); eski (zed_imu_govde=false) ve düzeltilmiş (true) dönüşüm zincirinin IMU → base_link
       dönmesi; 2 m GPS parçası başına GPS yön hızı ve IMU açısal hızı (IMU çerçevesi); U dönüşlerinde jiroskobun z tümlevi.
  odom (E4): bir koşunun odom_info_lite'ı (bütün kollar): damga, lost, features, inliers, matches.
Kullanım (container):
  python3 -I /app/scripts/sunum/konteyner_veri.py imu --bag /citrus/01_13B_Jackal --cikti /app/results/sunum/veri/imu.npz
  python3 -I /app/scripts/sunum/konteyner_veri.py odom --kosu /app/results/faz2_3 --cikti /app/results/sunum/veri/odom_faz2_3.npz
"""
import argparse
import importlib.util
import os
import sys

if sys.flags.isolated:
    sys.path[:0] = [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]
SCRIPTS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, SCRIPTS)

import numpy as np  # noqa: E402

import bolum_degerlendir as bd  # noqa: E402


def imu(a):
    spec = importlib.util.spec_from_file_location("imu_kontrol", os.path.join(SCRIPTS, "imu_kontrol.py"))
    ik = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ik)
    spec = importlib.util.spec_from_file_location("citrusfarm_tf", ik.LAUNCH)
    tf = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tf)
    R_eski = ik.zincir(list(tf.TRANSFORMS) + [tf.ZED_IMU_OPTIK], "zed2i_imu_link")
    R_yeni = ik.zincir(list(tf.TRANSFORMS) + [tf.ZED_IMU_GOVDE], "zed2i_imu_link")
    imu_, odo, gps, _ = ik.kayit_oku(a.bag)
    ara = np.array(ik.duragan_araliklar(odo))
    f_ara = np.array([imu_[(imu_[:, 0] >= t0) & (imu_[:, 0] <= t1), 4:7].mean(axis=0) for t0, t1 in ara])
    n_ara = np.array([int(((imu_[:, 0] >= t0) & (imu_[:, 0] <= t1)).sum()) for t0, t1 in ara])
    B = bd.gps_bolumle(gps[:, 0], gps[:, 1:4], argparse.Namespace(esik=5.0, parca=2.0, pay=1))
    tk, dpsi, don = B["tk"], B["dpsi"], B["don"]
    t_orta = (tk[:-1] + tk[1:]) / 2
    gps_hiz = dpsi[1:] / np.diff(t_orta)                    # rad/s, t_orta[k]..t_orta[k+1]
    C = np.vstack([np.zeros(3), np.cumsum(imu_[:, 1:4], axis=0)])
    i0 = np.searchsorted(imu_[:, 0], t_orta[:-1])
    i1 = np.searchsorted(imu_[:, 0], t_orta[1:])
    n = np.maximum(i1 - i0, 1)
    w_par = (C[i1] - C[i0]) / n[:, None]                    # IMU çerçevesinde ortalama ω (rad/s)
    w_par[i1 == i0] = np.nan
    U = []
    for b0, b1 in bd.kosular(don):
        if not don[b0]:
            continue
        g = float(np.degrees(dpsi[b0:b1].sum()))
        if abs(g) < 90:
            continue
        m = (imu_[:, 0] >= tk[b0]) & (imu_[:, 0] < tk[b1])
        tz = imu_[m, 0]
        wint = np.sum((imu_[m, 1:4][1:] + imu_[m, 1:4][:-1]) / 2 * np.diff(tz)[:, None], axis=0)   # IMU çerçevesi, rad
        U.append([float(tk[b0] - gps[0, 0]), float(tk[b1] - gps[0, 0]), g, *wint])
    np.savez_compressed(a.cikti, R_eski=R_eski, R_yeni=R_yeni, ara=ara - gps[0, 0], f_ara=f_ara, n_ara=n_ara,
                        gps_hiz=gps_hiz, w_par=w_par, t_par=t_orta[:-1] - gps[0, 0], u_donus=np.array(U),
                        gps_t0=gps[0, 0])
    print(f"imu: {len(ara)} durağan aralık, {len(gps_hiz)} parça, {len(U)} U dönüşü -> {a.cikti}")


def odom(a):
    from faz2_ozet import odom_bilgi_oku
    O = odom_bilgi_oku(os.path.join(a.kosu, "odom"))
    gps = bd.tum_oku(os.path.join(a.kosu, "degerlendirme", "gps_fix_odometry.tum"))
    out = {f"{k}": v for k, v in O.items()}
    np.savez_compressed(a.cikti, gps_t0=gps[0, 0], **out)
    print(f"odom: {', '.join(f'{k} {len(v)}' for k, v in O.items())} -> {a.cikti}")


def main():
    p = argparse.ArgumentParser()
    alt = p.add_subparsers(dest="is_", required=True)
    q = alt.add_parser("imu")
    q.add_argument("--bag", default="/citrus/01_13B_Jackal")
    q.add_argument("--cikti", required=True)
    q = alt.add_parser("odom")
    q.add_argument("--kosu", required=True)
    q.add_argument("--cikti", required=True)
    a = p.parse_args()
    {"imu": imu, "odom": odom}[a.is_](a)


if __name__ == "__main__":
    main()
