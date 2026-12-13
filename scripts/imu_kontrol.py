#!/usr/bin/env python3
"""ZED IMU'sunun çerçevesini kayıt üzerinde denetler: citrusfarm_tf.launch.py, zed_imu_govde false ve true.

IMU verisi (çerçevesi zed2i_imu_link) launch dosyasındaki sabit dönüşüm zinciriyle base_link'e taşınır. İki
bağımsız denetim:
  a) Yerçekimi: robot dururken (tekerlek odometrisi |v| < 0.02 m/s ve |ω| < 0.02 rad/s, en az 1 s) ivmeölçerin
     ortalaması, yani özgül kuvvet, base_link'te +z'yi (yukarı) göstermeli. Yerçekiminin kendisi -z.
  b) Jiroskop: GPS-RTK'nın U dönüşlerinde (bolum_degerlendir.py'nin dönüş bölümleri, |GPS açısı| >= 90°)
     ortalama açısal hızın baskın ekseni base_link z olmalı ve işareti GPS'in yön değişimininkiyle aynı olmalı.
     Ayrıca bütün parçalarda base_link z açısal hızının GPS yön değişim hızıyla korelasyonu ve eğimi, U
     dönüşlerinde jiroskobun toplam dönüşünün GPS'inkine oranı. İşaret kuralını ayrıca sınamak için tekerlek
     odometrisinin açısal hızı (base_link z, REP 103) da GPS'le karşılaştırılır.
Container'da:  python3 -I /app/scripts/imu_kontrol.py [--bag /citrus/01_13B_Jackal]
"""
import argparse
import importlib.util
import os
import sys

if sys.flags.isolated:  # -I ile çalışınca ROS paketleri yalnız PYTHONPATH'te
    sys.path[:0] = [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]
BURASI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BURASI)

import numpy as np  # noqa: E402
import yaml  # noqa: E402

import bolum_degerlendir as bd  # noqa: E402

LAUNCH = os.path.join(os.path.dirname(BURASI), "ros_ws/src/sensor_system/launch/citrusfarm_tf.launch.py")
IMU, ODOM, GPS = "/zed2i/zed_node/imu/data", "/jackal_velocity_controller/odom", "/gps/fix/odometry"


def quat_rot(qx, qy, qz, qw):
    n = np.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def zincir(donusumler, cocuk, kok="base_link"):
    """cocuk çerçevesindeki bir vektörü kok çerçevesine taşıyan dönme."""
    ebeveyn = {c: (p, quat_rot(*q)) for p, c, _x, _y, _z, *q in donusumler}
    R = np.eye(3)
    while cocuk != kok:
        p, Rp = ebeveyn[cocuk]
        R = Rp @ R
        cocuk = p
    return R


def kayit_oku(bag):
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    depo = yaml.safe_load(open(os.path.join(bag, "metadata.yaml")))["rosbag2_bagfile_information"]["storage_identifier"]
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=depo), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=[IMU, ODOM, GPS]))
    imu, odo, gps, imu_cerceve = [], [], [], set()

    def st(h):
        return h.stamp.sec + h.stamp.nanosec * 1e-9
    while r.has_next():
        t, d, _ = r.read_next()
        if t == IMU:
            m = deserialize_message(d, Imu)
            imu_cerceve.add(m.header.frame_id)
            w, a = m.angular_velocity, m.linear_acceleration
            imu.append((st(m.header), w.x, w.y, w.z, a.x, a.y, a.z))
        elif t == ODOM:
            m = deserialize_message(d, Odometry)
            odo.append((st(m.header), m.twist.twist.linear.x, m.twist.twist.angular.z))
        else:
            m = deserialize_message(d, Odometry)
            p = m.pose.pose.position
            gps.append((st(m.header), p.x, p.y, p.z))
    srt = lambda a: a[np.argsort(a[:, 0], kind="stable")]  # noqa: E731
    return srt(np.array(imu)), srt(np.array(odo)), srt(np.array(gps)), imu_cerceve


def duragan_araliklar(odo, v_esik=0.02, w_esik=0.02, en_az=1.0, pay=0.2):
    dur = (np.abs(odo[:, 1]) < v_esik) & (np.abs(odo[:, 2]) < w_esik)
    araliklar = []
    for b0, b1 in bd.kosular(dur):
        if dur[b0] and odo[b1 - 1, 0] - odo[b0, 0] >= en_az:
            araliklar.append((odo[b0, 0] + pay, odo[b1 - 1, 0] - pay))
    return araliklar


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--bag", default="/citrus/01_13B_Jackal")
    p.add_argument("--esik", type=float, default=5.0, help="dönüş eşiği (°/s), bolum_degerlendir.py ile aynı")
    p.add_argument("--parca", type=float, default=2.0)
    p.add_argument("--pay", type=int, default=1)
    a = p.parse_args()

    spec = importlib.util.spec_from_file_location("citrusfarm_tf", LAUNCH)
    tf = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tf)
    imu, odo, gps, imu_cerceve = kayit_oku(a.bag)
    print(f"kayıt: IMU {len(imu)} ({imu_cerceve}), tekerlek odometrisi {len(odo)}, GPS {len(gps)}")

    # a) yerçekimi
    araliklar = duragan_araliklar(odo)
    sec = np.zeros(len(imu), dtype=bool)
    for t0, t1 in araliklar:
        sec |= (imu[:, 0] >= t0) & (imu[:, 0] <= t1)
    f_imu = imu[sec, 4:7].mean(axis=0)
    print(f"\na) Yerçekimi: duran aralık {len(araliklar)}, toplam {sum(t1 - t0 for t0, t1 in araliklar):.1f} s, "
          f"IMU örneği {int(sec.sum())}")
    print(f"   ortalama ivmeölçer (IMU çerçevesi): {np.round(f_imu, 3)}  |f| = {np.linalg.norm(f_imu):.3f} m/s²")

    # b) jiroskop: GPS bölümleri bolum_degerlendir.py ile aynı
    ns = argparse.Namespace(esik=a.esik, parca=a.parca, pay=a.pay)
    B = bd.gps_bolumle(gps[:, 0], gps[:, 1:4], ns)
    tk, don, dpsi = B["tk"], B["don"], B["dpsi"]
    dk = [(b0, b1) for b0, b1 in bd.kosular(don) if don[b0]]
    u = [(b0, b1, float(np.degrees(dpsi[b0:b1].sum()))) for b0, b1 in dk]
    u = [x for x in u if abs(x[2]) >= 90.0]
    t_orta = (tk[:-1] + tk[1:]) / 2
    gps_hiz = dpsi[1:] / np.diff(t_orta)                       # rad/s, t_orta[k-1]..t_orta[k] aralığında

    def aralik_ort(t, y, t0, t1):
        m = (t >= t0) & (t < t1)
        return y[m].mean(axis=0) if m.any() else np.full(y.shape[1:], np.nan)

    print(f"\nb) Jiroskop: U dönüşü (|GPS açısı| >= 90°) {len(u)}, parça {len(gps_hiz)}")
    # Tekerlek odometrisinin işareti (GPS'in yön kuralı için, IMU'dan bağımsız)
    o_par = np.array([aralik_ort(odo[:, 0], odo[:, 2:3], t_orta[k], t_orta[k + 1])[0] for k in range(len(gps_hiz))])
    ok = np.isfinite(o_par)
    print(f"   tekerlek odometrisi ω_z ile GPS yön hızı: korelasyon {np.corrcoef(o_par[ok], gps_hiz[ok])[0, 1]:+.3f}, "
          f"eğim {np.polyfit(gps_hiz[ok], o_par[ok], 1)[0]:+.3f}")

    for ad, t in (("zed_imu_govde=false (önceki)", tf.ZED_IMU_OPTIK), ("zed_imu_govde=true (düzeltme)", tf.ZED_IMU_GOVDE)):
        R = zincir(list(tf.TRANSFORMS) + [t], "zed2i_imu_link")
        f = R @ f_imu
        aci = np.degrees(np.arccos(np.clip(f[2] / np.linalg.norm(f), -1, 1)))
        w_base = imu[:, 1:4] @ R.T
        print(f"\n== {ad}")
        print(f"   a) özgül kuvvet base_link'te {np.round(f, 3)} m/s²; birim {np.round(f / np.linalg.norm(f), 3)}; "
              f"+z ile açı {aci:.1f}°")
        eks, pay_z, isaret, oran = [], [], 0, []
        for b0, b1, g in u:
            w = aralik_ort(imu[:, 0], w_base, tk[b0], tk[b1])
            eks.append("xyz"[int(np.argmax(np.abs(w)))])
            pay_z.append(abs(w[2]) / np.linalg.norm(w))
            isaret += int(np.sign(w[2]) == np.sign(g))
            m = (imu[:, 0] >= tk[b0]) & (imu[:, 0] < tk[b1])
            wz, tz = w_base[m, 2], imu[m, 0]
            oran.append(np.degrees(np.sum((wz[1:] + wz[:-1]) / 2 * np.diff(tz))) / g)
        print(f"   b) U dönüşlerinde baskın eksen: x {eks.count('x')}, y {eks.count('y')}, z {eks.count('z')} / {len(u)}; "
              f"z payı |ω_z|/|ω| medyan {np.median(pay_z):.3f} (en az {np.min(pay_z):.3f}); "
              f"ω_z işareti GPS'le aynı {isaret}/{len(u)}")
        print(f"      U dönüşlerinde jiroskop z açısı / GPS açısı: medyan {np.median(oran):.3f} "
              f"(aralık {np.min(oran):.3f}–{np.max(oran):.3f})")
        i_par = np.array([aralik_ort(imu[:, 0], w_base[:, 2:3], t_orta[k], t_orta[k + 1])[0] for k in range(len(gps_hiz))])
        ok = np.isfinite(i_par)
        print(f"      bütün parçalarda base_link ω_z ile GPS yön hızı: korelasyon "
              f"{np.corrcoef(i_par[ok], gps_hiz[ok])[0, 1]:+.3f}, eğim {np.polyfit(gps_hiz[ok], i_par[ok], 1)[0]:+.3f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
