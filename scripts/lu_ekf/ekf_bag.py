#!/usr/bin/env python3
"""EKF (robot_localization ekf_node) girdi kayıtları: ham_veri.py'nin npz'sinden, kayıttaki zaman damgalarıyla, her VO/tekerlek
ağırlık oranı için bir mcap. Kovaryanslar ölçülen gürültülerden (gurultu.py) kurulur; ekf_node yalnız mesajdaki kovaryansı
kullandığı için ağırlık mesajlara yazılır (pozlar elle ortalanmaz).

Konular ve kovaryanslar:
  /vo/odom (nav_msgs/Odometry, frame odom_vo -> base_link): ZED kolunun görsel odometrisi (RTAB-Map pozu). ekf_node'da
     diferansiyel modda 6 serbestlik: ardışık pozların farkı gövde çerçevesinde hıza çevrilir ve ölçüm kovaryansı
     (C_şimdiki + C_önceki)·dt olur (robot_localization 3.5 ros_filter.cpp, 7e). Bu yüzden poz kovaryansı σ_hız² / (2·dt)
     yazılır (dt = 0.1 s): ekf_node'un gördüğü hız varyansı ölçülen kare başına VO hız gürültüsüne eşit olur.
     Ölçülen σ_hız: vx 0.098, vy 0.067, vz 0.081 m/s (tekerleğe göre ölçek çıkarılarak; yan/dikey gerçek hız ~0);
     roll 4.75, pitch 9.17, yaw 2.99 °/s (VO dönme artışı − jiroskop tümlevi, kare başına sd / dt).
     İz kaybı (sıfır poz) mesajları atlanır: ekf_node bu sürede tekerlek + IMU ile sürer.
  /teker/odom (frame odom -> base_link): tekerlek odometrisi; yalnız ileri hız kullanılır. vx varyansı
     k · σ_vx,VO² · (f_tekerlek / f_VO): saniye başına bilgi olarak VO k kat daha kesin (tekerlek 50 Hz, VO 10 Hz).
  /imu/data (frame zed2i_imu_link): ZED jiroskobu; dururken ölçülen sabit sapma çıkarılır (base_link'te roll −0.046,
     pitch −0.102, yaw −0.036 °/s; kayıt başı ve sonu, 12 s). Açısal hız kovaryansı dururken ölçülen örnek başına gürültü
     (base_link'te sd 0.119, 0.274, 0.239 °/s), IMU çerçevesine döndürülmüş. Yalnız açısal hızlar kullanılır.
  /gps/fix/odometry: başvuru (EKF'ye girmez).
Kullanım (container): python3 -I /app/scripts/lu_ekf/ekf_bag.py --ham /app/results/lu_ekf/veri/ham.npz \
                          --k 10 100 1000 --cikti /app/results/lu_ekf/girdi [--jiro_sapma ROLL PITCH YAW]
  --jiro_sapma (varsayılan kapalı): başka bir dizide dururken ölçülen sapma (base_link, °/s).
"""
import argparse
import json
import os
import sys

if sys.flags.isolated:
    sys.path[:0] = [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]
BURASI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BURASI)
sys.path.insert(0, os.path.dirname(BURASI))

import numpy as np  # noqa: E402

import gurultu  # noqa: E402

DT_VO, F_VO, F_TEKER = 0.1, 10.0, 50.0
SIGMA_VO_LIN = np.array([0.098, 0.067, 0.081])                          # m/s
SIGMA_VO_ACI = np.radians([4.75, 9.17, 2.99])                            # rad/s
JIRO_SAPMA_GOVDE = np.radians([-0.046, -0.102, -0.036])                 # rad/s, base_link
JIRO_SD_GOVDE = np.radians([0.1186, 0.2737, 0.2393])                    # rad/s, örnek başına


def damga_yaz(h, t):
    h.stamp.sec = int(np.floor(t))
    h.stamp.nanosec = int(round((t - np.floor(t)) * 1e9))
    if h.stamp.nanosec >= 1_000_000_000:
        h.stamp.sec += 1
        h.stamp.nanosec -= 1_000_000_000


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--ham", required=True)
    p.add_argument("--k", type=float, nargs="+", default=[10, 100, 1000])
    p.add_argument("--cikti", required=True)
    p.add_argument("--jiro_sapma", type=float, nargs=3, metavar=("ROLL", "PITCH", "YAW"),
                   help="çıkarılacak jiroskop sapması, base_link'te °/s (verilmezse 01_13B'de dururken ölçülen değerler)")
    a = p.parse_args()
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Imu

    z = np.load(a.ham)
    imu, tk, gps, vo = z["imu"], z["teker"], z["gps"], z["vo"]
    kayip = np.all(vo[:, 1:4] == 0, axis=1)
    vo = vo[~kayip]
    R = gurultu.imu_dondurme()                                           # IMU -> base_link
    b_imu = R.T @ (np.radians(a.jiro_sapma) if a.jiro_sapma else JIRO_SAPMA_GOVDE)
    C_imu = R.T @ np.diag(JIRO_SD_GOVDE ** 2) @ R
    pc_vo = np.r_[SIGMA_VO_LIN ** 2, SIGMA_VO_ACI ** 2] / (2 * DT_VO)
    bosluk = np.diff(vo[:, 0])
    bilgi = dict(vo_kayip_mesaj=int(kayip.sum()), vo_en_buyuk_bosluk_s=float(bosluk.max()),
                 vo_0p2s_ustu_bosluk_toplam_s=float(bosluk[bosluk > 0.2].sum()), vo_poz_kovaryansi=pc_vo.tolist(),
                 imu_sapma_cikarilan_imu_cercevesi=b_imu.tolist(), imu_aci_kovaryansi=C_imu.tolist(), k={})

    def iletiler(k):
        out = []
        for r in vo:
            m = Odometry()
            damga_yaz(m.header, r[0])
            m.header.frame_id, m.child_frame_id = "odom_vo", "base_link"
            p_, q = m.pose.pose.position, m.pose.pose.orientation
            p_.x, p_.y, p_.z = map(float, r[1:4])
            q.x, q.y, q.z, q.w = map(float, r[4:8])
            c = np.zeros(36)
            c[[0, 7, 14, 21, 28, 35]] = pc_vo
            m.pose.covariance = c.tolist()
            m.twist.covariance = (np.eye(6).ravel() * 1e6).tolist()
            out.append(("/vo/odom", r[0], m))
        s2 = float(k * SIGMA_VO_LIN[0] ** 2 * F_TEKER / F_VO)
        bilgi["k"][str(int(k))] = dict(teker_vx_varyansi=s2)
        for r in tk:
            m = Odometry()
            damga_yaz(m.header, r[0])
            m.header.frame_id, m.child_frame_id = "odom", "base_link"
            m.twist.twist.linear.x = float(r[8])
            m.twist.twist.angular.z = float(r[13])
            c = np.eye(6).ravel() * 1e6
            c[0] = s2
            m.twist.covariance = c.tolist()
            m.pose.covariance = (np.eye(6).ravel() * 1e6).tolist()
            out.append(("/teker/odom", r[0], m))
        for r in imu:
            m = Imu()
            damga_yaz(m.header, r[0])
            m.header.frame_id = "zed2i_imu_link"
            w = np.asarray(r[1:4]) - b_imu
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = map(float, w)
            m.angular_velocity_covariance = C_imu.ravel().tolist()
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(float, r[4:7])
            m.linear_acceleration_covariance = (np.eye(3).ravel() * 1e6).tolist()
            m.orientation_covariance = [-1.0] + [0.0] * 8                 # yönelim yok
            out.append(("/imu/data", r[0], m))
        for r in gps:
            m = Odometry()
            damga_yaz(m.header, r[0])
            m.header.frame_id, m.child_frame_id = "gps", "base_link"
            m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = map(float, r[1:4])
            m.pose.pose.orientation.w = 1.0
            out.append(("/gps/fix/odometry", r[0], m))
        out.sort(key=lambda x: x[1])
        return out

    tipler = {"/vo/odom": "nav_msgs/msg/Odometry", "/teker/odom": "nav_msgs/msg/Odometry", "/imu/data": "sensor_msgs/msg/Imu",
              "/gps/fix/odometry": "nav_msgs/msg/Odometry"}
    os.makedirs(a.cikti, exist_ok=True)
    for k in a.k:
        uri = os.path.join(a.cikti, f"k{int(k)}")
        if os.path.exists(uri):
            sys.exit(f"{uri} zaten var")
        w = rosbag2_py.SequentialWriter()
        w.open(rosbag2_py.StorageOptions(uri=uri, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
        for i, (ad, tip) in enumerate(tipler.items()):
            w.create_topic(rosbag2_py.TopicMetadata(name=ad, type=tip, serialization_format="cdr"))
        for ad, t, m in iletiler(k):
            w.write(ad, serialize_message(m), int(round(t * 1e9)))
        del w
        print(f"yazıldı: {uri}", flush=True)
    json.dump(bilgi, open(os.path.join(a.cikti, "kovaryans.json"), "w"), indent=1)
    print(json.dumps({k: v for k, v in bilgi.items() if k not in ("imu_aci_kovaryansi",)}, indent=1))


if __name__ == "__main__":
    main()
