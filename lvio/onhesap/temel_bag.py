#!/usr/bin/env python3
"""Temel ROS1 bag (A0 ve bütün kolların ortak konuları). pg_claude container'ında:
  python3 temel_bag.py <04|01> [--son S]
Çıktı results/lvio/bag/<D>/temel.bag:
  /points_raw          ham VLP-16 taraması: sonlu noktalar, ring, nokta başına zaman. Zaman final yöntemin ideal_lidar
                       düğümündeki kuralla (sfitc/ideal_lidar.py nokta_zamanlari: damga taramanın SONU, 0.1 s dönüş, açı
                       kesri azimuttan). Başlık damgası taramanın başı (damga - süpürme süresi), time = nokta zamanı - başlık (>= 0).
  (imu.bag) /imu_raw   Microstrain GX5 (/microstrain/imu/data), yönelim dahil (çerçeve imu_link); aynı başlık damgalı
                       ardışık örnekler bir sonraki farklı damgaya kadar eşit aralıkla yayılır (aşağıda).
  /camera/image_raw    ZED2i sol rektifiye görüntü, mono8 (bgra8'den).
  /camera/camera_info  ZED sol camera_info (D = 0, rektifiye).
  /depth/stereo        ZED derinliği (depth_registered), 16UC1 mm, 0 geçersiz, 20 m'den uzak geçersiz (PG'nin ZED sınırı).
  /gps/odom            GPS-RTK (/gps/fix/odometry), değerlendirme için.
Bag zamanı ROS2 kaydının alış zamanı."""
import os
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")   # BLAS iş parçacıkları bütün çekirdekleri kaplamasın
os.environ.setdefault("OMP_NUM_THREADS", "1")
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, "/app/ros_ws/src/sfitc")
import cv2  # noqa: E402
import rosbag2_py  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402

import sfitc.ideal_lidar as il  # noqa: E402
import ortak as o  # noqa: E402

KONU = {"/velodyne_points": PointCloud2, "/zed2i/zed_node/left/image_rect_color": Image,
        "/zed2i/zed_node/left/camera_info": CameraInfo, "/zed2i/zed_node/depth/depth_registered": Image,
        "/gps/fix/odometry": Odometry}


def okuyucu(uri, konular):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=list(konular)))
    return r


def damga(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def tarama(m):
    f = {x.name: x.offset for x in m.fields}
    dt = np.dtype({"names": ["x", "y", "z", "i", "r"], "formats": ["<f4", "<f4", "<f4", "<f4", "<u2"],
                   "offsets": [f["x"], f["y"], f["z"], f["intensity"], f["ring"]], "itemsize": m.point_step})
    a = np.frombuffer(m.data, dtype=dt, count=m.width * m.height)
    p = np.stack([a["x"], a["y"], a["z"]], axis=1).astype(np.float64)
    ok = np.isfinite(p).all(axis=1)
    return p[ok], a["i"][ok], a["r"][ok]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dizi")
    ap.add_argument("--son", type=float, default=1e9, help="kaydın ilk S saniyesi (deneme için)")
    ap.add_argument("--cikti", default=None)
    a = ap.parse_args()
    uri = o.DIZI[a.dizi]
    cik = a.cikti or f"/app/results/lvio/bag/{a.dizi}/temel.bag"
    os.makedirs(os.path.dirname(cik), exist_ok=True)
    cik_imu = cik.replace("temel.bag", "imu.bag") if cik.endswith("temel.bag") else cik.replace(".bag", "_imu.bag")
    for y in (cik, cik_imu):
        if os.path.exists(y):
            os.remove(y)
    b = o.Bag1(cik)
    say, bas, t0 = {}, time.time(), None
    sup = []
    r = okuyucu(uri, KONU)
    while r.has_next():
        tp, data, tb = r.read_next()
        t0 = t0 or tb
        if (tb - t0) * 1e-9 > a.son:
            break
        m = deserialize_message(data, KONU[tp])
        n = say[tp] = say.get(tp, 0) + 1
        if tp == "/velodyne_points":
            st = damga(m.header)
            p, inten, ring = tarama(m)
            tn = il.nokta_zamanlari(p, st, "son", 0.1)
            hs = float(tn.min())
            # time alanı float32; başlığa göre (<= 0.1 s) olduğundan hassasiyet yeterli
            b.yaz("/points_raw", o.bulut_msg(hs, "velodyne", p.astype(np.float32), inten, ring, (tn - hs).astype(np.float32), n), tb)
            sup.append(st - hs)
        elif tp == "/zed2i/zed_node/left/image_rect_color":
            k = {"bgra8": 4, "bgr8": 3}[m.encoding]
            im = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * k].reshape(m.height, m.width, k)
            g = cv2.cvtColor(im, cv2.COLOR_BGRA2GRAY if k == 4 else cv2.COLOR_BGR2GRAY)
            b.yaz("/camera/image_raw", o.goruntu_msg(damga(m.header), "camera", g, "mono8", n), tb)
        elif tp == "/zed2i/zed_node/left/camera_info":
            ci = o.T["sensor_msgs/msg/CameraInfo"](
                header=o.baslik(damga(m.header), "camera", n), height=m.height, width=m.width, distortion_model=m.distortion_model,
                D=np.array(m.d, np.float64), K=np.array(m.k, np.float64), R=np.array(m.r, np.float64),
                P=np.array(m.p, np.float64), binning_x=0, binning_y=0,
                roi=o.T["sensor_msgs/msg/RegionOfInterest"](x_offset=0, y_offset=0, height=0, width=0, do_rectify=False))
            b.yaz("/camera/camera_info", ci, tb)
        elif tp == "/zed2i/zed_node/depth/depth_registered":
            d = np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[:, :m.width]
            b.yaz("/depth/stereo", o.goruntu_msg(damga(m.header), "camera", o.derinlik_mm(d), "16UC1", n), tb)
        elif tp == "/gps/fix/odometry":
            P, Q = m.pose.pose.position, m.pose.pose.orientation
            od = o.T["nav_msgs/msg/Odometry"](
                header=o.baslik(damga(m.header), m.header.frame_id, n), child_frame_id=m.child_frame_id,
                pose=o.T["geometry_msgs/msg/PoseWithCovariance"](
                    pose=o.T["geometry_msgs/msg/Pose"](position=o.T["geometry_msgs/msg/Point"](x=P.x, y=P.y, z=P.z),
                                                       orientation=o.T["geometry_msgs/msg/Quaternion"](x=Q.x, y=Q.y, z=Q.z, w=Q.w)),
                    covariance=np.array(m.pose.covariance, np.float64)),
                twist=o.T["geometry_msgs/msg/TwistWithCovariance"](
                    twist=o.T["geometry_msgs/msg/Twist"](linear=o.T["geometry_msgs/msg/Vector3"](x=0.0, y=0.0, z=0.0),
                                                         angular=o.T["geometry_msgs/msg/Vector3"](x=0.0, y=0.0, z=0.0)),
                    covariance=np.zeros(36)))
            b.yaz("/gps/odom", od, tb)
        if sum(say.values()) % 5000 == 0:
            print(f"{(tb - t0) * 1e-9:.0f} s kayıt, {time.time() - bas:.0f} s", flush=True)
    b.kapat()
    # IMU ayrı bag'e: başlık damgaları 1 ms çözünürlüklü ve titrek; ardışık örneklerin ~%17'si bir öncekiyle aynı damgayı
    # taşıyor (verileri farklı). Aynı damgalı ardışık örnekler, bir sonraki farklı damgaya kadar eşit aralıkla yayılır
    # (veri atılmaz; damgalar kesin artan olur; LVI-SAM'in IMU ön integrasyonu dt <= 0'da durur).
    son_t = t0 + a.son * 1e9
    r = okuyucu(uri + "_microstrain", ["/microstrain/imu/data"])
    ims = []
    while r.has_next():
        tp, data, tb = r.read_next()
        if tb > son_t:
            break
        ims.append((deserialize_message(data, Imu), tb))
    hs = np.array([damga(m.header) for m, _ in ims])
    yeni = hs.copy()
    i = 0
    while i < len(hs):
        j = i
        while j + 1 < len(hs) and hs[j + 1] == hs[i]:
            j += 1
        if j > i:
            s2 = hs[j + 1] if j + 1 < len(hs) else hs[i] + 0.005 * (j - i + 1)
            yeni[i:j + 1] = hs[i] + (s2 - hs[i]) * np.arange(j - i + 1) / (j - i + 1)
        i = j + 1
    assert np.all(np.diff(yeni) > 0), "IMU damgaları kesin artan değil"
    say["imu_damgasi_yayilan"] = int((yeni != hs).sum())
    say["imu_en_buyuk_kayma_ms"] = round(1000 * float(np.abs(yeni - hs).max()), 2)
    b = o.Bag1(cik_imu)
    n = 0
    for (m, tb), hy in zip(ims, yeni):
        n += 1
        V = o.T["geometry_msgs/msg/Vector3"]
        q = m.orientation
        im = o.T["sensor_msgs/msg/Imu"](
            header=o.baslik(hy, "imu_link", n),
            orientation=o.T["geometry_msgs/msg/Quaternion"](x=q.x, y=q.y, z=q.z, w=q.w),
            orientation_covariance=np.array(m.orientation_covariance, np.float64),
            angular_velocity=V(x=m.angular_velocity.x, y=m.angular_velocity.y, z=m.angular_velocity.z),
            angular_velocity_covariance=np.array(m.angular_velocity_covariance, np.float64),
            linear_acceleration=V(x=m.linear_acceleration.x, y=m.linear_acceleration.y, z=m.linear_acceleration.z),
            linear_acceleration_covariance=np.array(m.linear_acceleration_covariance, np.float64))
        b.yaz("/imu_raw", im, tb)
    say["/microstrain/imu/data"] = n
    b.kapat()
    sup = np.array(sup)
    print(f"bitti {time.time() - bas:.0f} s: {say}; süpürme süresi medyan {np.median(sup) * 1e3:.1f} ms "
          f"(%5–95 {np.percentile(sup, 5) * 1e3:.1f}–{np.percentile(sup, 95) * 1e3:.1f}) -> {cik}", flush=True)


if __name__ == "__main__":
    main()
