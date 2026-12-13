#!/usr/bin/env python3
"""CitrusFarm'ın resmi kalibrasyon dosyalarını citrusfarm_tf.launch.py'deki sabit dönüşümlerle karşılaştırır.

Dosyalar (veri setinin Calibration/results klasörü):
  https://ucr-robotics.s3.us-west-2.amazonaws.com/citrus-farm-dataset/Calibration/results/
  01-multi-cam-result.yaml      Kalibr çoklu kamera: cam0 Blackfly, cam1 ZED2i sol, cam2 ZED2i sağ, cam3 FLIR ADK,
                                cam4 MAPIR. T_cn_cnm1, cam(n-1) koordinatlarını cam(n) koordinatlarına taşır; TF'teki
                                (ebeveyn cam(n-1), çocuk cam(n)) karşılığı bunun tersidir.
  02-imu-cam-result.yaml        Kalibr IMU-kamera: Microstrain GX5 ile Blackfly. T_cam_imu IMU koordinatlarını kamera
                                koordinatlarına taşır; TF'te (ebeveyn kamera, çocuk IMU) aynen karşılığıdır.
  03-lidar-cam-result.txt       velodyne -> Blackfly (x y z, roll pitch yaw ve quaternion olarak)
  04-lidar-gps-result.txt       velodyne -> GPS alıcısının merkezi (yalnız öteleme)
  05-baselink-lidar-result.txt  base_link -> velodyne
Fark tanımı (her bağ için, ikisi de ebeveyndeki çocuk pozu): Δt = t_resmi - t_launch (ebeveyn eksenlerinde, cm);
ΔR = R_resmi · R_launchᵀ (ebeveyn eksenlerinde roll/pitch/yaw, derece; ROS kuralı R = Rz(yaw)·Ry(pitch)·Rx(roll)).
PG, LU bulutunu (çerçevesi velodyne) ZED derinlik görüntüsünün çerçevesine TF ile taşır (pg.py, lidar_extrinsic=tf);
bu yüzden asıl karşılaştırma velodyne -> zed2i_left_camera_optical_frame bileşiğidir.
--bag verilirse kayıttaki ZED camera_info'larının iç parametreleri Kalibr'in cam1 değerleriyle de karşılaştırılır.
Kullanım:  python3 -I scripts/kalibrasyon_karsilastir.py <kalibrasyon klasörü> [--bag /citrus/01_13B_Jackal]
"""
import argparse
import importlib.util
import os
import re
import sys

if sys.flags.isolated:  # -I ile çalışınca ROS paketleri yalnız PYTHONPATH'te
    sys.path[:0] = [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]

import numpy as np  # noqa: E402
import yaml  # noqa: E402

BURASI = os.path.dirname(os.path.abspath(__file__))
LAUNCH = os.path.join(os.path.dirname(BURASI), "ros_ws/src/sensor_system/launch/citrusfarm_tf.launch.py")
KAMERA = "zed2i_left_camera_optical_frame"


def quat_rot(qx, qy, qz, qw):
    n = np.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_quat(R):
    """Dönme matrisinden quaternion (x, y, z, w), w >= 0."""
    w = np.sqrt(max(0.0, 1 + np.trace(R))) / 2
    if w > 1e-6:
        q = np.array([(R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w])
    else:  # 180°'ye yakın: en büyük köşegenden
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = np.sqrt(max(0.0, 1 + R[i, i] - R[j, j] - R[k, k])) * 2
        q = np.zeros(4)
        q[i], q[j], q[k], q[3] = s / 4, (R[j, i] + R[i, j]) / s, (R[k, i] + R[i, k]) / s, (R[k, j] - R[j, k]) / s
    return q * (1 if q[3] >= 0 else -1)


def rpy_rot(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def rot_rpy(R):
    return np.array([np.arctan2(R[2, 1], R[2, 2]), np.arcsin(np.clip(-R[2, 0], -1, 1)), np.arctan2(R[1, 0], R[0, 0])])


def aci(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def so3(R):
    U, _, Vt = np.linalg.svd(R)
    return U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt


def T(R=np.eye(3), t=(0, 0, 0)):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, t
    return M


def ters(M):
    return T(M[:3, :3].T, -M[:3, :3].T @ M[:3, 3])


def launch_dönüşümleri():
    spec = importlib.util.spec_from_file_location("citrusfarm_tf", LAUNCH)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return {c: (p, T(quat_rot(qx, qy, qz, qw), (x, y, z)))
            for p, c, x, y, z, qx, qy, qz, qw in list(m.TRANSFORMS) + [m.ZED_IMU_OPTIK]}


def zincir(tf, kok, cocuk):
    M = np.eye(4)
    while cocuk != kok:
        p, Tp = tf[cocuk]
        M = Tp @ M
        cocuk = p
    return M


def sayilar(metin, anahtar):
    """'anahtar = a, b, c' satırındaki sayılar (anahtar örn. 'x, y, z, qx, qy, qz, qw')."""
    m = re.search(r"^\s*" + re.escape(anahtar) + r"\s*=\s*([-+0-9.eE,\s]+)$", metin, re.M)
    if not m:
        raise ValueError(f"'{anahtar}' satırı yok")
    return [float(v) for v in m.group(1).split(",")]


def matris(liste):
    M = np.array(liste, dtype=float)
    if M.shape != (4, 4):
        raise ValueError("4x4 değil")
    return T(so3(M[:3, :3]), M[:3, 3])


def fark(ad, A, B, eksen="ebeveyn"):
    """A: launch, B: resmi; ikisi de ebeveyndeki çocuk pozu."""
    dt = (B[:3, 3] - A[:3, 3]) * 100
    dR = B[:3, :3] @ A[:3, :3].T
    rpy = np.degrees(rot_rpy(dR))
    print(f"   {ad:44s} Δt ({eksen}) [{dt[0]:+6.2f} {dt[1]:+6.2f} {dt[2]:+6.2f}] cm |Δt| {np.linalg.norm(dt):5.2f} cm   "
          f"ΔR roll/pitch/yaw [{rpy[0]:+6.3f} {rpy[1]:+6.3f} {rpy[2]:+6.3f}]° toplam {aci(dR):5.3f}°")
    return dt, rpy


def piksel_kaymasi(T_launch, T_resmi, K, gen, yuk, derinlikler=(2.0, 5.0, 10.0, 1e6)):
    """LiDAR noktası launch dönüşümüyle (u, v) pikseline düşüyorsa resmi dönüşümle nereye düşer (aynı K ile)."""
    u, v = np.meshgrid(np.linspace(0, gen - 1, 33), np.linspace(0, yuk - 1, 19))
    u, v = u.ravel(), v.ravel()
    ray = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)])
    sonuc = []
    for d in derinlikler:
        pc = ray * d                                              # launch kamerasında nokta
        pl = T_launch[:3, :3] @ pc + T_launch[:3, 3:4]            # velodyne'de
        pr = T_resmi[:3, :3].T @ (pl - T_resmi[:3, 3:4])          # resmi kamerada
        u2, v2 = K[0, 0] * pr[0] / pr[2] + K[0, 2], K[1, 1] * pr[1] / pr[2] + K[1, 2]
        du, dv = u2 - u, v2 - v
        sonuc.append((d, np.median(du), np.median(dv), np.max(np.hypot(du, dv))))
    return sonuc


def camera_info_oku(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo
    meta = yaml.safe_load(open(os.path.join(bag, "metadata.yaml")))["rosbag2_bagfile_information"]
    konular = [t["topic_metadata"]["name"] for t in meta["topics_with_message_count"]
               if t["topic_metadata"]["type"] == "sensor_msgs/msg/CameraInfo"]
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=meta["storage_identifier"]),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=konular))
    bulunan = {}
    while r.has_next() and len(bulunan) < len(konular):
        t, d, _ = r.read_next()
        if t not in bulunan:
            bulunan[t] = deserialize_message(d, CameraInfo)
    return bulunan


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("klasor", help="beş kalibrasyon dosyasının klasörü")
    p.add_argument("--bag", help="ZED camera_info'larını okumak için kayıt (container içi yol)")
    a = p.parse_args()
    oku = lambda f: open(os.path.join(a.klasor, f), encoding="ascii").read()  # noqa: E731

    cam = yaml.safe_load(oku("01-multi-cam-result.yaml"))
    imu = yaml.safe_load(oku("02-imu-cam-result.yaml"))
    lc, lg, bl = oku("03-lidar-cam-result.txt"), oku("04-lidar-gps-result.txt"), oku("05-baselink-lidar-result.txt")
    tf = launch_dönüşümleri()

    print("01-multi-cam-result.yaml kameraları:")
    for k in sorted(cam):
        print(f"   {k}: {cam[k]['rostopic']:45s} {cam[k]['resolution']}  iç parametreler {np.round(cam[k]['intrinsics'], 2)}")

    # 03: RPY ile quaternion birbirini tutuyor mu
    x, y, z, r_, p_, yw = sayilar(lc, "x, y, z, roll, pitch, yaw")
    q03 = sayilar(lc, "x, y, z, qx, qy, qz, qw")
    R03q, R03e = quat_rot(*q03[3:]), rpy_rot(r_, p_, yw)
    print(f"\n03 kendi içinde: RPY'den ve quaternion'dan dönme farkı {aci(R03e @ R03q.T):.4f}°, "
          f"öteleme farkı {np.linalg.norm(np.array(q03[:3]) - [x, y, z]) * 100:.2f} cm")

    resmi = {  # ebeveyn -> çocuk, ebeveyndeki çocuk pozu
        ("base_link", "velodyne"): T(quat_rot(*sayilar(bl, "x, y, z, qx, qy, qz, qw")[3:]),
                                    sayilar(bl, "x, y, z, qx, qy, qz, qw")[:3]),
        ("velodyne", "gps_rtk"): T(np.eye(3), sayilar(lg, "x, y, z")),
        ("velodyne", "flir_blackfly"): T(R03q, q03[:3]),
        ("flir_blackfly", "microstrain_link"): matris(imu["cam0"]["T_cam_imu"]),
        ("flir_blackfly", "zed2i_base_link"): ters(matris(cam["cam1"]["T_cn_cnm1"])),
        ("zed2i_rgb_left", "zed2i_rgb_right"): ters(matris(cam["cam2"]["T_cn_cnm1"])),
        ("zed2i_rgb_right", "flir_adk"): ters(matris(cam["cam3"]["T_cn_cnm1"])),
        ("flir_adk", "mapir"): ters(matris(cam["cam4"]["T_cn_cnm1"])),
    }
    print("\nBağ bağ (launch -> resmi):")
    for (par, coc), B in resmi.items():
        A = zincir(tf, par, coc)
        fark(f"{par} -> {coc}", A, B)
        if (par, coc) == ("flir_blackfly", "zed2i_base_link"):
            qA, qB = rot_quat(A[:3, :3]), rot_quat(B[:3, :3])
            print(f"      quaternion launch {np.round(qA, 4)}  resmi (Kalibr cam1'in tersi) {np.round(qB, 4)}")
            print(f"      ters alınmadan (T_cn_cnm1 aynen) kullanılsaydı: öteleme farkı "
                  f"{np.linalg.norm(matris(cam['cam1']['T_cn_cnm1'])[:3, 3] - A[:3, 3]) * 100:.1f} cm")

    # Bileşik: velodyne -> ZED sol (PG'nin TF'ten okuduğu)
    T_launch = zincir(tf, "velodyne", KAMERA)
    T_resmi = resmi[("velodyne", "flir_blackfly")] @ resmi[("flir_blackfly", "zed2i_base_link")]
    print(f"\nBileşik velodyne -> {KAMERA} (PG'nin okuduğu; launch'ta zed2i_base_link -> {KAMERA} birim):")
    print(f"   launch: t {np.round(T_launch[:3, 3], 4)} m, q {np.round(rot_quat(T_launch[:3, :3]), 4)}")
    print(f"   resmi : t {np.round(T_resmi[:3, 3], 4)} m, q {np.round(rot_quat(T_resmi[:3, :3]), 4)}")
    fark("velodyne eksenlerinde (x ileri, y sol, z yukarı)", T_launch, T_resmi, "velodyne")
    # Aynı farkın kamera eksenlerinde ifadesi: kameradaki dönme farkı
    D = ters(T_launch) @ T_resmi
    rpy_k = np.degrees(rot_rpy(D[:3, :3]))
    print(f"   kamera eksenlerinde (x sağ, y aşağı, z ileri): öteleme {np.round(D[:3, 3] * 100, 2)} cm, "
          f"dönme x/y/z [{rpy_k[0]:+.3f} {rpy_k[1]:+.3f} {rpy_k[2]:+.3f}]°")
    K1 = cam["cam1"]["intrinsics"]
    K = np.array([[K1[0], 0, K1[2]], [0, K1[1], K1[3]], [0, 0, 1]])
    gen, yuk = cam["cam1"]["resolution"]
    print("   LiDAR noktasının ZED görüntüsündeki kayması (launch -> resmi, Kalibr cam1 K ile; görüntü ızgarası):")
    for d, du, dv, mx in piksel_kaymasi(T_launch, T_resmi, K, gen, yuk):
        print(f"      derinlik {'sonsuz' if d > 1e5 else f'{d:4.0f} m'}: medyan Δu {du:+.2f} px, Δv {dv:+.2f} px, en çok {mx:.2f} px")

    # GPS kolu (değerlendirme çerçevesi için)
    T_bg = zincir(tf, "base_link", "gps_rtk")
    T_bg_resmi = resmi[("base_link", "velodyne")] @ resmi[("velodyne", "gps_rtk")]
    print(f"\nbase_link -> gps_rtk: launch {np.round(T_bg[:3, 3], 4)} m, resmi (05 ∘ 04) {np.round(T_bg_resmi[:3, 3], 4)} m")

    if a.bag:
        print(f"\nKayıttaki camera_info'lar ({a.bag}) ile Kalibr cam1:")
        for t, m in sorted(camera_info_oku(a.bag).items()):
            k = np.array(m.k).reshape(3, 3)
            P = np.array(m.p).reshape(3, 4)
            print(f"   {t}: çerçeve {m.header.frame_id}, {m.width}x{m.height}, model '{m.distortion_model}', "
                  f"D {np.round(m.d, 4).tolist()}")
            print(f"      K fx {k[0, 0]:.2f} fy {k[1, 1]:.2f} cx {k[0, 2]:.2f} cy {k[1, 2]:.2f};  "
                  f"P fx {P[0, 0]:.2f} cx {P[0, 2]:.2f} cy {P[1, 2]:.2f} Tx {P[0, 3]:.3f}")
            if (m.width, m.height) == (gen, yuk):
                dcx, dcy = K1[2] - k[0, 2], K1[3] - k[1, 2]
                print(f"      Kalibr - camera_info: fx {K1[0] - k[0, 0]:+.2f} fy {K1[1] - k[1, 1]:+.2f} cx {dcx:+.2f} "
                      f"cy {dcy:+.2f} px  (cx farkının açı karşılığı {np.degrees(np.arctan(dcx / k[0, 0])):+.3f}°, "
                      f"cy {np.degrees(np.arctan(dcy / k[1, 1])):+.3f}°)")
            else:
                s = m.width / gen
                print(f"      çözünürlük farklı; Kalibr cam1 x{s:.3f} ölçekle: fx {K1[0] * s:.2f} cx {(K1[2] + 0.5) * s - 0.5:.2f} "
                      f"cy {(K1[3] + 0.5) * s - 0.5:.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
