#!/usr/bin/env python3
"""Kol başına LVI-SAM / FAST-LIVO2 yapılandırması (lvio_noetic'te ya da ana makinede, yalnız numpy).
  yapilandir.py <lvisam|fastlivo2> <A0|A1|A2|A3|V1|V2> <çıktı klasörü> [--kap 15]
Dış kalibrasyon results/lvio/disparam.json'dan (resmi citrusfarm_tf zinciri). Kollar arasında yalnız LiDAR girdisi, N_SCAN,
zaman kipi ve derinlik görüntüsü konusu değişir; geri kalan her ayar aynı. Yazılanlar: params_lidar.yaml + params_camera.yaml
(LVI-SAM) ya da fastlivo2.yaml + camera.yaml (FAST-LIVO2) ve oynatılacak konuların listesi konular.txt.
Ortak kararlar (docs/lvio_deneyleri.md'de):
  - döngü kapama kapalı (LVI-SAM'in LiDAR ve görsel döngüsü; FAST-LIVO2'de yok; karşılaştırılan yöntem yalnız odometri);
  - GPS kullanılmaz (konusu oynatılmaz);
  - kamera kalibrasyonu çevrim içi kestirilmez (LVI-SAM estimate_extrinsic 0, estimate_td 0; varsayılanlar);
  - gürültü ve diğer ayarlar algoritmaların kendi varsayılan / dönen LiDAR örnek yapılandırmaları (LVI-SAM params_*.yaml,
    FAST-LIVO2 NTU_VIRAL.yaml)."""
import argparse
import json
import os

import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
KOL = {
    #      LiDAR konusu,        N_SCAN, sıfır zaman, derinlik görüntüsü, ek bag
    "A0": ("/points_raw", 16, False, "", None),
    "A1": ("/points_acc10", 16, True, "", "onhesap"),
    "A2": ("/points_hyb_a2", 86, False, "", "hibrit"),
    "A3": ("/points_hyb_a3", 86, True, "", "hibrit"),
    "V1": ("/points_raw", 16, False, "/depth/stereo", None),
    "V2": ("/points_raw", 16, False, "/depth/fused", "onhesap"),
}
K = dict(fx=524.8094482421875, fy=524.8094482421875, cx=648.505615234375, cy=357.38775634765625, w=1280, h=720)  # ZED sol camera_info


def T(d, ad):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = np.array(d[ad]["R"]), np.array(d[ad]["t"])
    return M


def quat(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2
    y = np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2
    z = np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2
    i = int(np.argmax([w, x, y, z]))
    if i == 0:
        x, y, z = (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w)
    elif i == 1:
        w, y, z = (R[2, 1] - R[1, 2]) / (4 * x), (R[0, 1] + R[1, 0]) / (4 * x), (R[0, 2] + R[2, 0]) / (4 * x)
    elif i == 2:
        w, x, z = (R[0, 2] - R[2, 0]) / (4 * y), (R[0, 1] + R[1, 0]) / (4 * y), (R[1, 2] + R[2, 1]) / (4 * y)
    else:
        w, x, y = (R[1, 0] - R[0, 1]) / (4 * z), (R[0, 2] + R[2, 0]) / (4 * z), (R[1, 2] + R[2, 1]) / (4 * z)
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def rpy(R):
    """pcl::getTransformation(x, y, z, roll, pitch, yaw) = Rz(yaw) Ry(pitch) Rx(roll)."""
    return np.arctan2(R[2, 1], R[2, 2]), np.arcsin(-np.clip(R[2, 0], -1, 1)), np.arctan2(R[1, 0], R[0, 0])


def f(v):
    return ", ".join(f"{x:.6f}" for x in np.ravel(v))


def lvisam(kol, cik, D):
    konu, nscan, _, derinlik, _ = KOL[kol]
    T_vi, T_vc, T_ic = T(D, "T_velo_imu"), T(D, "T_velo_cam"), T(D, "T_imu_cam")
    R_vi = T_vi[:3, :3]
    # LiDAR -> kamera (ROS eksenleri: x = kamera z, y = -kamera x, z = -kamera y); öznitelik ışınları bu çerçevede
    R_rc = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
    T_cv = np.linalg.inv(T_vc)
    R_lc, t_lc = R_rc @ T_cv[:3, :3], R_rc @ T_cv[:3, 3]
    ro, pi, ya = rpy(R_lc)
    q_lb = quat(R_vi)                                  # LiDAR -> VINS gövdesi (IMU)
    open(f"{cik}/params_lidar.yaml", "w").write(f"""# lvio: LVI-SAM config/params_lidar.yaml (6f83063) temel alınarak; değişenler 'lvio' notlu
PROJECT_NAME: "lvi_sam"
lvi_sam:
  pointCloudTopic: "{konu}"   # lvio: kol {kol}
  imuTopic: "/imu_raw"
  useImuHeadingInitialization: true
  savePCD: false
  savePCDDirectory: "/Downloads/LOAM/"
  N_SCAN: {nscan}   # lvio: ham 16; hibritte 16 + 70 yapay halka
  Horizon_SCAN: 1800
  timeField: "time"
  downsampleRate: 1
  imuAccNoise: 3.9939570888238808e-03
  imuGyrNoise: 1.5636343949698187e-03
  imuAccBiasN: 6.4356659353532566e-05
  imuGyrBiasN: 3.5640318696367613e-05
  imuGravity: 9.80511
  extrinsicTrans: [{f(T_vi[:3, 3])}]   # lvio: IMU'nun LiDAR çerçevesindeki konumu (T_velo_imu)
  extrinsicRot: [{f(R_vi)}]   # lvio: R_velo_imu
  extrinsicRPY: [{f(R_vi)}]   # lvio: R_velo_imu
  edgeThreshold: 1.0
  surfThreshold: 0.1
  edgeFeatureMinValidNum: 10
  surfFeatureMinValidNum: 100
  odometrySurfLeafSize: 0.4
  mappingCornerLeafSize: 0.2
  mappingSurfLeafSize: 0.4
  z_tollerance: 1000
  rotation_tollerance: 1000
  numberOfCores: 4
  mappingProcessInterval: 0.15
  surroundingkeyframeAddingDistThreshold: 1.0
  surroundingkeyframeAddingAngleThreshold: 0.2
  surroundingKeyframeDensity: 2.0
  surroundingKeyframeSearchRadius: 50.0
  loopClosureEnableFlag: false   # lvio: döngü kapama kapalı
  surroundingKeyframeSize: 25
  historyKeyframeSearchRadius: 20.0
  historyKeyframeSearchTimeDiff: 30.0
  historyKeyframeSearchNum: 25
  historyKeyframeFitnessScore: 0.3
  globalMapVisualizationSearchRadius: 1000.0
  globalMapVisualizationPoseDensity: 10.0
  globalMapVisualizationLeafSize: 1.0
""")
    T_ic_ = T_ic
    open(f"{cik}/params_camera.yaml", "w").write(f"""%YAML:1.0
# lvio: LVI-SAM config/params_camera.yaml (6f83063) temel alınarak; değişenler 'lvio' notlu
project_name: "lvi_sam"
imu_topic: "/imu_raw"
image_topic: "/camera/image_raw"
point_cloud_topic: "lvi_sam/lidar/deskew/cloud_deskewed"
depth_image_topic: "{derinlik}"   # lvio: boş = orijinal LiDAR eşlemesi; V1 stereo, V2 birleşik
lidar_to_imu_q: [{f(q_lb)}]   # lvio: R_velo_imu kuaterniyonu (x y z w); orijinal sabit (0, 1, 0, 0)
use_lidar: 1
lidar_skip: 3
align_camera_lidar_estimation: 1
# lvio: LiDAR -> kamera (ROS eksenli) dönüşümü, T_velo_cam'dan
lidar_to_cam_tx: {t_lc[0]:.6f}
lidar_to_cam_ty: {t_lc[1]:.6f}
lidar_to_cam_tz: {t_lc[2]:.6f}
lidar_to_cam_rx: {ro:.6f}
lidar_to_cam_ry: {pi:.6f}
lidar_to_cam_rz: {ya:.6f}
model_type: PINHOLE   # lvio: ZED sol, rektifiye
camera_name: camera
image_width: {K['w']}
image_height: {K['h']}
distortion_parameters:
   k1: 0.0
   k2: 0.0
   p1: 0.0
   p2: 0.0
projection_parameters:
   fx: {K['fx']}
   fy: {K['fy']}
   cx: {K['cx']}
   cy: {K['cy']}
fisheye_mask: "/config/fisheye_mask_720x540.jpg"
acc_n: 0.02
gyr_n: 0.01
acc_w: 0.002
gyr_w: 4.0e-5
g_norm: 9.805
estimate_extrinsic: 0
extrinsicRotation: !!opencv-matrix   # lvio: R_imu_cam
   rows: 3
   cols: 3
   dt: d
   data: [{f(T_ic_[:3, :3])}]
extrinsicTranslation: !!opencv-matrix   # lvio: t_imu_cam
   rows: 3
   cols: 1
   dt: d
   data: [{f(T_ic_[:3, 3])}]
max_cnt: 150
min_dist: 20
freq: 0   # lvio: görüntü 10 Hz, hepsi yayınlanır (örnekte 20)
F_threshold: 1.0
show_track: 0   # lvio: görselleştirme kapalı
equalize: 1
fisheye: 0   # lvio: rektifiye iğne deliği
max_solver_time: 0.035
max_num_iterations: 10
keyframe_parallax: 10.0
estimate_td: 0
td: 0
rolling_shutter: 0
rolling_shutter_tr: 0
loop_closure: 0   # lvio: döngü kapama kapalı
skip_time: 0.0
skip_dist: 0.0
debug_image: 0
match_image_scale: 0.5
vocabulary_file: "/config/brief_k10L6.bin"
brief_pattern_file: "/config/brief_pattern.yml"
""")
    yorumsuz(f"{cik}/params_camera.yaml")


def yorumsuz(yol):
    """OpenCV FileStorage (LVI-SAM'in VINS yapılandırması) yorumlara ve ASCII dışı karakterlere takılıyor: yorumlar atılır
    (açıklamalar params_lidar.yaml'da ve docs/lvio_deneyleri.md'de)."""
    satir = []
    for l in open(yol):
        if l.startswith("%YAML"):
            satir.append(l)
            continue
        l = l.split("#")[0].rstrip()
        if l:
            satir.append(l + "\n")
    open(yol, "w").write("".join(satir))


def fastlivo2(kol, cik, D, ad):
    konu, nscan, sifir, derinlik, _ = KOL[kol]
    T_vi, T_vc = T(D, "T_velo_imu"), T(D, "T_velo_cam")
    T_iv = np.linalg.inv(T_vi)
    T_cv = np.linalg.inv(T_vc)
    open(f"{cik}/fastlivo2.yaml", "w").write(f"""# lvio: FAST-LIVO2 config/NTU_VIRAL.yaml (0d2c034, dönen 16 halkalı LiDAR örneği) temel alınarak; değişenler 'lvio' notlu
common:
  img_topic: "/camera/image_raw"   # lvio
  lid_topic: "{konu}"   # lvio: kol {kol}
  imu_topic: "/imu_raw"   # lvio
  img_en: 1
  lidar_en: 1
  ros_driver_bug_fix: false
extrin_calib:
  extrinsic_T: [{f(T_iv[:3, 3])}]   # lvio: LiDAR'ın IMU çerçevesindeki konumu
  extrinsic_R: [{f(T_iv[:3, :3])}]   # lvio: R_imu_velo
  Rcl: [{f(T_cv[:3, :3])}]   # lvio: R_cam_velo
  Pcl: [{f(T_cv[:3, 3])}]   # lvio: t_cam_velo
time_offset:
  lidar_time_offset: 0.0   # lvio: başlık damgası süpürme başı (ham) ya da birikimin anı; örnekte -0.1 (Ouster damgası)
  imu_time_offset: 0.0
  img_time_offset: 0.0
  exposure_time_init: 0.0
preprocess:
  point_filter_num: 3
  filter_size_surf: 0.1
  lidar_type: 2   # lvio: Velodyne
  scan_line: {nscan}   # lvio
  blind: 1.0
  vel_time_to_ms: 1000.0   # lvio: time alanı saniye
  zero_time_given: {str(sifir).lower()}   # lvio: true ise time = 0 bulut (birikim, A3) olduğu gibi alınır
vio:
  max_iterations: 5
  outlier_threshold: 1000
  img_point_cov: 100
  patch_size: 8
  patch_pyrimid_level: 3
  normal_en: true
  raycast_en: false
  inverse_composition_en: false
  exposure_estimate_en: true
  inv_expo_cov: 0.1
  depth_image_topic: "{derinlik}"   # lvio: boş = orijinal (LiDAR noktalarından görsel harita noktası); V1 stereo, V2 birleşik
  depth_step: 4   # lvio
imu:
  imu_en: true
  imu_int_frame: 30
  acc_cov: 0.5
  gyr_cov: 0.3
  b_acc_cov: 0.0001
  b_gyr_cov: 0.0001
lio:
  max_iterations: 5
  dept_err: 0.02
  beam_err: 0.01
  min_eigen_value: 0.0025
  voxel_size: 0.5
  max_layer: 2
  max_points_num: 50
  layer_init_num: [5, 5, 5, 5, 5]
local_map:
  map_sliding_en: false
  half_map_size: 100
  sliding_thresh: 8
uav:
  imu_rate_odom: false
  gravity_align_en: false
publish:
  dense_map_en: false   # lvio: yayın yükü
  pub_effect_point_en: false
  pub_plane_en: false
  pub_scan_num: 1
  blind_rgb_points: 0.0
evo:
  seq_name: "{ad}"   # lvio: koşu adı; pozlar Log/result/<ad>.txt (veri zamanı, TUM)
  pose_output_en: true   # lvio
pcd_save:
  pcd_save_en: false
  type: 0
  colmap_output_en: false
  filter_size_pcd: 0.15
  interval: -1
image_save:
  img_save_en: false
  interval: 1
""")
    open(f"{cik}/camera.yaml", "w").write(f"""# lvio: ZED sol, rektifiye (camera_info)
cam_model: Pinhole
cam_width: {K['w']}
cam_height: {K['h']}
scale: 1.0
cam_fx: {K['fx']}
cam_fy: {K['fy']}
cam_cx: {K['cx']}
cam_cy: {K['cy']}
cam_d0: 0.0
cam_d1: 0.0
cam_d2: 0.0
cam_d3: 0.0
""")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("alg", choices=["lvisam", "fastlivo2"])
    ap.add_argument("kol")
    ap.add_argument("cikti")
    ap.add_argument("--ad", default="kosu")
    ap.add_argument("--lvio_param", action="append", default=[],
                    help="arama yamaları parametresi ad=değer (yaml'a lvio: bölümü); varsayılan yok")
    a = ap.parse_args()
    if a.kol.startswith("S:"):                      # arama (citrus_arama): S:<N_SCAN> -> /points_sanal, ek bag "hibrit"
        KOL[a.kol] = ("/points_sanal", int(a.kol[2:]), False, "", "hibrit")
    assert a.kol in KOL, f"bilinmeyen kol {a.kol}"
    os.makedirs(a.cikti, exist_ok=True)
    D = json.load(open(f"{KOK}/results/lvio/disparam.json"))
    (lvisam(a.kol, a.cikti, D) if a.alg == "lvisam" else fastlivo2(a.kol, a.cikti, D, a.ad))
    if a.lvio_param:
        yol = f"{a.cikti}/{'params_lidar.yaml' if a.alg == 'lvisam' else 'fastlivo2.yaml'}"
        open(yol, "a").write("\nlvio:\n" + "".join(f"  {x.split('=', 1)[0]}: {x.split('=', 1)[1]}\n" for x in a.lvio_param))
    konu, _, _, derinlik, ek = KOL[a.kol]
    konular = ["/imu_raw", "/camera/image_raw", "/camera/camera_info", konu] + ([derinlik] if derinlik else [])
    open(f"{a.cikti}/konular.txt", "w").write(" ".join(dict.fromkeys(konular)) + "\n" + (ek or "") + "\n")


if __name__ == "__main__":
    main()
