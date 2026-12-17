#!/usr/bin/env python3
"""CitrusFarm resmi dış kalibrasyonundan (citrusfarm_tf.launch.py zinciri) LVIO parametreleri:
T_velo_imu (Microstrain), T_velo_cam (ZED sol optik), T_imu_cam. Çıktı: JSON (results/lvio/disparam.json)."""
import json
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation as Rot

TF = {  # (ebeveyn, çocuk): x y z qx qy qz qw   (citrusfarm_tf.launch.py)
    ("base_link", "velodyne"): (0.0400, 0.0000, 0.3787, 0, 0, 0, 1),
    ("velodyne", "gps_rtk"): (-0.2200, 0.0000, 0.1530, 0, 0, 0, 1),
    ("velodyne", "flir_blackfly"): (0.2178, 0.0049, -0.0645, 0.5076, -0.4989, 0.4960, -0.4974),
    ("flir_blackfly", "microstrain_link"): (-0.0061, 0.0157, -0.1895, 0.4987, 0.5050, -0.4987, 0.4977),
    ("flir_blackfly", "zed2i_base_link"): (-0.0663, 0.0956, -0.0161, 0.0020, -0.0081, 0.0031, 1.0000),
}


def T(k):
    x, y, z, qx, qy, qz, qw = TF[k]
    M = np.eye(4)
    M[:3, :3] = Rot.from_quat([qx, qy, qz, qw]).as_matrix()
    M[:3, 3] = [x, y, z]
    return M


T_v_b = T(("velodyne", "flir_blackfly"))
T_v_imu = T_v_b @ T(("flir_blackfly", "microstrain_link"))
T_v_cam = T_v_b @ T(("flir_blackfly", "zed2i_base_link"))       # zed2i_base_link = sol optik çerçeve (zincirdeki gibi)
T_imu_cam = np.linalg.inv(T_v_imu) @ T_v_cam
T_v_gps = T(("velodyne", "gps_rtk"))
out = {}
for ad, M in (("T_velo_imu", T_v_imu), ("T_velo_cam", T_v_cam), ("T_imu_cam", T_imu_cam), ("T_velo_gps", T_v_gps)):
    out[ad] = dict(R=np.round(M[:3, :3], 6).tolist(), t=np.round(M[:3, 3], 6).tolist(),
                   q_xyzw=np.round(Rot.from_matrix(M[:3, :3]).as_quat(), 6).tolist(),
                   rpy_zyx_deg=np.round(Rot.from_matrix(M[:3, :3]).as_euler("ZYX", degrees=True), 3).tolist())
yol = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), "../../results/lvio/disparam.json")
json.dump(out, open(yol, "w"), indent=1)
for k, v in out.items():
    print(k, "R=", v["R"], "t=", v["t"], "ZYX°=", v["rpy_zyx_deg"])
