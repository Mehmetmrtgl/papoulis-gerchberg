#!/usr/bin/env python3
"""ROS1 temel bag'inin kısa bölüm denetimi (lvio_claude container'ında, python3 rosbag):
  1) LiDAR -> görüntü izdüşümü (T_velo_cam, disparam.json), 4 kare, PNG; kenar hizası için LiDAR derinliği ile ZED derinliği
     arasındaki medyan oran ve |fark| (ortak piksellerde);
  2) IMU yerçekimi: Microstrain ivmesinin ilk durağan saniyelerdeki ortalaması, LiDAR çerçevesine çevrilmiş, LiDAR'ın yer
     düzlemi normaliyle açı; IMU yöneliminden beklenen yerçekimi ile ölçülen ivme arasındaki açı;
  3) Zaman: Microstrain jiroskop z ile LiDAR tarama-tarama sapma hızı (ardışık taramaların ICP'siz yaklaşığı yerine tarama
     başlık damgasıyla eşlenmiş teker odometrisi yok; burada GPS-RTK başlığının türevi) çapraz ilintisi; ZED görüntü damgası ile
     LiDAR damgası farkının dağılımı.
Kullanım: dogrulama.py <temel.bag> <disparam.json> <çıktı klasörü>"""
import json
import os
import sys

import cv2
import numpy as np
import rosbag

bag, dp, cik = sys.argv[1:4]
os.makedirs(cik, exist_ok=True)
D = json.load(open(dp))
def T(a):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = np.array(D[a]["R"]), np.array(D[a]["t"])
    return M
T_vc = T("T_velo_cam")          # p_velo = T_vc p_cam
T_vi = T("T_velo_imu")
T_cv = np.linalg.inv(T_vc)


def bulut(m):
    f = {x.name: x.offset for x in m.fields}
    dt = np.dtype({"names": ["x", "y", "z", "r", "t"], "formats": ["<f4", "<f4", "<f4", "<u2", "<f4"],
                   "offsets": [f["x"], f["y"], f["z"], f["ring"], f["time"]], "itemsize": m.point_step})
    a = np.frombuffer(m.data, dt, m.width * m.height)
    return np.stack([a["x"], a["y"], a["z"]], 1).astype(np.float64), a["r"], a["t"]


def st(h):
    return h.stamp.to_sec()


b = rosbag.Bag(bag)
K = None
scans, imgs, deps, imu, gps = [], {}, {}, [], []
for tp, m, t in b.read_messages():
    if tp == "/camera/camera_info" and K is None:
        K = np.array(m.K).reshape(3, 3)
    elif tp == "/points_raw":
        scans.append((st(m.header), m))
    elif tp == "/camera/image_raw":
        imgs[st(m.header)] = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width)
    elif tp == "/depth/stereo":
        deps[st(m.header)] = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width)
    elif tp == "/imu_raw":
        q = m.orientation
        imu.append((st(m.header), m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
                    m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z, q.x, q.y, q.z, q.w))
    elif tp == "/gps/odom":
        gps.append((st(m.header), m.pose.pose.position.x, m.pose.pose.position.y))
imu, gps = np.array(imu), np.array(gps)
rap = {}

# 1) izdüşüm
ts = np.array(sorted(imgs))
sec = [scans[i] for i in np.linspace(5, len(scans) - 5, 4).astype(int)]
oran = []
for k, (hs, m) in enumerate(sec):
    p, r, tn = bulut(m)
    t_son = hs + float(tn.max())
    j = int(np.argmin(np.abs(ts - t_son)))
    im = cv2.cvtColor(imgs[ts[j]], cv2.COLOR_GRAY2BGR)
    pc = p @ T_cv[:3, :3].T + T_cv[:3, 3]
    ok = pc[:, 2] > 0.5
    pc = pc[ok]
    uv = pc @ K.T
    u, v = uv[:, 0] / uv[:, 2], uv[:, 1] / uv[:, 2]
    ic = (u >= 0) & (u < im.shape[1]) & (v >= 0) & (v < im.shape[0])
    u, v, z = u[ic], v[ic], pc[ic, 2]
    renk = cv2.applyColorMap(np.clip(z / 20 * 255, 0, 255).astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_JET).reshape(-1, 3)
    for uu, vv, cc in zip(u.astype(int), v.astype(int), renk):
        cv2.circle(im, (uu, vv), 2, tuple(int(c) for c in cc), -1)
    cv2.putText(im, f"lidar t={t_son:.2f} img t={ts[j]:.2f} dt={1000 * (ts[j] - t_son):.0f} ms", (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
    cv2.imwrite(f"{cik}/izdusum_{k}.png", im)
    dz = deps.get(ts[j])
    if dz is not None:
        zz = dz[v.astype(int), u.astype(int)] / 1000.0
        g = zz > 0
        oran.append(np.median(zz[g] / z[g]))
rap["izdusum_zed_lidar_medyan_oran"] = [round(float(x), 3) for x in oran]

# 2) yerçekimi
a0 = imu[imu[:, 0] < imu[0, 0] + 3.0]
acc = a0[:, 4:7].mean(0)
acc_v = T_vi[:3, :3] @ acc
hs, m = scans[3]
p, r, _ = bulut(m)
zem = p[(np.linalg.norm(p[:, :2], axis=1) < 8) & (p[:, 2] < -0.2)]
for _ in range(3):                      # basit RANSAC'sız yineleme: en küçük kareler + aykırı atma
    A = np.c_[zem[:, :2], np.ones(len(zem))]
    c, *_ = np.linalg.lstsq(A, zem[:, 2], rcond=None)
    res = zem[:, 2] - A @ c
    zem = zem[np.abs(res) < 2.5 * np.median(np.abs(res)) + 0.02]
n = np.array([-c[0], -c[1], 1.0]); n /= np.linalg.norm(n)
aci = np.degrees(np.arccos(np.dot(n, acc_v / np.linalg.norm(acc_v))))
q = a0[0, 7:11]
x, y, z, w = q
R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
              [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
              [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
g_b = R.T @ np.array([0, 0, 1.0])
rap["imu_ivme_ort"] = acc.round(3).tolist()
rap["imu_ivme_lidar_cercevesi"] = acc_v.round(3).tolist()
rap["lidar_yer_normali"] = n.round(4).tolist()
rap["ivme_ile_yer_normali_aci_der"] = round(float(aci), 2)
rap["yonelimden_yercekimi_ile_ivme_aci_der"] = round(float(np.degrees(np.arccos(np.dot(g_b, acc / np.linalg.norm(acc))))), 2)
rap["yer_noktasi"] = int(len(zem))

# 3) zaman: jiroskop z ile GPS başlık hızı (yatay hareket yönünün türevi; hız > 0.3 m/s)
tg = gps[:, 0]
v = np.gradient(gps[:, 1:3], tg, axis=0)
hiz = np.linalg.norm(v, axis=1)
yon = np.unwrap(np.arctan2(v[:, 1], v[:, 0]))
w_g = np.gradient(yon, tg)
w_i = np.interp(tg, imu[:, 0], (T_vi[:3, :3] @ imu[:, 1:4].T)[2])
ok = hiz > 0.3
en = None
for dt in np.arange(-0.3, 0.301, 0.01):
    wi = np.interp(tg + dt, imu[:, 0], (T_vi[:3, :3] @ imu[:, 1:4].T)[2])
    c = np.corrcoef(wi[ok], w_g[ok])[0, 1]
    if en is None or c > en[1]:
        en = (dt, c)
rap["jiro_gps_yon_hizi_en_iyi_kayma_s"] = round(float(en[0]), 3)
rap["jiro_gps_ilinti"] = round(float(en[1]), 3)
d = [ts[np.argmin(np.abs(ts - (hs + float(bulut(m)[2].max()))))] - (hs + float(bulut(m)[2].max())) for hs, m in scans[::10]]
rap["goruntu_eksi_tarama_sonu_ms_medyan"] = round(1000 * float(np.median(d)), 1)
json.dump(rap, open(f"{cik}/dogrulama.json", "w"), indent=1)
print(json.dumps(rap, indent=1))
