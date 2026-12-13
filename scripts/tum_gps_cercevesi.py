#!/usr/bin/env python3
"""Odometri kestirimlerini (base_link pozu, TUM) GPS alıcısının merkezine taşır: p' = p + R(q)·l.

Veri seti GPS-RTK konumunun alıcının merkezine ait olduğunu, ATE'den önce kestirimlerin GPS çerçevesine taşınması
gerektiğini söylüyor. l = base_link -> gps_rtk ötelemesi; citrusfarm_tf.launch.py'deki zincirden okunur
(base_link -> velodyne -> gps_rtk; veri setinin 05-baselink-lidar-result.txt ve 04-lidar-gps-result.txt değerleri,
(-0.18, 0, 0.5317) m). Konumu tam (0,0,0) olan satırlar (RTAB-Map'in iz kaybı pozu) olduğu gibi kalır, böylece sonraki
adımlar onları yine ayırabilir. Dosyalar yerinde değiştirilir; kullanılan l standart çıktıya yazılır.
Launch dosyası içe aktarılmaz (ROS paketleri gerekmesin diye), TRANSFORMS listesi metinden okunur.
Kullanım: tum_gps_cercevesi.py <dosya.tum> [...]
"""
import ast
import os
import sys

import numpy as np

LAUNCH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                      "ros_ws/src/sensor_system/launch/citrusfarm_tf.launch.py")


def quat_rot(qx, qy, qz, qw):
    n = np.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def gps_kolu(kok="base_link", cocuk="gps_rtk"):
    agac = ast.parse(open(LAUNCH, encoding="utf-8").read())
    liste = next(ast.literal_eval(d.value) for d in agac.body
                 if isinstance(d, ast.Assign) and any(getattr(h, "id", "") == "TRANSFORMS" for h in d.targets))
    ebeveyn = {c: (p, quat_rot(qx, qy, qz, qw), np.array([x, y, z])) for p, c, x, y, z, qx, qy, qz, qw in liste}
    R, t = np.eye(3), np.zeros(3)
    while cocuk != kok:
        p, Rp, tp = ebeveyn[cocuk]
        R, t = Rp @ R, Rp @ t + tp
        cocuk = p
    return t


def tasi(a, l):
    """a: TUM satırları (t x y z qx qy qz qw). Konumu (0,0,0) olmayanlara R(q)·l eklenir."""
    a = a.copy()
    s = ~np.all(a[:, 1:4] == 0.0, axis=1)
    q = a[s, 4:8] / np.linalg.norm(a[s, 4:8], axis=1, keepdims=True)
    v, w = q[:, :3], q[:, 3:4]
    L = np.broadcast_to(l, v.shape)
    c = np.cross(v, L)
    a[s, 1:4] += L + 2 * w * c + 2 * np.cross(v, c)              # R(q)·l
    return a, int(s.sum())


def main():
    if len(sys.argv) < 2:
        print(__doc__, file=sys.stderr)
        return 1
    l = gps_kolu()
    print(f"kestirimler GPS alıcısının merkezine taşındı: p + R·l, l = base_link -> gps_rtk = "
          f"({l[0]:.4f}, {l[1]:.4f}, {l[2]:.4f}) m (citrusfarm_tf.launch.py)")
    for f in sys.argv[1:]:
        a = np.loadtxt(f, ndmin=2)
        b, n = tasi(a, l)
        np.savetxt(f, b, fmt="%.9f")
        print(f"   {os.path.basename(f)}: {n}/{len(a)} poz taşındı")
    return 0


if __name__ == "__main__":
    sys.exit(main())
