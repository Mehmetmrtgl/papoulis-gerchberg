"""LU'nun tarama başına nokta sınırı (P = ilk taramanın boyu) kameranın gördüğü yerde LiDAR'ı siliyor mu? Tek kare denetimi."""
import numpy as np
import pg_harness as h
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2, CameraInfo
from nav_msgs.msg import Odometry
r = h.okuyucu(konular=(h.T_VLP, h.T_ODOM, h.T_CI))
t0, _ = h.bag_zamani(r)
for ts in (525.0, 807.0, 273.0):
    r.seek(int((t0 + ts - 1.3) * 1e9))
    sc, od, ci = [], [], None
    while r.has_next():
        tp, data, tb = r.read_next()
        if tb * 1e-9 > t0 + ts + 0.05:
            break
        if tp == h.T_VLP:
            m = deserialize_message(data, PointCloud2); sc.append((h.damga(m.header), m))
        elif tp == h.T_ODOM:
            m = deserialize_message(data, Odometry); od.append((h.damga(m.header), h.poz(m)))
        elif tp == h.T_CI and ci is None:
            ci = deserialize_message(data, CameraInfo)
    to = np.array([a for a, _ in od])
    for P in (20930, None):
        lu = h.LU(10, P)
        for st, m in sc:
            p, ring = h.bulut(m, P, halka=True)
            R, t = od[int(np.argmin(np.abs(to - st)))][1]
            lu.ekle(st, p, ring, R, t)
        pts, _, _ = lu.bulut()
        v = h.np_(h.lidar_goruntu(pts, ci, (720, 1280), "B"))
        sut = np.isfinite(v).sum(axis=0)
        print(f"t={ts:.0f} s P={P}: tarama boyları {[m.width * m.height for _, m in sc[-3:]]}, LU noktası {len(pts)}, "
              f"LiDAR pikseli {int(np.isfinite(v).sum())}, sütun dilimleri {[int(sut[i:i + 128].sum()) for i in range(0, 1280, 128)]}")
    p = h.bulut(sc[-1][1], None)
    az = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
    kes = az[20930] if len(az) > 20930 else np.nan
    print(f"   son tarama: ilk noktanın azimutu {az[0]:.1f}, son noktanınki {az[-1]:.1f}; atılan dilim {kes:.1f} -> {az[-1]:.1f} derece")
