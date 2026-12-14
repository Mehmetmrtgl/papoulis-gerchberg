"""pg.py'deki hole_invalid_mask (PG_BOSLUK_GECERSIZ) iki karede: varsayılan ayar (fill_between kapalı) ve
fill_between açık, r = 0 ve 3. Container'da: python3 scripts/pg_harness/bosluk_sina.py"""
import numpy as np
import pg_harness as h
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2, CameraInfo, Image
from nav_msgs.msg import Odometry
pgm, xp = h.pgm, h.xp
assert hasattr(pgm, "hole_invalid_mask"), "pg.py'de hole_invalid_mask yok"
r = h.okuyucu()
t0, _ = h.bag_zamani(r)
for ts in (525.0, 273.0):
    r.seek(int((t0 + ts - 1.3) * 1e9))
    sc, od, ci, dep = [], [], None, None
    while r.has_next():
        tp, data, tb = r.read_next()
        if tp == h.T_VLP:
            m = deserialize_message(data, PointCloud2); sc.append((h.damga(m.header), m))
        elif tp == h.T_ODOM:
            m = deserialize_message(data, Odometry); od.append((h.damga(m.header), h.poz(m)))
        elif tp == h.T_CI and ci is None:
            ci = deserialize_message(data, CameraInfo)
        elif tp == h.T_DEP and tb * 1e-9 > t0 + ts:
            dep = deserialize_message(data, Image); break
    to = np.array([a for a, _ in od]); lu = h.LU(10, 20930)
    for st, m in sc:
        p, ring = h.bulut(m, 20930, halka=True); lu.ekle(st, p, ring, *od[int(np.argmin(np.abs(to - st)))][1])
    pts, _, _ = lu.bulut()
    z = xp.asarray(h.derinlik(dep)); pre = pgm.zed_preproc(z, h.ZED_MAX); vlp = h.lidar_goruntu(pts, ci, z.shape, "B")
    crop = pgm.lidar_crop(vlp, h.KIRP_720P)
    hg = pgm.ring_window_heights(z.shape[1], float(ci.k[0]), float(ci.k[2]), 2.0)
    for fb in (False, True):
        yay, _, _ = pgm.fuse_depth(z, pre, vlp, crop, h.DIFF_MAX, pgm.LPFCache(), "gaussian", h.NCUT, 3, h.ITER, h.Log(),
                                   final_force=True, keep_lidar=True, hole_fill="lidar", lpf_pad=32, fill_between=fb,
                                   fill_tau=0.2, fill_heights=hg)
        for rr in (0, 3):
            sil = pgm.hole_invalid_mask(yay, z, vlp, rr)
            n_y = int(xp.count_nonzero(xp.isfinite(yay))); n_s = int(xp.count_nonzero(sil))
            print(f"t={ts:.0f} s fill_between={fb} r={rr}: yayın {n_y} piksel, silinecek {n_s} (%{100 * n_s / n_y:.2f})")
