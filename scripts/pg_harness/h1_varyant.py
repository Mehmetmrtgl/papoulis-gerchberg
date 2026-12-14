#!/usr/bin/env python3
"""Sızıntı varyantları (çevrimdışı, koşu yok): varsayılan PG (lidar başlangıcı), (a) maskeli süzgeç (pg_lpf_maskeli),
(b) en yakın geçerli ZED pikselinden başlangıç (pg_hole_fill=zed) ve başvuru için tez başlangıcı (inpaint), h1_mekanizma.py
ile aynı 240 karede (40 parça x 6 kare, 5 kare adım; LU 10 tarama, canlı P). Ölçülen: ZED-geçerli yayın piksellerinde ve pg
kolunun ORB noktalarında |PG − ZED| / ZED, en yakın ZED-geçersiz piksele ve en yakın LiDAR pikseline uzaklığa göre.
GPU (HARNESS_GPU=1) önerilir. Kullanım: h1_varyant.py <çıktı.npz>
"""
import sys
import time

import numpy as np

import pg_harness as ph
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from nav_msgs.msg import Odometry

xp, pgm = ph.xp, ph.pgm
ndix = pgm.cupyx.scipy.ndimage
VAR = [("L", "lidar", False), ("M", "lidar", True), ("Z", "zed", False), ("T", "inpaint", False)]
ORNEK = 20000


def main():
    cikti = sys.argv[1]
    r = ph.okuyucu()
    t0, sure = ph.bag_zamani(r)
    P = None
    while P is None and r.has_next():
        tp, data, _ = r.read_next()
        if tp == ph.T_VLP:
            m = deserialize_message(data, PointCloud2)
            P = m.width * m.height
    rng = np.random.default_rng(0)
    K, PX, ci, i, bas = [], [], None, 0, time.time()
    for k in range(40):
        ts = t0 + 20.0 + k * (sure - 60.0) / 39
        r.seek(int((ts - 1.5) * 1e9))
        vlp, odom, dep, rgb = [], [], {}, {}
        while r.has_next():
            tp, data, tb = r.read_next()
            if tb * 1e-9 > ts + 6 * 5 * 0.1 + 0.6:
                break
            if tp == ph.T_VLP:
                m = deserialize_message(data, PointCloud2); vlp.append((ph.damga(m.header), m))
            elif tp == ph.T_ODOM:
                m = deserialize_message(data, Odometry); odom.append((ph.damga(m.header), ph.poz(m)))
            elif tp == ph.T_DEP:
                m = deserialize_message(data, Image); dep[ph.damga(m.header)] = m
            elif tp == ph.T_RGB:
                m = deserialize_message(data, Image); rgb[ph.damga(m.header)] = m
            elif tp == ph.T_CI and ci is None:
                ci = deserialize_message(data, CameraInfo)
        to = np.array([a for a, _ in odom])
        lu = ph.LU(10, P)
        sirali = []
        for st, m in vlp:
            p, ring = ph.bulut(m, P, halka=True)
            R, tt = odom[int(np.argmin(np.abs(to - st)))][1]
            lu.ekle(st, p, ring, R, tt)
            sirali.append((st, [h for h in lu.halka]))
        for s in sorted(s for s in dep if s >= ts and s in rgb)[::5][:6]:
            j = int(np.argmin([abs(a[0] - s) for a in sirali]))
            if abs(sirali[j][0] - s) > 0.1 or j < 9:
                continue
            lu.halka = sirali[j][1]
            pts, _, _ = lu.bulut(10)
            zed_raw = ph.derinlik(dep[s])
            g = ph.gri(rgb[s])
            zx = xp.asarray(zed_raw)
            pre = pgm.zed_preproc(zx, ph.ZED_MAX)
            vB = ph.lidar_goruntu(pts, ci, zed_raw.shape, "B")
            zv = np.isfinite(zed_raw) & (zed_raw > 0)
            d_bos = ph.np_(ndix.distance_transform_edt(xp.asarray(zv)))
            d_lid = ph.np_(ndix.distance_transform_edt(~xp.isfinite(vB)))
            Y = {}
            for ad, hf, mk in VAR:
                yay, _, _, crop = ph.pg_calistir(zx, pre, vB, "B", hf, maskeli=mk)
                Y[ad] = yay
            t_, b_, l_, r_ = crop
            H, W = zed_raw.shape
            bant = np.zeros((H, W), bool)
            bant[t_:H - b_, l_:W - r_] = True
            sec = np.flatnonzero((zv & bant).ravel())
            sec = rng.choice(sec, min(ORNEK, sec.size), replace=False)
            rec = dict(kare=np.full(sec.size, i, np.int32), zed=zed_raw.ravel()[sec], d_bos=d_bos.ravel()[sec].astype(np.float32),
                       d_lid=d_lid.ravel()[sec].astype(np.float32))
            for ad in Y:
                rec[ad] = Y[ad].ravel()[sec].astype(np.float32)
            PX.append(rec)
            x, y, _ = ph.orb(g, Y["L"])
            dZ, u, v = ph.get_depth(zed_raw, x, y)
            kr = dict(kare=np.full(len(x), i, np.int32), zed_gecerli=zv[v, u], dZ=dZ.astype(np.float32),
                      d_bos=d_bos[v, u].astype(np.float32), d_lid=d_lid[v, u].astype(np.float32))
            for ad in Y:
                kr[ad] = ph.get_depth(Y[ad], x, y)[0].astype(np.float32)
            K.append(kr)
            i += 1
        print(f"parça {k + 1}/40, kare {i}, {time.time() - bas:.0f} s", flush=True)
    out = {f"px_{a}": np.concatenate([d[a] for d in PX]) for a in PX[0]}
    out.update({f"kp_{a}": np.concatenate([d[a] for d in K]) for a in K[0]})
    np.savez_compressed(cikti, **out)
    print(f"bitti: {i} kare -> {cikti}", flush=True)


if __name__ == "__main__":
    main()
