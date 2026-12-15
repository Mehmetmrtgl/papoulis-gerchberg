#!/usr/bin/env python3
"""Ham ROS 1 kayıtlarından (CitrusFarm base_*.bag, odom_*.bag) referans poz yumuşatıcısının girdileri.

Okunan konular: /microstrain/imu/data (GX5, ~200 Hz), /piksi/navsatfix_best_fix (RTK çözüm durumu, kovaryans),
/piksi/debug/receiver_state (çözülebilirse), /jackal_velocity_controller/odom (odom_*.bag).
Çıktı tek npz. Host'ta, rosbags kurulu bir ortamda çalışır (konteynerde /dataset bağlı değil).

Kullanım: python3 -I cikar_ros1.py --dizin /dataset/mehmet/citrus_farm/04_13D_Jackal --cikti results/ref_poz/04/ham_ros1.npz
"""
import argparse
import glob
import os

import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--dizin", required=True)
    p.add_argument("--cikti", required=True)
    a = p.parse_args()
    ts = get_typestore(Stores.ROS1_NOETIC)
    imu, fix, rs, odo = [], [], [], []
    rs_alan = None
    dosyalar = sorted(glob.glob(os.path.join(a.dizin, "base_*.bag"))) + sorted(glob.glob(os.path.join(a.dizin, "odom_*.bag")))
    for yol in dosyalar:
        with Reader(yol) as r:
            for c in r.connections:
                if c.msgtype not in ts.types:
                    try:
                        ts.register(get_types_from_msg(c.msgdef.data if hasattr(c.msgdef, "data") else c.msgdef, c.msgtype))
                    except Exception as e:  # noqa: BLE001
                        print("tür kaydedilemedi:", c.msgtype, e)
            istek = [c for c in r.connections if c.topic in ("/microstrain/imu/data", "/piksi/navsatfix_best_fix",
                                                             "/piksi/debug/receiver_state",
                                                             "/jackal_velocity_controller/odom")]
            for c, t_kayit, ham in r.messages(connections=istek):
                try:
                    m = ts.deserialize_ros1(ham, c.msgtype)
                except Exception as e:  # noqa: BLE001
                    if c.topic == "/piksi/debug/receiver_state" and rs_alan is None:
                        print("receiver_state çözülemedi:", e)
                        rs_alan = "yok"
                    continue
                if c.topic == "/piksi/debug/receiver_state":
                    if rs_alan is None:
                        rs_alan = [f for f in dir(m) if not f.startswith("_")]
                        print("receiver_state alanları:", rs_alan)
                    fm = getattr(m, "fix_mode", "")
                    rs.append((t_kayit * 1e-9, str(fm), int(getattr(m, "num_sat", -1)), int(getattr(m, "rtk_mode_fix", -1))))
                    continue
                st = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
                if c.topic == "/microstrain/imu/data":
                    q, w, ac = m.orientation, m.angular_velocity, m.linear_acceleration
                    imu.append((st, t_kayit * 1e-9, w.x, w.y, w.z, ac.x, ac.y, ac.z, q.x, q.y, q.z, q.w))
                elif c.topic == "/piksi/navsatfix_best_fix":
                    cv = m.position_covariance
                    fix.append((st, t_kayit * 1e-9, m.latitude, m.longitude, m.altitude, m.status.status,
                                m.status.service, cv[0], cv[4], cv[8], m.position_covariance_type))
                else:
                    ps, q, tw = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
                    odo.append((st, ps.x, ps.y, ps.z, q.x, q.y, q.z, q.w, tw.linear.x, tw.angular.z))
        print(yol, len(imu), len(fix), len(rs), len(odo), flush=True)
    imu, fix, odo = (np.array(x)[np.argsort(np.array(x)[:, 0], kind="stable")] for x in (imu, fix, odo))
    os.makedirs(os.path.dirname(os.path.abspath(a.cikti)), exist_ok=True)
    rs_t = np.array([x[0] for x in rs]) if rs else np.zeros(0)
    rs_mod = np.array([x[1] for x in rs]) if rs else np.zeros(0, dtype="<U1")
    rs_sat = np.array([x[2] for x in rs]) if rs else np.zeros(0)
    np.savez_compressed(a.cikti, imu=imu, fix=fix, odo=odo, rs_t=rs_t, rs_mod=rs_mod, rs_sat=rs_sat)
    print(f"{a.cikti}: IMU {len(imu)}, fix {len(fix)}, receiver_state {len(rs)}, odom {len(odo)}")
    if len(fix):
        print("fix durumu:", dict(zip(*np.unique(fix[:, 5], return_counts=True))))
    if len(rs):
        print("fix_mode:", dict(zip(*np.unique(rs_mod, return_counts=True))))


if __name__ == "__main__":
    main()
