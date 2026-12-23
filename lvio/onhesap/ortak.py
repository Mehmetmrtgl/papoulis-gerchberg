"""LVIO ön hesabının ortak parçaları (pg_claude container'ında, sistem python3 + rclpy; ROS1 bag yazımı /opt/arac'taki rosbags 0.11.2).
Bag zaman damgası her mesajın ROS2 kaydındaki alış zamanı; başlık damgası mesajın kendi damgası (taramada aşağıya bakın)."""
import sys

import numpy as np

sys.path.append("/opt/arac/lib/python3.10/site-packages")          # rosbags (saf python); numpy sistemdeki kalır
from rosbags.rosbag1 import Writer  # noqa: E402
from rosbags.typesys import Stores, get_typestore  # noqa: E402

TS = get_typestore(Stores.ROS1_NOETIC)
T = TS.types
DIZI = {"04": "/citrus/04_13D_Jackal", "01": "/citrus/01_13B_Jackal"}
EKF = {"04": "/ref/microstrain/ekf/04.tum", "01": "/ref/microstrain/ekf/01.tum"}
ZED_MAX = 20.0                                   # citrusfarm.yaml zed_max (PG'nin ZED ön işlemesiyle aynı sınır)

# PointCloud2 alan tipleri
F32, U16 = 7, 4


def zaman(s):
    s = float(s)
    sec = int(np.floor(s))
    return T["builtin_interfaces/msg/Time"](sec=sec, nanosec=int(round((s - sec) * 1e9)) % 1000000000)


def baslik(s, cerceve, seq=0):
    return T["std_msgs/msg/Header"](seq=seq, stamp=zaman(s), frame_id=cerceve)


def bulut_msg(s, cerceve, xyz, inten, ring, tnok, seq=0):
    """x y z intensity (float32), ring (uint16), time (float32, başlık damgasına göre s). LVI-SAM PointXYZIRT ve
    FAST-LIVO2 velodyne_ros::Point alan adlarıyla."""
    n = len(xyz)
    dt = np.dtype({"names": ["x", "y", "z", "intensity", "ring", "time"],
                   "formats": ["<f4", "<f4", "<f4", "<f4", "<u2", "<f4"], "offsets": [0, 4, 8, 12, 16, 18], "itemsize": 22})
    a = np.empty(n, dt)
    a["x"], a["y"], a["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    a["intensity"], a["ring"], a["time"] = inten, ring, tnok
    PF = T["sensor_msgs/msg/PointField"]
    alan = [PF(name="x", offset=0, datatype=F32, count=1), PF(name="y", offset=4, datatype=F32, count=1),
            PF(name="z", offset=8, datatype=F32, count=1), PF(name="intensity", offset=12, datatype=F32, count=1),
            PF(name="ring", offset=16, datatype=U16, count=1), PF(name="time", offset=18, datatype=F32, count=1)]
    return T["sensor_msgs/msg/PointCloud2"](header=baslik(s, cerceve, seq), height=1, width=n, fields=alan, is_bigendian=False,
                                            point_step=22, row_step=22 * n, data=np.frombuffer(a.tobytes(), np.uint8),
                                            is_dense=True)


def goruntu_msg(s, cerceve, im, kod, seq=0):
    im = np.ascontiguousarray(im)
    adim = im.shape[1] * im.itemsize * (im.shape[2] if im.ndim == 3 else 1)
    return T["sensor_msgs/msg/Image"](header=baslik(s, cerceve, seq), height=im.shape[0], width=im.shape[1], encoding=kod,
                                      is_bigendian=0, step=adim, data=np.frombuffer(im.tobytes(), np.uint8))


def derinlik_mm(d):
    """metre (float, NaN/0 geçersiz) -> 16UC1 mm, 0 geçersiz; ZED_MAX'tan uzak geçersiz."""
    d = np.asarray(d, np.float32)
    ok = np.isfinite(d) & (d > 0) & (d <= ZED_MAX)
    return np.where(ok, np.round(d * 1000.0), 0).astype(np.uint16)


class Bag1:
    def __init__(self, yol):
        import os
        self.w = Writer(yol)
        if os.environ.get("LVIO_LZ4", "0") == "1":   # rosbags LZ4 blokları ROS1 rosbag ile açılmıyor (ROSLZ4_DATA_ERROR): varsayılan sıkıştırmasız
            self.w.set_compression(Writer.CompressionFormat.LZ4)
        self.w.open()
        self.c = {}

    def yaz(self, konu, msg, t_ns):
        if konu not in self.c:
            self.c[konu] = self.w.add_connection(konu, msg.__msgtype__, typestore=TS)
        self.w.write(self.c[konu], int(t_ns), TS.serialize_ros1(msg, msg.__msgtype__))

    def kapat(self):
        self.w.close()
