"""LiDAR halka süzgeci: ham taramadan yalnız seçilen halkaları (VLP-16 `ring` alanı) bırakır.

Çözünürlük deneyi (results/plan_cozunurluk.md, LIDAR_HALKA ortam değişkeni) için: 16 halkalı taramadan 8 ve 4 halkalı
taramalar üretilir. Mesajın bütün alanları, damgası ve çerçevesi aynen korunur; yalnız seçilmeyen halkaların noktaları
çıkarılır.

Parametreler:
  giris   : ham tarama konusu (/velodyne_points)
  kumeler : boşlukla ayrılmış küme adları; her biri `<giris>_<ad>` konusuna yayınlanır. Tanımlı kümeler:
              r8 : 0, 2, 4, ..., 14 (her ikinci halka; yükseliş −15°…+13°, 4° aralık)
              r8t: 1, 3, ..., 15   (tekler; denetim için)
              r4 : 0, 4, 8, 12    (her dördüncü halka; −15°, −7°, +1°, +9°)
VLP-16'da ring r'nin yükselişi −15° + 2°·r (ring yükseliş sırasında).
"""
import array
import os

for _k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_k, "1")
import numpy as np  # noqa: E402
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2

KUMELER = {
    "r8": tuple(range(0, 16, 2)),
    "r8t": tuple(range(1, 16, 2)),
    "r4": (0, 4, 8, 12),
}


def halka_maskesi(msg, halkalar):
    """Mesajdaki her noktanın halkası seçilenlerden mi (bool dizi)."""
    f = {x.name: x for x in msg.fields}
    alan = f["ring"]
    # PointField: INT8=1 UINT8=2 INT16=3 UINT16=4 INT32=5 UINT32=6
    tur = {1: "<i1", 2: "<u1", 3: "<i2", 4: "<u2", 5: "<i4", 6: "<u4"}[alan.datatype]
    n = msg.width * msg.height
    dt = np.dtype({"names": ["ring"], "formats": [tur], "offsets": [alan.offset], "itemsize": msg.point_step})
    r = np.frombuffer(msg.data, dtype=dt, count=n)["ring"]
    return np.isin(r, np.array(halkalar))


def suz(msg, halkalar):
    m = halka_maskesi(msg, halkalar)
    ham = np.frombuffer(msg.data, dtype=np.uint8, count=msg.width * msg.height * msg.point_step)
    ham = ham.reshape(-1, msg.point_step)[m]
    out = PointCloud2()
    out.header = msg.header
    out.height = 1
    out.width = int(m.sum())
    out.fields = msg.fields
    out.is_bigendian = msg.is_bigendian
    out.point_step = msg.point_step
    out.row_step = msg.point_step * out.width
    out.data = array.array("B", ham.tobytes())  # bytes atamak rclpy denetiminde bayt başına döner (1.6 MB: 80 ms)
    out.is_dense = msg.is_dense
    return out


class LidarHalka(Node):
    def __init__(self):
        super().__init__("lidar_halka")
        self.declare_parameter("giris", "/velodyne_points")
        self.declare_parameter("kumeler", "r8 r4")
        giris = self.get_parameter("giris").value
        adlar = str(self.get_parameter("kumeler").value).split()
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
        self.cikislar = []
        for ad in adlar:
            if ad not in KUMELER:
                raise SystemExit(f"bilinmeyen halka kümesi: {ad} (tanımlı: {sorted(KUMELER)})")
            self.cikislar.append((KUMELER[ad], self.create_publisher(PointCloud2, f"{giris}_{ad}", qos)))
            self.get_logger().info(f"[lidar_halka] {giris}_{ad}: halkalar {KUMELER[ad]}")
        self.create_subscription(PointCloud2, giris, self.cb, qos)

    def cb(self, msg):
        for halkalar, pub in self.cikislar:
            pub.publish(suz(msg, halkalar))


def main():
    rclpy.init()
    n = LidarHalka()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
