"""İdeal LiDAR girdisi: şimdiki tarama + önceki (n_tarama − 1) tarama, verilen pozlarla şimdiki taramaya taşınmış.

Çözünürlük deneyi (results/plan_cozunurluk.md, IDEAL_TUM ortam değişkeni). Pozlar önceden hesaplanmış bir TUM
dosyasından gelir (base_link'in pozu; zaman, x y z, qx qy qz qw):
  - scripts/ref_poz/yumusat.py'nin ref_C.tum'u: GPS-RTK + GX5 + tekerlek yumuşatıcısı (LiDAR'dan ve kameradan
    bağımsız; I16 "ideal" girdisi),
  - aynı betiğin teker.tum'u: tekerlek odometrisi (aynı kod yolunda yalnız poz kaynağı farklı; poz kalitesinin
    etkisini ayırmak için).
Her taramada:
  1. Nokta zamanı azimuttan (taramada zaman alanı yok; noktalar ateşleme sırasında): VLP-16 saat yönünde döner,
     t_i = t_damga − (1 − f_i)·T (damga_kurali=son: damga taramanın son paketinin zamanı) ya da t_damga + f_i·T (bas);
     f_i ∈ [0, 1] taramanın başından itibaren dönülen açının oranı, T = 0.1 s × süpürülen açı / 360°.
  2. deskew=true: her nokta kendi zamanındaki pozla dünyaya taşınır (1 ms'lik kutularla); false: taramanın bütün
     noktaları damga zamanındaki pozla (LU gibi).
  3. Çıktı: son n_tarama taramanın dünya noktaları, şimdiki taramanın damga zamanındaki LiDAR çerçevesine çevrilmiş.
     LU'nun biçiminde (x, y, z float32), damga ve çerçeve şimdiki taramanınki. PG düğümü LU bulutu yerine bunu alır.
TUM'un kapsamadığı zamanlardaki taramalar atlanır (sayılır). LiDAR'ın base_link'e göre konumu lidar_x/y/z (dönme yok;
citrusfarm_tf: base_link → velodyne yalnız öteleme).
"""
import array
import os
from collections import deque

# Küçük matris işlemleri: çok iş parçacıklı BLAS burada hızlandırmıyor, boşa dönüp çekirdek yiyor (kuru başlatmada düğüm
# başına 3–5 çekirdek). numpy'den önce.
for _k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_k, "1")
import numpy as np  # noqa: E402


# ---------------------------------------------------------------------------------------------------------------
# Saf numpy kısmı (ROS'suz; denetim betikleri de bunu kullanır)
# ---------------------------------------------------------------------------------------------------------------
def tum_oku(yol):
    d = np.loadtxt(yol)
    d = d[np.argsort(d[:, 0], kind="stable")]
    return d[:, 0], d[:, 1:4], d[:, 4:8]


def quat_matris(q):
    """(N, 4) xyzw → (N, 3, 3)."""
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    R = np.empty((len(q), 3, 3))
    R[:, 0, 0] = 1 - 2 * (y * y + z * z)
    R[:, 0, 1] = 2 * (x * y - z * w)
    R[:, 0, 2] = 2 * (x * z + y * w)
    R[:, 1, 0] = 2 * (x * y + z * w)
    R[:, 1, 1] = 1 - 2 * (x * x + z * z)
    R[:, 1, 2] = 2 * (y * z - x * w)
    R[:, 2, 0] = 2 * (x * z - y * w)
    R[:, 2, 1] = 2 * (y * z + x * w)
    R[:, 2, 2] = 1 - 2 * (x * x + y * y)
    return R


class PozTablosu:
    """TUM pozlarının zamanda ara değeri: konum doğrusal, dönme normalize doğrusal (nlerp; 100 Hz'de slerp'le farkı
    ihmal edilir)."""

    def __init__(self, t, p, q):
        self.t, self.p = t, p
        q = q.copy()
        # işaret sürekliliği
        for i in range(1, len(q)):
            if np.dot(q[i], q[i - 1]) < 0:
                q[i] = -q[i]
        self.q = q

    def kapsar(self, t):
        return (t >= self.t[0]) & (t <= self.t[-1])

    def poz(self, t):
        t = np.atleast_1d(np.asarray(t, dtype=np.float64))
        i = np.clip(np.searchsorted(self.t, t), 1, len(self.t) - 1)
        t0, t1 = self.t[i - 1], self.t[i]
        a = ((t - t0) / np.maximum(t1 - t0, 1e-9))[:, None]
        p = (1 - a) * self.p[i - 1] + a * self.p[i]
        q = (1 - a) * self.q[i - 1] + a * self.q[i]
        return quat_matris(q), p


def nokta_kesirleri(xyz):
    """Ateşleme sırasındaki noktalar için taramanın başından dönülen açının oranı f ∈ [0, 1] ve süpürülen açı (rad).
    Dönme yönü veriden seçilir (f'nin nokta sırasıyla ilintisi pozitif olan yön)."""
    n = len(xyz)
    phi = np.arctan2(xyz[:, 1], xyz[:, 0])
    k = max(16, n // 200)
    phi0 = np.angle(np.mean(np.exp(1j * phi[:k])))
    idx = np.arange(n, dtype=np.float64)
    en_iyi = None
    for yon in (1.0, -1.0):
        f = np.mod(yon * (phi0 - phi), 2 * np.pi) / (2 * np.pi)
        bas, son = idx < 0.1 * n, idx > 0.9 * n
        f = np.where(bas & (f > 0.9), f - 1.0, f)
        f = np.where(son & (f < 0.1), f + 1.0, f)
        r = np.corrcoef(f, idx)[0, 1] if n > 2 else 1.0
        if en_iyi is None or r > en_iyi[0]:
            en_iyi = (r, f)
    f = en_iyi[1]
    lo, hi = np.percentile(f, 0.5), np.percentile(f, 99.5)
    supurme = (hi - lo) * 2 * np.pi
    f = np.clip((f - lo) / max(hi - lo, 1e-6), 0.0, 1.0)
    return f, supurme, en_iyi[0]


def nokta_zamanlari(xyz, t_damga, kural="son", donus_suresi=0.1):
    f, sup, _ = nokta_kesirleri(xyz)
    T = donus_suresi * sup / (2 * np.pi)
    if kural == "son":
        return t_damga - (1.0 - f) * T
    return t_damga + f * T


def dunyaya(xyz, t_nok, poz, t_lidar, kutu=0.001):
    """LiDAR noktalarını (her biri kendi zamanında) dünyaya: X = R_b(t) (x + t_lidar) + p_b(t). Zamanlar kutu (s)
    genişliğinde kutulara toplanır, her kutuya kutunun ortasındaki poz."""
    tb = np.round(t_nok / kutu) * kutu
    u, inv = np.unique(tb, return_inverse=True)
    R, p = poz.poz(u)
    xb = xyz + t_lidar
    return np.einsum("nij,nj->ni", R[inv], xb) + p[inv]


def lidara(Xw, poz, t, t_lidar):
    R, p = poz.poz([t])
    return (Xw - p[0]) @ R[0] - t_lidar


def lidar_xyz_ring(msg):
    f = {x.name: x.offset for x in msg.fields}
    dt = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3,
                   "offsets": [f["x"], f["y"], f["z"]], "itemsize": msg.point_step})
    a = np.frombuffer(msg.data, dtype=dt, count=msg.width * msg.height)
    p = np.stack([a["x"], a["y"], a["z"]], axis=1).astype(np.float64)
    return p[np.isfinite(p).all(axis=1)]


# ---------------------------------------------------------------------------------------------------------------
# ROS düğümü
# ---------------------------------------------------------------------------------------------------------------
def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2, PointField

    class IdealLidar(Node):
        def __init__(self):
            super().__init__("ideal_lidar")
            self.declare_parameter("giris", "/velodyne_points")
            self.declare_parameter("cikis", "/islam/ideal/cumulative_origin_point_cloud")
            self.declare_parameter("tum", "")
            self.declare_parameter("n_tarama", 5)
            self.declare_parameter("deskew", True)
            self.declare_parameter("damga_kurali", "son")
            self.declare_parameter("donus_suresi", 0.1)
            self.declare_parameter("lidar_x", 0.04)
            self.declare_parameter("lidar_y", 0.0)
            self.declare_parameter("lidar_z", 0.3787)
            g = lambda k: self.get_parameter(k).value  # noqa: E731
            yol = str(g("tum"))
            if not yol or not os.path.exists(yol):
                raise SystemExit(f"[ideal_lidar] TUM dosyası yok: '{yol}'")
            self.poz = PozTablosu(*tum_oku(yol))
            self.n = int(g("n_tarama"))
            self.deskew = bool(g("deskew"))
            self.kural = str(g("damga_kurali"))
            self.T = float(g("donus_suresi"))
            self.tl = np.array([g("lidar_x"), g("lidar_y"), g("lidar_z")], dtype=np.float64)
            self.gecmis = deque(maxlen=self.n)
            self.atlanan = 0
            self.sayac = 0
            qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
            self.pub = self.create_publisher(PointCloud2, str(g("cikis")), qos)
            self.create_subscription(PointCloud2, str(g("giris")), self.cb, qos)
            self.alanlar = [PointField(name=a, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                            for i, a in enumerate("xyz")]
            self.get_logger().info(
                f"[ideal_lidar] giris={g('giris')} cikis={g('cikis')} tum={yol} ({len(self.poz.t)} poz, "
                f"{self.poz.t[0]:.2f}–{self.poz.t[-1]:.2f}) n_tarama={self.n} deskew={self.deskew} "
                f"damga_kurali={self.kural} lidar=({self.tl[0]}, {self.tl[1]}, {self.tl[2]})")

        def cb(self, msg):
            ts = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
            xyz = lidar_xyz_ring(msg)
            if len(xyz) < 100:
                return
            if self.deskew:
                tn = nokta_zamanlari(xyz, ts, self.kural, self.T)
            else:
                tn = np.full(len(xyz), ts)
            if not (self.poz.kapsar(tn.min()) and self.poz.kapsar(tn.max())):
                self.atlanan += 1
                if self.atlanan in (1, 10, 100) or self.atlanan % 1000 == 0:
                    self.get_logger().warn(f"[ideal_lidar] poz yok, tarama atlandı (toplam {self.atlanan})")
                return
            self.gecmis.append(dunyaya(xyz, tn, self.poz, self.tl))
            Xw = np.concatenate(list(self.gecmis), axis=0)
            x = lidara(Xw, self.poz, ts, self.tl).astype(np.float32)
            out = PointCloud2()
            out.header = msg.header
            out.height = 1
            out.width = len(x)
            out.fields = self.alanlar
            out.is_bigendian = False
            out.point_step = 12
            out.row_step = 12 * len(x)
            out.data = array.array("B", x.tobytes())  # bytes atamak rclpy denetiminde bayt başına döner (1.6 MB: 80 ms)
            out.is_dense = True
            self.pub.publish(out)
            self.sayac += 1
            if self.sayac in (1, 100) or self.sayac % 2000 == 0:
                self.get_logger().info(f"[ideal_lidar] {self.sayac} bulut, son {len(x)} nokta, atlanan {self.atlanan}")

    rclpy.init()
    n = IdealLidar()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
