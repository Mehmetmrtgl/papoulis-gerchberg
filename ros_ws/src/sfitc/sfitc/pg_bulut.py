"""PG derinlik görüntüsü + kameranın görmediği LiDAR noktaları -> tek nokta bulutu.

pg_derinlik ICP odometri kolunun girdisi (citrusfarm.yaml, ICP_ODOM=true). PG'nin çıktısı kameranın
görüntüsüdür; kameranın görmediği yönlerdeki (yan, arka) LiDAR noktaları onda yoktur. Bu düğüm:
  - PG derinlik görüntüsünü her `decimation` pikselden birini alarak 3B noktaya çevirir (kamera optik çerçevesi),
  - aynı zamana en yakın ham LiDAR taramasından, kamera görüntüsüne düşmeyen noktaları ekler.
Böylece lidar kolundan tek farkı kameranın gördüğü bölgedir: orada LiDAR yerine PG derinliği kullanılır.
Tarama ile görüntü arasında en çok sync_slop (0.1 s) fark olabilir; LiDAR noktaları bu fark kadar
hareketi düzeltilmeden görüntünün zamanına konur.

[pg-deney] on_kaynak parametresi kameranın gördüğü bölgeye ne konacağını seçer (yan ve arka hep ham LiDAR):
  goruntu       : derinlik görüntüsü, her decimation pikselden biri (varsayılan; pg_derinlik kolu)
  lidar_pikseli : derinlik görüntüsü yalnız en yeni ham taramanın noktalarının düştüğü piksellerde
                  (LiDAR kadar seyrek; değer görüntüden)
  lidar         : ham LiDAR noktalarının kendisi (denetim: bulut ham taramanın aynısı, yalnız damgası ve
                  eşleşmesi görüntüden)
depth_topic ZED'in ham derinliğine bağlanırsa öndeki derinlik PG'siz stereo olur.

[pg-eslesme] eslesme parametresi bulutun hangi zamana ve çerçeveye konacağını seçer:
  goruntu : yukarıdaki davranış (varsayılan). Görüntü ile tarama sync_slop içinde eşlenir; bulut görüntünün
            damgası ve kamera çerçevesiyle yayınlanır; bir tarama birden çok görüntüyle eşlenebilir ya da
            hiç kullanılmayabilir; kameranın gördüğü bölgedeki LiDAR noktaları atılır.
  tarama  : her ham tarama bir kez kullanılır. Bulut ham tarama mesajının kendisidir (damgası, LiDAR çerçevesi,
            bütün noktaları ve alanları aynen); eklenen noktalar sonuna konur. on_kaynak=goruntu iken kameranın gördüğü bölgede
            taramanın hiçbir noktasının düşmediği decimation hücrelerine, taramaya zamanca en yakın PG
            karesinin derinliği eklenir (LiDAR çerçevesine çevrilerek). En yakın kare sync_slop'tan uzaksa
            ya da kamera bilgisi / TF henüz yoksa ham tarama olduğu gibi yayınlanır (sayılır).
            Eklenen noktaların x, y, z dışındaki alanları (intensity, ring) 0'dır.
            on_kaynak=lidar iken hiçbir şey eklenmez: ham tarama mesajı olduğu gibi yayınlanır (denetim).
"""
from collections import deque

import message_filters
import numpy as np
import rclpy
import tf2_ros
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField


def quat_to_rot(x, y, z, w):
    """Kuaterniyondan (x, y, z, w) 3x3 dönme matrisi (pg.py'dekiyle aynı)."""
    x, y, z, w = np.array([x, y, z, w], dtype=np.float64) / np.linalg.norm([x, y, z, w])
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def lidar_xyz(msg: PointCloud2) -> np.ndarray:
    """PointCloud2'den sonlu (x, y, z) noktaları, float64."""
    f = {x.name: x.offset for x in msg.fields}
    dt = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3,
                   "offsets": [f["x"], f["y"], f["z"]], "itemsize": msg.point_step})
    a = np.frombuffer(msg.data, dtype=dt, count=msg.width * msg.height)
    p = np.stack([a["x"], a["y"], a["z"]], axis=1).astype(np.float64)
    return p[np.isfinite(p).all(axis=1)]


ON_KAYNAKLAR = ("goruntu", "lidar_pikseli", "lidar")


def birlestir(depth, K, lidar_pts, R_cl, t_cl, decimation=4, on_kaynak="goruntu"):
    """depth: HxW (m, NaN/0 = yok); K: (fx, fy, cx, cy); lidar_pts: Nx3 LiDAR çerçevesinde;
    R_cl, t_cl: LiDAR -> kamera optik çerçevesi; on_kaynak: ON_KAYNAKLAR'dan biri (modülün açıklamasında).
    Dönüş: (Mx3 nokta kamera çerçevesinde, öndeki nokta sayısı, eklenen LiDAR nokta sayısı)."""
    fx, fy, cx, cy = K
    H, W = depth.shape
    pc = lidar_pts @ R_cl.T + t_cl
    with np.errstate(divide="ignore", invalid="ignore"):
        uu = fx * pc[:, 0] / pc[:, 2] + cx
        vv = fy * pc[:, 1] / pc[:, 2] + cy
    gorunur = (pc[:, 2] > 0) & (uu >= 0) & (uu < W) & (vv >= 0) & (vv < H)
    disari = pc[~gorunur]
    if on_kaynak == "lidar":
        on = pc[gorunur]
    else:
        if on_kaynak == "lidar_pikseli":
            px = np.unique(np.stack([np.clip(np.round(vv[gorunur]), 0, H - 1),
                                     np.clip(np.round(uu[gorunur]), 0, W - 1)], axis=1).astype(np.int64), axis=0)
            v, u = px[:, 0], px[:, 1]
            d = depth[v, u]
        else:
            v, u = np.mgrid[0:H:decimation, 0:W:decimation]
            d = depth[::decimation, ::decimation]
        m = np.isfinite(d) & (d > 0)
        z = d[m].astype(np.float64)
        on = np.stack([(u[m] - cx) * z / fx, (v[m] - cy) * z / fy, z], axis=1)
    return np.vstack([on, disari]), len(on), len(disari)


def doldur(depth, K, lidar_pts, R_cl, t_cl, decimation=4):
    """[pg-eslesme] lidar_pts: Nx3 LiDAR çerçevesinde (aynen korunur); depth, K, R_cl, t_cl birlestir'deki gibi.
    Kameranın gördüğü bölgede taramanın hiçbir noktasının düşmediği decimation x decimation hücrelerine
    hücrenin sol üst pikselindeki derinlik eklenir. Dönüş: (Mx3 nokta LiDAR çerçevesinde, eklenen nokta sayısı);
    ilk N satır lidar_pts'nin kendisidir."""
    fx, fy, cx, cy = K
    H, W = depth.shape
    pc = lidar_pts @ R_cl.T + t_cl
    with np.errstate(divide="ignore", invalid="ignore"):
        uu = fx * pc[:, 0] / pc[:, 2] + cx
        vv = fy * pc[:, 1] / pc[:, 2] + cy
    gorunur = (pc[:, 2] > 0) & (uu >= 0) & (uu < W) & (vv >= 0) & (vv < H)
    v, u = np.mgrid[0:H:decimation, 0:W:decimation]
    d = depth[::decimation, ::decimation]
    dolu = np.zeros(d.shape, dtype=bool)
    dolu[(vv[gorunur] // decimation).astype(np.int64), (uu[gorunur] // decimation).astype(np.int64)] = True
    m = np.isfinite(d) & (d > 0) & ~dolu
    z = d[m].astype(np.float64)
    ek_c = np.stack([(u[m] - cx) * z / fx, (v[m] - cy) * z / fy, z], axis=1)
    ek_l = (ek_c - t_cl) @ R_cl          # satır vektörleri için R_cl^T (p - t_cl)
    return np.vstack([lidar_pts, ek_l]), len(ek_l)


def bulut_ekle(scan: PointCloud2, ek: np.ndarray) -> PointCloud2:
    """[pg-eslesme] Ham tarama mesajı aynen (bütün alanlarıyla) + sonuna ek noktalar (Mx3, aynı çerçevede).
    Ek noktaların x, y, z dışındaki alanları 0. Ek yoksa mesajın kendisi döner."""
    if len(ek) == 0:
        return scan
    f = {x.name: x.offset for x in scan.fields}
    ek_b = np.zeros((len(ek), scan.point_step), dtype=np.uint8)
    for i, k in enumerate("xyz"):
        ek_b[:, f[k]:f[k] + 4] = np.ascontiguousarray(ek[:, i], dtype="<f4").view(np.uint8).reshape(-1, 4)
    msg = PointCloud2()
    msg.header, msg.fields, msg.is_bigendian = scan.header, scan.fields, scan.is_bigendian
    msg.point_step, msg.is_dense = scan.point_step, scan.is_dense
    msg.height, msg.width = 1, scan.width * scan.height + len(ek)
    msg.row_step = msg.point_step * msg.width
    msg.data = bytes(scan.data) + ek_b.tobytes()
    return msg


def stamp_sn(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


ESLESMELER = ("goruntu", "tarama")


def xyz_bulut(header, pts) -> PointCloud2:
    msg = PointCloud2()
    msg.header = header
    msg.height, msg.width = 1, len(pts)
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate("xyz")]
    msg.is_bigendian, msg.point_step, msg.row_step, msg.is_dense = False, 12, 12 * len(pts), True
    msg.data = np.ascontiguousarray(pts, dtype=np.float32).tobytes()
    return msg


class PgBulut(Node):
    def __init__(self):
        super().__init__("pg_bulut")
        self.decimation = int(self.declare_parameter("decimation", 4).value)
        depth_topic = self.declare_parameter("depth_topic", "/islam/pg_depth").value
        info_topic = self.declare_parameter("camera_info_topic", "/zed2i/zed_node/depth/camera_info").value
        lidar_topic = self.declare_parameter("lidar_topic", "/velodyne_points").value
        slop = float(self.declare_parameter("sync_slop", 0.1).value)
        self.on_kaynak = str(self.declare_parameter("on_kaynak", "goruntu").value)
        if self.on_kaynak not in ON_KAYNAKLAR:
            raise ValueError(f"on_kaynak {self.on_kaynak!r} olamaz; seçenekler: {ON_KAYNAKLAR}")
        self.eslesme = str(self.declare_parameter("eslesme", "goruntu").value)
        if self.eslesme not in ESLESMELER:
            raise ValueError(f"eslesme {self.eslesme!r} olamaz; seçenekler: {ESLESMELER}")
        if self.eslesme == "tarama" and self.on_kaynak == "lidar_pikseli":
            raise ValueError("eslesme=tarama ile on_kaynak yalnız goruntu ya da lidar olabilir")
        self.bridge = CvBridge()
        self.K = None
        self.T = {}
        self.sayac = [0, 0, 0]
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(CameraInfo, info_topic, self.info_cb, 10)
        self.pub = self.create_publisher(PointCloud2, "cloud", 10)
        if self.eslesme == "tarama":
            self.slop = slop
            # En yakın kare belli olana (taramadan sonraki ilk kare gelene) kadar tarama bekletilir; kare
            # hiç gelmezse, tarama zamanından bu kadar (s) yeni bir tarama gelince ham yayınlanır.
            self.bekleme = float(self.declare_parameter("tarama_bekleme", 1.0).value)
            self.kareler = deque(maxlen=60)
            self.taramalar = deque()
            self.es = [0, 0, 0, 0.0]   # tarama, eklenen PG noktası, ham yayınlanan tarama, toplam |dt|
            self.create_subscription(Image, depth_topic, self.kare_cb, 10)
            self.create_subscription(PointCloud2, lidar_topic, self.tarama_cb, 10)
            self.get_logger().info(f"pg_bulut [eslesme=tarama]: her {lidar_topic} taraması kendi damgası ve "
                                   f"çerçevesiyle, bütün noktalarıyla + boş hücrelere en yakın {depth_topic} "
                                   f"karesi (on_kaynak={self.on_kaynak}, decimation {self.decimation}, "
                                   f"en çok {slop} s) -> cloud")
            return
        subs = [message_filters.Subscriber(self, Image, depth_topic),
                message_filters.Subscriber(self, PointCloud2, lidar_topic)]
        self.ats = message_filters.ApproximateTimeSynchronizer(subs, 30, slop)
        self.ats.registerCallback(self.cb)
        self.get_logger().info(f"pg_bulut: ön bölge on_kaynak={self.on_kaynak} ({depth_topic}, decimation "
                               f"{self.decimation}) + {lidar_topic}'tan kameranın görmediği noktalar -> cloud")

    def info_cb(self, msg):
        if self.K is None:
            self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def donusum(self, lidar_frame, cam_frame):
        key = (lidar_frame, cam_frame)
        if key not in self.T:
            try:
                tf = self.tf_buffer.lookup_transform(cam_frame, lidar_frame, Time())
            except tf2_ros.TransformException as e:
                self.get_logger().warning(f"TF yok ({lidar_frame} -> {cam_frame}): {e}", throttle_duration_sec=5.0)
                return None
            q, tr = tf.transform.rotation, tf.transform.translation
            self.T[key] = (quat_to_rot(q.x, q.y, q.z, q.w), np.array([tr.x, tr.y, tr.z]))
        return self.T[key]

    def cb(self, img, scan):
        if self.K is None:
            return
        T = self.donusum(scan.header.frame_id, img.header.frame_id)
        if T is None:
            return
        depth = self.bridge.imgmsg_to_cv2(img, desired_encoding="32FC1")
        pts, n_pg, n_lidar = birlestir(depth, self.K, lidar_xyz(scan), T[0], T[1], self.decimation, self.on_kaynak)
        self.pub.publish(xyz_bulut(img.header, pts))
        s = self.sayac
        s[0] += 1; s[1] += n_pg; s[2] += n_lidar
        if s[0] % 100 == 0:
            self.get_logger().info(f"pg_bulut: {s[0]} kare, kare başına ort. {s[1] / s[0]:.0f} PG noktası + "
                                   f"{s[2] / s[0]:.0f} kameranın görmediği LiDAR noktası")

    # ---- [pg-eslesme] eslesme=tarama ----
    def kare_cb(self, img):
        self.kareler.append((stamp_sn(img.header.stamp), img))
        self.isle()

    def tarama_cb(self, scan):
        self.taramalar.append((stamp_sn(scan.header.stamp), scan))
        self.isle()

    def isle(self):
        while self.taramalar:
            ts, scan = self.taramalar[0]
            kare_geldi = bool(self.kareler) and self.kareler[-1][0] >= ts
            if not kare_geldi and self.taramalar[-1][0] - ts <= self.bekleme:
                return
            self.taramalar.popleft()
            self.tarama_yayinla(ts, scan)

    def tarama_yayinla(self, ts, scan):
        ek, dt = np.empty((0, 3)), None
        if self.on_kaynak == "goruntu" and self.kareler and self.K is not None:
            tk, img = min(self.kareler, key=lambda k: abs(k[0] - ts))
            dt = abs(tk - ts)
            T = self.donusum(scan.header.frame_id, img.header.frame_id) if dt <= self.slop else None
            if T is not None:
                depth = self.bridge.imgmsg_to_cv2(img, desired_encoding="32FC1")
                pts = lidar_xyz(scan)
                ek = doldur(depth, self.K, pts, T[0], T[1], self.decimation)[0][len(pts):]
            else:
                dt = None
        self.pub.publish(bulut_ekle(scan, ek))
        e = self.es
        e[0] += 1; e[1] += len(ek)
        if dt is None:
            e[2] += self.on_kaynak == "goruntu"
        else:
            e[3] += dt
        if e[0] % 100 == 0:
            n_es = e[0] - e[2]
            self.get_logger().info(f"pg_bulut: {e[0]} tarama, eşlenen taramada ort. {e[1] / max(n_es, 1):.0f} PG "
                                   f"noktası eklendi, ort. |dt| {1000 * e[3] / max(n_es, 1):.1f} ms; "
                                   f"{e[2]} tarama PG karesiz (ham) yayınlandı")


def main():
    rclpy.init()
    node = PgBulut()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
