#!/usr/bin/env python3
"""PG çevrimdışı harness'i: düğümle aynı kod, ROS zamanlaması yok. Container'da çalışır.

- PG: sfitc/pg.py'nin fonksiyonları doğrudan çağrılır (cart_pts_to_depth_image, lidar_crop, zed_preproc, fuse_depth;
  fuse_depth'in içindeki pg() çağrısının sonucu da yakalanır: silmeden önceki bant). pg.py'ye dokunulmaz.
  HARNESS_GPU=1: cupy ile (düğümün kendi aritmetiği); yoksa cupy yerine numpy, cupyx.scipy.ndimage yerine scipy.ndimage
  (CPU; GPU'ya hiç dokunmaz). Denetim (pg_harness_dogrula.py, 9 Aralık canlı kaydı): LU kopyası canlı LU'yla 1e-4 m
  içinde aynı; PG CPU'da medyan fark ~1e-5 m, piksellerin %1–3'ünde > 1 cm (float32 farkı birkaç LiDAR noktasını komşu
  piksele düşürüyor).
- LU (sfitc_cpp/src/lu.cpp) aynen: tarama zamanca en yakın tekerlek odometrisiyle dünyaya taşınır, son H tarama en yeni
  taramanın çerçevesine getirilir (z = R_n^T (R_i x + p_i - p_n)); tarama başına en çok P nokta.
- LiDAR -> kamera: citrusfarm_tf.launch.py'deki zincir (velodyne -> flir_blackfly -> zed2i_base_link -> optik).
- ORB ve nokta derinliği RTAB-Map 0.23.14 gibi (Features2d.cpp, util2d::getDepth).
Depo kökü bu dosyanın iki üst dizini (PG_KOK ile değiştirilebilir); bag: BAG (container içi yol; PG_BAG ortam değişkeniyle
başka bir dizi, ör. /citrus/04_13D_Jackal; verilmezse /citrus/01_13B_Jackal).
"""
import ast
import os
import sys
import types

os.nice(19)
import numpy as np  # noqa: E402

GPU = os.environ.get("HARNESS_GPU") == "1"
if not GPU:
    import scipy.ndimage as ndi  # CPU yolu scipy ister (container'da yoksa: pip install --target <dizin> scipy, PYTHONPATH'e)
    os.environ["CUDA_VISIBLE_DEVICES"] = ""
    sys.modules["cupy"] = np
    _cx, _cxs = types.ModuleType("cupyx"), types.ModuleType("cupyx.scipy")
    _cxs.ndimage = ndi
    _cx.scipy = _cxs
    sys.modules.update({"cupyx": _cx, "cupyx.scipy": _cxs, "cupyx.scipy.ndimage": ndi})
KOK = os.environ.get("PG_KOK") or os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # depo kökü
sys.path.insert(0, os.path.join(KOK, "ros_ws/src/sfitc"))
import sfitc.pg as pgm  # noqa: E402
import cv2  # noqa: E402
import rosbag2_py  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402

xp = pgm.cp
assert GPU or xp is np, "pg.py numpy ile çalışmıyor"
cv2.setNumThreads(1)


def np_(a):
    """cupy ya da numpy dizisini numpy'ye çevirir."""
    return a.get() if hasattr(a, "get") else a


BAG = os.environ.get("PG_BAG") or "/citrus/01_13B_Jackal"
T_VLP, T_ODOM = "/velodyne_points", "/jackal_velocity_controller/odom"
T_DEP, T_RGB, T_CI = "/zed2i/zed_node/depth/depth_registered", "/zed2i/zed_node/left/image_rect_color", "/zed2i/zed_node/depth/camera_info"
ZED_MAX, DIFF_MAX, NCUT, ITER, BUTTER = 20.0, 50.0, 0.16, 10, 3   # citrusfarm.yaml: zed_max, PG_DIFF_MAX, PG_NCUTOFF, PG_ITER
KIRP_720P, KIRP_TEZ = (167, 213, 47, 7), (250, 320, 70, 10)


def _tf_zinciri():
    agac = ast.parse(open(os.path.join(KOK, "ros_ws/src/sensor_system/launch/citrusfarm_tf.launch.py")).read())
    for d in agac.body:
        if isinstance(d, ast.Assign) and getattr(d.targets[0], "id", "") == "TRANSFORMS":
            return {(a[0], a[1]): a[2:] for a in ast.literal_eval(d.value)}
    raise RuntimeError("TRANSFORMS bulunamadı")


def _T(x, y, z, qx, qy, qz, qw):
    T = np.eye(4)
    T[:3, :3] = pgm.quat_to_rot(qx, qy, qz, qw)
    T[:3, 3] = (x, y, z)
    return T


_Z = _tf_zinciri()
T_BASE_VLP = _T(*_Z[("base_link", "velodyne")])
T_VLP_OPT = _T(*_Z[("velodyne", "flir_blackfly")]) @ _T(*_Z[("flir_blackfly", "zed2i_base_link")]) @ \
    _T(*_Z[("zed2i_base_link", "zed2i_left_camera_optical_frame")])
_T_OV = np.linalg.inv(T_VLP_OPT)
T_CAM_LIDAR = (_T_OV[:3, :3].astype(np.float32), _T_OV[:3, 3].astype(np.float32))   # p_kamera = R p_lidar + t


class Log:
    def warning(self, *a, **k):
        print("[pg uyarı]", *a, flush=True)

    info = debug = warning


def damga(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def okuyucu(uri=BAG, konular=(T_VLP, T_ODOM, T_DEP, T_RGB, T_CI)):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=list(konular)))
    return r


def bag_zamani(r):
    m = r.get_metadata()
    t0 = m.starting_time.timestamp() if hasattr(m.starting_time, "timestamp") else m.starting_time.nanoseconds / 1e9
    s = m.duration.total_seconds() if hasattr(m.duration, "total_seconds") else m.duration.nanoseconds / 1e9
    return t0, s


def bulut(msg, P=None, halka=False):
    """lu.cpp gibi: ilk P nokta, sonlu olanlar (float32 x, y, z); halka=True ise halka numaraları da."""
    off = {f.name: f.offset for f in msg.fields}
    ad, bc, of = ["x", "y", "z"], ["<f4"] * 3, [off["x"], off["y"], off["z"]]
    if halka:
        ad, bc, of = ad + ["ring"], bc + ["<u2"], of + [off["ring"]]
    a = np.frombuffer(msg.data, dtype=np.dtype({"names": ad, "formats": bc, "offsets": of, "itemsize": msg.point_step}),
                      count=msg.width * msg.height)
    if P is not None:
        a = a[:P]
    p = np.stack([a["x"], a["y"], a["z"]], axis=1)
    ok = np.isfinite(p).all(axis=1)
    return (p[ok], a["ring"][ok].astype(np.int8)) if halka else p[ok]


def poz(o):
    q, t = o.pose.pose.orientation, o.pose.pose.position
    return pgm.quat_to_rot(q.x, q.y, q.z, q.w).astype(np.float32), np.array([t.x, t.y, t.z], dtype=np.float32)


def derinlik(m):
    assert m.encoding == "32FC1" and not m.is_bigendian
    return np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[:, :m.width].copy()


def gri(m):
    k = {"bgra8": 4, "bgr8": 3, "rgba8": 4, "rgb8": 3}[m.encoding]
    im = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * k].reshape(m.height, m.width, k)
    return cv2.cvtColor(im, {"bgra8": cv2.COLOR_BGRA2GRAY, "bgr8": cv2.COLOR_BGR2GRAY, "rgba8": cv2.COLOR_RGBA2GRAY,
                             "rgb8": cv2.COLOR_RGB2GRAY}[m.encoding])


def get_depth(D, x, y):
    """util2d::getDepth (smoothing=true, depthErrorRatio=0.02, estWithNeighborsIfNull=false); geçersizse 0."""
    H, W = D.shape
    u = (x + 0.5).astype(int)
    v = (y + 0.5).astype(int)
    u = np.where((u == W) & (x < W), W - 1, u)
    v = np.where((v == H) & (y < H), H - 1, v)
    ic = (u >= 0) & (u < W) & (v >= 0) & (v < H)
    u, v = np.clip(u, 0, W - 1), np.clip(v, 0, H - 1)
    d = D[v, u].astype(np.float64)
    ok = ic & np.isfinite(d) & (d != 0)
    sw, sd = np.full(d.shape, 4.0), 4.0 * np.where(ok, d, 0)
    for du in (-1, 0, 1):
        for dv in (-1, 0, 1):
            if du == 0 and dv == 0:
                continue
            uu, vv = u + du, v + dv
            var = (uu >= 0) & (uu < W) & (vv >= 0) & (vv < H)
            n = D[np.clip(vv, 0, H - 1), np.clip(uu, 0, W - 1)].astype(np.float64)
            al = ok & var & np.isfinite(n) & (n != 0) & (np.abs(n - d) < 0.02 * d)
            w = 2.0 if (du == 0 or dv == 0) else 1.0
            sw += np.where(al, w, 0)
            sd += np.where(al, w * n, 0)
    return np.where(ok, sd / sw, 0.0), u, v


# citrusfarm_odom.yaml: Vis/FeatureType 2 (ORB), Vis/MaxFeatures 2000; ORB/* ve FAST/Threshold varsayılan (0.23.14)
ORB = cv2.ORB_create(2000, 2.0, 3, 19, 0, 2, cv2.ORB_HARRIS_SCORE, 31, 20)


def orb(g, D):
    """RTAB-Map Feature2D::generateKeypoints + ORB: maske = derinlik > 0 ve sonlu (Vis/DepthAsMask)."""
    maske = (np.isfinite(D) & (D > 0)).astype(np.uint8) * 255
    k = ORB.detect(g, maske)
    if len(k) > 2000:
        k = sorted(k, key=lambda q: -q.response)[:2000]
    return (np.array([q.pt[0] for q in k], np.float64), np.array([q.pt[1] for q in k], np.float64),
            np.array([q.octave for q in k], np.int16))


class LU:
    """lu.cpp'nin kopyası (lidar_offset kapalı). ekle(): tarama + o anın odometrisi; bulut(H): son H taramanın en yeni
    taramanın çerçevesindeki birleşimi (eskiden yeniye), istenirse her noktanın halka numarası ve kaçıncı tarama olduğu."""

    def __init__(self, H=10, P=None):
        self.H, self.P, self.halka = H, P, []

    def ekle(self, st, pts, ring, R, t):
        if self.P is None:
            self.P = len(pts)
        pts, ring = pts[:self.P], ring[:self.P]
        self.halka.append((st, pts @ R.T + t, ring, R, t))
        self.halka = self.halka[-max(self.H, 10):]

    def bulut(self, H=None, gizli=None):
        H = H or self.H
        son = self.halka[-H:]
        _, _, _, Rn, tn = son[-1]
        p, r, k = [], [], []
        for i, (_, y, ring, _, _) in enumerate(son):
            m = np.ones(len(y), bool) if gizli is None else ~np.isin(ring, gizli)
            p.append(y[m]); r.append(ring[m]); k.append(np.full(m.sum(), i - len(son) + 1, np.int8))
        return ((np.concatenate(p) - tn) @ Rn).astype(np.float32), np.concatenate(r), np.concatenate(k)


# fuse_depth içindeki pg() çağrısının sonucu (silmeden önceki bant)
_SON = {}
_pg_asil = pgm.pg


def _pg_kayit(*a, **k):
    out = _pg_asil(*a, **k)
    _SON["ic"] = out.copy()
    return out


pgm.pg = _pg_kayit

AYAR = {  # B: varsayılan (1–8 açık; hole_fill ayrıca verilir), A: tez (hepsi kapalı)
    "B": dict(extrinsic=True, nearest=True, auto_crop=True, final_force=True, keep_lidar=True, lpf_pad=32),
    "A": dict(extrinsic=False, nearest=False, auto_crop=False, final_force=False, keep_lidar=False, lpf_pad=0),
}


def lidar_goruntu(pts, ci, HW, baglam):
    a = AYAR[baglam]
    T = (xp.asarray(T_CAM_LIDAR[0]), xp.asarray(T_CAM_LIDAR[1])) if a["extrinsic"] else None
    return pgm.cart_pts_to_depth_image(xp.asarray(pts), ci, HW, T_cam_lidar=T, nearest=a["nearest"])


def pg_calistir(zed_raw, zed_pre, vlp, baglam, hole_fill, maskeli=False, zed_agirlik=0.0, rehber=None, rehber_r=4,
                rehber_eps=1e-3, ncut=None, iterasyon=None):
    """Düğümün synchronized_callback'indeki sırayla: (kırpma) -> fuse_depth. Dönüş (numpy): yayın (H x W),
    PG'nin başlangıcı ve iç sonucu (H x W, bant dışı NaN), kırpma. hole_fill: inpaint | lidar | zed;
    maskeli: pg_lpf_maskeli; zed_agirlik: pg_zed_agirlik; rehber: gri görüntü (0–1, xp dizisi) verilirse pg_rehber;
    ncut / iterasyon: PG_NCUTOFF / PG_ITER yerine."""
    a = AYAR[baglam]
    crop = pgm.lidar_crop(vlp, KIRP_720P) if a["auto_crop"] else (KIRP_TEZ if baglam == "A" else KIRP_720P)
    yay, ilk, _ = pgm.fuse_depth(zed_raw, zed_pre, vlp, crop, DIFF_MAX, pgm.LPFCache(), "gaussian",
                                 NCUT if ncut is None else ncut, BUTTER, ITER if iterasyon is None else iterasyon, Log(),
                                 final_force=a["final_force"], keep_lidar=a["keep_lidar"], hole_fill=hole_fill,
                                 lpf_pad=a["lpf_pad"], fill_between=False, lpf_maskeli=maskeli, zed_agirlik=zed_agirlik,
                                 rehber=rehber, rehber_r=rehber_r, rehber_eps=rehber_eps)
    H, W = zed_raw.shape
    t, b, l, r = crop
    ilk_t, ic_t = np.full((H, W), np.nan, np.float32), np.full((H, W), np.nan, np.float32)
    ilk_t[t:H - b, l:W - r] = np_(ilk)
    ic_t[t:H - b, l:W - r] = np_(_SON["ic"])
    return np_(yay), ilk_t, ic_t, crop
