#!/usr/bin/env python3
# ROS2 Humble port of the ROS1 "sf" node

import csv
import cupy as cp
import cupyx.scipy.ndimage
import cv2
import itertools
import logging
import message_filters
import numpy as np
import os
import rclpy
import tf2_ros
import time
from cv_bridge import CvBridge
from datetime import datetime
# from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField

# ----------------------------
# Helpers / constants
# ----------------------------
ROS_DATATYPE_TO_NP = {
    1: np.int8,
    2: np.uint8,
    3: np.int16,
    4: np.uint16,
    5: np.int32,
    6: np.uint32,
    7: np.float32,
    8: np.float64,
}


def stamp_to_sec(stamp_msg) -> float:
    return float(stamp_msg.sec) + float(stamp_msg.nanosec) * 1e-9


def create_cloud_from_np(header, fields, np_array: np.ndarray) -> PointCloud2:
    """
    Fast PointCloud2 creation (xyz-only). np_array must be (N,3) float32.
    """
    data = np_array.astype(np.float32, copy=False).tobytes()

    cloud_msg = PointCloud2()
    cloud_msg.header = header
    cloud_msg.height = 1
    cloud_msg.width = int(np_array.shape[0])
    cloud_msg.fields = fields
    cloud_msg.is_bigendian = False
    cloud_msg.point_step = 12
    cloud_msg.row_step = cloud_msg.point_step * int(np_array.shape[0])
    cloud_msg.is_dense = True
    cloud_msg.data = data
    return cloud_msg


# ----------------------------
# Core math utils (unchanged)
# ----------------------------
def sph_to_cart_pts(pts):
    pts[:, 1] = cp.radians(pts[:, 1])
    pts[:, 2] = cp.radians(pts[:, 2])

    x = pts[:, 0] * cp.cos(pts[:, 1]) * cp.cos(pts[:, 2])
    y = pts[:, 0] * cp.cos(pts[:, 1]) * cp.sin(pts[:, 2])
    z = pts[:, 0] * cp.sin(pts[:, 1])

    return cp.asarray([x, y, z]).T


def cart_to_sph_pts(pts):
    pts = cp.asarray(pts)

    x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
    r = cp.sqrt(x ** 2 + y ** 2 + z ** 2)
    theta = cp.arctan(z / cp.sqrt(x ** 2 + y ** 2))
    phi = cp.arctan(y / x)

    return cp.column_stack((r, cp.degrees(theta), cp.degrees(phi)))


def msg2pts(msg: PointCloud2):
    wanted_fields = ["x", "y", "z"]
    field_map = {f.name: f for f in msg.fields if f.name in wanted_fields}

    offsets = [field_map[name].offset for name in wanted_fields]
    structured_dtype = np.dtype(
        {
            "names": wanted_fields,
            "formats": [ROS_DATATYPE_TO_NP[field_map[n].datatype] for n in wanted_fields],
            "offsets": offsets,
            "itemsize": msg.point_step,
        }
    )

    np_pts = np.frombuffer(msg.data, dtype=structured_dtype, count=msg.width * msg.height)
    xyz = np.stack([np_pts[name].astype(np.float32) for name in wanted_fields], axis=-1)
    return cp.asarray(xyz)


def quat_to_rot(x, y, z, w):
    """Kuaterniyondan (x, y, z, w) 3x3 dönme matrisi."""
    q = np.array([x, y, z, w], dtype=np.float64)
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def remap(old_value, old_min, old_max, new_min, new_max):
    old_range = old_max - old_min
    new_range = new_max - new_min
    return (((old_value - old_min) * new_range) / old_range) + new_min


# ----------------------------
# Filters / PG (mostly unchanged; logging adapted)
# ----------------------------
class LPFCache:
    def __init__(self):
        self.mask = None
        self.cfg = None
        self.warned_unknown = False

    @staticmethod
    def brick_wall_mask(shape, ncutoff):
        rows, cols = shape
        crow, ccol = rows // 2, cols // 2

        y = cp.arange(rows, dtype=cp.int32) - crow
        x = cp.arange(cols, dtype=cp.int32) - ccol
        Y, X = cp.meshgrid(y, x, indexing="ij")
        r2 = (X / (ccol * ncutoff)) ** 2 + (Y / (crow * ncutoff)) ** 2
        return (r2 <= 1.0).astype(cp.float32)

    @staticmethod
    def butterworth_mask(shape, D0, n=2):
        rows, cols = shape
        crow, ccol = rows // 2, cols // 2
        y = cp.arange(rows) - crow
        x = cp.arange(cols) - ccol
        Y, X = cp.meshgrid(y, x, indexing="ij")
        D = cp.sqrt((Y / crow) ** 2 + (X / ccol) ** 2)
        H = 1 / (1 + (D / D0) ** (2 * n))
        return H.astype(cp.float32)

    @staticmethod
    def gaussian_mask(shape, sigma):
        rows, cols = shape
        crow, ccol = rows // 2, cols // 2
        y = cp.arange(rows) - crow
        x = cp.arange(cols) - ccol
        Y, X = cp.meshgrid(y, x, indexing="ij")
        D2 = (Y / crow) ** 2 + (X / ccol) ** 2
        H = cp.exp(-D2 / (2 * sigma ** 2))
        return H.astype(cp.float32)

    def lpf(self, img, filter_type: str, ncutoff: float, butter_order: int, logger):
        f = cp.fft.fft2(img)
        fshift = cp.fft.fftshift(f)

        ft = filter_type.lower()
        if ft == "butterworth":
            cfg = (img.shape, "butterworth", float(ncutoff), int(butter_order))
        else:
            cfg = (img.shape, ft, float(ncutoff))

        if self.mask is None or self.cfg != cfg:
            if ft == "brick_wall":
                self.mask = self.brick_wall_mask(img.shape, ncutoff)
            elif ft == "butterworth":
                self.mask = self.butterworth_mask(img.shape, D0=ncutoff, n=butter_order)
            elif ft == "gaussian":
                self.mask = self.gaussian_mask(img.shape, sigma=ncutoff)
            else:
                if not self.warned_unknown:
                    logger.warning(f"[pg] Unknown filter_type '{filter_type}', falling back to Gaussian.")
                    self.warned_unknown = True
                self.mask = self.gaussian_mask(img.shape, sigma=ncutoff)
            self.cfg = cfg

        fshift_filtered = fshift * self.mask
        f_filtered = cp.fft.ifftshift(fshift_filtered)
        img_filtered = cp.fft.ifft2(f_filtered)
        return cp.real(img_filtered)


def pg(zed_depth, vlp_depth, lpf_cache: LPFCache, filter_type, ncutoff, butter_order, threshold, logger,
       final_force=False, pad=0, gecerli=None, zed_olcum=None, zed_agirlik=0.0, rehber=None, rehber_r=4,
       rehber_eps=1e-3):
    mask = ~cp.isnan(vlp_depth)
    filtered = zed_depth
    if rehber is not None:
        # [pg-duzeltmeleri] kenara duyarlı yayılma: süzgeç adımı FFT alçak geçiren yerine ağırlıklı rehberli süzgeç
        # (rehber: gri kamera görüntüsü). Ağırlık maskeli süzgeçteki gibi (gecerli verilmişse boşluk 0), yoksa hepsi 1.
        w_r = ((gecerli | mask) if gecerli is not None else cp.ones_like(mask)).astype(filtered.dtype)
    if zed_olcum is not None and zed_agirlik > 0:
        zgec = cp.isfinite(zed_olcum)
    if gecerli is not None:
        # [pg-duzeltmeleri] maskeli (normalize) süzgeç: süz(x·w) / süz(w); w ölçülmüş piksellerde (ZED-geçerli ya da
        # LiDAR) 1, ZED'in ölçmediği LiDAR'sız piksellerde 0. Boşluğun değeri (başlangıcı) komşulara karışmaz; boşluğun
        # kendi değeri de yalnız ölçülmüş komşulardan gelir. Paydanın çok küçük olduğu yerde önceki değer kalır.
        w = (gecerli | mask).astype(filtered.dtype)
        payda = _suz(w, lpf_cache, filter_type, ncutoff, butter_order, logger, pad)

    while threshold > 0:
        filtered[mask] = vlp_depth[mask]
        if rehber is not None:
            filtered = _rehberli_suz(filtered, rehber, w_r, rehber_r, rehber_eps)
        elif gecerli is not None:
            pay = _suz(filtered * w, lpf_cache, filter_type, ncutoff, butter_order, logger, pad)
            filtered = cp.where(payda > 1e-3, pay / cp.maximum(payda, 1e-3), filtered)
        elif pad > 0:
            # [pg-duzeltmeleri] FFT görüntüyü dönemli sayar: süzgeç üst kenarı alt kenarla, sol kenarı
            # sağ kenarla karıştırıyordu. Görüntü kenarlarından yansıtılarak pad piksel genişletilir,
            # süzülür, sonra kırpılır.
            padded = cp.pad(filtered, pad, mode="reflect")
            filtered = lpf_cache.lpf(padded, filter_type, ncutoff, butter_order, logger)[pad:-pad, pad:-pad]
        else:
            filtered = lpf_cache.lpf(filtered, filter_type, ncutoff, butter_order, logger)
        if zed_olcum is not None and zed_agirlik > 0:
            # [pg-duzeltmeleri] ZED'in yumuşak geri konması: ZED-geçerli piksellerde süzülmüş değer ölçümle karıştırılır,
            # (1 − a)·x + a·ZED; a = 1'de ZED her adımda aynen geri konur (LiDAR gibi).
            filtered = cp.where(zgec, (1.0 - zed_agirlik) * filtered + zed_agirlik * zed_olcum, filtered)
        threshold -= 1

    # [pg-duzeltmeleri] Döngü süzgeçle bitiyor; LiDAR pikselleri süzülmüş (komşularla ortalanmış)
    # değerle kalıyordu. final_force: çıkmadan önce LiDAR bir kez daha yerine konur.
    if final_force:
        filtered[mask] = vlp_depth[mask]

    return filtered


def _rehberli_suz(x, I, w, r, eps):
    """[pg-duzeltmeleri] ağırlıklı rehberli süzgeç (He vd. 2013): pencere (2r+1)², rehber I (gri, 0–1), ağırlık w
    (ölçülmüş 1, boşluk 0). Pencere başına x ≈ a·I + b; a, b ağırlıklı ortalama ve varyanstan. Rehberde kenar olan
    yerde değerler kenarı geçmez. Desteği (ağırlığı) olmayan pencereler ortalamaya girmez; hiç desteği yoksa x kalır."""
    k = 2 * int(r) + 1

    def box(a):
        return cupyx.scipy.ndimage.uniform_filter(a, size=k, mode="reflect")

    W = box(w)
    Wd = cp.maximum(W, 1e-6)
    mI = box(w * I) / Wd
    mp = box(w * x) / Wd
    a = (box(w * I * x) / Wd - mI * mp) / (box(w * I * I) / Wd - mI * mI + eps)
    b = mp - a * mI
    destek = (W > 1e-3).astype(x.dtype)
    n = box(destek)
    q = (box(a * destek) * I + box(b * destek)) / cp.maximum(n, 1e-6)
    return cp.where(n > 1e-6, q, x)


def _suz(x, lpf_cache, filter_type, ncutoff, butter_order, logger, pad):
    """[pg-duzeltmeleri] maskeli süzgeç için: pg() döngüsündeki süzgecin aynısı (yansıtmalı pay dahil)."""
    if pad > 0:
        return lpf_cache.lpf(cp.pad(x, pad, mode="reflect"), filter_type, ncutoff, butter_order, logger)[pad:-pad, pad:-pad]
    return lpf_cache.lpf(x, filter_type, ncutoff, butter_order, logger)


def inpaint_depth_cupy_nanaware(cu_img, iterations=5):
    img = cu_img.copy()
    mask = ~cp.isfinite(img)

    filled = img.copy()
    filled[mask] = 0.0

    kernel = cp.array([[0, 1, 0], [1, 0, 1], [0, 1, 0]], dtype=cp.float32)

    for _ in range(iterations):
        valid = cp.isfinite(filled)
        weight = cupyx.scipy.ndimage.convolve(valid.astype(cp.float32), kernel, mode="constant", cval=0)
        total = cupyx.scipy.ndimage.convolve(cp.nan_to_num(filled), kernel, mode="constant", cval=0)
        update = total / (weight + 1e-6)
        filled[mask] = update[mask]

    return filled


def nearest_fill(depth):
    """NaN pikselleri en yakın geçerli pikselin değeriyle doldurur (GPU'da öklid uzaklık dönüşümü).
    Geçerli piksel yoksa None döner."""
    valid = ~cp.isnan(depth)
    if not bool(valid.any()):
        return None
    idx = cupyx.scipy.ndimage.distance_transform_edt(~valid, return_distances=False, return_indices=True)
    return depth[idx[0], idx[1]]


def lidar_crop(vlp_depth, fallback):
    """[pg-duzeltmeleri] Bu karede LiDAR'ın düştüğü alanı (LiDAR piksellerini çevreleyen dikdörtgen)
    kırpma payı olarak döndürür: (üst, alt, sol, sağ). Görüntüde LiDAR yoksa fallback."""
    lidar = cp.isfinite(vlp_depth)
    rows = cp.flatnonzero(lidar.any(axis=1))
    if rows.size == 0:
        return fallback
    cols = cp.flatnonzero(lidar.any(axis=0))
    H, W = vlp_depth.shape
    return int(rows[0]), H - 1 - int(rows[-1]), int(cols[0]), W - 1 - int(cols[-1])


FILL_WP = 9   # [pg-duzeltmeleri] ara doldurma penceresinin genişliği (px): bir halkanın noktaları en çok ~5 px aralıklı


def ring_window_heights(width, fx, cx, ring_deg=2.0):
    """[pg-duzeltmeleri] Her sütun için ara doldurma penceresinin yüksekliği (tek sayı, px): LiDAR'ın iki halkası
    (ring_deg, VLP-16'da 2°) arasının görüntüdeki boyunun 1.25 katı. Bu boy ortada ~18 px, kenarlara doğru
    1/cos(yatay açı) ile büyür (720p'de sol kenarda ~29 px)."""
    u = np.arange(width, dtype=np.float64)
    ring = fx * np.tan(np.radians(ring_deg)) / np.cos(np.arctan(np.abs(u - cx) / fx))
    g = np.ceil(1.25 * ring).astype(int)
    return g + (g % 2 == 0)


def _running_max_down(a):
    """Her sütunda yukarıdan aşağı birikimli en büyük (CuPy'de maximum.accumulate yok; log adımlı tarama)."""
    a = a.copy()
    k = 1
    while k < a.shape[0]:
        a[k:] = cp.maximum(a[k:], a[:-k])
        k *= 2
    return a


def _running_min_up(a):
    """Her sütunda aşağıdan yukarı birikimli en küçük."""
    b = a[::-1].copy()
    k = 1
    while k < b.shape[0]:
        b[k:] = cp.minimum(b[k:], b[:-k])
        k *= 2
    return b[::-1]


def _row_close(V, k):
    """Her LiDAR'sız piksele aynı satırda en çok k px ötedeki en yakın LiDAR değerini verir (çizgi boyunca kapama)."""
    Vh = V.copy()
    for d in range(1, k + 1):
        for s in (d, -d):
            kay = cp.full_like(V, cp.nan)
            if s > 0:
                kay[:, s:] = V[:, :-s]
            else:
                kay[:, :s] = V[:, -s:]
            Vh = cp.where(cp.isnan(Vh), kay, Vh)
    return Vh


def between_lidar_mask(zed_raw, vlp, heights, tau, wp=FILL_WP):
    """[pg-duzeltmeleri] ZED'in ölçmediği ve iki LiDAR çizgisi arasında kalan pikseller (bant içinde, bool).
    1. Pikseli içine alan heights[sütun] x wp boyutundaki her pencerede LiDAR noktası olmalı (morfolojik kapama).
       Gökyüzü gibi üstünde LiDAR olmayan yer ve halka arasından büyük boşluk böylece dışarıda kalır.
    2. Pikselin hemen üstündeki ve altındaki LiDAR çizgisi aynı yüzeyde olmalı: büyük / küçük <= 1 + tau
       (çizgide noktalar arası önce wp // 2 px kapatılır). tau = inf: yalnız 1. koşul."""
    L = cp.isfinite(vlp)
    H, W = vlp.shape
    closed = cp.zeros((H, W), dtype=bool)
    for g in np.unique(heights):
        size = (int(g), wp)
        grown = cupyx.scipy.ndimage.uniform_filter(L.astype(cp.float32), size=size, mode="constant") > 1e-4
        shrunk = cupyx.scipy.ndimage.uniform_filter(grown.astype(cp.float32), size=size, mode="constant") > 1 - 1e-4
        cols = cp.asarray(heights == g)
        closed[:, cols] = shrunk[:, cols]
    cand = ~cp.isfinite(zed_raw) & ~L & closed
    if not np.isfinite(tau):
        return cand
    Vh = _row_close(vlp, wp // 2)
    Lh = cp.isfinite(Vh)
    rows = cp.arange(H, dtype=cp.int32)[:, None]
    up = _running_max_down(cp.where(Lh, rows, -1))
    down = _running_min_up(cp.where(Lh, rows, H))
    cols = cp.broadcast_to(cp.arange(W)[None, :], (H, W))
    du = Vh[cp.clip(up, 0, H - 1), cols]
    dd = Vh[cp.clip(down, 0, H - 1), cols]
    bracket = (up >= 0) & (down < H) & ((down - up) <= cp.asarray(heights)[None, :])
    ratio = cp.where(bracket, cp.maximum(du, dd) / cp.minimum(du, dd), cp.inf)
    return cand & (ratio <= 1 + tau)


# [pg-duzeltmeleri] ZED ölçek düzeltmesi (pg_zed_olcek; varsayılan kapalı). 04_13D'de ZED derinliği saklanan LiDAR'dan
# ~%6 uzak ölçüyor ve PG bunu devralıyor; her karede ZED, PG'den önce girdi LiDAR piksellerine uydurulur.
ZED_OLCEK_ORAN = (0.5, 2.0)        # LiDAR / ZED oranı bu aralığın dışındaysa (örtme, kenar) uyumda kullanılmaz
ZED_OLCEK_SINIR = (0.8, 1.25)      # uydurulan ölçek bu aralığa kırpılır
ZED_OLCEK_EN_AZ = 200              # daha az eşleşen piksel varsa düzeltme yok (ölçek 1)
ZED_OLCEK_KUTU = (0.0, 3.0, 5.0, 8.0, 12.0, 20.0)   # "kutu" modunda ZED derinliği kutuları (m)
ZED_OLCEK_KUTU_EN_AZ = 50          # kutuda daha az piksel varsa o kutuda tek ölçek kullanılır


def zed_olcek_duzelt(zed_depth_original, vlp_depth, mod, zed_max):
    """ZED derinliğini girdi LiDAR piksellerine göre ölçekler (PG'den önce; ZED'in geçerliliği değişmez).
    mod: "kapali" (dokunmaz) | "tek" (tek ölçek: LiDAR / ZED oranının medyanı) | "kutu" (ZED derinliği kutularında
    medyan oran, kutu merkezleri arasında doğrusal ara değer; az pikselli kutuda tek ölçek).
    Uyum pikselleri: ZED ve LiDAR'ın ikisi de geçerli, ZED <= zed_max, oran ZED_OLCEK_ORAN içinde.
    Dönüş: (düzeltilmiş ZED, bilgi: dict(olcek, n, kutu)); kapalıyken (girdi, None)."""
    if mod == "kapali":
        return zed_depth_original, None
    z, v = zed_depth_original, vlp_depth
    m = cp.isfinite(z) & (z > 0) & (z <= zed_max) & cp.isfinite(v) & (v > 0)
    oran, zz = v[m] / z[m], z[m]
    ok = (oran > ZED_OLCEK_ORAN[0]) & (oran < ZED_OLCEK_ORAN[1])
    oran, zz = oran[ok], zz[ok]
    n = int(oran.size)
    if n < ZED_OLCEK_EN_AZ:
        return zed_depth_original, dict(olcek=1.0, n=n, kutu=None)
    s = min(max(float(cp.median(oran)), ZED_OLCEK_SINIR[0]), ZED_OLCEK_SINIR[1])
    if mod == "tek":
        return zed_depth_original * cp.float32(s), dict(olcek=s, n=n, kutu=None)
    kenar = ZED_OLCEK_KUTU
    merkez, kutu = [], []
    for a, b in zip(kenar[:-1], kenar[1:]):
        k = (zz >= a) & (zz < b)
        sk = float(cp.median(oran[k])) if int(k.sum()) >= ZED_OLCEK_KUTU_EN_AZ else s
        merkez.append(0.5 * (a + b))
        kutu.append(min(max(sk, ZED_OLCEK_SINIR[0]), ZED_OLCEK_SINIR[1]))
    olc = cp.interp(cp.nan_to_num(z, nan=0.0, posinf=0.0, neginf=0.0), cp.asarray(merkez, dtype=z.dtype),
                    cp.asarray(kutu, dtype=z.dtype)).astype(z.dtype)
    return cp.where(cp.isfinite(z), z * olc, z), dict(olcek=s, n=n, kutu=kutu)


def zed_preproc(zed_depth_original, zed_max):
    """ZED derinliğinin boşluklarını doldurur (PG'nin başlangıç görüntüsü)."""
    zed_depth = zed_depth_original.copy()
    zed_depth = inpaint_depth_cupy_nanaware(zed_depth)
    zed_depth[~cp.isfinite(zed_depth)] = zed_max
    return zed_depth


def fuse_depth(zed_depth_original, zed_depth, vlp_depth, crop, diff_max, lpf_cache: LPFCache,
               filter_type, ncutoff, butter_order, threshold, logger, final_force=False,
               keep_lidar=False, hole_fill="inpaint", lpf_pad=0, fill_between=False, fill_tau=0.2,
               fill_heights=None, lpf_maskeli=False, zed_agirlik=0.0, rehber=None, rehber_r=4, rehber_eps=1e-3):
    """PG füzyonunun çekirdeği: kırp, ZED'le çelişen LiDAR'ı at, PG, ham ZED'in üstüne yerleştir, ZED'in
    ölçmediği pikselleri sil. synchronized_callback'ten ayrıldı ki çevrimdışı ölçüm aynı kodu çağırsın.

    zed_depth_original: ham ZED derinliği; zed_depth: zed_preproc çıktısı; vlp_depth: LiDAR'ın derinlik
    görüntüsü; crop: (üst, alt, sol, sağ) kırpma payları.
    Dönüş: (yayınlanacak derinlik, kırpılmış ZED, kırpılmış LiDAR).
    """
    t, b, l, r = crop
    # [pg-duzeltmeleri] Orijinal dilim [t:-b, l:-r] pay 0 olunca boş kalıyordu (-0 = 0); H-b, W-r aynı
    # bandı verir ve pay 0 olunca da çalışır.
    H, W = zed_depth.shape

    zed_depth_cropped = zed_depth[t:H - b, l:W - r].copy()
    vlp_depth_cropped = vlp_depth[t:H - b, l:W - r].copy()

    if hole_fill == "lidar":
        # [pg-duzeltmeleri] inpaint_depth_cupy_nanaware boşlukları 0 sayıp ortaladığı için ZED'in
        # ölçmediği pikseller ~0 m oluyor, süzgeç bu sahte yakın değerleri LiDAR'ın üstüne yayıyordu.
        # "lidar": PG ZED'in ölçtüğü yerde ham ZED'den, ölçmediği yerde en yakın LiDAR pikselinden başlar.
        # ZED–LiDAR farkı da ham ZED'le ölçülür; ZED'in ölçmediği yerde LiDAR atılmaz.
        zed_raw_cropped = zed_depth_original[t:H - b, l:W - r]
        zed_raw_cropped = cp.where(cp.isfinite(zed_raw_cropped), zed_raw_cropped, cp.nan)
        vlp_depth_cropped[cp.abs(zed_raw_cropped - vlp_depth_cropped) > diff_max] = cp.nan
        fill = nearest_fill(vlp_depth_cropped)
        if fill is not None:
            zed_depth_cropped = cp.where(cp.isnan(zed_raw_cropped), fill, zed_raw_cropped)
    elif hole_fill == "zed":
        # [pg-duzeltmeleri] "zed": ZED'in ölçmediği yerde PG en yakın geçerli ZED pikselinden başlar (boşluğa ne
        # LiDAR'ın arka planı ne ~0 m girer). ZED–LiDAR farkı ham ZED'le ölçülür, "lidar" gibi.
        zed_raw_cropped = zed_depth_original[t:H - b, l:W - r]
        zed_raw_cropped = cp.where(cp.isfinite(zed_raw_cropped), zed_raw_cropped, cp.nan)
        vlp_depth_cropped[cp.abs(zed_raw_cropped - vlp_depth_cropped) > diff_max] = cp.nan
        fill = nearest_fill(zed_raw_cropped)
        if fill is not None:
            zed_depth_cropped = cp.where(cp.isnan(zed_raw_cropped), fill, zed_raw_cropped)
    else:
        vlp_depth_cropped[cp.abs(zed_depth_cropped - vlp_depth_cropped) > diff_max] = cp.nan

    pg_depth_cropped = pg(
        zed_depth_cropped.copy(),
        vlp_depth_cropped.copy(),
        lpf_cache,
        filter_type,
        float(ncutoff),
        int(butter_order),
        int(threshold),
        logger,
        final_force=final_force,
        pad=lpf_pad,
        gecerli=cp.isfinite(zed_depth_original[t:H - b, l:W - r]) if lpf_maskeli else None,
        zed_olcum=cp.where(cp.isfinite(zed_depth_original[t:H - b, l:W - r]), zed_depth_original[t:H - b, l:W - r], cp.nan)
        if zed_agirlik > 0 else None,
        zed_agirlik=float(zed_agirlik),
        rehber=rehber[t:H - b, l:W - r] if rehber is not None else None,
        rehber_r=int(rehber_r),
        rehber_eps=float(rehber_eps),
    )

    h, w = pg_depth_cropped.shape
    pg_depth_img = zed_depth_original.copy()
    region = pg_depth_img[t: t + h, l: l + w]
    pg_depth_img[t: t + h, l: l + w] = cp.where(cp.isnan(pg_depth_cropped), region, pg_depth_cropped)

    # remove filled pixels
    filled_mask = cp.isnan(zed_depth_original) | cp.isinf(zed_depth_original)
    # [pg-duzeltmeleri] ZED'in ölçmediği pikseller silinirken LiDAR'ın ölçtükleri de gidiyordu
    # (görüntüdeki LiDAR piksellerinin ~%13'ü). keep_lidar: LiDAR'lı pikseller silinmez.
    if keep_lidar:
        filled_mask[t: t + h, l: l + w] &= cp.isnan(vlp_depth_cropped)
    # [pg-duzeltmeleri] fill_between: ZED'in ölçmediği ama iki LiDAR çizgisinin arasında kalan pikseller de silinmez;
    # orada PG'nin kendi değeri yayınlanır (fill_heights: her görüntü sütununun pencere yüksekliği).
    if fill_between:
        between = between_lidar_mask(zed_depth_original[t: t + h, l: l + w], vlp_depth_cropped,
                                     fill_heights[l: l + w], fill_tau)
        filled_mask[t: t + h, l: l + w] &= ~between
    pg_depth_img[filled_mask] = cp.nan

    return pg_depth_img, zed_depth_cropped, vlp_depth_cropped


def hole_invalid_mask(pg_depth_img, zed_depth_original, vlp_depth, r):
    """[pg-duzeltmeleri] pg_bosluk_gecersiz: yayında değeri olan, ZED'in ölçmediği ve r px (öklid) içinde girdi LiDAR
    pikseli olmayan pikseller (bool). vlp_depth: PG'ye giren LiDAR'ın derinlik görüntüsü (bütün görüntü)."""
    lidar = cp.isfinite(vlp_depth)
    if not bool(lidar.any()):
        yakin = cp.zeros_like(lidar)
    elif r > 0:
        yakin = cupyx.scipy.ndimage.distance_transform_edt(~lidar) <= r
    else:
        yakin = lidar
    return cp.isfinite(pg_depth_img) & ~cp.isfinite(zed_depth_original) & ~yakin


# ----------------------------
# Projection (unchanged)
# ----------------------------
VIS_AZ_BINS = 1800   # [pg-duzeltmeleri] görünürlük ızgarasının açı adımı 0.2°: VLP-16'nın 10 Hz'deki yatay adımı


def msg2pts_ring(msg: PointCloud2):
    """Ham taramadan xyz ve her noktanın halka numarası (CuPy). Halka alanı yoksa halka None."""
    field = next((f for f in msg.fields if f.name == "ring"), None)
    if field is None:
        return msg2pts(msg), None
    dtype = np.dtype({"names": ["ring"], "formats": [ROS_DATATYPE_TO_NP[field.datatype]], "offsets": [field.offset],
                      "itemsize": msg.point_step})
    ring = np.frombuffer(msg.data, dtype=dtype, count=msg.width * msg.height)["ring"].astype(np.int32)
    return msg2pts(msg), cp.asarray(ring)


def visible_mask(pts, ref_pts, ref_ring, tau, az_bins=VIS_AZ_BINS):
    """[pg-duzeltmeleri] LU bulutunun hangi noktaları LiDAR'ın şimdiki yerinden görünüyor (bool).

    pts: LU bulutu; ref_pts, ref_ring: en yeni ham tarama ve halka numaraları (ikisi de en yeni taramanın
    çerçevesinde). LU eski taramaları robotun hareketi kadar kaydırıyor; ama robot o arada yer değiştirdiği
    için eski bir tarama, şimdi önünde başka bir yüzey olan bir noktayı görmüş olabilir (ör. öndeki ağacın
    arkası). Bir nokta, aynı yönde en yeni taramanın hemen altındaki ve hemen üstündeki halkanın ölçtüğü
    uzaklıkların büyüğünden (1 + tau) kattan daha uzaktaysa önünde bir yüzey var demektir: atılır.
    Tutulanlar: en yeni taramanın o yönde (±1 açı adımı) iki halkadan birinde bir şey ölçmediği noktalar
    (gökyüzü), halkaların üstünde ya da altında kalan noktalar ve en yeni taramanın kendi noktaları."""
    ok = cp.isfinite(ref_pts).all(axis=1)
    rp, rr = ref_pts[ok], ref_ring[ok]
    n_ring = int(rr.max()) + 1
    # en yeni taramanın ızgarası: [halka, açı adımı] -> o hücredeki en büyük uzaklık (yoksa -inf)
    az = ((cp.arctan2(rp[:, 1], rp[:, 0]) + cp.pi) * (az_bins / (2 * cp.pi))).astype(cp.int32) % az_bins
    grid = cp.full(n_ring * az_bins, -cp.inf, dtype=cp.float32)
    cupyx.scatter_max(grid, rr * az_bins + az, cp.linalg.norm(rp, axis=1).astype(cp.float32))
    grid = grid.reshape(n_ring, az_bins)
    grid = cp.maximum(grid, cp.maximum(cp.roll(grid, 1, axis=1), cp.roll(grid, -1, axis=1)))
    # halkaların yükselme açıları (bu taramadaki ortalaması), küçükten büyüğe
    el_ref = cp.arctan2(rp[:, 2], cp.hypot(rp[:, 0], rp[:, 1]))
    count = cp.bincount(rr, minlength=n_ring)
    rings = cp.flatnonzero(count > 0)
    elev = (cp.bincount(rr, weights=el_ref, minlength=n_ring) / cp.maximum(count, 1))[rings]
    order = cp.argsort(elev)
    rings, elev = rings[order], elev[order]
    # her nokta için aynı yönde hemen altındaki ve üstündeki halkanın ölçtüğü uzaklık
    r = cp.linalg.norm(pts, axis=1)
    el = cp.arctan2(pts[:, 2], cp.hypot(pts[:, 0], pts[:, 1]))
    az = ((cp.arctan2(pts[:, 1], pts[:, 0]) + cp.pi) * (az_bins / (2 * cp.pi))).astype(cp.int32) % az_bins
    k = cp.searchsorted(elev, el, side="right") - 1
    between = (k >= 0) & (k < len(rings) - 1)
    k = cp.clip(k, 0, len(rings) - 2)
    below, above = grid[rings[k], az], grid[rings[k + 1], az]
    hidden = between & (below > -cp.inf) & (above > -cp.inf) & (r > (1 + tau) * cp.maximum(below, above))
    return ~hidden


def cart_pts_to_depth_image(cart_pts, camera_info_msg, image_shape, T_cam_lidar=None, nearest=False):
    """LiDAR noktalarını kameranın derinlik görüntüsüne düşürür.

    T_cam_lidar: (R, t) CuPy dizileri, noktaları kamera optik çerçevesine taşır (p_kamera = R p + t).
    None ise tezdeki gibi yalnız eksenler değiştirilir (Z = x, X = -y, Y = -z): kamera LiDAR'ın
    merkezinde ve ona hizalı varsayılır.
    nearest: bir piksele birden çok nokta düşerse en yakını tutulur. False ise tezdeki gibi buluttaki
    ilk nokta (LU bulutunda en eski tarama).
    """
    fx = camera_info_msg.k[0]
    fy = camera_info_msg.k[4]
    cx = camera_info_msg.k[2]
    cy = camera_info_msg.k[5]

    if T_cam_lidar is None:
        Z = cart_pts[:, 0]
        X = -cart_pts[:, 1]
        Y = -cart_pts[:, 2]
    else:
        # [pg-duzeltmeleri] Kamera LiDAR'ın ~20 cm önünde, ~16 cm altında ve ~1.5° dönük; bunu yok
        # saymak LiDAR'ı görüntüde onlarca piksel kaydırıyordu. Noktalar kalibrasyonla taşınır.
        R_cl, t_cl = T_cam_lidar
        cam_pts = cart_pts @ R_cl.T + t_cl
        X = cam_pts[:, 0]
        Y = cam_pts[:, 1]
        Z = cam_pts[:, 2]

    u = cp.round((X * fx) / Z + cx).astype(cp.int32)
    v = cp.round((Y * fy) / Z + cy).astype(cp.int32)

    H, W = image_shape
    valid = (u >= 0) & (u < W) & (v >= 0) & (v < H) & (Z > 0) & cp.isfinite(Z)
    u = u[valid]
    v = v[valid]
    Z = Z[valid]

    flat_idx = v * W + u
    if nearest:
        # [pg-duzeltmeleri] Aynı piksele düşen noktalardan en yakını kalır (z-tamponu). Önceden
        # buluttaki ilk nokta, yani en eski tarama kalıyordu; öndeki nesne arkadakinin altında kalabiliyordu.
        sorted_idx = cp.lexsort(cp.stack((Z, flat_idx.astype(Z.dtype))))
    else:
        sorted_idx = cp.argsort(flat_idx)
    flat_idx = flat_idx[sorted_idx]
    Z_sorted = Z[sorted_idx]

    unique_idx, first_pos = cp.unique(flat_idx, return_index=True)
    Z_min = Z_sorted[first_pos]

    depth_img_flat = cp.full(H * W, cp.nan, dtype=cp.float32)
    depth_img_flat[unique_idx] = Z_min
    return depth_img_flat.reshape(H, W)


def depth_to_cart_pts(depth, camera_info_msg):
    fx = camera_info_msg.k[0]
    fy = camera_info_msg.k[4]
    cx = camera_info_msg.k[2]
    cy = camera_info_msg.k[5]

    rows, cols = depth.shape
    u, v = cp.meshgrid(cp.arange(cols), cp.arange(rows))

    Z = depth
    X = (u - cx) * Z / fx
    Y = (v - cy) * Z / fy

    valid_mask = (Z.flatten() > 0) & cp.isfinite(Z.flatten())

    cart_pts = cp.stack((Z, -X, -Y), axis=-1).reshape(-1, 3)
    cart_pts = cart_pts[valid_mask]
    return cart_pts


# ----------------------------
# ROS2 Node
# ----------------------------
class SensorFusionNode(Node):
    def __init__(self):
        super().__init__("sf")

        # ---- Params (topics) ----
        self.declare_parameter("zed_depth_topic", "/synced/zed/zed_node/depth/depth_registered")
        self.declare_parameter("zed_camera_info_topic", "/synced/zed/zed_node/left/camera_info")
        self.declare_parameter("zed_rgb_topic", "/synced/zed/zed_node/left/image_rect_color")
        self.declare_parameter("vlp_topic", "/synced/cumulative_origin_point_cloud")
        # self.declare_parameter("odom_topic", "/synced/odometry/filtered")

        self.declare_parameter("vlp_depth_topic", "/islam/vlp_depth")
        self.declare_parameter("pg_depth_topic", "/islam/pg_depth")
        self.declare_parameter("pg_camera_info_topic", "/islam/pg_camera_info")
        self.declare_parameter("pg_rgb_topic", "/islam/pg_rgb")
        # self.declare_parameter("pg_odom_topic", "/islam/pg_odom")
        self.declare_parameter("pg_fused_pc_topic", "/islam/pg_fused_pointcloud")
        self.declare_parameter("zed_pc_topic", "/islam/zed_pointcloud")
        self.declare_parameter("zed_original_pc_topic", "/islam/zed_original_pointcloud")
        self.declare_parameter("vlp_filtered_pc_topic", "/islam/vlp_filtered_pointcloud")
        self.declare_parameter("vlp_debug_pc_topic", "/islam/vlp_debug_pointcloud")

        # ---- Params (algo) ----
        self.declare_parameter("current_ncutoff", 0.16)
        self.declare_parameter("current_ncutoff_l", 0.08)
        self.declare_parameter("current_ncutoff_h", 0.08)
        self.declare_parameter("current_threshold", 10)
        self.declare_parameter("mortal_rows_top", 250)
        self.declare_parameter("mortal_rows_bottom", 320)
        self.declare_parameter("mortal_columns_left", 70)
        self.declare_parameter("mortal_columns_right", 10)
        self.declare_parameter("zed_vlp_diff_max", 500.0)

        self.declare_parameter("filter_type", "gaussian")  # gaussian|butterworth|brick_wall
        self.declare_parameter("butterworth_order", 3)

        # ---- Params (hardware specs) ----
        self.declare_parameter("zed_h_angle", 110.0)
        self.declare_parameter("zed_v_angle", 70.0)
        self.declare_parameter("zed_max", 50.0)
        self.declare_parameter("zed_min", 0.0)

        self.declare_parameter("lidar_v", 16)
        self.declare_parameter("lidar_angle", 30.2)
        self.declare_parameter("lidar_max", 100.0)
        self.declare_parameter("lidar_min", 0.5)

        # ---- Debug toggles (ROS1 globals -> ROS2 params) ----
        self.declare_parameter("synthetic_data", False)
        self.declare_parameter("publish_pc", True)
        self.declare_parameter("publish_aux", False)

        # [sfitc_tez değişikliği] Girdi senkronizasyon toleransı (s). Orijinalde 0.01'e sabit
        # kodlanmıştı; LU çıktısı LiDAR zaman damgasını taşıdığı için ZED ile ±50 ms'ye kadar
        # fark olabiliyor. Varsayılan orijinal değerde bırakıldı, pipeline 0.1 veriyor.
        self.declare_parameter("sync_slop", 0.01)

        # ---- [pg-duzeltmeleri] Düzeltmeler (varsayılanlar tezin davranışı) ----
        self.declare_parameter("pg_final_force", False)  # PG'den çıkarken LiDAR'ı bir kez daha yerine koy
        self.declare_parameter("pg_keep_lidar", False)  # ZED'in ölçmediği ama LiDAR'ın ölçtüğü pikselleri silme
        self.declare_parameter("pg_hole_fill", "inpaint")  # ZED boşlukları: inpaint (tez) | lidar (en yakın LiDAR) | zed
        # maskeli (normalize) süzgeç: ZED'in ölçmediği LiDAR'sız pikseller süzgeçte sıfır ağırlıklı (komşuya sızmaz)
        self.declare_parameter("pg_lpf_maskeli", False)
        # ZED'in her yinelemede yumuşak geri konması: (1 − a)·x + a·ZED, ZED-geçerli piksellerde (0.0: kapalı)
        self.declare_parameter("pg_zed_agirlik", 0.0)
        # kenara duyarlı yayılma: süzgeç adımı gri kamera görüntüsü rehberli ağırlıklı rehberli süzgeç (pencere 2r+1)
        self.declare_parameter("pg_rehber", False)
        self.declare_parameter("pg_rehber_r", 4)
        self.declare_parameter("pg_rehber_eps", 0.001)
        # ZED ölçek düzeltmesi PG'den önce, girdi LiDAR piksellerine göre: kapali (tez) | tek | kutu (zed_olcek_duzelt)
        self.declare_parameter("pg_zed_olcek", "kapali")
        # LiDAR'ı kameraya nasıl düşürmeli: none (tez: kamera LiDAR'ın merkezinde) | tf (TF'teki kalibrasyon)
        self.declare_parameter("lidar_extrinsic", "none")
        self.declare_parameter("lidar_nearest", False)  # pikselde en yakın LiDAR noktası (tez: buluttaki ilk nokta)
        self.declare_parameter("pg_lpf_pad", 0)  # süzgeçten önce kenarlardan yansıtma payı, piksel (0: tez, sarma var)
        # bant her karede LiDAR'ın düştüğü alan olsun (tez: sabit kırpma payları; açıkken paylar yalnız yedek)
        self.declare_parameter("pg_auto_crop", False)
        # ZED'in ölçmediği ama iki LiDAR çizgisi arasında kalan pikselleri silme, PG'nin değerini yayınla
        self.declare_parameter("pg_fill_between", False)
        # aynı yüzey sınırı: üstteki ve alttaki çizgi en çok bu oranda farklı olabilir (0.2 = %20; negatif: sınır yok)
        self.declare_parameter("pg_fill_tau", 0.2)
        self.declare_parameter("lidar_ring_deg", 2.0)  # LiDAR'ın iki halkası arası açı (VLP-16: 2°)
        # görünürlük: LU'nun eski taramalarından, önünde en yeni taramanın ölçtüğü bir yüzey olan noktaları at
        self.declare_parameter("pg_visibility", False)
        self.declare_parameter("pg_visibility_tau", 0.2)  # nokta, önündeki yüzeyden en az bu oranda uzaksa atılır
        self.declare_parameter("lidar_raw_topic", "/velodyne_points")  # en yeni ham tarama (halka alanıyla)
        # PG'den sonra: ZED'in ölçmediği ve r px içinde girdi LiDAR pikseli olmayan yayın piksellerini sil
        self.declare_parameter("pg_bosluk_gecersiz", False)
        self.declare_parameter("pg_bosluk_r", 3)  # r, piksel (öklid uzaklığı)

        # ---- Read params ----
        self.ZED_DEPTH_TOPIC = self.get_parameter("zed_depth_topic").value
        self.ZED_CAMERA_INFO_TOPIC = self.get_parameter("zed_camera_info_topic").value
        self.ZED_RGB_TOPIC = self.get_parameter("zed_rgb_topic").value
        self.VLP_TOPIC = self.get_parameter("vlp_topic").value
        # self.ODOM_TOPIC = self.get_parameter("odom_topic").value

        self.VLP_DEPTH_TOPIC = self.get_parameter("vlp_depth_topic").value
        self.PG_DEPTH_TOPIC = self.get_parameter("pg_depth_topic").value
        self.PG_CAMERA_INFO_TOPIC = self.get_parameter("pg_camera_info_topic").value
        self.PG_RGB_TOPIC = self.get_parameter("pg_rgb_topic").value
        # self.PG_ODOM_TOPIC = self.get_parameter("pg_odom_topic").value
        self.PG_FUSED_PC_TOPIC = self.get_parameter("pg_fused_pc_topic").value
        self.ZED_PC_TOPIC = self.get_parameter("zed_pc_topic").value
        self.ZED_ORIGINAL_PC_TOPIC = self.get_parameter("zed_original_pc_topic").value
        self.VLP_FILTERED_PC_TOPIC = self.get_parameter("vlp_filtered_pc_topic").value
        self.VLP_DEBUG_PC_TOPIC = self.get_parameter("vlp_debug_pc_topic").value

        self.CURRENT_NCUTOFF = float(self.get_parameter("current_ncutoff").value)
        self.CURRENT_THRESHOLD = int(self.get_parameter("current_threshold").value)
        self.MORTAL_ROWS_TOP = int(self.get_parameter("mortal_rows_top").value)
        self.MORTAL_ROWS_BOTTOM = int(self.get_parameter("mortal_rows_bottom").value)
        self.MORTAL_COLUMNS_LEFT = int(self.get_parameter("mortal_columns_left").value)
        self.MORTAL_COLUMNS_RIGHT = int(self.get_parameter("mortal_columns_right").value)
        self.ZED_VLP_DIFF_MAX = float(self.get_parameter("zed_vlp_diff_max").value)

        self.FILTER_TYPE = str(self.get_parameter("filter_type").value)
        self.BUTTERWORTH_ORDER = int(self.get_parameter("butterworth_order").value)

        self.ZED_H_ANGLE = float(self.get_parameter("zed_h_angle").value)
        self.ZED_V_ANGLE = float(self.get_parameter("zed_v_angle").value)
        self.ZED_MAX = float(self.get_parameter("zed_max").value)
        self.ZED_MIN = float(self.get_parameter("zed_min").value)

        self.SYNTHETIC_DATA = bool(self.get_parameter("synthetic_data").value)
        self.PUBLISH_PC = bool(self.get_parameter("publish_pc").value)
        self.PUBLISH_AUX = bool(self.get_parameter("publish_aux").value)

        self.PG_FINAL_FORCE = bool(self.get_parameter("pg_final_force").value)
        self.PG_KEEP_LIDAR = bool(self.get_parameter("pg_keep_lidar").value)
        self.PG_HOLE_FILL = str(self.get_parameter("pg_hole_fill").value)
        if self.PG_HOLE_FILL not in ("inpaint", "lidar", "zed"):
            raise ValueError(f"pg_hole_fill: 'inpaint', 'lidar' ya da 'zed' olmalı, '{self.PG_HOLE_FILL}' verildi")
        self.PG_LPF_MASKELI = bool(self.get_parameter("pg_lpf_maskeli").value)
        self.PG_ZED_AGIRLIK = float(self.get_parameter("pg_zed_agirlik").value)
        if not 0.0 <= self.PG_ZED_AGIRLIK <= 1.0:
            raise ValueError(f"pg_zed_agirlik 0 ile 1 arasında olmalı, {self.PG_ZED_AGIRLIK} verildi")
        self.PG_REHBER = bool(self.get_parameter("pg_rehber").value)
        self.PG_REHBER_R = int(self.get_parameter("pg_rehber_r").value)
        self.PG_REHBER_EPS = float(self.get_parameter("pg_rehber_eps").value)
        self.PG_ZED_OLCEK = str(self.get_parameter("pg_zed_olcek").value)
        if self.PG_ZED_OLCEK not in ("kapali", "tek", "kutu"):
            raise ValueError(f"pg_zed_olcek: 'kapali', 'tek' ya da 'kutu' olmalı, '{self.PG_ZED_OLCEK}' verildi")
        self.zed_olcek_son = []
        self.LIDAR_EXTRINSIC = str(self.get_parameter("lidar_extrinsic").value)
        self.LIDAR_NEAREST = bool(self.get_parameter("lidar_nearest").value)
        self.PG_LPF_PAD = int(self.get_parameter("pg_lpf_pad").value)
        self.PG_AUTO_CROP = bool(self.get_parameter("pg_auto_crop").value)
        self.PG_FILL_BETWEEN = bool(self.get_parameter("pg_fill_between").value)
        tau = float(self.get_parameter("pg_fill_tau").value)
        self.PG_FILL_TAU = float("inf") if tau < 0 else tau
        self.LIDAR_RING_DEG = float(self.get_parameter("lidar_ring_deg").value)
        self.fill_heights = None   # ilk karede kamera bilgisinden hesaplanır
        self.PG_VISIBILITY = bool(self.get_parameter("pg_visibility").value)
        self.PG_VISIBILITY_TAU = float(self.get_parameter("pg_visibility_tau").value)
        self.LIDAR_RAW_TOPIC = str(self.get_parameter("lidar_raw_topic").value)
        self.raw_scans = {}            # görünürlük: son ham taramalar, başlık damgasına göre
        self.vis_stats = [0, 0, 0, 0]  # kare, en yeni taraması bulunamayan kare, toplam nokta, atılan nokta
        self.PG_BOSLUK_GECERSIZ = bool(self.get_parameter("pg_bosluk_gecersiz").value)
        self.PG_BOSLUK_R = int(self.get_parameter("pg_bosluk_r").value)
        self.bosluk_stats = [0, 0, 0]  # kare, silinen piksel, silmeden önceki yayın pikseli
        if self.PG_FILL_BETWEEN and self.PG_HOLE_FILL != "lidar":
            raise ValueError("pg_fill_between yalnız pg_hole_fill=lidar ile kullanılabilir (inpaint ZED'in ölçmediği "
                             "yeri ~0 m'den başlatıyor; bu değerler yayınlanmamalı)")
        if self.LIDAR_EXTRINSIC not in ("none", "tf"):
            raise ValueError(f"lidar_extrinsic: 'none' ya da 'tf' olmalı, '{self.LIDAR_EXTRINSIC}' verildi")

        # ---- Runtime state ----
        self.bridge = CvBridge()
        self.ZED_V = None
        self.ZED_H = None
        self.zed_depth_frame_id = None
        self.zed_depth_header = None

        self.cp_to_np_time_ms = 0.0
        self.pc_to_msg_time_ms = 0.0

        self.lpf_cache = LPFCache()

        # [pg-duzeltmeleri] LiDAR → kamera dönüşümü TF'ten bir kez alınır (sabit kalibrasyon)
        self.T_cam_lidar_cache = {}
        if self.LIDAR_EXTRINSIC == "tf":
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ---- CSV logging ----
        log_dir = os.path.expanduser("./logs")
        os.makedirs(log_dir, exist_ok=True)
        log_filename = os.path.join(log_dir, f"fusion_performance_{time.strftime('%Y%m%d_%H%M%S')}.csv")
        self.log_file = open(log_filename, "w", newline="")
        self.csv_writer = csv.writer(self.log_file)
        self.csv_writer.writerow(
            [
                "Timestamp",  # time.time(),
                "FrameNumber",  # self.frame_counter,

                "fusion_time_ms",  # fusion_time_ms,
                "zed_preproc_time_ms",  # zed_preproc_time_ms,
                "vlp_preproc_time_ms",  # vlp_preproc_time_ms,
                "msg_to_pts_time_ms",  # msg_to_pts_time_ms,
                "cart_to_pts_time_ms",  # cart_to_pts_time_ms,
                "remap_time_ms",  # remap_time_ms,
                "vlp_mean_time_ms",  # float(vlp_mean.get()) if hasattr(vlp_mean, "get") else float(vlp_mean),
                "scatter_time_ms",  # scatter_time_ms,

                "vlp_filtered_time_ms",  # vlp_filtered_time_ms,
                "sph_to_cart_pts_time_ms",  # sph_to_cart_pts_time_ms,
                "filtered_publish_time_ms",  # filtered_publish_time_ms,

                "zed_pc_time_ms",  # zed_pc_time_ms,
                "depth_to_cart_time_ms",  # depth_to_cart_time_ms,
                "pts_to_pc_time_ms",  # pts_to_pc_time_ms,
                "cp_to_np_time_ms",  # self.cp_to_np_time_ms,
                "pc_to_msg_time_ms",  # self.pc_to_msg_time_ms,
                "vlp_depth_time_ms",  # vlp_depth_time_ms,
                "pg_depth_time_ms",  # pg_depth_time_ms,
                "aux_time_ms",  # aux_time_ms,

                "TotalCallbackTime_ms",  # total_processing_time_ms,
                "ncutoff",  # self.CURRENT_NCUTOFF,
                "threshold",  # self.CURRENT_THRESHOLD,
            ]
        )

        # perf report
        self.processing_times = []
        self.frame_counter = 0
        self.last_report_time = time.time()
        self.report_interval_frames = 100
        self.report_interval_seconds = 5

        # xyz-only fields (for created clouds)
        self.xyz_fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]

        # ---- Publishers ----
        self.vlp_depth_p = self.create_publisher(Image, self.VLP_DEPTH_TOPIC, 50)
        self.pg_depth_p = self.create_publisher(Image, self.PG_DEPTH_TOPIC, 50)
        self.pg_camera_info_p = self.create_publisher(CameraInfo, self.PG_CAMERA_INFO_TOPIC, 50)
        self.pg_rgb_p = self.create_publisher(Image, self.PG_RGB_TOPIC, 50)
        # self.pg_odom_p = self.create_publisher(Odometry, self.PG_ODOM_TOPIC, 10)

        self.pg_fused_pc_p = self.create_publisher(PointCloud2, self.PG_FUSED_PC_TOPIC, 10)
        self.zed_pc_p = self.create_publisher(PointCloud2, self.ZED_PC_TOPIC, 10)
        self.zed_original_pc_p = self.create_publisher(PointCloud2, self.ZED_ORIGINAL_PC_TOPIC, 10)
        self.vlp_filtered_pc_p = self.create_publisher(PointCloud2, self.VLP_FILTERED_PC_TOPIC, 10)
        self.vlp_debug_pc_p = self.create_publisher(PointCloud2, self.VLP_DEBUG_PC_TOPIC, 10)

        # ---- message_filters subs + Approx sync ----
        self.depth_sub = message_filters.Subscriber(self, Image, self.ZED_DEPTH_TOPIC)
        self.vlp_sub = message_filters.Subscriber(self, PointCloud2, self.VLP_TOPIC)
        self.rgb_sub = message_filters.Subscriber(self, Image, self.ZED_RGB_TOPIC)
        self.cam_info_sub = message_filters.Subscriber(self, CameraInfo, self.ZED_CAMERA_INFO_TOPIC)
        # self.odom_sub = message_filters.Subscriber(self, Odometry, self.ODOM_TOPIC)

        self.get_logger().info(
            "Subscribing to topics:\n"
            f"{self.ZED_DEPTH_TOPIC}\n"
            f"{self.VLP_TOPIC}\n"
            f"{self.ZED_RGB_TOPIC}\n"
            f"{self.ZED_CAMERA_INFO_TOPIC}\n"
            # f"{self.ODOM_TOPIC}\n"
        )

        self.ats = message_filters.ApproximateTimeSynchronizer([
            self.depth_sub,
            self.vlp_sub,
            self.rgb_sub,
            self.cam_info_sub,
            # self.odom_sub
        ],
            queue_size=100,
            slop=float(self.get_parameter("sync_slop").value),  # [sfitc_tez değişikliği] orijinal: 0.01
            allow_headerless=False,
        )
        self.ats.registerCallback(self.synchronized_callback)
        if self.PG_VISIBILITY:
            # [pg-duzeltmeleri] LU bulutunun damgası en yeni ham taramanınki; ham hâli görünürlük için saklanır
            self.raw_sub = self.create_subscription(PointCloud2, self.LIDAR_RAW_TOPIC, self.raw_scan_callback, 30)
            self.get_logger().info(f"Görünürlük kontrolü açık: en yeni tarama {self.LIDAR_RAW_TOPIC}, "
                                   f"sınır %{100 * self.PG_VISIBILITY_TAU:.0f}")
        self.get_logger().info(f"pg_bosluk_gecersiz={self.PG_BOSLUK_GECERSIZ}, pg_bosluk_r={self.PG_BOSLUK_R}")
        self.get_logger().info(f"pg_hole_fill={self.PG_HOLE_FILL}, pg_lpf_maskeli={self.PG_LPF_MASKELI}, "
                               f"pg_zed_agirlik={self.PG_ZED_AGIRLIK}, pg_rehber={self.PG_REHBER} "
                               f"(r={self.PG_REHBER_R}, eps={self.PG_REHBER_EPS}), pg_zed_olcek={self.PG_ZED_OLCEK}")

    def raw_scan_callback(self, msg: PointCloud2):
        st = msg.header.stamp
        self.raw_scans[st.sec * 10**9 + st.nanosec] = msg
        while len(self.raw_scans) > 30:
            del self.raw_scans[min(self.raw_scans)]

    def destroy_node(self):
        try:
            self.get_logger().info("Shutting down sensor fusion node. Closing log file.")
            if hasattr(self, "log_file") and self.log_file and (not self.log_file.closed):
                self.log_file.flush()
                self.log_file.close()
        finally:
            super().destroy_node()

    def lookup_cam_lidar(self, lidar_frame, cam_frame):
        """[pg-duzeltmeleri] LiDAR çerçevesinden kamera optik çerçevesine dönüşüm (R, t); TF'te yoksa None."""
        key = (lidar_frame, cam_frame)
        if key not in self.T_cam_lidar_cache:
            try:
                tf = self.tf_buffer.lookup_transform(cam_frame, lidar_frame, Time())
            except tf2_ros.TransformException as e:
                self.get_logger().warning(f"TF yok ({lidar_frame} -> {cam_frame}), kare atlandı: {e}",
                                          throttle_duration_sec=5.0)
                return None
            q, tr = tf.transform.rotation, tf.transform.translation
            R_cl = quat_to_rot(q.x, q.y, q.z, q.w)
            t_cl = np.array([tr.x, tr.y, tr.z])
            self.T_cam_lidar_cache[key] = (cp.asarray(R_cl, dtype=cp.float32), cp.asarray(t_cl, dtype=cp.float32))
            self.get_logger().info(
                f"LiDAR -> kamera dönüşümü ({lidar_frame} -> {cam_frame}): "
                f"t = {np.round(t_cl, 4).tolist()}, R = {np.round(R_cl, 4).tolist()}"
            )
        return self.T_cam_lidar_cache[key]

    def cart_pts_to_pc_msg(self, cart_pts: cp.ndarray, header):
        self.cp_to_np_time_ms = 0.0
        self.pc_to_msg_time_ms = 0.0

        t0 = time.time()
        cart_pts_np = cart_pts.get()
        self.cp_to_np_time_ms = (time.time() - t0) * 1000.0

        t1 = time.time()
        msg = create_cloud_from_np(header, self.xyz_fields, cart_pts_np)
        self.pc_to_msg_time_ms = (time.time() - t1) * 1000.0
        return msg

    def synchronized_callback(
        self,
        zed_img_msg: Image,
        vlp_pc_msg: PointCloud2,
        pg_rgb_msg: Image,
        pg_camera_info_msg: CameraInfo,
        # pg_odom_msg: Odometry,
    ):
        self.get_logger().info("synchronized_callback")

        total_start_time = time.time()

        # lazy init: image size + frame_id
        if self.ZED_V is None or self.ZED_H is None:
            zed_init = cp.array(self.bridge.imgmsg_to_cv2(zed_img_msg, desired_encoding="32FC1"))
            self.ZED_V, self.ZED_H = zed_init.shape
            self.zed_depth_frame_id = zed_img_msg.header.frame_id
            self.zed_depth_header = zed_img_msg.header
            self.get_logger().info(f"Detected ZED Depth Frame ID: {self.zed_depth_frame_id}")
            del zed_init

        # %% VLP Preproc
        vlp_preproc_start_time = time.time()

        msg_to_pts_start_time = time.time()
        vlp_pts = msg2pts(vlp_pc_msg)
        msg_to_pts_time_ms = (time.time() - msg_to_pts_start_time) * 1000.0

        if self.PG_VISIBILITY:
            # [pg-duzeltmeleri] LU'nun eski taramalarından, LiDAR'ın şimdiki yerinden görünmeyen noktalar atılır
            st = vlp_pc_msg.header.stamp
            ref = self.raw_scans.get(st.sec * 10**9 + st.nanosec)
            ref_pts, ref_ring = msg2pts_ring(ref) if ref is not None else (None, None)
            self.vis_stats[0] += 1
            if ref_ring is None:
                self.vis_stats[1] += 1
                self.get_logger().warning("Görünürlük: bu bulutun en yeni ham taraması (halka alanıyla) yok, "
                                          "kare kontrolsüz", throttle_duration_sec=5.0)
            else:
                visible = visible_mask(vlp_pts, ref_pts, ref_ring, self.PG_VISIBILITY_TAU)
                self.vis_stats[2] += int(vlp_pts.shape[0])
                self.vis_stats[3] += int(vlp_pts.shape[0] - int(cp.count_nonzero(visible)))
                vlp_pts = vlp_pts[visible]
            if self.vis_stats[0] % 100 == 0:
                n, eksik, top, at = self.vis_stats
                self.get_logger().info(f"Görünürlük: {n} karede noktaların %{100 * at / max(top, 1):.1f}'i atıldı; "
                                       f"en yeni taraması bulunamayan kare {eksik}")

        cart_to_pts_start_time = time.time()
        vlp_sph_pts_raw = cart_to_sph_pts(vlp_pts[vlp_pts[:, 0] > 0])
        cart_to_pts_time_ms = (time.time() - cart_to_pts_start_time) * 1000.0

        remap_start_time = time.time()
        mask = (vlp_sph_pts_raw[:, 2] < self.ZED_H_ANGLE / 2) & (vlp_sph_pts_raw[:, 2] > -self.ZED_H_ANGLE / 2)
        vlp_sph_pts = vlp_sph_pts_raw[mask]
        remap_time_ms = (time.time() - remap_start_time) * 1000.0

        vlp_mean_start_time = time.time()
        vlp_mean = cp.mean(vlp_sph_pts[:, 0]) if len(vlp_sph_pts) > 0 else cp.float32(0.0)
        vlp_mean_time_ms = (time.time() - vlp_mean_start_time) * 1000.0

        T_cam_lidar = None
        if self.LIDAR_EXTRINSIC == "tf":
            T_cam_lidar = self.lookup_cam_lidar(vlp_pc_msg.header.frame_id, zed_img_msg.header.frame_id)
            if T_cam_lidar is None:
                return

        scatter_start_time = time.time()
        vlp_depth = cart_pts_to_depth_image(vlp_pts, pg_camera_info_msg, (self.ZED_V, self.ZED_H),
                                            T_cam_lidar=T_cam_lidar, nearest=self.LIDAR_NEAREST)
        scatter_time_ms = (time.time() - scatter_start_time) * 1000.0

        vlp_preproc_time_ms = (time.time() - vlp_preproc_start_time) * 1000.0

        # %% Publish filtered vlp point cloud
        vlp_filtered_start_time = time.time()
        sph_to_cart_pts_time_ms = 0.0
        filtered_publish_time_ms = 0.0

        if len(vlp_sph_pts) > 0 and self.PUBLISH_PC:
            sph_to_cart_pts_start_time = time.time()
            # vlp_filtered_cart_pts = sph_to_cart_pts(vlp_sph_pts.copy())
            # vlp_filtered_cart_pts_np = vlp_filtered_cart_pts.get()
            sph_to_cart_pts_time_ms = (time.time() - sph_to_cart_pts_start_time) * 1000.0

            filtered_publish_start_time = time.time()
            # header = vlp_pc_msg.header
            # header.frame_id = self.zed_depth_frame_id
            #
            # vlp_filtered_pc_msg = create_cloud_from_np(header, self.xyz_fields, vlp_filtered_cart_pts_np)
            # self.vlp_filtered_pc_p.publish(vlp_filtered_pc_msg)
            filtered_publish_time_ms = (time.time() - filtered_publish_start_time) * 1000.0

            self.get_logger().debug("vlp_filtered_pc_p.publish")

        vlp_filtered_time_ms = (time.time() - vlp_filtered_start_time) * 1000.0

        # %% ZED Preproc
        zed_preproc_start_time = time.time()

        zed_depth_original = cp.array(self.bridge.imgmsg_to_cv2(zed_img_msg, desired_encoding="32FC1"))

        # synthetic
        if self.SYNTHETIC_DATA:
            img_size = zed_depth_original.shape
            square_px = 100
            colors = (4, 6)
            rows, cols = cp.indices(img_size, dtype=cp.int32)
            checker = ((rows // square_px) ^ (cols // square_px)) & 1
            x = cp.where(checker, colors[1], colors[0]).astype(cp.float32)
            x -= 2
            zed_depth_original = x

        if self.PG_ZED_OLCEK != "kapali":
            zed_depth_original, olcek_bilgi = zed_olcek_duzelt(zed_depth_original, vlp_depth, self.PG_ZED_OLCEK, self.ZED_MAX)
            self.zed_olcek_son.append(olcek_bilgi["olcek"])
            if len(self.zed_olcek_son) == 100:
                o = np.array(self.zed_olcek_son)
                self.get_logger().info(f"ZED ölçeği (son 100 kare): medyan {np.median(o):.4f}, en az {o.min():.4f}, "
                                       f"en çok {o.max():.4f}; son kare {olcek_bilgi['n']} piksel, kutular {olcek_bilgi['kutu']}")
                self.zed_olcek_son = []

        zed_depth = zed_preproc(zed_depth_original, self.ZED_MAX)

        zed_preproc_time_ms = (time.time() - zed_preproc_start_time) * 1000.0

        # %% Sensor Fusion
        fusion_start_time = time.time()

        t, b = self.MORTAL_ROWS_TOP, self.MORTAL_ROWS_BOTTOM
        l, r = self.MORTAL_COLUMNS_LEFT, self.MORTAL_COLUMNS_RIGHT
        if self.PG_FILL_BETWEEN and self.fill_heights is None:
            k = pg_camera_info_msg.k
            self.fill_heights = ring_window_heights(self.ZED_H, float(k[0]), float(k[2]), self.LIDAR_RING_DEG)
            self.get_logger().info(
                f"Ara doldurma: pencere {self.fill_heights.min()}-{self.fill_heights.max()} x {FILL_WP} px, "
                f"sınır {'yok' if np.isinf(self.PG_FILL_TAU) else f'%{100 * self.PG_FILL_TAU:.0f}'}")
        if self.PG_AUTO_CROP:
            # [pg-duzeltmeleri] Kamera ile LiDAR aynı noktada olmadığı (paralaks) ve LU eski taramaları
            # biriktirdiği için LiDAR'ın görüntüdeki alanı kareden kareye değişiyor; sabit bant onu kesiyordu.
            t, b, l, r = lidar_crop(vlp_depth, (t, b, l, r))

        pg_depth_img, zed_depth_cropped, vlp_depth_cropped = fuse_depth(
            zed_depth_original,
            zed_depth,
            vlp_depth,
            (t, b, l, r),
            self.ZED_VLP_DIFF_MAX,
            self.lpf_cache,
            self.FILTER_TYPE,
            float(self.CURRENT_NCUTOFF),
            int(self.BUTTERWORTH_ORDER),
            int(self.CURRENT_THRESHOLD),
            self.get_logger(),
            final_force=self.PG_FINAL_FORCE,
            keep_lidar=self.PG_KEEP_LIDAR,
            hole_fill=self.PG_HOLE_FILL,
            lpf_pad=self.PG_LPF_PAD,
            fill_between=self.PG_FILL_BETWEEN,
            fill_tau=self.PG_FILL_TAU,
            fill_heights=self.fill_heights,
            lpf_maskeli=self.PG_LPF_MASKELI,
            zed_agirlik=self.PG_ZED_AGIRLIK,
            rehber=(cp.asarray(self.bridge.imgmsg_to_cv2(pg_rgb_msg, desired_encoding="mono8"), dtype=cp.float32) / 255.0)
            if self.PG_REHBER else None,
            rehber_r=self.PG_REHBER_R,
            rehber_eps=self.PG_REHBER_EPS,
        )

        if self.PG_BOSLUK_GECERSIZ:
            # [pg-duzeltmeleri] ZED'in ölçmediği ve yakınında (r px) girdi LiDAR'ı olmayan piksellerde PG'nin değeri
            # yalnız başlangıçtan ve süzgeçten gelir; bunlar yayından silinir. Varsayılan ayarda (pg_keep_lidar açık,
            # pg_fill_between kapalı) yayındaki ZED-geçersiz piksellerin hepsi LiDAR pikseli: hiçbir şey silinmez.
            sil = hole_invalid_mask(pg_depth_img, zed_depth_original, vlp_depth, self.PG_BOSLUK_R)
            self.bosluk_stats[0] += 1
            self.bosluk_stats[1] += int(cp.count_nonzero(sil))
            self.bosluk_stats[2] += int(cp.count_nonzero(cp.isfinite(pg_depth_img)))
            pg_depth_img[sil] = cp.nan
            if self.bosluk_stats[0] % 100 == 0:
                n, s, y = self.bosluk_stats
                self.get_logger().info(f"Boşluk geçersiz kılma (r = {self.PG_BOSLUK_R} px): son {n} karede yayın "
                                       f"piksellerinin %{100 * s / max(y, 1):.3f}'i silindi (kare başına {s / n:.0f})")
                self.bosluk_stats = [0, 0, 0]

        zed_depth = cp.pad(
            zed_depth_cropped,
            ((t, b), (l, r)),
            mode="constant",
            constant_values=cp.nan,
        )
        vlp_depth = cp.pad(
            vlp_depth_cropped,
            ((t, b), (l, r)),
            mode="constant",
            constant_values=cp.nan,
        )

        fusion_time_ms = (time.time() - fusion_start_time) * 1000.0

        self.processing_times.append(fusion_time_ms)
        self.frame_counter += 1

        # %% Convert fused depth to point clouds (optional)
        zed_pc_start_time = time.time()
        depth_to_cart_time_ms = 0.0
        pts_to_pc_time_ms = 0.0

        # In ROS2, CameraInfo fields are lower-case in Python: k, p, etc.
        # CameraInfo.k and .p are fixed-length arrays; don't use them directly in boolean context.
        k = np.asarray(pg_camera_info_msg.k, dtype=np.float64)
        p = np.asarray(pg_camera_info_msg.p, dtype=np.float64)
        cam_ok = (k.size == 9) and (p.size == 12) and (np.any(k != 0.0)) and (np.any(p != 0.0))

        if cam_ok and self.PUBLISH_PC:
            t0 = time.time()
            # fused_cart_pts = depth_to_cart_pts(pg_depth_img, camera_info_msg=pg_camera_info_msg)
            # zed_cart_pts = depth_to_cart_pts(zed_depth, camera_info_msg=pg_camera_info_msg)
            # zed_original_cart_pts = depth_to_cart_pts(zed_depth_original, camera_info_msg=pg_camera_info_msg)
            # vlp_cart_pts = depth_to_cart_pts(vlp_depth, camera_info_msg=pg_camera_info_msg)
            depth_to_cart_time_ms = (time.time() - t0) * 1000.0

            header = zed_img_msg.header
            header.frame_id = self.zed_depth_frame_id

            t1 = time.time()
            # pg_fused_pc_msg = self.cart_pts_to_pc_msg(fused_cart_pts, header)
            # zed_pc_msg = self.cart_pts_to_pc_msg(zed_cart_pts, header)
            # zed_original_pc_msg = self.cart_pts_to_pc_msg(zed_original_cart_pts, header)
            # vlp_pc_dbg_msg = self.cart_pts_to_pc_msg(vlp_cart_pts, header)
            pts_to_pc_time_ms = (time.time() - t1) * 1000.0

            # self.pg_fused_pc_p.publish(pg_fused_pc_msg)
            # self.zed_pc_p.publish(zed_pc_msg)
            # self.zed_original_pc_p.publish(zed_original_pc_msg)
            # self.vlp_debug_pc_p.publish(vlp_pc_dbg_msg)
            self.vlp_debug_pc_p.publish(vlp_pc_msg)
            self.get_logger().info("publish_pg")
        elif self.PUBLISH_PC and (not cam_ok):
            self.get_logger().warning("CameraInfo invalid/not ready (k/p all zeros); skipping fused point cloud publication.")

        zed_pc_time_ms = (time.time() - zed_pc_start_time) * 1000.0

        # %% Publish VLP depth image (optional)
        vlp_depth_start_time = time.time()
        if self.PUBLISH_AUX:
            vlp_depth_msg = self.bridge.cv2_to_imgmsg(vlp_depth.get(), encoding="32FC1")
            vlp_depth_msg.header.stamp = zed_img_msg.header.stamp
            vlp_depth_msg.header.frame_id = self.zed_depth_frame_id
            self.vlp_depth_p.publish(vlp_depth_msg)
        vlp_depth_time_ms = (time.time() - vlp_depth_start_time) * 1000.0
        # %% Publish PG depth image (always, like your ROS1)
        pg_depth_start_time = time.time()
        pg_depth_msg = self.bridge.cv2_to_imgmsg(pg_depth_img.get(), encoding="32FC1")
        # [sfitc_tez değişikliği] Orijinal: `pg_depth_msg.header = self.zed_depth_header`.
        # self.zed_depth_header yalnızca ilk karede atanıyordu; tüm çıktılar ilk karenin
        # zaman damgasını taşıyor ve RTAB-Map RGB ile eşleştiremiyordu. Her karede o karenin
        # ZED derinlik başlığı kullanılıyor.
        pg_depth_msg.header = zed_img_msg.header
        # pg_depth_msg.header.stamp = self.get_clock().now().to_msg()
        # pg_depth_msg.header.frame_id = self.zed_depth_frame_id
        self.pg_depth_p.publish(pg_depth_msg)
        pg_depth_time_ms = (time.time() - pg_depth_start_time) * 1000.0
        # %% Publish aux info
        aux_start_time = time.time()
        pg_rgb_msg.header.stamp = self.get_clock().now().to_msg()
        self.pg_rgb_p.publish(pg_rgb_msg)

        if self.PUBLISH_AUX:
            pg_rgb_msg.header.stamp = zed_img_msg.header.stamp
            pg_camera_info_msg.header.stamp = zed_img_msg.header.stamp
            # pg_odom_msg.header.stamp = zed_img_msg.header.stamp
            self.pg_camera_info_p.publish(pg_camera_info_msg)
            # self.pg_odom_p.publish(pg_odom_msg)
            # self.get_logger().info("pg_odom published")
        aux_time_ms = (time.time() - aux_start_time) * 1000.0

        total_processing_time_ms = (time.time() - total_start_time) * 1000.0

        # CSV row
        self.csv_writer.writerow(
            [
                time.time(),
                self.frame_counter,
                fusion_time_ms,
                zed_preproc_time_ms,
                vlp_preproc_time_ms,
                msg_to_pts_time_ms,
                cart_to_pts_time_ms,
                remap_time_ms,
                vlp_mean_time_ms,
                scatter_time_ms,
                vlp_filtered_time_ms,
                sph_to_cart_pts_time_ms,
                filtered_publish_time_ms,
                zed_pc_time_ms,
                depth_to_cart_time_ms,
                pts_to_pc_time_ms,
                self.cp_to_np_time_ms,
                self.pc_to_msg_time_ms,
                vlp_depth_time_ms,
                pg_depth_time_ms,
                aux_time_ms,
                total_processing_time_ms,
                self.CURRENT_NCUTOFF,
                self.CURRENT_THRESHOLD,
            ]
        )
        self.log_file.flush()

        # periodic report
        now = time.time()
        if self.frame_counter >= self.report_interval_frames or (
                now - self.last_report_time) >= self.report_interval_seconds:
            if self.processing_times:
                avg_fusion = sum(self.processing_times) / len(self.processing_times)
                self.get_logger().info(
                    f"--- Performance Report (Last {len(self.processing_times)} frames) ---\n"
                    f"  Parameters: ncutoff={self.CURRENT_NCUTOFF}, threshold={self.CURRENT_THRESHOLD}\n"
                    f"  Avg Fusion Time: {avg_fusion:.2f} ms\n"
                    f"  Max Fusion Time: {max(self.processing_times):.2f} ms\n"
                    f"  Min Fusion Time: {min(self.processing_times):.2f} ms\n"
                    f"  Estimated Fusion Frame Rate: {1000.0 / avg_fusion:.2f} Hz\n"
                    f"--------------------------------------------------"
                )
            self.processing_times = []
            self.frame_counter = 0
            self.last_report_time = now


def main():
    rclpy.init()
    node = SensorFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
