#!/usr/bin/env python3
"""Aşama 1: PG'nin (kamera derinliğiyle doldurulmuş) derinliği, LiDAR'ın ölçmediği yerde tek başına LiDAR'dan iyi mi?
H8 düzeneği (saklanan halkalar; odometri yok), adla verilen PG değişkenleriyle. Container'da, GPU önerilir (HARNESS_GPU=1).

- Kareler: her saniyenin ilk ZED karesi, --bas / --son aralığında (geliştirme yarısı: 0–643 s, sınama: 643 s–son).
- Saklama: ana her 4. halka (j = 0..3), ikincil tek halka (karede bir, sırayla). Kaynak: saklanan halkaların noktaları,
  kamera zamanına taşınmış, örtülüler çıkarılmış (h8_dogruluk.py ile aynı).
- Girdiler (--girdi): H10 (LU 10, canlı nokta sınırı), H10s (LU 10, sınırsız), H1s (LU 1, sınırsız), H1 (LU 1, canlı).
- Başvuru satırları (girdi başına): en yakın LiDAR pikseli ("tek başına LiDAR"), halkalar arası doğrusal (yalnız başvuru;
  PG'ye girdi değil), ZED (en son başvuru).
- Değişken adı "_" ile ayrılmış parçalar: ilk parça V0 (varsayılan PG) ya da M (maskeli süzgeç); aXX: pg_zed_agirlik XX/100;
  R<r>e<k>: pg_rehber, yarıçap r, eps 10^-k; cXX: kesim XX/100; iN: yineleme. Hepsinde PG_HOLE_FILL=lidar (varsayılan); maskeli
  süzgeçte boşluk başlangıcının ağırlığı 0.
- ORB (citrusfarm_odom.yaml ayarları, maske yok): halka saklanmamış gerçek girdiyle, noktaların derinliği geçerli payı
  (seyrek LiDAR görüntüsü: nokta pikselinde LiDAR var mı; PG yayını; ZED) ve RTAB-Map gibi derinlik maskesiyle çıkan nokta sayısı.
  PG yayınının geçerlilik maskesi değişkenden bağımsız (ZED-geçerli ∪ bant içi LiDAR): girdi başına ilk değişkenle bir kez.
Çıktı: <çıktı>.npz (kaynak başına satır) ve <çıktı>_kare.npz (kare başına ORB payları ve değişken süreleri).
Kullanım: faz1.py <çıktı.npz> --varyant V0,M,M_a50 --girdi H1s,H10 [--bas S] [--son S] [--adim 1]
"""
import argparse
import re
import time

import numpy as np

import pg_harness as h
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from nav_msgs.msg import Odometry

xp, pgm = h.xp, h.pgm
ndix = pgm.cupyx.scipy.ndimage
HW = (720, 1280)
AZ_ADIM = 0.2
GIRDI_TANIM = {"H10": (10, "canli"), "H10s": (10, "sinirsiz"), "H1s": (1, "sinirsiz"), "H1": (1, "canli")}
# Varsayılan kapalı ekler (LU aktarım denemesi): 'H<n>s' tekerlek odometrisiyle n tarama (sınırsız; n <= 10); 'H<n>@<ad>' --poz
# ad=TUM ile verilen pozlarla (ör. görsel odometri ya da EKF) n tarama, poz tarama zamanına ara değerle; --kare_ek ile kare başına
# girdi başına LiDAR pikseli ve gökyüzü pikseline düşen LiDAR pikseli payı (_kare.npz'de).
EK_LU = {}
EK_RGB = {}
KARE_EK = [False]
# Varsayılan kapalı (--gorunurluk TAU): her girdinin birikmiş bulutuna PG düğümünün görünürlük denetimi (sfitc/pg.py
# visible_mask, PG_VISIBILITY=true'nun eşi). Başvuru en yeni taramanın girdide olan halkaları (H8'de saklananlar hariç).
# Atılan nokta payı kare başına {gi}_gor_atilan (halka saklanmamış gerçek girdiyle; _kare.npz'de).
GOR_TAU = [None]
# Varsayılan kapalı (--deskew AD): H<n>@AD girdisinin taramaları final koşunun ideal_lidar düğümüyle aynı fonksiyonlarla
# (sfitc/ideal_lidar.py: nokta_zamanlari, dunyaya, lidara) taşınır: nokta başına zaman (damga kuralı 'son', 0.1 s dönüş),
# deskew, LiDAR'ın base_link'e göre ofseti (0.04, 0, 0.3787; düğümün varsayılanı), poz ara değeri PozTablosu (nlerp).
# Verilmezse H<n>@AD tarama başına tek pozla (LU gibi) taşınır.
DESKEW_TL = np.array([0.04, 0.0, 0.3787])


class LUDeskew(h.LU):
    """ideal_lidar düğümünün birikimi: son H taramanın dünya noktaları, en yeni taramanın damga anındaki LiDAR çerçevesinde."""

    def __init__(self, H, poz):
        super().__init__(H, None)
        self.poz = poz

    def ekle_d(self, st, pts, ring):
        import sfitc.ideal_lidar as il
        x = pts.astype(np.float64)
        tn = il.nokta_zamanlari(x, st, "son", 0.1)
        if not (self.poz.kapsar(tn.min()) and self.poz.kapsar(tn.max())):
            return                                                  # düğüm gibi: pozu olmayan tarama atlanır
        Xw = il.dunyaya(x, tn, self.poz, DESKEW_TL)
        R, p = self.poz.poz([st])
        self.halka.append((st, Xw, ring, R[0], p[0]))
        self.halka = self.halka[-max(self.H, 10):]

    def bulut(self, H=None, gizli=None):
        p, r, k = super().bulut(H, gizli)                           # (X - p_n) R_n
        return (p - DESKEW_TL).astype(np.float32), r, k              # lidara(): (X - p_n) R_n - t_lidar


def gorunurluk(pts, rr, kk):
    """bulut()'un (nokta, halka, yaş) çıktısı -> görünür noktalar ve atılan pay. GOR_TAU None ise dokunmaz."""
    if GOR_TAU[0] is None:
        return pts, np.nan
    son = kk == 0
    gor = h.np_(pgm.visible_mask(xp.asarray(pts), xp.asarray(pts[son]), xp.asarray(rr[son].astype(np.int32)), GOR_TAU[0]))
    return pts[gor], float(1.0 - gor.mean()) if len(gor) else np.nan


def girdi_coz(gi):
    if gi in GIRDI_TANIM:
        return GIRDI_TANIM[gi]
    m = re.fullmatch(r"H(\d+)s", gi)
    if m and 1 <= int(m.group(1)) <= 10:
        return int(m.group(1)), "sinirsiz"
    m = re.fullmatch(r"H(\d+)@([a-z0-9]+)", gi)
    if m and m.group(2) in EK_LU and 1 <= int(m.group(1)) <= 10:
        return int(m.group(1)), m.group(2)
    raise ValueError(f"bilinmeyen girdi {gi} (H<n>s ya da H<n>@<ad>; ad --poz ile verilmeli)")


def lu_sec(lu_ad, lu_c, lu_s):
    return lu_c if lu_ad == "canli" else (lu_s if lu_ad == "sinirsiz" else EK_LU[lu_ad][1])


def tum_poz(T, st):
    """TUM pozlarından (damga x y z qx qy qz qw) st anındaki poz: konum doğrusal, yönelim slerp; uçlarda sabit."""
    i = int(np.clip(np.searchsorted(T[:, 0], st), 1, len(T) - 1))
    a = float(np.clip((st - T[i - 1, 0]) / max(T[i, 0] - T[i - 1, 0], 1e-9), 0.0, 1.0))
    p = (1 - a) * T[i - 1, 1:4] + a * T[i, 1:4]
    q0, q1 = T[i - 1, 4:8] / np.linalg.norm(T[i - 1, 4:8]), T[i, 4:8] / np.linalg.norm(T[i, 4:8])
    c = float(np.dot(q0, q1))
    if c < 0:
        q1, c = -q1, -c
    if c > 0.9995:
        q = q0 + a * (q1 - q0)
    else:
        w = np.arccos(c)
        q = (np.sin((1 - a) * w) * q0 + np.sin(a * w) * q1) / np.sin(w)
    q = q / np.linalg.norm(q)
    return pgm.quat_to_rot(*q).astype(np.float32), p.astype(np.float32)


def renkli(m):
    k = {"bgra8": 4, "bgr8": 3, "rgba8": 4, "rgb8": 3}[m.encoding]
    im = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * k].reshape(m.height, m.width, k)
    d = {"bgra8": h.cv2.COLOR_BGRA2RGB, "bgr8": h.cv2.COLOR_BGR2RGB, "rgba8": h.cv2.COLOR_RGBA2RGB}
    return h.cv2.cvtColor(im, d[m.encoding]) if m.encoding in d else im.copy()


def gokyuzu(rgb):
    """Gökyüzü pikselleri (sunum A3 ile aynı tanım): mavi baskın ve parlak, üst 400 satır, açma 2, kenardan 3 px içerisi."""
    r, b = rgb[..., 0].astype(np.int32), rgb[..., 2].astype(np.int32)
    g = (b > r + 40) & (b > 110)
    g[400:] = False
    g = ndix.binary_opening(xp.asarray(g), iterations=2, brute_force=True)
    return h.np_(ndix.binary_erosion(g, iterations=3, brute_force=True)).astype(bool)
ORB_YALIN = h.cv2.ORB_create(2000, 2.0, 3, 19, 0, 2, h.cv2.ORB_HARRIS_SCORE, 31, 20)


def varyant_coz(ad):
    p = ad.split("_")
    if p[0] not in ("V0", "M"):
        raise ValueError(f"değişken adı V0 ya da M ile başlamalı: {ad}")
    kw = dict(maskeli=p[0] == "M")
    for t in p[1:]:
        if m := re.fullmatch(r"a(\d+)", t):
            kw["zed_agirlik"] = int(m.group(1)) / 100
        elif m := re.fullmatch(r"R(\d+)e(\d)", t):
            kw.update(rehber_r=int(m.group(1)), rehber_eps=10.0 ** -int(m.group(2)), _rehber=True)
        elif m := re.fullmatch(r"c(\d+)", t):
            kw["ncut"] = int(m.group(1)) / 100
        elif m := re.fullmatch(r"i(\d+)", t):
            kw["iterasyon"] = int(m.group(1))
        elif t in ("o1", "o2"):
            kw["_olcek"] = "tek" if t == "o1" else "kutu"     # pg_zed_olcek (varsayılan kapalı)
        else:
            raise ValueError(f"tanınmayan parça {t} ({ad})")
    return kw


def T4(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def izdusum(p):
    R, t = h.T_CAM_LIDAR
    c = p @ R.T + t
    return np.round(c[:, 0] * FX / c[:, 2] + CX).astype(np.int32), np.round(c[:, 1] * FY / c[:, 2] + CY).astype(np.int32), c[:, 2]


def icinde(u, v, z):
    return (u >= 0) & (u < HW[1]) & (v >= 0) & (v < HW[0]) & (z > 0) & np.isfinite(z)


def ara_kur(V):
    Vh = pgm._row_close(V, 2)
    L = xp.isfinite(Vh)
    rows = xp.arange(HW[0], dtype=xp.int32)[:, None]
    return h.np_(Vh), h.np_(pgm._running_max_down(xp.where(L, rows, -1))), h.np_(pgm._running_min_up(xp.where(L, rows, HW[0])))


def ara_oku(Vh, up, dn, u, v, en_cok=60):
    a, b = up[v, u], dn[v, u]
    ok = (a >= 0) & (b < HW[0]) & ((b - a) <= en_cok)
    a, b = np.clip(a, 0, HW[0] - 1), np.clip(b, 0, HW[0] - 1)
    da, db = Vh[a, u], Vh[b, u]
    w = np.where(b > a, (v - a) / np.maximum(b - a, 1), 0.0)
    return np.where(ok, da + (db - da) * w, np.nan).astype(np.float32)


def oku(A, u, v, ic=False):
    x = A[v, u]
    ok = np.isfinite(x) if ic else (np.isfinite(x) & (x > 0))
    return np.where(ok, x, np.nan).astype(np.float32)


def gecerli_pay(D, kx, ky):
    """noktaların (yuvarlanmış pikselinde) derinliği geçerli olan payı (RTAB-Map getDepth gibi, komşudan tahmin yok)"""
    if len(kx) == 0:
        return np.nan
    u = np.clip((kx + 0.5).astype(int), 0, HW[1] - 1)
    v = np.clip((ky + 0.5).astype(int), 0, HW[0] - 1)
    d = D[v, u]
    return float(np.mean(np.isfinite(d) & (d > 0)))


def pg_kos(zed_raw_x, zed_pre, vB, gri_x, kw):
    k = {a: b for a, b in kw.items() if not a.startswith("_")}
    if kw.get("_rehber"):
        k["rehber"] = gri_x
    if kw.get("_olcek"):
        # düğümdeki sırayla: ZED ölçek düzeltmesi (girdi LiDAR görüntüsüne göre), sonra zed_preproc
        zed_raw_x, _ = pgm.zed_olcek_duzelt(zed_raw_x, vB, kw["_olcek"], h.ZED_MAX)
        zed_pre = pgm.zed_preproc(zed_raw_x, h.ZED_MAX)
    return h.pg_calistir(zed_raw_x, zed_pre, vB, "B", "lidar", **k)


def kare_isle(no, s, zed_raw, g, tarama, lu_c, lu_s, odom_c, odom_s, girdiler, varyantlar, F):
    st, P_tam, R_tam, idx = tarama
    zed_raw_x = xp.asarray(zed_raw)
    zed_pre = pgm.zed_preproc(zed_raw_x, h.ZED_MAX)
    gri_x = xp.asarray(g, dtype=xp.float32) / 255.0
    zv = np.isfinite(zed_raw) & (zed_raw > 0)
    d_bos = h.np_(ndix.distance_transform_edt(xp.asarray(zv))).astype(np.float32)
    # ORB, maske yok (görüntünün kendi noktaları); kaynaklara 2 px yakınlık
    kps = ORB_YALIN.detect(g, None)
    kx = np.array([q.pt[0] for q in kps], np.float64)
    ky = np.array([q.pt[1] for q in kps], np.float64)
    m = np.zeros(HW, bool)
    if len(kx):
        m[np.clip((ky + 0.5).astype(int), 0, HW[0] - 1), np.clip((kx + 0.5).astype(int), 0, HW[1] - 1)] = True
    kp_yakin = h.np_(ndix.distance_transform_edt(xp.asarray(~m))) <= 2.0
    kare = dict(kare=no, t=s, orb_n=len(kx), orb_zed=gecerli_pay(zed_raw, kx, ky),
                orb_mask_zed=len(h.orb(g, zed_raw)[0]))
    gk = gokyuzu(EK_RGB["rgb"]) if KARE_EK[0] else None
    # gerçek girdi (halka saklanmamış): ORB payları ve RTAB-Map gibi maskeli nokta sayısı
    for gi in girdiler:
        H, lu_ad = girdi_coz(gi)
        pts, atilan = gorunurluk(*lu_sec(lu_ad, lu_c, lu_s).bulut(H))
        if GOR_TAU[0] is not None:
            kare[f"{gi}_gor_atilan"] = atilan
        vB = h.lidar_goruntu(pts, CI, HW, "B")
        vBn = h.np_(vB)
        if KARE_EK[0]:
            lp = np.isfinite(vBn)
            kare[f"{gi}_lidar_px"] = int(lp.sum())
            kare[f"{gi}_gok_payi"] = float(gk[lp].mean()) if lp.any() else np.nan
        kare[f"{gi}_orb_lidar"] = gecerli_pay(vBn, kx, ky)
        for mod in sorted({kw["_olcek"] for kw in varyantlar.values() if kw.get("_olcek")}):
            _, bilgi = pgm.zed_olcek_duzelt(zed_raw_x, vB, mod, h.ZED_MAX)   # gerçek girdiyle (halka saklanmamış)
            kare[f"{gi}_olcek_{mod}"] = bilgi["olcek"]
            kare[f"{gi}_olcek_n"] = bilgi["n"]
            if mod == "kutu":
                for j in range(len(pgm.ZED_OLCEK_KUTU) - 1):
                    kare[f"{gi}_olcek_kutu{j}"] = bilgi["kutu"][j] if bilgi["kutu"] is not None else np.nan
        kare[f"{gi}_orb_mask_lidar"] = len(h.orb(g, vBn)[0])
        # yayının geçerlilik maskesi değişkenden bağımsız (ZED-geçerli ∪ bant içi LiDAR): ilk değişkenle bir kez
        yay, _, _, _ = pg_kos(zed_raw_x, zed_pre, vB, gri_x, next(iter(varyantlar.values())))
        kare[f"{gi}_orb_pg"] = gecerli_pay(yay, kx, ky)
        kare[f"{gi}_orb_mask_pg"] = len(h.orb(g, yay)[0])
    # örtme z-tamponu, zaman düzeltmesi, kenar ızgarası (h8_dogruluk.py ile aynı)
    tum10, _, _ = lu_s.bulut(10)
    uu, vv, zz = izdusum(tum10)
    ic = icinde(uu, vv, zz)
    zb = np.full(HW, np.inf, np.float32)
    np.minimum.at(zb, (vv[ic], uu[ic]), zz[ic].astype(np.float32))
    zb7 = h.np_(ndix.minimum_filter(xp.asarray(zb), size=7))
    Tz = np.linalg.inv(T4(*odom_c) @ h.T_BASE_VLP) @ (T4(*odom_s) @ h.T_BASE_VLP)
    az = np.degrees(np.arctan2(P_tam[:, 1], P_tam[:, 0]))
    azb = ((az + 180.0) / AZ_ADIM).astype(np.int32) % int(360 / AZ_ADIM)
    _, _, zc_tam = izdusum(P_tam)
    kayit = []
    sure = {va: 0.0 for va in varyantlar}
    for dno, gizli_m in [(j, np.arange(16) % 4 == j) for j in range(4)] + [(4, np.arange(16) == (no % 16))]:
        gizli = np.flatnonzero(gizli_m)
        km = np.isin(R_tam, gizli)
        pk = P_tam[km]
        u0, v0, z0 = izdusum(pk)
        pz = pk @ Tz[:3, :3].T + Tz[:3, 3]
        u, v, z = izdusum(pz)
        ok = icinde(u, v, z) & icinde(u0, v0, z0)
        ok &= ~(zb7[np.clip(v0, 0, HW[0] - 1), np.clip(u0, 0, HW[1] - 1)] < 0.9 * z0)
        sec = np.flatnonzero(ok)
        if sec.size == 0:
            continue
        sec = sec[np.lexsort((z[sec], v[sec] * HW[1] + u[sec]))]
        _, ilk = np.unique(v[sec] * HW[1] + u[sec], return_index=True)
        sec = sec[ilk]
        u, v, z, z0 = u[sec], v[sec], z[sec], z0[sec]
        halka = R_tam[km][sec]
        grid = np.full((16, int(360 / AZ_ADIM)), np.nan, np.float32)
        gm = ~km
        np.fmin.at(grid, (R_tam[gm], azb[gm]), zc_tam[gm].astype(np.float32))
        a = azb[km][sec]
        komsu = []
        for dr in (-1, 1):
            rr = np.clip(halka + dr, 0, 15)
            var = (halka + dr >= 0) & (halka + dr <= 15) & ~np.isin(halka + dr, gizli)
            blok = np.stack([grid[rr, (a + da) % grid.shape[1]] for da in (-1, 0, 1)], axis=1)
            blok[~var] = np.nan
            komsu.append(blok)
        kb = np.concatenate(komsu, axis=1)
        iki = np.isfinite(komsu[0]).any(axis=1) & np.isfinite(komsu[1]).any(axis=1)
        with np.errstate(all="ignore"):
            fg, bg = np.nanmin(kb, axis=1), np.nanmax(kb, axis=1)
        r = dict(kare=np.full(sec.size, no, np.int32), t=np.full(sec.size, s, np.float64), duzen=np.full(sec.size, dno, np.int8),
                 halka=halka.astype(np.int8), u=u.astype(np.int16), v=v.astype(np.int16), z_ref=z.astype(np.float32),
                 zed_gecerli=zv[v, u], d_bos=d_bos[v, u],
                 kenar=np.where(~iki, 2, np.where(bg / fg - 1 > 0.2, 1, 0)).astype(np.int8), kp_yakin=kp_yakin[v, u],
                 zed=oku(zed_raw, u, v))
        for gi in girdiler:
            H, lu_ad = girdi_coz(gi)
            pts, _ = gorunurluk(*lu_sec(lu_ad, lu_c, lu_s).bulut(H, gizli=gizli))
            vB = h.lidar_goruntu(pts, CI, HW, "B")
            d_lid, (iv, iu) = ndix.distance_transform_edt(~xp.isfinite(vB), return_indices=True)
            d_lid, iv, iu = h.np_(d_lid), h.np_(iv), h.np_(iu)
            vBn = h.np_(vB)
            Vh, up, dn = ara_kur(vB)
            r[f"{gi}_nn"] = vBn[iv[v, u], iu[v, u]].astype(np.float32)
            r[f"{gi}_ara"] = ara_oku(Vh, up, dn, u, v)
            r[f"{gi}_d_lid"] = d_lid[v, u].astype(np.float32)
            for va, kw in varyantlar.items():
                xp.cuda.Device().synchronize() if h.GPU else None
                b = time.time()
                yay, _, icd, _ = pg_kos(zed_raw_x, zed_pre, vB, gri_x, kw)
                xp.cuda.Device().synchronize() if h.GPU else None
                sure[va] += time.time() - b
                r[f"{gi}_{va}"] = oku(yay, u, v)
                r[f"{gi}_{va}_ic"] = oku(icd, u, v, ic=True)
        kayit.append(r)
    nk = 5 * len(girdiler)
    for va in varyantlar:
        kare[f"sure_{va}_ms"] = 1000 * sure[va] / nk
    F.append(kare)
    return kayit


def main():
    global CI, FX, FY, CX, CY
    p = argparse.ArgumentParser()
    p.add_argument("cikti")
    p.add_argument("--varyant", required=True)
    p.add_argument("--girdi", default="H1s,H10")
    p.add_argument("--bas", type=float, default=0.0)
    p.add_argument("--son", type=float, default=1e9)
    p.add_argument("--adim", type=float, default=1.0)
    p.add_argument("--poz", action="append", default=[], help="ek poz kaynağı ad=TUM (girdi H<n>@ad için); varsayılan yok")
    p.add_argument("--kare_ek", action="store_true", help="kare başına LiDAR pikseli ve gökyüzü payı; varsayılan kapalı")
    p.add_argument("--deskew", action="append", default=[],
                   help="H<n>@AD girdisi ideal_lidar gibi (deskew, LiDAR ofseti) taşınır; AD --poz ile verilmeli; varsayılan yok")
    p.add_argument("--gorunurluk", type=float, default=None,
                   help="birikmiş buluta görünürlük denetimi, sınır tau (PG_VISIBILITY_TAU gibi, ör. 0.2); varsayılan kapalı")
    a = p.parse_args()
    if a.gorunurluk is not None:
        assert h.GPU, "--gorunurluk visible_mask'i (CuPy) kullanıyor: HARNESS_GPU=1 gerekli"
        GOR_TAU[0] = a.gorunurluk
    for pz in a.poz:
        ad, yol = pz.split("=", 1)
        T = np.loadtxt(yol, ndmin=2)
        T = T[np.argsort(T[:, 0], kind="stable")]
        T = T[~np.all(T[:, 1:4] == 0.0, axis=1)]
        if ad in a.deskew:
            import sfitc.ideal_lidar as il
            EK_LU[ad] = (None, LUDeskew(10, il.PozTablosu(*il.tum_oku(yol))))
        else:
            EK_LU[ad] = (T, h.LU(10, None))
    assert all(d in EK_LU for d in a.deskew), "--deskew AD için --poz AD=TUM gerekli"
    KARE_EK[0] = a.kare_ek
    varyantlar = {v: varyant_coz(v) for v in a.varyant.split(",")}
    girdiler = a.girdi.split(",")
    r = h.okuyucu()
    t0, sure = h.bag_zamani(r)
    P_canli = None
    while P_canli is None and r.has_next():
        tp, data, _ = r.read_next()
        if tp == h.T_VLP:
            m = deserialize_message(data, PointCloud2)
            P_canli = m.width * m.height
    print(f"{'GPU' if h.GPU else 'CPU'}; aralık {a.bas:.0f}–{min(a.son, sure):.0f} s; girdi {girdiler}; değişken {list(varyantlar)}",
          flush=True)
    r.seek(int((t0 + max(a.bas - 1.5, 0.0)) * 1e9))
    lu_c, lu_s = h.LU(10, P_canli), h.LU(10, None)
    taramalar, odom, dep, rgb, bekleyen = [], [], {}, {}, []
    CI = None
    alinan = set()
    kayit, F, no, bas = [], [], 0, time.time()
    while r.has_next():
        tp, data, tb = r.read_next()
        if tp == h.T_ODOM:
            m = deserialize_message(data, Odometry)
            odom = (odom + [(h.damga(m.header), h.poz(m))])[-400:]
        elif tp == h.T_CI and CI is None:
            CI = deserialize_message(data, CameraInfo)
            FX, FY, CX, CY = CI.k[0], CI.k[4], CI.k[2], CI.k[5]
        elif tp in (h.T_DEP, h.T_RGB):
            m = deserialize_message(data, Image)
            s = h.damga(m.header)
            (dep if tp == h.T_DEP else rgb)[s] = m
            if s in dep and s in rgb:
                k = int((s - t0) // a.adim)
                if k not in alinan and a.bas <= s - t0 < a.son:
                    alinan.add(k)
                    bekleyen.append((s, dep.pop(s), rgb.pop(s)))
                else:
                    dep.pop(s, None), rgb.pop(s, None)
            for d in (dep, rgb):
                for e in [e for e in d if e < s - 1.0]:
                    del d[e]
        elif tp == h.T_VLP:
            m = deserialize_message(data, PointCloud2)
            st = h.damga(m.header)
            if not odom:
                continue
            to = np.array([o[0] for o in odom])
            R, t = odom[int(np.argmin(np.abs(to - st)))][1]
            pc, rc = h.bulut(m, P_canli, halka=True)
            ps, rs = h.bulut(m, None, halka=True)
            kalan = []
            for (s, dm, rm) in bekleyen:
                if st < s:
                    kalan.append((s, dm, rm))
                    continue
                if taramalar and abs(taramalar[-1][0] - s) <= abs(st - s) and abs(taramalar[-1][0] - s) <= 0.1 \
                        and len(lu_c.halka) >= 10:
                    sec_t = taramalar[-1]
                    oc = odom[int(np.argmin(np.abs(to - s)))][1]
                    if KARE_EK[0]:
                        EK_RGB["rgb"] = renkli(rm)
                    kayit += kare_isle(no, s - t0, h.derinlik(dm), h.gri(rm), sec_t[:4], lu_c, lu_s, oc, sec_t[4], girdiler,
                                       varyantlar, F)
                    no += 1
                else:
                    kalan.append((s, dm, rm, "bu"))
            bekleyen = [k for k in kalan if len(k) == 3]
            lu_c.ekle(st, pc, rc, R, t)
            lu_s.ekle(st, ps, rs, R, t)
            for T_, lu_ in EK_LU.values():
                if isinstance(lu_, LUDeskew):
                    lu_.ekle_d(st, ps, rs)
                else:
                    lu_.ekle(st, ps, rs, *tum_poz(T_, st))
            taramalar = (taramalar + [(st, ps, rs, np.arange(len(ps)), (R, t))])[-2:]
            for k in kalan:
                if len(k) == 4 and abs(st - k[0]) <= 0.1 and len(lu_c.halka) >= 10:
                    oc = odom[int(np.argmin(np.abs(to - k[0])))][1]
                    if KARE_EK[0]:
                        EK_RGB["rgb"] = renkli(k[2])
                    kayit += kare_isle(no, k[0] - t0, h.derinlik(k[1]), h.gri(k[2]), taramalar[-1][:4], lu_c, lu_s, oc, (R, t),
                                       girdiler, varyantlar, F)
                    no += 1
            if no and no % 25 == 0 and no != getattr(main, "_son", -1):
                main._son = no
                print(f"{no} kare, bag t = {st - t0:.0f} s, geçen {time.time() - bas:.0f} s", flush=True)
            if st - t0 > a.son + 1:
                break
    out = {k: np.concatenate([d[k] for d in kayit]) for k in kayit[0]} if kayit else {}
    np.savez_compressed(a.cikti, **out)
    np.savez_compressed(a.cikti.replace(".npz", "_kare.npz"), **{k: np.array([d[k] for d in F]) for k in F[0]})
    print(f"bitti: {no} kare, {len(out.get('u', []))} kaynak, {time.time() - bas:.0f} s -> {a.cikti}", flush=True)


if __name__ == "__main__":
    main()
