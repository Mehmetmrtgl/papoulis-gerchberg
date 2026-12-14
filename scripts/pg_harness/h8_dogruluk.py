#!/usr/bin/env python3
"""H8: PG derinliği ZED derinliğinden doğru mu? Saklanan LiDAR halkalarıyla sınama (odometri yok, derinlik GT'si yerine
LiDAR'ın kendi ölçümü). Container'da çalışır; harness: pg_harness.py (pg.py'nin fonksiyonları, düğümün ayarları).

Her saniyenin ilk ZED karesi (~her 10. kare) alınır. LiDAR'ın halkalarının bir kısmı PG'nin girdisinden çıkarılır; PG
(ve öteki yöntemler) o boşluğu doldurur; çıkarılan halkaların noktaları (kaynak) ile karşılaştırılır.
- Düzenler: ana: halka % 4 == j (j = 0..3, her halka bir kez sınanır); ikincil: tek halka (karede bir, sırayla).
- Girdi: LU = 1 (yalnız o tarama; ana) ve LU = 10 (ikincil; gizli halkalar 10 taramanın hepsinden çıkarılır).
  Canlı LU tarama başına en çok P = (bag'in ilk taramasının boyu) nokta tutuyor, fazlasını (taramanın son dilimi) atıyor:
  'canlı' bu sınırla, 'sınırsız' sınırsız (LU = 1 ve LU = 10; LU'daki LU_MAX_NOKTA seçeneğinin karşılığı).
- Kaynak: o taramanın gizli halkaları; tekerlek odometrisiyle tarama zamanından kamera zamanına taşınır (z_ref; taşınmamış
  z_ham da yazılır); kameraya TF ile düşürülür; görüntü dışı ve örtülü olanlar çıkar (örtülü: son 10 taramanın bütün
  noktalarının z-tamponunda 3 px içinde %10'dan yakın bir nokta). Aynı piksele düşen kaynaklardan en yakını kalır.
- Yöntemler (kaynak pikselinde): PG tez (1–8 kapalı), PG varsayılan (1–8 açık, lidar başlangıcı), PG varsayılan ama tez
  başlangıcı (yalnız 3 kapalı), PG varsayılan + maskeli süzgeç (pg_lpf_maskeli), PG varsayılan + ZED başlangıcı
  (pg_hole_fill=zed); her biri yayın ve iç (silmeden önce); PG_BOSLUK_GECERSIZ (r = 3) yayına uygulanmış;
  ham ZED; zed_preproc; en yakın LiDAR pikseli (NN); sütunda üstteki ve alttaki LiDAR çizgisi arasında doğrusal (ARA).
- Etiketler: ZED-geçerli; en yakın ZED-geçersiz piksele uzaklık (d_bos, px; geçersizde 0); kenar (komşu halkalarda ±0.2° azimutta girdi noktaları: büyük/küçük − 1 > 0.2), düz, tek
  yanlı; ön/arka plan derinliği; girdi başına en yakın görünür LiDAR pikseline uzaklık (<girdi>_d_lid, px); pg ve zed kolunun ORB noktalarına 2 px içinde mi; taramanın atılan diliminde mi.
Çıktı: <çıktı>.npz (kaynak başına bir satır, yöntemler sütun); <çıktı>_ornek.npz (her 300. karenin gri görüntüsü,\nhata haritaları için). Kullanım:
  h8_dogruluk.py <çıktı.npz> [--bas S] [--son S] [--adim S] [--en-cok N]
"""
import argparse
import time

import numpy as np

import pg_harness as h
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from nav_msgs.msg import Odometry

xp, pgm = h.xp, h.pgm
ndix = pgm.cupyx.scipy.ndimage
HW = (720, 1280)
YONTEM = ["pg_tez", "pg_tez_ic", "pg_L", "pg_L_ic", "pg_T", "pg_T_ic", "pg_M", "pg_M_ic", "pg_Z", "pg_Z_ic", "pg_bosluk", "nn", "ara"]
GIRDI = [("H1", 1, "canli"), ("H1s", 1, "sinirsiz"), ("H10", 10, "canli"), ("H10s", 10, "sinirsiz")]
AZ_ADIM = 0.2  # derece (VLP-16, 10 Hz)
ORNEK = {}     # örnek hata haritaları için: kare no -> gri görüntü (her 300. kare)


def T4(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def izdusum(p):
    """LiDAR çerçevesindeki noktalar -> (u, v, z), cart_pts_to_depth_image gibi (TF, yuvarlama)."""
    R, t = h.T_CAM_LIDAR
    c = p @ R.T + t
    return np.round(c[:, 0] * FX / c[:, 2] + CX).astype(np.int32), np.round(c[:, 1] * FY / c[:, 2] + CY).astype(np.int32), c[:, 2]


def icinde(u, v, z):
    return (u >= 0) & (u < HW[1]) & (v >= 0) & (v < HW[0]) & (z > 0) & np.isfinite(z)


def ara_kur(V):
    """ARA için: satırda ±2 px kapatılmış LiDAR görüntüsü ve her pikselin sütunundaki en yakın üst/alt LiDAR satırı."""
    Vh = pgm._row_close(V, 2)
    L = xp.isfinite(Vh)
    rows = xp.arange(HW[0], dtype=xp.int32)[:, None]
    up = pgm._running_max_down(xp.where(L, rows, -1))
    dn = pgm._running_min_up(xp.where(L, rows, HW[0]))
    return h.np_(Vh), h.np_(up), h.np_(dn)


def ara_oku(Vh, up, dn, u, v, en_cok=60):
    a, b = up[v, u], dn[v, u]
    ok = (a >= 0) & (b < HW[0]) & ((b - a) <= en_cok)
    a, b = np.clip(a, 0, HW[0] - 1), np.clip(b, 0, HW[0] - 1)
    da, db = Vh[a, u], Vh[b, u]
    w = np.where(b > a, (v - a) / np.maximum(b - a, 1), 0.0)
    return np.where(ok, da + (db - da) * w, np.nan).astype(np.float32)


def oku(A, u, v, ic=False):
    """Yayın ve ZED: derinlik > 0 ve sonlu (RTAB-Map gibi). İç alan (ic=True): bütün sonlu değerler (tez başlangıcıyla
    boşlukta 0'a yakın ya da eksi çıkan değerler de tahmindir; dışarıda bırakılırsa o yöntem olduğundan iyi görünür)."""
    x = A[v, u]
    ok = np.isfinite(x) if ic else (np.isfinite(x) & (x > 0))
    return np.where(ok, x, np.nan).astype(np.float32)


def kare_isle(no, s, zed_raw, g, tarama, lu_c, lu_s, odom_c, odom_s):
    """tarama: (damga, tam noktalar, halkalar, nokta sırası); lu_c / lu_s: canlı / sınırsız LU (bu tarama en yenisi)."""
    st, P_tam, R_tam, idx = tarama
    if no % 300 == 0:
        ORNEK[no] = (s, g)
    zed_raw_x = xp.asarray(zed_raw)
    zed_pre = pgm.zed_preproc(zed_raw_x, h.ZED_MAX)
    zed_pre_np = h.np_(zed_pre)
    zv = np.isfinite(zed_raw) & (zed_raw > 0)
    d_bos = h.np_(ndix.distance_transform_edt(xp.asarray(zv))).astype(np.float32)  # en yakın ZED-geçersiz piksele (px)
    # ORB: pg kolu (canlı LU, 10 tarama, bütün halkalar, varsayılan PG) ve zed kolu
    canli10, _, _ = lu_c.bulut(10)
    yay, _, _, _ = h.pg_calistir(zed_raw_x, zed_pre, h.lidar_goruntu(canli10, CI, HW, "B"), "B", "lidar")
    kp = {}
    for ad, D in (("pg", yay), ("zed", zed_raw)):
        x, y, _ = h.orb(g, D)
        m = np.zeros(HW, bool)
        m[np.clip((y + 0.5).astype(int), 0, HW[0] - 1), np.clip((x + 0.5).astype(int), 0, HW[1] - 1)] = True
        kp[ad] = h.np_(ndix.distance_transform_edt(xp.asarray(~m))) <= 2.0
    # örtme z-tamponu: son 10 taramanın bütün noktaları (sınırsız), bu taramanın çerçevesinde
    tum10, _, _ = lu_s.bulut(10)
    uu, vv, zz = izdusum(tum10)
    ic = icinde(uu, vv, zz)
    zb = np.full(HW, np.inf, np.float32)
    np.minimum.at(zb, (vv[ic], uu[ic]), zz[ic].astype(np.float32))
    zb7 = h.np_(ndix.minimum_filter(xp.asarray(zb), size=7))
    # kaynakların zaman düzeltmesi: LiDAR(tarama zamanı) -> LiDAR(kamera zamanı), tekerlek odometrisiyle
    Tz = np.linalg.inv(T4(*odom_c) @ h.T_BASE_VLP) @ (T4(*odom_s) @ h.T_BASE_VLP)
    az = np.degrees(np.arctan2(P_tam[:, 1], P_tam[:, 0]))
    azb = ((az + 180.0) / AZ_ADIM).astype(np.int32) % int(360 / AZ_ADIM)
    _, _, zc_tam = izdusum(P_tam)
    kayit = []
    duzenler = [(j, np.arange(16) % 4 == j) for j in range(4)] + [(4, np.arange(16) == (no % 16))]
    for dno, gizli_m in duzenler:
        gizli = np.flatnonzero(gizli_m)
        km = np.isin(R_tam, gizli)
        # kaynaklar
        pk = P_tam[km]
        u0, v0, z0 = izdusum(pk)
        pz = pk @ Tz[:3, :3].T + Tz[:3, 3]
        u, v, z = izdusum(pz)
        ok = icinde(u, v, z) & icinde(u0, v0, z0)
        ok &= ~(zb7[np.clip(v0, 0, HW[0] - 1), np.clip(u0, 0, HW[1] - 1)] < 0.9 * z0)
        sec = np.flatnonzero(ok)
        if sec.size == 0:
            continue
        # aynı piksele düşenlerden en yakını
        sira = np.lexsort((z[sec], v[sec] * HW[1] + u[sec]))
        sec = sec[sira]
        _, ilk = np.unique(v[sec] * HW[1] + u[sec], return_index=True)
        sec = sec[ilk]
        u, v, z, z0 = u[sec], v[sec], z[sec], z0[sec]
        halka = R_tam[km][sec]
        # kenar: komşu halkalardaki görünür noktalar, ±1 azimut adımı (girdinin kendisi; yönteme bağlı değil)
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
        kenar = np.where(~iki, 2, np.where(bg / fg - 1 > 0.2, 1, 0)).astype(np.int8)
        r = dict(kare=np.full(sec.size, no, np.int32), t=np.full(sec.size, s, np.float64), duzen=np.full(sec.size, dno, np.int8),
                 halka=halka.astype(np.int8), u=u.astype(np.int16), v=v.astype(np.int16), z_ref=z.astype(np.float32),
                 z_ham=z0.astype(np.float32), zed_gecerli=zv[v, u], d_bos=d_bos[v, u], kenar=kenar, fg=fg.astype(np.float32),
                 bg=bg.astype(np.float32), kp_pg=kp["pg"][v, u], kp_zed=kp["zed"][v, u],
                 kesik=idx[km][sec] >= lu_c.P, zed=oku(zed_raw, u, v), zed_pre=zed_pre_np[v, u].astype(np.float32))
        for gad, H, lu_ad in GIRDI:
            pts, _, _ = (lu_c if lu_ad == "canli" else lu_s).bulut(H, gizli=gizli)
            vB = h.lidar_goruntu(pts, CI, HW, "B")
            vA = h.lidar_goruntu(pts, CI, HW, "A")
            yL, _, icL, _ = h.pg_calistir(zed_raw_x, zed_pre, vB, "B", "lidar")
            yT, _, icT, _ = h.pg_calistir(zed_raw_x, zed_pre, vB, "B", "inpaint")
            yA, _, icA, _ = h.pg_calistir(zed_raw_x, zed_pre, vA, "A", "inpaint")
            yM, _, icM, _ = h.pg_calistir(zed_raw_x, zed_pre, vB, "B", "lidar", maskeli=True)
            yZ, _, icZ, _ = h.pg_calistir(zed_raw_x, zed_pre, vB, "B", "zed")
            d_lid, (iv, iu) = ndix.distance_transform_edt(~xp.isfinite(vB), return_indices=True)
            d_lid, iv, iu = h.np_(d_lid), h.np_(iv), h.np_(iu)
            vBn = h.np_(vB)
            sil = ~zv & (d_lid > 3)            # PG_BOSLUK_GECERSIZ, r = 3: ZED-geçersiz ve 3 px içinde girdi LiDAR'ı yok
            yb = np.where(sil, np.nan, yL)
            Vh, up, dn = ara_kur(vB)
            for ad, A in (("pg_tez", yA), ("pg_tez_ic", icA), ("pg_L", yL), ("pg_L_ic", icL), ("pg_T", yT), ("pg_T_ic", icT),
                          ("pg_M", yM), ("pg_M_ic", icM), ("pg_Z", yZ), ("pg_Z_ic", icZ), ("pg_bosluk", yb)):
                r[f"{gad}_{ad}"] = oku(A, u, v, ic=ad.endswith("_ic"))
            r[f"{gad}_nn"] = vBn[iv[v, u], iu[v, u]].astype(np.float32)
            r[f"{gad}_d_lid"] = d_lid[v, u].astype(np.float32)
            r[f"{gad}_ara"] = ara_oku(Vh, up, dn, u, v)
            r[f"{gad}_bosluk_silinen"] = np.full(sec.size, int((sil & np.isfinite(yL)).sum()), np.int32)
        kayit.append(r)
    return kayit


def main():
    global CI, FX, FY, CX, CY
    p = argparse.ArgumentParser()
    p.add_argument("cikti")
    p.add_argument("--bas", type=float, default=0.0)
    p.add_argument("--son", type=float, default=1e9)
    p.add_argument("--adim", type=float, default=1.0)
    p.add_argument("--en-cok", type=int, default=0)
    a = p.parse_args()
    r = h.okuyucu()
    t0, sure = h.bag_zamani(r)
    P_canli = None
    while P_canli is None and r.has_next():
        tp, data, _ = r.read_next()
        if tp == h.T_VLP:
            m = deserialize_message(data, PointCloud2)
            P_canli = m.width * m.height
    print(f"{'GPU (cupy)' if h.GPU else 'CPU (numpy)'}; bag başı {t0:.3f}, süre {sure:.1f} s; canlı LU P = {P_canli}; "
          f"aralık {a.bas:.0f}–{min(a.son, sure):.0f} s, adım {a.adim} s", flush=True)
    r.seek(int((t0 + max(a.bas - 1.5, 0.0)) * 1e9))
    lu_c, lu_s = h.LU(10, P_canli), h.LU(10, None)
    taramalar, odom, dep, rgb, bekleyen = [], [], {}, {}, []
    CI = None
    alinan = set()
    kayit, no, bas = [], 0, time.time()
    while r.has_next():
        tp, data, tb = r.read_next()
        if tp == h.T_ODOM:
            m = deserialize_message(data, Odometry)
            odom.append((h.damga(m.header), h.poz(m)))
            odom = odom[-400:]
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
            to = np.array([o[0] for o in odom]) if odom else None
            if to is None:
                continue
            R, t = odom[int(np.argmin(np.abs(to - st)))][1]
            pc, rc = h.bulut(m, P_canli, halka=True)
            ps, rs = h.bulut(m, None, halka=True)
            # bekleyen kareler: en yakın tarama önceki mi bu mu? Önceki daha yakınsa LU'lar o haldeyken işlenir.
            kalan = []
            for (s, dm, rm) in bekleyen:
                if st < s:
                    kalan.append((s, dm, rm))
                    continue
                if taramalar and abs(taramalar[-1][0] - s) <= abs(st - s) and abs(taramalar[-1][0] - s) <= 0.1 \
                        and len(lu_c.halka) >= 10:
                    sec_t = taramalar[-1]
                    oc = odom[int(np.argmin(np.abs(to - s)))][1]
                    kayit += kare_isle(no, s - t0, h.derinlik(dm), h.gri(rm), sec_t[:4], lu_c, lu_s, oc, sec_t[4])
                    no += 1
                else:
                    kalan.append((s, dm, rm, "bu"))
            bekleyen = [k for k in kalan if len(k) == 3]
            lu_c.ekle(st, pc, rc, R, t)
            lu_s.ekle(st, ps, rs, R, t)
            idx = np.arange(len(ps))
            taramalar = (taramalar + [(st, ps, rs, idx, (R, t))])[-2:]
            for k in kalan:
                if len(k) == 4 and abs(st - k[0]) <= 0.1 and len(lu_c.halka) >= 10:
                    oc = odom[int(np.argmin(np.abs(to - k[0])))][1]
                    kayit += kare_isle(no, k[0] - t0, h.derinlik(k[1]), h.gri(k[2]), taramalar[-1][:4], lu_c, lu_s, oc, (R, t))
                    no += 1
            if no and no % 20 == 0 and no != getattr(main, "_son", -1):
                main._son = no
                print(f"{no} kare, bag t = {st - t0:.0f} s, geçen {time.time() - bas:.0f} s", flush=True)
            if (a.en_cok and no >= a.en_cok) or st - t0 > a.son + 1:
                break
    out = {k: np.concatenate([d[k] for d in kayit]) for k in kayit[0]} if kayit else {}
    np.savez_compressed(a.cikti, **out)
    if ORNEK:
        np.savez_compressed(a.cikti.replace(".npz", "_ornek.npz"),
                            **{f"gri_{k}": v[1] for k, v in ORNEK.items()}, **{f"t_{k}": np.float64(v[0]) for k, v in ORNEK.items()})
    print(f"bitti: {no} kare, {len(out.get('u', []))} kaynak, {time.time() - bas:.0f} s -> {a.cikti}", flush=True)


if __name__ == "__main__":
    main()
