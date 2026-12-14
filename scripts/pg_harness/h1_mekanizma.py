#!/usr/bin/env python3
"""H1 mekanizma ölçümü (çevrimdışı, koşu yok): 3. düzeltme (PG_HOLE_FILL) ORB noktalarının derinliğini nasıl değiştiriyor?
Container'da çalışır; harness: pg_harness.py (pg.py'nin fonksiyonları, düğümün ayarları; LU kopyası).
- Bag'den eşit aralıklı parçalar; her parçada LU (10 tarama, canlı P) ve PG düğümün fonksiyonlarıyla.
- İki bağlam: B = varsayılan (1, 2, 4–8 açık), A = tez (hepsi kapalı); ikisinde de yalnız hole_fill değişir (lidar / inpaint).
- ORB (RTAB-Map 0.23.14 ayarlarıyla) yayınlanan derinliğin maskesiyle; nokta derinliği util2d::getDepth gibi.
Çıktı: kayıt (npz): nokta başına ve piksel örneği başına değerler; özet: h1_mekanizma_ozet.py.
Kullanım: h1_mekanizma.py <çıktı.npz> [parça sayısı] [parçada kare] [kare adımı]
"""
import sys
import time

import numpy as np
import scipy.ndimage as ndi

import pg_harness as ph
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from nav_msgs.msg import Odometry

pgm = ph.pgm
assert not ph.GPU, "h1_mekanizma CPU (numpy) yolunu kullanır (kayıttaki sayılar onunla)"
ORNEK_PIKSEL = 4000
LU_H = 10


def baglam(ad, zed_raw, zed_pre, pts, ci, HW):
    vlp = ph.lidar_goruntu(pts, ci, HW, ad)
    sonuc = {}
    for hf in ("lidar", "inpaint"):
        yay, ilk, ic, crop = ph.pg_calistir(zed_raw, zed_pre, vlp, ad, hf)
        t, b, l, r = crop
        H, W = HW
        sonuc[hf] = (yay, ilk[t:H - b, l:W - r], ic[t:H - b, l:W - r], None)
    return vlp, crop, sonuc


def kare_olc(i, zed_raw, gri, pts, ci, rng, K, PX, F):
    H, W = zed_raw.shape
    zv = np.isfinite(zed_raw) & (zed_raw > 0)
    # ZED-geçerli pikselden en yakın ZED-geçersiz piksele uzaklık (geçersizde 0) ve o pikselin yeri
    d_bos, (bv, bu) = ndi.distance_transform_edt(zv, return_indices=True)
    # ZED-geçersiz pikselden en yakın geçerli piksel (ZED'in en yakın geçerli değeri)
    d_gec, (gv, gu) = ndi.distance_transform_edt(~zv, return_indices=True)
    zed_nn = zed_raw[gv, gu]
    zed_pre = pgm.zed_preproc(zed_raw, ph.ZED_MAX)
    # zed kolu: ZED maskesiyle ORB
    ornek = None
    zx, zy, _ = ph.orb(gri, zed_raw)
    _, zu, zvv = ph.get_depth(zed_raw, zx, zy)
    F.setdefault("zed_kp", []).append(len(zx))
    F.setdefault("zed_kp_2px", []).append(int((d_bos[zvv, zu] <= 2).sum()))
    for ad in ("B", "A"):
        vlp, (t, b, l, r), s = baglam(ad, zed_raw, zed_pre, pts, ci, (H, W))
        h, w = H - b - t, W - r - l
        lid = np.isfinite(vlp)
        d_lid = ndi.distance_transform_edt(~lid)
        yL, iL0, icL, vlpc = s["lidar"]
        yT, iT0, icT, _ = s["inpaint"]
        if ad == "B":
            ornek = (yL, yT, zed_raw, vlp)
        mL, mT = np.isfinite(yL) & (yL > 0), np.isfinite(yT) & (yT > 0)
        F.setdefault(ad + "_maske_ayni", []).append(bool((mL == mT).all()))
        F.setdefault(ad + "_bant", []).append((t, b, l, r))
        # yayın: ZED-geçersiz ama yayınlanan pikseller; bunlardan LiDAR'ı 3 px içinde olmayanlar (istenen seçeneğin hedefi)
        pub_zi = mL & ~zv
        F.setdefault(ad + "_yayin", []).append(int(mL.sum()))
        F.setdefault(ad + "_yayin_zedyok", []).append(int(pub_zi.sum()))
        F.setdefault(ad + "_yayin_zedyok_lidar", []).append(int((pub_zi & lid).sum()))
        F.setdefault(ad + "_yayin_zedyok_lidar3disi", []).append(int((pub_zi & (d_lid > 3)).sum()))
        # halka: ZED-geçerli, boşluğa <= 3 px, LiDAR'ı 3 px içinde olmayan yayın pikselleri
        F.setdefault(ad + "_halka3", []).append(int((mL & zv & (d_bos <= 3) & (d_lid > 3)).sum()))
        bant = np.zeros((H, W), bool)
        bant[t:t + h, l:l + w] = True
        F.setdefault(ad + "_bant_piksel", []).append(int(bant.sum()))
        F.setdefault(ad + "_bant_bosluk", []).append(int((bant & ~zv).sum()))
        F.setdefault(ad + "_maske_2px", []).append(int((mL & (d_bos <= 2)).sum()))
        # ORB (pg kolu: yayınlanan derinlik maske)
        x, y, okt = ph.orb(gri, yL)
        dL, u, v = ph.get_depth(yL, x, y)
        dT, _, _ = ph.get_depth(yT, x, y)
        dZ = zed_raw[v, u].astype(np.float64)
        dZ = np.where(zv[v, u], dZ, zed_nn[v, u])
        inb = bant[v, u]
        vb, ub = np.clip(v - t, 0, h - 1), np.clip(u - l, 0, w - 1)
        # en yakın ZED boşluğu (nokta geçersizse kendisi) ve oradaki başlangıç / iç PG değerleri (bant içindeyse)
        hv, hu = bv[v, u], bu[v, u]
        hin = (hv >= t) & (hv < t + h) & (hu >= l) & (hu < l + w)
        hvb, hub = np.clip(hv - t, 0, h - 1), np.clip(hu - l, 0, w - 1)
        K.setdefault(ad, []).append(dict(
            kare=np.full(len(x), i, np.int32), x=x.astype(np.float32), y=y.astype(np.float32), okt=okt,
            zed_gecerli=zv[v, u], d_bos=d_bos[v, u].astype(np.float32), bantta=inb, lidar=lid[v, u],
            d_lid=d_lid[v, u].astype(np.float32),
            dL=dL.astype(np.float32), dT=dT.astype(np.float32), dZ=dZ.astype(np.float32),
            icL=np.where(inb, icL[vb, ub], np.nan).astype(np.float32), icT=np.where(inb, icT[vb, ub], np.nan).astype(np.float32),
            h_ilkL=np.where(hin, iL0[hvb, hub], np.nan).astype(np.float32), h_ilkT=np.where(hin, iT0[hvb, hub], np.nan).astype(np.float32),
            h_icL=np.where(hin, icL[hvb, hub], np.nan).astype(np.float32), h_icT=np.where(hin, icT[hvb, hub], np.nan).astype(np.float32),
            h_lidar=lid[hv, hu], h_d_lid=d_lid[hv, hu].astype(np.float32)))
        # piksel örnekleri (bant içi): boşluklar ve ZED-geçerli yayın pikselleri
        zb, lb = zv[t:t + h, l:l + w], lid[t:t + h, l:l + w]
        bos = np.flatnonzero(~zb)
        bos = rng.choice(bos, min(ORNEK_PIKSEL, bos.size), replace=False) if bos.size else bos
        gec = np.flatnonzero(zb)
        gec = rng.choice(gec, min(ORNEK_PIKSEL, gec.size), replace=False) if gec.size else gec
        def al(a, idx):
            return a.reshape(-1)[idx].astype(np.float32)
        PX.setdefault(ad + "_bos", []).append(dict(
            kare=np.full(bos.size, i, np.int32), ilkL=al(iL0, bos), ilkT=al(iT0, bos), icL=al(icL, bos), icT=al(icT, bos),
            zed_nn=al(zed_nn[t:t + h, l:l + w], bos), d_gec=al(d_gec[t:t + h, l:l + w], bos),
            d_lid=al(d_lid[t:t + h, l:l + w], bos), lidar=lb.reshape(-1)[bos]))
        PX.setdefault(ad + "_gec", []).append(dict(
            kare=np.full(gec.size, i, np.int32), pL=al(yL[t:t + h, l:l + w], gec), pT=al(yT[t:t + h, l:l + w], gec),
            zed=al(zed_raw[t:t + h, l:l + w], gec), d_bos=al(d_bos[t:t + h, l:l + w], gec),
            d_lid=al(d_lid[t:t + h, l:l + w], gec)))
    return ornek if i % 50 == 0 else None


def main():
    cikti = sys.argv[1]
    n_parca = int(sys.argv[2]) if len(sys.argv) > 2 else 24
    n_kare = int(sys.argv[3]) if len(sys.argv) > 3 else 10
    adim = int(sys.argv[4]) if len(sys.argv) > 4 else 4
    print(f"T_cam_lidar t = {np.round(ph.T_CAM_LIDAR[1], 4).tolist()}  R = {np.round(ph.T_CAM_LIDAR[0], 4).tolist()}", flush=True)
    r = ph.okuyucu()
    t0, sure = ph.bag_zamani(r)
    P = None
    while r.has_next():
        tp, data, _ = r.read_next()
        if tp == ph.T_VLP:
            m = deserialize_message(data, PointCloud2)
            P = m.width * m.height
            break
    print(f"bag başı {t0:.3f}, süre {sure:.1f} s, LU P = {P}", flush=True)
    rng = np.random.default_rng(0)
    K, PX, F, ORN = {}, {}, {}, []
    ci = None
    i = 0
    bas = time.time()
    for k in range(n_parca):
        ts = t0 + 20.0 + k * (sure - 60.0) / max(n_parca - 1, 1)
        r.seek(int((ts - 1.5) * 1e9))
        vlp, odom, dep, rgb = [], [], {}, {}
        while r.has_next():
            tp, data, tb = r.read_next()
            if tb * 1e-9 > ts + n_kare * adim * 0.1 + 0.6:
                break
            if tp == ph.T_VLP:
                m = deserialize_message(data, PointCloud2)
                vlp.append((ph.damga(m.header), m))
            elif tp == ph.T_ODOM:
                m = deserialize_message(data, Odometry)
                odom.append((ph.damga(m.header), ph.poz(m)))
            elif tp == ph.T_DEP:
                m = deserialize_message(data, Image)
                dep[ph.damga(m.header)] = m
            elif tp == ph.T_RGB:
                m = deserialize_message(data, Image)
                rgb[ph.damga(m.header)] = m
            elif tp == ph.T_CI and ci is None:
                ci = deserialize_message(data, CameraInfo)
        if ci is None or len(vlp) < LU_H or not odom:
            print(f"parça {k}: eksik veri, atlandı", flush=True)
            continue
        # LU: tarama başına zamanca en yakın odometri; dünyada sakla, en yeninin çerçevesine geri getir
        to = np.array([a for a, _ in odom])
        dunya = []
        for st, m in vlp:
            R, tt = odom[int(np.argmin(np.abs(to - st)))][1]
            dunya.append((st, ph.bulut(m, P) @ R.T + tt, R, tt))
        ds = sorted(s for s in dep if s >= ts and s in rgb)[::adim][:n_kare]
        for s in ds:
            j = int(np.argmin([abs(a[0] - s) for a in dunya]))
            if abs(dunya[j][0] - s) > 0.1 or j < LU_H - 1:
                print(f"kare {s:.3f}: LU penceresi eksik, atlandı", flush=True)
                continue
            _, _, Rn, tn = dunya[j]
            pts = np.concatenate([d[1] for d in dunya[j - LU_H + 1:j + 1]]) - tn
            pts = (pts @ Rn).astype(np.float32)  # R_n^T (y - p_n)
            dm, rm = dep[s], rgb[s]
            zed_raw = ph.derinlik(dm)
            gri = ph.gri(rm)
            F.setdefault("damga", []).append(s)
            F.setdefault("lu_nokta", []).append(len(pts))
            F.setdefault("lu_dt", []).append(dunya[j][0] - s)
            o = kare_olc(i, zed_raw, gri, pts, ci, rng, K, PX, F)
            if o is not None:
                ORN.append((i, *o))
            i += 1
        print(f"parça {k + 1}/{n_parca}: t = {ts - t0:.0f} s, toplam kare {i}, geçen {time.time() - bas:.0f} s", flush=True)
    kay = {}
    for ad, lst in K.items():
        for alan in lst[0]:
            kay[f"kp_{ad}_{alan}"] = np.concatenate([d[alan] for d in lst])
    for ad, lst in PX.items():
        for alan in lst[0]:
            kay[f"px_{ad}_{alan}"] = np.concatenate([d[alan] for d in lst])
    for a, v in F.items():
        kay[f"f_{a}"] = np.array(v)
    np.savez_compressed(cikti, **kay)
    if ORN:
        np.savez_compressed(cikti.replace(".npz", "_ornek.npz"), **{f"{n}_{c}": a for (c, *arr) in ORN
                                                                     for n, a in zip(("yL", "yT", "zed", "vlp"), arr)})
    print(f"bitti: {i} kare, {time.time() - bas:.0f} s -> {cikti}", flush=True)


if __name__ == "__main__":
    main()
