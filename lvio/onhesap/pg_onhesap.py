#!/usr/bin/env python3
"""Final yöntemin offline ön hesabı -> ROS1 bag (pg_claude container'ında, GPU):
  HARNESS_GPU=1 PG_BAG=/citrus/04_13D_Jackal python3 pg_onhesap.py <04|01> [--son S]
Kod ve ayarlar final yöntemin saklı halka derinlik testiyle aynı (scripts/pg_harness/final_h8.sh: faz1.py --varyant M_a25_i5
--girdi H10@ti --poz ti=<EKF TUM> --deskew ti --gorunurluk 0.2), halka saklanmadan:
  - birikim: ideal_lidar düğümünün fonksiyonlarıyla 10 tarama (tekerlek + Microstrain IMU EKF pozları, deskew, LiDAR ofseti),
    görünürlük denetimi tau 0.2 (pg.visible_mask), en yeni taramanın damga anındaki LiDAR çerçevesinde;
  - birleşik derinlik: maskeli PG (M_a25_i5 = pg_son: maskeli, ZED ağırlığı 0.25, 5 yineleme), girdi bu birikimin
    LiDAR görüntüsü; kare eşleme faz1.py'deki gibi (taramaya en yakın kare, <= 0.1 s), her ZED karesi.
Çıktı results/lvio/bag/<D>/onhesap.bag:
  /points_acc10  her tarama: birikmiş bulut, ring korunur, time = 0, intensity = 0 (birikim yalnız konum tutar); başlık damgası
                 taramanın damgası (birikimin çerçeve anı); en yeni taramanın noktaları önde (LVI-SAM menzil görüntüsünde hücre
                 başına ilk nokta kalır).
  /depth/fused   her işlenen kare: PG yayını, 16UC1 mm, 0 geçersiz, 20 m sınırı (ZED ile aynı); başlık damgası kare damgası.
Bag zamanı ilgili mesajın ROS2 alış zamanı. Kare başına süreler ve sayılar <çıktı>_kayit.npz."""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, "/app/scripts/pg_harness")
sys.path.insert(0, "/app/lvio/onhesap")
import faz1 as f1  # noqa: E402
import pg_harness as h  # noqa: E402
import ortak as o  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, PointCloud2  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
import sfitc.ideal_lidar as il  # noqa: E402

xp, pgm = h.xp, h.pgm
TAU = 0.2
VARYANT = "M_a25_i5"


def gorunur(lu):
    pts, rr, kk = lu.bulut(10)
    son = kk == 0
    gor = h.np_(pgm.visible_mask(xp.asarray(pts), xp.asarray(pts[son]), xp.asarray(rr[son].astype(np.int32)), TAU))
    pts, rr, kk = pts[gor], rr[gor], kk[gor]
    sira = np.argsort(-kk, kind="stable")
    return pts[sira], rr[sira].astype(np.uint16), float(1.0 - gor.mean())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dizi")
    ap.add_argument("--son", type=float, default=1e9)
    ap.add_argument("--cikti", default=None)
    ap.add_argument("--gizli", type=int, default=-1,
                    help="arama (saklı halka testi): halka %% 4 == gizli olan halkalar birikime girmez; varsayılan kapalı")
    ap.add_argument("--yalniz_fused", action="store_true", help="arama: /points_acc10 yazılmaz; varsayılan kapalı")
    ap.add_argument("--kare_adim", type=int, default=1, help="arama: her N. eşleşen kare işlenir; varsayılan 1")
    a = ap.parse_args()
    assert h.GPU and os.environ.get("PG_BAG") == o.DIZI[a.dizi], "HARNESS_GPU=1 ve PG_BAG=<dizinin bag'i> gerekli"
    cik = a.cikti or f"/app/results/lvio/bag/{a.dizi}/onhesap.bag"
    os.makedirs(os.path.dirname(cik), exist_ok=True)
    if os.path.exists(cik):
        os.remove(cik)
    b = o.Bag1(cik)
    kw = f1.varyant_coz(VARYANT)
    lu = f1.LUDeskew(10, il.PozTablosu(*il.tum_oku(o.EKF[a.dizi])))
    r = h.okuyucu()
    t0, _ = h.bag_zamani(r)
    P_canli = None
    while P_canli is None and r.has_next():
        tp, data, _ = r.read_next()
        if tp == h.T_VLP:
            m = deserialize_message(data, PointCloud2)
            P_canli = m.width * m.height
    r.seek(int(t0 * 1e9))
    n_tarama = 0                                   # faz1'deki kare koşulu (len(lu_c.halka) >= 10): en az 10 tarama görülmüş
    odom, dep, rgb, bekleyen, son_tarama = [], {}, {}, [], None
    CI = None
    birikim = {}                                    # en yeni tarama damgası -> (görünür noktalar) önbellek
    K = dict(kare=[], t=[], pg_ms=[], lidar_px=[], fused_px=[], tarama=[], acc_n=[], gor_atilan=[], acc_t=[])
    bas, no, ns = time.time(), 0, 0

    sayac = [0]

    def kare(s, dm, rm, tb_img):
        nonlocal no
        sayac[0] += 1
        if (sayac[0] - 1) % a.kare_adim:                # arama: --kare_adim
            return
        st_n = lu.halka[-1][0]
        pts = birikim[st_n][0]
        zed_raw = h.derinlik(dm)
        zx = xp.asarray(zed_raw)
        zpre = pgm.zed_preproc(zx, h.ZED_MAX)
        gx = xp.asarray(h.gri(rm), dtype=xp.float32) / 255.0
        vB = h.lidar_goruntu(pts, CI, f1.HW, "B")
        xp.cuda.Device().synchronize()
        t1 = time.time()
        yay, _, _, _ = f1.pg_kos(zx, zpre, vB, gx, kw)
        xp.cuda.Device().synchronize()
        K["pg_ms"].append(1000 * (time.time() - t1))
        mm = o.derinlik_mm(yay)
        b.yaz("/depth/fused", o.goruntu_msg(s, "camera", mm, "16UC1", no), tb_img)
        K["kare"].append(no); K["t"].append(s); K["tarama"].append(st_n)
        K["lidar_px"].append(int(np.isfinite(h.np_(vB)).sum())); K["fused_px"].append(int((mm > 0).sum()))
        no += 1

    while r.has_next():
        tp, data, tb = r.read_next()
        if (tb * 1e-9 - t0) > a.son:
            break
        if tp == h.T_ODOM:
            m = deserialize_message(data, Odometry)
            odom = (odom + [(h.damga(m.header), h.poz(m))])[-400:]
        elif tp == h.T_CI and CI is None:
            CI = deserialize_message(data, CameraInfo)
        elif tp in (h.T_DEP, h.T_RGB):
            m = deserialize_message(data, Image)
            s = h.damga(m.header)
            (dep if tp == h.T_DEP else rgb)[s] = (m, tb)
            if s in dep and s in rgb:
                (dm, t_d), (rm, t_r) = dep.pop(s), rgb.pop(s)
                bekleyen.append((s, dm, rm, max(t_d, t_r)))
            for d in (dep, rgb):
                for e in [e for e in d if e < s - 1.0]:
                    del d[e]
        elif tp == h.T_VLP:
            m = deserialize_message(data, PointCloud2)
            st = h.damga(m.header)
            if not odom:
                continue
            ps, rs = h.bulut(m, None, halka=True)
            if a.gizli >= 0:                        # arama: saklanan halkalar girdide yok
                k_ = np.asarray(rs) % 4 != a.gizli
                ps, rs = ps[k_], rs[k_]
            kalan = []
            for k in bekleyen:                      # faz1: önceki tarama kareye daha yakınsa (<= 0.1 s) onunla
                s = k[0]
                if st < s:
                    kalan.append(k)
                    continue
                if son_tarama is not None and abs(son_tarama - s) <= abs(st - s) and abs(son_tarama - s) <= 0.1 \
                        and n_tarama >= 10 and lu.halka and lu.halka[-1][0] in birikim:
                    kare(s, k[1], k[2], k[3])
                else:
                    kalan.append(k + ("bu",))
            bekleyen = [k for k in kalan if len(k) == 4]
            n_tarama += 1
            n0 = len(lu.halka)
            lu.ekle_d(st, ps, rs)
            if len(lu.halka) > n0 or (lu.halka and lu.halka[-1][0] == st):
                pts, rr, atilan = gorunur(lu)
                birikim = {st: (pts,)}
                if not a.yalniz_fused:
                    b.yaz("/points_acc10", o.bulut_msg(st, "velodyne", pts, np.zeros(len(pts), np.float32), rr,
                                                       np.zeros(len(pts), np.float32), ns), tb)
                K["acc_n"].append(len(pts)); K["gor_atilan"].append(atilan); K["acc_t"].append(st)
                ns += 1
            son_tarama = st
            for k in kalan:
                if len(k) == 5 and abs(st - k[0]) <= 0.1 and n_tarama >= 10 and lu.halka and lu.halka[-1][0] == st:
                    kare(k[0], k[1], k[2], k[3])
            if ns % 250 == 0:
                print(f"{ns} tarama, {no} kare, bag t = {st - t0:.0f} s, geçen {time.time() - bas:.0f} s, "
                      f"PG medyan {np.median(K['pg_ms'][-200:]) if K['pg_ms'] else 0:.1f} ms", flush=True)
    b.kapat()
    np.savez_compressed(cik.replace(".bag", "_kayit.npz"), **{k: np.array(v) for k, v in K.items()})
    print(f"bitti: {ns} birikim, {no} kare, {time.time() - bas:.0f} s; birikim nokta medyanı {np.median(K['acc_n']):.0f}, "
          f"görünürlükle atılan medyan %{100 * np.median(K['gor_atilan']):.1f}; PG medyan {np.median(K['pg_ms']):.1f} ms -> {cik}",
          flush=True)


if __name__ == "__main__":
    main()
