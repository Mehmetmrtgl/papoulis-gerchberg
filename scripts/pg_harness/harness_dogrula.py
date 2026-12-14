#!/usr/bin/env python3
"""pg_harness denetimi: düğümün canlı çıktısına karşı (kayıt: results/lidar_olcum/pgduzeltme/kayit, 2026-12-09, commit
219596c, 1–8 açık; bag'in 40–100. saniyeleri). İki denetim:
1. PG: kayıttaki ZED derinliği + kayıttaki LU bulutu (/cumulative_origin_point_cloud) -> pg_harness.py'nin çağırdığı pg.py
   fonksiyonları (bugünkü kod, varsayılan 1–8 ayarı) -> kayıttaki /islam/pg_depth ile piksel piksel fark.
   Düğüm ZED karesini ApproximateTime ile bir LU bulutuyla eşledi; hangisi olduğu kayıtta yok: damgaca en yakın iki
   bulut denenir, farkı en küçük olan yazılır.
2. LU: kayıttaki /velodyne_points + /jackal_velocity_controller/odom -> pg_harness.py'deki LU kopyası -> kayıttaki LU bulutu.
Kullanım: harness_dogrula.py [kare sayısı] [gpu]   (gpu: cupy ile, düğümün kendi aritmetiği; yoksa numpy)
"""
import os
import sys

GPU = len(sys.argv) > 2 and sys.argv[2] == "gpu"
os.environ["HARNESS_GPU"] = "1" if GPU else "0"
import numpy as np  # noqa: E402
import pg_harness as _o  # noqa: E402

pgm, cp = _o.pgm, _o.xp
import rosbag2_py  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, PointCloud2  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402

KAYIT = os.path.join(_o.KOK, "results/lidar_olcum/pgduzeltme/kayit")


def oku(n):
    """Kaydı bir kez baştan sona okur; görüntüleri ve LU bulutlarını yalnız seçilen anların çevresinde çözer.
    Seçilen anlar: kaydın 5. saniyesinden sonuna 5 s kalana dek eşit aralıklı n an; her anın ardından gelen ilk PG karesi."""
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=KAYIT, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    meta = r.get_metadata()
    t0 = meta.starting_time.timestamp() if hasattr(meta.starting_time, "timestamp") else meta.starting_time.nanoseconds / 1e9
    sure = meta.duration.total_seconds() if hasattr(meta.duration, "total_seconds") else meta.duration.nanoseconds / 1e9
    hedef = list(t0 + 5 + np.arange(n) * (sure - 10) / max(n - 1, 1))
    yakin = lambda tb, a, b: any(h + a <= tb <= h + b for h in hedef)  # noqa: E731
    dep, pgd, lu, vlp, odom, ci = {}, {}, {}, [], [], None
    alinan = set()
    k_vlp = 0
    lu_iste = set()
    while r.has_next():
        tp, data, tb = r.read_next()
        tb *= 1e-9
        if tp == "/islam/pg_depth":
            h = next((h for h in hedef if h <= tb and h not in alinan), None)
            if h is not None:
                alinan.add(h)
                m = deserialize_message(data, Image); pgd[_o.damga(m.header)] = m
        elif tp == "/zed2i/zed_node/depth/depth_registered" and yakin(tb, -1.0, 1.0):
            m = deserialize_message(data, Image); dep[_o.damga(m.header)] = m
        elif tp == "/cumulative_origin_point_cloud":
            if yakin(tb, -1.0, 1.0):
                m = deserialize_message(data, PointCloud2); lu[_o.damga(m.header)] = m
            elif lu_iste:
                m = deserialize_message(data, PointCloud2)
                if _o.damga(m.header) in lu_iste:
                    lu[_o.damga(m.header)] = m
        elif tp == "/velodyne_points":
            m = deserialize_message(data, PointCloud2)
            vlp.append((_o.damga(m.header), m.width * m.height, _o.bulut(m)))
            if k_vlp >= 9 and k_vlp % 60 == 0:
                lu_iste.add(_o.damga(m.header))
            k_vlp += 1
        elif tp == "/jackal_velocity_controller/odom":
            m = deserialize_message(data, Odometry); odom.append((_o.damga(m.header), _o.poz(m)))
        elif tp == "/zed2i/zed_node/depth/camera_info" and ci is None:
            ci = deserialize_message(data, CameraInfo)
    return dep, pgd, lu, vlp, odom, ci, lu_iste


def goruntu(m):
    return np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[:, :m.width].copy()


def pg_hesap(zed_raw, pts):
    z = cp.asarray(zed_raw)
    p = cp.asarray(pts)
    T = (cp.asarray(_o.T_CAM_LIDAR[0]), cp.asarray(_o.T_CAM_LIDAR[1]))
    vlp = pgm.cart_pts_to_depth_image(p, CI, z.shape, T_cam_lidar=T, nearest=True)
    crop = pgm.lidar_crop(vlp, (167, 213, 47, 7))
    pre = pgm.zed_preproc(z, _o.ZED_MAX)
    yay, _, _ = pgm.fuse_depth(z, pre, vlp, crop, _o.DIFF_MAX, pgm.LPFCache(), "gaussian", _o.NCUT, 3, _o.ITER, _o.Log(),
                               final_force=True, keep_lidar=True, hole_fill="lidar", lpf_pad=32, fill_between=False)
    return _o.np_(yay)


def main():
    global CI
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 8
    dep, pgd, lu, vlp, odom, CI, lu_iste = oku(n)
    print(f"kayıt: {len(dep)} ZED, {len(pgd)} PG, {len(lu)} LU, {len(vlp)} tarama, {len(odom)} odometri; "
          f"{'cupy (GPU)' if GPU else 'numpy (CPU)'}", flush=True)
    damgalar = sorted(pgd)
    sec = [s for s in damgalar if s in dep]
    lus = np.array(sorted(lu))
    eniyi_hepsi = []
    for s in sec:
        zed_raw = goruntu(dep[s])
        canli = goruntu(pgd[s])
        aday = lus[np.argsort(np.abs(lus - s))[:2]]
        sonuc = []
        for a in aday:
            pts = _o.bulut(lu[a])
            yay = pg_hesap(zed_raw, pts)
            ayni_nan = np.array_equal(np.isfinite(yay), np.isfinite(canli))
            ik = np.isfinite(yay) & np.isfinite(canli)
            ad = np.abs(yay[ik] - canli[ik])
            fark = float(np.max(ad)) if ik.any() else float("nan")
            sonuc.append((fark, a, ayni_nan, int(np.isfinite(canli).sum()), int((np.isfinite(yay) != np.isfinite(canli)).sum()),
                          float(np.mean(ad > 0.01)), float(np.percentile(ad, 99.9)), float(np.median(ad))))
        f, a, an, ng, nd, p1, p999, md = min(sonuc, key=lambda x: (not x[2], x[0]))
        eniyi_hepsi.append(f)
        print(f"kare {s - damgalar[0]:6.2f} s: LU bulutu {1000 * (a - s):+5.0f} ms | geçerli piksel deseni aynı: {an} "
              f"(farklı {nd}) | geçerli piksel {ng} | en büyük |fark| {f:.3g} m, |fark|>1 cm %{100 * p1:.3f}, p99.9 {p999:.2g} m, medyan {md:.2g} m"
              + "".join(f"  [öteki aday {1000 * (b - s):+.0f} ms: {g:.3g} m]" for g, b, *_ in sonuc if b != a), flush=True)
    print(f"PG: {len(sec)} kare, en büyük |fark| {max(eniyi_hepsi):.3g} m")

    # LU kopyası
    P = vlp[0][1]  # canlı düğümde P ilk taramanın boyu; kayıt bag'in 40. saniyesinden başlıyor (P'yi aşan tarama yoksa etkisiz)
    to = np.array([a for a, _ in odom])
    dunya = []
    farklar = []
    for k, (st, nin, p) in enumerate(vlp):
        R, t = odom[int(np.argmin(np.abs(to - st)))][1]
        dunya.append((st, p[:P] @ R.T + t, R, t))
        if st in lu_iste and st in lu:
            Rn, tn = R, t
            benim = ((np.concatenate([d[1] for d in dunya[k - 9:k + 1]]) - tn) @ Rn).astype(np.float32)
            canli = _o.bulut(lu[st])
            if benim.shape == canli.shape:
                farklar.append(float(np.max(np.abs(benim - canli))))
                print(f"LU tarama {k}: nokta {len(benim)} = {len(canli)}, en büyük |fark| {farklar[-1]:.3g} m")
            else:
                print(f"LU tarama {k}: nokta sayısı farklı: kopya {len(benim)}, canlı {len(canli)}")
    if farklar:
        print(f"LU: {len(farklar)} bulut, en büyük |fark| {max(farklar):.3g} m")


if __name__ == "__main__":
    main()
