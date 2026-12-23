#!/usr/bin/env python3
"""İdeal LiDAR bulutunun tutarlılık denetimi (çevrimdışı; LiDAR gerçek değer değil, yalnız tutarlılık).

İki adım:
  cikar  (container, rosbag2_py): kayıttan ardışık ham taramaları (ateşleme sırasında x, y, z) birkaç pencerede npz'e yazar.
  denetle (host, scipy): her k için k − 4. taramayı (ve isteğe bağlı k − 1) şimdiki taramaya farklı poz kaynaklarıyla
         taşır ve şimdiki taramaya en yakın komşu uzaklığını ölçer. Kaynaklar: ref_C (+ deskew), ref_A (+ deskew),
         teker (+ deskew), teker deskew'süz (LU'nun yaptığı), ref_C deskew'süz. Aynı nokta örnekleme aralığı her kaynakta
         aynı olduğu için yalnız kaynaklar arası fark anlamlı.

Kullanım:
  docker exec pg_claude bash -lc 'python3 -I /app/scripts/ref_poz/ideal_denetim.py cikar --bag /citrus/04_13D_Jackal \
      --pencereler 100 300 500 --sure 20 --cikti /app/results/ref_poz/04/taramalar.npz'
  python3 scripts/ref_poz/ideal_denetim.py denetle --taramalar results/ref_poz/04/taramalar.npz --dizin results/ref_poz/04
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../ros_ws/src/sfitc/sfitc"))


def cikar(a):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    import yaml
    depo = yaml.safe_load(open(os.path.join(a.bag, "metadata.yaml")))["rosbag2_bagfile_information"]
    t0_bag = depo["starting_time"]["nanoseconds_since_epoch"] * 1e-9
    out = {}
    for w in a.pencereler:
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
        r.set_filter(rosbag2_py.StorageFilter(topics=["/velodyne_points"]))
        r.seek(int((t0_bag + w) * 1e9))
        n = 0
        while r.has_next():
            _, d, tk = r.read_next()
            if tk * 1e-9 > t0_bag + w + a.sure:
                break
            m = deserialize_message(d, PointCloud2)
            f = {x.name: x.offset for x in m.fields}
            dt = np.dtype({"names": ["x", "y", "z", "ring"], "formats": ["<f4", "<f4", "<f4", "<u2"],
                           "offsets": [f["x"], f["y"], f["z"], f["ring"]], "itemsize": m.point_step})
            arr = np.frombuffer(m.data, dtype=dt, count=m.width * m.height)
            p = np.stack([arr["x"], arr["y"], arr["z"]], 1)
            ok = np.isfinite(p).all(1)
            st = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
            out[f"w{w}_{n:04d}"] = p[ok].astype(np.float32)
            out[f"w{w}_{n:04d}_ring"] = arr["ring"][ok]
            out[f"w{w}_{n:04d}_t"] = np.array([st])
            n += 1
        print(f"pencere {w}: {n} tarama", flush=True)
    np.savez_compressed(a.cikti, **out)


def denetle(a):
    from scipy.spatial import cKDTree
    import ideal_lidar as il
    D = np.load(a.taramalar)
    anahtar = sorted(k for k in D.files if not k.endswith(("_t", "_ring")))
    tl = np.array([0.04, 0.0, 0.3787])
    kaynak = {}
    for ad, dosya in (("ref_C", "ref_C.tum"), ("ref_A", "ref_A.tum"), ("teker", "teker.tum")):
        kaynak[ad] = il.PozTablosu(*il.tum_oku(os.path.join(a.dizin, dosya)))
    secenek = [("ref_C", True), ("ref_A", True), ("teker", True), ("teker", False), ("ref_C", False)]
    pencereler = sorted({k.split("_")[0] for k in anahtar})
    sonuc = {f"{s}{'+deskew' if d else ''}": {"k4": [], "k1": [], "donus": []} for s, d in secenek}
    for w in pencereler:
        ks = [k for k in anahtar if k.startswith(w + "_")]
        T = [float(D[k + "_t"][0]) for k in ks]
        for i in range(4, len(ks), a.adim):
            cur = D[ks[i]].astype(np.float64)
            rng = np.linalg.norm(cur[:, :2], axis=1)
            for s, dsk in secenek:
                P = kaynak[s]
                ad = f"{s}{'+deskew' if dsk else ''}"
                tc = il.nokta_zamanlari(cur, T[i], a.kural) if dsk else np.full(len(cur), T[i])
                Xc = il.dunyaya(cur, tc, P, tl)
                agac = cKDTree(Xc)
                for j, anah in ((4, "k4"), (1, "k1")):
                    old = D[ks[i - j]].astype(np.float64)
                    ro = np.linalg.norm(old[:, :2], axis=1)
                    sec = (ro > 2) & (ro < 25)
                    to = il.nokta_zamanlari(old, T[i - j], a.kural) if dsk else np.full(len(old), T[i - j])
                    Xo = il.dunyaya(old[sec], to[sec], P, tl)
                    dd, _ = agac.query(Xo, k=1, distance_upper_bound=1.0)
                    dd = dd[np.isfinite(dd)]
                    sonuc[ad][anah].append(float(np.median(dd)))
            R0, _ = kaynak["ref_C"].poz([T[i - 4]])
            R1, _ = kaynak["ref_C"].poz([T[i]])
            Rr = R0[0].T @ R1[0]
            sonuc.setdefault("_dyaw", []).append(abs(float(np.degrees(np.arctan2(Rr[1, 0], Rr[0, 0])))))
    dy = np.array(sonuc.pop("_dyaw"))
    donus = dy > 5.0
    rap = {"n_an": int(len(dy)), "n_donus_5derece_0.4s": int(donus.sum())}
    for ad, v in sonuc.items():
        k4, k1 = np.array(v["k4"]), np.array(v["k1"])
        rap[ad] = {"k4_ortanca_cm": round(100 * float(np.median(k4)), 2),
                   "k4_donus_ortanca_cm": round(100 * float(np.median(k4[donus])), 2) if donus.any() else None,
                   "k4_duz_ortanca_cm": round(100 * float(np.median(k4[~donus])), 2),
                   "k1_ortanca_cm": round(100 * float(np.median(k1)), 2)}
    json.dump(rap, open(os.path.join(a.dizin, a.json), "w"), indent=1)
    print(json.dumps(rap, indent=1))


def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="kip", required=True)
    c = sp.add_parser("cikar")
    c.add_argument("--bag", required=True)
    c.add_argument("--pencereler", type=float, nargs="+", required=True)
    c.add_argument("--sure", type=float, default=20)
    c.add_argument("--cikti", required=True)
    d = sp.add_parser("denetle")
    d.add_argument("--taramalar", required=True)
    d.add_argument("--dizin", required=True)
    d.add_argument("--adim", type=int, default=5)
    d.add_argument("--kural", default="son", help="damga kuralı: son (damga taramanın sonu) | bas")
    d.add_argument("--json", default="ideal_denetim.json")
    a = ap.parse_args()
    cikar(a) if a.kip == "cikar" else denetle(a)


if __name__ == "__main__":
    main()
