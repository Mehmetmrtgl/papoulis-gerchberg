"""05 / 07 / 09 dışındaki diziler için temel bag'ler (pg_ros2 imajı): kbag.py'nin işlevleri; yollar kendi klasörüm.
  taban_bag.py <D> [16,64]  -> veri/bag/<D>/{imu.bag, kamera.bag, lidar_16.bag, lidar_64.bag, kal.json, kayit.json}
100 Hz OXTS: veri/extract (oxts_indir.py). BAZ: sürüşün günü (UTC)."""
import json
import os
import sys
import time

import cv2
import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, f"{KOK}/lvio/kitti")
import kbag as kb  # noqa: E402
from kbag import ko, o  # noqa: E402


def ext_oku(dz):
    s = ko.ESLEME[dz][0]
    E = f"{KOK}/veri/extract/{s}_extract/oxts"
    t = ko.damga_oku(f"{E}/timestamps.txt")
    X = np.array([np.fromstring(open(f"{E}/data/{i:010d}.txt").read(), sep=" ") for i in range(len(t))])
    assert X.shape[1] == 30
    return t, X


def main():
    dz = sys.argv[1]
    d = ko.Dizi(dz)
    baz = 1317340800.0 if d.surus.startswith("2011_09_30") else 1317600000.0
    kb.BAZ = baz
    cik = f"{KOK}/veri/bag/{dz}"
    os.makedirs(cik, exist_ok=True)
    t0 = time.time()
    k = {a: (v.tolist() if isinstance(v, np.ndarray) else v) for a, v in d.kal.items()}
    json.dump(k, open(f"{cik}/kal.json", "w"))
    kayit = dict(dizi=dz, surus=d.surus, kare=d.n, baz=baz)
    te, X = ext_oku(dz)
    te, X, blok, bosluk = kb.imu_damga_duzelt(te, X)
    sec = (te >= d.t_bas[0] - 1.0) & (te <= d.t_son[-1] + 1.0)
    te, X = te[sec], X[sec]
    Rw = kb.jiro_yonelim(te, X)
    kayit["imu"] = dict(ornek=int(len(te)), damga_blok_duzeltme=blok, bosluk_ara_deger=bosluk)
    b = o.Bag1(f"{cik}/imu.bag")
    Q, V = o.T["geometry_msgs/msg/Quaternion"], o.T["geometry_msgs/msg/Vector3"]
    for i in range(len(te)):
        q = kb.quat(Rw[i])
        s = te[i] + baz
        b.yaz("/imu_raw", o.T["sensor_msgs/msg/Imu"](
            header=o.baslik(s, "imu_link", i), orientation=Q(x=q[0], y=q[1], z=q[2], w=q[3]), orientation_covariance=np.zeros(9),
            angular_velocity=V(x=X[i, 17], y=X[i, 18], z=X[i, 19]), angular_velocity_covariance=np.zeros(9),
            linear_acceleration=V(x=X[i, 11], y=X[i, 12], z=X[i, 13]), linear_acceleration_covariance=np.zeros(9)), int(round(s * 1e9)))
    b.kapat()
    b = o.Bag1(f"{cik}/kamera.bag")
    for i in range(d.n):
        im = cv2.imread(d.goruntu_yolu(i, "02"), cv2.IMREAD_COLOR)
        s = d.t_kam[i] + baz
        b.yaz("/camera/image_raw", o.goruntu_msg(s, "camera", im, "bgr8", i), int(round(s * 1e9)))
    b.kapat()
    print(dz, "imu + kamera", round(time.time() - t0), "s", kayit["imu"], flush=True)
    kan = [int(x) for x in sys.argv[2].split(",")] if len(sys.argv) > 2 else [16, 64]
    kayit["lidar"] = kb.lidar_yaz(d, cik, {k: kb.MASKE[k] for k in kan}, t0)
    json.dump(kayit, open(f"{cik}/kayit.json", "w"), indent=1, ensure_ascii=False)
    print(dz, "bitti", round(time.time() - t0), "s", json.dumps(kayit["lidar"]), flush=True)


if __name__ == "__main__":
    main()
