#!/usr/bin/env python3
"""Neden gerçek 64 kanaldan iyi çıkıyor: sınama bulutları (ana makine, micromamba adaptive): neden_girdi.py <tür> <dizi> <parça> <parça sayısı> [faz=1]
  on     gerçek 64'ün yalnız kamera yönündeki noktaları, kendi zamanlarıyla
  tek    gerçek 64'ün bütün noktaları önceden görüntü anına (0,5 ms öncesine) taşınmış: programın tarama içi düzeltmesine iş kalmaz. Poz: gerçek 64 koşusunun kendi yörüngesi (GPS yok)
  agir   gerçek 64'ün tamamı (1/3) + yalnız kamera yönünde bir üçte bir daha: gerçek ölçümler aynı, öne iki kat ağırlık (algoritmanın öne eklediği paya yakın)
  yan    gerçek 64'ten kamera yönü çıkarılmış (öne ağırlık 0); uc: ön 3/3, geri kalan 1/3 (öne 3 kat); alti: ön 3/3, geri kalan 1/6 (öne 6 kat): hepsi gerçek 64'ün kendi noktaları
  kal    gerçek 64'ün tamamı, LiDAR'ın kendi açı/uzaklık hatası düzeltilmiş (düzeltme öteki iki sürüşten öğrenildi: veri/neden/kaldis<dizi>_4.npz; ortalama düşey açı yayımlanmış KITTI değeri 0,205°); kalyat: yalnız yatay açı düzeltmesi (uzaklık ve düşey açı ham); kalk16: kalyat, yalnız 16 kanal
  simdi  algoritmanın bulutu (hp), yalnız eklenen noktaların zamanı farklı: tetik anı (görüntüden ~1,5 ms sonra, bir sonraki kareye düşer) yerine görüntüden 0,5 ms önce (aynı kareye girer); yerleri de o ana taşınır
Hepsi önceden 1/3 seyreltilmiş (point_filter_num=1 ile koşulur). Çıktı: veri/bag/<dizi>/n<tür>[0-9]*.bag"""
import glob, os, sys, time
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import numpy as np
V = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [f"{V}/vc", f"{V}/lvio/kitti", f"{V}/scripts/kitti"]
import hoca_girdi as h
from rosbags.rosbag1 import Reader
ko, o = h.ko, h.o


def main():
    tur, dz, a, n = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]); f = int(sys.argv[5]) if len(sys.argv) > 5 else 1
    D = ko.Dizi(dz); B = f"{h.V}/veri/bag/{dz}"; b0, b1 = D.n * a // n, D.n * (a + 1) // n; T = np.linalg.inv(D.kal["T_velo_imu"]); y = f"{B}/n{tur}{'' if f == 1 else 'abc'[f]}{a}.bag"; w = o.Bag1(y + ".yarim"); t0 = time.time(); say = 0
    if tur[:3] == "kal": global kb, KC; sys.path.insert(0, f"{V}/vc/neden"); import kalib as kb; KC = np.load(f"{V}/veri/neden/kaldis{dz}_4.npz")["c"]; KC[24:, 2] += np.radians(0.205) - (KC[:24, 2].mean() + KC[24:, 2].mean())
    if tur in ("kalyat", "kalk16"): KC[:, 1:] = 0
    if tur == "tek":
        q = np.loadtxt(f"{h.V}/sonuc/fl/k64_{dz}_f1/fastlivo2_poz.txt").reshape(-1, 8); q = q[np.argsort(q[:, 0])]; P = ko.PozTablosu(q[:, 0] - 86400 * np.floor(q[0, 0] / 86400), q[:, 1:4], q[:, 4:8], T_ek=T)
    if tur == "simdi": P = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{dz}.tum", T_ek=T); K = parcali(sorted(glob.glob(f"{B}/hp{'abc'[f]}[0-9]*.bag"), key=lambda s: int(s.rsplit(f"hp{'abc'[f]}", 1)[1][:-4])), b0, b1)
    else: K = h.akis(f"{B}/lidar_64.bag", b0, b1)
    for i, (m, t, x) in enumerate(K, b0):
        hedef = D.t_kam[i] - 0.0005; dt = np.float32(hedef - D.t_bas[i])
        if tur == "on": z = x[f::3]; z = z[h.kamerada(z["xyz"].astype(float), D.kal)]
        elif tur == "agir":
            z = x[(f + 1) % 3::3]; z = np.concatenate([x[f::3], z[h.kamerada(z["xyz"].astype(float), D.kal)]]); z = z[np.argsort(z["time"], kind="stable")]
        elif tur in ("kal", "kalk16", "kalyat"):
            z = x[f::3] if tur != "kalk16" else x[x["ring"] % 4 == 3][f::3]; z = z.copy(); z["xyz"] = kb.uygula(z["xyz"], z["ring"].astype(int), KC)
        elif tur in ("yan", "uc", "alti"):
            z = x[f::6 if tur == "alti" else 3]; z = z[~h.kamerada(z["xyz"].astype(float), D.kal)]
            if tur != "yan": z = np.concatenate([z, x[h.kamerada(x["xyz"].astype(float), D.kal)]]); z = z[np.argsort(z["time"], kind="stable")]
        elif tur == "tek":
            z = x[f::3].copy(); s = D.t_bas[i] + z["time"].astype(float)
            if P.kapsar([D.t_bas[i], D.t_son[i]]).all(): z["xyz"] = ko.sensore(ko.dunyaya(z["xyz"].astype(float), s, P), P, hedef)
            z["time"] = dt
        else:
            z = x.copy(); e = z["time"] == np.float32(D.t_tetik[i] - D.t_bas[i]); z["xyz"][e] = ko.sensore(ko.dunyaya(z["xyz"][e].astype(float), np.full(e.sum(), D.t_tetik[i]), P), P, hedef); z["time"][e] = dt; say += int(e.sum()); z = z[np.argsort(z["time"], kind="stable")]
        m.width = len(z); m.row_step = m.width * m.point_step; m.data = z.view(np.uint8); w.yaz("/points_raw", m, t)
    w.kapat(); os.replace(y + ".yarim", y); print(tur, dz, a, b1 - b0, "kare", say // max(b1 - b0, 1), "taşınan/kare", f"{time.time() - t0:.0f} s", flush=True)


def parcali(L, b0, b1):
    """Parçalı kayıtta [b0, b1) kareleri."""
    for y in L:
        with Reader(y) as r:
            z = sorted(q.time for v in r.indexes.values() for q in v); s0 = None
            for c, t, ham in r.messages():
                m = o.TS.deserialize_ros1(ham, c.msgtype)
                if s0 is None: s0 = m.header.seq
                if s0 + len(z) <= b0 or s0 >= b1: break
                if b0 <= m.header.seq < b1: yield m, t, np.frombuffer(m.data, h.NOKTA)


if __name__ == "__main__": main()
