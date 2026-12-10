"""LU PG'ye ne gönderiyor? Kaydedilmiş bir ROS 2 bag'indeki /cumulative_origin_point_cloud mesajlarını, aynı bag'deki
ham LiDAR taramalarıyla (/velodyne_points) ve tekerlek odometrisiyle parça parça karşılaştırır.

LU bulutu, penceredeki taramaların arka arkaya eklenmesidir; en sondaki parça en yeni tarama (n). Her parça üç adayla
karşılaştırılır (R_i, p_i: i. taramadaki araç pozu):
  ham:          x                              taramalar hiç taşınmadan üst üste (tezin ROS 1 kodu)
  mutlak dönük: R_i x                          her tarama aracın başlangıca göre yönü kadar döndürülmüş (main dalı)
  taşınmış:     R_n^T (R_i x + p_i - p_n)      odometriyle en yeni taramanın çerçevesine taşınmış (lu-hareket-telafisi)
  ofsetli:      R_n^T (R_i (x+b) + p_i - p_n) - b   aynısı, LiDAR'ın base_link'e göre konumu b ile (LU_LIDAR_OFFSET=true)
                b ortamdan: LU_OFSET_B="0.04,0,0.3787" (varsayılan, citrusfarm_tf'teki base_link -> velodyne)
Hangisine yakınsa LU onu yapıyor demektir. Yanına, o taramadan beri robotun aldığı yolu ve dönüşü yazar.

Kullanım (container içinde, rosbags'li ortamla):
  /opt/arac/bin/python /app/scripts/lu_kontrol.py <bag klasörü> [kaç mesaj=4] [P]
  P: lu.cpp'nin tarama başına tampon boyu (logundaki "Buffers initialized: ... P=..."). lu.cpp bir taramanın
     ilk P noktasını tutar, fazlasını atar (bilinen sorun 5); verilirse parçalar buna göre kırpılarak eşleştirilir.
Robot dururken üç aday aynıdır; farkı görmek için robot hareket ederken (ve dönerken) kaydedilmiş bag kullan.
"""
import math
import os
import sys

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
from pathlib import Path

LU_T, HAM_T, ODOM_T = "/cumulative_origin_point_cloud", "/velodyne_points", "/jackal_velocity_controller/odom"
yol = Path(sys.argv[1])
kac = int(sys.argv[2]) if len(sys.argv) > 2 else 4
P_MAX = int(sys.argv[3]) if len(sys.argv) > 3 else 10 ** 9
B = np.array([float(v) for v in os.environ.get("LU_OFSET_B", "0.04,0,0.3787").split(",")])


def xyz(msg):
    """PointCloud2 -> (N,3) float32, sonlu olmayanlar atlanır (lu.cpp de atlıyor)."""
    off = {f.name: f.offset for f in msg.fields}
    n = msg.width * msg.height
    ham = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(n, msg.point_step)
    P = np.stack([ham[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0] for k in "xyz"], axis=1)
    return P[np.isfinite(P).all(axis=1)]


def damga(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


lu, ham, od_t, od_p, od_R = [], [], [], [], []
with AnyReader([yol], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as r:
    con = [c for c in r.connections if c.topic in (LU_T, HAM_T, ODOM_T)]
    for c, _, raw in r.messages(connections=con):
        m = r.deserialize(raw, c.msgtype)
        if c.topic == LU_T:
            lu.append((damga(m), xyz(m)))
        elif c.topic == HAM_T:
            ham.append((damga(m), xyz(m)))
        else:
            q, p = m.pose.pose.orientation, m.pose.pose.position
            x, y, z, w = q.x, q.y, q.z, q.w
            od_t.append(damga(m)); od_p.append((p.x, p.y, p.z))
            od_R.append([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
od_t, od_p, od_R = np.array(od_t), np.array(od_p), np.array(od_R)
print(f"bag: {len(lu)} LU mesajı, {len(ham)} ham tarama, {len(od_t)} odometri mesajı")
if not lu or not ham or not len(od_t):
    sys.exit("bag'de üç topic'in de olması gerekiyor")


def poz(t):
    i = int(np.argmin(np.abs(od_t - t)))
    return od_R[i], od_p[i]


def yaw(R):
    return math.degrees(math.atan2(R[1, 0], R[0, 0]))


kararlar = []
for sira in np.linspace(len(lu) // 4, len(lu) - 1, kac).astype(int):
    t_lu, L = lu[sira]
    adaylar = sorted([h for h in ham if t_lu - 3.0 <= h[0] <= t_lu + 1e-6], key=lambda h: -h[0])
    son, eslesen, ref = len(L), [], None
    for t, P in adaylar:
        if son == 0:
            break
        P = P[:P_MAX]
        if len(P) > son:
            continue
        parca = L[son - len(P):son].astype(np.float64)
        P64 = P.astype(np.float64)
        R_i, p_i = poz(t)
        R_n, p_n = ref if ref is not None else (R_i, p_i)   # en yeni parça taşımanın referansı
        f = {"ham": P64, "mutlak dönük": P64 @ R_i.T, "taşınmış": ((P64 @ R_i.T) + p_i - p_n) @ R_n,
             "ofsetli": (((P64 + B) @ R_i.T) + p_i - p_n) @ R_n - B}
        fark = {k: float(np.median(np.linalg.norm(parca - v, axis=1))) for k, v in f.items()}
        # Pozu en yakın odometri mesajından alıyoruz; LU'nun eşleştirdiği mesaj 0.1 s'ye kadar farklı olabilir.
        # Hızlı dönüşte bu, birkaç on cm fark yaratır; 0.5 m'den büyük fark "bu tarama değil" demek.
        if min(fark.values()) > 0.5:
            continue             # bu tarama pencerede yok (LU atlamış), bir öncekine bak
        ref = (R_n, p_n)
        eslesen.append((t, len(P), fark, float(np.linalg.norm(p_n - p_i)), yaw(R_n) - yaw(R_i), yaw(R_i)))
        son -= len(P)
    print(f"\nLU mesajı {sira} (t={t_lu:.2f}): {len(L)} nokta, {len(eslesen)} tarama bulundu"
          + ("" if son == 0 else f", {son} nokta eşleşmedi"))
    if not eslesen:
        continue
    t_n = eslesen[0][0]
    print(f"{'parça':>6s} {'zaman':>7s} {'robot o andan beri':>24s} {'yön':>7s}   parçanın farkı (medyan, m)")
    print(f"{'':>6s} {'':>7s} {'':>24s} {'':>7s}   {'ham':>8s} {'mutlak dönük':>13s} {'taşınmış':>9s} {'ofsetli':>8s}")
    for k, (t, n, fark, yl, don, yon) in enumerate(eslesen):
        print(f"{-k:6d} {t - t_n:+6.2f}s {yl:6.2f} m yol, {don:+6.1f}° {yon:+6.0f}°   "
              f"{fark['ham']:8.3f} {fark['mutlak dönük']:13.3f} {fark['taşınmış']:9.3f} {fark['ofsetli']:8.3f}")
    eski = [e for e in eslesen[1:] if e[3] > 0.3]   # robotun en az 30 cm ilerlediği eski taramalar
    if eski:
        kazanan = {min(e[2], key=e[2].get) for e in eski}
        kararlar.append(kazanan.pop() if len(kazanan) == 1 else "karışık")
    else:
        kararlar.append("durağan")

print()
anlam = {"ham": "taramalar ham hâlde üst üste (odometri etkisiz) -> tezin ROS 1 kodu",
         "mutlak dönük": "her tarama aracın mutlak yönü kadar döndürülmüş, konum kullanılmamış -> main dalının kodu",
         "taşınmış": "taramalar odometriyle en yeni taramanın çerçevesine taşınmış -> lu-hareket-telafisi dalı",
         "ofsetli": "taramalar LiDAR'ın base_link'e göre konumu da hesaba katılarak taşınmış -> LU_LIDAR_OFFSET=true",
         "karışık": "parçaların bir kısmı bir adaya, bir kısmı diğerine uyuyor; tabloya bak",
         "durağan": "robot bu pencerede neredeyse durmuş, karar verilemez"}
for k in sorted(set(kararlar), key=kararlar.index):
    print(f"Sonuç ({kararlar.count(k)}/{len(kararlar)} mesaj): {anlam[k]}")
