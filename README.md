# Papoulis–Gerchberg ile stereo kamera ve LiDAR derinlik füzyonu (ROS 2)

ZED stereo kameranın derinlik haritası, VLP-16 LiDAR noktalarıyla Papoulis–Gerchberg (PG) yinelemesi
kullanılarak iyileştirilir. Hat kayıtlı veriden çalışır: kamera, LiDAR ya da sürücü gerekmez. Sonuç,
aynı veride iki RTAB-Map görsel odometrisinin karşılaştırmasıdır: yalnız ZED derinliği (`zed_only`)
ve PG ile birleştirilmiş derinlik (`pg_fused`).

```
 SVO (.svo2) ──ZED SDK──► ZED RGB + stereo derinlik ─┐
                                                     │
 rosbag2 ─► /velodyne_packets ─► /velodyne_points ─┬─┤
         ─► ArNav INS + RTK ─► EKF ─► /odometry/filtered
                                   │               │ │
                                   └──► LU (H) ────┤ │
                                                   ▼ ▼
                          meas_topic_stats (/synced/* setleri)
                                   │
                    ┌──────────────┴──────────────┐
                    ▼                             ▼
         PG (I, filtre) ─► /islam/pg_depth   ZED derinliği
                    ▼                             ▼
         RTAB-Map /rtabmap/pg_fused     RTAB-Map /rtabmap/zed_only
                    └──────────► results/<RUN_NAME>/ ◄──┘
```

- **LU** (LiDAR yoğunluk artırımı): son H LiDAR taramasını tek bulutta toplar (`pc_history_size` = H).
- **PG**: LiDAR bulutunu kamera görüntüsüne düşürür, ZED derinliğiyle birlikte PG yinelemesinden geçirir
  (`current_threshold` = I yineleme, `filter_type`, `current_ncutoff`, kırpma payları `mortal_*`).

## Klasör

| Yol | İçerik |
|---|---|
| `ros_ws/src/sfitc/` | `lu.py`, `pg.py` (PG çekirdeği, CuPy) |
| `ros_ws/src/sfitc_cpp/` | `lu.cpp`: hattın kullandığı LU (C++) |
| `ros_ws/src/sensor_system/` | senkronizasyon, ArNav→IMU/GPS, quaternion normalizasyonu; TF, lokalizasyon ve RTAB-Map launch'ları |
| `ros_ws/src/ardiclabs_arnav_msgs/` | ArNav mesaj tanımları (üçüncü taraf, MIT) |
| `pipeline.yaml` | bütün hattın tmuxp tanımı |
| `scripts/` | `run.sh`, `stop.sh`, `replay.sh` (veri oynatma ve zaman hizalama) |
| `docker/` | Dockerfile, compose, `.env.example` |
| `zed_settings/SN36119136.conf` | ZED kameranın fabrika kalibrasyonu; SDK SVO'yu açarken istiyor |
| `results/` | çalıştırma çıktıları (depoya girmez) |

## Gereksinimler

- Docker + NVIDIA Container Toolkit, CUDA 13 destekli sürücü.
- Yerel `zed-ros2:5.5-humble` imajı: ZED SDK 5.5 + CUDA 13.0 + ROS 2 Humble + `zed-ros2-wrapper` v5.5.0
  (`/ws` altında derlenmiş). Adı `docker/Dockerfile` içindeki `BASE_IMAGE` ile değiştirilebilir.
- Veri: `docker/.env.example`'ı `docker/.env` olarak kopyalayıp `DATA_DIR`'i veri klasörüne çevir. Klasörde
  bir `.svo2` kaydı (ZED2i, 1920×1080) ve bir rosbag2 klasörü (VLP-16 paketleri, ArNav INS + RTK, Xsens) olmalı.

## Çalıştırma

```bash
cd ~/papoulis-gerchberg
cp docker/.env.example docker/.env                   # bir kere; DATA_DIR ve kullanıcı numaralarını düzenle
docker compose -f docker/docker-compose.yml build    # yalnızca ilk sefer
./scripts/run.sh                                     # bütün kayıt, varsayılan parametreler
```

Parametreler ortam değişkeniyle verilir:

```bash
RUN_NAME=h10_i100 LU_HISTORY=10 PG_ITER=100 ./scripts/run.sh
RUN_NAME=deneme BAG_DURATION=120 ./scripts/run.sh    # yalnızca ilk 2 dakika
```

| Değişken | Anlamı | Varsayılan |
|---|---|---|
| `LU_HISTORY` | H, kayan pencere boyu | 3 |
| `PG_ITER` | I, PG yineleme sayısı | 10 |
| `PG_FILTER` | filtre tipi: `gaussian`, `butterworth`, `brick_wall` | gaussian |
| `PG_NCUTOFF` | normalize kesim frekansı | 0.16 |
| `BAG_DURATION` | oynatma süresi (s), boşsa tamamı | tamamı |

İzlemek için `docker exec -it sfitc_tez tmux attach -t sfitc` (pencereler: `altyapi`, `fuzyon`, `rtabmap`,
`veri`, `izleme`). `veri` penceresinde `[replay] bag bitti.` görünce `./scripts/stop.sh` çalıştır: sonuç
kaydını düzgün kapatır, bütün düğümleri durdurur.

Container'a girmek için `docker exec -it sfitc_tez bash`. Workspace değişirse içeride
`cd /app/ros_ws && colcon build --symlink-install`. Python dosyaları symlink'li olduğu için yeniden
derleme gerektirmez.

## Çıktılar

- `results/<RUN_NAME>/odometry_<tarih>/`: rosbag2 (mcap) kaydı:
  - `/rtabmap/zed_only/odom_norm`, `/rtabmap/pg_fused/odom_norm`: karşılaştırılan iki görsel odometri
  - `/rtabmap/*/mapPath`: RTAB-Map grafik yolu
  - `/odometry/gps`, `/rtk/fix`: RTK referansı; `/odometry/filtered`: EKF; `/ins/fix`: INS
- `results/<RUN_NAME>/{zed_only,pg_fused}.db`: RTAB-Map veritabanları (bütün kayıt için ~13 GB)
- `logs/fusion_performance_*.csv`: PG'nin kare başına süreleri; `logs/topic_stats_*.csv`: senkron set damgaları

## Tez kodundan farklar (`[sfitc_tez değişikliği]` ile işaretli)

Algoritma değiştirilmedi. Değişiklikler hattın uçtan uca çalışması için gerekenler:

| Dosya | Değişiklik | Neden |
|---|---|---|
| `sfitc/pg.py` | `pg_depth` başlığı her karede o karenin ZED başlığından alınıyor | başlık yalnız ilk karede atanıyordu; bütün çıktılar aynı damgayı taşıyor, RTAB-Map eşleştiremiyordu |
| `sfitc/pg.py` | girdi senkronizasyon toleransı `sync_slop` parametresi oldu (varsayılan 0.01, hatta 2.0) | LU çıktısı LiDAR damgasını taşıyor; 0.01 s ile setlerin çoğu düşüyordu |
| `sensor_system/meas_topic_stats.py` | topic listesi ve bekleme süresi parametre; sırası bozuk setler atlanıyor | wrapper v5.5'te topic adı değişti; Python senkronizatörü eski mesajları geriye giden damgayla yayınlıyordu, RTAB-Map bunları reddediyordu |
| `sensor_system/launch/tf.launch.py` | ZED iç frame'leri kaldırıldı | birim dönüşümle ve v5.5'le uyuşmayan adlarla tanımlıydılar; artık ZED URDF'i yayınlıyor |
| `sfitc_cpp/launch/lu.launch.py` | `pc_history_size` ve `odom_topic` launch argümanı | H'yi dışarıdan verebilmek için |
| `sensor_system/config/ekf.yaml` | `debug: false` | `true` iken EKF her adımı dosyaya yazıyordu (bütün kayıtta GB'larca) |
| `pipeline.yaml` | ZED bag yerine SVO'dan oynatma; RTAB-Map `qos:=1`, `approx_sync_max_interval` 0.4 → 0.05 | 1080p görüntüler BEST_EFFORT'ta düşüyordu; damgalar artık birebir eşleşiyor |

## Bilinen sorunlar (veriyle doğrulandı, henüz düzeltilmedi)

1. **LU odometriyi kullanmıyor.** `lu.py` ve `lu.cpp` her taramaya kendi konumunu ekleyip aynı konumu geri
   çıkarıyor; eski taramalar en yeni taramanın yerine taşınmıyor. Üstüne her taramayı robotun başlangıca
   göre mutlak yönü kadar döndürüyor. Doğrusu: z = R_nᵀ (R_i x + p_i − p_n).
2. **Boşluk doldurma 0 ile dolduruyor.** `pg.py` `inpaint_depth_cupy_nanaware` boşlukları 0 yaptıktan sonra
   geçerliliği hesaplıyor; büyük boşluklar 0 m kalıyor, `zed_max` satırı hiç çalışmıyor.
3. **Piksel çakışmasında en eski nokta kalıyor.** `cart_pts_to_depth_image` (değişken adı `Z_min`) en yakın
   noktayı değil buluttaki ilk noktayı, yani en eski taramayı tutuyor.
4. **Kırpma payları 1080p'ye göre.** 720p görüntüde (ör. CitrusFarm) LiDAR'ın yarısı kırpma dışında kalıyor.

## Çalışma düzeni

`main` dalı başlangıç hâlidir. Her değişiklik ayrı bir dalda yapılır, ölçülür, sonra birleştirilir.
