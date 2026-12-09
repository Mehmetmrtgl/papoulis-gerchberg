# Papoulis–Gerchberg ile stereo kamera ve LiDAR derinlik füzyonu (ROS 2)

ZED stereo kameranın derinlik haritası, VLP-16 LiDAR noktalarıyla Papoulis–Gerchberg (PG) yinelemesi
kullanılarak iyileştirilir. Hat kayıtlı veriden çalışır: kamera, LiDAR ya da sürücü gerekmez. Sonuç,
aynı veride iki RTAB-Map görsel odometrisinin karşılaştırmasıdır: yalnız ZED derinliği ve PG ile
birleştirilmiş derinlik.

İki veri seti için ayrı hat var, ikisi de ROS 2 Humble'da aynı container'da çalışır:

- **CitrusFarm** (`01_13B_Jackal`, açık veri seti): [CitrusFarm bölümü](#citrusfarm). Referans GPS-RTK.
- **SSv2 kaydı** (ZED .svo2 + rosbag2): aşağıdaki "Çalıştırma" bölümü.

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
| `pipeline.yaml` | SSv2 hattının tmuxp tanımı |
| `citrusfarm.yaml` | CitrusFarm hattının tmuxp tanımı |
| `scripts/` | SSv2: `run.sh`, `replay.sh`; CitrusFarm: `citrusfarm_cevir.sh`, `citrusfarm_run.sh`, `citrusfarm_degerlendir.sh`; ikisi için `stop.sh` |
| `docker/` | Dockerfile, compose, `.env.example`, `fastdds.xml` (büyük mesajlar için ROS 2 iletişim ayarı) |
| `zed_settings/SN36119136.conf` | ZED kameranın fabrika kalibrasyonu; SDK SVO'yu açarken istiyor |
| `results/` | çalıştırma çıktıları (depoya girmez) |

## Gereksinimler

- Docker + NVIDIA Container Toolkit, CUDA 13 destekli sürücü.
- Yerel `zed-ros2:5.5-humble` imajı: ZED SDK 5.5 + CUDA 13.0 + ROS 2 Humble + `zed-ros2-wrapper` v5.5.0
  (`/ws` altında derlenmiş). Adı `docker/Dockerfile` içindeki `BASE_IMAGE` ile değiştirilebilir.
- Veri: `docker/.env.example`'ı `docker/.env` olarak kopyalayıp yolları düzenle. `DATA_DIR`: SSv2 kaydı (bir
  `.svo2` (ZED2i, 1920×1080) ve bir rosbag2 klasörü (VLP-16 paketleri, ArNav INS + RTK, Xsens)).
  `CITRUS_DIR`: ROS 2'ye çevrilmiş CitrusFarm (aşağıda).

## Çalıştırma (SSv2)

```bash
cd ~/papoulis-gerchberg
cp docker/.env.example docker/.env                   # bir kere; yolları ve kullanıcı numaralarını düzenle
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

İzlemek için `docker exec -it pg_ros2 tmux attach -t sfitc` (pencereler: `altyapi`, `fuzyon`, `rtabmap`,
`veri`, `izleme`). `veri` penceresinde `[replay] bag bitti.` görünce `./scripts/stop.sh` çalıştır: sonuç
kaydını düzgün kapatır, bütün düğümleri durdurur.

Container'a girmek için `docker exec -it pg_ros2 bash`. Workspace değişirse içeride
`cd /app/ros_ws && colcon build --symlink-install`. Python dosyaları symlink'li olduğu için yeniden
derleme gerektirmez.

## Çıktılar (SSv2)

- `results/<RUN_NAME>/odometry_<tarih>/`: rosbag2 (mcap) kaydı:
  - `/rtabmap/zed_only/odom_norm`, `/rtabmap/pg_fused/odom_norm`: karşılaştırılan iki görsel odometri
  - `/rtabmap/*/mapPath`: RTAB-Map grafik yolu
  - `/odometry/gps`, `/rtk/fix`: RTK referansı; `/odometry/filtered`: EKF; `/ins/fix`: INS
- `results/<RUN_NAME>/{zed_only,pg_fused}.db`: RTAB-Map veritabanları (bütün kayıt için ~13 GB)
- `logs/fusion_performance_*.csv`: PG'nin kare başına süreleri; `logs/topic_stats_*.csv`: senkron set damgaları

## CitrusFarm

Tezin CitrusFarm deneyi (§7.1) ROS 1 ile yapılmıştı. Bu hat aynı deneyi ROS 2'de çalıştırır. Algoritma
dosyaları (`lu.cpp`, `pg.py`) SSv2 hattıyla aynı; yalnız parametreler CitrusFarm'a göre verilir.

**1. Veriyi indir.** Açık veri seti, hesap gerekmez:
`https://ucr-robotics.s3.us-west-2.amazonaws.com/citrus-farm-dataset/`. Sekans `01_13B_Jackal`
(`base_*.bag`, `odom_*.bag`, 45 `zed_*.bag`) ve `ground_truth/01_13B_Jackal/gt.bag` gerekli (~190 GB).

**2. ROS 2'ye çevir** (bir kere, ~20 dk, ~100 GB). Yalnız hattın kullandığı topic'ler alınır:

```bash
./scripts/citrusfarm_cevir.sh /veri/citrus_farm /veri/citrus_farm_ros2
```

`docker/.env` içinde `CITRUS_DIR=/veri/citrus_farm_ros2` olmalı.

**3. Çalıştır.** Kayıt bitince hat kendiliğinden durur:

```bash
./scripts/citrusfarm_run.sh                                   # bütün sekans (1287 s, yarı hızda ~45 dk)
RUN_NAME=deneme BAG_DURATION=200 ./scripts/citrusfarm_run.sh  # yalnız ilk 200 s (~7 dk)
```

| Değişken | Anlamı | Varsayılan |
|---|---|---|
| `RUN_NAME` | sonuç klasörü: `results/<RUN_NAME>/` | citrus |
| `LU_HISTORY` | H, LU kayan pencere boyu | 10 |
| `PG_ITER` | I, PG yineleme sayısı | 10 |
| `PG_FILTER`, `PG_NCUTOFF` | PG alçak geçiren süzgeci | gaussian, 0.16 |
| `PG_CROP_TOP/BOTTOM/LEFT/RIGHT` | PG'nin kırptığı kenar payları (piksel); tezin 1080p değerleri 250, 320, 70, 10 | 167, 213, 47, 7 |
| `PG_DIFF_MAX` | ZED ile LiDAR arasında izin verilen en büyük fark (m) | 50 |
| `PG_FINAL_FORCE`, `PG_KEEP_LIDAR`, `PG_HOLE_FILL`, `PG_EXTRINSIC`, `PG_NEAREST`, `PG_LPF_PAD` | PG düzeltmeleri, [aşağıda](#pg-düzeltmeleri-pg-duzeltmeleri-dalı) | hepsi açık |
| `BAG_RATE` | oynatma hızı | 0.5 |
| `BAG_DURATION` | yalnız ilk N saniye | bütün kayıt |
| `BEKLE` | `1`: betik hat bitene kadar bekler (art arda koşular için) | 0 |

İzlemek için `docker exec -it pg_ros2 tmux attach -t citrus` (pencereler: `altyapi` sabit dönüşümler,
`fuzyon` LU ve PG, `odometri` iki RTAB-Map, `veri` kayıt ve oynatma, `izleme` topic hızları).

**4. Değerlendir:**

```bash
./scripts/citrusfarm_degerlendir.sh <RUN_NAME>
```

Her kol için bir satır yazar ve `results/<RUN_NAME>/degerlendirme/` altına yörünge çizimlerini koyar:

- `APE`: evo ile mutlak konum hatası (RMSE, m), tezdeki gibi `evo_ape -a --t_max_diff 0.05`.
- `APE_temiz`: iz kaybı pozları ((0,0,0)) çıkarılmış hâli. İz kaybı yoksa ikisi aynıdır.
- `iz_kaybi`: odometrinin kaybolduğu poz sayısı. RTAB-Map iz kaybedince bir daha başlamaz (tezdeki gibi).

İki kol aynı oynatmadan beslenir: `/rtabmap/zed/odom` yalnız ZED derinliğiyle, `/rtabmap/pg/odom` PG
derinliğiyle. Renkli görüntü, kalibrasyon ve IMU iki kolda da aynıdır.

**LU'yu denetlemek:** `./scripts/lu_kontrol.sh` LU'yu kaydın 40–75. saniyeleriyle (robotun ilk 180°
dönüşü) tek başına çalıştırır ve çıktısının her parçasını ham taramayla karşılaştırır. Her parça için üç
adaydan hangisine uyduğunu yazar: ham tarama (`x`, tezin ROS 1 kodu), aracın mutlak yönü kadar döndürülmüş
(`R_i x`, `citrusfarm` dalının kodu) ya da odometriyle en yeni taramanın çerçevesine taşınmış
(`R_nᵀ (R_i x + p_i − p_n)`, bu dal). `LU=py` ile `sfitc/lu.py`'yi denetler.

### Tezin ROS 1 hattından farkları

| Konu | ROS 1 (tez) | Bu hat | Etkisi |
|---|---|---|---|
| LU | `lu.py`, döndürme yok (R = I): taramalar ham hâlde üst üste | `lu.cpp`, taramalar odometriyle en yeni taramanın çerçevesine taşınır (bu dal) | eski taramalar robotun hareketi kadar düzeltilir |
| PG çıktısının zaman damgası | yayın anı (girdiden 0.1–0.5 s sonra) | girdi ZED karesinin damgası | PG kolunun odometrisi referansla doğru zamanda eşleşir |
| PG kolunun renkli görüntüsü | `/islam/pg_rgb` | ZED'in kendi görüntüsü (aynı kare) | yok; damga farkını önlemek için |
| Kollar | ayrı koşularda | aynı koşuda yan yana | iki kol aynı oynatmayı görür |
| RTAB-Map | tam SLAM düğümü + odometri | yalnız odometri (değerlendirilen o) | yok |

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

## Bilinen sorunlar (veriyle doğrulandı)

1. **LU odometriyi kullanmıyor.** `lu.py` ve `lu.cpp` her taramaya kendi konumunu ekleyip aynı konumu geri
   çıkarıyor; eski taramalar en yeni taramanın yerine taşınmıyor. Üstüne her taramayı robotun başlangıca
   göre mutlak yönü kadar döndürüyor: PG'ye giden bulut z = R_i x. Doğrusu: z = R_nᵀ (R_i x + p_i − p_n).
   CitrusFarm'da robot −160° yöndeyken en yeni tarama bile gerçek yerinden ortalama ~6 m kayık
   (`scripts/lu_kontrol.sh`). **Bu dalda (`lu-hareket-telafisi`) düzeltildi:** `lu.cpp` ve `lu.py` artık
   z = R_nᵀ (R_i x + p_i − p_n) yayınlıyor; `lu_kontrol.sh` ikisinde de bütün parçaları 0.000 m farkla doğruluyor.
2. **Boşluk doldurma 0 ile dolduruyor.** `pg.py` `inpaint_depth_cupy_nanaware` boşlukları 0 yaptıktan sonra
   geçerliliği hesaplıyor; büyük boşluklar 0 m kalıyor, `zed_max` satırı hiç çalışmıyor. CitrusFarm'da ZED
   bandın ~%41'ini ölçemiyor, bunların ~%71'i 0.5 m'nin altında başlıyor ve süzgeç bunları LiDAR'ın üstüne
   yayıyor. **`pg-duzeltmeleri` dalında düzeltildi** (`pg_hole_fill`).
3. **Piksel çakışmasında en eski nokta kalıyor.** `cart_pts_to_depth_image` (değişken adı `Z_min`) en yakın
   noktayı değil buluttaki ilk noktayı, yani en eski taramayı tutuyor. **`pg-duzeltmeleri` dalında
   düzeltildi** (`lidar_nearest`).
4. **Kırpma payları 1080p'ye göre.** 720p görüntüde (ör. CitrusFarm) LiDAR'ın yarısı kırpma dışında kalıyor.
   **`pg-duzeltmeleri` dalında düzeltildi** (`citrusfarm.yaml`).
5. **`lu.cpp` büyük taramaların sonunu atıyor.** Tarama başına tampon boyu (P) ilk gelen taramanın nokta
   sayısıyla sabitleniyor; sonraki taramaların P'den fazla noktası atılıyor. CitrusFarm'ın ilk taraması
   21022 nokta, sonrakiler ~25000: tam koşuda her taramanın ortalama %16'sı atılıyor, bunların ~%30'u
   kameranın gördüğü açıda. (`lu.py`'de bu sorun yok.)
6. **PG döngüsü süzgeçle bitiyor.** `pg()` her adımda önce LiDAR'ı yerine koyuyor, sonra süzüyor; son adımdan
   sonra LiDAR yeniden konmadığı için çıktı LiDAR piksellerinde bile LiDAR değerinde değil (CitrusFarm'da
   medyan 0.4 m sapma). **`pg-duzeltmeleri` dalında düzeltildi** (`pg_final_force`).
7. **ZED'in ölçmediği LiDAR pikselleri siliniyor.** Yayından önce ZED'in ölçmediği bütün pikseller siliniyor,
   orada LiDAR olsa bile. **`pg-duzeltmeleri` dalında düzeltildi** (`pg_keep_lidar`).
8. **LiDAR kameraya kalibrasyonsuz düşüyor.** `cart_pts_to_depth_image` yalnız eksenleri değiştiriyor: kamera
   LiDAR'ın merkezinde varsayılıyor. CitrusFarm'da kamera ~20 cm önde, ~16 cm aşağıda ve ~1.5° dönük; LiDAR
   piksellerinin yalnız %1–14'ü doğru piksele düşüyor. **`pg-duzeltmeleri` dalında düzeltildi** (`lidar_extrinsic`).
9. **Süzgeç kenarları birbirine sarıyor.** Süzgeç FFT ile uygulanıyor; FFT görüntüyü dönemli saydığı için
   bandın üst kenarı alt kenarla, sol kenarı sağ kenarla karışıyor. **`pg-duzeltmeleri` dalında düzeltildi**
   (`pg_lpf_pad`).

## PG düzeltmeleri (`pg-duzeltmeleri` dalı)

Bu dal `lu-hareket-telafisi` üstüne kurulu. İlk commit PG'nin çekirdeğini `fuse_depth()` ve `zed_preproc()`
fonksiyonlarına ayırır ki çevrimdışı ölçüm düğümle aynı kodu çağırsın; davranış aynıdır (58 kayıtlı karede
canlı `/islam/pg_depth` ile bit bit aynı). Sonraki yedi commit'in her biri bir düzeltme ve bir parametredir.
Parametrelerin varsayılanı tezin davranışıdır; `citrusfarm.yaml` hepsini açar, her biri ortam değişkeniyle
ayrı kapatılabilir.

| # | Düzeltme | `pg` parametresi | `citrusfarm.yaml` | Bilinen sorun |
|---|---|---|---|---|
| 1 | Döngüden çıkarken LiDAR bir kez daha yerine konur | `pg_final_force` | `PG_FINAL_FORCE=true` | 6 |
| 2 | ZED'in ölçmediği ama LiDAR'ın ölçtüğü pikseller silinmez | `pg_keep_lidar` | `PG_KEEP_LIDAR=true` | 7 |
| 3 | ZED'in ölçmediği yerde PG 0 m yerine en yakın LiDAR'dan başlar | `pg_hole_fill` (`inpaint` / `lidar`) | `PG_HOLE_FILL=lidar` | 2 |
| 4 | Kırpma bandı 720p'ye ölçeklenir (×2/3) | `mortal_*` | `PG_CROP_*` = 167 213 47 7 | 4 |
| 5 | LiDAR kameraya TF'teki kalibrasyonla düşer | `lidar_extrinsic` (`none` / `tf`) | `PG_EXTRINSIC=tf` | 8 |
| 6 | Bir piksele düşen LiDAR noktalarından en yakını kalır | `lidar_nearest` | `PG_NEAREST=true` | 3 |
| 7 | Süzgeçte kenar sarması yok (kenarlardan yansıtmalı pay) | `pg_lpf_pad` | `PG_LPF_PAD=32` | 9 |

Örnek, yalnız 4. düzeltme kapalı:
`PG_CROP_TOP=250 PG_CROP_BOTTOM=320 PG_CROP_LEFT=70 PG_CROP_RIGHT=10 ./scripts/citrusfarm_run.sh`

### Ölçüm: saklanan LiDAR halkalarıyla derinlik doğruluğu

Kaydın 40–100. saniyeleri, 117 kare. Her karede LiDAR halkalarının dörtte biri 10 taramanın hepsinden
saklanır, kalan LiDAR düğümün kendi koduna (`fuse_depth`) verilir. Yayınlanan derinlik görüntüsü, odometrinin
yorumladığı gibi kamera görüntüsü sayılıp kalibrasyonla LiDAR'ın bakışına taşınır ve saklanan halkaların en
yeni taramadaki noktalarıyla karşılaştırılır; kameranın göremediği noktalar böylece doğru cevabı bozmaz.
Hata: bütün ayarların değer verdiği 249 125 noktada medyan mutlak fark. Tez (hepsi kapalı) 0.249 m, hepsi
açık 0.239 m.

| Düzeltme | Yalnız o açık | Hepsi açıkken yalnız o kapalı |
|---|---|---|
| 1 son adımda LiDAR | 0.241 m | 0.237 m |
| 2 LiDAR'ı silmeme | 0.249 m | 0.238 m |
| 3 boşluk dolgusu | 0.243 m | **0.336 m** |
| 4 720p bant | **0.378 m** | 0.227 m |
| 5 kalibrasyon | 0.292 m | **0.337 m** |
| 6 pikselde en yakın | 0.243 m | 0.239 m |
| 7 kenar sarması yok | 0.247 m | 0.244 m |

Yalnız LiDAR ile LiDAR + stereo, aynı noktalarda:

| Yöntem | Medyan hata | %10 içinde | Kapsama |
|---|---|---|---|
| Yalnız LiDAR: doğrusal ara değerleme, LiDAR'ın bakışında yapılıp kameraya taşınır | 0.208 m | %66.0 | %79 |
| Yalnız LiDAR: doğrusal ara değerleme, kamera görüntüsünde | 0.301 m | %54.5 | %81 |
| LiDAR + ZED: PG, hepsi açık | 0.239 m | %64.6 | %59 |
| Tanı: LiDAR + ZED, süzgeçsiz (PG yineleme sayısı 0) | 0.209 m | %70.3 | %57 |

- Düzeltmelerle LiDAR yayına giriyor: LiDAR piksellerinin değerini 5 cm içinde koruyan pay %5'ten %88'e çıkıyor.
- Boşluklardaki doğruluğu belirleyen 3 ve 5: hepsi açıkken birini kapatmak hatayı ~0.10 m artırıyor.
  5 tek başına kötüleştiriyor; 3'le birlikte gerekli.
- 1, 2, 6, 7 boşluklarda belirgin fark yaratmıyor (1 ve 2 yalnız LiDAR piksellerini değiştiriyor).
- PG'nin süzgeç adımları ZED'in ölçtüğü yerlerde hatayı artırıyor (süzgeçsiz 0.209 m, süzgeçli 0.239 m).
  4 bu yüzden kötüleştiriyor: bandın eklenen satırlarında eskiden ZED'in ham değeri yayınlanıyordu.
- Küçük boşluklarda (girdi LiDAR'a ≤10 piksel) stereo, büyük boşluklarda LiDAR'ın kendi bakışındaki ara
  değerleme daha doğru. PG yalnız ZED'in ölçtüğü yerde yayın yaptığı için kapsaması daha düşük.

Ölçüm betiği repoda değil (`results/lidar_olcum/duzeltme_olcum.py`). Odometri (APE) bu dalda henüz ölçülmedi.

## Çalışma düzeni

`main` dalı başlangıç hâlidir. Her değişiklik ayrı bir dalda yapılır, ölçülür, sonra birleştirilir.
