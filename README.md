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
| `docs/hipotez_durumu.md` | hipotez durumu günlüğü (`hipotez-testleri` dalı; `results/hipotez_durumu.md`'nin her güncellemedeki kopyası) |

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
| `LU_MAX_NOKTA` | LU'da tarama başına en çok nokta; `0`: ilk taramanın boyu, daha büyük taramaların sonu atılır (bilinen sorun 5); `32000`: hiçbir nokta atılmaz | `0` |
| `PG_ITER` | I, PG yineleme sayısı | 10 |
| `PG_FILTER`, `PG_NCUTOFF` | PG alçak geçiren süzgeci | gaussian, 0.16 |
| `PG_CROP_TOP/BOTTOM/LEFT/RIGHT` | PG'nin kırptığı kenar payları (piksel); tezin 1080p değerleri 250, 320, 70, 10. `PG_AUTO_CROP` açıkken yalnız LiDAR'sız karede kullanılır | 167, 213, 47, 7 |
| `PG_DIFF_MAX` | ZED ile LiDAR arasında izin verilen en büyük fark (m) | 50 |
| `PG_FINAL_FORCE`, `PG_KEEP_LIDAR`, `PG_HOLE_FILL`, `PG_EXTRINSIC`, `PG_NEAREST`, `PG_LPF_PAD`, `PG_AUTO_CROP` | PG düzeltmeleri, [aşağıda](#pg-düzeltmeleri-pg-duzeltmeleri-dalı) | hepsi açık |
| `PG_FILL_BETWEEN`, `PG_FILL_TAU` | iki LiDAR çizgisi arasını doldurma (9. düzeltme) ve aynı yüzey sınırı (0.2 = %20; -1.0 = sınır yok; ondalıklı yaz) | `false`, `0.2` |
| `PG_VISIBILITY`, `PG_VISIBILITY_TAU` | görünürlük kontrolü (10. düzeltme) ve sınırı (0.2: nokta önündeki yüzeyden en az %20 uzaksa atılır; ondalıklı yaz) | `false`, `0.2` |
| `PG_LPF_MASKELI` | maskeli (normalize) süzgeç (12. düzeltme): ZED'in ölçmediği LiDAR'sız pikseller süzgeçte sıfır ağırlıklı | `false` |
| `PG_REHBER`, `PG_REHBER_R`, `PG_REHBER_EPS` | kenara duyarlı yayılma (14. düzeltme): süzgeç adımı gri kamera rehberli ağırlıklı rehberli süzgeç; yarıçap (px) ve eps (gri 0–1; ondalıklı yaz) | `false`, `4`, `0.001` |
| `PG_ZED_AGIRLIK` | ZED'in her yinelemede yumuşak geri konması (13. düzeltme), a: (1 − a)·x + a·ZED; ondalıklı yaz | `0.0` |
| `PG_BOSLUK_GECERSIZ`, `PG_BOSLUK_R` | PG'den sonra ZED'in ölçmediği ve r px içinde girdi LiDAR'ı olmayan pikselleri sil (11. düzeltme); varsayılan ayarda etkisiz, `PG_FILL_BETWEEN=true` ile anlamlı | `false`, `3` |
| `ICP_DENEY` | `ICP_ODOM=true` iken ek deney kolları (boşlukla ayrılmış): `kontrol lidar_pikseli zed seyrek eslesme eslesme_kontrol`; aşağıda | boş |
| `GORSEL_DENEY` | ek görsel odometri kolları (boşlukla ayrılmış): `pg_son seyrek1 seyrek10 pg_ekf pg_teker pg_teker_olcek`; aynı `rgbd_odometry` ayarı, yalnız derinlik kaynağı farklı; aşağıda | boş |
| `ODOM_BILGI` | `true`: görsel kolların `odom_info_lite` konusu da kaydedilir (kare başına derinliği geçerli nokta, inlier, iz kaybı) | `false` |
| `ZED_IMU_GOVDE` | `true`: ZED IMU'su gövde kuralında (z yukarı) yerleşir; `false`: tezdeki gibi kameranın optik çerçevesiyle aynı; bilinen sorun 13 | `false` |
| `LU_LIDAR_OFFSET` | `true`: LU, LiDAR'ın `base_link`'e göre konumunu (0.04, 0, 0.3787 m) hesaba katar; aşağıda | `false` |
| `ICP_ODOM` | `true`: yalnız derinlikten ICP odometrisi yapan iki kol daha koşar (`pg_derinlik`, `lidar`; aşağıda) | `false` |
| `ODOM_SIFIRLA` | `N > 0`: görsel kollarda `Odom/ResetCountdown=N`; N ardışık karede odometri hesaplanamazsa son başarılı pozdan yeniden başlar (kayıp sırasındaki yol APE'ye hata olarak girer). Boşken verilmez (RTAB-Map varsayılanı 0: iz kaybolursa bir daha başlamaz) | boş |
| `ODOM_3DOF` | `true`: bütün odometri kollarında `Reg/Force3DoF`; odometri düzlemde kalır (z, roll, pitch 0); bilinen sorun 15. Görsel kollar bununla ilk ~9 s'de izini kaybediyor (2/2 koşu) | `false` |
| `ODOM_F2M_YERCEKIMI` | `true`: görsel kollar (zed, pg) F2F yerine F2M; yerel BA'ya her karede IMU'dan yerçekimi bağı; `ZED_IMU_GOVDE=true` ister; bilinen sorun 15 | `false` |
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

**Bölüm bölüm ölçütler** (`scripts/bolum_degerlendir.py`; değerlendirme betiği kendiliğinden çalıştırır, `ozet.txt`
değişmez). GPS-RTK yolu, yön değişim hızına göre düz sıralar ve dönüşler diye bölünür (`--esik`, varsayılan
5 °/s; 2 m'lik parçalar; bölümler yalnız GPS'ten çıkar, bütün kollar aynı bölümlerle değerlendirilir). Her kol ve
bölüm türü (`hepsi`, `duz`, `donus`) için `degerlendirme/bolumler.txt` ve `bolumler.csv` (bölümler tek tek
`bolum_listesi.csv`'de, çizimi `bolumler.png`):

- `ape_yatay`, `ape_dikey`: APE'nin aynı hizalamayla yatay ve dikey parçaları (APE² = yatay² + dikey²).
  `hizalama_egim_derece`: hizalamanın odometriyi yataydan eğdiği açı.
- `donus_orani`: odometrinin ölçtüğü dönüş açılarının GPS'inkine oranı (1: tam; 0.98: %2 eksik).
- `yon_kaymasi_derece_100m`: bölümler boyunca biriken yön hatası (mutlak), 100 m başına; `_net` işaretli hâli.
- `yol_orani`: odometrinin yol uzunluğunun GPS'inkine oranı.
- `ape_yalniz`, `ape_yalniz_yon`, `ape_yalniz_uzunluk`: GPS yoluna yalnız o türün yön ve/veya uzunluk hataları
  eklenince çıkan yatay APE. Bu paylar toplanmaz; türlerin hataları birbirini götürebilir.

**GPS çerçevesi** (`GPS_CERCEVESI=true ./scripts/citrusfarm_degerlendir.sh <RUN_NAME>`, varsayılan kapalı).
Veri seti, GPS-RTK konumunun alıcının merkezine ait olduğunu ve ATE'den önce kestirimlerin GPS çerçevesine
taşınması gerektiğini söylüyor. Varsayılan değerlendirme `base_link` konumunu doğrudan alıcının konumuyla
karşılaştırır. Seçenek açıkken her poz alıcıya taşınır: p + R·l, l = base_link → gps_rtk = (−0.18, 0, 0.5317) m
(veri setinin `04` ve `05` kalibrasyonları; `scripts/tum_gps_cercevesi.py`; (0,0,0) iz kaybı pozları olduğu gibi
kalır). Çıktılar `degerlendirme_gps/`'e yazılır, `degerlendirme/` değişmez. 29 tam koşuda APE_temiz farkı (GPS
çerçevesi − varsayılan): görsel kollar ortalama −0.019 m (−0.066 … +0.036), ICP kolları −0.036 m (−0.090 …
+0.019), göreli −%0.3; yol oranı en çok 0.0016, hizalama eğimi en çok 0.01° değişiyor. `DEG_NICE=<n>`:
container'daki değerlendirme süreçlerinin nice değeri (varsayılan 0).

Birden çok koşunun ortalaması: `python3 scripts/bolum_degerlendir.py --ozet results/<ad>_*` (koşu adının
sonundaki `_<sayı>` atılarak gruplanır; `--csv dosya` bütün satırları da yazar).

İki kol aynı oynatmadan beslenir: `/rtabmap/zed/odom` yalnız ZED derinliğiyle, `/rtabmap/pg/odom` PG
derinliğiyle. Renkli görüntü, kalibrasyon ve IMU iki kolda da aynıdır.

`ICP_ODOM=true` iken aynı oynatmadan iki kol daha beslenir. İkisi de yalnız derinlik kullanır (kamera
görüntüsü ve IMU yok) ve aynı yöntemle, RTAB-Map'in ICP odometrisiyle (`icp_odometry`) çalışır:

- `/rtabmap/pg_derinlik/odom`: PG'nin derinlik görüntüsünden nokta bulutu (her 4 pikselden biri) ve aynı
  zamana en yakın ham LiDAR taramasından kameranın görmediği noktalar (`sfitc/pg_bulut.py`). PG'nin çıktısı
  kameranın görüntüsü olduğu için yan ve arkadaki LiDAR noktaları onda yok; taramanın ~%70'i (kamera
  yaklaşık -47° … 51° azimutu görüyor). Böylece lidar kolundan tek farkı kameranın gördüğü bölge.
  Görsel PG kolu (`/rtabmap/pg/odom`) PG derinliğini renkli görüntü ve IMU ile kullanır.
- `/rtabmap/lidar/odom`: ham VLP-16 taraması (`/velodyne_points`), LU ve odometri kullanılmadan.

**Görsel deney kolları (`GORSEL_DENEY`):** `zed` ve `pg` kollarıyla aynı `rgbd_odometry` ayarı (F2F, ORB, IMU,
`Odom/ResetCountdown=0`); yalnız derinlik görüntüsü değişir. Her zincirin LU'su ve PG düğümü ayrı adla ve ayrı
konularla koşar (`gorsel_deney` penceresi); ana hat değişmez. Odometri `/rtabmap/<ad>/odom`.

| Kol | Derinlik görüntüsü |
|---|---|
| `pg_son` | Aşama 1'in son PG değişkeni: LU = 1, `LU_MAX_NOKTA=32000`, `PG_LPF_MASKELI=true`, `PG_ZED_AGIRLIK=0.25`, `PG_ITER=5`; öteki PG ayarları ana hattınki (`/islam/son/pg_depth`) |
| `seyrek1` | yalnız LiDAR pikselleri, geri kalanı geçersiz; aynı LU = 1 sınırsız zincirin PG düğümünün girdi görüntüsü (`/islam/son/vlp_depth`, `publish_aux`) |
| `seyrek10` | yalnız LiDAR pikselleri; LU = 10, `LU_MAX_NOKTA=32000` (`/islam/s10/vlp_depth`; bu zincirin PG çıktısı kullanılmaz) |
| `pg_ekf` | `pg_son`'un PG ayarı, ama LU = 10 ve taramalar tekerlek odometrisi yerine EKF ile taşınır (`/islam/ekf/pg_depth`). EKF: robot_localization `ekf_node`, `config/citrusfarm_ekf_lu.yaml`; girdiler `zed` kolunun VO'su (diferansiyel, 6 serbestlik), tekerlekten yalnız ileri hız, ZED jiroskobu; kovaryanslar `scripts/lu_ekf/ekf_kovaryans.py`'den (çevrimdışı denemeyle aynı, k = 10). Çıktı `/ekf/odom`, kayda girer. `ZED_IMU_GOVDE=true` ister |
| `pg_teker` | `pg_ekf`'nin eşi: aynı PG ayarı ve LU = 10 (`LU_MAX_NOKTA=32000`), ama taramalar tekerlek odometrisiyle taşınır (`/islam/t10/pg_depth`); LU = 10'un etkisini EKF'ninkinden ayırmak için |
| `pg_teker_olcek` | `pg_teker` + ZED ölçek düzeltmesi (`pg_zed_olcek=kutu`: PG'den önce ZED derinliği, derinlik kutularında girdi LiDAR piksellerine uydurulur) (`/islam/t10o/pg_depth`) |

**Deney kolları (`ICP_DENEY`):** `pg_derinlik` kolunun aynısı (`pg_bulut` + ICP); yan ve arka hep ham LiDAR,
yalnız kameranın gördüğü bölge değişir (`pg_bulut` parametresi `on_kaynak`). Amaç, PG'yi eklemenin ICP
odometrisini neden değiştirdiğini bir seferde tek bir şeyi değiştirerek ayırmak. Odometri `/rtabmap/d_<ad>/odom`.

| Kol | Kameranın gördüğü bölge | `pg_derinlik` ile farkı |
|---|---|---|
| `kontrol` | ham LiDAR noktaları (bulut ham taramanın aynısı) | `lidar` kolundan tek farkı damga ve eşleşmenin PG görüntüsünden gelmesi |
| `lidar_pikseli` | PG, yalnız en yeni taramanın LiDAR noktalarının düştüğü piksellerde | LiDAR çizgileri arasındaki PG değerleri yok, nokta sayısı LiDAR kadar |
| `zed` | PG'siz ham ZED derinliği (her 4 pikselden biri) | PG füzyonu yok, stereo derinliğin kendisi |
| `seyrek` | PG, her 16 pikselden biri | öndeki nokta sayısı ~16 kat az |
| `eslesme` | taramanın bütün noktaları + taramanın boş bıraktığı hücrelere PG | eşleştirme `eslesme=tarama` (aşağıda) |
| `eslesme_kontrol` | ham LiDAR noktaları, hiçbir şey eklenmez | eşleştirme `eslesme=tarama`; bulut ham tarama mesajının kendisi, `lidar` koluyla aynı sonucu vermeli |

`eslesme` kolları `pg_bulut`'u `eslesme=tarama` ile çalıştırır: görüntü değil tarama sürer. Her tarama bir kez
kullanılır; bulut ham tarama mesajının kendisidir (damgası, LiDAR çerçevesi, bütün noktaları ve `intensity`/`ring`
alanları aynen), eklenen noktalar sonuna konur (bu noktaların `intensity`/`ring` alanları 0). Kameranın gördüğü bölgede taramanın hiçbir noktasının düşmediği 4x4 piksel hücrelerine, taramaya zamanca
en yakın PG karesinin derinliği eklenir. En yakın kare 0.1 s'den uzaksa tarama ham yayınlanır (günlükte sayılır).

ICP ayarları (`sensor_system/config/citrusfarm_icp_odom.yaml`) RTAB-Map'in kendi 3B LiDAR örneğinden aynen
alındı; bu veriye göre ayarlanmadı. Taramalar düzeltilmiyor (deskew), çünkü kayıttaki LiDAR noktalarında
ölçüm zamanı yok. Değerlendirme bu kolları kayıtta varsa kendiliğinden ekler.

**LU'yu denetlemek:** `./scripts/lu_kontrol.sh` LU'yu kaydın 40–75. saniyeleriyle (robotun ilk 180°
dönüşü) tek başına çalıştırır ve çıktısının her parçasını ham taramayla karşılaştırır. Her parça için üç
adaydan hangisine uyduğunu yazar: ham tarama (`x`, tezin ROS 1 kodu), aracın mutlak yönü kadar döndürülmüş
(`R_i x`, `citrusfarm` dalının kodu) ya da odometriyle en yeni taramanın çerçevesine taşınmış
(`R_nᵀ (R_i x + p_i − p_n)`, bu dal). `LU=py` ile `sfitc/lu.py`'yi denetler.

**LiDAR'ın `base_link`'e göre konumu (`LU_LIDAR_OFFSET`, seçenek):** Odometri `base_link`'in pozunu veriyor,
LiDAR ise ondan b = (0.04, 0, 0.3787) m uzakta. LU bunu varsayılan olarak yok sayar; açılınca tarama önce b
kadar kaydırılıp taşınır, sonra geri alınır: `R_nᵀ (R_i (x + b) + p_i − p_n) − b` (`lu.cpp` ve `lu.py`,
parametreler `lidar_offset_x/y/z`; üçü de 0 iken çıktı öncekiyle bit bit aynı). LiDAR'ın `base_link`'e göre
dönüklüğü yok sayılır (CitrusFarm'da birim). Etkisi yalnız robot dönerken: |(R_nᵀ R_i − I) b| ≈ 2·4 cm·sin(Δψ/2).
`lu_kontrol.py` bunu dördüncü aday (`ofsetli`) olarak yazar. Kaydın 40–75. saniyelerinde (pencerede en çok 25°
dönüş) eski taramalar en çok 1.7 cm kayıyor. Ağaç noktalarının en yeni taramaya uzaklığı (`results/lu_ofset/
hizalama.py`, 34 an) b'siz 16.25 cm, b'li 16.29 cm; pencerede ≥10° dönülen 7 anda 15.67 / 15.82 cm (b'li 3/7'de
daha iyi). Yani fark tekerlek odometrisinin dönüşteki hatasının altında kalıyor; APE'ye etkisi ölçülmedi.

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
   Sabit bir bant da yetmiyor: kamera LiDAR'dan ~16 cm aşağıda ve ~20 cm önde olduğu için LiDAR'ın aynı ışını
   nesne yaklaştıkça görüntüde yukarı kayıyor (+15° ışını 20 m'de satır 206, 1 m'de satır 63), LU'nun
   biriktirdiği eski taramaların zemin noktaları da görüntünün altına iniyor. **`pg-duzeltmeleri` dalında
   düzeltildi:** bant her karede LiDAR'ın düştüğü alan (`pg_auto_crop`).
5. **`lu.cpp` büyük taramaların sonunu atıyor.** Tarama başına tampon boyu (P) ilk gelen taramanın nokta
   sayısıyla sabitleniyor; sonraki taramaların P'den fazla noktası atılıyor. CitrusFarm'ın ilk taraması
   21022 nokta, sonrakiler ~25000: tam koşuda her taramanın ortalama %16'sı atılıyor, bunların ~%30'u
   kameranın gördüğü açıda. (`lu.py`'de bu sorun yok.) Tam koşularda P hep 20 930 (bag'in ilk taraması). Atılan dilim
   taramanın sonu ve taramanın dikişiyle birlikte dönüyor; zaman zaman kameranın gördüğü yere düşüyor: kameradaki LiDAR
   pikselleri sınırsız LU'ya göre t = 525 s'de %36 az (görüntünün sağ üçte biri boş), t = 807 s'de %21 az, t = 273 s'de
   aynı (`scripts/pg_harness/lu_kesme_bak.py`). Seçenek (varsayılan kapalı): `LU_MAX_NOKTA` (lu `max_points_per_scan`);
   0 önceki davranış, 32000 ile hiçbir nokta atılmaz. Odometriyle henüz koşulmadı.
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
10. **LiDAR çizgilerinin arası yayında boş kalıyor.** PG'nin kendi sonucu bantta tam dolu, ama yayından önce ham
    ZED'in ölçmediği her piksel siliniyor (7. düzeltme yalnız LiDAR piksellerinin kendisini koruyor). Yayında
    bantta boş kalan piksellerin hepsi ZED'in ölçmediği yer; yaklaşık yarısı iki LiDAR çizgisinin arasında.
    **`pg-duzeltmeleri` dalında seçenek olarak eklendi** (`pg_fill_between`, varsayılan kapalı; ölçülüyor).
11. **LU'nun eski taramaları kameradan görünmeyen noktalar getiriyor.** LU son 10 taramayı (~0.9 s) robotun
    hareketi kadar kaydırıp birleştiriyor. Robot ilerledikçe eski taramalar, şimdi önünde başka bir yüzey olan
    yerleri görmüş oluyor (ör. öndeki ağacın arkası). Bu noktalar kameraya düşürülünce öndeki yüzeyin üstüne
    geliyor; pikselde en yakın nokta kalsa da öndeki yüzeyin noktaları her pikseli kaplamadığı için aradaki
    piksellerde arkadaki nokta kalıyor. t = 93.4 s'de sol öndeki ağaçta (en yeni tarama ve ZED 3.5–3.6 m)
    15 m'den uzak 513 LiDAR pikseli var (45–59 m), hepsi 0.1–0.9 s önceki taramalardan.
    **`pg-duzeltmeleri` dalında seçenek olarak eklendi** (`pg_visibility`, varsayılan kapalı).
12. **LU eski taramaları yalnız düzlemde kaydırıyor.** `citrusfarm.yaml` LU'ya tekerlek odometrisini
    (`/jackal_velocity_controller/odom`) veriyor; bunda yalpa, yunuslama ve yükseklik yok (LU'nun uyguladığı
    dönüşümde üçü de 0). Yolda zemin taramadan taramaya 1–4° eğiliyor; eski taramaların zemin noktaları şimdiki
    zeminin birkaç on cm altına ya da üstüne düşüyor. Düzeltilmedi.

13. **ZED IMU'sunun çerçevesi optik kabul ediliyor.** `citrusfarm_tf.launch.py` (tezin `all.launch`'ındaki
    gibi) `zed2i_imu_link`'i `zed2i_base_link`'le aynı sayıyor; zincirde `zed2i_base_link` kameranın optik
    kuralında (z ileri). Kayıttaki IMU verisi ise gövde kuralında: duruyorken ivmeölçer kendi +z'sinde
    9.75 m/s² ölçüyor. Önceki zincirle bu özgül kuvvet `base_link`'te +z'den 90.2° sapıyor (ileriyi gösteriyor);
    U dönüşlerinde jiroskobun baskın ekseni 34 dönüşün 34'ünde `base_link` x. Görsel kolların (zed, pg)
    odometri çerçevesi GPS'e göre 70–108° eğik başlıyor ve APE'lerinin dikey parçası yatay kadar büyük.
    Seçenek `ZED_IMU_GOVDE=true` (varsayılan kapalı): IMU optik çerçeveye göre yalnız döndürülür
    (x_imu = z_opt, y_imu = −x_opt, z_imu = −y_opt); kayıtta fabrika kamera-IMU dönüşümü olmadığı için öteleme
    0, eksenler tam paralel varsayılır. `scripts/imu_kontrol.py` ile denetim: özgül kuvvet +z'den 1.2°;
    U dönüşlerinde baskın eksen 34/34 z, işaret 34/34 GPS'le aynı, jiroskop / GPS dönüş açısı medyan 0.989;
    bütün parçalarda `base_link` ω_z ile GPS yön hızı korelasyonu +0.983 (önceki zincirle +0.004).
    Veri setinin IMU-kamera kalibrasyonu (`02-imu-cam-result.yaml`) Microstrain GX5 ile Blackfly arasında; ZED
    IMU'su için kalibrasyon yok. Microstrain'in verisi (`/microstrain/imu/data`, 200 Hz) veri setinin
    `base_*.bag` dosyalarında var (01_13B_Jackal'ın üç parçasında 257 428 mesaj, Velodyne'le aynı 1286.9 s);
    buradaki dönüştürülmüş kayıtta yok.

14. **Blackfly → ZED sol dönüşümünün quaternion'u Kalibr sonucundan 0.175° farklı.** `citrusfarm_tf.launch.py`'deki
    `flir_blackfly -> zed2i_base_link` (tezin `all.launch`'ı ve veri setinin kalibrasyon sayfasındaki değer)
    quaternion'unun z bileşeni 0.0031; resmi dosyanın (`01-multi-cam-result.yaml`, cam1 = ZED2i sol,
    `T_cn_cnm1`'in tersi) verdiği 0.0016. Öteleme ve x, y bileşenleri aynı. Bileşik velodyne → ZED sol
    (PG'nin TF'ten okuduğu) dönüşümde fark: öteleme 0.01 cm; dönme 0.175°, kameranın optik ekseni etrafında
    (araca göre roll), yaw 0.002°. LiDAR noktaları görüntüde medyan 0.05 px, köşelerde en çok 2.3 px kayıyor.
    Diğer bağlar (velodyne → Blackfly, `03`; base_link → velodyne, `05`; velodyne → gps_rtk, `04`; Blackfly →
    Microstrain, `02`) dosyalarla aynı. ZED'in kayıttaki camera_info'su ile Kalibr'in cam1 iç parametreleri
    arasında: fx 525.03 / 527.56, fy 525.03 / 528.56, cx 648.51 / 647.20 (1.3 px, 0.14°), cy 357.39 / 357.25.
    Düzeltilmedi. Denetim: `scripts/kalibrasyon_karsilastir.py <kalibrasyon klasörü> [--bag ...]`; dosyalar
    https://ucr-robotics.s3.us-west-2.amazonaws.com/citrus-farm-dataset/Calibration/results/

15. **Görsel odometri roll ve pitch'i kısıtlamıyor.** Görsel kollar (zed, pg) RTAB-Map'in F2F odometrisini
    kullanıyor (`Odom/Strategy=1`, tezdeki gibi). Kurulu RTAB-Map 0.23.14'te (kaynak: `0.23.14-humble` etiketi;
    `Parameters.h` kurulu olanla bayt bayt aynı) F2F'te IMU iki yerde kullanılıyor: ilk karede başlangıç yönelimi
    (`Odometry.cpp`, `framesProcessed() == 0`) ve her karede dönme tahmini. PnP sonucu 6 serbestlikte kalıyor;
    `OdometryF2F.cpp`'de yerçekimi kısıtı yok. `ZED_IMU_GOVDE=true` ile iki koşuda başlangıç düz, ama SE(3)
    hizalamanın eğimi 27–35° ve dikey APE yataydan büyük (ortalama zed 6.30 / 4.32 m, pg 4.75 / 3.94 m).
    İki seçenek eklendi, ikisi de varsayılan kapalı; koşulmadı:
    - `ODOM_3DOF=true`: bütün kollarda `Reg/Force3DoF=true` (`config/citrusfarm_odom_3dof.yaml`). Kaynakta:
      başlangıç pozunun z, roll ve pitch'i 0 yapılır, IMU'dan geleninki de (`Odometry::reset`); her adımın
      dönüşümünde z, roll, pitch 0 (`Odometry.cpp`); görselde PnP sonucu ve tahmin `to3DoF()` ile x, y, yaw'a
      indirgenir (`Registration.cpp`, `RegistrationVis.cpp`); ICP'de libpointmatcher (kurulu kütüphaneye statik
      bağlı) 2B çözer (`force2D`, `RegistrationIcp.cpp`).
    - `ODOM_F2M_YERCEKIMI=true`: görsel kollarda `Odom/Strategy=0` (F2M), `OdomF2M/BundleAdjustment=1` (g2o),
      `Optimizer/GravitySigma=0.3` (`config/citrusfarm_odom_f2m_yercekimi.yaml`; son ikisi bu derlemede zaten
      varsayılan). Kaynakta: IMU verisi varken her karenin yerel BA'sına o anın IMU yöneliminden bir yerçekimi
      bağı eklenir, anahtar karelerinki saklanır (`OdometryF2M.cpp`); g2o'da `EdgeSBACamGravity`, yalnız roll ve
      pitch'ten kurulur (yaw 0), bilgi matrisi 1/σ² (`OptimizerG2O.cpp`). F2F'ten F2M'e geçiş kendi başına da bir
      değişiklik (yerel öznitelik haritası, anahtar kareler, BA); iki kolu birlikte değiştirir.
      `ZED_IMU_GOVDE=true` değilse `citrusfarm_run.sh` başlamaz.
    Ek parametre dosyaları kolun kendi dosyasından sonra verilir (`scripts/odom_secenekleri.sh`). Üst üste binme
    veri oynatmadan kuru başlatmayla denetlendi: `ros2 param get` ile `Odom/Strategy` 0, `OdomF2M/BundleAdjustment`
    1, `Optimizer/GravitySigma` 0.3, `Reg/Force3DoF` true; temel dosyanın parametreleri değişmedi. RTAB-Map
    başlangıçta yalnız varsayılandan farklı parametreleri yazar; `Odom/Strategy=0` varsayılan olduğu için günlükte
    görünmez, `parametreler.txt`'te görünür.

## PG düzeltmeleri (`pg-duzeltmeleri` dalı)

Bu dal `lu-hareket-telafisi` üstüne kurulu. İlk commit PG'nin çekirdeğini `fuse_depth()` ve `zed_preproc()`
fonksiyonlarına ayırır ki çevrimdışı ölçüm düğümle aynı kodu çağırsın; davranış aynıdır (58 kayıtlı karede
canlı `/islam/pg_depth` ile bit bit aynı). Sonraki commit'lerin her biri bir düzeltme ve bir parametredir.
Parametrelerin varsayılanı tezin davranışıdır; `citrusfarm.yaml` hepsini açar, her biri ortam değişkeniyle
ayrı kapatılabilir.

| # | Düzeltme | `pg` parametresi | `citrusfarm.yaml` | Bilinen sorun |
|---|---|---|---|---|
| 1 | Döngüden çıkarken LiDAR bir kez daha yerine konur | `pg_final_force` | `PG_FINAL_FORCE=true` | 6 |
| 2 | ZED'in ölçmediği ama LiDAR'ın ölçtüğü pikseller silinmez | `pg_keep_lidar` | `PG_KEEP_LIDAR=true` | 7 |
| 3 | ZED'in ölçmediği yerde PG 0 m yerine en yakın LiDAR'dan başlar | `pg_hole_fill` (`inpaint` / `lidar` / `zed`: en yakın geçerli ZED pikseli, seçenek) | `PG_HOLE_FILL=lidar` | 2 |
| 4 | Kırpma bandı 720p'ye ölçeklenir (×2/3) | `mortal_*` | `PG_CROP_*` = 167 213 47 7 | 4 |
| 5 | LiDAR kameraya TF'teki kalibrasyonla düşer | `lidar_extrinsic` (`none` / `tf`) | `PG_EXTRINSIC=tf` | 8 |
| 6 | Bir piksele düşen LiDAR noktalarından en yakını kalır | `lidar_nearest` | `PG_NEAREST=true` | 3 |
| 7 | Süzgeçte kenar sarması yok (kenarlardan yansıtmalı pay) | `pg_lpf_pad` | `PG_LPF_PAD=32` | 9 |
| 8 | Bant her karede LiDAR'ın düştüğü alan (LiDAR piksellerini çevreleyen dikdörtgen) | `pg_auto_crop` | `PG_AUTO_CROP=true` | 4 |
| 9 | ZED'in ölçmediği ama iki LiDAR çizgisi arasında kalan piksellerde PG'nin değeri yayınlanır | `pg_fill_between`, `pg_fill_tau`, `lidar_ring_deg` | `PG_FILL_BETWEEN=false` (seçenek), `PG_FILL_TAU=0.2` | 10 |
| 10 | LU'nun eski taramalarından, LiDAR'ın şimdiki yerinden görünmeyen noktalar atılır | `pg_visibility`, `pg_visibility_tau`, `lidar_raw_topic` | `PG_VISIBILITY=false` (seçenek), `PG_VISIBILITY_TAU=0.2` | 11 |
| 11 | PG'den sonra ZED'in ölçmediği ve r px içinde girdi LiDAR pikseli olmayan yayın pikselleri silinir. Varsayılan ayarda (2 açık, 9 kapalı) yayındaki ZED-geçersiz piksellerin hepsi LiDAR pikseli; hiçbir piksel silinmez (çevrimdışı 240 karede 0). 9 açıkken r = 3 ile yayının %5–11'i (2 kare) | `pg_bosluk_gecersiz`, `pg_bosluk_r` | `PG_BOSLUK_GECERSIZ=false` (seçenek), `PG_BOSLUK_R=3` | 7, 10 |
| 12 | Maskeli (normalize) süzgeç: süz(x·w) / süz(w), w ZED-geçerli ve LiDAR piksellerinde 1, ZED'in ölçmediği LiDAR'sız piksellerde 0; boşluk başlangıcı ZED-geçerli komşulara sızmaz | `pg_lpf_maskeli` | `PG_LPF_MASKELI=false` (seçenek) | 2 |
| 13 | ZED'in her yinelemede yumuşak geri konması: süzgeçten sonra ZED-geçerli piksellerde (1 − a)·x + a·ZED; PG ZED'i yalnız başlangıç olarak kullanıyordu | `pg_zed_agirlik` | `PG_ZED_AGIRLIK=0.0` (seçenek) | – |
| 14 | Kenara duyarlı yayılma: süzgeç adımı FFT alçak geçiren yerine gri kamera görüntüsü rehberli ağırlıklı rehberli süzgeç (He vd. 2013); değerler nesne kenarını geçmez | `pg_rehber`, `pg_rehber_r`, `pg_rehber_eps` | `PG_REHBER=false` (seçenek), `PG_REHBER_R=4`, `PG_REHBER_EPS=0.001` | – |

9\. düzeltmenin kuralı: ZED'in ölçmediği bir piksel, (1) onu içine alan G × 9 piksellik her pencerede LiDAR
noktası varsa ve (2) hemen üstündeki ve altındaki LiDAR çizgisi aynı yüzeydeyse (büyük / küçük ≤ 1 +
`pg_fill_tau`) yayınlanır. G, LiDAR'ın iki halkası arasının (VLP-16'da 2°) görüntüdeki boyunun 1.25 katı:
görüntünün ortasında 23, kenarlarında 37 piksel (halkalar kenara doğru 1/cos(yatay açı) ile açılıyor). Bir
halkanın noktaları görüntüde en çok ~5 piksel aralıklı; 9 piksel bunun yaklaşık iki katı. Gökyüzü gibi üstünde
LiDAR olmayan yer (1) yüzünden, ön plandaki ağaçla arkadaki ağacın arası (2) yüzünden dolmaz.
`pg_fill_tau` negatifse yalnız (1) uygulanır. Yalnız `pg_hole_fill=lidar` ile kullanılabilir.

10\. düzeltmenin kuralı: düğüm ham taramayı da (`lidar_raw_topic`, halka alanıyla) dinler; LU bulutunun damgası
en yeni taramanınki olduğu için ikisi damgayla eşlenir. LU bulutundaki bir nokta, aynı yönde (±0.2°) en yeni
taramanın hemen altındaki ve hemen üstündeki halkanın ölçtüğü uzaklıkların büyüğünden 1 + `pg_visibility_tau`
kattan daha uzaktaysa önünde bir yüzey var demektir ve atılır. Halkalardan biri o yönde bir şey ölçmemişse
(gökyüzü), nokta halkaların üstünde ya da altında kalıyorsa ya da en yeni tarama bulunamazsa nokta tutulur. En
yeni taramanın kendi noktaları hiç atılmaz. Bilinen sorun 12 yüzünden kontrol yolda da nokta atar: şimdiki
zeminin altına düşen eski zemin noktaları (atılanlarda medyan 12 cm altta) şimdiki yerden zeminin arkasında
kalır; üstüne düşenler kalır. Kameranın gördüğü açıda atılan noktaların medyan %79'u zemin yüksekliğinde.

Örnek, yalnız 4. düzeltme kapalı:
`PG_CROP_TOP=250 PG_CROP_BOTTOM=320 PG_CROP_LEFT=70 PG_CROP_RIGHT=10 ./scripts/citrusfarm_run.sh`

### Denetim: her düzeltme işini yapıyor mu

Kayıtlı karelerde (kaydın 40–100. saniyeleri) her düzeltmenin yapması gerekeni yaptığı denetlendi. Bunlar
doğru cevap (ground truth) gerektirmeyen ölçümler:

| # | Düzeltmeden önce | Sonra |
|---|---|---|
| 1 | LiDAR piksellerinde çıktı LiDAR'dan medyan 0.2–0.9 m farklı | fark 0 |
| 2 | bantta LiDAR'ı olan piksellerin %26–57'si yayında siliniyor | hiçbiri silinmiyor |
| 3 | ZED'in ölçmediği bant piksellerinin %69–81'i 0.5 m'nin altında başlıyor | hiçbiri; en yakın LiDAR'dan başlıyor |
| 4 | LiDAR piksellerinin %37'si bantta | %81'i (kalibrasyonla %87'si) |
| 5 | LiDAR piksellerinin %1–14'ü kalibrasyonun gösterdiği piksele düşüyor | hepsi; dönüşüm TF'ten |
| 6 | piksellerin %1–6'sında en eski nokta kalıyor, en yakından 0.5 m'den fazla farklı | en yakın nokta kalıyor |
| 7 | bandın üst kenarına konan 50 m, 10 adımda alt kenarı 24.7 m yükseltiyor | etkisi yok |
| 8 | 720p'ye ölçekli sabit bantta bile LiDAR piksellerinin %13.5'i bandın dışında | hepsi bantta |
| 9 | PG'nin iç sonucu bantta tam dolu, yayında görüntünün %39–53'ü dolu | %20 sınırla %62–66, sınırsız %71–74 (silinenlerin %35–39'u / %53–57'si yayınlanıyor) |
| 10 | t = 93.4 s sol öndeki ağaçta 15 m'den uzak 513 LiDAR pikseli, hepsi eski taramalardan | 58: kalanlarda en yeni taramanın üst halkası o yönde ağaca çarpmamış ya da nokta halkaların dışında; en yeni taramadan atılan nokta 0 |

Hepsi açıkken LiDAR piksellerinin yayında kendi değerini (5 cm içinde) koruyan payı %5'ten %99.9'a çıkıyor
(kalan %0.1: ZED'le farkı `zed_vlp_diff_max`'ı aşan, kodun attığı noktalar). Canlı hatta PG kare başına
medyan 6.3 ms sürüyor, kare düşmüyor; 9. düzeltme açıkken 9.2 ms. 10. düzeltme açıkken canlı hatta (ilk 60 s)
LiDAR ön işleme süresi medyan 4.1 ms'den 5.5 ms'ye çıkıyor (p95 7.3 → 11.0 ms), kare düşmüyor (588 kare);
noktaların %5.2'si atılıyor; ham taraması henüz gelmemiş ilk 6 kare kontrolsüz geçiyor.

Bu veride derinlik için doğru cevap yok; düzeltmelerin doğruluğa etkisi ancak odometri hatasıyla (APE,
GPS-RTK referansı) ölçülebilir. Odometri bu dalda henüz ölçülmedi.

## Çalışma düzeni

`main` dalı başlangıç hâlidir. Her değişiklik ayrı bir dalda yapılır, ölçülür, sonra birleştirilir.
