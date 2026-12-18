# LVIO deneyleri: LVI-SAM ve FAST-LIVO2, derinliğimizin farklı yerlerde kullanımı

Dal `lvio-deneyleri` (ayrı çalışma kopyası `~/papoulis-gerchberg-lvio`). Çıktılar yalnız `results/lvio/` altında.
Ana çalışma kopyasına, `hipotez-testleri` dalına ve mevcut CitrusFarm/KITTI betiklerine dokunulmadı; yalnız yeni dosyalar.

## 1. Yalıtım ve kurulum

- ROS1 Noetic imajı `lvio_noetic:v1` (`docker/lvio/Dockerfile`):
  - GTSAM 4.0.3 (borglab PPA): kaynaktan 4.0.2, Ubuntu 20.04'ün Boost CMake yapılandırmasıyla kurulmuyor.
  - Ceres 1.14 (apt).
  - Sophus a621ff, `so2.cpp` derleme düzeltmesi ve küçük bir `SophusConfig.cmake` ile.
  - rosbags 0.9.23.
- Container `lvio_noetic`:
  - kendi köprü ağı `lvio_net`;
  - ROS master portu 11411;
  - ROS2 container'ıyla ortak süreç yok.
- Ön hesap container'ı `lvio_pg`:
  - `pg_ros2:latest` imajından, ayrı ad, aynı `lvio_net`;
  - çalışma kopyası `/app` olarak bağlı;
  - CitrusFarm verisi ve ana depodaki EKF/başvuru pozları salt okunur.
  - Final yöntemin kodu buradan, aynı parametrelerle çalışıyor.
- Her koşudan önce `kos.sh`, CitrusFarm/KITTI işi (`son_kos`, `izgara_kos`, `citrusfarm_run`, `kitti_kos`, `k_odom_kos`, `faz1.py`, `pg_ros2` tmux oturumu) ya da başka bir LVIO koşusu olup olmadığını denetliyor. Varsa başlamıyor.

Kaynaklar ve yamalar `lvio/KAYNAKLAR.md`, `lvio/patches/`:

| paket | commit | değişiklik |
|---|---|---|
| LVI-SAM (shanpenghui/LVI_SAM_fixed) | 6f83063 | `patches/LVI_SAM_fixed.patch` |
| FAST-LIVO2 (hku-mars) | 0d2c034 | `patches/FAST-LIVO2.patch` |
| rpg_vikit (xuankuzcr) | 6c886c8 | yok |
| livox_ros_driver | — | `lvio/pkgs/livox_ros_driver`: yalnız mesaj tipleri, FAST-LIVO2 Livox SDK'sız derlensin diye |

## 2. Kod değişiklikleri

Bütün değişiklikler parametreli. Parametre verilmezse orijinal davranış korunuyor.

**LVI-SAM**
1. LiDAR → VINS gövdesi (IMU) dönüşü parametre oldu: `lidar_to_imu_q` (x y z w).
   - Orijinal kod bunu iki yerde sabit kuaterniyon (0, 1, 0, 0) olarak kullanıyor: `initial_alignment.h` ve `visualization.cpp`.
   - CitrusFarm'da Microstrain, LiDAR'a göre yaklaşık Rz(180°) dönük; orijinal değer Ry(180°).
   - LiDAR → kamera zaten parametreli (`lidar_to_cam_*`); T_velo_cam'dan dolduruldu.
2. V1/V2: `depth_image_topic` (boş = orijinal).
   - Verilirse öznitelik derinliği, LiDAR bulutundan eşleme (`get_depth`) yerine derinlik görüntüsünde özniteliğin pikselinden okunuyor.
   - Görüntü aynı damgalı kameradan birkaç ms sonra geldiği için en çok 100 ms bekleniyor.
   - Dönen nicelik orijinaldekiyle aynı: optik eksen boyunca derinlik.
   - Orijinaldeki kabul kuralı korunuyor: yalnız 3 m'den uzak derinlikler.

**FAST-LIVO2**
1. `preprocess/vel_time_to_ms`: Velodyne `time` alanını ms'ye çeviren çarpan. Orijinalde sabit `/1000`; bizim alanımız saniye, bu yüzden 1000.
2. `preprocess/zero_time_given`: `time = 0` olan bulut (birikim, A1/A3) olduğu gibi alınıyor. Orijinalde son noktanın zamanı 0 ise zaman, azimut ve halkadan uyduruluyor.
3. V1/V2: `vio/depth_image_topic` (boş = orijinal).
   - Verilirse yeni görsel harita noktaları, LiDAR taramasının ve LiDAR voksel haritasının noktaları yerine derinlik görüntüsünden üretiliyor:
     - Izgara hücresi başına Shi-Tomasi puanı en yüksek ve derinliği geçerli piksel seçiliyor (orijinal seçim ölçütü).
     - Normal, ±3 px komşuların geri izdüşümünden hesaplanıyor.
     - Kovaryans, LiDAR noktalarıyla aynı modelden (`calcBodyCov`, `dept_err` / `beam_err`) geliyor.
   - LiDAR güncellemesi yalnız ham taramayı kullanıyor.
   - Görüntüyle eşleşen derinlik görüntüsü (≤ 5 ms) yoksa o karede yeni nokta eklenmiyor.

Yapılandırma `lvio/kos/yapilandir.py`.
- Kollar arasında yalnız LiDAR konusu, N_SCAN, zaman kipi ve derinlik görüntüsü konusu değişiyor.
- Geri kalanı algoritmaların kendi örnekleri: LVI-SAM `params_*.yaml`; FAST-LIVO2'de dönen 16 halkalı LiDAR örneği `NTU_VIRAL.yaml`.
- Koşudan önce alınan ortak kararlar:
  - Döngü kapama kapalı. LVI-SAM'in LiDAR ve görsel döngüsü kapatıldı; FAST-LIVO2'de döngü kapama yok; karşılaştırılan yöntem de yalnız odometri.
  - GPS kullanılmıyor.
  - Kamera dış kalibrasyonu ve zaman kayması çevrim içi kestirilmiyor (varsayılan).
  - Çöken düğüm yeniden başlatılmıyor (`respawn` kapalı); koşu başarısız sayılıyor.
  - Görselleştirme kapalı.
- FAST-LIVO2, `aft_mapped` iletisini duvar saatiyle damgalıyor. Bu yüzden yörünge, kodu değiştirmeden kendi evo çıktısından (`pose_output_en`, veri zamanı, VIO güncellemesi başına) alınıyor.

## 3. Veri (CitrusFarm 04_13D, 01_13B)

ROS1 bag'leri ROS2 kayıtlarından dönüştürüldü (`lvio/onhesap/`, `results/lvio/bag/<D>/`).
- Bag zamanı her mesajın ROS2 kaydındaki alış zamanı.
- Sıkıştırma yok: `rosbags`'in LZ4 blokları ROS1 `rosbag` ile açılmıyor (`ROSLZ4_DATA_ERROR`).

| bag | konu | içerik |
|---|---|---|
| temel.bag | `/points_raw` | ham VLP-16 taraması: sonlu noktalar, ring, nokta başına zaman (aşağıda) |
| | `/camera/image_raw`, `/camera/camera_info` | ZED2i sol rektifiye görüntü (mono8), camera_info (D = 0) |
| | `/depth/stereo` | ZED derinliği, 16UC1 mm, 20 m'den uzak geçersiz (PG'nin ZED sınırı) |
| | `/gps/odom` | GPS-RTK; yalnız değerlendirme için, koşularda oynatılmıyor |
| imu.bag | `/imu_raw` | Microstrain GX5, yönelim dahil |
| onhesap.bag | `/points_acc10` | final yöntemin 10 tarama birikimi (aşağıda) |
| | `/depth/fused` | final yöntemin birleşik derinliği, her ZED karesi |
| hibrit15.bag | `/points_hyb_a2`, `/points_hyb_a3` | hibrit bulutlar, birleşik noktalar için 15 m sınırı |

**Ham taramada nokta zamanı.**
- Final yöntemin `ideal_lidar` düğümündeki kural kullanıldı (`nokta_zamanlari`): damga taramanın sonu, dönüş 0.1 s, açı kesri azimuttan.
- Başlık damgası taramanın başı; `time` = nokta zamanı − başlık (≥ 0). Süpürme süresi medyanı 99.9 ms.

**IMU damgaları.**
- Microstrain'in başlık damgaları 1 ms çözünürlüklü ve titrek: aralıklar 0–18 ms, nominal 5 ms.
- Ardışık örneklerin %17'si bir öncekiyle aynı damgayı taşıyor; veriler farklı. LVI-SAM'in IMU ön integrasyonu `dt <= 0`'da duruyor (ilk duman testinde düştü).
- Aynı damgalı ardışık örnekler, bir sonraki farklı damgaya kadar eşit aralıkla yayıldı. Veri atılmadı; en büyük kayma 7 ms.

**Birikim ve birleşik derinlik** (`pg_onhesap.py`).
- Kod ve ayarlar makalenin final derinlik testiyle aynı (`scripts/pg_harness/final_h8.sh`: `faz1.py --varyant M_a25_i5 --girdi H10@ti --deskew ti --gorunurluk 0.2`), ama halka saklanmadan:
  - 10 tarama;
  - tekerlek + Microstrain IMU EKF pozları;
  - deskew ve LiDAR ofseti;
  - görünürlük denetimi tau 0.2;
  - maskeli PG (ZED ağırlığı 0.25, 5 yineleme);
  - kare eşleme `faz1.py`'deki gibi.
- Birikim ring'i koruyor; `time` = 0, `intensity` = 0 (birikim yalnız konum tutuyor).
- En yeni taramanın noktaları önde: LVI-SAM menzil görüntüsünde hücre başına ilk nokta kalıyor.
- 04 sonuçları:
  - 7627 birikim, nokta medyanı 253 bin;
  - görünürlükle atılan medyan %4.0;
  - 7682 birleşik kare, geçerli piksel medyanı 433 bin;
  - PG kare başına medyan 6.0 ms, p95 7.5 ms.

**Hibrit** (`hibrit.py`).
- Görüş alanı içinde (LiDAR çerçevesinde |azimut| < 51°) noktalar birleşik derinlik görüntüsünden geri izdüşürülüyor.
- Kare ile başvuru anı arasındaki hareket EKF pozlarıyla telafi ediliyor (birikimle aynı kaynak).
- Menzil sınırı 15 m.
- Yapay halka: yükselme 1° kutular, −35°..35° (70 kutu), halka = 16 + kutu, N_SCAN = 86. Yatayda 0.2°; hücre başına en yakın nokta.
- Görüş alanı dışı:
  - A2: ham tarama (zaman ve intensity korunuyor);
  - A3: 10 tarama birikimi (`time` = 0).
- 04'te ön nokta medyanı 21 bin. Arka nokta medyanı A2'de 19 bin, A3'te 195 bin. 9 taramada kayıt başında birleşik kare yok; bunlar yalnız arka bölümle yazıldı.

## 4. Doğrulama (koşulardan önce, `lvio/araclar/`, `results/lvio/dogrulama/`)

- **Dış kalibrasyon.** Resmi `citrusfarm_tf` zincirinden `disparam.json`.
  - LiDAR'ın görüntüye izdüşümü 4 karede ağaç gövdeleri ve zeminle hizalı (`izdusum_*.png`).
  - LiDAR / ZED derinlik medyan oranı 1.02–1.05; bir karede 1.21 (uzak sıra sonu).
- **IMU yerçekimi.** İlk 3 s'nin ortalama ivmesi (−0.47, −0.16, 9.79) m/s².
  - LiDAR çerçevesinde LiDAR yer düzlemi normaliyle arasındaki açı 1.4°.
  - IMU yöneliminden beklenen yerçekimiyle açı 0.2°: yönelim, gövde → dünya ENU kuraliyla tutarlı.
- **IMU–LiDAR zamanı.** Ardışık taramaların ICP sapma hızı ile jiroskop (LiDAR z) arasındaki çapraz ilintiyle ölçüldü (ilk 300 s):
  - en iyi kayma −0.04 s (ilinti 04'te 0.994, 01'de 0.996);
  - damga taramanın sonu olduğundan beklenen −0.05 s (taramanın ortası);
  - yani IMU ile LiDAR ~10 ms içinde eşzamanlı ve damga kuralı doğrulanıyor.
  - Teker odometrisi IMU'dan 0.1 s geride (ilinti 0.97); LVIO'da kullanılmıyor.
- **Kamera.** Görüntü damgası tarama sonundan medyan +3 ms.
- **Duman testi** (04'ün ilk 60 s'si). 6 kol × 2 algoritma koştu, hiçbiri ıraksamadı; yatay APE 0.08–0.22 m.
- **Derinlik kullanımı.**
  - FAST-LIVO2'de eşleşen derinlik görüntüsü V1'de 500/500, V2'de 495/500 karede bulundu.
  - LVI-SAM'de derinlik alan öznitelik payı:
    - A0 (LiDAR) %34;
    - V1 (stereo) %3;
    - V2 (birleşik) %7.
  - Bu fark veriden geliyor. Öznitelik piksellerinin %91'inde (V1) / %83'ünde (V2) görüntüde geçerli derinlik yok:
    - ZED derinliği bu karelerde pikselin %20–49'unda geçerli, geçerli değer medyanı 1–2.6 m (çoğu yakın zemin);
    - öznitelikler ağaç tacındaki dokuda toplanıyor;
    - birleşik görüntünün geçerlilik maskesi ZED-geçerli ∪ LiDAR bandı (final yöntemin yayını);
    - geri kalanı LVI-SAM'in 3 m kuralı.

## 5. Değerlendirme

`lvio/degerlendir/deg.py`, `ozet.py`. Ölçüler makalenin kodundan (`scripts/bolum_degerlendir.py`, `scripts/cozunurluk_ozet.py`):
- Kestirim base_link'e taşınıyor. Makalede de RTAB-Map'in base_link pozu GPS alıcısıyla doğrudan karşılaştırılıyor.
- Eşleştirme evo -a gibi (t_max 0.05 s); SE(3) Umeyama, ölçek yok.
- Ölçüler: yatay APE, 3B APE, yatay yol oranı, RPE (GPS yolunda 10 m: öteleme %, yön °/10 m).
- **Başarısızlık** (koşudan önce yazıldı): düğüm oynatma bitmeden öldüyse, pozlar kaydın %90'ından azını kapsıyorsa ya da pozlar arasında 5 s'den uzun boşluk varsa. **Iraksama:** yatay APE > 20 m.
- **Süre:** düğümlerin toplam CPU süresi / oynatılan tarama. LVI-SAM'de ayrıca çıktı gecikmesi (kayıt zamanı − damga; en küçüğü çıkarılmış).
- **Testler:**
  - Kolun A0'a göre ve makalenin yöntemine (Fused 10 scans + RTAB-Map, `son<D>_k`) göre yatay APE farkı.
  - Koşular ayrı oynatmalar; eşleme koşu sırasıyla (k ↔ k). İşaret testi ve kesin eşli permütasyon p'si bu eşlemeyle veriliyor.
  - Eşlemeden bağımsız iki örneklem kesin permütasyon p'si de veriliyor.
  - Not: makalenin 04 koşuları pratikte belirlenimci (koşular arası en büyük konum farkı 0.46 mm, yatay APE hepsinde 3.95 m). 01'de koşular farklı (1.89–3.52 m).

## 6. KITTI

Diskte yalnız `*_sync` ham sürüşler var (OXTS 10 Hz). 100 Hz OXTS içeren `*_extract` sürüşleri yok. İndirmek için KITTI sitesine kayıt gerekiyor. Spesifikasyondaki koşula göre KITTI atlandı.

## 7. Sonuçlar

(Faz 1 ve Faz 2 tabloları aşağıya eklenecek.)

**Durum (2026-12-18 14:26): seri durduruldu** (öncelikli iş: KITTI zengin deneyi, `docs/lvio_kitti_zengin.md`).
- Faz 1 (`asama.sh f1 "04 01" "A0 V2" 3`): 24 koşudan 21'i bitti; 04'ün 12 koşusu ve 01'in 9 koşusu (`f1_*_01_1`, `f1_*_01_2`, `f1_lv_A0_01_3`). Başarısız 0, ıraksayan 0.
- Kalan 3 koşu: `f1_lv_V2_01_3`, `f1_fl_A0_01_3`, `f1_fl_V2_01_3`. Sürdürmek için: `asama.sh f1 "01" "A0 V2" 3 3` (var olan koşular atlanır).
- Faz 2 başlatılmadı.
