# KITTI'de kanal sayısının etkisi: LVI-SAM ve FAST-LIVO2 (yalnız ham LiDAR)

Dal `lvio-deneyleri`, kod `lvio/kitti/`, çıktılar `results/lvio/kitti_kanal/`. PG, birikim ya da başka bir ek yöntem yok:
her koşuda yalnız ham LiDAR taraması (kanal maskesiyle), IMU ve sol kamera. Konteyner ve algoritma derlemeleri CitrusFarm
LVIO deneyiyle aynı (`docs/lvio_deneyleri.md` §1–2). `hipotez-testleri` dalındaki KITTI betiklerine dokunulmadı; `k_ortak.py`
ve `k_odom_degerlendir.py` yalnız içe aktarılarak kullanıldı.

Önceki koşu denetimi: bu dalda LVI-SAM/FAST-LIVO2 KITTI koşusu yoktu; ana depodaki KITTI koşuları (`~/veri/kitti/odom`) yalnız RTAB-Map.

Sıra: CitrusFarm LVIO serisi `f1_lv_V2_04_3` bittikten sonra duraklatıldı (`results/lvio/DURAKLAT`; `kos.sh` bu dosya
varken yeni koşu başlatmıyor). Sıradaki koşu `f1_fl_A0_04_3`; bu iş bitince dosya silinip seri kaldığı yerden sürecek.

## 1. Veri

Diziler 05, 07, 09 = `2011_09_30_drive_0018` (kare 0–2760), `_0027` (0–1100), `_0033` (0–1590).

### IMU (OXTS)

- `*_sync` verisindeki OXTS kare başına (10 Hz). `*_extract` sürümünde 100 Hz:
  - zip içeriği HTTP aralık istekleriyle listelendi (0027: 1113 kareye 11 557 OXTS dosyası);
  - sonra her zip'ten yalnız `oxts/` klasörü çıkarıldı (`/dataset/kitti/raw/2011_09_30/<sürüş>_extract/oxts`).
  - Zip'lerin tamamı (16.8 + 6.6 + 9.7 GB) indirilmedi. Diskte kaplanan toplam 40 MB (20 + 7.9 + 12 MB).
- Eşleme (`lvio/kitti/oxts_eslestir.py`, `results/lvio/kitti_kanal/oxts_eslestirme.json`): her sync karesinin OXTS satırı,
  extract'ta 30 alanıyla birebir arandı ve bulunan satırın damgası karşılaştırıldı.

| dizi | sürüş | extract örnek | aralık medyanı (ms) | negatif / > 20 ms adım | eşleşen sync satırı | kayma (ms) | sync OXTS − LiDAR tetiği medyanı (ms) | düzeltilen damga bloğu | boşluk | jiroskop yönelimi − OXTS yönelimi, son örnek (°) |
|---|---|---|---|---|---|---|---|---|---|---|
| 05 | 2011_09_30_drive_0018 | 28670 | 10.00 | 2 / 3 | 2746 / 2761 | 0.0 .. 0.0 | 4.6 | 2 | 1.62 s | 5.23 |
| 07 | 2011_09_30_drive_0027 | 11556 | 10.00 | 1 / 1 | 1101 / 1101 | 0.0 .. 0.0 | 4.7 | 1 | – | 0.57 |
| 09 | 2011_09_30_drive_0033 | 16599 | 10.00 | 3 / 3 | 1591 / 1591 | 0.0 .. 0.0 | 4.7 | 3 | – | 1.16 |

- Eşleşen her sync satırı extract'ta aynı damgayla duruyor: kayma 0 ms.
- 05'te eşleşmeyen 15 sync satırı:
  - 14'ü t ≈ 156.2–157.8 s'deki 1.62 s'lik extract boşluğunun içinde ve doğrusal ara değer (ardışık farklar sabit);
  - biri (kare 2162) aşağıdaki damga bloklarından birinin içinde.
- Extract damgalarında 6 yerde (05: 2, 07: 1, 09: 3) bir örnek bloğu 60 ms geç damgalı: +70 ms adım, 1–3 örnek, sonra −50 ms.
  Ölçümler bu noktalarda sürekli. Blok 60 ms geri alındı.
- 05'teki 1.62 s boşluk 10 ms aralıkla doğrusal ara değerle dolduruldu (161 örnek). Sync verisi aynı karelerde aynı şekilde
  doğrusal ara değerli.

### IMU ve GPS kararları

- GPS hiçbir yerde kullanılmıyor: konum, hız ve GPS destekli yönelim.
- Algoritmalara IMU olarak açısal hız (wx, wy, wz) ve ivme (ax, ay, az) veriliyor:
  - bunlar gövde çerçevesinde (x ileri, y sol, z yukarı; `dataformat.txt`);
  - dış kalibrasyon (`calib_imu_to_velo.txt`) bu çerçeve için.
- OXTS'nin af/al/au ve wf/wl/wu alanları yere paralel eksenlerde. İlk denemede bunlar verilmişti:
  - LVI-SAM 64 kanal 07'de ıraksadı: yatay APE 45.5 m, VINS yolu LiDAR yolundan %24 uzun;
  - bu koşu `runs_tani_eksen_hatali_kk_lv_64_07_1` adıyla saklandı; sonuçlara girmiyor.
- **LVI-SAM yönelim kullanıyor** (9 eksenli IMU). Üç yerde:
  - başlangıç pozu: roll ve pitch; `useImuHeadingInitialization: true` (örnek değer) ile yaw;
  - her taramada ardışık iki yönelimin farkı, eşleme için ilk tahmin;
  - roll ve pitch'in eşleme sonucuna 0.01 ağırlıkla karışması (mapOptimization `transformUpdate`).
- Bu yüzden `/imu_raw` yönelimi şöyle üretildi:
  - ilk IMU örneğinin OXTS yönelimi (roll, pitch, yaw; GPS destekli);
  - sonra yalnız jiroskopun (wx, wy, wz) integrali; ivme ya da GPS düzeltmesi yok.
  - Böylece GPS destekli yönelim yalnız ilk örnekte kullanılıyor; sonrası IMU'nun kendi jiroskobu.
  - Dizinin sonunda bu yönelimin GPS destekli OXTS yöneliminden farkı yukarıdaki tabloda. 05'teki değere 1.62 s'lik ara değer boşluğu dahil.
- FAST-LIVO2 yönelim alanını kullanmıyor.

### LiDAR

- Sync sürüşünün ham, hareket düzeltmesiz taramaları. 5453 taramanın hepsi halka denetiminden geçti.
- Halka no `k_ortak.halkalar`: tarama sırası ve kaçıklıkla düzeltilmiş yükselme denetimi.
- Nokta zamanı `k_ortak.nokta_zamani`: saat yönü, arkada başlar, `timestamps_start` / `_end` arasında doğrusal.
- Mesaj alanları:
  - başlık damgası = tarama başı;
  - `time` = nokta zamanı − başlık (0..~0.104 s);
  - `intensity` = KITTI yansıtırlığı;
  - bag zamanı = tarama sonu.
- Noktalar zamana göre sıralı. LVI-SAM taramanın sonunu son noktanın zamanından alıyor; KITTI dosya sırası halka halka.
- Kanal maskesinde seçilen halkalar alttan 0..N−1 diye yeniden numaralandı (Velodyne kuralı).

Tarama başına nokta medyanı:

| dizi | tarama | 64 | 48 | 32 | 24 | 16 | tarama süresi medyanı (ms) |
|---|---|---|---|---|---|---|---|
| 05 | 2761 | 125898 | 94644 | 63176 | 47438 | 31770 | 104.2 |
| 07 | 1101 | 122560 | 92202 | 61624 | 46066 | 30979 | 103.9 |
| 09 | 1591 | 125449 | 94335 | 63022 | 47251 | 31693 | 103.7 |

### Kamera

- image_02: sol renkli, düzeltilmiş; bgr8, 1226×370; damga `image_02/timestamps.txt`.
- İç parametreler `P_rect_02`'den (D = 0).
- Dış kalibrasyon: `calib_velo_to_cam.txt` + `R_rect_00` + `P_rect_02`'deki cam2 ötelemesi (`k_ortak.kalibrasyon`).

Zaman: KITTI gün içi saniye + 2011-09-30 00:00 UTC.

## 2. Kanal maskeleri

Gerçek 64 halkadan; saklı halka yok. Dikey açılar `k_ortak.KACIK_THETA`'dan: daha önce doğrulanan halka başına yükselme modeli, 0 = en üst.

| kanal | kural | halkalar (0 = en üst) | dikey açılar (°, aynı sırayla) | açı aralığı (°) | en büyük ardışık aralık (°) |
|---|---|---|---|---|---|
| 64 | hepsi | 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63 | 1.94, 1.57, 1.30, 0.87, 0.58, 0.18, -0.09, -0.45, -0.80, -1.20, -1.49, -1.83, -2.21, -2.55, -2.87, -3.24, -3.54, -3.94, -4.22, -4.59, -4.91, -5.25, -5.61, -5.96, -6.33, -6.68, -7.00, -7.29, -7.68, -8.06, -8.31, -8.71, -9.03, -9.57, -10.06, -10.47, -10.96, -11.60, -12.12, -12.56, -13.04, -13.48, -14.05, -14.60, -15.19, -15.66, -16.18, -16.55, -17.19, -17.73, -18.32, -18.80, -19.32, -19.74, -20.22, -20.79, -21.32, -21.94, -22.44, -22.86, -23.32, -23.97, -24.51, -25.00 | -25.00 .. 1.94 | 0.65 |
| 48 | r % 4 ≠ 3 | 0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14, 16, 17, 18, 20, 21, 22, 24, 25, 26, 28, 29, 30, 32, 33, 34, 36, 37, 38, 40, 41, 42, 44, 45, 46, 48, 49, 50, 52, 53, 54, 56, 57, 58, 60, 61, 62 | 1.94, 1.57, 1.30, 0.58, 0.18, -0.09, -0.80, -1.20, -1.49, -2.21, -2.55, -2.87, -3.54, -3.94, -4.22, -4.91, -5.25, -5.61, -6.33, -6.68, -7.00, -7.68, -8.06, -8.31, -9.03, -9.57, -10.06, -10.96, -11.60, -12.12, -13.04, -13.48, -14.05, -15.19, -15.66, -16.18, -17.19, -17.73, -18.32, -19.32, -19.74, -20.22, -21.32, -21.94, -22.44, -23.32, -23.97, -24.51 | -24.51 .. 1.94 | 1.14 |
| 32 | r % 2 = 0 | 0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30, 32, 34, 36, 38, 40, 42, 44, 46, 48, 50, 52, 54, 56, 58, 60, 62 | 1.94, 1.30, 0.58, -0.09, -0.80, -1.49, -2.21, -2.87, -3.54, -4.22, -4.91, -5.61, -6.33, -7.00, -7.68, -8.31, -9.03, -10.06, -10.96, -12.12, -13.04, -14.05, -15.19, -16.18, -17.19, -18.32, -19.32, -20.22, -21.32, -22.44, -23.32, -24.51 | -24.51 .. 1.94 | 1.18 |
| 24 | r % 8 ∈ {0, 3, 5} | 0, 3, 5, 8, 11, 13, 16, 19, 21, 24, 27, 29, 32, 35, 37, 40, 43, 45, 48, 51, 53, 56, 59, 61 | 1.94, 0.87, 0.18, -0.80, -1.83, -2.55, -3.54, -4.59, -5.25, -6.33, -7.29, -8.06, -9.03, -10.47, -11.60, -13.04, -14.60, -15.66, -17.19, -18.80, -19.74, -21.32, -22.86, -23.97 | -23.97 .. 1.94 | 1.61 |
| 16 | r % 4 = 0 | 0, 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60 | 1.94, 0.58, -0.80, -2.21, -3.54, -4.91, -6.33, -7.68, -9.03, -10.96, -13.04, -15.19, -17.19, -19.32, -21.32, -23.32 | -23.32 .. 1.94 | 2.15 |

## 3. Yapılandırma ve değişiklikler

- Yapılandırma `lvio/kitti/kyapilandir.py`. CitrusFarm üreticisi (`lvio/kos/yapilandir.py`) aynen kullanıldı.
- KITTI için yalnız sensör değerleri değişti:
  - dış kalibrasyon: T_velo_imu, T_cam2_velo;
  - kamera iç parametreleri ve görüntü boyutu.
- Kanal sayısına göre yalnız LVI-SAM `N_SCAN` ve FAST-LIVO2 `preprocess/scan_line` değişiyor. Başka parametreye dokunulmadı.
- LVI-SAM `Horizon_SCAN` 1800 (örnek değer) kaldı. HDL-64E halka başına ~2080 nokta veriyor; menzil görüntüsünde aynı hücreye
  düşen noktalardan biri kalıyor. `downsampleRate` 1.
- Algoritma kodunda bu deney için yeni değişiklik yok. CitrusFarm deneyinin parametreli yamaları varsayılan değerlerinde:
  - derinlik görüntüsü yok;
  - `zero_time_given` false;
  - `vel_time_to_ms` 1000 (time alanı saniye);
  - LVI-SAM `lidar_to_imu_q` = R_velo_imu.
- Ortak betiklere eklenenler:
  - `ic_kos.sh`: kamera bag'ini oynatma seçeneği;
  - `kos.sh`: duraklatma dosyası denetimi.
- Döngü kapama kapalı, GPS yok, çevrim içi kamera kalibrasyonu yok (CitrusFarm ile aynı).

## 4. Değerlendirme

`lvio/kitti/keval.py`, `lvio/kitti/kozet.py`.

- Kestirim LiDAR çerçevesine taşındı (FAST-LIVO2: IMU pozu · T_imu_velo).
- Kestirim GT kare zamanlarına (LiDAR tetiği) ara değerlendi; iki komşu kestirim arası ≤ 0.25 s olmalı.
  LVI-SAM her ~2. taramada poz veriyor (`mappingProcessInterval` 0.15 s).
- Ölçüler `k_odom_degerlendir.kol_degerlendir` ile (RTAB-Map KITTI kanal deneyindeki kod):
  - yatay ve 3B APE (tek SE(3) Umeyama, ölçeksiz);
  - devkit t_err / r_err;
  - yol oranı;
  - iz kaybı.
- Koşudan önce yazılan ölçütler:
  - başarısız: düğüm öldü, kapsam < %90 ya da 5 s'den uzun kayıp;
  - ıraksama: yatay APE > 20 m ya da t_err > %10.
- İyi koşularda görülen 1–2 kayıp bölümü yalnız dizinin ilk (FAST-LIVO2 başlatması, ~0.5 s) ve son birkaç karesi.
- Eşli testler yalnız aynı algoritmanın içinde: her kanal sayısı 64 kanala karşı, aynı dizide, koşu sırasıyla eşli.
  Algoritmalar birbiriyle ve RTAB-Map ile karşılaştırılmadı.

## 5. Süre

Süre ölçümü: 07'de 64 kanal, LVI-SAM ve FAST-LIVO2 birer koşu. İkisi de 117 s oynatma + ~25 s hazırlık ve bitiş.

| dizi | koşu başına süre |
|---|---|
| 05 | ~5.2 dk |
| 07 | ~2.3 dk |
| 09 | ~3.2 dk |

| aşama | koşu sayısı | tahmini süre |
|---|---|---|
| K1 | 54 | ~3.3 saat |
| K2 | 36 | ~2.2 saat |
| K3 | +210 | ~12.8 saat |

Bu iki koşu, yapılandırmaları aynı olduğu için K1'in 07, koşu 1'i olarak sayıldı.

## 6. Sonuçlar

