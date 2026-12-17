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

### K1: 64 / 32 / 16 kanal, 3'er koşu (2026-12-17 15:15–18:36)

54 koşu; hiçbiri başlatmada ya da çalışırken düşmedi (başarısız 0). Iraksayan 3: LVI-SAM 32 kanal 05, üç koşunun üçü.
Grafik: `results/lvio/kitti_kanal/terr_kanal_k1.png` (kanal sayısına karşı t_err; dizi başına panel).
3 eşli koşuyla işaret testi ve kesin permütasyon testinin ulaşabileceği en küçük iki yönlü p 0.25.

#### Koşu sayıları

| algoritma | kanal | 05: koşu / başarısız / ıraksayan | 07: koşu / başarısız / ıraksayan | 09: koşu / başarısız / ıraksayan |
|---|---|---|---|---|
| LVI-SAM | 64 | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 |
| LVI-SAM | 32 | 3 / 0 / 3 | 3 / 0 / 0 | 3 / 0 / 0 |
| LVI-SAM | 16 | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 |
| FAST-LIVO2 | 64 | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 |
| FAST-LIVO2 | 32 | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 |
| FAST-LIVO2 | 16 | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 |

#### Dizi 05

| algoritma | kanal | yatay APE (m) | 3B APE (m) | t_err (%) | r_err (°/m) | yol oranı | iz kaybı bölümü | iz kaybı payı | CPU (ms/tarama) |
|---|---|---|---|---|---|---|---|---|---|
| LVI-SAM | 64 | 1.15 [1.10, 1.19] | 1.93 [1.89, 1.97] | 0.70 [0.70, 0.70] | 0.0037 [0.0037, 0.0038] | 1.001 [1.001, 1.001] | 1.0 [1.0, 1.0] | 0.001 [0.001, 0.001] | 223 [223, 223] |
| LVI-SAM | 32 | 62.55 [43.75, 77.32] | 65.37 [44.04, 79.65] | 14.28 [8.86, 17.12] | 0.0162 [0.0085, 0.0206] | 1.162 [1.093, 1.203] | 1.0 [1.0, 1.0] | 0.001 [0.001, 0.001] | 215 [210, 218] |
| LVI-SAM | 16 | 2.43 [2.39, 2.48] | 2.88 [2.85, 2.92] | 0.79 [0.78, 0.79] | 0.0042 [0.0041, 0.0044] | 1.001 [1.001, 1.001] | 1.0 [1.0, 1.0] | 0.001 [0.001, 0.001] | 182 [181, 184] |
| FAST-LIVO2 | 64 | 2.23 [1.98, 2.60] | 2.86 [2.69, 3.07] | 1.11 [1.10, 1.12] | 0.0057 [0.0057, 0.0058] | 1.000 [1.000, 1.000] | 2.0 [2.0, 2.0] | 0.002 [0.002, 0.002] | 246 [244, 248] |
| FAST-LIVO2 | 32 | 2.71 [2.56, 2.91] | 3.29 [3.19, 3.43] | 1.21 [1.20, 1.22] | 0.0060 [0.0060, 0.0061] | 1.000 [1.000, 1.000] | 2.0 [2.0, 2.0] | 0.002 [0.002, 0.002] | 168 [167, 170] |
| FAST-LIVO2 | 16 | 3.00 [2.61, 3.75] | 3.69 [3.18, 4.61] | 1.26 [1.19, 1.36] | 0.0062 [0.0060, 0.0065] | 0.999 [0.999, 0.999] | 2.0 [2.0, 2.0] | 0.002 [0.002, 0.002] | 128 [127, 128] |

#### Dizi 07

| algoritma | kanal | yatay APE (m) | 3B APE (m) | t_err (%) | r_err (°/m) | yol oranı | iz kaybı bölümü | iz kaybı payı | CPU (ms/tarama) |
|---|---|---|---|---|---|---|---|---|---|
| LVI-SAM | 64 | 0.55 [0.55, 0.56] | 0.58 [0.58, 0.59] | 0.76 [0.76, 0.77] | 0.0034 [0.0034, 0.0035] | 1.001 [1.001, 1.001] | 1.0 [1.0, 1.0] | 0.003 [0.003, 0.003] | 211 [211, 211] |
| LVI-SAM | 32 | 0.58 [0.58, 0.58] | 0.62 [0.61, 0.62] | 0.78 [0.77, 0.78] | 0.0033 [0.0032, 0.0033] | 1.001 [1.001, 1.001] | 1.0 [1.0, 1.0] | 0.003 [0.003, 0.003] | 193 [192, 194] |
| LVI-SAM | 16 | 0.59 [0.58, 0.60] | 0.76 [0.74, 0.78] | 0.76 [0.76, 0.76] | 0.0031 [0.0030, 0.0031] | 1.001 [1.001, 1.001] | 1.0 [1.0, 1.0] | 0.003 [0.003, 0.003] | 176 [174, 178] |
| FAST-LIVO2 | 64 | 0.29 [0.29, 0.30] | 0.52 [0.51, 0.54] | 0.81 [0.80, 0.82] | 0.0059 [0.0058, 0.0060] | 1.000 [1.000, 1.000] | 2.0 [2.0, 2.0] | 0.005 [0.005, 0.005] | 236 [234, 237] |
| FAST-LIVO2 | 32 | 0.38 [0.34, 0.41] | 0.51 [0.49, 0.55] | 0.81 [0.80, 0.82] | 0.0062 [0.0062, 0.0063] | 1.001 [1.001, 1.001] | 2.0 [2.0, 2.0] | 0.005 [0.005, 0.005] | 164 [163, 165] |
| FAST-LIVO2 | 16 | 0.49 [0.47, 0.50] | 0.58 [0.57, 0.61] | 0.78 [0.76, 0.81] | 0.0063 [0.0062, 0.0065] | 1.000 [1.000, 1.000] | 2.0 [2.0, 2.0] | 0.005 [0.005, 0.005] | 122 [121, 124] |

#### Dizi 09

| algoritma | kanal | yatay APE (m) | 3B APE (m) | t_err (%) | r_err (°/m) | yol oranı | iz kaybı bölümü | iz kaybı payı | CPU (ms/tarama) |
|---|---|---|---|---|---|---|---|---|---|
| LVI-SAM | 64 | 7.33 [7.31, 7.38] | 7.81 [7.76, 7.88] | 1.42 [1.41, 1.42] | 0.0048 [0.0048, 0.0048] | 0.999 [0.999, 0.999] | 1.0 [1.0, 1.0] | 0.002 [0.002, 0.002] | 247 [246, 248] |
| LVI-SAM | 32 | 8.23 [8.15, 8.35] | 8.48 [8.39, 8.61] | 1.46 [1.46, 1.47] | 0.0047 [0.0047, 0.0048] | 1.000 [1.000, 1.000] | 1.0 [1.0, 1.0] | 0.002 [0.002, 0.002] | 216 [216, 217] |
| LVI-SAM | 16 | 9.83 [9.81, 9.85] | 9.95 [9.92, 10.00] | 1.66 [1.66, 1.66] | 0.0053 [0.0053, 0.0053] | 0.999 [0.999, 0.999] | 1.0 [1.0, 1.0] | 0.002 [0.002, 0.002] | 192 [190, 194] |
| FAST-LIVO2 | 64 | 3.14 [3.03, 3.24] | 3.83 [3.74, 3.93] | 1.70 [1.69, 1.71] | 0.0072 [0.0072, 0.0072] | 0.998 [0.998, 0.998] | 2.0 [2.0, 2.0] | 0.004 [0.004, 0.004] | 243 [241, 245] |
| FAST-LIVO2 | 32 | 3.86 [3.78, 3.91] | 4.48 [4.40, 4.53] | 1.71 [1.71, 1.72] | 0.0073 [0.0073, 0.0073] | 0.998 [0.998, 0.999] | 2.0 [2.0, 2.0] | 0.004 [0.004, 0.004] | 162 [160, 163] |
| FAST-LIVO2 | 16 | 5.13 [5.08, 5.22] | 5.64 [5.56, 5.77] | 1.75 [1.71, 1.79] | 0.0074 [0.0073, 0.0075] | 0.998 [0.997, 0.998] | 2.0 [2.0, 2.0] | 0.004 [0.004, 0.004] | 115 [115, 116] |

#### Eşli testler: kanal − 64 kanal (aynı algoritma, aynı dizi, koşu sırasıyla eşli; negatif: daha az kanal daha iyi)

| algoritma | dizi | kanal | ölçü | eşli koşu | ort. fark | az kanal daha iyi | işaret p | kesin perm. p |
|---|---|---|---|---|---|---|---|---|
| LVI-SAM | 05 | 32 | yatay APE | 3 | +61.3983 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 05 | 32 | t_err | 3 | +13.5780 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 05 | 32 | r_err | 3 | +0.0124 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 05 | 16 | yatay APE | 3 | +1.2742 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 05 | 16 | t_err | 3 | +0.0856 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 05 | 16 | r_err | 3 | +0.0005 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 32 | yatay APE | 3 | +0.0266 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 32 | t_err | 3 | +0.0126 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 32 | r_err | 3 | -0.0002 | 3/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 16 | yatay APE | 3 | +0.0359 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 16 | t_err | 3 | -0.0059 | 3/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 16 | r_err | 3 | -0.0004 | 3/3 | 0.250 | 0.2500 |
| LVI-SAM | 09 | 32 | yatay APE | 3 | +0.8941 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 09 | 32 | t_err | 3 | +0.0419 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 09 | 32 | r_err | 3 | -0.0000 | 2/3 | 1.000 | 0.5000 |
| LVI-SAM | 09 | 16 | yatay APE | 3 | +2.4946 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 09 | 16 | t_err | 3 | +0.2400 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 09 | 16 | r_err | 3 | +0.0005 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 05 | 32 | yatay APE | 3 | +0.4803 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 05 | 32 | t_err | 3 | +0.1000 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 05 | 32 | r_err | 3 | +0.0003 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 05 | 16 | yatay APE | 3 | +0.7692 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 05 | 16 | t_err | 3 | +0.1463 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 05 | 16 | r_err | 3 | +0.0005 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 07 | 32 | yatay APE | 3 | +0.0834 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 07 | 32 | t_err | 3 | +0.0013 | 2/3 | 1.000 | 1.0000 |
| FAST-LIVO2 | 07 | 32 | r_err | 3 | +0.0004 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 07 | 16 | yatay APE | 3 | +0.1931 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 07 | 16 | t_err | 3 | -0.0301 | 2/3 | 1.000 | 0.5000 |
| FAST-LIVO2 | 07 | 16 | r_err | 3 | +0.0005 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 32 | yatay APE | 3 | +0.7272 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 32 | t_err | 3 | +0.0152 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 32 | r_err | 3 | +0.0001 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 16 | yatay APE | 3 | +1.9923 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 16 | t_err | 3 | +0.0466 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 16 | r_err | 3 | +0.0002 | 0/3 | 0.250 | 0.2500 |


#### Sorunlar

- LVI-SAM 32 kanal 05 (3/3 ıraksadı):
  - Iz ~31 s'ye kadar doğru; ilk 30 s'deki yatay hata 0.3–3 m.
  - Sonra LiDAR kestiriminin hızı 7 m/s'den 17–27 m/s'ye çıkıyor (GT ~7 m/s) ve iz toparlanmıyor.
  - Koşu 1'de 23 s'de birkaç kare sıçrama var.
  - Görsel odometrinin (VINS) hızı kopuştan önce, 29–30 s'de 16–18 m/s.
  - 64 kanalda da VINS aynı anda şişiyor (9–11 m/s), ama LiDAR kestirimi doğru kalıyor ve VINS 32 s'de toparlanıyor.
  - LVI-SAM, LiDAR eşlemesine ilk tahmin olarak VINS pozunu veriyor.
  - 16 kanal aynı yerde üç koşuda da sorunsuz.
- Ara raporda 05'te LVI-SAM 64 kanalda 224 s civarında "poz sıçraması" diye bildirilen durum, kare başına 1.2 m eşiğinin yüksek hızda (~12 m/s) aşılmasından geliyordu. GT hızıyla karşılaştırınca 64 ve 16 kanalın hiçbir koşusunda 1.5 m/s'den büyük hız farkı yok. Sorun değil.
- FAST-LIVO2'nin bütün 05 koşularında ilk ~1 s'de 2–6 karelik hız farkı (en çok 5.4 m/s) var: başlatma.

### K2: 48 / 24 kanal eklendi, 3'er koşu (2026-12-17 18:36–20:47)

36 koşu; başarısız 0. Iraksayan 3: LVI-SAM 05 24 kanal koşu 1 ve 2, LVI-SAM 05 48 kanal koşu 3.
Aşağıdaki tablolar K1+K2'nin 90 koşusunun hepsini içerir. Grafik: `results/lvio/kitti_kanal/terr_kanal_k2.png`.

#### Koşu sayıları

| algoritma | kanal | 05: koşu / başarısız / ıraksayan | 07: koşu / başarısız / ıraksayan | 09: koşu / başarısız / ıraksayan |
|---|---|---|---|---|
| LVI-SAM | 64 | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 |
| LVI-SAM | 48 | 3 / 0 / 1 | 3 / 0 / 0 | 3 / 0 / 0 |
| LVI-SAM | 32 | 3 / 0 / 3 | 3 / 0 / 0 | 3 / 0 / 0 |
| LVI-SAM | 24 | 3 / 0 / 2 | 3 / 0 / 0 | 3 / 0 / 0 |
| LVI-SAM | 16 | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 |
| FAST-LIVO2 | 64 | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 |
| FAST-LIVO2 | 48 | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 |
| FAST-LIVO2 | 32 | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 |
| FAST-LIVO2 | 24 | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 |
| FAST-LIVO2 | 16 | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 |

#### Dizi 05

| algoritma | kanal | yatay APE (m) | 3B APE (m) | t_err (%) | r_err (°/m) | yol oranı | iz kaybı bölümü | iz kaybı payı | CPU (ms/tarama) |
|---|---|---|---|---|---|---|---|---|---|
| LVI-SAM | 64 | 1.15 [1.10, 1.19] | 1.93 [1.89, 1.97] | 0.70 [0.70, 0.70] | 0.0037 [0.0037, 0.0038] | 1.001 [1.001, 1.001] | 1.0 [1.0, 1.0] | 0.001 [0.001, 0.001] | 223 [223, 223] |
| LVI-SAM | 48 | 17.84 [1.55, 50.32] | 18.25 [2.16, 50.43] | 3.32 [0.73, 8.50] | 0.0065 [0.0036, 0.0121] | 1.033 [1.001, 1.098] | 1.0 [1.0, 1.0] | 0.001 [0.001, 0.001] | 219 [215, 226] |
| LVI-SAM | 32 | 62.55 [43.75, 77.32] | 65.37 [44.04, 79.65] | 14.28 [8.86, 17.12] | 0.0162 [0.0085, 0.0206] | 1.162 [1.093, 1.203] | 1.0 [1.0, 1.0] | 0.001 [0.001, 0.001] | 215 [210, 218] |
| LVI-SAM | 24 | 42.59 [2.13, 67.09] | 42.74 [2.54, 67.11] | 6.77 [0.81, 10.67] | 0.0079 [0.0043, 0.0099] | 1.055 [1.000, 1.084] | 1.0 [1.0, 1.0] | 0.001 [0.001, 0.001] | 199 [194, 204] |
| LVI-SAM | 16 | 2.43 [2.39, 2.48] | 2.88 [2.85, 2.92] | 0.79 [0.78, 0.79] | 0.0042 [0.0041, 0.0044] | 1.001 [1.001, 1.001] | 1.0 [1.0, 1.0] | 0.001 [0.001, 0.001] | 182 [181, 184] |
| FAST-LIVO2 | 64 | 2.23 [1.98, 2.60] | 2.86 [2.69, 3.07] | 1.11 [1.10, 1.12] | 0.0057 [0.0057, 0.0058] | 1.000 [1.000, 1.000] | 2.0 [2.0, 2.0] | 0.002 [0.002, 0.002] | 246 [244, 248] |
| FAST-LIVO2 | 48 | 2.70 [2.66, 2.74] | 3.17 [3.13, 3.22] | 1.12 [1.09, 1.17] | 0.0057 [0.0057, 0.0058] | 1.000 [1.000, 1.000] | 2.0 [2.0, 2.0] | 0.002 [0.002, 0.002] | 208 [208, 208] |
| FAST-LIVO2 | 32 | 2.71 [2.56, 2.91] | 3.29 [3.19, 3.43] | 1.21 [1.20, 1.22] | 0.0060 [0.0060, 0.0061] | 1.000 [1.000, 1.000] | 2.0 [2.0, 2.0] | 0.002 [0.002, 0.002] | 168 [167, 170] |
| FAST-LIVO2 | 24 | 2.29 [1.99, 2.65] | 3.02 [2.82, 3.25] | 1.21 [1.20, 1.22] | 0.0063 [0.0062, 0.0064] | 0.999 [0.999, 0.999] | 2.0 [2.0, 2.0] | 0.002 [0.002, 0.002] | 152 [151, 153] |
| FAST-LIVO2 | 16 | 3.00 [2.61, 3.75] | 3.69 [3.18, 4.61] | 1.26 [1.19, 1.36] | 0.0062 [0.0060, 0.0065] | 0.999 [0.999, 0.999] | 2.0 [2.0, 2.0] | 0.002 [0.002, 0.002] | 128 [127, 128] |

#### Dizi 07

| algoritma | kanal | yatay APE (m) | 3B APE (m) | t_err (%) | r_err (°/m) | yol oranı | iz kaybı bölümü | iz kaybı payı | CPU (ms/tarama) |
|---|---|---|---|---|---|---|---|---|---|
| LVI-SAM | 64 | 0.55 [0.55, 0.56] | 0.58 [0.58, 0.59] | 0.76 [0.76, 0.77] | 0.0034 [0.0034, 0.0035] | 1.001 [1.001, 1.001] | 1.0 [1.0, 1.0] | 0.003 [0.003, 0.003] | 211 [211, 211] |
| LVI-SAM | 48 | 0.56 [0.56, 0.57] | 0.60 [0.59, 0.60] | 0.75 [0.75, 0.76] | 0.0033 [0.0033, 0.0033] | 1.001 [1.001, 1.001] | 1.0 [1.0, 1.0] | 0.003 [0.003, 0.003] | 204 [203, 205] |
| LVI-SAM | 32 | 0.58 [0.58, 0.58] | 0.62 [0.61, 0.62] | 0.78 [0.77, 0.78] | 0.0033 [0.0032, 0.0033] | 1.001 [1.001, 1.001] | 1.0 [1.0, 1.0] | 0.003 [0.003, 0.003] | 193 [192, 194] |
| LVI-SAM | 24 | 0.56 [0.55, 0.56] | 0.61 [0.59, 0.64] | 0.72 [0.72, 0.72] | 0.0031 [0.0030, 0.0031] | 1.000 [1.000, 1.000] | 1.0 [1.0, 1.0] | 0.003 [0.003, 0.003] | 186 [184, 189] |
| LVI-SAM | 16 | 0.59 [0.58, 0.60] | 0.76 [0.74, 0.78] | 0.76 [0.76, 0.76] | 0.0031 [0.0030, 0.0031] | 1.001 [1.001, 1.001] | 1.0 [1.0, 1.0] | 0.003 [0.003, 0.003] | 176 [174, 178] |
| FAST-LIVO2 | 64 | 0.29 [0.29, 0.30] | 0.52 [0.51, 0.54] | 0.81 [0.80, 0.82] | 0.0059 [0.0058, 0.0060] | 1.000 [1.000, 1.000] | 2.0 [2.0, 2.0] | 0.005 [0.005, 0.005] | 236 [234, 237] |
| FAST-LIVO2 | 48 | 0.37 [0.36, 0.38] | 0.50 [0.50, 0.51] | 0.76 [0.76, 0.77] | 0.0058 [0.0057, 0.0058] | 1.000 [1.000, 1.000] | 2.0 [2.0, 2.0] | 0.005 [0.005, 0.005] | 202 [200, 203] |
| FAST-LIVO2 | 32 | 0.38 [0.34, 0.41] | 0.51 [0.49, 0.55] | 0.81 [0.80, 0.82] | 0.0062 [0.0062, 0.0063] | 1.001 [1.001, 1.001] | 2.0 [2.0, 2.0] | 0.005 [0.005, 0.005] | 164 [163, 165] |
| FAST-LIVO2 | 24 | 0.27 [0.26, 0.29] | 0.47 [0.43, 0.50] | 0.83 [0.81, 0.86] | 0.0064 [0.0063, 0.0066] | 1.000 [0.999, 1.000] | 2.0 [2.0, 2.0] | 0.005 [0.005, 0.005] | 145 [144, 145] |
| FAST-LIVO2 | 16 | 0.49 [0.47, 0.50] | 0.58 [0.57, 0.61] | 0.78 [0.76, 0.81] | 0.0063 [0.0062, 0.0065] | 1.000 [1.000, 1.000] | 2.0 [2.0, 2.0] | 0.005 [0.005, 0.005] | 122 [121, 124] |

#### Dizi 09

| algoritma | kanal | yatay APE (m) | 3B APE (m) | t_err (%) | r_err (°/m) | yol oranı | iz kaybı bölümü | iz kaybı payı | CPU (ms/tarama) |
|---|---|---|---|---|---|---|---|---|---|
| LVI-SAM | 64 | 7.33 [7.31, 7.38] | 7.81 [7.76, 7.88] | 1.42 [1.41, 1.42] | 0.0048 [0.0048, 0.0048] | 0.999 [0.999, 0.999] | 1.0 [1.0, 1.0] | 0.002 [0.002, 0.002] | 247 [246, 248] |
| LVI-SAM | 48 | 7.94 [7.90, 8.01] | 8.33 [8.29, 8.40] | 1.45 [1.44, 1.45] | 0.0048 [0.0048, 0.0048] | 0.999 [0.999, 0.999] | 1.0 [1.0, 1.0] | 0.002 [0.002, 0.002] | 234 [232, 238] |
| LVI-SAM | 32 | 8.23 [8.15, 8.35] | 8.48 [8.39, 8.61] | 1.46 [1.46, 1.47] | 0.0047 [0.0047, 0.0048] | 1.000 [1.000, 1.000] | 1.0 [1.0, 1.0] | 0.002 [0.002, 0.002] | 216 [216, 217] |
| LVI-SAM | 24 | 8.57 [8.45, 8.70] | 8.90 [8.79, 9.03] | 1.46 [1.44, 1.47] | 0.0049 [0.0049, 0.0049] | 0.999 [0.999, 0.999] | 1.0 [1.0, 1.0] | 0.002 [0.002, 0.002] | 207 [207, 208] |
| LVI-SAM | 16 | 9.83 [9.81, 9.85] | 9.95 [9.92, 10.00] | 1.66 [1.66, 1.66] | 0.0053 [0.0053, 0.0053] | 0.999 [0.999, 0.999] | 1.0 [1.0, 1.0] | 0.002 [0.002, 0.002] | 192 [190, 194] |
| FAST-LIVO2 | 64 | 3.14 [3.03, 3.24] | 3.83 [3.74, 3.93] | 1.70 [1.69, 1.71] | 0.0072 [0.0072, 0.0072] | 0.998 [0.998, 0.998] | 2.0 [2.0, 2.0] | 0.004 [0.004, 0.004] | 243 [241, 245] |
| FAST-LIVO2 | 48 | 3.49 [3.33, 3.61] | 4.12 [3.97, 4.22] | 1.66 [1.64, 1.67] | 0.0071 [0.0070, 0.0072] | 0.998 [0.998, 0.998] | 2.0 [2.0, 2.0] | 0.004 [0.004, 0.004] | 202 [201, 202] |
| FAST-LIVO2 | 32 | 3.86 [3.78, 3.91] | 4.48 [4.40, 4.53] | 1.71 [1.71, 1.72] | 0.0073 [0.0073, 0.0073] | 0.998 [0.998, 0.999] | 2.0 [2.0, 2.0] | 0.004 [0.004, 0.004] | 162 [160, 163] |
| FAST-LIVO2 | 24 | 3.97 [3.80, 4.14] | 4.65 [4.53, 4.77] | 1.87 [1.85, 1.89] | 0.0079 [0.0078, 0.0080] | 0.997 [0.997, 0.997] | 2.0 [2.0, 2.0] | 0.004 [0.004, 0.004] | 138 [138, 139] |
| FAST-LIVO2 | 16 | 5.13 [5.08, 5.22] | 5.64 [5.56, 5.77] | 1.75 [1.71, 1.79] | 0.0074 [0.0073, 0.0075] | 0.998 [0.997, 0.998] | 2.0 [2.0, 2.0] | 0.004 [0.004, 0.004] | 115 [115, 116] |

#### Eşli testler: kanal − 64 kanal (aynı algoritma, aynı dizi, koşu sırasıyla eşli; negatif: daha az kanal daha iyi)

| algoritma | dizi | kanal | ölçü | eşli koşu | ort. fark | az kanal daha iyi | işaret p | kesin perm. p |
|---|---|---|---|---|---|---|---|---|
| LVI-SAM | 05 | 48 | yatay APE | 3 | +16.6863 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 05 | 48 | t_err | 3 | +2.6182 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 05 | 48 | r_err | 3 | +0.0027 | 1/3 | 1.000 | 0.5000 |
| LVI-SAM | 05 | 32 | yatay APE | 3 | +61.3983 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 05 | 32 | t_err | 3 | +13.5780 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 05 | 32 | r_err | 3 | +0.0124 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 05 | 24 | yatay APE | 3 | +41.4378 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 05 | 24 | t_err | 3 | +6.0728 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 05 | 24 | r_err | 3 | +0.0042 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 05 | 16 | yatay APE | 3 | +1.2742 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 05 | 16 | t_err | 3 | +0.0856 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 05 | 16 | r_err | 3 | +0.0005 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 48 | yatay APE | 3 | +0.0104 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 48 | t_err | 3 | -0.0103 | 3/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 48 | r_err | 3 | -0.0002 | 3/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 32 | yatay APE | 3 | +0.0266 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 32 | t_err | 3 | +0.0126 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 32 | r_err | 3 | -0.0002 | 3/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 24 | yatay APE | 3 | +0.0052 | 1/3 | 1.000 | 0.7500 |
| LVI-SAM | 07 | 24 | t_err | 3 | -0.0408 | 3/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 24 | r_err | 3 | -0.0004 | 3/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 16 | yatay APE | 3 | +0.0359 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 16 | t_err | 3 | -0.0059 | 3/3 | 0.250 | 0.2500 |
| LVI-SAM | 07 | 16 | r_err | 3 | -0.0004 | 3/3 | 0.250 | 0.2500 |
| LVI-SAM | 09 | 48 | yatay APE | 3 | +0.6080 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 09 | 48 | t_err | 3 | +0.0269 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 09 | 48 | r_err | 3 | +0.0000 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 09 | 32 | yatay APE | 3 | +0.8941 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 09 | 32 | t_err | 3 | +0.0419 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 09 | 32 | r_err | 3 | -0.0000 | 2/3 | 1.000 | 0.5000 |
| LVI-SAM | 09 | 24 | yatay APE | 3 | +1.2427 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 09 | 24 | t_err | 3 | +0.0389 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 09 | 24 | r_err | 3 | +0.0001 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 09 | 16 | yatay APE | 3 | +2.4946 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 09 | 16 | t_err | 3 | +0.2400 | 0/3 | 0.250 | 0.2500 |
| LVI-SAM | 09 | 16 | r_err | 3 | +0.0005 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 05 | 48 | yatay APE | 3 | +0.4761 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 05 | 48 | t_err | 3 | +0.0080 | 2/3 | 1.000 | 1.0000 |
| FAST-LIVO2 | 05 | 48 | r_err | 3 | +0.0000 | 1/3 | 1.000 | 0.5000 |
| FAST-LIVO2 | 05 | 32 | yatay APE | 3 | +0.4803 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 05 | 32 | t_err | 3 | +0.1000 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 05 | 32 | r_err | 3 | +0.0003 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 05 | 24 | yatay APE | 3 | +0.0621 | 1/3 | 1.000 | 0.7500 |
| FAST-LIVO2 | 05 | 24 | t_err | 3 | +0.0964 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 05 | 24 | r_err | 3 | +0.0006 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 05 | 16 | yatay APE | 3 | +0.7692 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 05 | 16 | t_err | 3 | +0.1463 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 05 | 16 | r_err | 3 | +0.0005 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 07 | 48 | yatay APE | 3 | +0.0795 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 07 | 48 | t_err | 3 | -0.0460 | 3/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 07 | 48 | r_err | 3 | -0.0001 | 2/3 | 1.000 | 0.5000 |
| FAST-LIVO2 | 07 | 32 | yatay APE | 3 | +0.0834 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 07 | 32 | t_err | 3 | +0.0013 | 2/3 | 1.000 | 1.0000 |
| FAST-LIVO2 | 07 | 32 | r_err | 3 | +0.0004 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 07 | 24 | yatay APE | 3 | -0.0238 | 2/3 | 1.000 | 0.5000 |
| FAST-LIVO2 | 07 | 24 | t_err | 3 | +0.0234 | 1/3 | 1.000 | 0.5000 |
| FAST-LIVO2 | 07 | 24 | r_err | 3 | +0.0006 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 07 | 16 | yatay APE | 3 | +0.1931 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 07 | 16 | t_err | 3 | -0.0301 | 2/3 | 1.000 | 0.5000 |
| FAST-LIVO2 | 07 | 16 | r_err | 3 | +0.0005 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 48 | yatay APE | 3 | +0.3555 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 48 | t_err | 3 | -0.0355 | 3/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 48 | r_err | 3 | -0.0001 | 3/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 32 | yatay APE | 3 | +0.7272 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 32 | t_err | 3 | +0.0152 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 32 | r_err | 3 | +0.0001 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 24 | yatay APE | 3 | +0.8330 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 24 | t_err | 3 | +0.1688 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 24 | r_err | 3 | +0.0007 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 16 | yatay APE | 3 | +1.9923 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 16 | t_err | 3 | +0.0466 | 0/3 | 0.250 | 0.2500 |
| FAST-LIVO2 | 09 | 16 | r_err | 3 | +0.0002 | 0/3 | 0.250 | 0.2500 |


#### Sorunlar

- LVI-SAM 05'in ıraksayan bütün koşuları (32 kanal 3/3, 24 kanal 2/3, 48 kanal 1/3) aynı yerde, 31.5–31.7 s'de kopuyor (GT hızından 1.5 m/s'den fazla sapmanın ilk anı).
- Aynı yapılandırma koşudan koşuya farklı sonuç veriyor: 48 kanal koşu 1–2 1.55 / 1.65 m, koşu 3 50.3 m; 24 kanal koşu 1–2 58.6 / 67.1 m, koşu 3 2.13 m.
- 64 kanal (0/3) ve 16 kanal (0/3) bu noktada kopmadı.

