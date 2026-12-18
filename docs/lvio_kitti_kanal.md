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

### K3: her kanal 10 koşuya tamamlandı (2026-12-17 20:48 – 2026-12-18 09:30)

120 yeni koşu (4.–10. koşular); başarısız 0. Aşağıdaki tablolar K1+K2+K3'ün 210 koşusunun hepsini içerir.
Grafik: `results/lvio/kitti_kanal/terr_kanal_k3.png`. 10 eşli koşuyla en küçük iki yönlü p 0.002.
Iraksayanlar tablodan çıkarılmadı; ortalama [en az, en çok] tüm koşulardan.

#### Koşu sayıları

| algoritma | kanal | 05: koşu / başarısız / ıraksayan | 07: koşu / başarısız / ıraksayan | 09: koşu / başarısız / ıraksayan |
|---|---|---|---|---|
| LVI-SAM | 64 | 10 / 0 / 1 | 10 / 0 / 0 | 10 / 0 / 0 |
| LVI-SAM | 48 | 10 / 0 / 5 | 10 / 0 / 0 | 10 / 0 / 0 |
| LVI-SAM | 32 | 10 / 0 / 9 | 10 / 0 / 0 | 10 / 0 / 0 |
| LVI-SAM | 24 | 10 / 0 / 2 | 10 / 0 / 0 | 10 / 0 / 0 |
| LVI-SAM | 16 | 10 / 0 / 1 | 10 / 0 / 0 | 10 / 0 / 0 |
| FAST-LIVO2 | 64 | 10 / 0 / 0 | 10 / 0 / 0 | 10 / 0 / 0 |
| FAST-LIVO2 | 48 | 10 / 0 / 0 | 10 / 0 / 0 | 10 / 0 / 0 |
| FAST-LIVO2 | 32 | 10 / 0 / 0 | 10 / 0 / 0 | 10 / 0 / 0 |
| FAST-LIVO2 | 24 | 10 / 0 / 0 | 10 / 0 / 0 | 10 / 0 / 0 |
| FAST-LIVO2 | 16 | 10 / 0 / 0 | 10 / 0 / 0 | 10 / 0 / 0 |

#### Dizi 05

| algoritma | kanal | yatay APE (m) | 3B APE (m) | t_err (%) | r_err (°/m) | yol oranı | iz kaybı bölümü | iz kaybı payı | CPU (ms/tarama) |
|---|---|---|---|---|---|---|---|---|---|
| LVI-SAM | 64 | 3.53 [1.02, 25.05] | 4.24 [1.85, 25.07] | 1.03 [0.68, 4.01] | 0.0040 [0.0037, 0.0061] | 1.004 [1.001, 1.038] | 1.0 [1.0, 1.0] | 0.001 [0.001, 0.001] | 223 [221, 227] |
| LVI-SAM | 48 | 29.17 [1.49, 92.12] | 30.25 [2.14, 99.70] | 5.59 [0.71, 20.13] | 0.0081 [0.0036, 0.0259] | 1.052 [1.001, 1.180] | 1.0 [1.0, 1.0] | 0.001 [0.001, 0.001] | 222 [215, 238] |
| LVI-SAM | 32 | 34.90 [1.90, 77.32] | 35.83 [2.34, 79.65] | 7.32 [0.78, 17.12] | 0.0092 [0.0039, 0.0206] | 1.079 [1.001, 1.203] | 1.0 [1.0, 1.0] | 0.001 [0.001, 0.001] | 211 [204, 218] |
| LVI-SAM | 24 | 14.29 [2.10, 67.09] | 14.63 [2.51, 67.11] | 2.60 [0.80, 10.67] | 0.0054 [0.0042, 0.0099] | 1.016 [1.000, 1.084] | 1.0 [1.0, 1.0] | 0.001 [0.001, 0.001] | 197 [194, 204] |
| LVI-SAM | 16 | 8.82 [2.38, 50.14] | 10.04 [2.83, 58.69] | 2.50 [0.77, 14.30] | 0.0061 [0.0040, 0.0202] | 1.021 [1.001, 1.154] | 1.0 [1.0, 1.0] | 0.001 [0.001, 0.001] | 185 [181, 193] |
| FAST-LIVO2 | 64 | 2.34 [1.98, 2.68] | 2.92 [2.69, 3.15] | 1.12 [1.09, 1.17] | 0.0057 [0.0056, 0.0059] | 1.000 [1.000, 1.000] | 2.0 [2.0, 2.0] | 0.002 [0.002, 0.002] | 247 [244, 252] |
| FAST-LIVO2 | 48 | 2.52 [2.12, 2.74] | 3.05 [2.82, 3.22] | 1.12 [1.08, 1.17] | 0.0057 [0.0056, 0.0058] | 1.000 [1.000, 1.000] | 2.0 [2.0, 2.0] | 0.002 [0.002, 0.002] | 208 [204, 210] |
| FAST-LIVO2 | 32 | 2.66 [2.40, 2.95] | 3.25 [3.05, 3.47] | 1.19 [1.16, 1.22] | 0.0060 [0.0058, 0.0061] | 1.000 [1.000, 1.001] | 2.0 [2.0, 2.0] | 0.002 [0.002, 0.002] | 168 [166, 171] |
| FAST-LIVO2 | 24 | 2.27 [1.99, 2.65] | 2.99 [2.82, 3.25] | 1.21 [1.19, 1.24] | 0.0063 [0.0062, 0.0065] | 0.999 [0.999, 0.999] | 2.0 [2.0, 2.0] | 0.002 [0.002, 0.002] | 153 [151, 155] |
| FAST-LIVO2 | 16 | 3.27 [2.61, 3.87] | 3.92 [3.18, 4.61] | 1.26 [1.19, 1.36] | 0.0062 [0.0060, 0.0065] | 0.999 [0.999, 1.000] | 2.0 [2.0, 2.0] | 0.002 [0.002, 0.002] | 128 [126, 130] |

#### Dizi 07

| algoritma | kanal | yatay APE (m) | 3B APE (m) | t_err (%) | r_err (°/m) | yol oranı | iz kaybı bölümü | iz kaybı payı | CPU (ms/tarama) |
|---|---|---|---|---|---|---|---|---|---|
| LVI-SAM | 64 | 0.55 [0.55, 0.56] | 0.58 [0.58, 0.59] | 0.76 [0.76, 0.77] | 0.0035 [0.0034, 0.0035] | 1.001 [1.001, 1.001] | 1.0 [1.0, 1.0] | 0.003 [0.003, 0.003] | 211 [210, 213] |
| LVI-SAM | 48 | 0.56 [0.56, 0.57] | 0.60 [0.59, 0.61] | 0.75 [0.75, 0.76] | 0.0033 [0.0032, 0.0033] | 1.001 [1.001, 1.001] | 1.0 [1.0, 1.0] | 0.003 [0.003, 0.003] | 204 [203, 205] |
| LVI-SAM | 32 | 0.58 [0.57, 0.59] | 0.62 [0.61, 0.64] | 0.78 [0.77, 0.79] | 0.0033 [0.0032, 0.0034] | 1.001 [1.001, 1.001] | 1.0 [1.0, 1.0] | 0.003 [0.003, 0.003] | 194 [192, 195] |
| LVI-SAM | 24 | 0.56 [0.55, 0.58] | 0.63 [0.59, 0.68] | 0.72 [0.71, 0.73] | 0.0031 [0.0030, 0.0031] | 1.000 [1.000, 1.000] | 1.0 [1.0, 1.0] | 0.003 [0.003, 0.003] | 187 [184, 190] |
| LVI-SAM | 16 | 0.59 [0.58, 0.61] | 0.76 [0.73, 0.80] | 0.76 [0.75, 0.76] | 0.0031 [0.0030, 0.0032] | 1.001 [1.001, 1.001] | 1.0 [1.0, 1.0] | 0.003 [0.003, 0.003] | 177 [174, 181] |
| FAST-LIVO2 | 64 | 0.29 [0.28, 0.30] | 0.53 [0.46, 0.56] | 0.81 [0.79, 0.82] | 0.0059 [0.0058, 0.0060] | 1.000 [1.000, 1.001] | 2.0 [2.0, 2.0] | 0.005 [0.005, 0.005] | 237 [234, 241] |
| FAST-LIVO2 | 48 | 0.36 [0.32, 0.38] | 0.49 [0.46, 0.51] | 0.76 [0.75, 0.79] | 0.0058 [0.0057, 0.0060] | 1.000 [1.000, 1.000] | 2.0 [2.0, 2.0] | 0.005 [0.005, 0.005] | 202 [200, 204] |
| FAST-LIVO2 | 32 | 0.38 [0.34, 0.41] | 0.52 [0.49, 0.55] | 0.81 [0.80, 0.82] | 0.0062 [0.0061, 0.0063] | 1.001 [1.001, 1.001] | 2.0 [2.0, 2.0] | 0.005 [0.005, 0.005] | 167 [163, 170] |
| FAST-LIVO2 | 24 | 0.26 [0.25, 0.29] | 0.49 [0.42, 0.56] | 0.83 [0.80, 0.86] | 0.0064 [0.0062, 0.0066] | 1.000 [0.999, 1.000] | 2.0 [2.0, 2.0] | 0.005 [0.005, 0.005] | 145 [144, 146] |
| FAST-LIVO2 | 16 | 0.48 [0.45, 0.51] | 0.58 [0.55, 0.61] | 0.77 [0.71, 0.81] | 0.0063 [0.0060, 0.0065] | 1.000 [1.000, 1.001] | 2.0 [2.0, 2.0] | 0.005 [0.005, 0.005] | 123 [121, 124] |

#### Dizi 09

| algoritma | kanal | yatay APE (m) | 3B APE (m) | t_err (%) | r_err (°/m) | yol oranı | iz kaybı bölümü | iz kaybı payı | CPU (ms/tarama) |
|---|---|---|---|---|---|---|---|---|---|
| LVI-SAM | 64 | 7.33 [7.29, 7.38] | 7.81 [7.74, 7.88] | 1.42 [1.41, 1.42] | 0.0048 [0.0048, 0.0048] | 0.999 [0.999, 0.999] | 1.0 [1.0, 1.0] | 0.002 [0.002, 0.002] | 246 [241, 248] |
| LVI-SAM | 48 | 7.90 [7.84, 8.01] | 8.30 [8.25, 8.40] | 1.44 [1.41, 1.45] | 0.0048 [0.0048, 0.0048] | 0.999 [0.999, 0.999] | 1.0 [1.0, 1.0] | 0.002 [0.002, 0.002] | 234 [231, 238] |
| LVI-SAM | 32 | 8.21 [8.05, 8.35] | 8.47 [8.30, 8.61] | 1.46 [1.45, 1.47] | 0.0047 [0.0047, 0.0048] | 1.000 [1.000, 1.000] | 1.0 [1.0, 1.0] | 0.002 [0.002, 0.002] | 218 [216, 221] |
| LVI-SAM | 24 | 8.55 [8.44, 8.70] | 8.88 [8.77, 9.03] | 1.46 [1.44, 1.47] | 0.0049 [0.0049, 0.0049] | 0.999 [0.999, 0.999] | 1.0 [1.0, 1.0] | 0.002 [0.002, 0.002] | 209 [207, 210] |
| LVI-SAM | 16 | 9.86 [9.81, 9.94] | 9.99 [9.92, 10.08] | 1.66 [1.66, 1.67] | 0.0053 [0.0053, 0.0054] | 0.999 [0.999, 0.999] | 1.0 [1.0, 1.0] | 0.002 [0.002, 0.002] | 193 [190, 195] |
| FAST-LIVO2 | 64 | 3.18 [3.01, 3.34] | 3.88 [3.73, 4.02] | 1.70 [1.68, 1.71] | 0.0072 [0.0072, 0.0073] | 0.998 [0.998, 0.998] | 2.0 [2.0, 2.0] | 0.004 [0.004, 0.004] | 245 [241, 249] |
| FAST-LIVO2 | 48 | 3.41 [3.16, 3.61] | 4.05 [3.85, 4.22] | 1.67 [1.64, 1.68] | 0.0071 [0.0070, 0.0072] | 0.998 [0.998, 0.998] | 2.0 [2.0, 2.0] | 0.004 [0.004, 0.004] | 205 [201, 208] |
| FAST-LIVO2 | 32 | 3.94 [3.78, 4.08] | 4.54 [4.40, 4.66] | 1.70 [1.69, 1.72] | 0.0073 [0.0073, 0.0074] | 0.999 [0.998, 0.999] | 2.0 [2.0, 2.0] | 0.004 [0.004, 0.004] | 162 [158, 165] |
| FAST-LIVO2 | 24 | 4.09 [3.80, 4.41] | 4.76 [4.53, 5.04] | 1.87 [1.85, 1.89] | 0.0079 [0.0078, 0.0080] | 0.997 [0.997, 0.997] | 2.0 [2.0, 2.0] | 0.004 [0.004, 0.004] | 140 [138, 143] |
| FAST-LIVO2 | 16 | 5.14 [4.97, 5.35] | 5.63 [5.47, 5.79] | 1.75 [1.71, 1.79] | 0.0075 [0.0073, 0.0076] | 0.998 [0.997, 0.998] | 2.0 [2.0, 2.0] | 0.004 [0.004, 0.004] | 116 [115, 118] |

#### Eşli testler: kanal − 64 kanal (aynı algoritma, aynı dizi, koşu sırasıyla eşli; negatif: daha az kanal daha iyi)

| algoritma | dizi | kanal | ölçü | eşli koşu | ort. fark | az kanal daha iyi | işaret p | kesin perm. p |
|---|---|---|---|---|---|---|---|---|
| LVI-SAM | 05 | 48 | yatay APE | 10 | +25.6479 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 05 | 48 | t_err | 10 | +4.5624 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 05 | 48 | r_err | 10 | +0.0041 | 3/10 | 0.344 | 0.0488 |
| LVI-SAM | 05 | 32 | yatay APE | 10 | +31.3700 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 05 | 32 | t_err | 10 | +6.2873 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 05 | 32 | r_err | 10 | +0.0052 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 05 | 24 | yatay APE | 10 | +10.7653 | 1/10 | 0.021 | 0.2520 |
| LVI-SAM | 05 | 24 | t_err | 10 | +1.5686 | 1/10 | 0.021 | 0.2520 |
| LVI-SAM | 05 | 24 | r_err | 10 | +0.0014 | 1/10 | 0.021 | 0.1367 |
| LVI-SAM | 05 | 16 | yatay APE | 10 | +5.2904 | 1/10 | 0.021 | 0.4043 |
| LVI-SAM | 05 | 16 | t_err | 10 | +1.4718 | 1/10 | 0.021 | 0.2520 |
| LVI-SAM | 05 | 16 | r_err | 10 | +0.0021 | 1/10 | 0.021 | 0.1504 |
| LVI-SAM | 07 | 48 | yatay APE | 10 | +0.0105 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 07 | 48 | t_err | 10 | -0.0090 | 10/10 | 0.002 | 0.0020 |
| LVI-SAM | 07 | 48 | r_err | 10 | -0.0002 | 10/10 | 0.002 | 0.0020 |
| LVI-SAM | 07 | 32 | yatay APE | 10 | +0.0251 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 07 | 32 | t_err | 10 | +0.0121 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 07 | 32 | r_err | 10 | -0.0002 | 10/10 | 0.002 | 0.0020 |
| LVI-SAM | 07 | 24 | yatay APE | 10 | +0.0080 | 4/10 | 0.754 | 0.0664 |
| LVI-SAM | 07 | 24 | t_err | 10 | -0.0417 | 10/10 | 0.002 | 0.0020 |
| LVI-SAM | 07 | 24 | r_err | 10 | -0.0004 | 10/10 | 0.002 | 0.0020 |
| LVI-SAM | 07 | 16 | yatay APE | 10 | +0.0372 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 07 | 16 | t_err | 10 | -0.0059 | 9/10 | 0.021 | 0.0039 |
| LVI-SAM | 07 | 16 | r_err | 10 | -0.0004 | 10/10 | 0.002 | 0.0020 |
| LVI-SAM | 09 | 48 | yatay APE | 10 | +0.5722 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 09 | 48 | t_err | 10 | +0.0210 | 1/10 | 0.021 | 0.0039 |
| LVI-SAM | 09 | 48 | r_err | 10 | +0.0000 | 1/10 | 0.021 | 0.0762 |
| LVI-SAM | 09 | 32 | yatay APE | 10 | +0.8779 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 09 | 32 | t_err | 10 | +0.0412 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 09 | 32 | r_err | 10 | -0.0000 | 8/10 | 0.109 | 0.0098 |
| LVI-SAM | 09 | 24 | yatay APE | 10 | +1.2224 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 09 | 24 | t_err | 10 | +0.0389 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 09 | 24 | r_err | 10 | +0.0001 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 09 | 16 | yatay APE | 10 | +2.5254 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 09 | 16 | t_err | 10 | +0.2443 | 0/10 | 0.002 | 0.0020 |
| LVI-SAM | 09 | 16 | r_err | 10 | +0.0005 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 05 | 48 | yatay APE | 10 | +0.1807 | 3/10 | 0.344 | 0.1719 |
| FAST-LIVO2 | 05 | 48 | t_err | 10 | -0.0046 | 5/10 | 1.000 | 0.7266 |
| FAST-LIVO2 | 05 | 48 | r_err | 10 | -0.0000 | 4/10 | 0.754 | 0.9258 |
| FAST-LIVO2 | 05 | 32 | yatay APE | 10 | +0.3251 | 2/10 | 0.109 | 0.0176 |
| FAST-LIVO2 | 05 | 32 | t_err | 10 | +0.0644 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 05 | 32 | r_err | 10 | +0.0003 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 05 | 24 | yatay APE | 10 | -0.0702 | 5/10 | 1.000 | 0.5508 |
| FAST-LIVO2 | 05 | 24 | t_err | 10 | +0.0913 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 05 | 24 | r_err | 10 | +0.0006 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 05 | 16 | yatay APE | 10 | +0.9324 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 05 | 16 | t_err | 10 | +0.1416 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 05 | 16 | r_err | 10 | +0.0005 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 07 | 48 | yatay APE | 10 | +0.0697 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 07 | 48 | t_err | 10 | -0.0504 | 10/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 07 | 48 | r_err | 10 | -0.0000 | 6/10 | 0.754 | 0.4238 |
| FAST-LIVO2 | 07 | 32 | yatay APE | 10 | +0.0911 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 07 | 32 | t_err | 10 | +0.0015 | 5/10 | 1.000 | 0.5215 |
| FAST-LIVO2 | 07 | 32 | r_err | 10 | +0.0003 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 07 | 24 | yatay APE | 10 | -0.0278 | 9/10 | 0.021 | 0.0039 |
| FAST-LIVO2 | 07 | 24 | t_err | 10 | +0.0200 | 2/10 | 0.109 | 0.0176 |
| FAST-LIVO2 | 07 | 24 | r_err | 10 | +0.0006 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 07 | 16 | yatay APE | 10 | +0.1894 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 07 | 16 | t_err | 10 | -0.0380 | 9/10 | 0.021 | 0.0039 |
| FAST-LIVO2 | 07 | 16 | r_err | 10 | +0.0004 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 09 | 48 | yatay APE | 10 | +0.2289 | 1/10 | 0.021 | 0.0098 |
| FAST-LIVO2 | 09 | 48 | t_err | 10 | -0.0247 | 10/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 09 | 48 | r_err | 10 | -0.0001 | 10/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 09 | 32 | yatay APE | 10 | +0.7612 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 09 | 32 | t_err | 10 | +0.0092 | 3/10 | 0.344 | 0.0469 |
| FAST-LIVO2 | 09 | 32 | r_err | 10 | +0.0001 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 09 | 24 | yatay APE | 10 | +0.9094 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 09 | 24 | t_err | 10 | +0.1716 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 09 | 24 | r_err | 10 | +0.0007 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 09 | 16 | yatay APE | 10 | +1.9548 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 09 | 16 | t_err | 10 | +0.0508 | 0/10 | 0.002 | 0.0020 |
| FAST-LIVO2 | 09 | 16 | r_err | 10 | +0.0002 | 0/10 | 0.002 | 0.0020 |

#### LVI-SAM, dizi 05: ıraksamayan koşuların yatay APE'si (m)

| kanal | koşu | başarısız | ıraksayan | ıraksamayan | ortalama | en az | en çok | ortanca | tüm koşuların ortancası |
|---|---|---|---|---|---|---|---|---|---|
| 64 | 10 | 0 | 1 | 9 | 1.13 | 1.02 | 1.19 | 1.17 | 1.17 |
| 48 | 10 | 0 | 5 | 5 | 1.57 | 1.49 | 1.65 | 1.59 | 11.20 |
| 32 | 10 | 0 | 9 | 1 | 1.90 | 1.90 | 1.90 | 1.90 | 29.17 |
| 24 | 10 | 0 | 2 | 8 | 2.16 | 2.10 | 2.22 | 2.16 | 2.18 |
| 16 | 10 | 0 | 1 | 9 | 4.22 | 2.38 | 18.57 | 2.43 | 2.44 |

#### LVI-SAM 05 ıraksamaları

İlk hız farkı: GT hızından 1.5 m/s'den fazla sapan ilk kare (ilk 3 s başlatma dışında); son: aynı koşulun son karesi.

| koşu | yatay APE (m) | t_err (%) | ıraksadı | ilk hız farkı (s) | son hız farkı (s) | sapan kare |
|---|---|---|---|---|---|---|
| kk_lv_64_05_8 | 25.05 | 4.01 | evet | 31.5 | 37.1 | 55 |
| kk_lv_48_05_3 | 50.32 | 8.50 | evet | 31.7 | 82.8 | 130 |
| kk_lv_48_05_5 | 92.12 | 20.13 | evet | 31.5 | 139.6 | 350 |
| kk_lv_48_05_6 | 20.75 | 3.39 | evet | 31.9 | 35.9 | 39 |
| kk_lv_48_05_8 | 65.03 | 11.81 | evet | 31.9 | 178.0 | 250 |
| kk_lv_48_05_10 | 55.66 | 8.45 | evet | 31.5 | 42.7 | 98 |
| kk_lv_32_05_1 | 66.58 | 16.86 | evet | 23.1 | 129.3 | 317 |
| kk_lv_32_05_2 | 77.32 | 17.12 | evet | 31.3 | 124.8 | 296 |
| kk_lv_32_05_3 | 43.75 | 8.86 | evet | 31.5 | 85.9 | 143 |
| kk_lv_32_05_4 | 30.22 | 4.69 | evet | 31.5 | 37.1 | 55 |
| kk_lv_32_05_5 | 32.06 | 7.29 | evet | 31.3 | 88.8 | 133 |
| kk_lv_32_05_6 | 20.17 | 3.35 | evet | 31.5 | 158.5 | 39 |
| kk_lv_32_05_7 | 22.17 | 5.56 | evet | 31.5 | 85.9 | 103 |
| kk_lv_32_05_8 | 28.12 | 4.43 | evet | 23.1 | 37.1 | 60 |
| kk_lv_32_05_10 | 26.66 | 4.21 | evet | 31.1 | 36.3 | 51 |
| kk_lv_24_05_1 | 58.56 | 8.84 | evet | 31.5 | 42.7 | 106 |
| kk_lv_24_05_2 | 67.09 | 10.67 | evet | 31.7 | 81.6 | 211 |
| kk_lv_16_05_5 | 18.57 | 4.41 | hayır | 23.1 | 80.1 | 77 |
| kk_lv_16_05_9 | 50.14 | 14.30 | evet | 31.5 | 128.2 | 297 |

Listede olmayan LVI-SAM 05 koşularında 3 s'den sonra 1.5 m/s'yi aşan hız farkı yok.

#### Sorunlar

- LVI-SAM 05: 19 koşuda 31.1–31.9 s'de (üçünde 23.1 s'de) hız farkı başlıyor; 18'i ıraksama eşiğini aşıyor.
  Kanal başına ıraksayan: 64: 1, 48: 5, 32: 9, 24: 2, 16: 1 (10 koşudan).
- kk_lv_16_05_5 eşiğin altında (18.57 m, %4.41) ama 23.1–80.1 s arasında 77 karede hız farkı var; ıraksamadı sayıldı.
- Eşiğe yakın ıraksayanlar: kk_lv_32_05_6 (20.17 m), kk_lv_48_05_6 (20.75 m).
- FAST-LIVO2: 150 koşunun hiçbiri ıraksamadı.
- `kasama.sh` K3 çalışırken düzenlendi (K4 için isteğe bağlı algoritma argümanı). Bash betiği çalışırken okuduğu için
  210. koşudan sonra son satırda sözdizimi hatasıyla kapandı; "seri bitti: k3" satırı `k3.log`'a yazılmadı.
  210 koşunun hepsi tamamlandı ve değerlendirildi; koşulara etkisi yok.


### K4: kaydırılmış 24 kanal maskeleri, yalnız FAST-LIVO2, 3'er koşu (2026-12-18 09:35–10:40)

Maskeler `kbag.EK_MASKE`: 24b = r % 8 ∈ {1, 4, 6}, 24c = r % 8 ∈ {2, 5, 7} (0 = en üst). Bag'ler `kbag.py <D> --maske 24b,24c`
(IMU, kamera ve diğer maskelerin bag'leri değişmedi). Yapılandırma 24 kanalla aynı (`scan_line` 24); fark yalnız LiDAR bag'i.
Koşu adı `kk_fl_24b_<D>_<k>`, `kk_fl_24c_<D>_<k>`; seri `kasama.sh k4 "24b 24c" 3 1 fastlivo2`. Tablolar `lvio/kitti/kek.py`.
18 koşu; başarısız 0, ıraksayan 0. Mevcut 24 kanal ({0, 3, 5}) K1–K3 koşularından.

Kare başına ortanca nokta sayısı (kayit.json):

| dizi | {0, 3, 5} | {1, 4, 6} | {2, 5, 7} |
|---|---|---|---|
| 05 | 47438 | 47190 | 46718 |
| 07 | 46066 | 45975 | 45470 |
| 09 | 47251 | 47025 | 46526 |

#### 24 kanal maskeleri: halkalar ve dikey açılar (k_ortak.KACIK_THETA, 0 = en üst)

| maske (r % 8) | halkalar | dikey açılar (°, aynı sırayla) | açı aralığı (°) | en büyük ardışık aralık (°) |
|---|---|---|---|---|
| {0, 3, 5} | 0, 3, 5, 8, 11, 13, 16, 19, 21, 24, 27, 29, 32, 35, 37, 40, 43, 45, 48, 51, 53, 56, 59, 61 | 1.94, 0.87, 0.18, -0.80, -1.83, -2.55, -3.54, -4.59, -5.25, -6.33, -7.29, -8.06, -9.03, -10.47, -11.60, -13.04, -14.60, -15.66, -17.19, -18.80, -19.74, -21.32, -22.86, -23.97 | -23.97 .. 1.94 | 1.61 |
| {1, 4, 6} | 1, 4, 6, 9, 12, 14, 17, 20, 22, 25, 28, 30, 33, 36, 38, 41, 44, 46, 49, 52, 54, 57, 60, 62 | 1.57, 0.58, -0.09, -1.20, -2.21, -2.87, -3.94, -4.91, -5.61, -6.68, -7.68, -8.31, -9.57, -10.96, -12.12, -13.48, -15.19, -16.18, -17.73, -19.32, -20.22, -21.94, -23.32, -24.51 | -24.51 .. 1.57 | 1.71 |
| {2, 5, 7} | 2, 5, 7, 10, 13, 15, 18, 21, 23, 26, 29, 31, 34, 37, 39, 42, 45, 47, 50, 53, 55, 58, 61, 63 | 1.30, 0.18, -0.45, -1.49, -2.55, -3.24, -4.22, -5.25, -5.96, -7.00, -8.06, -8.71, -10.06, -11.60, -12.56, -14.05, -15.66, -16.55, -18.32, -19.74, -20.79, -22.44, -23.97, -25.00 | -25.00 .. 1.30 | 1.77 |

#### FAST-LIVO2, 24 kanal maskeleri: yatay APE (m) / t_err (%), ortalama [en az, en çok] [koşu, ıraksayan]

| maske (r % 8) | koşular | 05 | 07 | 09 |
|---|---|---|---|---|
| {0, 3, 5} | tümü | 2.27 [1.99, 2.65] / 1.21 [1.19, 1.24] [10, 0] | 0.26 [0.25, 0.29] / 0.83 [0.80, 0.86] [10, 0] | 4.09 [3.80, 4.41] / 1.87 [1.85, 1.89] [10, 0] |
| {0, 3, 5} | 1–3 | 2.29 [1.99, 2.65] / 1.21 [1.20, 1.22] [3, 0] | 0.27 [0.26, 0.29] / 0.83 [0.81, 0.86] [3, 0] | 3.97 [3.80, 4.14] / 1.87 [1.85, 1.89] [3, 0] |
| {1, 4, 6} | tümü | 3.09 [2.71, 3.31] / 1.11 [1.07, 1.14] [3, 0] | 0.38 [0.36, 0.40] / 0.73 [0.70, 0.75] [3, 0] | 4.11 [3.99, 4.21] / 1.59 [1.58, 1.59] [3, 0] |
| {2, 5, 7} | tümü | 2.94 [2.84, 3.11] / 1.21 [1.19, 1.23] [3, 0] | 0.29 [0.29, 0.29] / 0.76 [0.73, 0.78] [3, 0] | 4.22 [3.98, 4.45] / 1.81 [1.77, 1.84] [3, 0] |

#### Koşu başına (1–3. koşular)

| koşu | maske (r % 8) | dizi | yatay APE (m) | t_err (%) | r_err (°/m) | CPU (ms/tarama) | başarısız | ıraksadı |
|---|---|---|---|---|---|---|---|---|
| kk_fl_24_05_1 | {0, 3, 5} | 05 | 2.23 | 1.22 | 0.0064 | 151 | hayır | hayır |
| kk_fl_24_05_2 | {0, 3, 5} | 05 | 2.65 | 1.20 | 0.0062 | 153 | hayır | hayır |
| kk_fl_24_05_3 | {0, 3, 5} | 05 | 1.99 | 1.20 | 0.0062 | 152 | hayır | hayır |
| kk_fl_24_07_1 | {0, 3, 5} | 07 | 0.26 | 0.81 | 0.0063 | 145 | hayır | hayır |
| kk_fl_24_07_2 | {0, 3, 5} | 07 | 0.26 | 0.86 | 0.0066 | 144 | hayır | hayır |
| kk_fl_24_07_3 | {0, 3, 5} | 07 | 0.29 | 0.83 | 0.0064 | 144 | hayır | hayır |
| kk_fl_24_09_1 | {0, 3, 5} | 09 | 4.14 | 1.86 | 0.0080 | 138 | hayır | hayır |
| kk_fl_24_09_2 | {0, 3, 5} | 09 | 3.80 | 1.89 | 0.0079 | 139 | hayır | hayır |
| kk_fl_24_09_3 | {0, 3, 5} | 09 | 3.97 | 1.85 | 0.0078 | 139 | hayır | hayır |
| kk_fl_24b_05_1 | {1, 4, 6} | 05 | 3.31 | 1.14 | 0.0057 | 151 | hayır | hayır |
| kk_fl_24b_05_2 | {1, 4, 6} | 05 | 3.24 | 1.12 | 0.0055 | 155 | hayır | hayır |
| kk_fl_24b_05_3 | {1, 4, 6} | 05 | 2.71 | 1.07 | 0.0055 | 153 | hayır | hayır |
| kk_fl_24b_07_1 | {1, 4, 6} | 07 | 0.36 | 0.75 | 0.0056 | 144 | hayır | hayır |
| kk_fl_24b_07_2 | {1, 4, 6} | 07 | 0.40 | 0.70 | 0.0057 | 147 | hayır | hayır |
| kk_fl_24b_07_3 | {1, 4, 6} | 07 | 0.39 | 0.73 | 0.0057 | 147 | hayır | hayır |
| kk_fl_24b_09_1 | {1, 4, 6} | 09 | 3.99 | 1.59 | 0.0070 | 138 | hayır | hayır |
| kk_fl_24b_09_2 | {1, 4, 6} | 09 | 4.13 | 1.58 | 0.0070 | 140 | hayır | hayır |
| kk_fl_24b_09_3 | {1, 4, 6} | 09 | 4.21 | 1.59 | 0.0070 | 137 | hayır | hayır |
| kk_fl_24c_05_1 | {2, 5, 7} | 05 | 2.84 | 1.22 | 0.0063 | 148 | hayır | hayır |
| kk_fl_24c_05_2 | {2, 5, 7} | 05 | 2.87 | 1.19 | 0.0061 | 146 | hayır | hayır |
| kk_fl_24c_05_3 | {2, 5, 7} | 05 | 3.11 | 1.23 | 0.0063 | 145 | hayır | hayır |
| kk_fl_24c_07_1 | {2, 5, 7} | 07 | 0.29 | 0.78 | 0.0062 | 146 | hayır | hayır |
| kk_fl_24c_07_2 | {2, 5, 7} | 07 | 0.29 | 0.73 | 0.0059 | 147 | hayır | hayır |
| kk_fl_24c_07_3 | {2, 5, 7} | 07 | 0.29 | 0.78 | 0.0059 | 146 | hayır | hayır |
| kk_fl_24c_09_1 | {2, 5, 7} | 09 | 4.45 | 1.84 | 0.0079 | 140 | hayır | hayır |
| kk_fl_24c_09_2 | {2, 5, 7} | 09 | 4.24 | 1.82 | 0.0078 | 138 | hayır | hayır |
| kk_fl_24c_09_3 | {2, 5, 7} | 09 | 3.98 | 1.77 | 0.0077 | 136 | hayır | hayır |

#### Sorunlar

- Yok. K4 zinciri `kasama.sh`'nin K3 sonundaki kapanmasından sonra elle başlatıldı (K3 Sorunlar).
