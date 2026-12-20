# KITTI'de zenginleştirilmiş 16 kanal: LVI-SAM ve FAST-LIVO2

Dal `lvio-deneyleri`, kod `lvio/kitti/z*.py`, `z*.sh`; çıktılar `results/lvio/kitti_zengin/`. Konteynerler, algoritma
derlemeleri, IMU ve kamera bag'leri ve ayarlar K3 ile aynı (`docs/lvio_kitti_kanal.md`). K1–K4 sonuçlarına dokunulmadı.
16 kanallı LiDAR iki yolla zenginleştirildi; sonuç iki sisteme yalnız LiDAR girdisi (nokta bulutu) olarak verildi. Görsel
kısma bir şey verilmedi; iki sistemin görsel kısmı varsayılan haliyle çalışıyor.

Diziler 05, 07, 09. 16 kanal = r % 4 == 0 (r: gerçek halka, 0 = en üst; K3 ile aynı maske).

## 1. Ortak

- Tarama: sync sürüşünün ham, hareket düzeltmesiz taraması; halka `k_ortak.halkalar`; nokta zamanı `k_ortak.nokta_zamani`
  (K3 ile aynı).
- Deskew: her nokta kendi zamanındaki EKF pozuyla dünyaya (1 ms kutular), sonra kamera tetik zamanındaki
  (`velodyne_points/timestamps.txt`) velo çerçevesine. Kod `k_derinlik.py`'deki ile aynı: `ko.dunyaya` + `ko.sensore`.
  EKF `~/veri/kitti/ekf/<D>.tum` (OXTS ileri hız + açısal hızlar), T_imu_velo kaldıracıyla. GT poz kullanılmadı.
- Bag'ler `lvio/kitti/zbag.py` ile, tek seferlik konteynerde (`zbag_hepsi.sh`; pg_ros2 imajı, GPU, ana depo ve KITTI salt
  okunur). Çıktı `results/lvio/kitti_zengin/bag/<D>/{pg64.bag, z16x10.bag}`. `k<kol>/` klasörlerinde IMU ve kamera
  bag'leri K3'ün bag'lerine bağ.
- Yapılandırma `kyapilandir.py` (K3 ile aynı). Değişen yalnız N_SCAN / scan_line (pg64: 64, z16x10: 16) ve FAST-LIVO2'de
  z16x10 için `zero_time_given: true`. `kyapilandir.py`'ye bunun için varsayılanı kapalı `--sifir_zaman` seçeneği eklendi.
  Bu seçenek olmadan üretilen dosyalar K3'ünkilerle aynı (`kk_fl_16_05_1` ile karşılaştırıldı; fark yalnız `seq_name`).

## 2. Kol 1: pg64 (16 kanal + PG, 64 kanal yerlerinde)

- PG derinliği: mevcut `pg_16_1` derinlik görüntüsü (`k_derinlik.py --bag`, `~/veri/kitti/bag/<D>`, konu
  `/kitti/derinlik/pg_16_1`). Görüntü yeniden hesaplanmadı.
  - Final yöntemin parametreleri: maskeli PG, ZED ağırlığı 0.25, 5 yineleme.
  - Stereo SGBM (KITTI ayarı: MODE_SGBM_3WAY, numDisparities 128, blockSize 5, P1 200, P2 800).
  - 16 kanal, tek tarama, EKF'yle tetik zamanına deskew'li.
  - Damga = tetik zamanı. Her karede görüntü damgası ile tetik zamanı arasındaki en büyük fark: 05: 0, 07: 7e-9 ms, 09: 0.
- Sanal noktalar:
  - Gerçek 64 kanal taramasının r % 4 != 0 olan 48 halkasındaki her nokta aynı deskew'le tetik zamanına taşınıyor ve
    cam2'ye düşürülüyor. Piksel `pg.py`'deki gibi yuvarlanıyor; görüntü dışına düşenler atılıyor.
  - Pikselde PG derinliği Z varsa:
    - yön = deskew'li noktanın yönü d (LiDAR ışını);
    - uzaklık s = (Z − t_z) / (R d)_z: ışın üzerinde kamera z'si Z olan nokta (R, t = T_cam2_velo).
  - PG derinliği yoksa nokta atılıyor. Bu kuralla s ≤ 0 çıkan nokta olmadı.
  - Gerçek 64 kanal uzaklığı buluta girmiyor; yalnız doğrulamada (§4) kullanılıyor.
  - Halka = gerçek halka. Velodyne kuralıyla yazılıyor: 63 − r, 0 = en alt; K3 64 kanal bag'iyle aynı.
  - intensity 0.
- Bulut = gerçek 16 kanal noktaları (360°, ham konum, ham zaman, intensity korunur) + sanal noktalar (kamera görüş alanında).
  - Başlık damgası = tarama başı; noktalar zamana göre sıralı; bag zamanı = tarama sonu (K3 ile aynı).
  - N_SCAN / scan_line = 64.
- Nokta zamanı:
  - gerçek 16 kanal noktaları: ham zaman, `time` = nokta zamanı − başlık;
  - sanal noktalar: konumları tetik zamanındaki çerçevede, `time` = tetik − başlık (≈ 52 ms).

## 3. Kol 2: z16x10 (16 + 10 tarama, PG yok)

- Son 10 taramanın 16 kanal noktaları; baştaki 9 karede eldeki taramalar kullanıldı (tam 10 tarama ilk kez kare 9'da).
- Noktalar deskew'le en yeni taramanın tetik zamanındaki çerçevesine taşınıyor (EKF pozları, nokta başına).
- Görünürlük denetimi: `pg.visible_mask`, tau 0.2, başvuru en yeni taramanın 16 halkası, 2008 açı bölmesi. Ayarlar
  `k_derinlik.py`'deki birikimle aynı; fark: denetim 360° bulutun bütününe uygulanıyor (`k_derinlik.py`'de yalnız kamera
  kapısındaki noktalara uygulanıyordu).
- En yeni tarama önde: LVI-SAM menzil görüntüsünde hücre başına ilk nokta kalıyor; CitrusFarm A1 ile aynı.
- Halka korunuyor (16 halka, K3 16 kanal bag'indeki gibi alttan 0..15). N_SCAN / scan_line = 16. intensity korunuyor.
- Zaman (CitrusFarm A1 kuralı): başlık damgası = tetik zamanı, bütün noktalarda `time` = 0; bag zamanı = tarama sonu.
- 360° bulut.

## 4. Deskew uyumu (kod incelemesi)

**LVI-SAM (`imageProjection.cpp`).**
- Nokta zamanı = başlık + `time`.
- Her nokta, buluttaki ilk noktanın zamanındaki çerçeveye taşınıyor. Taşımada yalnız IMU dönmesi kullanılıyor: `findPosition` sıfır döndürüyor.
- Odometri başlık damgasıyla yayınlanıyor.
- pg64:
  - İlk nokta en erken gerçek noktadır (`time` ≈ 2 µs, sıralı bulut). Gerçek noktalar ham zamanlarıyla, K3'teki gibi düzeltiliyor.
  - Sanal noktalar tetik zamanındaki çerçevedeler ve `time` alanları tetik zamanını veriyor. Bu yüzden onlara tetik zamanından tarama başına olan dönme uygulanıyor.
  - Kalan tutarsızlık: LVI-SAM'in kendisi de yalnız dönmeyi düzeltiyor, öteleme düzeltmesi yok. Gerçek noktalarla aynı.
- z16x10: bütün noktalar aynı zamanda (başlık = tetik, `time` = 0). Bu yüzden `transBt` birim dönüşüm; bulut ikinci kez değişmiyor. Bulut tetik zamanının çerçevesinde ve damgası tetik zamanı.

**FAST-LIVO2 (`preprocess.cpp`, `LIVMapper.cpp`).**
- `curvature` = `time` · 1000 (ms).
- Tarama, görüntü yakalama zamanında bölünüyor: başlık + `time` < görüntü zamanı olan noktalar o LIO güncellemesine, kalanlar bir sonrakine giriyor. Her nokta kendi zamanıyla güncelleme zamanına taşınıyor.
- Görüntü damgası (image_02) tetikten 0.27 ms sonra ile 4.54 ms önce arasında. Ortalama: 05: −1.63, 07: −1.51, 09: −1.45 ms. Görüntü 05 ve 07'de her karede, 09'da karelerin %95.3'ünde önce.
- pg64: sanal noktalar (tetik zamanı) ve tetikten sonraki gerçek noktalar bir sonraki güncellemeye giriyor; zamanları korunuyor.
- z16x10:
  - Son nokta zamanı 0. `zero_time_given: true` ile verilen zaman kullanılıyor. Bu ayar olmadan zaman azimut ve halkadan uydurulurdu.
  - Bütün noktalar aynı zamanda (başlık = tetik). Güncelleme zamanına hepsi aynı katı hareketle taşınıyor; bulut ikinci kez bozulmuyor.
  - Başlık, görüntü zamanından sonra olduğu için bulut bir sonraki görüntünün güncellemesinde işleniyor.

## 5. Derinlik doğrulaması (koşulardan önce)

`zozet.py` (bag/<D>/dogrulama.npz, kayit.json). Uzaklık kutuları gerçek uzaklık g'ye göre.

### pg64 derinlik doğrulaması: sanal nokta uzaklığı s, aynı ışındaki gerçek 64 kanal uzaklığı g, e = s − g

| dizi | g kutusu (m) | nokta | ortanca |e|/g | ortalama |e| (m) | işaretli sapma (m) | |e| > 1 m payı |
|---|---|---|---|---|---|---|
| 05 | 0-10 | 11482009 | 0.76 % | 0.51 | +0.36 | 4.4 % |
| 05 | 10-20 | 15025387 | 1.17 % | 0.96 | +0.16 | 12.8 % |
| 05 | 20-40 | 6476425 | 2.69 % | 2.24 | -0.22 | 39.0 % |
| 05 | 40+ | 1586940 | 5.25 % | 5.79 | -0.41 | 77.6 % |
| 05 | tum | 34570761 | 1.17 % | 1.27 | +0.13 | 17.9 % |
| 07 | 0-10 | 4199632 | 0.85 % | 1.56 | +1.40 | 5.6 % |
| 07 | 10-20 | 5962764 | 1.26 % | 1.04 | +0.37 | 11.7 % |
| 07 | 20-40 | 2412993 | 2.69 % | 2.05 | -0.21 | 37.6 % |
| 07 | 40+ | 480770 | 4.90 % | 5.38 | -1.42 | 75.8 % |
| 07 | tum | 13056159 | 1.29 % | 1.55 | +0.53 | 16.9 % |
| 09 | 0-10 | 5902607 | 0.76 % | 0.87 | +0.75 | 3.2 % |
| 09 | 10-20 | 8649495 | 1.15 % | 0.97 | +0.46 | 10.3 % |
| 09 | 20-40 | 4120472 | 2.51 % | 2.19 | +0.13 | 37.2 % |
| 09 | 40+ | 1129799 | 4.90 % | 5.55 | -0.48 | 76.3 % |
| 09 | tum | 19802373 | 1.20 % | 1.45 | +0.42 | 17.6 % |
| toplam | 0-10 | 21584248 | 0.78 % | 0.81 | +0.67 | 4.3 % |
| toplam | 10-20 | 29637646 | 1.17 % | 0.98 | +0.29 | 11.9 % |
| toplam | 20-40 | 13009890 | 2.63 % | 2.19 | -0.11 | 38.2 % |
| toplam | 40+ | 3197509 | 5.01 % | 5.64 | -0.58 | 76.9 % |
| toplam | tum | 67429293 | 1.20 % | 1.38 | +0.29 | 17.6 % |

### Kamera alanındaki gizlenen halka noktaları ve bulut boyutları

| dizi | kare | gizlenen halkaların görüntüye düşen noktası | doldurulan | doldurma oranı | PG derinliği yok | pg64 nokta medyanı (sanal) | z16x10 nokta medyanı | görünürlükle atılan | en yeni taramadan atılan |
|---|---|---|---|---|---|---|---|---|---|
| 05 | 2761 | 41080089 | 34570761 | 84.2 % | 15.8 % | 44380 (12688) | 296649 | 6.1 % | 63509 |
| 07 | 1101 | 15872779 | 13056159 | 82.3 % | 17.7 % | 42974 (12111) | 294967 | 4.5 % | 37616 |
| 09 | 1591 | 23456258 | 19802373 | 84.4 % | 15.6 % | 44119 (12729) | 300079 | 4.9 % | 8864 |

## 6. Örnek görseller

`results/lvio/kitti_zengin/sekil/ornek_<D>_<kare>.png` (`zgorsel.py`): 05 kare 1000, 07 kare 500, 09 kare 800.
- Sütunlar: gerçek 64, gerçek 16, pg64, 16 + 10 tarama.
- Üst satır: üstten görünüm (renk = z). Alt satır: cam2 görüntüsüne izdüşüm (renk = kamera derinliği).
- Bütün bulutlar tetik zamanındaki çerçevede. pg64'ün gerçek 16 kanal noktaları da görselde deskew'li; bag'de ham.

## 7. Koşular ve değerlendirme

- Koşu: `zkos.sh <alg> <pg64|z16x10> <D> <ad>`; seri `zasama.sh <günlük> <koşu sayısı> [başlangıç]`.
  - Sıra: koşu > dizi > algoritma > kol.
  - Koşu adı `kz_<lv|fl>_<kol>_<D>_<k>`.
- Aşama 1: `zasama.sh z1 3` (36 koşu). Aşama 2 onaydan sonra: `zasama.sh z2 10 4`.
- Değerlendirme `zeval.py`: `keval.py`'nin aynısı.
  - Ölçüler `k_odom_degerlendir.kol_degerlendir`'den.
  - Başarısız: düğüm öldü, kapsam < %90 ya da 5 s'den uzun kayıp.
  - Iraksama: yatay APE > 20 m ya da t_err > %10.
  - Iraksayan ve başarısız koşular tabloda kalıyor ve sayılıyor.
- Özet `zozet.py`:
  - Gerçek 64 / 32 / 16 satırları K3'ün 10'ar koşusu.
  - Test: her kol, aynı algoritmanın K3 gerçek 64 / 32 / 16 koşularına karşı eşsiz kesin permütasyon testi (iki yönlü, ortalama farkı, bütün ayrışımlar).

## 8. Sonuçlar

**Aşama 1** (`zasama.sh z1 3`, 2026-12-18 14:34–16:58): 36 koşu. Başlamayan 0, başarısız 1, ıraksayan 4. Hepsi tablolarda.
`results/lvio/kitti_zengin/tablo_z1.md`, `ozet_z1.json`. Gerçek 64 / 32 / 16 satırları K3'ün 10'ar koşusu. 3'e karşı 10 koşuda
en küçük p 1/286 = 0.003.

### Tek tablo: yatay APE ortalama [en az, en çok] (m) / t_err ortalaması (%), ıraksayan (koşu sayısı)

| algoritma | girdi | 05 | 07 | 09 |
|---|---|---|---|---|
| LVI-SAM | gerçek 64 | 3.53 [1.02, 25.05] / 1.03, ıraksayan 1 (10) | 0.55 [0.55, 0.56] / 0.76, ıraksayan 0 (10) | 7.33 [7.29, 7.38] / 1.42, ıraksayan 0 (10) |
| LVI-SAM | gerçek 32 | 34.90 [1.90, 77.32] / 7.32, ıraksayan 9 (10) | 0.58 [0.57, 0.59] / 0.78, ıraksayan 0 (10) | 8.21 [8.05, 8.35] / 1.46, ıraksayan 0 (10) |
| LVI-SAM | gerçek 16 | 8.82 [2.38, 50.14] / 2.50, ıraksayan 1 (10) | 0.59 [0.58, 0.61] / 0.76, ıraksayan 0 (10) | 9.86 [9.81, 9.94] / 1.66, ıraksayan 0 (10) |
| LVI-SAM | pg64 | 19.21 [1.83, 28.12] / 3.27, ıraksayan 2 (3) | 0.51 [0.50, 0.51] / 0.64, ıraksayan 0 (3) | 9.43 [9.14, 9.61] / 1.51, ıraksayan 0 (3) |
| LVI-SAM | 16 + 10 tarama | 1.71 [1.69, 1.74] / 0.61, ıraksayan 0 (3) | 0.49 [0.46, 0.51] / 0.38, ıraksayan 0 (3) | 1.93 [1.86, 1.98] / 0.85, ıraksayan 0 (3) |
| FAST-LIVO2 | gerçek 64 | 2.34 [1.98, 2.68] / 1.12, ıraksayan 0 (10) | 0.29 [0.28, 0.30] / 0.81, ıraksayan 0 (10) | 3.18 [3.01, 3.34] / 1.70, ıraksayan 0 (10) |
| FAST-LIVO2 | gerçek 32 | 2.66 [2.40, 2.95] / 1.19, ıraksayan 0 (10) | 0.38 [0.34, 0.41] / 0.81, ıraksayan 0 (10) | 3.94 [3.78, 4.08] / 1.70, ıraksayan 0 (10) |
| FAST-LIVO2 | gerçek 16 | 3.27 [2.61, 3.87] / 1.26, ıraksayan 0 (10) | 0.48 [0.45, 0.51] / 0.77, ıraksayan 0 (10) | 5.14 [4.97, 5.35] / 1.75, ıraksayan 0 (10) |
| FAST-LIVO2 | pg64 | 5.30 [5.19, 5.42] / 1.48, ıraksayan 0 (3) | 1.30 [1.27, 1.34] / 1.26, ıraksayan 0 (3) | 4.38 [4.23, 4.45] / 2.13, ıraksayan 0 (3) |
| FAST-LIVO2 | 16 + 10 tarama | 6.25 [5.43, 7.83] / 3.68, ıraksayan 0 (3), başarısız 1 | 4.81 [1.97, 8.91] / 3.82, ıraksayan 0 (3) | 23.13 [8.22, 40.98] / 4.53, ıraksayan 2 (3) |

### 3B APE (m): ortalama [en az, en çok]

| algoritma | girdi | 05 | 07 | 09 |
|---|---|---|---|---|
| LVI-SAM | gerçek 64 | 4.24 [1.85, 25.07] | 0.58 [0.58, 0.59] | 7.81 [7.74, 7.88] |
| LVI-SAM | gerçek 32 | 35.83 [2.34, 79.65] | 0.62 [0.61, 0.64] | 8.47 [8.30, 8.61] |
| LVI-SAM | gerçek 16 | 10.04 [2.83, 58.69] | 0.76 [0.73, 0.80] | 9.99 [9.92, 10.08] |
| LVI-SAM | pg64 | 20.62 [4.97, 28.73] | 0.65 [0.63, 0.67] | 9.65 [9.37, 9.82] |
| LVI-SAM | 16 + 10 tarama | 2.21 [2.18, 2.23] | 0.54 [0.52, 0.56] | 3.07 [2.85, 3.20] |
| FAST-LIVO2 | gerçek 64 | 2.92 [2.69, 3.15] | 0.53 [0.46, 0.56] | 3.88 [3.73, 4.02] |
| FAST-LIVO2 | gerçek 32 | 3.25 [3.05, 3.47] | 0.52 [0.49, 0.55] | 4.54 [4.40, 4.66] |
| FAST-LIVO2 | gerçek 16 | 3.92 [3.18, 4.61] | 0.58 [0.55, 0.61] | 5.63 [5.47, 5.79] |
| FAST-LIVO2 | pg64 | 5.77 [5.67, 5.88] | 1.62 [1.61, 1.64] | 5.19 [5.05, 5.33] |
| FAST-LIVO2 | 16 + 10 tarama | 18.51 [15.73, 23.08] | 7.60 [4.52, 11.97] | 29.74 [21.44, 45.09] |

### r_err (°/m): ortalama [en az, en çok]

| algoritma | girdi | 05 | 07 | 09 |
|---|---|---|---|---|
| LVI-SAM | gerçek 64 | 0.0040 [0.0037, 0.0061] | 0.0035 [0.0034, 0.0035] | 0.0048 [0.0048, 0.0048] |
| LVI-SAM | gerçek 32 | 0.0092 [0.0039, 0.0206] | 0.0033 [0.0032, 0.0034] | 0.0047 [0.0047, 0.0048] |
| LVI-SAM | gerçek 16 | 0.0061 [0.0040, 0.0202] | 0.0031 [0.0030, 0.0032] | 0.0053 [0.0053, 0.0054] |
| LVI-SAM | pg64 | 0.0055 [0.0038, 0.0065] | 0.0050 [0.0050, 0.0051] | 0.0059 [0.0058, 0.0060] |
| LVI-SAM | 16 + 10 tarama | 0.0038 [0.0038, 0.0039] | 0.0028 [0.0028, 0.0028] | 0.0039 [0.0039, 0.0039] |
| FAST-LIVO2 | gerçek 64 | 0.0057 [0.0056, 0.0059] | 0.0059 [0.0058, 0.0060] | 0.0072 [0.0072, 0.0073] |
| FAST-LIVO2 | gerçek 32 | 0.0060 [0.0058, 0.0061] | 0.0062 [0.0061, 0.0063] | 0.0073 [0.0073, 0.0074] |
| FAST-LIVO2 | gerçek 16 | 0.0062 [0.0060, 0.0065] | 0.0063 [0.0060, 0.0065] | 0.0075 [0.0073, 0.0076] |
| FAST-LIVO2 | pg64 | 0.0076 [0.0075, 0.0077] | 0.0084 [0.0083, 0.0085] | 0.0086 [0.0086, 0.0087] |
| FAST-LIVO2 | 16 + 10 tarama | 0.0161 [0.0159, 0.0163] | 0.0263 [0.0239, 0.0306] | 0.0142 [0.0133, 0.0154] |

### yol oranı: ortalama [en az, en çok]

| algoritma | girdi | 05 | 07 | 09 |
|---|---|---|---|---|
| LVI-SAM | gerçek 64 | 1.004 [1.001, 1.038] | 1.001 [1.001, 1.001] | 0.999 [0.999, 0.999] |
| LVI-SAM | gerçek 32 | 1.079 [1.001, 1.203] | 1.001 [1.001, 1.001] | 1.000 [1.000, 1.000] |
| LVI-SAM | gerçek 16 | 1.021 [1.001, 1.154] | 1.001 [1.001, 1.001] | 0.999 [0.999, 0.999] |
| LVI-SAM | pg64 | 1.029 [1.002, 1.043] | 1.002 [1.002, 1.003] | 1.001 [1.001, 1.001] |
| LVI-SAM | 16 + 10 tarama | 1.000 [1.000, 1.000] | 1.000 [1.000, 1.000] | 0.999 [0.999, 0.999] |
| FAST-LIVO2 | gerçek 64 | 1.000 [1.000, 1.000] | 1.000 [1.000, 1.001] | 0.998 [0.998, 0.998] |
| FAST-LIVO2 | gerçek 32 | 1.000 [1.000, 1.001] | 1.001 [1.001, 1.001] | 0.999 [0.998, 0.999] |
| FAST-LIVO2 | gerçek 16 | 0.999 [0.999, 1.000] | 1.000 [1.000, 1.001] | 0.998 [0.997, 0.998] |
| FAST-LIVO2 | pg64 | 1.001 [1.001, 1.001] | 1.001 [1.001, 1.001] | 0.999 [0.998, 0.999] |
| FAST-LIVO2 | 16 + 10 tarama | 1.057 [1.053, 1.060] | 1.117 [1.091, 1.140] | 1.079 [1.003, 1.204] |

### Eşsiz kesin permütasyon testi, yatay APE (m): fark (kol − başvuru), p (n kol / n başvuru)

| algoritma | kol | başvuru | 05 | 07 | 09 |
|---|---|---|---|---|---|
| LVI-SAM | pg64 | gerçek 64 | +15.69, p 0.007 (3/10) | -0.05, p 0.003 (3/10) | +2.10, p 0.003 (3/10) |
| LVI-SAM | pg64 | gerçek 32 | -15.68, p 0.301 (3/10) | -0.07, p 0.003 (3/10) | +1.22, p 0.003 (3/10) |
| LVI-SAM | pg64 | gerçek 16 | +10.40, p 0.434 (3/10) | -0.08, p 0.003 (3/10) | -0.43, p 0.003 (3/10) |
| LVI-SAM | 16 + 10 tarama | gerçek 64 | -1.81, p 1.000 (3/10) | -0.06, p 0.003 (3/10) | -5.40, p 0.003 (3/10) |
| LVI-SAM | 16 + 10 tarama | gerçek 32 | -33.18, p 0.028 (3/10) | -0.09, p 0.003 (3/10) | -6.28, p 0.003 (3/10) |
| LVI-SAM | 16 + 10 tarama | gerçek 16 | -7.10, p 0.234 (3/10) | -0.10, p 0.003 (3/10) | -7.93, p 0.003 (3/10) |
| FAST-LIVO2 | pg64 | gerçek 64 | +2.96, p 0.003 (3/10) | +1.00, p 0.003 (3/10) | +1.19, p 0.003 (3/10) |
| FAST-LIVO2 | pg64 | gerçek 32 | +2.63, p 0.003 (3/10) | +0.91, p 0.003 (3/10) | +0.43, p 0.003 (3/10) |
| FAST-LIVO2 | pg64 | gerçek 16 | +2.03, p 0.003 (3/10) | +0.82, p 0.003 (3/10) | -0.76, p 0.003 (3/10) |
| FAST-LIVO2 | 16 + 10 tarama | gerçek 64 | +3.92, p 0.003 (3/10) | +4.52, p 0.003 (3/10) | +19.94, p 0.003 (3/10) |
| FAST-LIVO2 | 16 + 10 tarama | gerçek 32 | +3.59, p 0.003 (3/10) | +4.43, p 0.003 (3/10) | +19.18, p 0.003 (3/10) |
| FAST-LIVO2 | 16 + 10 tarama | gerçek 16 | +2.99, p 0.003 (3/10) | +4.33, p 0.003 (3/10) | +17.99, p 0.003 (3/10) |

### Eşsiz kesin permütasyon testi, t_err (%): fark (kol − başvuru), p (n kol / n başvuru)

| algoritma | kol | başvuru | 05 | 07 | 09 |
|---|---|---|---|---|---|
| LVI-SAM | pg64 | gerçek 64 | +2.24, p 0.007 (3/10) | -0.12, p 0.003 (3/10) | +0.09, p 0.003 (3/10) |
| LVI-SAM | pg64 | gerçek 32 | -4.04, p 0.241 (3/10) | -0.13, p 0.003 (3/10) | +0.05, p 0.003 (3/10) |
| LVI-SAM | pg64 | gerçek 16 | +0.77, p 0.913 (3/10) | -0.12, p 0.003 (3/10) | -0.15, p 0.003 (3/10) |
| LVI-SAM | 16 + 10 tarama | gerçek 64 | -0.42, p 0.234 (3/10) | -0.38, p 0.003 (3/10) | -0.57, p 0.003 (3/10) |
| LVI-SAM | 16 + 10 tarama | gerçek 32 | -6.70, p 0.049 (3/10) | -0.40, p 0.003 (3/10) | -0.61, p 0.003 (3/10) |
| LVI-SAM | 16 + 10 tarama | gerçek 16 | -1.89, p 0.234 (3/10) | -0.38, p 0.003 (3/10) | -0.82, p 0.003 (3/10) |
| FAST-LIVO2 | pg64 | gerçek 64 | +0.36, p 0.003 (3/10) | +0.44, p 0.003 (3/10) | +0.44, p 0.003 (3/10) |
| FAST-LIVO2 | pg64 | gerçek 32 | +0.29, p 0.003 (3/10) | +0.44, p 0.003 (3/10) | +0.43, p 0.003 (3/10) |
| FAST-LIVO2 | pg64 | gerçek 16 | +0.22, p 0.003 (3/10) | +0.48, p 0.003 (3/10) | +0.39, p 0.003 (3/10) |
| FAST-LIVO2 | 16 + 10 tarama | gerçek 64 | +2.55, p 0.003 (3/10) | +3.00, p 0.003 (3/10) | +2.83, p 0.003 (3/10) |
| FAST-LIVO2 | 16 + 10 tarama | gerçek 32 | +2.49, p 0.003 (3/10) | +3.00, p 0.003 (3/10) | +2.82, p 0.003 (3/10) |
| FAST-LIVO2 | 16 + 10 tarama | gerçek 16 | +2.41, p 0.003 (3/10) | +3.04, p 0.003 (3/10) | +2.78, p 0.003 (3/10) |

### Eşsiz kesin permütasyon testi, r_err (°/m): fark (kol − başvuru), p (n kol / n başvuru)

| algoritma | kol | başvuru | 05 | 07 | 09 |
|---|---|---|---|---|---|
| LVI-SAM | pg64 | gerçek 64 | +0.0015, p 0.007 (3/10) | +0.0016, p 0.003 (3/10) | +0.0011, p 0.003 (3/10) |
| LVI-SAM | pg64 | gerçek 32 | -0.0037, p 0.266 (3/10) | +0.0018, p 0.003 (3/10) | +0.0011, p 0.003 (3/10) |
| LVI-SAM | pg64 | gerçek 16 | -0.0005, p 0.909 (3/10) | +0.0020, p 0.003 (3/10) | +0.0005, p 0.003 (3/10) |
| LVI-SAM | 16 + 10 tarama | gerçek 64 | -0.0001, p 0.986 (3/10) | -0.0007, p 0.003 (3/10) | -0.0009, p 0.003 (3/10) |
| LVI-SAM | 16 + 10 tarama | gerçek 32 | -0.0054, p 0.049 (3/10) | -0.0005, p 0.003 (3/10) | -0.0009, p 0.003 (3/10) |
| LVI-SAM | 16 + 10 tarama | gerçek 16 | -0.0022, p 0.234 (3/10) | -0.0003, p 0.003 (3/10) | -0.0015, p 0.003 (3/10) |
| FAST-LIVO2 | pg64 | gerçek 64 | +0.0019, p 0.003 (3/10) | +0.0025, p 0.003 (3/10) | +0.0014, p 0.003 (3/10) |
| FAST-LIVO2 | pg64 | gerçek 32 | +0.0016, p 0.003 (3/10) | +0.0022, p 0.003 (3/10) | +0.0013, p 0.003 (3/10) |
| FAST-LIVO2 | pg64 | gerçek 16 | +0.0013, p 0.003 (3/10) | +0.0021, p 0.003 (3/10) | +0.0011, p 0.003 (3/10) |
| FAST-LIVO2 | 16 + 10 tarama | gerçek 64 | +0.0104, p 0.003 (3/10) | +0.0204, p 0.003 (3/10) | +0.0070, p 0.003 (3/10) |
| FAST-LIVO2 | 16 + 10 tarama | gerçek 32 | +0.0101, p 0.003 (3/10) | +0.0201, p 0.003 (3/10) | +0.0069, p 0.003 (3/10) |
| FAST-LIVO2 | 16 + 10 tarama | gerçek 16 | +0.0098, p 0.003 (3/10) | +0.0200, p 0.003 (3/10) | +0.0068, p 0.003 (3/10) |

### Koşu başına (pg64, 16 + 10 tarama)

| koşu | yatay APE (m) | 3B APE (m) | t_err (%) | r_err (°/m) | yol oranı | kapsam | başarısız | ıraksadı |
|---|---|---|---|---|---|---|---|---|
| kz_fl_pg64_05_1 | 5.19 | 5.67 | 1.50 | 0.0077 | 1.001 | 0.998 | False | False |
| kz_fl_pg64_05_2 | 5.27 | 5.76 | 1.46 | 0.0075 | 1.001 | 0.998 | False | False |
| kz_fl_pg64_05_3 | 5.42 | 5.88 | 1.48 | 0.0075 | 1.001 | 0.998 | False | False |
| kz_fl_pg64_07_1 | 1.34 | 1.61 | 1.22 | 0.0083 | 1.001 | 0.995 | False | False |
| kz_fl_pg64_07_2 | 1.29 | 1.61 | 1.26 | 0.0083 | 1.001 | 0.995 | False | False |
| kz_fl_pg64_07_3 | 1.27 | 1.64 | 1.29 | 0.0085 | 1.001 | 0.995 | False | False |
| kz_fl_pg64_09_1 | 4.45 | 5.20 | 2.13 | 0.0087 | 0.998 | 0.996 | False | False |
| kz_fl_pg64_09_2 | 4.45 | 5.33 | 2.13 | 0.0086 | 0.999 | 0.996 | False | False |
| kz_fl_pg64_09_3 | 4.23 | 5.05 | 2.14 | 0.0086 | 0.999 | 0.996 | False | False |
| kz_fl_z16x10_05_1 | 7.83 | 16.71 | 3.51 | 0.0159 | 1.060 | 0.992 | True | False |
| kz_fl_z16x10_05_2 | 5.43 | 15.73 | 3.22 | 0.0160 | 1.053 | 0.998 | False | False |
| kz_fl_z16x10_05_3 | 5.50 | 23.08 | 4.30 | 0.0163 | 1.057 | 0.998 | False | False |
| kz_fl_z16x10_07_1 | 3.55 | 4.52 | 2.97 | 0.0244 | 1.119 | 0.995 | False | False |
| kz_fl_z16x10_07_2 | 8.91 | 11.97 | 5.31 | 0.0306 | 1.140 | 0.995 | False | False |
| kz_fl_z16x10_07_3 | 1.97 | 6.32 | 3.17 | 0.0239 | 1.091 | 0.995 | False | False |
| kz_fl_z16x10_09_1 | 20.18 | 21.44 | 3.52 | 0.0140 | 1.029 | 0.996 | False | True |
| kz_fl_z16x10_09_2 | 8.22 | 22.70 | 3.62 | 0.0133 | 1.003 | 0.996 | False | False |
| kz_fl_z16x10_09_3 | 40.98 | 45.09 | 6.45 | 0.0154 | 1.204 | 0.996 | False | True |
| kz_lv_pg64_05_1 | 28.12 | 28.73 | 4.50 | 0.0065 | 1.043 | 0.999 | False | True |
| kz_lv_pg64_05_2 | 1.83 | 4.97 | 0.93 | 0.0038 | 1.002 | 0.999 | False | False |
| kz_lv_pg64_05_3 | 27.69 | 28.15 | 4.39 | 0.0063 | 1.042 | 0.999 | False | True |
| kz_lv_pg64_07_1 | 0.51 | 0.67 | 0.64 | 0.0050 | 1.003 | 0.997 | False | False |
| kz_lv_pg64_07_2 | 0.51 | 0.65 | 0.65 | 0.0051 | 1.002 | 0.997 | False | False |
| kz_lv_pg64_07_3 | 0.50 | 0.63 | 0.64 | 0.0050 | 1.002 | 0.997 | False | False |
| kz_lv_pg64_09_1 | 9.14 | 9.37 | 1.49 | 0.0058 | 1.001 | 0.998 | False | False |
| kz_lv_pg64_09_2 | 9.55 | 9.77 | 1.53 | 0.0059 | 1.001 | 0.998 | False | False |
| kz_lv_pg64_09_3 | 9.61 | 9.82 | 1.52 | 0.0060 | 1.001 | 0.998 | False | False |
| kz_lv_z16x10_05_1 | 1.72 | 2.18 | 0.61 | 0.0038 | 1.000 | 0.999 | False | False |
| kz_lv_z16x10_05_2 | 1.74 | 2.21 | 0.60 | 0.0039 | 1.000 | 0.999 | False | False |
| kz_lv_z16x10_05_3 | 1.69 | 2.23 | 0.62 | 0.0039 | 1.000 | 0.999 | False | False |
| kz_lv_z16x10_07_1 | 0.50 | 0.55 | 0.38 | 0.0028 | 1.000 | 0.998 | False | False |
| kz_lv_z16x10_07_2 | 0.51 | 0.56 | 0.38 | 0.0028 | 1.000 | 0.998 | False | False |
| kz_lv_z16x10_07_3 | 0.46 | 0.52 | 0.38 | 0.0028 | 1.000 | 0.998 | False | False |
| kz_lv_z16x10_09_1 | 1.98 | 3.15 | 0.84 | 0.0039 | 0.999 | 0.999 | False | False |
| kz_lv_z16x10_09_2 | 1.95 | 3.20 | 0.84 | 0.0039 | 0.999 | 0.999 | False | False |
| kz_lv_z16x10_09_3 | 1.86 | 2.85 | 0.85 | 0.0039 | 0.999 | 0.999 | False | False |

## 9. Sorunlar

- `zbag.py`'nin ilk tam çalıştırmasında 07, deneme çalıştırmasından kalan bag yüzünden yazılamadı (rosbags var olan dosyanın
  üstüne yazmıyor). Betiğe eski bag'i silme adımı eklendi; 07 yeniden üretildi.
- FAST-LIVO2 z16x10'da düğümün belleği koşu boyunca büyüyor. Düğümlerin RSS'i 10 s'de bir kaydedildi
  (`results/lvio/kitti_zengin/bellek.log`); kayıt `kz_fl_z16x10_05_1`'den sonra başladı. Tepe değerler (GB):

  | kol | 05 | 07 | 09 |
  |---|---|---|---|
  | FAST-LIVO2 z16x10 | 59.5, 59.0 (koşu 2, 3) | 21.9, 21.4, 21.0 | 40.7, 40.8, 42.8 |
  | FAST-LIVO2 pg64 | 13.9, 13.8 (koşu 2, 3) | 5.2, 5.2, 5.2 | 9.7, 9.7, 9.7 |
  | LVI-SAM (iki kol) | ≤ 0.8 | ≤ 0.6 | ≤ 0.8 |

  Makinenin belleği 62 GB.
  - `kz_fl_z16x10_05_1`'de düğüm, oynatma bittikten sonra kuyruktaki taramaları işlerken −9 sinyaliyle sonlandı.
    Oynatma sonrası bekleme 156 s sürdü. Kural gereği başarısız sayıldı.
  - Çekirdek günlüğü okunamadı; bellek dolması kaydı doğrudan görülmedi.
  - 05'in sonraki iki koşusunda tepe 59.5 ve 59.0 GB oldu; boş bellek 0.7 GB'a indi. Bu sırada Claude Code'un iki bekleme
    kabuğu bellek darlığı yüzünden kapatıldı; seri etkilenmedi.
- FAST-LIVO2 z16x10 gerçek zamanın gerisinde kalıyor:
  - oynatma sonrası bekleme 05'te 135–156 s, 07'de 40–45 s, 09'da 116–123 s (öteki kollarda ≈ 10 s);
  - CPU 398–483 ms/tarama (pg64'te 141–157).
- Eşsiz permütasyon testi ortalama farkına dayanıyor. Başvuru grubundaki tek bir ıraksayan koşu ortalamayı kaydırıyor
  (ör. LVI-SAM gerçek 64, 05: 25.05 m'lik koşu; z16x10'a karşı fark −1.81 m, p 1.000).

## 10. Aşama 1 kontrolleri (3'er koşu)

Aşama 2 başlatılmadı. Üç kontrol, 3'er koşu. Her kol, kendi algoritmasının K3 gerçek 64 / 32 / 16 koşularıyla ve Aşama 1'deki
karşılık gelen koluyla karşılaştırıldı. IMU, kamera, yapılandırma (`kyapilandir.py`) ve değerlendirme (`zeval.py` = `keval.py`
kuralları) Aşama 1 ile aynı.

### 10.1 Kollar

| algoritma | kol (koşu adı) | LiDAR bulutu | birikim pozları | seyreltme | N_SCAN / scan_line |
|---|---|---|---|---|---|
| LVI-SAM | 16x10_oz (`z16x10oz`) | 16 + 10 tarama | K3 `kk_lv_16_<D>_1` kestirimi | yok | 16 |
| FAST-LIVO2 | 16x10_vox (`z16x10vox`) | 16 + 10 tarama | OXTS EKF | voxel 0.065 m | 16 |
| FAST-LIVO2 | 16x10_oz (`z16x10ozvox`) | 16 + 10 tarama | K3 `kk_fl_16_<D>_1` kestirimi | voxel 0.065 m | 16 |
| FAST-LIVO2 | pg64_20 (`pg64m20`) | pg64, sanal nokta uzaklığı ≤ 20 m | OXTS EKF (pg64 ile aynı) | yok | 64 |

- Bag'ler `zbag.py --varyant <ad> --tur <pg64|z16x10>` ile (`zbag_varyant.sh`, Aşama 1 ile aynı container) üretildi:
  `results/lvio/kitti_zengin/bag/<D>/<ad>.bag`, `k<ad>/`, `kayit_<ad>.json`, `sayim_<ad>.npz`, `zbag_<ad>.log`.
  Aşama 1 bag'lerine dokunulmadı.
- Yeniden yapılandırma denetimi: `zbag.py`'ye seçenekler eklendikten sonra seçeneksiz varyant (`--tur pg64`, `--tur z16x10`)
  07'nin ilk 30 karesinde Aşama 1 bag'lerinin ilk 30 mesajıyla bayt bayt aynı (bag zamanı, başlık damgası, nokta verisi).

#### GPS'siz pozlar (16x10_oz)

- Birikimde (her taramanın nokta başına deskew'i ve en yeni taramanın tetik zamanındaki çerçevesine taşıma) OXTS EKF yerine aynı
  algoritmanın K3 gerçek 16 kanal koşusunun `tum.txt` kestirimi kullanıldı. Deskew, görünürlük denetimi, halka, zaman alanı,
  sıralama Aşama 1 z16x10 ile aynı.
- Seçilen koşu: her algoritma ve dizi için ıraksamayan, başarısız olmayan ilk koşu (koşu 1).

  | algoritma | dizi | koşu | yatay APE (m) | poz sayısı | poz aralığı (ortanca) | kapsam dışı (baş / son, s) | çerçeve |
  |---|---|---|---|---|---|---|---|
  | LVI-SAM | 05 | kk_lv_16_05_1 | 2.48 | 1380 | 0.208 s | 0.000 / 0.312 | velodyne |
  | LVI-SAM | 07 | kk_lv_16_07_1 | 0.59 | 550 | 0.208 s | 0.000 / 0.312 | velodyne |
  | LVI-SAM | 09 | kk_lv_16_09_1 | 9.81 | 795 | 0.208 s | 0.000 / 0.311 | velodyne |
  | FAST-LIVO2 | 05 | kk_fl_16_05_1 | 3.75 | 2756 | 0.104 s | 0.572 / 0.054 | IMU (T_ek = T_imu_velo) |
  | FAST-LIVO2 | 07 | kk_fl_16_07_1 | 0.50 | 1096 | 0.104 s | 0.570 / 0.053 | IMU (T_ek = T_imu_velo) |
  | FAST-LIVO2 | 09 | kk_fl_16_09_1 | 5.22 | 1586 | 0.104 s | 0.568 / 0.053 | IMU (T_ek = T_imu_velo) |

- Damga − 1317340800 (BAZ). Poz arası `k_ortak.PozTablosu` ile ara değer (konum doğrusal, dönme normalize doğrusal); kapsam
  dışında aynı sınıfın doğrusal uzatması (EKF için de aynı; EKF başta 0.06–0.08 s, sonda yok).

#### Voxel seyreltme (16x10_vox, FAST-LIVO2 16x10_oz)

- Görünürlük denetiminden sonra küp voxel; ızgara kökeni tetik zamanındaki velo çerçevesinin kökeni. Bulut en yeni tarama önde
  sıralı; her voxel'de dizideki ilk nokta kalır (en yeni taramadan nokta varsa o). Noktanın konumu, halkası, intensity'si
  değişmez; ortalama alınmaz; sıra korunur.
- Boyut 07'de, OXTS EKF pozlarıyla seçildi. Hedef: gerçek 64 kanal bag'inin kare başına ortanca nokta sayısı, 122 560
  (`kitti_kanal/bag/07/kayit.json`).

  | voxel (m) | 0.03 | 0.04 | 0.045 | 0.05 | 0.055 | 0.06 | 0.07 | 0.08 | 0.1 | 0.15 | 0.2 | 0.3 | 0.5 |
  |---|---|---|---|---|---|---|---|---|---|---|---|---|---|
  | ortanca nokta (her 5. kare, 221 kare) | 220 820 | 184 768 | 169 229 | 155 587 | 142 621 | 131 421 | 112 251 | 97 257 | 75 776 | 45 829 | 30 807 | 17 352 | 8 130 |

  | voxel (m), bütün kareler (1101) | 0.063 | 0.064 | 0.065 | 0.066 | 0.067 |
  |---|---|---|---|---|---|
  | ortanca nokta | 125 576 | 123 586 | 121 798 | 119 775 | 118 016 |

  Seçilen: 0.065 m (07 ortancası 121 798; voxel öncesi 294 967). Aynı boyut 05, 09 ve FAST-LIVO2 16x10_oz'da da kullanıldı.
- FAST-LIVO2 yapılandırması değişmedi (K3 ve Aşama 1 ile aynı `kyapilandir.py` çıktısı, `zero_time_given: true`).

#### Sanal nokta uzaklık sınırı (pg64_20)

- pg64 ile aynı; sanal noktanın uzaklığı s (tetik zamanındaki velo kökeninden) 20 m'den büyükse atıldı. Gerçek 16 kanal
  noktaları değişmedi.

#### Bag biçim denetimi (ROS1, her 300. kare)

- pg64m20: halka 3–63, time 0–0.104 s, bag zamanı − başlık = 0.104 s, sanal noktaların en büyük uzaklığı 20.0 m.
- z16x10vox, z16x10oz, z16x10ozvox: halka 0–15 (16 değer), time = 0, bag zamanı − başlık = 0.052 s (başlık = tetik, bag zamanı =
  tarama sonu; Aşama 1 z16x10 ile aynı).

### 10.2 Bellek kaydı ve sınırı

- `bellek_bekci.sh` seri boyunca 5 s'de bir o anki koşuyu, lvio_noetic'teki `fastlivo_mapping` / `lvi_sam_*` düğümlerinin RSS
  toplamını ve sistemin kullanılabilir belleğini `results/lvio/kitti_zengin/bellek_k1.log`'a yazdı.
- Sınır: RSS toplamı > 50 GiB (51 200 MiB). Aşılırsa koşu klasörüne `bellek_asimi.json` yazılır, düğümler SIGKILL ile durdurulur
  (`required="true"`: roslaunch çıkar), koşu saklanır, `zeval.py` onu "başarısız: bellek" olarak işaretler.

### 10.3 GPS sızıntısı kanıtı: Aşama 1 LVI-SAM 16+10 tarama tahmini ve OXTS EKF

`lvio/kitti/zsizinti.py`; çıktı `results/lvio/kitti_zengin/sizinti.json`, `sekil/sizinti_hata.png`.

- Bütün yörüngeler velo çerçevesinde, kamera tetik zamanlarında. Kestirim `keval.ara_deger` ile (LVI-SAM ~her 2. taramada poz),
  EKF `PozTablosu` ile (T_ek = T_imu_velo; birikimde kullanılanla aynı).
- Hata eğrisi: tek SE(3) Umeyama hizalaması (keval ile aynı), kare başına yatay hata.
- Benzerlik: ardışık kareler arası göreli hareket rel(i) = T_i⁻¹ T_{i+1}; iki yörünge için rel_A⁻¹ rel_B'nin öteleme normu ve
  dönme açısı, kare ortalaması / ortancası. Ek: kare başına göreli öteleme hata vektörlerinin (kendi − GT ile EKF − GT, üç bileşen
  birlikte) Pearson korelasyonu.
- Başvuru satırı: aynı algoritmanın K3 gerçek 16 kanal koşusu `kk_lv_16_<D>_1` (birikim yok).

![GT'ye göre yatay hata](../results/lvio/kitti_zengin/sekil/sizinti_hata.png)

| dizi | yörünge | yatay APE (m) | EKF'ye göre göreli hareket farkı: öteleme ort. / ortanca (mm), dönme ort. / ortanca (m°) | GT'ye göre göreli hareket farkı: öteleme ort. / ortanca (mm), dönme ort. / ortanca (m°) | göreli öteleme hatası korelasyonu (kendi − GT ile EKF − GT) |
|---|---|---|---|---|---|
| 05 | OXTS EKF | 4.47 | – | 14.5 / 13.8, 97 / 82 | – |
| 05 | LVI-SAM gerçek 16 (kk_lv_16_1) | 2.48 | 16.0 / 15.5, 83 / 68 | 10.4 / 9.0, 94 / 77 | 0.39 |
| 05 | LVI-SAM 16+10, koşu 1 | 1.72 | 15.1 / 14.7, 79 / 52 | 10.8 / 9.4, 91 / 76 | 0.48 |
| 05 | LVI-SAM 16+10, koşu 2 | 1.74 | 15.4 / 14.7, 79 / 53 | 10.9 / 9.5, 91 / 77 | 0.42 |
| 05 | LVI-SAM 16+10, koşu 3 | 1.69 | 15.2 / 14.7, 80 / 52 | 10.7 / 9.3, 91 / 77 | 0.46 |
| 07 | OXTS EKF | 4.46 | – | 14.2 / 13.6, 97 / 79 | – |
| 07 | LVI-SAM gerçek 16 (kk_lv_16_1) | 0.59 | 15.5 / 14.7, 89 / 73 | 11.5 / 10.3, 91 / 72 | 0.37 |
| 07 | LVI-SAM 16+10, koşu 1 | 0.50 | 13.9 / 13.5, 86 / 56 | 11.4 / 10.3, 91 / 76 | 0.48 |
| 07 | LVI-SAM 16+10, koşu 2 | 0.51 | 13.9 / 13.4, 86 / 55 | 11.4 / 10.3, 91 / 76 | 0.48 |
| 07 | LVI-SAM 16+10, koşu 3 | 0.46 | 13.9 / 13.6, 86 / 55 | 11.4 / 10.4, 92 / 76 | 0.48 |
| 09 | OXTS EKF | 8.53 | – | 18.9 / 17.8, 92 / 79 | – |
| 09 | LVI-SAM gerçek 16 (kk_lv_16_1) | 9.81 | 18.6 / 17.7, 77 / 67 | 15.6 / 13.8, 89 / 78 | 0.57 |
| 09 | LVI-SAM 16+10, koşu 1 | 1.98 | 19.3 / 18.4, 73 / 53 | 15.0 / 13.4, 85 / 74 | 0.53 |
| 09 | LVI-SAM 16+10, koşu 2 | 1.95 | 19.3 / 18.3, 73 / 53 | 14.9 / 13.5, 85 / 72 | 0.53 |
| 09 | LVI-SAM 16+10, koşu 3 | 1.86 | 19.4 / 18.4, 73 / 53 | 15.0 / 13.5, 85 / 73 | 0.53 |

### 10.4 Sonuçlar

Tablolar `zozet_k.py` çıktısı (`results/lvio/kitti_zengin/tablo_k1.md`, `ozet_k1.json`). Seri `zasama_k.sh k1 3`: 2026-12-18 21:07:35 – 23:21:21, 36 koşu; günlük `k1.log`.

#### Kontrol bag'leri (kayit_<varyant>.json)

| dizi | varyant | poz | voxel (m) | nokta medyanı [en az, en çok] | voxel öncesi medyan | görünürlükle atılan | sanal nokta: medyan, ortalama [en az, en çok] | 20 m'den uzak atılan sanal (medyan / toplam) |
|---|---|---|---|---|---|---|---|---|
| 05 | pg64m20 | EKF | – | 41332 | – | – | 9679, 9639 [5259, 13225] | 2696 / 7958115 |
| 05 | z16x10vox | EKF | 0.065 | 141534 [20812, 182902] | 296649 | 6.1 % | – | – |
| 05 | z16x10oz | kk_lv_16_05_1 | – | 295524 [32017, 318477] | 295524 | 6.4 % | – | – |
| 05 | z16x10ozvox | kk_fl_16_05_1 | 0.065 | 134737 [20767, 180703] | 295453 | 6.4 % | – | – |
| 07 | pg64m20 | EKF | – | 39956 | – | – | 9258, 9209 [5721, 12866] | 2542 / 2916884 |
| 07 | z16x10vox | EKF | 0.065 | 121798 [18875, 183402] | 294967 | 4.5 % | – | – |
| 07 | z16x10oz | kk_lv_16_07_1 | – | 294607 [31026, 317738] | 294607 | 4.7 % | – | – |
| 07 | z16x10ozvox | kk_fl_16_07_1 | 0.065 | 115771 [18820, 175657] | 294351 | 4.7 % | – | – |
| 09 | pg64m20 | EKF | – | 40865 | – | – | 9340, 9155 [5597, 12436] | 3109 / 5237314 |
| 09 | z16x10vox | EKF | 0.065 | 156217 [22902, 215533] | 300079 | 4.9 % | – | – |
| 09 | z16x10oz | kk_lv_16_09_1 | – | 299148 [32050, 316508] | 299148 | 5.3 % | – | – |
| 09 | z16x10ozvox | kk_fl_16_09_1 | 0.065 | 147211 [22811, 204611] | 298900 | 5.4 % | – | – |

#### Tek tablo: yatay APE ortalama [en az, en çok] (m) / t_err ortalaması (%), ıraksayan, başarısız (koşu sayısı), tarama başına CPU

| algoritma | girdi | 05 | 07 | 09 |
|---|---|---|---|---|
| LVI-SAM | gerçek 64 | 3.53 [1.02, 25.05] / 1.03, ıraksayan 1, başarısız 0 (10), CPU 223 ms | 0.55 [0.55, 0.56] / 0.76, ıraksayan 0, başarısız 0 (10), CPU 211 ms | 7.33 [7.29, 7.38] / 1.42, ıraksayan 0, başarısız 0 (10), CPU 246 ms |
| LVI-SAM | gerçek 32 | 34.90 [1.90, 77.32] / 7.32, ıraksayan 9, başarısız 0 (10), CPU 211 ms | 0.58 [0.57, 0.59] / 0.78, ıraksayan 0, başarısız 0 (10), CPU 194 ms | 8.21 [8.05, 8.35] / 1.46, ıraksayan 0, başarısız 0 (10), CPU 218 ms |
| LVI-SAM | gerçek 16 | 8.82 [2.38, 50.14] / 2.50, ıraksayan 1, başarısız 0 (10), CPU 185 ms | 0.59 [0.58, 0.61] / 0.76, ıraksayan 0, başarısız 0 (10), CPU 177 ms | 9.86 [9.81, 9.94] / 1.66, ıraksayan 0, başarısız 0 (10), CPU 193 ms |
| LVI-SAM | pg64 (Aşama 1) | 19.21 [1.83, 28.12] / 3.27, ıraksayan 2, başarısız 0 (3), CPU 215 ms | 0.51 [0.50, 0.51] / 0.64, ıraksayan 0, başarısız 0 (3), CPU 204 ms | 9.43 [9.14, 9.61] / 1.51, ıraksayan 0, başarısız 0 (3), CPU 237 ms |
| LVI-SAM | 16 + 10 tarama (Aşama 1) | 1.71 [1.69, 1.74] / 0.61, ıraksayan 0, başarısız 0 (3), CPU 184 ms | 0.49 [0.46, 0.51] / 0.38, ıraksayan 0, başarısız 0 (3), CPU 177 ms | 1.93 [1.86, 1.98] / 0.85, ıraksayan 0, başarısız 0 (3), CPU 193 ms |
| LVI-SAM | 16x10_oz: 16 + 10 tarama, K3 gerçek 16 pozları | 25.86 [21.53, 30.85] / 4.02, ıraksayan 3, başarısız 0 (3), CPU 187 ms | 0.46 [0.46, 0.46] / 0.39, ıraksayan 0, başarısız 0 (3), CPU 177 ms | 1.87 [1.86, 1.87] / 0.87, ıraksayan 0, başarısız 1 (3), CPU 194 ms |
| FAST-LIVO2 | gerçek 64 | 2.34 [1.98, 2.68] / 1.12, ıraksayan 0, başarısız 0 (10), CPU 247 ms | 0.29 [0.28, 0.30] / 0.81, ıraksayan 0, başarısız 0 (10), CPU 237 ms | 3.18 [3.01, 3.34] / 1.70, ıraksayan 0, başarısız 0 (10), CPU 245 ms |
| FAST-LIVO2 | gerçek 32 | 2.66 [2.40, 2.95] / 1.19, ıraksayan 0, başarısız 0 (10), CPU 168 ms | 0.38 [0.34, 0.41] / 0.81, ıraksayan 0, başarısız 0 (10), CPU 167 ms | 3.94 [3.78, 4.08] / 1.70, ıraksayan 0, başarısız 0 (10), CPU 162 ms |
| FAST-LIVO2 | gerçek 16 | 3.27 [2.61, 3.87] / 1.26, ıraksayan 0, başarısız 0 (10), CPU 128 ms | 0.48 [0.45, 0.51] / 0.77, ıraksayan 0, başarısız 0 (10), CPU 123 ms | 5.14 [4.97, 5.35] / 1.75, ıraksayan 0, başarısız 0 (10), CPU 116 ms |
| FAST-LIVO2 | pg64 (Aşama 1) | 5.30 [5.19, 5.42] / 1.48, ıraksayan 0, başarısız 0 (3), CPU 150 ms | 1.30 [1.27, 1.34] / 1.26, ıraksayan 0, başarısız 0 (3), CPU 156 ms | 4.38 [4.23, 4.45] / 2.13, ıraksayan 0, başarısız 0 (3), CPU 142 ms |
| FAST-LIVO2 | 16 + 10 tarama (Aşama 1) | 6.25 [5.43, 7.83] / 3.68, ıraksayan 0, başarısız 1 (3), CPU 445 ms | 4.81 [1.97, 8.91] / 3.82, ıraksayan 0, başarısız 0 (3), CPU 404 ms | 23.13 [8.22, 40.98] / 4.53, ıraksayan 2, başarısız 0 (3), CPU 470 ms |
| FAST-LIVO2 | pg64_20: pg64, sanal ≤ 20 m | 4.41 [4.27, 4.59] / 1.57, ıraksayan 0, başarısız 0 (3), CPU 146 ms | 0.73 [0.70, 0.77] / 1.08, ıraksayan 0, başarısız 0 (3), CPU 143 ms | 5.80 [5.77, 5.85] / 2.09, ıraksayan 0, başarısız 0 (3), CPU 134 ms |
| FAST-LIVO2 | 16x10_vox: 16 + 10 tarama, voxel 0.065 m | 5.34 [3.70, 6.71] / 3.07, ıraksayan 0, başarısız 3 (bellek 3) (3), CPU – | 195.69 [0.88, 583.83] / 57.18, ıraksayan 1, başarısız 0 (3), CPU 305 ms | 7.20 [5.55, 8.64] / 2.19, ıraksayan 0, başarısız 0 (3), CPU 386 ms |
| FAST-LIVO2 | 16x10_oz: 16 + 10 tarama, K3 gerçek 16 pozları, voxel 0.065 m | 814.49 [4.27, 2432.75] / 115.97, ıraksayan 1, başarısız 1 (bellek 1) (3), CPU 338 ms | 1.78 [0.81, 2.41] / 2.59, ıraksayan 0, başarısız 0 (3), CPU 298 ms | 8084.81 [6.53, 24231.10] / 1560.97, ıraksayan 1, başarısız 0 (3), CPU 303 ms |

#### 3B APE (m): ortalama [en az, en çok]

| algoritma | girdi | 05 | 07 | 09 |
|---|---|---|---|---|
| LVI-SAM | gerçek 64 | 4.24 [1.85, 25.07] | 0.58 [0.58, 0.59] | 7.81 [7.74, 7.88] |
| LVI-SAM | gerçek 32 | 35.83 [2.34, 79.65] | 0.62 [0.61, 0.64] | 8.47 [8.30, 8.61] |
| LVI-SAM | gerçek 16 | 10.04 [2.83, 58.69] | 0.76 [0.73, 0.80] | 9.99 [9.92, 10.08] |
| LVI-SAM | pg64 (Aşama 1) | 20.62 [4.97, 28.73] | 0.65 [0.63, 0.67] | 9.65 [9.37, 9.82] |
| LVI-SAM | 16 + 10 tarama (Aşama 1) | 2.21 [2.18, 2.23] | 0.54 [0.52, 0.56] | 3.07 [2.85, 3.20] |
| LVI-SAM | 16x10_oz: 16 + 10 tarama, K3 gerçek 16 pozları | 25.90 [21.55, 30.91] | 0.55 [0.54, 0.56] | 2.88 [2.81, 2.94] |
| FAST-LIVO2 | gerçek 64 | 2.92 [2.69, 3.15] | 0.53 [0.46, 0.56] | 3.88 [3.73, 4.02] |
| FAST-LIVO2 | gerçek 32 | 3.25 [3.05, 3.47] | 0.52 [0.49, 0.55] | 4.54 [4.40, 4.66] |
| FAST-LIVO2 | gerçek 16 | 3.92 [3.18, 4.61] | 0.58 [0.55, 0.61] | 5.63 [5.47, 5.79] |
| FAST-LIVO2 | pg64 (Aşama 1) | 5.77 [5.67, 5.88] | 1.62 [1.61, 1.64] | 5.19 [5.05, 5.33] |
| FAST-LIVO2 | 16 + 10 tarama (Aşama 1) | 18.51 [15.73, 23.08] | 7.60 [4.52, 11.97] | 29.74 [21.44, 45.09] |
| FAST-LIVO2 | pg64_20: pg64, sanal ≤ 20 m | 5.37 [5.00, 5.71] | 0.98 [0.92, 1.03] | 6.46 [6.41, 6.49] |
| FAST-LIVO2 | 16x10_vox: 16 + 10 tarama, voxel 0.065 m | 11.63 [7.01, 15.22] | 198.13 [3.81, 586.53] | 11.35 [6.67, 13.96] |
| FAST-LIVO2 | 16x10_oz: 16 + 10 tarama, K3 gerçek 16 pozları, voxel 0.065 m | 833.00 [9.45, 2472.14] | 4.08 [2.61, 6.72] | 8128.67 [8.64, 24356.99] |

#### r_err (°/m): ortalama [en az, en çok]

| algoritma | girdi | 05 | 07 | 09 |
|---|---|---|---|---|
| LVI-SAM | gerçek 64 | 0.0040 [0.0037, 0.0061] | 0.0035 [0.0034, 0.0035] | 0.0048 [0.0048, 0.0048] |
| LVI-SAM | gerçek 32 | 0.0092 [0.0039, 0.0206] | 0.0033 [0.0032, 0.0034] | 0.0047 [0.0047, 0.0048] |
| LVI-SAM | gerçek 16 | 0.0061 [0.0040, 0.0202] | 0.0031 [0.0030, 0.0032] | 0.0053 [0.0053, 0.0054] |
| LVI-SAM | pg64 (Aşama 1) | 0.0055 [0.0038, 0.0065] | 0.0050 [0.0050, 0.0051] | 0.0059 [0.0058, 0.0060] |
| LVI-SAM | 16 + 10 tarama (Aşama 1) | 0.0038 [0.0038, 0.0039] | 0.0028 [0.0028, 0.0028] | 0.0039 [0.0039, 0.0039] |
| LVI-SAM | 16x10_oz: 16 + 10 tarama, K3 gerçek 16 pozları | 0.0065 [0.0059, 0.0072] | 0.0029 [0.0028, 0.0029] | 0.0039 [0.0039, 0.0039] |
| FAST-LIVO2 | gerçek 64 | 0.0057 [0.0056, 0.0059] | 0.0059 [0.0058, 0.0060] | 0.0072 [0.0072, 0.0073] |
| FAST-LIVO2 | gerçek 32 | 0.0060 [0.0058, 0.0061] | 0.0062 [0.0061, 0.0063] | 0.0073 [0.0073, 0.0074] |
| FAST-LIVO2 | gerçek 16 | 0.0062 [0.0060, 0.0065] | 0.0063 [0.0060, 0.0065] | 0.0075 [0.0073, 0.0076] |
| FAST-LIVO2 | pg64 (Aşama 1) | 0.0076 [0.0075, 0.0077] | 0.0084 [0.0083, 0.0085] | 0.0086 [0.0086, 0.0087] |
| FAST-LIVO2 | 16 + 10 tarama (Aşama 1) | 0.0161 [0.0159, 0.0163] | 0.0263 [0.0239, 0.0306] | 0.0142 [0.0133, 0.0154] |
| FAST-LIVO2 | pg64_20: pg64, sanal ≤ 20 m | 0.0080 [0.0077, 0.0083] | 0.0078 [0.0077, 0.0078] | 0.0088 [0.0088, 0.0088] |
| FAST-LIVO2 | 16x10_vox: 16 + 10 tarama, voxel 0.065 m | 0.0148 [0.0131, 0.0174] | 0.0275 [0.0178, 0.0414] | 0.0123 [0.0093, 0.0140] |
| FAST-LIVO2 | 16x10_oz: 16 + 10 tarama, K3 gerçek 16 pozları, voxel 0.065 m | 0.0218 [0.0131, 0.0375] | 0.0207 [0.0197, 0.0222] | 0.0552 [0.0130, 0.1395] |

#### yol oranı: ortalama [en az, en çok]

| algoritma | girdi | 05 | 07 | 09 |
|---|---|---|---|---|
| LVI-SAM | gerçek 64 | 1.004 [1.001, 1.038] | 1.001 [1.001, 1.001] | 0.999 [0.999, 0.999] |
| LVI-SAM | gerçek 32 | 1.079 [1.001, 1.203] | 1.001 [1.001, 1.001] | 1.000 [1.000, 1.000] |
| LVI-SAM | gerçek 16 | 1.021 [1.001, 1.154] | 1.001 [1.001, 1.001] | 0.999 [0.999, 0.999] |
| LVI-SAM | pg64 (Aşama 1) | 1.029 [1.002, 1.043] | 1.002 [1.002, 1.003] | 1.001 [1.001, 1.001] |
| LVI-SAM | 16 + 10 tarama (Aşama 1) | 1.000 [1.000, 1.000] | 1.000 [1.000, 1.000] | 0.999 [0.999, 0.999] |
| LVI-SAM | 16x10_oz: 16 + 10 tarama, K3 gerçek 16 pozları | 1.038 [1.032, 1.044] | 1.000 [1.000, 1.000] | 0.999 [0.999, 0.999] |
| FAST-LIVO2 | gerçek 64 | 1.000 [1.000, 1.000] | 1.000 [1.000, 1.001] | 0.998 [0.998, 0.998] |
| FAST-LIVO2 | gerçek 32 | 1.000 [1.000, 1.001] | 1.001 [1.001, 1.001] | 0.999 [0.998, 0.999] |
| FAST-LIVO2 | gerçek 16 | 0.999 [0.999, 1.000] | 1.000 [1.000, 1.001] | 0.998 [0.997, 0.998] |
| FAST-LIVO2 | pg64 (Aşama 1) | 1.001 [1.001, 1.001] | 1.001 [1.001, 1.001] | 0.999 [0.998, 0.999] |
| FAST-LIVO2 | 16 + 10 tarama (Aşama 1) | 1.057 [1.053, 1.060] | 1.117 [1.091, 1.140] | 1.079 [1.003, 1.204] |
| FAST-LIVO2 | pg64_20: pg64, sanal ≤ 20 m | 1.000 [1.000, 1.001] | 1.001 [1.001, 1.001] | 0.998 [0.998, 0.998] |
| FAST-LIVO2 | 16x10_vox: 16 + 10 tarama, voxel 0.065 m | 1.054 [1.050, 1.058] | 2.081 [1.071, 4.098] | 1.008 [1.007, 1.011] |
| FAST-LIVO2 | 16x10_oz: 16 + 10 tarama, K3 gerçek 16 pozları, voxel 0.065 m | 2.899 [1.062, 6.571] | 1.116 [1.098, 1.134] | 16.776 [1.015, 48.247] |

#### Eşsiz kesin permütasyon testi, yatay APE (m): fark (kol − başvuru), p (n kol / n başvuru)

| algoritma | kol | başvuru | 05 | 07 | 09 |
|---|---|---|---|---|---|
| LVI-SAM | z16x10oz | gerçek 64 | +22.33, p 0.007 (3/10) | -0.09, p 0.003 (3/10) | -5.46, p 0.015 (2/10) |
| LVI-SAM | z16x10oz | gerçek 32 | -9.04, p 0.559 (3/10) | -0.12, p 0.003 (3/10) | -6.34, p 0.015 (2/10) |
| LVI-SAM | z16x10oz | gerçek 16 | +17.04, p 0.080 (3/10) | -0.13, p 0.003 (3/10) | -7.99, p 0.015 (2/10) |
| LVI-SAM | z16x10oz | 16 + 10 tarama (Aşama 1) | +24.14, p 0.100 (3/3) | -0.03, p 0.300 (3/3) | -0.06, p 0.400 (2/3) |
| FAST-LIVO2 | pg64m20 | gerçek 64 | +2.07, p 0.003 (3/10) | +0.43, p 0.003 (3/10) | +2.62, p 0.003 (3/10) |
| FAST-LIVO2 | pg64m20 | gerçek 32 | +1.75, p 0.003 (3/10) | +0.34, p 0.003 (3/10) | +1.86, p 0.003 (3/10) |
| FAST-LIVO2 | pg64m20 | gerçek 16 | +1.14, p 0.007 (3/10) | +0.25, p 0.003 (3/10) | +0.67, p 0.003 (3/10) |
| FAST-LIVO2 | pg64m20 | pg64 (Aşama 1) | -0.89, p 0.100 (3/3) | -0.57, p 0.100 (3/3) | +1.43, p 0.100 (3/3) |
| FAST-LIVO2 | z16x10vox | gerçek 64 | +3.01, p 0.003 (3/10) | +195.40, p 0.003 (3/10) | +4.02, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10vox | gerçek 32 | +2.68, p 0.003 (3/10) | +195.31, p 0.003 (3/10) | +3.26, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10vox | gerçek 16 | +2.07, p 0.010 (3/10) | +195.21, p 0.003 (3/10) | +2.06, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10vox | 16 + 10 tarama (Aşama 1) | -0.91, p 0.600 (3/3) | +190.88, p 0.900 (3/3) | -15.93, p 0.200 (3/3) |
| FAST-LIVO2 | z16x10ozvox | gerçek 64 | +812.15, p 0.003 (3/10) | +1.49, p 0.003 (3/10) | +8081.63, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10ozvox | gerçek 32 | +811.83, p 0.003 (3/10) | +1.40, p 0.003 (3/10) | +8080.87, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10ozvox | gerçek 16 | +811.22, p 0.003 (3/10) | +1.30, p 0.003 (3/10) | +8079.67, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10ozvox | 16 + 10 tarama (Aşama 1) | +808.23, p 0.800 (3/3) | -3.03, p 0.300 (3/3) | +8061.68, p 0.900 (3/3) |
| FAST-LIVO2 | z16x10ozvox | 16x10_vox: 16 + 10 tarama, voxel 0.065 m | +809.14, p 0.500 (3/3) | -193.91, p 0.500 (3/3) | +8077.61, p 0.300 (3/3) |

#### Eşsiz kesin permütasyon testi, t_err (%): fark (kol − başvuru), p (n kol / n başvuru)

| algoritma | kol | başvuru | 05 | 07 | 09 |
|---|---|---|---|---|---|
| LVI-SAM | z16x10oz | gerçek 64 | +2.99, p 0.010 (3/10) | -0.37, p 0.003 (3/10) | -0.55, p 0.015 (2/10) |
| LVI-SAM | z16x10oz | gerçek 32 | -3.29, p 0.325 (3/10) | -0.38, p 0.003 (3/10) | -0.59, p 0.015 (2/10) |
| LVI-SAM | z16x10oz | gerçek 16 | +1.52, p 0.535 (3/10) | -0.37, p 0.003 (3/10) | -0.80, p 0.015 (2/10) |
| LVI-SAM | z16x10oz | 16 + 10 tarama (Aşama 1) | +3.41, p 0.100 (3/3) | +0.01, p 0.100 (3/3) | +0.02, p 0.100 (2/3) |
| FAST-LIVO2 | pg64m20 | gerçek 64 | +0.45, p 0.003 (3/10) | +0.27, p 0.003 (3/10) | +0.39, p 0.003 (3/10) |
| FAST-LIVO2 | pg64m20 | gerçek 32 | +0.39, p 0.003 (3/10) | +0.27, p 0.003 (3/10) | +0.38, p 0.003 (3/10) |
| FAST-LIVO2 | pg64m20 | gerçek 16 | +0.31, p 0.003 (3/10) | +0.31, p 0.003 (3/10) | +0.34, p 0.003 (3/10) |
| FAST-LIVO2 | pg64m20 | pg64 (Aşama 1) | +0.09, p 0.100 (3/3) | -0.18, p 0.100 (3/3) | -0.05, p 0.100 (3/3) |
| FAST-LIVO2 | z16x10vox | gerçek 64 | +1.94, p 0.003 (3/10) | +56.36, p 0.003 (3/10) | +0.50, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10vox | gerçek 32 | +1.88, p 0.003 (3/10) | +56.36, p 0.003 (3/10) | +0.49, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10vox | gerçek 16 | +1.80, p 0.003 (3/10) | +56.40, p 0.003 (3/10) | +0.45, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10vox | 16 + 10 tarama (Aşama 1) | -0.61, p 0.200 (3/3) | +53.36, p 0.600 (3/3) | -2.34, p 0.100 (3/3) |
| FAST-LIVO2 | z16x10ozvox | gerçek 64 | +114.85, p 0.003 (3/10) | +1.78, p 0.003 (3/10) | +1559.27, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10ozvox | gerçek 32 | +114.78, p 0.003 (3/10) | +1.78, p 0.003 (3/10) | +1559.26, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10ozvox | gerçek 16 | +114.71, p 0.003 (3/10) | +1.82, p 0.003 (3/10) | +1559.22, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10ozvox | 16 + 10 tarama (Aşama 1) | +112.29, p 0.800 (3/3) | -1.23, p 0.300 (3/3) | +1556.44, p 1.000 (3/3) |
| FAST-LIVO2 | z16x10ozvox | 16x10_vox: 16 + 10 tarama, voxel 0.065 m | +112.90, p 0.500 (3/3) | -54.59, p 0.200 (3/3) | +1558.78, p 0.100 (3/3) |

#### Eşsiz kesin permütasyon testi, r_err (°/m): fark (kol − başvuru), p (n kol / n başvuru)

| algoritma | kol | başvuru | 05 | 07 | 09 |
|---|---|---|---|---|---|
| LVI-SAM | z16x10oz | gerçek 64 | +0.0025, p 0.007 (3/10) | -0.0006, p 0.003 (3/10) | -0.0009, p 0.015 (2/10) |
| LVI-SAM | z16x10oz | gerçek 32 | -0.0027, p 0.608 (3/10) | -0.0004, p 0.003 (3/10) | -0.0008, p 0.015 (2/10) |
| LVI-SAM | z16x10oz | gerçek 16 | +0.0005, p 0.920 (3/10) | -0.0002, p 0.003 (3/10) | -0.0014, p 0.015 (2/10) |
| LVI-SAM | z16x10oz | 16 + 10 tarama (Aşama 1) | +0.0027, p 0.100 (3/3) | +0.0001, p 0.100 (3/3) | +0.0000, p 0.100 (2/3) |
| FAST-LIVO2 | pg64m20 | gerçek 64 | +0.0024, p 0.003 (3/10) | +0.0019, p 0.003 (3/10) | +0.0016, p 0.003 (3/10) |
| FAST-LIVO2 | pg64m20 | gerçek 32 | +0.0021, p 0.003 (3/10) | +0.0015, p 0.003 (3/10) | +0.0015, p 0.003 (3/10) |
| FAST-LIVO2 | pg64m20 | gerçek 16 | +0.0018, p 0.003 (3/10) | +0.0015, p 0.003 (3/10) | +0.0013, p 0.003 (3/10) |
| FAST-LIVO2 | pg64m20 | pg64 (Aşama 1) | +0.0005, p 0.100 (3/3) | -0.0006, p 0.100 (3/3) | +0.0002, p 0.100 (3/3) |
| FAST-LIVO2 | z16x10vox | gerçek 64 | +0.0091, p 0.003 (3/10) | +0.0216, p 0.003 (3/10) | +0.0051, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10vox | gerçek 32 | +0.0088, p 0.003 (3/10) | +0.0213, p 0.003 (3/10) | +0.0050, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10vox | gerçek 16 | +0.0086, p 0.003 (3/10) | +0.0213, p 0.003 (3/10) | +0.0049, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10vox | 16 + 10 tarama (Aşama 1) | -0.0012, p 0.400 (3/3) | +0.0012, p 1.000 (3/3) | -0.0019, p 0.500 (3/3) |
| FAST-LIVO2 | z16x10ozvox | gerçek 64 | +0.0161, p 0.003 (3/10) | +0.0149, p 0.003 (3/10) | +0.0480, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10ozvox | gerçek 32 | +0.0158, p 0.003 (3/10) | +0.0145, p 0.003 (3/10) | +0.0479, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10ozvox | gerçek 16 | +0.0155, p 0.003 (3/10) | +0.0145, p 0.003 (3/10) | +0.0478, p 0.003 (3/10) |
| FAST-LIVO2 | z16x10ozvox | 16 + 10 tarama (Aşama 1) | +0.0057, p 1.000 (3/3) | -0.0056, p 0.100 (3/3) | +0.0410, p 1.000 (3/3) |
| FAST-LIVO2 | z16x10ozvox | 16x10_vox: 16 + 10 tarama, voxel 0.065 m | +0.0069, p 0.700 (3/3) | -0.0068, p 0.600 (3/3) | +0.0429, p 0.600 (3/3) |

#### Koşu başına (kontrol kolları)

| koşu | yatay APE (m) | 3B APE (m) | t_err (%) | r_err (°/m) | yol oranı | kapsam | CPU (ms/tarama) | oynatma sonrası bekleme (s) | en yüksek RSS (MiB) | başarısız | ıraksadı |
|---|---|---|---|---|---|---|---|---|---|---|---|
| kz_fl_pg64m20_05_1 | 4.59 | 5.71 | 1.60 | 0.0083 | 1.000 | 0.998 | 148 | 10 | 11618 | False | False |
| kz_fl_pg64m20_05_2 | 4.37 | 5.40 | 1.59 | 0.0077 | 1.000 | 0.998 | 148 | 10 | 11644 | False | False |
| kz_fl_pg64m20_05_3 | 4.27 | 5.00 | 1.53 | 0.0082 | 1.001 | 0.998 | 141 | 10 | 11526 | False | False |
| kz_fl_pg64m20_07_1 | 0.77 | 1.03 | 1.07 | 0.0077 | 1.001 | 0.995 | 144 | 10 | 4135 | False | False |
| kz_fl_pg64m20_07_2 | 0.70 | 0.98 | 1.10 | 0.0078 | 1.001 | 0.995 | 144 | 10 | 4130 | False | False |
| kz_fl_pg64m20_07_3 | 0.71 | 0.92 | 1.06 | 0.0077 | 1.001 | 0.995 | 142 | 10 | 4129 | False | False |
| kz_fl_pg64m20_09_1 | 5.77 | 6.41 | 2.08 | 0.0088 | 0.998 | 0.996 | 135 | 10 | 7768 | False | False |
| kz_fl_pg64m20_09_2 | 5.85 | 6.49 | 2.07 | 0.0088 | 0.998 | 0.996 | 131 | 10 | 7769 | False | False |
| kz_fl_pg64m20_09_3 | 5.78 | 6.48 | 2.11 | 0.0088 | 0.998 | 0.996 | 136 | 10 | 7763 | False | False |
| kz_fl_z16x10ozvox_05_1 | 2432.75 | 2472.14 | 341.75 | 0.0375 | 6.571 | 0.967 | 0 | 0 | 52359 | True: bellek | True |
| kz_fl_z16x10ozvox_05_2 | 6.45 | 17.42 | 3.70 | 0.0148 | 1.063 | 0.998 | 333 | 15 | 48148 | False | False |
| kz_fl_z16x10ozvox_05_3 | 4.27 | 9.45 | 2.45 | 0.0131 | 1.062 | 0.998 | 343 | 20 | 47195 | False | False |
| kz_fl_z16x10ozvox_07_1 | 2.41 | 6.72 | 3.34 | 0.0222 | 1.098 | 0.995 | 299 | 10 | 15471 | False | False |
| kz_fl_z16x10ozvox_07_2 | 0.81 | 2.61 | 1.88 | 0.0197 | 1.118 | 0.995 | 299 | 10 | 14711 | False | False |
| kz_fl_z16x10ozvox_07_3 | 2.12 | 2.91 | 2.55 | 0.0203 | 1.134 | 0.995 | 295 | 10 | 14545 | False | False |
| kz_fl_z16x10ozvox_09_1 | 6.53 | 8.64 | 2.76 | 0.0132 | 1.015 | 0.996 | 353 | 35 | 30725 | False | False |
| kz_fl_z16x10ozvox_09_2 | 16.80 | 20.39 | 2.96 | 0.0130 | 1.066 | 0.996 | 348 | 32 | 32275 | False | False |
| kz_fl_z16x10ozvox_09_3 | 24231.10 | 24356.99 | 4677.18 | 0.1395 | 48.247 | 0.996 | 208 | 26 | 46444 | False | True |
| kz_fl_z16x10vox_05_1 | 6.71 | 12.66 | 3.21 | 0.0140 | 1.054 | 0.980 | 0 | 36 | 51558 | True: bellek | False |
| kz_fl_z16x10vox_05_2 | 3.70 | 7.01 | 2.66 | 0.0131 | 1.058 | 0.967 | 0 | 21 | 51771 | True: bellek | False |
| kz_fl_z16x10vox_05_3 | 5.63 | 15.22 | 3.33 | 0.0174 | 1.050 | 0.938 | 0 | 18 | 51311 | True: bellek | False |
| kz_fl_z16x10vox_07_1 | 583.83 | 586.53 | 165.15 | 0.0414 | 4.098 | 0.995 | 281 | 10 | 19748 | False | True |
| kz_fl_z16x10vox_07_2 | 2.37 | 4.05 | 2.98 | 0.0234 | 1.071 | 0.995 | 317 | 10 | 16619 | False | False |
| kz_fl_z16x10vox_07_3 | 0.88 | 3.81 | 3.41 | 0.0178 | 1.075 | 0.995 | 317 | 10 | 16759 | False | False |
| kz_fl_z16x10vox_09_1 | 8.64 | 13.43 | 2.53 | 0.0140 | 1.008 | 0.996 | 392 | 54 | 35242 | False | False |
| kz_fl_z16x10vox_09_2 | 7.41 | 13.96 | 2.26 | 0.0137 | 1.007 | 0.996 | 382 | 50 | 34918 | False | False |
| kz_fl_z16x10vox_09_3 | 5.55 | 6.67 | 1.79 | 0.0093 | 1.011 | 0.996 | 383 | 47 | 34312 | False | False |
| kz_lv_z16x10oz_05_1 | 21.53 | 21.55 | 3.41 | 0.0059 | 1.032 | 0.999 | 188 | 10 | 690 | False | True |
| kz_lv_z16x10oz_05_2 | 30.85 | 30.91 | 4.75 | 0.0072 | 1.044 | 0.999 | 189 | 10 | 706 | False | True |
| kz_lv_z16x10oz_05_3 | 25.20 | 25.23 | 3.90 | 0.0065 | 1.038 | 0.999 | 186 | 10 | 669 | False | True |
| kz_lv_z16x10oz_07_1 | 0.46 | 0.54 | 0.39 | 0.0028 | 1.000 | 0.998 | 177 | 10 | 494 | False | False |
| kz_lv_z16x10oz_07_2 | 0.46 | 0.56 | 0.39 | 0.0029 | 1.000 | 0.998 | 178 | 10 | 502 | False | False |
| kz_lv_z16x10oz_07_3 | 0.46 | 0.55 | 0.40 | 0.0029 | 1.000 | 0.998 | 175 | 10 | 498 | False | False |
| kz_lv_z16x10oz_09_1 | – | – | – | – | – | 0.000 | 0 | 0 | 0 | True: başlamadı (roslaunch: run_id on parameter server does not match declared run_id) | False |
| kz_lv_z16x10oz_09_2 | 1.86 | 2.94 | 0.87 | 0.0039 | 0.999 | 0.999 | 193 | 10 | 612 | False | False |
| kz_lv_z16x10oz_09_3 | 1.87 | 2.81 | 0.87 | 0.0039 | 0.999 | 0.999 | 194 | 10 | 619 | False | False |

Bellek sınırı aşımları:

- 2026-12-18 21:18:23 kz_fl_z16x10vox_05_1 bellek sınırı aşıldı (51558 MiB), düğümler durduruldu
- 2026-12-18 21:23:19 kz_fl_z16x10ozvox_05_1 bellek sınırı aşıldı (52359 MiB), düğümler durduruldu
- 2026-12-18 22:02:41 kz_fl_z16x10vox_05_2 bellek sınırı aşıldı (51771 MiB), düğümler durduruldu
- 2026-12-18 22:47:19 kz_fl_z16x10vox_05_3 bellek sınırı aşıldı (51311 MiB), düğümler durduruldu

### 10.5 Sorunlar

- Bellek sınırı (50 GiB) dört koşuda aşıldı; düğümler durduruldu, koşular saklandı ve "başarısız: bellek" işaretlendi:
  `kz_fl_z16x10vox_05_1` (51 558 MiB), `kz_fl_z16x10ozvox_05_1` (52 359 MiB), `kz_fl_z16x10vox_05_2` (51 771 MiB),
  `kz_fl_z16x10vox_05_3` (51 311 MiB). Hepsinde durdurma oynatma bittikten sonra, kuyruktaki taramalar işlenirken oldu;
  roslaunch çıktı (`required="true"`), `ic_kos.sh` koşuyu kapattı ve seri sonraki koşuyla devam etti. Ölçüler durdurmaya
  kadar yazılan pozlardan (kapsam 0.938–0.980); ortalama kuralı gereği tabloya giriyorlar. Bu koşularda `cpu.txt` boş
  (düğüm, CPU süresi okunmadan önce ölmüştü); CPU sütununda yok.
- `kz_lv_z16x10oz_09_1` başlamadı: roslaunch açılışta "run_id on parameter server does not match declared run_id" hatasıyla
  çıktı (roscore'un run_id'si henüz yazılmadan roslaunch bağlandı; `ic_kos.sh` yalnız `rosparam list` yanıtını bekliyor).
  Oynatma sürdü, poz yok. Koşu saklandı; `basarisiz_neden.txt` ile "başarısız: başlamadı" işaretlendi (`zeval.py` bu dosyayı
  okuyor). Yeniden koşulmadı.
- `kz_fl_z16x10ozvox_05_1` hem ıraksadı (yatay APE 2432.75 m) hem bellek sınırını aştı.

## 11. LVI-SAM döngü kapama ve 05'te 16x10_oz ıraksaması

### 11.1 Döngü kapama

- Bütün LVI-SAM koşularının yapılandırmasında döngü kapama kapalı: `params_lidar.yaml` `loopClosureEnableFlag: false`,
  `params_camera.yaml` `loop_closure: 0`. Denetlenen: K3 `kk_lv_*` 150 koşu, `kz_lv_*` 27 koşu (177 / 177). Kaynak:
  `lvio/kos/yapilandir.py` (CitrusFarm temel yapılandırması, satır 110 ve 184); `kyapilandir.py` bunu devralıyor.
  `docs/lvio_deneyleri.md` §"Döngü kapama kapalı".
- Launch dosyasında görsel döngü düğümü (`visual_loop`) yok; LiDAR döngüsü `loopClosureThread`'de bayrak false iken
  çalışmıyor. LVI-SAM döngü olaylarını günlüğe yazmıyor; kayıtlı konular yalnız `/lvi_sam/lidar/mapping/odometry` ve
  `/lvi_sam/vins/odometry/odometry`.

| koşu grubu | koşu | döngü kapama | kapanan döngü |
|---|---|---|---|
| K3 gerçek 64, 05/07/09 | 30 | kapalı | 0 (yapılandırma) |
| K3 gerçek 16, 05/07/09 | 30 | kapalı | 0 (yapılandırma) |
| Aşama 1 pg64 | 9 | kapalı | 0 (yapılandırma) |
| Aşama 1 16 + 10 tarama (OXTS) | 9 | kapalı | 0 (yapılandırma) |
| Kontrol 16x10_oz (GPS'siz) | 9 | kapalı | 0 (yapılandırma) |

- "Döngü kapama kapalı" koşuları yeni koşu gerektirmiyor: istenen yapılandırma var olan koşularınkiyle aynı. Koşulmadı.
- GPS: hiçbir LVI-SAM bag'inde GPS konusu yok (`konular.txt`: `/imu_raw /camera/image_raw /camera/camera_info /points_raw`);
  `params_lidar.yaml`'da GPS ayarı yok.

### 11.2 05'te 16x10_oz ıraksaması

`lvio/kitti/zirak05.py`; çıktı `results/lvio/kitti_zengin/irak05.json`, `sekil/irak05.png`.

- Ayrışma zamanı: ilk 30 s'deki karelerle hizalanmış yatay hatanın Aşama 1 16+10 (OXTS) koşularının ortalamasından farkının
  ilk kez E m'yi aştığı kare.
- VINS / IMU olayları: `rosout.log` WARN/ERROR satırları; duvar saati → veri zamanı `cikti.bag` kayıt zamanı / başlık damgası
  ara değeriyle.
- K3 pozlarının hatası: birikimde kullanılan `kk_lv_16_05_1` pozlarının 9 karelik (birikim penceresi) göreli hareket hatası,
  GT'ye göre. Dizi boyunca ortanca 0.067 m / 0.180°; OXTS EKF'nin 0.119 m / 0.214°.

| koşu | yatay APE (m) | ayrışma > 1 m: zaman (s), kare | > 5 m: zaman (s) | o karede K3 pozunun yatay hatası (m) | o karede K3 9 karelik göreli hata (m / °) | VINS yeniden başlatma: zaman (s), ileti | IMU ön entegrasyon sıfırlama (s) |
|---|---|---|---|---|---|---|---|
| kz_lv_z16x10oz_05_1 | 21.53 | 33.46, 321 | 33.66 | 1.30 | 0.017 / 0.33 | 1: 36.81 "VINS big speed 30.07" | 36.06, 39.40 |
| kz_lv_z16x10oz_05_2 | 30.85 | 34.29, 329 | 34.50 | 1.31 | 0.066 / 0.27 | 2: 39.41 "VINS big speed 30.17", 41.50 "VINS big IMU acc bias 2.63" | 37.94, 41.07 |
| kz_lv_z16x10oz_05_3 | 25.20 | 32.10, 308 | 32.41 | 1.18 | 0.038 / 0.11 | 1: 36.40 "VINS big speed 30.00" | 34.40, 37.73 |

- LiDAR odometri adımı (ardışık iki poz arası, ~0.2 s): dizi ortancası 1.76–1.77 m; 32–40 s arasında en büyük adımlar
  5.5–7.0 m (koşu 1: 34.39 s 5.82 m; koşu 2: 36.48 s 7.00 m; koşu 3: 33.35 s 5.52 m).
- Başlangıç hizalamalı hata ayrışmadan sonra 69–97 m'ye çıkıp dizi sonuna kadar o düzeyde kalıyor (şekil).
- Kare 296–335'te bulut boyutu: 16x10_oz 286 327–305 745, OXTS'li 287 653–306 949; görünürlükle atılan 16x10_oz'da kare
  başına 774–1 869 fazla.
- K3 `kk_lv_16_05_1` pozları dizinin son 0.31 s'sini kapsamıyor; son karelerde doğrusal uzatma kullanıldı (şekilde son karedeki
  370 m / 100°'lik göreli hata). Ayrışma bölgesinde uzatma yok.

## 12. FAST-LIVO2 teşhis

Amaç: pg64 ve 16 + 10 tarama kollarının gerçek 16 kanaldan kötü olma nedeni. Yalnız FAST-LIVO2; önce 07, sonra 09. 07'de her
yeni kol 3 koşu, 09'da 1 koşu. Aşama 2 başlatılmadı.

### 12.1 Yöntem

- Yama: `lvio/patches/FAST-LIVO2_teshis.patch` (tamamı `lvio/patches/FAST-LIVO2.patch`). Bütün seçenekler varsayılan kapalı.
  - İşaretli nokta: seyreltme ve 0.1 m VoxelGrid'den sonra yoğunluğu −500'ün altında olan nokta. Bag'de sanal (ya da eski
    tarama) noktalarına −1000 (ya da I − 1000) yazılıyor. VoxelGrid yoğunluğu ortaladığından aynı voxel'e düşen işaretli ve
    işaretsiz noktalarda işaret yaklaşık.
  - `lvio/isaret_mod` 1: işaretli noktalar haritaya eklenmiyor; 2: işaretli noktalar durum güncellemesinde kullanılmıyor.
  - `lvio/isaretli_dept_err`: işaretli noktaların uzaklık std'si 4 kutuda (0–10 / 10–20 / 20–40 / 40+ m); işaretsiz
    noktalar `dept_err` 0.02.
  - `lvio/harita_istatistik_adim` 50: 50 LIO güncellemesinde bir harita istatistiği (kök voxel, uç düğüm, saklanan nokta,
    düzlem, doymuş uç düğüm, haritaya verilen toplam nokta, düzlem min özdeğer ve plane_var izi dağılımı).
  - Yamalı yapı, kipler kapalıyken gerçek 64 07'de 0.29 m (K3 0.28–0.30).
- Bag'ler (`zbag.py --varyant`): pg64 ile aynı bulut ve nokta sayısı.
  - pg64_kopya: sanal uzaklık = aynı yöndeki gerçek 64 uzaklığı.
  - pg64_sapma: gerçek uzaklık + o dizinin kutu ortalama sapması.
  - pg64_gurultu: gerçek uzaklık + o dizinin kutu içi merkezlenmiş PG hatalarının kare başına rastgele permütasyonu.
  - pg64_kenar: PG görüntüsünde 4 komşudan birine bağıl fark > %10 olan pikseller atıldı.
  - 16x10_gt: 16x10_vox birikimi GT pozlarıyla.
  - 16x10_eski: 16x10_vox, eski taramaların noktaları işaretli (B3 için).
  - A4/A5 için pg64 sanal noktaları işaretli bag (pg64isr).
- Kutu değerleri (derinlik doğrulaması, gerçek 64'e göre, 0–10 / 10–20 / 20–40 / 40+ m):

| dizi | sapma (m) | ortalama \|e\| (m) |
|---|---|---|
| 07 | +1.3974 / +0.3706 / −0.2149 / −1.4162 | 1.5622 / 1.0370 / 2.0478 / 5.3843 |
| 09 | +0.7484 / +0.4597 / +0.1348 / −0.4815 | 0.8688 / 0.9680 / 2.1926 / 5.5506 |

- Bag doğrulaması, 0–10 m kutusu: ortalama \|e\| / ortalama sapma (m).

| bag | 07 | 09 |
|---|---|---|
| pg64 | 1.56 / +1.40 | 0.87 / +0.75 |
| pg64_kopya | 0 / 0 | 0 / 0 |
| pg64_sapma | 1.40 / +1.40 | 0.75 / +0.75 |
| pg64_gurultu | 2.72 / +0.01 | 1.49 / +0.00 |
| pg64_kenar | 1.16 / +0.99 | 0.66 / +0.54 |

- pg64_kenar atılan nokta: 07 192 669 (dolu sanal noktaların %1.5'i), 09 260 412 (%1.3). Tüm kutular: 07 \|e\| 1.28 m, sapma
  +0.34 m; 09 \|e\| 1.22 m, sapma +0.27 m.
- 0–10 m'de PG hatası çarpık: 07 ortanca bağıl hata %0.85, ortalama sapma +1.40 m; 09 %0.76, +0.75 m. Ortalama çıkarılınca gürültü kolunun
  \|e\|'si PG'ninkinden büyük.
- Koşu: `tkos.sh`, seri `tseri.sh` (`teshis_07.txt`, `teshis_2.txt`), bellek bekçisi (50 GB) açık. Özet `tozet.py`.
- B2 tekrar sayısı (`zbag.py --tekrar_say`): her ham nokta kaç birikimli bulutta var; FAST-LIVO2 `point_filter_num` 3
  seyreltmesinin benzetimiyle de.

### 12.2 Sonuçlar

#### Tek tablo: yatay APE (m) [en az, en çok] / t_err (%), ıraksayan, başarısız (koşu sayısı), en yüksek RSS (MiB), CPU (ms/tarama)

| kol | 07 | 09 |
|---|---|---|
| gerçek 64 (K3) | 0.29 [0.28, 0.30] / 0.81, ıraks. 0, başarısız 0 (10), RSS –, CPU 237 | 3.18 [3.01, 3.34] / 1.70, ıraks. 0, başarısız 0 (10), RSS –, CPU 245 |
| gerçek 16 (K3) | 0.48 [0.45, 0.51] / 0.77, ıraks. 0, başarısız 0 (10), RSS –, CPU 123 | 5.14 [4.97, 5.35] / 1.75, ıraks. 0, başarısız 0 (10), RSS –, CPU 116 |
| pg64 (Aşama 1) | 1.30 [1.27, 1.34] / 1.26, ıraks. 0, başarısız 0 (3), RSS –, CPU 156 | 4.38 [4.23, 4.45] / 2.13, ıraks. 0, başarısız 0 (3), RSS –, CPU 142 |
| pg64_20 (kontrol) | 0.73 [0.70, 0.77] / 1.08, ıraks. 0, başarısız 0 (3), RSS 4135, CPU 143 | 5.80 [5.77, 5.85] / 2.09, ıraks. 0, başarısız 0 (3), RSS 7769, CPU 134 |
| 16x10_vox (kontrol) | 195.69 [0.88, 583.83] / 57.18, ıraks. 1, başarısız 0 (3), RSS 19748, CPU 305 | 7.20 [5.55, 8.64] / 2.19, ıraks. 0, başarısız 0 (3), RSS 35242, CPU 386 |
| gerçek 64, harita istatistiğiyle (B2) | 0.29 / 0.80, ıraks. 0, başarısız 0 (1), RSS 5660, CPU 237 | 3.30 / 1.70, ıraks. 0, başarısız 0 (1), RSS 12368, CPU 250 |
| gerçek 16, harita istatistiğiyle (B2) | 0.42 / 0.69, ıraks. 0, başarısız 0 (1), RSS 3219, CPU 122 | 5.16 / 1.76, ıraks. 0, başarısız 0 (1), RSS 7020, CPU 118 |
| 16x10_vox, harita istatistiğiyle (B2) | 2454.97 / 899.86, ıraks. 1, başarısız 0 (1), RSS 22082, CPU 244 | 16.55 / 2.90, ıraks. 0, başarısız 0 (1), RSS 35537, CPU 393 |
| A1 pg64_kopya | 0.56 [0.55, 0.57] / 0.83, ıraks. 0, başarısız 0 (3), RSS 3681, CPU 150 | 3.36 / 1.57, ıraks. 0, başarısız 0 (1), RSS 7335, CPU 142 |
| A2 pg64_sapma | 0.95 [0.87, 1.09] / 0.58, ıraks. 0, başarısız 0 (3), RSS 5759, CPU 154 | 7.60 / 1.90, ıraks. 0, başarısız 0 (1), RSS 10143, CPU 144 |
| A2 pg64_gurultu | 2.22 [2.21, 2.23] / 2.32, ıraks. 0, başarısız 0 (3), RSS 7232, CPU 161 | 6.15 / 4.23, ıraks. 0, başarısız 0 (1), RSS 13223, CPU 149 |
| A3 gerçek 16, görsel kapalı | 0.45 [0.45, 0.45] / 0.82, ıraks. 0, başarısız 0 (3), RSS 2241, CPU 102 | 4.33 / 1.66, ıraks. 0, başarısız 0 (1), RSS 5590, CPU 104 |
| A3 pg64, görsel kapalı | 1.36 [1.36, 1.36] / 1.28, ıraks. 0, başarısız 0 (3), RSS 4087, CPU 128 | 3.68 / 2.08, ıraks. 0, başarısız 0 (1), RSS 8133, CPU 129 |
| A4/A5 denetimi: pg64, sanal işaretli, yama kipi kapalı | 1.38 [1.32, 1.47] / 1.23, ıraks. 0, başarısız 0 (3), RSS 5199, CPU 157 | 4.69 / 2.13, ıraks. 0, başarısız 0 (1), RSS 9667, CPU 146 |
| A4a sanal yalnız güncellemede | 0.27 [0.22, 0.30] / 0.71, ıraks. 0, başarısız 0 (3), RSS 3368, CPU 148 | 2.68 / 1.62, ıraks. 0, başarısız 0 (1), RSS 7122, CPU 136 |
| A4b sanal yalnız haritada | 1.10 [1.08, 1.12] / 1.27, ıraks. 0, başarısız 0 (3), RSS 5252, CPU 145 | 6.69 / 2.17, ıraks. 0, başarısız 0 (1), RSS 9726, CPU 134 |
| A5 pg64_agirlik | 0.64 [0.56, 0.74] / 0.92, ıraks. 0, başarısız 0 (3), RSS 5189, CPU 158 | 3.77 / 2.04, ıraks. 0, başarısız 0 (1), RSS 9776, CPU 150 |
| A6 pg64_kenar | 1.34 [1.30, 1.38] / 1.26, ıraks. 0, başarısız 0 (3), RSS 5098, CPU 156 | 5.04 / 2.14, ıraks. 0, başarısız 0 (1), RSS 9567, CPU 146 |
| B1 16x10_gt | 1.56 [0.55, 2.18] / 2.90, ıraks. 0, başarısız 0 (3), RSS 15232, CPU 304 | 32041.72 / 6121.29, ıraks. 1, başarısız 0 (1), RSS 47648, CPU 208 |
| B3 denetimi: 16x10_vox, eski taramalar işaretli, yama kipi kapalı | 1.92 [0.82, 2.67] / 2.24, ıraks. 0, başarısız 0 (3), RSS 16848, CPU 319 | 29160.03 / 5562.83, ıraks. 1, başarısız 0 (1), RSS 49181, CPU 233 |
| B3 16x10_yeni | 196.45 [1.13, 442.54] / 64.11, ıraks. 2, başarısız 0 (3), RSS 6347, CPU 243 | 20216.19 / 3804.78, ıraks. 1, başarısız 0 (1), RSS 10942, CPU 239 |

#### FAST-LIVO2 haritası (harita.txt; son kayıt, 50 LIO güncellemesinde bir) (yalnız _1 koşuları; bütün koşular results/lvio/kitti_zengin/tablo_t.md)


| koşu | kayıt | kök voxel | uç düğüm | saklanan nokta | düzlem | doymuş uç düğüm | haritaya verilen toplam nokta | düzlem min özdeğer %10 / %50 / %90 | plane_var izi %10 / %50 / %90 |
|---|---|---|---|---|---|---|---|---|---|
| kt_fl_k64_07_1 | 21 | 326402 | 397749 | 2850918 | 170243 | 72471 | 27034513 | 4.14e-05 / 3.39e-04 / 1.64e-03 | 5.11e-05 / 1.19e-03 / 4.44e-02 |
| kt_fl_k16_07_1 | 21 | 239748 | 272797 | 2208918 | 116600 | 34774 | 7674816 | 2.81e-05 / 2.06e-04 / 1.39e-03 | 8.12e-05 / 9.09e-04 / 3.46e-02 |
| kt_fl_z16x10vox_07_1 | 21 | 3384550 | 3944355 | 19846222 | 891234 | 31124 | 37994884 | 1.40e-05 / 4.16e-04 / 1.76e-03 | 8.24e-04 / 1.06e-02 / 1.99e-01 |
| kt_fl_pg64kopya_07_1 | 21 | 250581 | 291223 | 2121919 | 127757 | 49333 | 11367532 | 3.23e-05 / 2.28e-04 / 1.46e-03 | 5.18e-05 / 9.26e-04 / 3.84e-02 |
| kt_fl_pg64sapma_07_1 | 21 | 292370 | 381247 | 3533459 | 143226 | 30133 | 11589847 | 4.92e-05 / 5.53e-04 / 1.75e-03 | 9.68e-05 / 2.41e-03 / 5.00e-02 |
| kt_fl_pg64gurultu_07_1 | 21 | 493545 | 806319 | 4872515 | 193986 | 23184 | 12759610 | 7.99e-05 / 7.00e-04 / 1.88e-03 | 2.95e-04 / 6.02e-03 / 6.46e-02 |
| kt_fl_k16lio_07_1 | 21 | 238788 | 271593 | 2204093 | 115885 | 34818 | 7672969 | 2.77e-05 / 2.02e-04 / 1.39e-03 | 8.08e-05 / 8.85e-04 / 3.43e-02 |
| kt_fl_pg64lio_07_1 | 21 | 363257 | 509932 | 3212130 | 151276 | 39614 | 12500193 | 5.09e-05 / 4.57e-04 / 1.70e-03 | 6.94e-05 / 2.39e-03 / 5.01e-02 |
| kt_fl_pg64isr_07_1 | 21 | 364149 | 512558 | 3254814 | 153137 | 39479 | 12489224 | 5.19e-05 / 4.61e-04 / 1.69e-03 | 7.11e-05 / 2.38e-03 / 4.90e-02 |
| kt_fl_pg64haritayok_07_1 | 21 | 235528 | 268857 | 2063283 | 115239 | 38977 | 8612329 | 2.81e-05 / 2.18e-04 / 1.42e-03 | 7.80e-05 / 8.94e-04 / 3.60e-02 |
| kt_fl_pg64guncyok_07_1 | 21 | 362542 | 513726 | 3273527 | 152816 | 38919 | 12488603 | 5.21e-05 / 4.74e-04 / 1.70e-03 | 7.57e-05 / 2.52e-03 / 4.95e-02 |
| kt_fl_pg64agirlik_07_1 | 21 | 359819 | 509868 | 3247435 | 152471 | 39271 | 12489151 | 5.67e-05 / 4.85e-04 / 1.70e-03 | 1.14e-03 / 2.90e-01 / 8.43e+01 |
| kt_fl_pg64kenar_07_1 | 21 | 346869 | 490197 | 3174082 | 151183 | 39564 | 12280436 | 5.12e-05 / 4.59e-04 / 1.69e-03 | 7.07e-05 / 2.40e-03 / 4.92e-02 |
| kt_fl_16x10gt_07_1 | 21 | 545230 | 828445 | 7367287 | 277263 | 61638 | 36494609 | 5.69e-05 / 6.38e-04 / 1.93e-03 | 1.36e-04 / 4.77e-03 / 7.33e-02 |
| kt_fl_16x10eski_07_1 | 21 | 585051 | 918175 | 7958121 | 276645 | 55775 | 37996996 | 9.76e-05 / 8.26e-04 / 2.02e-03 | 1.82e-04 / 6.01e-03 / 7.26e-02 |
| kt_fl_16x10yeni_07_1 | 21 | 672984 | 881890 | 3986823 | 142259 | 6123 | 6321015 | 7.03e-05 / 7.36e-04 / 1.98e-03 | 3.78e-04 / 5.24e-03 / 4.83e-02 |
| kt_fl_k64_09_1 | 31 | 820082 | 1025180 | 7766232 | 427944 | 156622 | 44647523 | 5.17e-05 / 3.68e-04 / 1.70e-03 | 5.55e-05 / 1.33e-03 / 4.06e-02 |
| kt_fl_k16_09_1 | 31 | 611040 | 725893 | 6279488 | 280523 | 45289 | 12254156 | 3.26e-05 / 2.39e-04 / 1.52e-03 | 9.50e-05 / 1.09e-03 / 3.50e-02 |
| kt_fl_z16x10vox_09_1 | 31 | 1363724 | 2124552 | 18859256 | 645639 | 104050 | 75053217 | 9.38e-05 / 8.31e-04 / 2.04e-03 | 2.40e-04 / 7.42e-03 / 8.04e-02 |
| kt_fl_pg64kopya_09_1 | 31 | 631097 | 759464 | 5527036 | 302073 | 92979 | 18021518 | 4.03e-05 / 2.65e-04 / 1.57e-03 | 5.69e-05 / 1.10e-03 / 3.67e-02 |
| kt_fl_pg64sapma_09_1 | 31 | 700267 | 937383 | 7750595 | 312243 | 54534 | 18258512 | 6.20e-05 / 7.01e-04 / 1.95e-03 | 1.05e-04 / 2.44e-03 / 4.58e-02 |
| kt_fl_pg64gurultu_09_1 | 31 | 1108838 | 1735347 | 10434775 | 403631 | 25714 | 19422060 | 7.78e-05 / 7.21e-04 / 1.95e-03 | 2.87e-04 / 6.68e-03 / 6.07e-02 |
| kt_fl_k16lio_09_1 | 31 | 606812 | 718463 | 6241445 | 278962 | 45571 | 12252132 | 3.20e-05 / 2.31e-04 / 1.52e-03 | 9.47e-05 / 1.06e-03 / 3.43e-02 |
| kt_fl_pg64lio_09_1 | 31 | 860167 | 1235382 | 7532649 | 355952 | 72520 | 19094647 | 5.72e-05 / 4.60e-04 / 1.73e-03 | 7.04e-05 / 2.70e-03 / 4.62e-02 |
| kt_fl_pg64isr_09_1 | 31 | 860519 | 1237058 | 7547032 | 355329 | 72195 | 19034699 | 6.05e-05 / 4.69e-04 / 1.73e-03 | 7.24e-05 / 2.70e-03 / 4.57e-02 |
| kt_fl_pg64haritayok_09_1 | 31 | 609140 | 722608 | 6077572 | 280765 | 53969 | 13088740 | 3.22e-05 / 2.38e-04 / 1.53e-03 | 9.13e-05 / 1.05e-03 / 3.47e-02 |
| kt_fl_pg64guncyok_09_1 | 31 | 860737 | 1239891 | 7600243 | 356915 | 70760 | 19037353 | 5.94e-05 / 4.76e-04 / 1.72e-03 | 7.54e-05 / 2.77e-03 / 4.64e-02 |
| kt_fl_pg64agirlik_09_1 | 31 | 864920 | 1253652 | 7674496 | 359199 | 69882 | 19035454 | 6.29e-05 / 4.83e-04 / 1.73e-03 | 1.33e-03 / 1.80e-01 / 7.24e+01 |
| kt_fl_pg64kenar_09_1 | 31 | 827386 | 1196892 | 7434681 | 352720 | 72086 | 18815349 | 6.07e-05 / 4.68e-04 / 1.73e-03 | 7.19e-05 / 2.69e-03 / 4.59e-02 |
| kt_fl_16x10gt_09_1 | 31 | 12347998 | 13426255 | 57050767 | 2729382 | 31404 | 72083552 | 9.60e-06 / 2.53e-04 / 1.58e-03 | 2.32e-03 / 4.42e+06 / 5.42e+08 |
| kt_fl_16x10eski_09_1 | 31 | 11869469 | 13144204 | 56797427 | 2625440 | 34467 | 75096234 | 2.12e-05 / 4.83e-04 / 1.78e-03 | 2.87e-03 / 5.97e+06 / 8.30e+08 |
| kt_fl_16x10yeni_09_1 | 31 | 4008852 | 4275818 | 9774129 | 201169 | 2504 | 10567956 | 2.08e-05 / 5.11e-04 / 1.89e-03 | 6.26e-04 / 2.69e-02 / 5.32e+08 |

![harita 07](../results/lvio/kitti_zengin/sekil/harita_07.png)
![harita 09](../results/lvio/kitti_zengin/sekil/harita_09.png)

#### B2 tekrar: bir ham noktanın yer aldığı birikimli bulut sayısı (tam pencereli taramalar)

| dizi | tarama | ortalama | %3 seyreltme sonrası ortalama | dağılım 0 / 1 / … / 9 / ≥10 (milyon nokta) |
|---|---|---|---|---|
| 07 | 1083 | 4.05 | 1.35 | 4.05 / 5.32 / 4.25 / 3.64 / 3.05 / 2.53 / 2.12 / 1.80 / 1.58 / 1.48 / 3.36 |
| 09 | 1573 | 5.14 | 1.71 | 2.73 / 4.81 / 5.45 / 5.46 / 5.02 / 4.43 / 3.86 / 3.42 / 3.14 / 3.16 / 7.88 |

### 12.3 Deney başına sonuç

- A1 pg64_kopya (gerçek 64'e yakınsa biçim sağlam, sorun PG hatası; kötüyse biçim/ayar): 07 0.56 m (gerçek 64 0.29, gerçek
  16 0.48, pg64 1.30) → gerçek 64'e yakın değil; 09 3.36 m (gerçek 64 3.01–3.34) → gerçek 64'e yakın.
- A2 (hangisi bozuyor): 07 sapma 0.95, gürültü 2.22 m (kopya 0.56) → ikisi de bozuyor, gürültü daha çok; 09 sapma 7.60,
  gürültü 6.15 m (kopya 3.36) → ikisi de bozuyor, sapma daha çok.
- A3 (fark görsel kapalıyken de varsa sorun LiDAR kısmında): 07 gerçek 16 0.45, pg64 1.36 m → fark var, LiDAR kısmında; 09
  t_err gerçek 16 %1.66, pg64 %2.08 → t_err farkı var, LiDAR kısmında (yatay APE'de pg64 3.68 < gerçek 16 4.33).
- A4a sanal noktalar yalnız güncellemede: 07 0.27 m, 09 2.68 m (denetim 1.38 / 4.69, gerçek 64 0.29 / 3.18).
- A4b sanal noktalar yalnız haritada: 07 1.10 m, 09 6.69 m (denetim 1.38 / 4.69).
- A5 pg64_agirlik: 07 0.64 m, 09 3.77 m (denetim 1.38 / 4.69).
- A6 pg64_kenar: 0–10 m sapma 07 +1.40 → +0.99 m, 09 +0.75 → +0.54 m; APE 07 1.34 m, 09 5.04 m (denetim 1.38 / 4.69).
- B1 16x10_gt (hâlâ kötüyse sorun tekrar eden noktalar; iyiyse poz hatası): 07 1.56 m [0.55, 2.18], t_err %2.90 (gerçek 16
  0.48 / %0.77); 09 ıraksadı (32 042 m) → hâlâ kötü, tekrar eden noktalar.
- B2: haritaya verilen nokta 07 gerçek 64 27.0 M, gerçek 16 7.7 M, 16x10_vox 38.0 M; 09 44.6 / 12.3 / 75.1 M. Uç düğüm 07
  0.40 / 0.27 / 3.94 M; 09 1.03 / 0.73 / 2.12 M. plane_var izi ortancası 07 1.19e-3 / 9.09e-4 / 1.06e-2; 09 1.33e-3 /
  1.09e-3 / 7.42e-3. En yüksek RSS 09 12.4 / 7.0 / 35.5 GB. Bir ham nokta ortalama 07'de 4.05, 09'da 5.14 bulutta (%3
  seyreltmeyle 1.35 / 1.71).
- B3 16x10_yeni: 07 3 koşunun 2'si ıraksadı (1.13, 145.69, 442.54 m), 09 ıraksadı (20 216 m); denetim 07 1.92 m [0.82,
  2.67], 09 ıraksadı (29 160 m).

### 12.4 Sorunlar

- 09'da her kol 1 koşu.
- 16x10 kollarında aynı yapılandırma çok farklı sonuç veriyor: 07'de 16x10_vox 0.88–2454.97 m (4 koşu), 16x10_gt 0.55–2.18
  m, 16x10_yeni 1.13–442.54 m.
- B3 denetimi (16x10_eski, yama kipi kapalı) 16x10_vox'tan yalnız yoğunluk alanıyla ayrılıyor; 09'da ıraksadı (29 160 m),
  16x10_vox 09'da 4 koşuda 5.55–16.55 m.
- 09'da 16x10_gt ve 16x10_eski ıraksadıktan sonra plane_var izi ortancası 4.4e6 / 6.0e6; RSS 47.6 / 49.2 GB (sınır 50 GB).
- pg64_gurultu'nun \|e\|'si PG'ninkinden büyük (0–10 m: 07 2.72 / 1.56 m, 09 1.49 / 0.87 m).
- pg64_agirlik'ta haritadaki plane_var izi ortancası da büyüdü (07 0.29, denetim 2.4e-3): işaretli gövde kovaryansı (`body_cov_list_`) haritaya
  eklenen noktalarda da kullanılıyor.
- Görsel kapalı kolların (k16lio, pg64lio) 3 koşusu birbirinin aynı.
- 09'da pg64'ün yatay APE'si gerçek 16'dan düşük (4.38 / 5.14 m), t_err yüksek (%2.13 / %1.75).
- K3 satırlarında RSS kaydı yok.
