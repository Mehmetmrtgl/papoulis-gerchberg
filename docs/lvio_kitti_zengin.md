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
