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

(zozet.py çıktısı aşağıya eklenecek.)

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

(Aşama 1 tablosu aşağıya eklenecek.)

## 9. Sorunlar

- `zbag.py`'nin ilk tam çalıştırmasında 07, deneme çalıştırmasından kalan bag yüzünden yazılamadı (rosbags var olan dosyanın
  üstüne yazmıyor). Betiğe eski bag'i silme adımı eklendi; 07 yeniden üretildi.
