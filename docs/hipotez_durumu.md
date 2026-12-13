# Hipotez durumu

Dal `hipotez-testleri`. Durumlar: **destekleniyor** / **reddedildi** / **desteklenmedi** / **açık**. Her adımdan sonra
güncellenir; en yeni kayıt en altta. Asıl dosya `results/hipotez_durumu.md`; her güncellemede `docs/hipotez_durumu.md`'ye
kopyalanır ve depoya girer. Kollar: zed, pg (görsel odometri); lidar, eslesme_kontrol, eslesme, pg_derinlik (ICP).

| # | Hipotez (kısa) | Durum | Kanıt | Sıradaki |
|---|---|---|---|---|
| H1 | PG'nin kenar taşması öznitelik derinliğini büyütüyor, görsel yol uzuyor | açık | pg yol oranı 1.042, zed 1.015; 8/8 koşuda pg uzun (aralıklar örtüşmüyor). Uzama dönüşte ve düzde aynı (1.045 / 1.040). PG ayarına bağlı: tez 0.985, LU düzeltmesi 1.008, 1–8. düzeltmeler 1.041 | 1–8. düzeltmelerin bisection'ı (IMU düzeltmesi açık); T2, T1 |
| H2a | LU'nun tekerlek odometrisiyle biriktirmesi PG noktalarına yön hatası taşıyor | açık | — | E3 (LU_HISTORY=1) |
| H2b | Kamera karesi ile LiDAR taraması arasındaki zaman farkı | **desteklenmedi** (dönüş yönü testi) | Dolgunun dönüş başına eklediği yön hatası dönüş yönüyle işaret değiştirmiyor (sol +0.5°, sağ +0.6°), yön hızıyla ilişkisiz (r ≈ 0) | T4 ile doğrudan ölçüm |
| H2c | Derinlik süreksizliklerinde hayalet yüzeyler | açık | — | T1, T2 |
| H3 | Dolgunun yumuşak yüzeyleri sıra koridorunda ICP'yi kısaltıyor (düzde kısalma) | **reddedildi** | Kısalma dönüşte ve düzde aynı: eslesme 0.971 / 0.972 (eşik 3, 5, 8 °/s'de aynı) | — |
| H4 | ICP'nin baskın hatası dönüşlerde tarama içi dönme (deskew yok) | kısmen destekleniyor | lidar'ın yatay hatası neredeyse tamamen dönüş yönünden (yalnız onunla APE 8.3, düz 1.3). Bütün ICP kollarında U dönüşleri ortalama 3.1° eksik, işaret dönüş yönüyle değişiyor (sol −2.0°, sağ +4.3°). Sebebin tarama içi dönme olduğu sınanmadı | T5 (deskew); IMU adayı Microstrain GX5 |
| H5 | ZED IMU'sunun çerçevesi yanlış (görsel kollar) | **destekleniyor** | TF, IMU'nun +z'sini base_link'in +x'ine düşürüyor: duruyorken özgül kuvvet +z'den 90.2°; düzeltmeyle 1.2°. U dönüşlerinde jiroskobun baskın ekseni önceki zincirle 34/34 x, düzeltmeyle 34/34 z, işaret 34/34 GPS'le aynı. Görsel kolların çerçevesi GPS'e göre 70–108° eğik, APE'nin dikey parçası yatay kadar | Düzeltme açık 2 koşu: imu_govde_1, imu_govde_2 (sürüyor) |
| H6 | LiDAR–kamera dış kalibrasyonundaki sabit bir hata, PG dolgusunun dönüş yönünden bağımsız, saat yönünün tersine yön sapmasına yol açıyor | açık | Kullandığımız TF resmi kalibrasyonla aynı: bileşik velodyne → ZED sol farkı öteleme 0.01 cm, dönme 0.175° (optik eksen etrafında, araca göre roll; yaw 0.002°); LiDAR noktaları görüntüde medyan 0.05 px, köşede en çok 2.3 px kayıyor. İç parametreler (camera_info − Kalibr cam1): cx 1.3 px (0.14° yaw karşılığı), fx %0.5. Bizim TF'in resmi kalibrasyondan farkı küçük ve yaw türünde değil; resmi kalibrasyonun kendi hatası bu karşılaştırmayla sınanamaz. Dolgunun sapması dönüşlerde iki koşuda da + (+16.9 / +18.4°), düzde işareti tutarsız (−27.1 / +6.9°) | Veriyle dış kalibrasyon denetimi (LiDAR kenarlarının görüntü kenarlarına oturması); gerekirse kısa koşuda yaw ±0.5° |
| T7 | Koşudan koşuya oynama | açık | lidar kolu aynı kareleri işleyince bit bit aynı (7 koşu 9.092); 4 kare eksik koşu 12.35. zed, eslesme, eslesme_kontrol aynı karelerle de ayrılıyor | T7a: karede kullanılan girdilerin kaydı |

## Günlük

- 2026-12-13, T6 (bölüm bölüm değerlendirme, 29 tam koşu, `scripts/bolum_degerlendir.py`, commit 3cbbd93):
  APE² = yatay² + dikey². zed 6.33 = 4.58 ⊕ 4.28; pg 5.47 = 4.63 ⊕ 2.68 (8 koşu). pg'nin düşük APE'si dikeyden
  (8/8), yatayda fark yok (3/8). Yol oranları ve yön hataları yukarıda. H3 reddedildi.
- 2026-12-13, IMU çerçevesi (commit 0a2dff8, `ZED_IMU_GOVDE`, varsayılan kapalı; denetim `scripts/imu_kontrol.py`):
  H5 kayıt üzerinde doğrulandı (iki denetim yukarıda). Bütün parçalarda base_link ω_z ile GPS yön hızı
  korelasyonu önceki zincirle +0.004, düzeltmeyle +0.983 (eğim 1.025). Tekerlek odometrisi +0.987 (eğim 1.056).
- 2026-12-13, dönüş yönüne göre yön hatası (eslesme_tam_1 ve 2, 34 U dönüşü, 17 sol 17 sağ): lidar ve
  eslesme_kontrol sol −2.0°, sağ +4.3° (dönüşler ~3.1° eksik). eslesme sol −1.3°, sağ +4.9°. eslesme −
  eslesme_kontrol aynı dönüşte: sol +0.49 / +0.58°, sağ +0.61 / +0.57° (sağda 13/17 ve 14/17 pozitif, p 0.049 ve
  0.013), yön hızıyla r −0.02 / −0.01; toplam +18.8 / +19.6°. Dolgu dönüş yönünden bağımsız, saat yönünün tersine
  bir sapma ekliyor; zaman farkı imzası (işaret değişimi) görülmedi. H2b desteklenmedi.
- 2026-12-13, dolgunun sapması düzde ve dönüşte (aynı iki koşu, bütün bölümler): eslesme − eslesme_kontrol
  dönüşlerde +16.9 / +18.4° (+2.9 / +3.1°/100 m), düzde −27.1 / +6.9° (37 bölümün 17'si pozitif, iki koşuda zıt
  işaret). Sapma dönüşlere bağlı görünüyor, metre başına biriken bir etki değil (2 koşu; kesin değil).
- 2026-12-13, resmi kalibrasyon karşılaştırması (`scripts/kalibrasyon_karsilastir.py`; dosyalar
  `results/citrusfarm_kalibrasyon/`, veri setinin Calibration/results klasöründen): ZED2i sol, `01-multi-cam`'deki
  cam1. Bileşik velodyne → ZED sol farkı yukarıda (H6). Kaynağı: launch'taki `flir_blackfly -> zed2i_base_link`
  quaternion'unun z bileşeni 0.0031, Kalibr'in tersinden 0.0016. base_link → velodyne (`05`), velodyne → gps_rtk
  (`04`), velodyne → Blackfly (`03`) aynı. Fark küçük ve yaw türünde olmadığından resmi kalibrasyon seçeneği
  eklenmedi. Konuşmadaki "16 cm" kayıtlarımda bir hizalama kalıntısı olarak geçmiyor; geçen 16 cm, kameranın
  LiDAR'ın altındaki konumu (bileşikte 16.0 cm; tezin kalibrasyonsuz düşürmesinde yok sayılıyordu, 5. düzeltme).
- 2026-12-13, Microstrain GX5: veri setinin `base_*.bag` dosyalarında `/microstrain/imu/data` (200 Hz; üç parçada
  257 428 mesaj, Velodyne'le aynı 1286.9 s); dönüştürülmüş kayıtta yok. Blackfly'a göre Kalibr kalibrasyonu var
  (`02-imu-cam-result.yaml`, `timeshift_cam_imu` 5.7 ms). T5 (deskew) için aday IMU.
- 2026-12-13, değerlendirme çerçevesi (commit fff762d, `GPS_CERCEVESI`, varsayılan kapalı): kestirimler GPS
  alıcısının merkezine taşınınca (l = (−0.18, 0, 0.5317) m) 29 tam koşuda APE_temiz görsel kollarda ortalama
  −0.019 m, ICP kollarında −0.036 m değişiyor (en çok 0.09 m, göreli −%0.3); yol oranı en çok 0.0016. Hipotezlerin
  hiçbirinin kanıtını değiştirmiyor.
