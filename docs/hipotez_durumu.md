# Hipotez durumu

Dal `hipotez-testleri`. Durumlar: **destekleniyor** / **reddedildi** / **desteklenmedi** / **açık**. Her adımdan sonra
güncellenir; en yeni kayıt en altta. Asıl dosya `results/hipotez_durumu.md`; her güncellemede `docs/hipotez_durumu.md`'ye
kopyalanır ve depoya girer. Kollar: zed, pg (görsel odometri); lidar, eslesme_kontrol, eslesme, pg_derinlik (ICP).

Ölçüler (2026-12-13'ten beri): ana ölçü **yatay APE**: SE(3) Umeyama hizalama (ölçek yok), sonra yalnız yatay kalıntı;
evo `-a --project_to_plane xy` ile aynı. Dikey APE ayrı yazılır. Yol oranı iki türlü: **yatay** (hizalamadan sonra;
bisection'ın karar ölçüsü) ve **3B** (ham odometrinin parça uzunlukları; dönmeden bağımsız, tutum kaymasından
etkilenmez). Özet: `results/yatay_ozet.py` → `results/yatay_ozet.log`.

| # | Hipotez (kısa) | Durum | Kanıt | Sıradaki |
|---|---|---|---|---|
| H1 | PG'nin kenar taşması öznitelik derinliğini büyütüyor, görsel yol uzuyor | açık | Yatay yol oranı pg 1.042, zed 1.015 (3B 1.045 / 1.021); 1–8 açık 11/11 koşuda pg uzun, IMU düzeltmesiyle 2/2 (1.037 / 1.013). Aynı ayarlı koşular arasında oynama pg'de en çok 0.005, zed'de 0.012. Uzama dönüşte ve düzde aynı (iki ölçüyle de). PG ayarına bağlı: tez (1–8 kapalı) 0.985, LU düzeltmesi 1.008, 1–8 açık 1.041, üstüne ara doldurma 1.020 (τ 0.2) / 1.031 (sınırsız). ICP'de PG yolu uzatmıyor (3B: pg_derinlik 1.006, lidar 1.007) | 1–8'in bisection'ı, karar ölçüsü pg'nin yatay yol oranı (onay bekliyor); T2, T1 |
| H2a | LU'nun tekerlek odometrisiyle biriktirmesi PG noktalarına yön hatası taşıyor | açık | — | E3 (LU_HISTORY=1) |
| H2b | Kamera karesi ile LiDAR taraması arasındaki zaman farkı | **desteklenmedi** (dönüş yönü testi) | Dolgunun dönüş başına eklediği yön hatası dönüş yönüyle işaret değiştirmiyor (sol +0.5°, sağ +0.6°), yön hızıyla ilişkisiz (r ≈ 0) | T4 ile doğrudan ölçüm |
| H2c | Derinlik süreksizliklerinde hayalet yüzeyler | açık | — | T1, T2 |
| H3 | Dolgunun yumuşak yüzeyleri sıra koridorunda ICP'yi kısaltıyor (düzde kısalma) | açık (yeniden) | Yatay ölçüyle reddedilmişti: eslesme dönüşte 0.972, düzde 0.973. Yatay kısalmanın çoğu tutum kaymasından: 3B'de eslesme 0.995, kontrol 1.007. 3B'de kontrol koluna göre kısalma dönüşte −%0.9, düzde −%1.3 (eslesme_tam_1, _2; iki koşu neredeyse aynı). Kısalma iki türde de var, düzde biraz fazla | Gerekirse bölüm bölüm 3B oranla sınama |
| H4 | ICP'nin baskın hatası dönüşlerde tarama içi dönme (deskew yok) | kısmen destekleniyor | lidar'ın yatay hatası neredeyse tamamen dönüş yönünden (yalnız onunla APE 8.3, düz 1.3). Bütün ICP kollarında U dönüşleri ortalama 3.1° eksik, işaret dönüş yönüyle değişiyor (sol −2.0°, sağ +4.3°). Sebebin tarama içi dönme olduğu sınanmadı | T5 (deskew); IMU adayı Microstrain GX5 |
| H5 | ZED IMU'sunun çerçevesi yanlış (görsel kollar) | **destekleniyor** | TF, IMU'nun +z'sini base_link'in +x'ine düşürüyor: duruyorken özgül kuvvet +z'den 90.2°; düzeltmeyle 1.2°. U dönüşlerinde jiroskobun baskın ekseni önceki zincirle 34/34 x, düzeltmeyle 34/34 z, işaret 34/34 GPS'le aynı. Düzeltmeyle iki koşu: başlangıç düz, hizalama eğimi (ort.) zed 101° → 28°, pg 90° → 34°; yatay APE zed 4.32, pg 3.94 (tam_duz 5.31 / 4.21); dikey zed 6.30, pg 4.75 (tam_duz 4.68 / 4.41) | Kalan eğim ve dikey hata: H7 |
| H6 | LiDAR–kamera dış kalibrasyonundaki sabit bir hata, PG dolgusunun dönüş yönünden bağımsız, saat yönünün tersine yön sapmasına yol açıyor | açık | Kullandığımız TF resmi kalibrasyonla aynı: bileşik velodyne → ZED sol farkı öteleme 0.01 cm, dönme 0.175° (optik eksen etrafında, araca göre roll; yaw 0.002°); LiDAR noktaları görüntüde medyan 0.05 px, köşede en çok 2.3 px kayıyor. İç parametreler (camera_info − Kalibr cam1): cx 1.3 px (0.14° yaw karşılığı), fx %0.5. Bizim TF'in resmi kalibrasyondan farkı küçük ve yaw türünde değil; resmi kalibrasyonun kendi hatası bu karşılaştırmayla sınanamaz. Dolgunun sapması dönüşlerde iki koşuda da + (+16.9 / +18.4°), düzde işareti tutarsız (−27.1 / +6.9°) | Veriyle dış kalibrasyon denetimi (LiDAR kenarlarının görüntü kenarlarına oturması); gerekirse kısa koşuda yaw ±0.5° |
| H7 | Görsel odometride roll/pitch kısıtsız; dikey hata ve hizalama eğimi bundan, derinlikten değil | açık | Kurulu RTAB-Map 0.23.14'te F2F'te IMU yalnız başlangıç yönelimi ve dönme tahmini için kullanılıyor; roll/pitch kısıtı yok. IMU düzeltmesiyle başlangıç düz ama eğim 28–34°, dikey APE yataydan büyük. Derinliğin dikeye etkisi bu veriyle dışlanamıyor: 1–8 açık 11 koşuda pg dikeyde 9/11 daha iyi (ort. −1.24 m, işaret p = 0.065) | ODOM_3DOF ve ODOM_F2M_YERCEKIMI koşuları (commit cfa95a8; onay bekliyor) |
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
- 2026-12-13, IMU düzeltmesiyle iki koşu (imu_govde_1, _2; `ZED_IMU_GOVDE=true`, 1–8 açık, hız 1.0): RTAB-Map düz
  başlıyor (rpy −0.5°, 0.7°, −0.2°). Yatay APE zed 4.20 / 4.43, pg 4.12 / 3.77; dikey zed 6.57 / 6.04, pg 5.22 / 4.29;
  hizalama eğimi zed 28.0 / 27.4°, pg 34.6 / 33.8°. Yatay yol oranı zed 1.013 / 1.014, pg 1.037 / 1.037. Dönüşlerde
  yön kayması zed 6.3 / 6.4, pg 9.2 / 9.4 °/100 m (tam_duz 10.9 / 11.4). Poz sayısı öncekiyle aynı (zed 12 865 /
  12 865, pg 12 752 / 12 750); ikinci koşuda yük (1 dk) medyan 2.5, en çok 3.5. 2 koşu; 1 m'nin altındaki
  farklar yorumlanmadı.
- 2026-12-13, ana ölçü yatay APE (`results/yatay_ozet.py`, 31 koşu, 89 kol-koşu): `ape_yatay` evo
  `-a --project_to_plane xy` ile aynı (tam_duz_1: zed 6.442, pg 3.803). 1–8 açık, eski IMU zinciri, 11 koşu:
  pg − zed yatay ort. −0.26 m (medyan +0.13), pg 5/11 daha iyi (işaret p = 1.0); dikey −1.24 m, 9/11 (p = 0.065).
  IMU düzeltmesiyle 2 koşu: yatay −0.37 m (2/2), dikey −1.55 m (2/2). 1–8 kapalı (tam_taban, 3 koşu): yatay
  −0.91 m (3/3, p = 0.25). ICP (11 koşu): pg_derinlik − lidar yatay +3.94 m, 10/11 kötü (p = 0.012); lidar − pg
  (görsel) +4.27 m, 11/11 (p = 0.001). Yatay yol oranı hizalamanın eğiminden etkileniyor: ICP kollarında
  pg_derinlik yatay 0.967–0.991, 3B 1.005–1.006 (lidar 1.007); görsel kollarda 3B oran yataydan 0.004–0.016 büyük,
  pg − zed farkı iki ölçüde aynı (~0.025). H3'ün kanıtı 3B ölçüyle zayıfladı, yeniden açık (tabloda).
- 2026-12-13, RTAB-Map'te yerçekimi kısıtı ve 3 serbestlik (commit cfa95a8; kaynak `0.23.14-humble` etiketi,
  `Parameters.h` kurulu olanla bayt bayt aynı; kurulu kütüphane g2o ve GTSAM'a bağlı, libpointmatcher statik).
  F2F (`Odom/Strategy=1`, şimdiki): IMU yalnız ilk karede başlangıç yönelimi ve her karede dönme tahmini; yerçekimi
  kısıtı yok. F2M (`Odom/Strategy=0`) + yerel BA (`OdomF2M/BundleAdjustment=1`, g2o) + `Optimizer/GravitySigma`
  > 0 (varsayılan 0.3) + IMU: her karenin BA'sına IMU yöneliminden yerçekimi bağı (`EdgeSBACamGravity`, yalnız
  roll/pitch, bilgi 1/σ²). `Reg/Force3DoF=true`: başlangıç pozunun ve her adımın z, roll, pitch'i 0; görselde PnP
  sonucu ve tahmin x, y, yaw'a indirgenir; ICP 2B çözülür. İki seçenek eklendi (`ODOM_3DOF`, `ODOM_F2M_YERCEKIMI`,
  varsayılan kapalı; README bilinen sorun 15); parametre dosyalarının üst üste binmesi veri oynatmadan kuru
  başlatmayla denetlendi. Koşulmadı.
