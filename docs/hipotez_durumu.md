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
| H1 | PG'nin kenar taşması öznitelik derinliğini büyütüyor, görsel yol uzuyor | açık (kaynak: 3. düzeltme) | Yatay yol oranı pg 1.042, zed 1.015 (3B 1.045 / 1.021); 1–8 açık 11/11 koşuda pg uzun, IMU düzeltmesiyle 2/2 (1.037 / 1.013). Bisection (IMU düzeltmesi açık, 6 koşu): uzamayı 3. düzeltme (`PG_HOLE_FILL=lidar`, ZED boşlukları en yakın LiDAR pikselinden başlar) yapıyor. Tam ayarda gerekli (3 kapalı: 0.976, açık: 1.037); 4, 5, 7, 8 açıkken yeterli (0.972 → 1.045); tek başına kısmen (1.006 → 1.024; 3B 1.013 → 1.040). 3 kapalıyken 4, 5, 7, 8 yolu kısaltıyor (0.972), pg yatay APE 16.9 m. 1, 2, 6'nın etkisi oynama düzeyinde (≤ 0.005). zed bütün koşularda 1.012–1.013. Mekanizma (kodla tutarlı, doğrudan ölçülmedi): tezde boşluklar ~0 m'den başlıyor, süzgeç yakın değerleri yayıyor (kısalma); 3. düzeltmeyle en yakın LiDAR pikselinden başlıyor (uzama) | T1/T2: ZED boşluklarının yanındaki özniteliklerin derinliği |
| H2a | LU'nun tekerlek odometrisiyle biriktirmesi PG noktalarına yön hatası taşıyor | açık | — | E3 (LU_HISTORY=1) |
| H2b | Kamera karesi ile LiDAR taraması arasındaki zaman farkı | **desteklenmedi** (dönüş yönü testi) | Dolgunun dönüş başına eklediği yön hatası dönüş yönüyle işaret değiştirmiyor (sol +0.5°, sağ +0.6°), yön hızıyla ilişkisiz (r ≈ 0) | T4 ile doğrudan ölçüm |
| H2c | Derinlik süreksizliklerinde hayalet yüzeyler | açık | — | T1, T2 |
| H3 | Dolgunun yumuşak yüzeyleri sıra koridorunda ICP'yi kısaltıyor (düzde kısalma) | açık (yeniden) | Yatay ölçüyle reddedilmişti: eslesme dönüşte 0.972, düzde 0.973. Yatay kısalmanın çoğu tutum kaymasından: 3B'de eslesme 0.995, kontrol 1.007. 3B'de kontrol koluna göre kısalma dönüşte −%0.9, düzde −%1.3 (eslesme_tam_1, _2; iki koşu neredeyse aynı). Kısalma iki türde de var, düzde biraz fazla | Gerekirse bölüm bölüm 3B oranla sınama |
| H4 | ICP'nin baskın hatası dönüşlerde tarama içi dönme (deskew yok) | kısmen destekleniyor | lidar'ın yatay hatası neredeyse tamamen dönüş yönünden (yalnız onunla APE 8.3, düz 1.3). Bütün ICP kollarında U dönüşleri ortalama 3.1° eksik, işaret dönüş yönüyle değişiyor (sol −2.0°, sağ +4.3°). Sebebin tarama içi dönme olduğu sınanmadı | T5 (deskew); IMU adayı Microstrain GX5 |
| H5 | ZED IMU'sunun çerçevesi yanlış (görsel kollar) | **destekleniyor** | TF, IMU'nun +z'sini base_link'in +x'ine düşürüyor: duruyorken özgül kuvvet +z'den 90.2°; düzeltmeyle 1.2°. U dönüşlerinde jiroskobun baskın ekseni önceki zincirle 34/34 x, düzeltmeyle 34/34 z, işaret 34/34 GPS'le aynı. Düzeltmeyle iki koşu: başlangıç düz, hizalama eğimi (ort.) zed 101° → 28°, pg 90° → 34°; yatay APE zed 4.32, pg 3.94 (tam_duz 5.31 / 4.21); dikey zed 6.30, pg 4.75 (tam_duz 4.68 / 4.41) | Kalan eğim ve dikey hata: H7 |
| H6 | LiDAR–kamera dış kalibrasyonundaki sabit bir hata, PG dolgusunun dönüş yönünden bağımsız, saat yönünün tersine yön sapmasına yol açıyor | açık | Kullandığımız TF resmi kalibrasyonla aynı: bileşik velodyne → ZED sol farkı öteleme 0.01 cm, dönme 0.175° (optik eksen etrafında, araca göre roll; yaw 0.002°); LiDAR noktaları görüntüde medyan 0.05 px, köşede en çok 2.3 px kayıyor. İç parametreler (camera_info − Kalibr cam1): cx 1.3 px (0.14° yaw karşılığı), fx %0.5. Bizim TF'in resmi kalibrasyondan farkı küçük ve yaw türünde değil; resmi kalibrasyonun kendi hatası bu karşılaştırmayla sınanamaz. Dolgunun sapması dönüşlerde iki koşuda da + (+16.9 / +18.4°), düzde işareti tutarsız (−27.1 / +6.9°) | Veriyle dış kalibrasyon denetimi (LiDAR kenarlarının görüntü kenarlarına oturması); gerekirse kısa koşuda yaw ±0.5° |
| H7 | Görsel odometride roll/pitch kısıtsız; dikey hata ve hizalama eğimi bundan, derinlikten değil | açık | Kurulu RTAB-Map 0.23.14'te F2F'te IMU yalnız başlangıç yönelimi ve dönme tahmini için kullanılıyor; roll/pitch kısıtı yok. IMU düzeltmesiyle başlangıç düz ama eğim 28–34°, dikey APE yataydan büyük. Derinliğin dikeye etkisi bu veriyle dışlanamıyor: 1–8 açık 11 koşuda pg dikeyde 9/11 daha iyi (ort. −1.24 m, işaret p = 0.065) | Önce ODOM_3DOF (plan hazır, onay bekliyor), sonra ODOM_F2M_YERCEKIMI |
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
- 2026-12-14, 1–8. düzeltmelerin bisection'ı (`results/bisection_adim.sh`, `bisection_ozet.py`, `bisection_plan.md`;
  zed + pg, `ZED_IMU_GOVDE=true`, hız 1.0, her adımda bir koşu, 6 koşu). Karar ölçüsü pg'nin yatay yol oranı; f = A'dan
  (hepsi kapalı) B'ye (imu_govde_1/2, hepsi açık) farkın payı. A'da LU hareket telafisi açık (kodda sabit), yani
  tam_taban değil tam_telafi'nin PG ayarı. 2. adımda f < 0 çıktığı için plan, 3. koşudan önce yazılı olarak
  değiştirildi: {4,5,7,8} bağlamında {1,2,3,6} bölündü.

  | adım | açık | pg yol yatay (3B) | zed yol yatay | yatay APE zed / pg | dikey zed / pg | pg − zed yatay | f |
  |---|---|---|---|---|---|---|---|
  | 1 bis_A | — | 1.0064 (1.0127) | 1.0122 | 4.79 / 4.65 | 6.28 / 7.74 | −0.14 | 0.00 |
  | 2 bis_d4578 | 4,5,7,8 | 0.9721 (0.9757) | 1.0127 | 4.76 / 16.85 | 6.01 / 4.74 | +12.09 | −1.11 |
  | 3 bis_d345678 | 3–8 | 1.0427 (1.0473) | 1.0132 | 5.11 / 6.64 | 6.10 / 5.74 | +1.53 | 1.17 |
  | 4 bis_d34578 | 3,4,5,7,8 | 1.0446 (1.0477) | 1.0121 | 4.17 / 5.46 | 5.98 / 4.68 | +1.29 | 1.23 |
  | 5 bis_d1245678 | 3 dışında hepsi | 0.9757 (0.9796) | 1.0117 | 5.19 / 12.49 | 6.36 / 5.58 | +7.31 | −0.99 |
  | 6 bis_d3 | 3 | 1.0244 (1.0395) | 1.0127 | 5.03 / 10.48 | 6.56 / 7.90 | +5.46 | 0.58 |
  | B imu_govde_1 / 2 | hepsi | 1.0374 / 1.0373 | 1.0131 / 1.0135 | 4.20 / 4.12, 4.43 / 3.77 | 6.57 / 5.22, 6.04 / 4.29 | −0.09 / −0.66 | 1 |

  Poz sayıları bütün koşularda aynı (zed 12 864–12 865, pg 12 750–12 753; birer boş poz); yük (1 dk) en çok ~3, son
  koşunun bitişinde bir an 5.2. 6. adımda yatay ile 3B oran arasında fark 0.015 (öbürlerinde 0.004–0.006); pg'nin dikey
  hatası büyük (7.90), eğim A ile aynı (39.6° / 39.3°). pg − zed yatay: A'da −0.14 (tek koşu; tam_taban'ın −0.91'i
  LU telafisi yokken ve eski IMU zinciriyle). 3. düzeltme tek başına pg'yi kötüleştiriyor (+5.46), 4, 5, 7, 8
  açıkken iyileştiriyor (+12.09 → +1.29; tam ayarda +7.31 → −0.09 / −0.66). Tek koşular; 1 m'nin altındaki farklar
  yorumlanmadı.
