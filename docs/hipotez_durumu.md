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
| H1 | ZED'in ölçmediği kenar piksellerindeki bilgisiz derinlik (boşluk başlangıcının belirlediği) öznitelik derinliğini ve yol uzunluğunu saptırıyor | derinlikte **destekleniyor**; odometride **belirsiz** (karar kuralı) | Bisection: uzamayı 3. düzeltme yapıyor (0.976 → 1.037). PG her yinelemede yalnız LiDAR piksellerini yerine koyuyor, ZED yalnız başlangıç; süzgeç boşluğun başlangıcını komşu ZED-geçerli piksellere sızdırıyor (240 kare: |PG − ZED| / ZED boşluğa 0–1 px %7.4, boşluğa yakın ve LiDAR'dan > 10 px uzak %7.8; ikisinden de uzak %0.5). pg kolunun ORB noktalarının %75'i boşluğa ≤ 3 px. H8 (saklanan LiDAR, düz bölümler) ORB noktalarında işaretli medyan sapma: ZED +%0.2, PG lidar başl. +%1.8 (LU = 1) / +%3.4 (LU = 10), PG tez başl. −%9.0 / −%4.3: işaret başlangıçla ve yol uzunluğunun değişimiyle aynı. Sızıntıyı kesen iki seçenek (varsayılan kapalı: maskeli süzgeç `PG_LPF_MASKELI`, ZED başlangıcı `PG_HOLE_FILL=zed`) noktalardaki sapmayı +%0.5 / +%0.7 (LU = 1), +%2.4 / +%2.5'e (LU = 10) indiriyor; LU = 10'da kalan sapma görünür LiDAR'ın yakınında (H2a) Odometri testi (2 koşu, `PG_LPF_MASKELI=true`): pg yatay yol 1.0311 / 1.0293 (başvuru 1.0373), düşüş 0.006 / 0.008: gürültünün üstünde, eşiğin (0.010) altında; zed'e göre fazlanın ~%25'i. Yatay APE pg 3.51 / 3.79 (başvuru 4.12 / 3.77), yorumlanmadı. | Son deney yapıldı; yeni koşu yok |
| H2a | LU'nun tekerlek odometrisiyle biriktirmesi PG noktalarına yön hatası taşıyor | **destekleniyor** (H8) | H8, LU = 10, düz bölümler: görünür LiDAR'a 0–3 px kaynaklarda (çoğu eski taramalardan) işaretli medyan sapma PG +%3.7, halkalar arası doğrusal +%4.3, ZED −%0.6; LU = 1'de bu yakınlıkta kaynak yok. Eski taramalar şimdiki taramanın gizli halkasından ~%4 uzak görünüyor Doğrusal ara değer LU = 1'de %3.6, LU = 10'da %5.7 (eski taramalar hatayı artırıyor). EKF aktarımı (çevrimdışı, 2026-12-14): görünür LiDAR'a ≤ 3 px sapma PG +%1.3 → +%0.4, doğrusal +%4.0 → −%0.7 (tekerlek → EKF, sınama); medyan |göreli| düzlerde %5.0 → %4.6 (LU = 1 %5.1). Ortalama |hata| LU = 1'e göre sınamada −0.024 m [−0.036, −0.013], geliştirmede +0.030 m [+0.015, +0.046]. Hatta 6 koşu (2026-12-15): yatay APE pg_ekf 4.03, pg_son 5.51, zed 4.60, pg 3.81; pg_teker (LU = 10 tekerlek, 3 koşu) 3.67. pg_teker − pg_son −2.06 m (3/3); pg_ekf − pg_teker +0.74 m (0/3): odometri kazancı LU = 10'dan, EKF eklemiyor | 04_13D'de yineleme |
| H2b | Kamera karesi ile LiDAR taraması arasındaki zaman farkı | **desteklenmedi** (dönüş yönü testi) | Dolgunun dönüş başına eklediği yön hatası dönüş yönüyle işaret değiştirmiyor (sol +0.5°, sağ +0.6°), yön hızıyla ilişkisiz (r ≈ 0) | T4 ile doğrudan ölçüm |
| H2c | Derinlik süreksizliklerinde hayalet yüzeyler | açık | — | T1, T2 |
| H3 | Dolgunun yumuşak yüzeyleri sıra koridorunda ICP'yi kısaltıyor (düzde kısalma) | açık (yeniden) | Yatay ölçüyle reddedilmişti: eslesme dönüşte 0.972, düzde 0.973. Yatay kısalmanın çoğu tutum kaymasından: 3B'de eslesme 0.995, kontrol 1.007. 3B'de kontrol koluna göre kısalma dönüşte −%0.9, düzde −%1.3 (eslesme_tam_1, _2; iki koşu neredeyse aynı). Kısalma iki türde de var, düzde biraz fazla | Gerekirse bölüm bölüm 3B oranla sınama |
| H4 | ICP'nin baskın hatası dönüşlerde tarama içi dönme (deskew yok) | kısmen destekleniyor | lidar'ın yatay hatası neredeyse tamamen dönüş yönünden (yalnız onunla APE 8.3, düz 1.3). Bütün ICP kollarında U dönüşleri ortalama 3.1° eksik, işaret dönüş yönüyle değişiyor (sol −2.0°, sağ +4.3°). Sebebin tarama içi dönme olduğu sınanmadı | T5 (deskew); IMU adayı Microstrain GX5 |
| H5 | ZED IMU'sunun çerçevesi yanlış (görsel kollar) | **destekleniyor** | TF, IMU'nun +z'sini base_link'in +x'ine düşürüyor: duruyorken özgül kuvvet +z'den 90.2°; düzeltmeyle 1.2°. U dönüşlerinde jiroskobun baskın ekseni önceki zincirle 34/34 x, düzeltmeyle 34/34 z, işaret 34/34 GPS'le aynı. Düzeltmeyle iki koşu: başlangıç düz, hizalama eğimi (ort.) zed 101° → 28°, pg 90° → 34°; yatay APE zed 4.32, pg 3.94 (tam_duz 5.31 / 4.21); dikey zed 6.30, pg 4.75 (tam_duz 4.68 / 4.41) | Kalan eğim ve dikey hata: H7 |
| H6 | LiDAR–kamera dış kalibrasyonundaki sabit bir hata, PG dolgusunun dönüş yönünden bağımsız, saat yönünün tersine yön sapmasına yol açıyor | açık | Kullandığımız TF resmi kalibrasyonla aynı: bileşik velodyne → ZED sol farkı öteleme 0.01 cm, dönme 0.175° (optik eksen etrafında, araca göre roll; yaw 0.002°); LiDAR noktaları görüntüde medyan 0.05 px, köşede en çok 2.3 px kayıyor. İç parametreler (camera_info − Kalibr cam1): cx 1.3 px (0.14° yaw karşılığı), fx %0.5. Bizim TF'in resmi kalibrasyondan farkı küçük ve yaw türünde değil; resmi kalibrasyonun kendi hatası bu karşılaştırmayla sınanamaz. Dolgunun sapması dönüşlerde iki koşuda da + (+16.9 / +18.4°), düzde işareti tutarsız (−27.1 / +6.9°) | Veriyle dış kalibrasyon denetimi (LiDAR kenarlarının görüntü kenarlarına oturması); gerekirse kısa koşuda yaw ±0.5° |
| H7 | Görsel odometride roll/pitch kısıtsız; dikey hata ve hizalama eğimi bundan, derinlikten değil | beklemede (kullanıcı kararı, 2026-12-14) | Kurulu RTAB-Map 0.23.14'te F2F'te IMU yalnız başlangıç yönelimi ve dönme tahmini için kullanılıyor; roll/pitch kısıtı yok. IMU düzeltmesiyle başlangıç düz ama eğim 28–34°, dikey APE yataydan büyük. Derinliğin dikeye etkisi bu veriyle dışlanamıyor: 1–8 açık 11 koşuda pg dikeyde 9/11 daha iyi (ort. −1.24 m, işaret p = 0.065) ODOM_3DOF (`Reg/Force3DoF`, bütün kollar; IMU düzeltmesi açık, hız 1.0; 2 koşu + 1 denetim): görsel kollar iki 3DoF koşusunda da ilk ~9 s'de izini kaybediyor (6DoF'ta da inlier'ın 40–60'a düştüğü yerde; `Odom/ResetCountdown=0` olduğu için yeniden başlamıyor), ölçülemedi. ICP kollarının yatay APE'si 3DoF / 6DoF: lidar 7.68, 7.71 / 8.25 m (kol deterministik; dof3_2 denetimle aynı 12 758 taramayı işledi, −0.54 m ayarın etkisi, tek dizide), pg_derinlik 13.56, 13.04 / 11.47 m (tek denetim koşusu). | ODOM_3DOF görsel kollar için burada durdu (iz sıfırlama eklenmeyecek), belgelenmiş seçenek olarak kalıyor. ODOM_F2M_YERCEKIMI beklemede: yatay APE dikey kaymayı zaten dışarıda bırakıyor ve derinlik kalitesiyle ilgili değil |
| H8 | PG derinliği ZED derinliğinden doğru (saklanan LiDAR halkalarıyla sınama) | **reddedildi** (saklanan LiDAR'a göre) | 1266 kare, 6.0 milyon kaynak; ana karşılaştırma düz bölümler (735 kare). Aynı piksellerde medyan |göreli hata|: LU = 1 ZED %5.2 [5.1, 5.3], PG varsayılan %5.0 [4.9, 5.2]; eşleştirilmiş ortalama |hata| PG − ZED +0.11 m [+0.09, +0.13], PG noktaların %49.6'sında daha iyi. LU = 10 (canlıdaki yoğunluk): PG %5.7 [5.5, 5.9], +0.31 m [+0.26, +0.36]; boşluğa yakında +0.61 m, ORB noktalarında +0.51 m. Halkalar arası doğrusal ara değer LU = 1'de en iyi (%3.6; kapsama %67), LU = 10'da kötüleşiyor (%5.7, büyük kuyruk; PG ortalamada 0.62 m daha iyi). Dönüşlerde ZED kötüleşmiyor (%4.7). Sınırlar: kaynak yalnız LiDAR'ın döndüğü yerde; LiDAR'dan türeyen yöntemler kaynakla zamanlamayı ve kalibrasyonu paylaşıyor; halka saklamak girdiyi seyrekleştiriyor PG'nin LiDAR etkisi yerel (|PG − ZED| LiDAR'a 0–1 px %5.2, 5–10 px %2.0; sızıntısız 10–20 px %0.5); görüntüde iki halka arası ~18 px (kenarda ~29 px), gizli halka görünür LiDAR'dan çoğunlukla > 10 px uzak. | Son deney yapıldı |
| H9 | PG'nin kamerayla doldurduğu derinlik, LiDAR'ın ölçmediği yerde tek başına LiDAR'dan doğru (saklanan halkalar) | **destekleniyor** (derinlik: çevrimdışı, geliştirme ve sınama yarısında; odometri: aynı görsel odometride yalnız LiDAR derinliği izi sürdüremiyor, 6/6 koşu) | Aşama 1 (önceden yazılmış plan: `results/faz1/plan.md`; seçim yalnız ilk yarıda). Son değişken LU = 1 sınırsız + maskeli süzgeç + `PG_ZED_AGIRLIK=0.25` + 5 yineleme. Düz bölümler, her 4. halka: sınamada PG medyan |göreli| %5.07 [4.91, 5.24], tek başına LiDAR (en yakın) %11.33 [10.77, 11.83]; aynı noktalarda ortalama |hata| −0.66 m [−0.72, −0.59], PG noktaların %65.5'inde iyi (geliştirmede −1.44 m [−1.79, −1.10], %65). Dönüşlerde −0.58 m, tek halka düzeninde −0.59 m. Kapsama PG %69 (ZED-geçerli), LiDAR %100. ORB noktaları (maskeli çıkarım): seyrek LiDAR 109, PG 1711. Bu noktalarda PG ZED'le neredeyse aynı (−3 mm); doğrusal ara değer başvuru olarak %3.6 | Aşama 2 (6 koşu): seyrek1 (LU = 1) 6.7 s / 0.1 m'de, seyrek10 (LU = 10) 46.2 s / 44.4 m'de çöküyor (6/6); pg_son ve zed bütün kayıtta izde. Derinliği geçerli nokta/kare 83 / 740 / 1714, inlier/kare 16 / 65 / 192. seyrek10 çökene kadarki 44 m'de doğrulukları aynı (pg_son − seyrek10 yatay APE +0.007 m) |
| H10 | Aşama 1'in iyileştirmeleri odometriye taşınır (pg_son, bugünkü varsayılan pg'den iyi) | **kısmen**: yol uzunluğunda destekleniyor, yatay APE'de reddedildi (ters) | 6 eşli koşu: |yol oranı − 1| 0.037 → 0.018 (6/6, işaret ve permütasyon p = 0.031; zed 0.013). Yatay APE pg_son − pg +1.81 m [+1.11, +2.33] (pg 6/6 iyi, p = 0.031); fark yön payından (+3.36 m). pg'nin parça başına yön hataları en büyük (mutlak 8.5 °/100 m; zed 6.2, pg_son 6.5) ama birbirini götürüyor (net 0.5; zed 0.9, pg_son 1.4): dönüşleri %0.8 eksik ölçüyor (dönüş oranı 0.992), zed ve pg_son dönüşlerde saat yönü tersine net +2.6 / +2.9 °/100 m biriktiriyor. Ayrıştırma (`scripts/yon_ayristir.py`, yeni koşu yok): dphi = s·Γ + b modelinde pg_son b +0.48, zed +0.42, pg +0.05 °/dönüş; sapma neredeyse yalnız sol U dönüşlerinde (sol +1.0 / +0.9 / −0.4°, sağ +0.04 / +0.05 / +0.6°). pg'nin hatası simetrik eksik ölçme (s −%0.28) ve sağ–sol sırayla dönülen bu rotada götürüşüyor. Yalnız b çıkarılınca yön payı pg_son 5.53 → 2.93, zed 4.88 → 2.68 m (pg 2.16 → 2.04). pg_son ile zed aynı (b farkı +0.06, dönüş başına r 0.82). ZED jiroskobu z sapması −0.03…−0.05 °/s (saat yönünde, ters işaret), IMU F2F'de yalnız dönme tahmini: jiroskop değil. Koşu içinde dönüşler arası saçılmaya göre b farkı pg_son − pg 1.7 SE, zed − pg 1.5 SE; dönüş yönü tarla ucuyla örtüşük | başka dizide (04_13D: dönüşler art arda aynı yönde, yön ile uç ayrışık; 07_14B); plan `results/genelleme/plan.md` |
| T7 | Koşudan koşuya oynama | açık | lidar kolu aynı kareleri işleyince bit bit aynı (yatay APE 8.247, 10 koşu; 2026-12-16 metrik denetimi: önce 3B değer, 7 koşu 9.092 yazılmıştı); 4 kare eksik koşu 12.19 (3B 12.35). zed, eslesme, eslesme_kontrol aynı karelerle de ayrılıyor | T7a: karede kullanılan girdilerin kaydı |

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
- 2026-12-14, H1 mekanizma ölçümü (çevrimdışı, koşu yok; `scripts/pg_harness/h1_mekanizma.py`, commit 5eb39b9): bag'den
  40 parça × 6 kare (240 kare); LU kopyası (10 tarama, canlı P = 20 930) ve PG düğümün kendi fonksiyonlarıyla; varsayılan
  ayar ve tez ayarı, ikisinde de yalnız `PG_HOLE_FILL` değişir. ORB RTAB-Map ayarlarıyla, maske yayınlanan derinlik.
  Varsayılan ayar: pg kolunun noktalarının (kare başına 1716) %17.1'i ZED-geçersiz pikselde (hepsi LiDAR pikseli,
  derinliği iki başlangıçta aynı), %41.8'i boşluğa ≤ 1 px, %63.6'sı ≤ 2 px (maskedeki piksellerin %25.8'i).
  ZED-geçerli ve boşluğa ≤ 2 px noktalarda medyan derinlik: lidar başlangıcı 1.56 m, tez başlangıcı 1.30 m, ZED 1.44 m;
  lidar/tez − 1 = +%17.6 (çeyrekler arası +4.4, +51.4), lidar/ZED − 1 = +%3.7, tez/ZED − 1 = −%14.6. Bütün noktalarda
  lidar/ZED +%2.5, tez/ZED −%7.6, lidar/tez +%5.9; 240 karenin %99'unda kare medyanı lidar > tez. Boşluk piksellerinde
  başlangıç farkının PG'den sonra kalan payı (medyan): LiDAR pikselinde 0, LiDAR'a ≤ 3 px 0.43, > 3 px 0.97. Yayında
  ZED-geçerli piksellerde lidar/tez − 1, boşluğa uzaklığa göre: 0–1 px +%18.1, 1–2 +%13.4, 2–3 +%8.7, 3–5 +%4.5,
  5–10 +%1.2, 10–20 +%0.1. Noktanın yanındaki boşlukta lidar başlangıcı noktanın ZED derinliğinden %10'dan çok uzak
  %41.1, %10'dan çok yakın %17.6 (tez başlangıcı medyan −%27). Tez ayarında (bant 250–400. satırlar) aynı yön: lidar/tez
  +%6.9, lidar/ZED +%3.6, tez/ZED −%2.5. Özet: `results/mekanizma/ozet.log`.
- 2026-12-14, ODOM_3DOF serisi (onaylı 3 koşu; ICP kolları dahil, IMU düzeltmesi açık, hız 1.0, PG varsayılan;
  `results/dof3_seri.sh`, `results/dof3_ozet.py`). Yatay APE (m), parantezde yatay yol oranı:

  | Koşu | 3DoF | zed | pg | lidar | pg_derinlik | poz lidar / pg_derinlik |
  |---|---|---|---|---|---|---|
  | dof3_1 | açık | iz kaybı | iz kaybı | 7.68 (1.0026) | 13.56 (1.0080) | 12 756 / 12 573 |
  | dof3_2 | açık | iz kaybı | iz kaybı | 7.71 (1.0027) | 13.04 (1.0080) | 12 758 / 12 579 |
  | dof3_kontrol | kapalı | 4.63 (1.0123) | 3.48 (1.0375) | 8.25 (1.0047) | 11.47 (0.9914) | 12 758 / 12 551 |

  Görsel kollar 3DoF'ta ilk ~85 karede 6DoF'takiyle neredeyse aynı kalitede (913'ten 40–60'a, robot hareket etmeye
  başlarken), sonra 0'a iniyor; `Odom/ResetCountdown=0` (tezdeki gibi) olduğu için yeniden başlamıyor, kalan bütün pozlar
  boş. Denetim koşusunda lidar eski koşularla bit bit aynı (3B 9.087 m, 12 758 poz). 3DoF'ta dikey APE 0.13–0.17 m (z
  sıfır, arazi düz). Denetim koşusunda pg − zed yatay −1.15 m (tek koşu).
- 2026-12-14, `PG_BOSLUK_GECERSIZ` (commit 6c10b87, varsayılan kapalı): PG'den sonra, ZED'in ölçmediği ve r px içinde girdi
  LiDAR pikseli olmayan yayın pikselleri silinir. Varsayılan ayarda etkisiz: `fuse_depth` ZED'in ölçmediği pikselleri zaten
  siliyor, 2. düzeltme yalnız LiDAR piksellerini bırakıyor (240 karede silinecek piksel 0; yeni kodla iki karede 0).
  `PG_FILL_BETWEEN=true` iken r = 3 ile yayının %5.4 ve %11.2'si (iki kare). Hatla koşulmadı. Başlangıcın öznitelik
  derinliğine ulaştığı pikseller boşluğa yakın ZED-geçerli pikseller; pg kolunun noktalarının %80'i boşluğa ≤ 3 px.
- 2026-12-14, LU'nun nokta sınırı (bilinen sorun 5) kamerada (`scripts/pg_harness/lu_kesme_bak.py`): atılan dilim
  taramanın sonu, dikişle birlikte dönüyor. Kameradaki LiDAR pikselleri sınırsız LU'ya göre t = 525 s'de %36 az (sağ üçte
  bir boş), t = 807 s'de %21 az, t = 273 s'de aynı (dilim arkada). Koşularda P hep 20 930 (bag'in ilk taraması).
- 2026-12-14, kare kaybı denetimi: H1 ölçümü dof3_1 sürerken (15–21. dakikalar) nice 19, tek çekirdekte, GPU'suz koştu.
  PG düğümü dof3_1'de ve denetim koşusunda aynı sayıda kare işledi (12 755), dakika dakika aynı; ölçüm dakikalarında kol
  başına fark ±2 (pg_derinlik zaten dakikada ±7 oynuyor; 19–20. dakikalardaki inişi eski koşularda da var). dof3_1'de pg 15,
  zed 3, lidar 2 eksik poz koşu boyunca dağılmış, çoğu ölçümden önce. İzleyicide iki hata bulundu ve düzeltildi (süreç
  deseni, koşu süresi denetimi); ölçüm sırasında otomatik duraklatma devrede değildi.
- 2026-12-14, H8 (saklanan LiDAR halkaları) için harness denetimi ve betikler (commit f189c65); plan onay bekliyor.
- 2026-12-14, PG'nin neyi yerine koyduğu (soru üzerine, kod ve 240 kare): her yinelemede yalnız LiDAR pikselleri yerine
  konuyor (`pg.py` pg()), ZED yalnız başlangıç; döngü süzgeçle bitiyor, `PG_FINAL_FORCE` yalnız LiDAR'ı bir kez daha koyuyor;
  `fuse_depth` bandın sonucunu ham ZED'in üstüne yazıyor. `zed_preproc` ZED-geçerli değerlere dokunmuyor ve varsayılan ayarda
  (lidar başlangıcı) başlangıçta kullanılmıyor. ZED-geçerli piksellerde |PG − ZED| / ZED medyan %3.8 (p90 %25.5); LiDAR'a
  0–1 px %5.2, boşluğa 0–1 px %7.3, ikisinden de > 10 px uzak %0.5. ORB noktalarında %6.1.
- 2026-12-14, sızıntı seçenekleri (commit 952e1b0, varsayılan kapalı; `scripts/pg_harness/h1_varyant.py`): (a) maskeli süzgeç
  `PG_LPF_MASKELI`, (b) en yakın geçerli ZED pikselinden başlangıç `PG_HOLE_FILL=zed` (`zed_preproc` başlangıcı tezinkiyle
  aynı, ~0 m: H8'de "tez başlangıcı"). 240 karede |PG − ZED| / ZED medyanı varsayılan / (a) / (b): boşluğa 0–1 px %7.4 /
  %2.6 / %2.5; boşluğa yakın ve LiDAR'a > 10 px %7.8 / %0.6 / %0.7; LiDAR'a 0–1 px %5.2 / %4.9 / %4.7; ORB noktalarında %6.1
  (+%2.7) / %2.4 (+%0.5) / %2.3 (+%0.5). İkisi de sızıntıyı kaldırıyor, LiDAR çevresindeki değişimi koruyor. Varsayılan yol
  değişmedi (GPU harness'i canlı kayıtla birebir aynı).
- 2026-12-14, H8 (onaylı; `scripts/pg_harness/h8_dogruluk.py`, `h8_ozet.py`, `h8_cizim.py`; sonuçlar `results/h8/son/`):
  her saniyenin ilk ZED karesi (1266 kare; düz 735, dönüş 514), ana düzen her 4. halka (j = 0..3), ikincil tek halka;
  girdi LU = 1 ve LU = 10, her biri canlı nokta sınırıyla ve sınırsız; kaynak kamera zamanına taşınmış, örtülüler çıkarılmış;
  GPU, 4 süreç, 11 dk; özet 10 kare bloklarla 1000 bootstrap. Düz bölümler, medyan |göreli hata| [%95]:

  | Ayrım | ZED | PG varsayılan LU 1 / 10 | (a) maskeli LU 1 / 10 | (b) ZED başl. LU 1 / 10 | doğrusal ara LU 1 / 10 |
  |---|---|---|---|---|---|
  | hepsi | 5.2 [5.1, 5.3] | 5.0 / 5.7 | 5.1 / 5.3 | 5.0 / 5.3 | 3.6 / 5.7 |
  | boşluğa yakın (ZED-geçerli, ≤ 3 px) | 5.3 | 5.0 / 6.4 | 5.2 / 5.4 | 4.9 / 5.3 | 4.1 / 6.5 |
  | boşluktan uzak | 5.1 | 5.0 / 5.4 | 5.1 / 5.2 | 5.0 / 5.2 | 3.0 / 4.4 |
  | pg ORB ≤ 2 px | 4.7 | 4.5 / 6.1 | 4.6 / 5.2 | 4.5 / 5.1 | 4.3 / 7.4 |
  | ZED-geçersiz (PG iç değeri) | – | 7.3 / 9.7 | 9.9 / 8.3 | 10.0 / 11.4 | 4.8 / 8.4 |

  ORB noktalarında işaretli sapma: ZED +%0.2; PG lidar başl. +%1.8 / +%3.4; tez başl. −%9.0 / −%4.3; (a) +%0.5 / +%2.4;
  (b) +%0.7 / +%2.5. Görünür LiDAR'a uzaklık: LU = 1'de kaynakların %98'i > 10 px (gizli halka komşu halkalardan ~18 px);
  LU = 10'da %31'i ≤ 3 px ve orada ZED %5.7 (−0.6), PG %5.7 (+3.7). Eşleştirilmiş (düz, LU = 10): PG − ZED +0.31 m;
  (a) − varsayılan −0.18 m (boşluğa yakında −0.45 m); (a) − (b) −0.001 m [−0.004, +0.001]; ZED-geçersiz iç değerlerde (a)
  varsayılandan +0.28 m, (b) +0.95 m kötü (ortalama; medyanda (a) iyi). Kenarda karışık piksel payı: ZED %56, PG %63, en yakın
  LiDAR %4, doğrusal %84 (LU = 1). Uzaklık: 20 m'den ötede ZED ve PG medyan −%39 (ZED'in üst sınırı). LU nokta sınırının
  atılan diliminde PG (LU = 1) %6.1, sınırsız %5.3, ZED %5.3. Kaynağı kamera zamanına taşımamak medyanları değiştirmiyor.
- 2026-12-14, `LU_MAX_NOKTA` (commit b702c57, varsayılan kapalı; bilinen sorun 5): LU'da tarama başına tampon boyu
  parametreyle; 32000 ile hiçbir nokta atılmaz (yalnız LU'yla sınama: atılan %0.00). Hatla koşulmadı; H8'de sınırsız girdi.
- 2026-12-14, kullanıcı kararları: ODOM_3DOF görsel kollar için durdu (iz sıfırlama yok), seçenek belgelenmiş kalıyor; lidar
  sonucu (−0.54 m, deterministik, tek bag) yukarıda. ODOM_F2M_YERCEKIMI beklemede. `PG_BOSLUK_GECERSIZ` için koşu yok.
- 2026-12-14, son deney: sızıntı seçeneğiyle odometri testi (onaylı 2 koşu, `PG_LPF_MASKELI=true`, zed ve pg, IMU düzeltmesi
  açık, hız 1.0; `results/maskeli_kos.sh`, `results/maskeli_ozet.py`). pg yatay yol 1.0311 / 1.0293 (3B 1.0358 / 1.0347),
  başvuru imu_govde_1/2 1.0374 / 1.0373; zed 1.0111 / 1.0129. Düşüş 0.0063 / 0.0080: karar kuralına göre belirsiz.
  Yatay APE zed / pg 4.73 / 3.51 ve 4.09 / 3.79 (başvuru 4.20 / 4.12, 4.43 / 3.77); pg − zed farkı yorumlanmadı (p = 0.667).
  Poz sayıları normal. Son durumlar: H1 derinlikte destekleniyor, odometride belirsiz; H2a destekleniyor; H8 reddedildi.
  Tez için özet: `docs/son_ozet.md`. Bundan sonra sormadan koşu yok.
- 2026-12-14, hedef açıklaması (kullanıcı): yöntem seyrek LiDAR'ın boşluklarını kamera derinliğiyle dolduruyor; ana iddia PG ile
  tek başına LiDAR. ZED en sonda başvuru. LiDAR'dan ara değer PG'ye girdi olarak kullanılmaz. ICP kollarında yeni iş yok:
  PG dolgusu ICP'yi kötüleştiriyor (pg_derinlik − lidar +3.94 m, 1/11, işaret p = 0.012; eslesme − kontrol +4.80 m, 2/2) —
  sınırlılık olarak kalıyor.
- 2026-12-14, Aşama 1 (çevrimdışı; `scripts/pg_harness/faz1.py`, `faz1_ozet.py`, `faz1_secim.py`, commit c0ed051; yeni
  seçenekler `PG_ZED_AGIRLIK` f28a3da, `PG_REHBER` 74084ba, varsayılan kapalı). Seçim kuralı: bir adım ancak geliştirmede (düz,
  her 4. halka) önceki en iyiye göre eşleştirilmiş ortalama |hata| farkı < 0 ve %95 aralığı 0'ı içermiyorsa eklenir. Başlangıç
  `PG_LPF_MASKELI=true`. Adımlar: (1) LU = 1 sınırsız ↔ LU = 10 canlı −0.169 m [−0.203, −0.133], eklendi; (2) α = 0.25 −0.009 m
  [−0.011, −0.006], eklendi (0.25–1.0 hepsi benzer); (3) rehberli süzgeç (r 2/4/8, eps 1e-2/1e-3) +0.001…+0.015 m, eklenmedi;
  (4) 5 yineleme −0.0005 m [−0.0006, −0.0003], eklendi (kesim 0.08–0.32 farksız); süre 18 → 11 ms. Sınama (ikinci yarı, bir
  kez): son değişken − tek başına LiDAR −0.655 m [−0.716, −0.591] (PG iyi %65.5); − bugünkü hat (LU = 10, V0) −0.199 m
  [−0.229, −0.171]; − ZED −0.003 m. Görünür LiDAR'a uzaklıkla: 10–20 px'te LiDAR %18.3, PG %6.6, ZED %6.8; > 20 px'te %4.6 /
  %3.7 / %3.7 (geliştirme). ZED-geçerli piksellerde PG'nin değeri ZED'e çok yakın: kazanç kameranın ölçtüğü yerden geliyor.
- 2026-12-14, Aşama 2 hazırlığı (varsayılan kapalı, ayrı commit'ler): `lu.launch.py` düğüm adı ve çıkış konusu argümanı
  (ec31b90); `GORSEL_DENEY` (pg_son, seyrek1, seyrek10) ve `ODOM_BILGI` (odom_info_lite kaydı) (f50b52b); değerlendirmede
  yeni kollar (dc28ca3); `scripts/faz2_ozet.py` (ee57bde). `pg.py` değişmedi: seyrek görüntü PG düğümünün `publish_aux` ile
  yayınladığı girdi görüntüsü. Duman testinde ek PG düğümlerinin parametreleri ana düğümden yalnız istenen ayarlarda ve
  konu adlarında ayrılıyor (`ros2 param dump`). Plan koşulardan önce yazıldı (`results/faz2/plan.md`).
- 2026-12-14, makale metni için denetim (`scripts/pg_harness/lidar_pikseli.py`, ca6a8f0; 318 kare): girdi LiDAR
  piksellerinde yayınlanan PG LiDAR'a %99.97 (LU = 1) / %99.92 (LU = 10) tam eşit, kalanların hepsi |ZED − LiDAR| > 50 m
  (PG_DIFF_MAX). ZED-geçerli LiDAR piksellerinde medyan |ZED − LiDAR|/LiDAR %6.3 (LU = 1) / %8.2 (LU = 10; düz %7.9, ZED'e
  bölünce %7.8); önceki ölçüm (240 kare, |PG − ZED|/ZED) %7.84. Kullanıcının %7.7'si tek bir tanımla tam çıkmıyor.
- 2026-12-14, Aşama 2 (onaylı; 6 koşu faz2_1 … faz2_6, aynı koşuda 5 kol; IMU düzeltmesi açık, hız 1.0, ICP kapalı,
  Odom/ResetCountdown=0 hepsinde). Kuru başlatma (5 kol, 300 s) ve 6 koşunun her tam dakikasında kare düşmesi yok (ölçüt:
  zed ≥ 599, pg ve ana PG düğümü ≥ taban − 3, yeni kollar ve PG düğümleri ≥ aynı koşunun pg'si / ana düğümü − 3); `pg` kolu (e)
  bu yüzden kaldı. Sonuçlar (6 koşu ortalaması [en az, en çok]):
  seyrek1 her koşuda 6.7 s'de (robot 0.12 m gitmişken) çöküyor; derinliği geçerli nokta/kare 83, inlier/kare 15.6. seyrek10
  her koşuda 46.2 s / 44.4 m'de çöküyor; 740 nokta, 65 inlier. pg_son, zed, pg hiç iz kaybetmiyor (1714 / 1713 / 1719 nokta;
  192 / 194 / 178 inlier). Tam koşu yatay APE: pg_son 5.35 [4.90, 5.91], zed 4.58 [4.04, 5.00], pg 3.54 [3.20, 3.80] m; yatay
  yol oranı 1.018 / 1.013 / 1.037; yön payı 5.53 / 4.88 / 2.16 m. Eşli (6/6 aynı yön, işaret ve permütasyon p = 0.031):
  pg_son − pg APE +1.81 m, |oran − 1| −0.019, yön payı +3.36 m; pg_son − zed APE +0.77 m [+0.02, +1.55], |oran − 1| +0.006
  (yön payı +0.65 m, 5/6, p = 0.22 / 0.062); pg − zed APE −1.04 m. seyrek10 çökene kadar (44 m): yatay APE seyrek10 0.279,
  pg_son 0.287, zed 0.264, pg 0.756 m; fark pg_son − seyrek10 +0.007 m. Kayıtların ilk 46 s'si koşudan koşuya neredeyse aynı
  (çöküş zamanları birebir aynı): bu bölümde 6 koşu bağımsız tekrar sayılmamalı. Sınırlılık: RTAB-Map'in Vis/DepthAsMask'i
  (varsayılan) öznitelikleri yalnız derinliği geçerli piksellerde arıyor; seyrek LiDAR'la özniteliği her yerde arayıp derinliği
  yalnız LiDAR pikselinde kullanan bir görsel odometri denenmedi.
- 2026-12-14, yön ayrıştırması (yeni koşu yok; `scripts/yon_ayristir.py`, 6ce6f5e; çıktı `results/faz2/yon_ayristir.txt`).
  Kollar pg_son, zed, pg; Aşama 2'nin 6 koşusu.
  - Rota: 34 U dönüşü kesin sırayla sağ–sol (17/17). Sol U dönüşlerinin hepsi sıra ekseninin bir ucunda (−22…−14 m),
    sağların hepsi öbür ucunda (+10…+18 m).
  - Dönüş başına dphi (sol / sağ): pg_son +1.02 / +0.04°, zed +0.90 / +0.05°, pg −0.43 / +0.59°.
  - Model dphi = s·Γ + b:
    - s +%0.26 / +%0.22 / −%0.28;
    - b +0.48 / +0.42 / +0.05 °/dönüş;
    - koşu içinde b'nin SE'si 0.24 / 0.22 / 0.33.
  - Toplamlar (sol U, sağ U, düz, hepsi): pg_son +17.4, +0.7, +4.6, +21.8°; zed +15.2, +0.8, −1.9, +13.3°; pg −7.2, +10.0,
    +6.1, +7.9°.
  - Karşı-olgusal yön payı (m), hepsi → b çıkarılınca: pg_son 5.53 → 2.93, zed 4.88 → 2.68, pg 2.16 → 2.04. Yalnız b ile:
    2.87 / 2.54 / 0.43. Yalnız düzlerle: 3.07 / 2.94 / 2.40.
  - Eşli (6 koşu):
    - pg_son − pg: b +0.43, Φ_son +13.9°, yön payı +3.36 m (6/6; p 0.031).
    - zed − pg: b +0.38 (6/6). Düz net −0.87 °/100 m (pg'de düzlerde saat yönü tersi fazla; 0/6).
    - pg_son − zed: b +0.06 (4/6, p 0.69 / 0.22).
  - Aynı dönüşlerde kol farkı (koşu içinde): pg_son − pg Δb +0.43 (SE 0.25), zed − pg +0.38 (SE 0.24), pg_son − zed +0.06
    (SE 0.14).
  - Aynı dönüşün dphi'si:
    - kollar arasında r: pg_son–zed 0.82, pg_son–pg 0.50, zed–pg 0.53;
    - koşular arasında r: 0.93 / 0.96 / 0.93.
  - Ardışık bölüm kalanları ters ilişkili (r −0.26 / −0.24 / −0.31).
  - Kare başına inlier, sol − sağ U: −6.1 / −7.2 / −1.6.
  - Jiroskop z sapması (base_link):
    - dururken −0.038 °/s (2 aralık, 12 s; −0.003 ve −0.077);
    - düzlerde GPS'e göre −0.029 ± 0.028 °/s (36 bölüm);
    - bütün kayıtta −0.053 °/s;
    - SDK yöneliminin dururken yaw kayması −0.034 °/s.
    - Tümlevlense U dönüşü başına −0.43° (ters işaret) verirdi. Dönüş kalanı dönüş süresiyle ilişkisiz (r −0.03…+0.09).
    - RTAB-Map 0.23.14'te F2F, IMU yönelimini yalnız dönme tahmini için kullanıyor (Odometry.cpp); pg aynı IMU'yu alıyor.
  - Yorum: pg'nin APE üstünlüğü bu dizide tekrarlanabilir ve kaynağı belli (pg_son ve zed'deki dönüş başına sapmanın pg'de
    olmaması, pg'nin simetrik hatasının sırayla dönüşlerde götürüşmesi). Genelliği gösterilmedi.
- 2026-12-14, adalet denetimi planı (`results/adalet/plan.md`; onay bekliyor, koşu yok).
  - `Vis/DepthAsMask` (bool, varsayılan true) kurulu RTAB-Map 0.23.14'te var. Davranış kaynaktan doğrulandı:
    - maske hem başvuru hem yeni karede öznitelik çıkarımında;
    - maske kapalıyken nokta derinliği yuvarlanmış pikselden, komşu tahmini yok;
    - PnP yalnız sonlu 3B'li başvuru noktalarını eşler; `matches` bunların sayısı.
  - Çevrimdışı (Aşama 1 kareleri; maskeli sayılar Aşama 2'de ölçülenle tutuyor): maske kapalıyken derinliği geçerli nokta
    LU = 1'de 111 → 18, LU = 10'da 792 → 127 / kare.
  - Öneri: kuru başlatma + 2 koşu (~50 dk), kollar seyrek1_maskesiz, seyrek10_maskesiz, pg_son, zed, pg.
- 2026-12-14, genelleme planı (`results/genelleme/plan.md`; onay bekliyor, indirme yok).
  - Öteki Jackal dizileri 02–07; hepsinde aynı 8 konu (bag dizinlerinden doğrulandı).
  - Süre 302–1708 s. İndirilecek (base + odom + zed) 47–266 GB.
  - Dönüş yönü ile tarla ucu yalnız 01 ve 02'de örtüşük.
  - Öneri: 04_13D (dönüşler art arda aynı yönde, net −359°; 120 GB, 769 s) ve 07_14B (başka blok, sıralar kuzey–güney;
    158 GB, 1014 s).
- 2026-12-14, LU aktarımı: tekerlek odometrisi yerine EKF (çevrimdışı, odometri koşusu yok).
  - Plan önceden yazıldı: `results/lu_ekf/plan.md`. Betikler `scripts/lu_ekf/` (1763a00); düzenek seçenekleri `faz1.py`
    (70f5e86, varsayılan kapalı, varsayılan çıktı bit bit aynı).
  - Tekerlek: ileri yol GPS'e göre %12.5 uzun (VO %1.9); roll/pitch yok.
  - Düzlerde 1 s'de jiroskoptan pitch medyan 0.83° / p90 2.50° (7.6 / 22.9 px), roll 0.59° / 1.77° (kenarda 6.6 / 19.7 px);
    kaldıraç terimi < 0.7 px.
  - VO'nun kare başına dönme titreşimi jiroskoba göre roll 0.48°, pitch 0.92°, yaw 0.30°. RTAB-Map'in twist'i kendi poz
    artışlarıyla tutmuyor (roll/yaw sd 0.66°).
  - EKF: robot_localization 3.5.5. VO diferansiyel 6 serbestlik, tekerlek yalnız vx, jiroskop açısal hız (sabit sapma
    çıkarıldı); kovaryanslar ölçülen gürültüden; VO/tekerlek oranı k = 10, 100, 1000; kayıt 4× hızla oynatıldı.
  - GPS-RTK'ya göre EKF: yatay APE 9.6–9.9 m (VO 4.7), dikey 2.0–2.4 m (VO 6.5), yol oranı 1.016–1.026, U dönüşü medyan
    |yön hatası| 1.2° (VO 0.7°). Hepsi akıl sağlığı eşiğinde; 1 s'de pitch jiroskoba göre sd 0.15–0.24° (VO 0.99°).
  - VO kaybı yok; en uzun boşluk 0.2 s.
  - Geliştirme yarısı (642 kare, düz): LU = 1'e göre ortalama |hata| farkı:
    - EKF +0.030 (üç ayar aynı);
    - VO +0.053;
    - tekerlek +0.068;
    - LU = 3 +0.013;
    - LU = 5 +0.029 m.
    - Medyan: EKF %4.72, LU = 1 %5.11.
  - Sınama yarısı (630 kare, bir kez; EKF k = 10 ve LU = 3, kurala göre):
    - EKF − LU = 1: −0.024 m [−0.036, −0.013], noktaların %75.9'unda iyi; dönüşlerde −0.011 m [−0.022, −0.001].
    - EKF − ZED: −0.027 m [−0.039, −0.016].
    - Tekerlek +0.029 m; LU = 3 +0.006 m.
    - Önceden yazılan kazanma kuralı sağlandı; canlı plan yazıldı, koşulmadı.
  - Geliştirmedeki fazlanın çoğu 4–8 m'deki noktalardan (ağaç tepeleri; büyük olasılıkla örtme ya da yaprak derinliği,
    sınanmadı).
- 2026-12-14, LU aktarımı hatta (onaylı, 3 tam koşu; kol `pg_ekf`, commit b7c070c + 2172838).
  - Kare düşmesi yok; EKF ~50 Hz; EKF'nin kendi yatay APE'si 9.95 m (çevrimdışıyla aynı).
  - Yatay APE ortalaması: pg_ekf 3.65 m, pg_son 5.29, zed 4.54, ana pg 3.81.
  - pg_ekf − pg_son: −1.48, −1.49, −1.94 m (3/3). pg_son'un Aşama 2 dahil 9 koşusu 4.87–5.91 m, pg_ekf'nin 3 koşusu 3.38–3.85.
  - pg_ekf − zed: +0.00, −1.61, −1.08 m. pg_ekf − pg: < 1 m, yorumlanmıyor.
  - Kazancın EKF'den mi LU = 10'dan mı geldiği ayrılmadı (son PG ayarıyla LU = 10 tekerlek kolu koşulmadı).
- 2026-12-15, LU aktarımı hatta, 3 koşu daha (onaylı; lu_ekf_4–6; yeni kol `pg_teker`, commit 760642c).
  - Kollar: zed, pg, pg_son, pg_ekf, pg_teker. Kuru başlatmada ve koşularda kare düşmesi yok (zed üç dakikada 598, eşik 599).
  - 6 koşu yatay APE ortalaması: pg_ekf 4.03 [3.38, 4.99], pg_son 5.51, zed 4.60, pg 3.81. pg_teker (3 koşu) 3.67 [3.29, 4.03].
  - pg_ekf − zed −0.57 m (4/6, p 0.69 / 0.19); pg_ekf − pg_son −1.48 m (5/6, p 0.22 / 0.06).
  - pg_ekf − pg_teker +1.31, +0.77, +0.14 m (0/3); pg_teker − pg_son −1.17, −1.66, −3.36 m (3/3).
  - Sonuç: odometri kazancı LU = 10'un kendisinden; EKF aktarımı tekerlekle taşımaya göre kazanç eklemiyor.
  - pg_ekf'nin ilk 3 koşudaki 3.65 m'si sonraki 3 koşuda tekrarlanmadı.
- 2026-12-15, genelleme 04_13D_Jackal (onaylı; commit 9e40298, 15c6ad0, 0569ded, 57942a5).
  - Dizi: 769 s, 880 m; 15 U dönüşü RRRRRRRLLLLLLLR (12/14 ardışık aynı yön); yön ile tarla ucu ayrışık.
  - Aşama 1 (çevrimdışı, bütün dizi): son PG LU = 10 tekerlek − ZED −0.032 / −0.084 m (düz / dönüş); ZED saklanan LiDAR'a
    göre +%5.4 sapmalı (01'de +%1.3).
  - ZED ölçek düzeltmesi `pg_zed_olcek` (varsayılan kapalı): kutu modu önceden yazılan kuralı 04 ve 01'de geçti; tek modu
    01 dönüşlerinde geçmedi. Uydurulan ölçek 04'te medyan 0.969, zamanla kararlı.
  - Kuru başlatma (sıfırlamasız): zed, pg, pg_son 9–20 s'de izi kaybedip başlamadı. Onayla `ODOM_SIFIRLA=1` (bütün kollar).
  - 6 koşu; g04_1 geçersiz (Fast DDS paylaşımlı bellek kilidi, kayıt 64 s'de durdu); 5 koşu değerlendirildi.
  - Yatay APE: zed 5.88, pg 7.22, pg_son 5.78, pg_teker 4.56, pg_teker_olcek 6.06 m. Sıfırlama: zed 36, pg_son 31, öteki
    3–4.
  - pg_teker − zed: APE −1.33 m (5/5), ortak bölümlerde RPE öteleme +0.11 puan (0/5), RPE yön −0.10 °/10 m (5/5).
  - pg − zed +1.34 m (0/5); pg_teker − pg_son −1.22 m (5/5), RPE öteleme −0.50 (5/5).
  - pg_teker_olcek − pg_teker: APE +1.51 m (0/5), RPE öteleme −0.37 (5/5), yol oranı 1.020 → 1.006.
  - 01'deki sol U fazlası 04'te yok; LU = 10 kollarında düzlerde −6…−9 °/100 m kayma (LU = 1 ve ZED'de yok).
- 2026-12-15, 04_13D tamamlama ve iki çevrimdışı analiz (onaylı).
  - g04_7 koşuldu (g04_1 yerine; SHM hatası yok, kayıt tam). 6 koşu: pg_teker − zed APE −1.32 m, RPE öteleme +0.10 puan
    (0/6), RPE yön −0.10 °/10 m (6/6); p 0.031.
  - Dayanıklılık (bölüm 5g): 01'de yalnız seyrek LiDAR kolları iz kaybediyor; 04'te ZED 36, LU = 1 31, LU = 10 3–4 kez.
    LU = 10, ZED'in düştüğü karelerde 59 inlier (LU = 1: 16); sarsıntılı karelerde ZED'den az (0.83×).
  - LU = 10 düz kayması (bölüm 5h, `scripts/lu_kayma.py`): tekerlek aktarımının pencere yaw hatası 04'te +0.23°, 01'de
    +0.45° (ICP ve jiroskop aynı); eski taramalar 11–14 cm yakın. 01'de daha büyük olduğu için 04'e özgü kaymayı açıklamıyor.
    EKF aktarımı bu hataları iki dizide de büyük ölçüde gideriyor. 04'te büyük olan roll/pitch değişimi; sınanmadı.
