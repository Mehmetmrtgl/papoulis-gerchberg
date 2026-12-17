# KITTI kanal deneyi: 16 kanal + önceki taramalar, 32 kanalla yarışabilir mi?

Danışmanın sorusu: "16 kanallı bir LiDAR'ım var. Önceki taramaları şimdikine ekleyerek 32 kanallı bir LiDAR'la
yarışabilir miyim?" KITTI'nin 64 kanallı HDL-64E'si halka seçerek 16 / 32 / 64 kanalı aynı sahnede verir; birikim ve
PG (final yöntem) açık ve kapalı.

Betikler `scripts/kitti/`, çıktılar `/home/mehmet/veri/kitti` (container'da `/kitti`). Ham veri
`/dataset/kitti/raw` (container'da aynı yol, salt okunur).

## 1. Veri ve doğrulama (`k_dogrula.py`, `zip_aralik.py`)

- Ham eşzamanlı sürüşler (velodyne hareket düzeltmesiz, image_02 / image_03 düzeltilmiş renkli, OXTS):
  `/dataset/kitti/raw/2011_09_30` (04–10) ve `2011_10_03` (00–02), tarih başına `calib_*.txt`. 03'ün ham sürüşü yok.
- Odometri seti: `~/Downloads/data_odometry_{poses,calib}.zip` ve `devkit_odometry.zip`, açıldığı yer
  `/home/mehmet/veri/kitti/odometry`.
  - Renkli görüntü ve velodyne odometri zip'leri diskte yok.
  - Piksel denetimi için renkli zip'ten (69 GB) yalnız gereken 30 kare HTTP aralık isteğiyle çekildi (42 MB):
    `/home/mehmet/veri/kitti/odometry_ornek`.
- Eşleme, devkit `readme.txt`'deki tablodan (dizi, sürüş, başlangıç ve bitiş karesi). Bütün 10 dizi geçti:

| Denetim | Sonuç |
|---|---|
| Kare sayısı: bitiş − başlangıç + 1 = poses = times.txt = odometri image_2 (zip dizini) | 10/10 eşit |
| Ham image_02 / image_03 / velodyne / oxts kare sayısı ≥ bitiş + 1 | 10/10 |
| Piksel eşliği: odometri image_2 = ham image_02 (ilk, orta, son kare) | 30/30 kare bit bit aynı |
| times.txt − ham image_00 damgası (başlangıca göre) | en çok 0.05 ms |
| times.txt − ham image_02 damgası | 0.3–6.0 ms (image_00'dan alınmış) |
| odometri calib P2 = ham P_rect_02; Tr = R_rect_00 · [R\|T]_velo_to_cam | fark 0 / < 1e-13 |

- Devkit readme şunu da söylüyor: odometri setindeki velodyne taramaları hareket düzeltmeli. Bu yüzden LiDAR ham
  sürüşten alınıyor.

## 2. Girdiler

### 2a. Halkalar (`k_ortak.halkalar`, denetim `k_halka.py`)

KITTI taramasında halka alanı yok.

- **Türetim:** noktalar dosyada halka halka saklı. Her halka ön-solda (azimut ≈ 0⁺) başlıyor ve azimut artarak dönüyor.
  Halka sınırı, 4. çeyrekten (x > 0, y < 0) 1. çeyreğe geçiş.
- **Kabul koşulu:** tam 64 parça çıkmalı ve parçaların kaçıklıkla düzeltilmiş ortanca yükselmeleri kesin azalan sırada
  olmalı (halka 0 en üstte). Koşul tutmazsa tarama atılır.
- **Neden kaçıklık modeli:** tek başına yükselme açısı (merkezden) halkayı belirlemiyor. HDL-64E'nin her lazerinin dikey
  kaçıklığı var.
  - Sabit halka merkezine en yakın atama, tarama sırasıyla şu kadar uyuşuyor: 0–10 m'de %58, 10–20 m'de %67, 20 m'den
    ötede %0–2.
  - Lazer başına kaçıklık modeli: yükselme = θ_k + c_k / uzaklık. c_k üst 32 lazerde 11.2–12.0 °·m (~0.21 m kaçıklık),
    alt 32'de 6.0–7.1 °·m (~0.12 m).
  - Modelle atama, ayrı tutulan taramalarda bütün uzaklık kutularında **%100** uyuşuyor. Yani tarama sırasından çıkan 64
    halka yükselme açısıyla tutarlı.
  - `k_ortak.KACIK_THETA` / `KACIK_C`: dokuz dizide ayrı ayrı oturtulan modelin ortancası (`k_halka.py`).
- **İlk sürümün denetimi düzeltmesiz ortanca yükselmeydi.** Yakın nesne gören bir alt halkanın ortancası, kaçıklık yüzünden
  üstteki halkanın ortancasının üstüne çıkabiliyor (örnek: 07 tarama 45, halka 30 ve 31; ortanca uzaklık 9.0 ve 6.2 m).
  Bu yüzden düzeltildi. Bütün taramalarda:

| dizi | tarama | düzeltmesiz denetimden geçen | düzeltilmiş denetimden geçen | modelle atamanın tarama sırasıyla uyuşması (en kötü tarama) |
|---|---|---|---|---|
| 05 | 2761 | 2755 | **2761** | %100 |
| 07 | 1101 | 1080 | **1101** | %100 |
| 09 | 1591 | 1584 | **1591** | %100 |

  Geçmeyen taramaların hepsi tam 64 parçaya ayrılıyordu; yani düşmeye parçalama değil, sıralama koşulu yol açıyordu.
- Dizi başına özet (her 100. tarama, düzeltmesiz denetimle; nokta sayıları ve açılar denetimden bağımsız):

| dizi | geçen tarama | nokta/halka en az / ortanca / en çok | yükselme üst … alt | kaçıklık modeliyle uyuşma |
|---|---|---|---|---|
| 00 | 46/46 | 883 / 2004 / 2167 | 2.83 … −23.62° | %100 |
| 01 | **8/12** | 277 / 2027 / 2162 | 2.30 … −23.63° | %100 |
| 02 | 47/47 | 983 / 2055 / 2167 | 2.82 … −23.62° | %100 |
| 04 | 3/3 | 1124 / 2060 / 2170 | 2.69 … −23.64° | %100 |
| 05 | 28/28 | 904 / 2054 / 2175 | 2.67 … −23.62° | %100 |
| 06 | 12/12 | 1079 / 1979 / 2167 | 2.34 … −23.59° | %100 |
| 07 | 12/12 | 1006 / 1974 / 2167 | 2.91 … −23.63° | %100 |
| 08 | 41/41 | 852 / 2019 / 2172 | 2.64 … −23.61° | %100 |
| 09 | 16/16 | 962 / 2029 / 2170 | 2.67 … −23.61° | %100 |
| 10 | 13/13 | 1125 / 2076 / 2164 | 2.93 … −23.57° | %100 |

- 01'de (otoyol) 4/12 tarama denetimi geçmedi; düzeltilmiş denetimle de 12 taramadan 4'ü geçmiyor. 01 bu yüzden kullanılmıyor.

### 2b. Nokta zamanı (deskew için)

- `velodyne_points/timestamps_start` ve `timestamps_end` taramanın başı ve sonu; tarama süresi ortanca 103.7–104.2 ms.
- `timestamps.txt` kamera tetiği: her dizide tam orta (oran 0.5000).
- Tarama arkada (azimut ±180°) başlıyor ve yukarıdan bakınca saat yönünde dönüyor: f = ((180° − azimut) mod 360°) / 360°,
  t = t_baş + f · (t_son − t_baş).
- Yön veriyle sınandı: ardışık iki tarama GT pozlarıyla dünyaya taşındı ve taramalar arası en yakın komşu artığına
  bakıldı. Saat yönü varsayımı 6/6 durumda en küçük artığı verdi (05, 07, 09; dönüş ve hızlı düz kesimler):

| | saat yönü | saat yönü tersi | düzeltmesiz |
|---|---|---|---|
| 05 dönüş / düz | 4.70 / 4.64 cm | 4.82 / 4.91 | 4.79 / 4.71 |
| 07 dönüş / düz | 4.33 / 4.15 | 4.49 / 4.33 | 4.41 / 4.24 |
| 09 dönüş / düz | 5.48 / 4.93 | 5.72 / 5.41 | 5.54 / 5.15 |

- Kamera zamanı olarak velodyne tetik zamanı kullanılıyor: kamera, lazer tam öne bakarken tetikleniyor. Bütün noktalar
  bu ana deskew'lenir.

### 2c. Kanal maskeleri ve saklı halkalar

- **Değerlendirme halkaları:** r % 8 == 7 olan 8 halka (7, 15, …, 63). Bunlar **hiçbir girdiye girmez**.
- **Girdi kümeleri**, hepsi saklanmayan halkalardan:
  - 16 kanal = r % 4 == 0;
  - 32 kanal = r % 2 == 0;
  - "64" = saklanmayan 56 halka.
  - 16 ⊂ 32 ⊂ 56; hiçbiri saklı halka içermiyor. Tablolarda "64" yazan her yerde 56 halka var.
- Her saklı halka bir girdi halkasının hemen komşusu: 32 ve 56'da iki yanı da girdi, 16'da tek yanı.

### 2d. Stereo derinlik (SGBM)

- TartanGround ayarı aynen (`tg_pg.py`): MODE_SGBM_3WAY, numDisparities 128, blockSize 5, P1 = 200, P2 = 800,
  disp12MaxDiff 1, uniquenessRatio 10, speckleWindowSize 100, speckleRange 2. Gri görüntü; Z = fx · B / d.
- Görüntü boyu ve tabana göre uyarlama: KITTI'de fx · B ≈ 707 · 0.535 = 379 px·m (TartanGround 80 px·m).
  - 128 fark adımı 3.0 m ve ötesini kapsıyor. Görüntünün alt satırındaki en yakın zemin ~6 m'de, bu yüzden aralık yeterli.
  - Başka değişiklik yok; görüntü 1226 × 370 (09_30 sürüşleri).

### 2e. Birikim pozları: final yöntemin EKF'si, OXTS ile (`k_ekf_kos.sh`, `config/kitti_ekf_oxts.yaml`)

- KITTI'de tekerlek odometrisi yok. `citrusfarm_ekf_teker_imu.yaml` aynen kullanılıyor; yalnız düğüm, çerçeve ve konu
  adları farklı.
  - Tekerlek yerine OXTS ileri hızı (vf), σ 0.05 m/s.
  - Microstrain yerine OXTS açısal hızları (wx, wy, wz).
- **Not:** OXTS hızı GPS destekli. Bu yüzden tekerlek odometrisinden iyi.
- **Jiroskop sapması** CitrusFarm'daki gibi duruş aralıklarından alınıyor (`k_oxts_sapma.py`; yatay hız < 0.05 m/s,
  en az 2 s).
  - 05'te 6.1 s, 07'de 5.2 s duruş var.
  - Öteki dizilerde duruş yok; onlar duruşlu dizilerin ortancasını alıyor (09 aynı günün 05 ve 07'sinden).
  - Sapma, girdi düğümünde çıkarılıyor; gürültü² jiroskop kovaryansı oluyor.
- **Girdi sıklığı:** eşzamanlı OXTS 10 Hz. Bu sıklıkta EKF çıktısı ~0.1 s geride kalıyor.
  - Bu yüzden girdi, ardışık örnekler arasında doğrusal ara değerle 100 Hz'e çıkarılıyor (çevrimdışı). Kovaryanslar
    aynı.
  - Dönme hatası, 07'de, 0.9 s'lik birikim penceresinde (10 tarama) ve GT'ye karşı:

| girdi | dönme hatası ortanca / p95 | eğim (roll/pitch) ortanca | öteleme ortanca / p95 |
|---|---|---|---|
| 10 Hz (olduğu gibi) | 0.389° / 1.935° | 0.196° | 0.120 / 0.217 m |
| 100 Hz ara değerli (kullanılan) | **0.255° / 1.153°** | **0.128°** | 0.120 / 0.211 m (hareketin %2.0'si) |

- Kalan gecikme ~0.06 s ve OXTS'nin kendisinden geliyor: eşzamanlı wz'nin GT yaw hızıyla ilintisi −0.1 s kaymada en
  yüksek (r = 0.9993, 0'da 0.9987). Düzeltilmedi, çünkü düzeltme GT'den kalibre edilmiş olurdu.
- GT pozları birikimde kullanılmıyor. Yalnız derinlik değerlendirmesinde ayrı başvuru kolu olarak var ("_gt").

### 2f. Birikim ve görünürlük

- Final yöntemle aynı:
  - 10 tarama;
  - her nokta kendi zamanındaki pozla deskew'lenir (1 ms kutular);
  - pg.visible_mask, tau 0.2. Başvuru en yeni taramanın aynı halka kümesi; deskew'li ve aynı çerçevede.
- Görünürlük ızgarasının açı adımı HDL-64E'ye uyarlandı:
  - halka içi azimut adımı ölçülen 0.1793–0.1795°, bütün dizilerde;
  - buna göre 2008 bölme (VLP-16'da 0.2°, 1800 bölme);
  - komşu ±1 bölme genişletmesi aynı.
- Düğümdeki gibi yalnız x > 0 ve |azimut| < 51° olan noktalar kameraya düşürülür (z-tamponu, en yakın).
- 12 karelik denemede (07):
  - en yeni taramanın hiçbir noktası atılmadı;
  - birikmiş noktaların %0.1'i (2 tarama), %0.3'ü (5) ve %0.5'i (10) atıldı.

## 3. Derinlik kolları (`k_derinlik.py`)

- **Stereo (SGBM):** 2d'deki gibi.
- **Seyrek LiDAR (PG yok):** girdi LiDAR'ının kendi pikselleri.
  - 16 / 32 / 64 halka × 1 tarama;
  - 16 halka × 10 tarama (birikim 2f'deki gibi).
  - Derinlik değerlendirmesi için ayrıca 16 × 2 ve 16 × 5 tarama.
- **Final yöntem (PG):** 16 × 1, 16 × 10, 32 × 1, 64 × 1 (değerlendirmede ayrıca 16 × 2 ve 16 × 5).
  - `pg_harness.pg_calistir(S, zed_preproc(S), LiDAR, "B", "lidar", maskeli=True, zed_agirlik=0.25, iterasyon=5)`;
  - öteki parametreler `paper/methods_params.md`'deki gibi.
  - SGBM, ZED derinliğinin yerini alır.
- **Başvuru kolu (yalnız derinlik):** "16 × 10, GT pozları". Odometriye girmez.

## 4. Çevrimdışı derinlik değerlendirmesi (`k_derinlik.py` + `k_derinlik_ozet.py`)

- **Kaynak:** bu taramanın saklı halkaları, GT pozlarıyla kamera zamanına deskew'lenmiş ve cam2'ye düşürülmüş.
  - Örtülü noktalar çıkarılır (CitrusFarm saklı halka testiyle aynı kural): son 10 taramanın bütün halkalarının
    z-tamponunda 7 × 7 en küçük değer < 0.9 × kaynak.
  - Aynı piksele düşen noktalardan en yakını kalır.
  - Saklı halkalar bir başvuru; gerçek doğru değil.
- **Ölçüler** (kol başına, kaynak pikselinde):
  - kapsam;
  - |e|/g ortancası (log ızgara histogramı);
  - ortalama |e|;
  - işaretli sapma (kol − kaynak).
- **Kümeler:**
  - bütün kaynaklar;
  - kolun kendi girdi LiDAR'ına 2 pikselden uzak olanlar (SGBM her girdi kümesinin kendi uzak kümesinde);
  - kolun geçerli derinliğiyle seçilen ORB 2000 noktasına ≤ 2 px olanlar;
  - en yakın girdi LiDAR pikseline uzaklık kutuları (PG ve SGBM aynı noktalarda).
- **Güven aralığı:** %95, 2 s'lik (20 kare) blokların bootstrap'ıyla (2000 tekrar).
- **Hata gösterilmeyen kollar:** bir kol nokta kümesinin %1'inden azını kapsıyorsa hata gösterilmez. 1 taramalı seyrek
  girdiler saklı halkaları yapı gereği neredeyse hiç kapsamaz; birkaç tesadüfi noktanın hatası yanıltıcı olur.

## 5. Odometri bag'i ve ayarlar (`k_derinlik.py --bag`, `k_odom_ic.sh`)

- **Bag içeriği:** dizi başına tek bag (mcap):
  - `/kitti/image_02` (bgr8), `/kitti/camera_info` (K, P = [K | 0], frame `kitti_cam2`);
  - `/kitti/derinlik/<kol>` (32FC1, geçersiz NaN). Kollar: stereo, seyrek_16_1, seyrek_32_1, seyrek_64_1,
    seyrek_16_10, pg_16_1, pg_16_10, pg_32_1, pg_64_1.
  - Damga: velodyne tetik zamanı.
- **RTAB-Map:** her kol için bir `rgbd_odometry`.
  - Ayarlar CitrusFarm'dakiyle aynı: `citrusfarm_odom.yaml` ve Odom/ResetCountdown 1 (final koşulardaki ODOM_SIFIRLA=1),
    `fastdds_kucuk.xml`.
  - Tek fark: IMU yok (`wait_imu_to_init:=false`). OXTS yönelimi GPS destekli olduğu için verilmez.
  - base_link = velo; base_link → kitti_cam2 statik TF kalibrasyondan gelir. Bu yüzden kayıt doğrudan T_w_velo
    çerçevesinde ve GT ile aynı.
- **Oynatma:** bütün kollar aynı oynatmada (`--clock 100`). Koşular arasında 30 s; daemon durdurulur ve shm temizlenir.
- **Hız seçimi** (`k_kare_denetim.py`):
  - 07'de 1.0 hızla kuru başlatma. Her kol karelerin ≥ %98'ini işlerse 1.0 seçilir. Eksik kareleri iz kaybı sonrası
    sıfırlamalarla açıklanan kol bu ölçütten muaf: eksik ≤ sıfırlama sayısı + kare sayısının %1'i.
  - Sıfırlama mekanizması: rgbd_odometry her otomatik sıfırlamada ("Odometry automatically reset to latest computed
    pose") `odom → base_link` TF'ini `wait_for_transform` = 0.1 s boyunca bekler. Bu TF yok (publish_tf kapalı), bu yüzden
    10 Hz'de bir kare kaçar. Bu yükten değil iz kaybından gelir. CitrusFarm'daki seyrek 1 tarama kolu da aynı ayarla
    karelerin %68'ini işledi (son04_1'de 2551 sıfırlama).
  - Kuru başlatmalar (07):

| kol | 1.0: işlenen / 1101 | sıfırlama | 0.5: işlenen / 1101 | sıfırlama |
|---|---|---|---|---|
| Stereo, Fused 16 / 32 / 64, Fused 16 + 10 | 1094 (%99.4) | 0 | 1099 (%99.8) | 0 |
| Sparse 16 + 10 | 1091 (%99.1) | 5 | 1098 (%99.7) | 4 |
| Sparse 64 (56) | 893 (%81.1) | 204 | 904 (%82.1) | 213 |
| Sparse 32 | 770 (%69.9) | 333 | 806 (%73.2) | 348 |
| Sparse 16 | 748 (%67.9) | 361 | 789 (%71.7) | 381 |

  - 1.0'da eksik kare sayısı sıfırlama sayısına neredeyse eşit (353 / 361, 331 / 333, 208 / 204). Yarım hız eksiği yalnız
    3–4 puan azaltıyor. Koşular **1.0** hızında; yük ortanca 4.1.
  - İlk karar kuralı sıfırlamayı hesaba katmıyordu (yarım hızda kare oranı 2 puandan çok artan kolu yükle sınırlı
    sayıyordu). Bu yüzden ilk zincir durdu; kural düzeltildi.
  - Daha önce bir kuru başlatma bütün düğümler açılışta çöktüğü için boş kaldı. Neden: Odom/ResetCountdown tamsayı
    gitti; RTAB-Map metin bekliyor, CitrusFarm'daki gibi `"1"` verilmeli. Düzeltildi; düğümler açılmazsa artık koşu
    yapılmıyor.

## 6. Odometri değerlendirmesi (`k_odom_degerlendir.py`)

- **Koşular:** 10 koşu × (05, 07, 09).
- **Kol başına ölçüler:**
  - yatay APE (birincil) ve 3B APE: geçerli pozlar, tek SE(3) Umeyama hizalaması, ölçeksiz;
  - KITTI t_err (%) ve r_err (°/m): devkit gibi, 100–800 m bölümler, her 10 karede başlangıç, cam0 çerçevesinde;
  - yol oranı;
  - iz kaybı (bölüm, süre, pay): null poz (publish_null_when_lost, sıfır kuaterniyon) bölümleri, ilk kareden itibaren.
    CitrusFarm'daki `rpe_ozet.kayiplar` konumun sıfır olmasına bakar ve ilk iyi pozdan önceki boşları saymaz. KITTI'de
    hiç hareket etmeyen kolun sıfırlama sonrası pozları orijinde kalır (09'da Sparse 16: bütün koşu L-O-L-O); eski ölçüt
    bunu %0.5 kayıp sayıyordu. Her kol ilk kareden itibaren aynı veriyi aldığı için başlangıç beklemesi yok;
  - RPE (10 m'lik bölümler).
- **Eşli testler:** aynı oynatmada koşu başına A − B; işaret testi ve kesin permütasyon (işaret çevirme). Sorular:
  - 16 + birikim − 32, PG'siz ve PG'li;
  - final PG 16 + birikim − seyrek 32 ve 64;
  - final PG 16 + birikim − SGBM.
- **Dışlanan koşular:** zamanın %5'inden fazlasında izi kaybolan kol-koşu, kağıt tablolarında hata sütunlarına ve
  testlere girmez; her koşuda dışlanan kol için kayıp payı ve geçerli pozlardan ham hata verilir. İç değerlendirme
  (`odom/degerlendirme.md`) testleri bütün koşularla da yapar ve kayıplı koşu sayısını ayrı sütunda verir.

## 7. Sonuçlar

Koşular 2026-12-17 01:50–03:48, hız 1.0, 10 koşu × (05, 07, 09), her koşuda 9 kol aynı oynatmada. Değerler 10 koşunun
ortalaması [en az–en çok]. Eşli testler koşu başına A − B; n = 10; işaret testi p / kesin permütasyon p.

**Kayıp eşiği notu:** Seyrek tek taramalı kollar (16, 32, 64) her koşuda zamanın %57–100'ünde izi kaybediyor. 09'da
Sparse 16 + 10 da her koşuda %6.2–6.6 kayıpla eşiği aşıyor. Bu yüzden S1a ve S2 kağıt tablosunda
"dışlanmış" görünür. Aşağıdaki APE / t_err sayıları geçerli pozlardan ham değerlerdir; bu kolların asıl ölçüsü kayıp payıdır ve kağıt
tablosunda eşli test kayıp payı üzerinden yapılır.

### S1a. 16 + 10 tarama, 32 kanala karşı, PG'siz (Sparse 16 + 10 − Sparse 32)

| dizi | Sparse 16 + 10: yatay APE (m) / t_err (%) / kayıp | Sparse 32: yatay APE (m) / t_err (%) / kayıp | APE farkı, A < B, p |
|---|---|---|---|
| 05 | 26.49 [20.48–29.87] / 4.94 / %1.2 | 156.96 [156.11–158.47] / 58.42 / %96.9 | −130.5 m, 10/10, 0.002 / 0.002 |
| 07 | 3.29 [3.22–3.61] / 2.10 / %1.4 | 89.75 [89.18–90.47] / 61.93 / %90.4 | −86.5 m, 10/10, 0.002 / 0.002 |
| 09 | 42.89 [40.05–49.38] / 14.50 / %6.3 | 226.34 [225.68–226.92] / 74.27 / %98.3 | −183.4 m, 10/10, 0.002 / 0.002 |
| SGBM (bağlam) | 05: 4.89 / 1.77; 07: 2.10 / 1.61; 09: 9.00 / 2.58 | | |

- Kayıp payı farkı (A − B, bütün koşular): 05 −95.8, 07 −89.0, 09 −92.0 puan; her dizide 10/10, p = 0.002 / 0.002.

- Tek taramalı 32 kanalda ORB anahtar noktalarının ortancası 89–103'ü geçerli derinlik buluyor; 16 + 10 taramada
  258–271 nokta. 07'nin 10 koşusunda işlenen karelerin
  "Not enough inliers" ile reddedilen payı: Sparse 16 %48, Sparse 32 %43, Sparse 64 %23, Sparse 16 + 10 %0.3.
- 16 + 10 tarama 07'de SGBM'ye yakın (3.29 vs 2.10 m), 05 ve 09'da çok gerisinde (26.5 vs 4.9 m, 42.9 vs 9.0 m).

### S1b. 16 + 10 tarama, 32 kanala karşı, PG ile (Fused 16 + 10 − Fused 32)

| dizi | Fused 16 + 10: yatay APE (m) / t_err (%) | Fused 32: yatay APE (m) / t_err (%) | APE farkı, A < B, p | t_err farkı, A < B, p |
|---|---|---|---|---|
| 05 | 5.52 [5.43–5.57] / 1.99 | 5.92 [5.88–6.00] / 2.09 | −0.40 m, 10/10, 0.002 / 0.002 | −0.10, 10/10, 0.002 / 0.002 |
| 07 | 2.69 [2.64–2.71] / 1.97 | 2.57 [2.50–2.95] / 1.88 | +0.12 m, 1/10, 0.021 / 0.029 | +0.09, 1/10, 0.021 / 0.004 |
| 09 | 11.52 [11.16–11.76] / 3.03 | 8.91 [8.72–8.98] / 2.86 | +2.61 m, 0/10, 0.002 / 0.002 | +0.17, 0/10, 0.002 / 0.002 |

- Bağlam, öteki PG'li kollar (yatay APE / t_err): Fused 16 tek tarama 05: 5.70 / 2.09, 07: 3.40 / 2.14, 09: 9.16 / 2.83;
  Fused 64 (56) 05: 6.22 / 2.17, 07: 2.67 / 2.00, 09: 9.89 / 2.98.
- r_err her dizide Fused 16 + 10'da biraz yüksek (+0.0002 … +0.0011 °/m, 0/10).
- 09'da birikim PG ile APE'yi artırıyor (Fused 16: 9.16 → Fused 16 + 10: 11.52 m). Saklı halkalara göre derinlik farkı
  bunu açıklamıyor: 09'da Fused 16, 16 + 10 ve 32'nin ortalama |e| değerleri 0.89–0.94 m, güven aralıkları örtüşüyor.

### S2. Final (Fused 16 + 10), seyrek 32 ve 64 kanala karşı

| dizi | Final: yatay APE / kayıp | Sparse 32: yatay APE / kayıp | Sparse 64 (56): yatay APE / kayıp | fark − 32 | fark − 64 |
|---|---|---|---|---|---|
| 05 | 5.52 / %0.0 | 156.96 / %96.9 | 138.72 / %74.4 | −151.4 m, 10/10 | −133.2 m, 10/10 |
| 07 | 2.69 / %0.0 | 89.75 / %90.4 | 63.23 / %57.3 | −87.1 m, 10/10 | −60.5 m, 10/10 |
| 09 | 11.52 / %0.7 | 226.34 / %98.3 | 184.77 / %75.9 | −214.8 m, 10/10 | −173.3 m, 10/10 |

Bütün farklarda p = 0.002 / 0.002 (seyrek kollar ham, kayıplı). Kayıp payı farkı: − 32: −96.9 / −90.4 / −97.6 puan,
− 64: −74.4 / −57.3 / −75.2 puan (05 / 07 / 09; hepsi 10/10, p = 0.002).

### S3. Final (Fused 16 + 10), SGBM stereoya karşı

| dizi | Final: yatay APE (m) / t_err (%) | SGBM: yatay APE (m) / t_err (%) | APE farkı, A < B, p | t_err farkı, A < B, p |
|---|---|---|---|---|
| 05 | 5.52 / 1.99 | 4.89 [4.85–4.92] / 1.77 | +0.63 m, 0/10, 0.002 / 0.002 | +0.21, 0/10, 0.002 / 0.002 |
| 07 | 2.69 / 1.97 | 2.10 [2.00–2.77] / 1.61 | +0.60 m, 1/10, 0.021 / 0.004 | +0.36, 0/10, 0.002 / 0.002 |
| 09 | 11.52 / 3.03 | 9.00 [8.71–10.52] / 2.58 | +2.52 m, 0/10, 0.002 / 0.002 | +0.45, 0/10, 0.002 / 0.002 |

- KITTI'de SGBM üç dizide de finalden düşük hata veriyor. CitrusFarm'da sıra tersti (ZED 6.08 / 4.68 m, final
  3.95 / 2.66 m). KITTI stereo 0.54 m tabanlı, rektifiye bir kamera çifti; CitrusFarm'daki ZED başka bir sensör.

### Kanal tablosu: derinlik (saklı halkalar, birleşik 05 + 07 + 09) ve odometri

| girdi | PG'siz: kapsam | PG'siz: ort. \|e\| (m) | PG'siz: t_err 05 / 07 / 09 (%) | PG ile: ort. \|e\| (m) | PG ile: t_err 05 / 07 / 09 (%) |
|---|---|---|---|---|---|
| 16 | %0.0 | — | 58.6† / 61.7† / 75.9† | 0.82 [0.75, 0.90] | 2.09 / 2.14 / 2.83 |
| 16 + 10 tarama | %6.9 | 0.76 [0.72, 0.79] | 4.94 / 2.10 / 14.5† | 0.79 [0.72, 0.87] | 1.99 / 1.97 / 3.03 |
| 32 | %0.2 | — | 58.4† / 61.9† / 74.3† | 0.82 [0.75, 0.90] | 2.09 / 1.88 / 2.86 |
| 64 (56) | %0.3 | — | 48.8† / 47.4† / 60.2† | 0.84 [0.77, 0.92] | 2.17 / 2.00 / 2.98 |
| SGBM | %84.9 | 0.82 [0.74, 0.91] | 1.77 / 1.61 / 2.58 | | |

- †: zamanın %5'inden fazlasında iz kaybı (her koşuda); geçerli pozlu bölümlerden ham değer.
- Kapsam: saklı halka noktalarının seyrek girdiyle aynı pikselde ölçülen payı. Saklı halkalar girdi halkalarının
  arasında olduğundan tek taramalı girdi bunu tasarım gereği neredeyse hiç kapsamaz; %1'in altındaki kapsamda hata
  verilmiyor.
- Saklı halkalar referans, yer gerçeği değil. PG'li kolların derinlik farkları güven aralıkları içinde. ORB
  noktalarında ortalama |e|: SGBM 0.97, Fused 16 1.07, Fused 16 + 10 1.08, Fused 32 1.12, Fused 64 1.17 m.

### Cevap

PG'siz: 16 kanal + 10 tarama, tek taramalı 32 kanalla yarışmaktan öte onu geçiyor. 32 kanal RTAB-Map'te zamanın
%90–98'inde izi kaybediyor, 16 + 10 tarama %1.2–6.3'ünde; ham yatay APE 05/07/09'da 26 / 3.3 / 43 m'ye karşı
157 / 90 / 226 m (10/10 koşu, p = 0.002). Ama 16 + 10 tarama 05 ve 09'da SGBM'nin (4.9 / 9.0 m) çok gerisinde.

PG ile: fark küçük ve diziye göre yön değiştiriyor. 16 + 10 tarama 05'te 32'den iyi (5.52 vs 5.92 m, 10/10), 07'de
(2.69 vs 2.57 m, 9/10) ve 09'da (11.52 vs 8.91 m, 10/10) kötü. t_err farkı en çok 0.17 puan. PG'li tek taramalı 16 kanal
da 32'ye bu kadar yakın; yani PG ile hem kanal sayısının hem birikimin odometriye etkisi küçük.

## 8. 09'da birikim neden APE'yi artırıyor? (2026-12-17)

`scripts/kitti/k09_inceleme.py`. 20 karelik (2 s) bölümler; çıktı `/kitti/odom/k09_inceleme.json` ve `k09gt_inceleme.json`.

**1. ORB noktası sapması (saklı halkalara karşı, dizi geneli)**
- Fused 16: +0.575 m. Fused 16 + 10: +0.519 m. Birikimle sapma düşüyor.
- Aynı birikim GT pozlarıyla: +0.603 m.
- Bölüm başına Δsapma ile Δyol oranı ilişkisi zayıf: Spearman ρ = 0.16.

**2. Yol oranı.** 16: 1.0294, 16 + 10: 1.0295. Ölçek farkı yok.

**3. Yaw.** Koşu başına toplam yaw hatası:
- 16: 5.15–5.59°
- 16 + 10: 5.65–5.94°
- 10 koşunun hepsinde birikimli kol daha büyük.
- Fark çoğunlukla 46–48. bölümlerde: kare 920–979, 15–20 °/s'lik dönüş. Orada inlier sayıları aynı (odometri günlüğü).

**4. EKF**
- 1 s pencere hatası 09'da 05/07'ye benzer. Dönme ortancası 0.246° (05: 0.214°, 07: 0.255°).
- Öteleme: 0.146 m (%1.57). 05: %1.61, 07: %2.00.
- Ödünç gyro sapması (z 0.046 °/s) 0.9 s'de yaklaşık 0.04° eder. Ama 05 ile 07'nin kendi z sapmaları arasında 0.087 °/s
  fark var. Bu terim pencere hatasının küçük bir parçası.

**5. Doğrudan sınama: aynı birikim GT pozlarıyla (yalnız başvuru)**
- Bag `/kitti/bag/09_gt`: `k_derinlik.py --bag_kollar stereo,pg_16_1,pg_16_10,pg_16_10_gt`.
- 10 koşu: `k09gt_1..10`, 4 düğüm, aynı oynatma.

| kol | yatay APE ortancası (m) |
|---|---|
| Stereo (SGBM) | 8.95 |
| Fused 16 | 9.28 |
| Fused 16 + 10, EKF birikimi | 11.64 |
| Fused 16 + 10, GT birikimi | 9.57 |

- EKF birikimi − Fused 16: +2.39 m, 0/10.
- GT birikimi − EKF birikimi: −2.08 m, 10/10, p 0.002. Farkın %87'si poz hatasından.
- GT birikimi − Fused 16: +0.31 m, 0/10, p 0.002. Kalan küçük pay birikimin kendisinden.
- 44–49. bölümlerin yaw toplamı:

  | kol | yaw toplamı |
  |---|---|
  | EKF birikimi | +0.47° |
  | GT birikimi | −0.40° |
  | Fused 16 | −0.44° |

**6. Hareketli nesneler**
- Ham sürüş 2011_09_30_drive_0033'ün tracklet dosyası yok.
- Dönüş karelerine (900–980) gözle bakıldı: park etmiş araçlar ve bir yaya; hareket eden araç görülmedi.
- GT birikiminde kalan +0.31 m hareketli nesneleri ve birikimin öteki etkilerini birlikte içerir; ayrıştırılmadı.

**Sonuç.** 09'daki artış ölçekten veya ORB sapmasından gelmiyor. Esas olarak dönüşte EKF poz hatasıyla biriken taramaların
yaw'ı kaydırmasından geliyor.

## 9. SGBM'nin pozitif sapması başvurudan mı? (09, her 10. kare, 160 kare)

`scripts/kitti/k_sgbm_zemin.py`. Kaynak `/kitti/panel/09_dok10.npz.dok.npz`, çıktı `09_sgbm_zemin.json`.

**Yöntem**
- Zemin: kameranın 1 m'den fazla altındaki noktalar; RANSAC düzlemi, 5 cm eşik.
- Başvuru zeminde düz: düzlem artığı RMS 2.1 cm.

| küme | SGBM sapması (m) | ortanca | e > 1 m payı |
|---|---|---|---|
| tüm | +0.629 [0.445, 0.844] | +0.006 | %5.8 |
| zemin | +0.787 | −0.018 | %2.6 |
| zemin, kenar dışı | −0.015 [−0.025, −0.007] | | |
| zemin dışı | +0.500 | | |

- Zemindeki ortalama sapmanın tamamı, e > 1 m olan %2.6'lık kuyruktan geliyor. Bu noktalarda SGBM ortalama ~30 m fazla
  derinlik veriyor (çok küçük fark eşleşmeleri).
- |e| ≤ 1 m kırpılmış sapma +0.013 m.
- Pozitif ortalama sapma, başvurunun temiz olduğu düz zeminde de var. Ortanca ≈ 0, kaynağı SGBM'nin seyrek kaba
  eşleşmeleri. Kenar/karışık piksel başvurusu bu sapmayı açıklamıyor.
- Kenar dışı süzgeç SGBM'nin kendi 5x5 komşuluğuna bakıyor. Yani SGBM aykırılarını da çıkarıyor; bu küme tek başına
  kanıt değil.

## 10. ORB noktalarında düz zemin denetimi, füzyon kolları (05, 07, 09; her 10. kare)

`scripts/kitti/k_dok_fused.sh` ve `k_sgbm_zemin.py --kollar stereo,pg_16_1,pg_16_10,pg_16_10_gt`.
Çıktı: `/kitti/panel/<d>_fused_zemin.json`.

**Yöntem**
- Her kol kendi ORB kümesini kullanır: kolun derinlik maskesiyle ORB 2000, noktaya ≤ 2 px (k_derinlik.py gibi).
- Zemin: RANSAC düzlemi. Başvurunun düzlem artığı 2.1–2.2 cm.
- Kaba hata: |e| > 1 m.

**Ortanca imzalı sapma (m) [%95]**

| küme | kol | 05 | 07 | 09 |
|---|---|---|---|---|
| ORB, zemin | SGBM | +0.003 | +0.004 | −0.021 |
| | Fused 16 | +0.009 | −0.001 | −0.018 |
| | Fused 16+10, EKF | −0.034 [−0.045, −0.022] | −0.041 | −0.062 [−0.070, −0.051] |
| | Fused 16+10, GT | +0.025 | +0.001 | −0.006 |
| ORB, zemin dışı | SGBM | +0.076 | +0.078 | +0.058 |
| | Fused 16 | +0.120 | +0.103 | +0.096 |
| | Fused 16+10, EKF | +0.113 | +0.089 | +0.072 |
| | Fused 16+10, GT | +0.127 | +0.095 | +0.100 |

**Ortalama imzalı sapma (m)**
- ORB zemin: bütün kollarda −0.13…+0.08.
- ORB zemin dışı: SGBM +0.46…+0.63; füzyon kolları +0.56…+0.86.

**Kaba hata payı (|e| > 1 m)**
- ORB zemin: %3–7.
- ORB zemin dışı: SGBM %12–13; füzyon kolları %15–19.

**Okuma**
- Düz zeminde bütün kolların ortancası sıfıra yakın; ORB noktalarındaki pozitif ortalama sapma zemin dışından geliyor.
- EKF birikimli kol zeminde üç dizide de birkaç cm yakın veriyor. GT birikiminde bu yok; poz hatasının küçük bir izi.
- Füzyon kolları zemin dışında SGBM'den daha fazla kaba hata taşıyor.

## İşletim notu

- `scripts/stop_inside.sh` (her CitrusFarm koşusunun sonunda) container'da komut satırında `ros2 run`, `ekf_node`,
  `rtabmap` vb. geçen bütün süreçleri önce INT, 10 s sonra KILL ile kapatır.
- Gece serisi sırasında container'da çalışan KITTI EKF koşularım bu desene uydu. Sonuçları:
  - son01_1'in değerlendirmesindeki evo_ape (argümanında `rtabmap_…` var) KILL ile kesildi;
  - 02'nin EKF girdi süreci öksüz kaldı ve 04, 06, 08'in EKF girdisine karıştı. Bu dört dizinin EKF'si silindi ve
    seriden sonra yeniden koşulacak.
- Koşunun kendisi etkilenmedi (kare sayıları normal); son01_1 seriden sonra yeniden değerlendirilir.
- **Kural:** CitrusFarm hattı çalışırken container'da KITTI işi yok.
