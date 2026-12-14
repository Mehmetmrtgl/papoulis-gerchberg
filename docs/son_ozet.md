# Sonuç özeti: CitrusFarm'da PG derinlik füzyonu ve odometri (2026-12-14)

Dal `hipotez-testleri`. Tezin sonuçlar bölümü için kısa özet; ayrıntılar ve bütün koşular `docs/hipotez_durumu.md`'de.

## Düzen ve ölçüler

- Veri: CitrusFarm `01_13B_Jackal` (1287 s; ZED2i 720p, VLP-16, tekerlek odometrisi, GPS-RTK). Hat ROS 2'de, bag hız 1.0.
- Kollar: **zed** ve **pg** (RTAB-Map `rgbd_odometry`, F2F, ORB, IMU'lu; derinlik ZED ya da PG), **lidar** ve
  **pg_derinlik** (`icp_odometry`; ham LiDAR ya da PG derinliğinden bulut).
- Ana ölçü **yatay APE** (SE(3) Umeyama, ölçek yok, sonra yalnız yatay kalıntı; evo `-a --project_to_plane xy`). Dikey APE
  ayrı. **Yol oranı**: odometri ile GPS'in parça uzunluklarının oranı, yatay (hizalamadan sonra) ve 3B (hizalamasız).
- Gürültü: aynı ayarlı koşular arasında yatay APE ±1 m, pg'nin yatay yol oranı en çok ±0.005. lidar kolu aynı taramaları
  işleyince bit bit aynı sonucu veriyor (aynı koşuda eksik tarama sonucu değiştiriyor). 5'ten az koşuyla 1 m'nin altındaki
  APE farkları yorumlanmadı. p değerleri: aynı koşu içindeki eşleşik farklarda işaret testi (iki yönlü); H8'de 10 karelik
  bloklarla bootstrap %95 güven aralığı (1000 tekrar).
- Derinlik GT'si yok. H8'de kaynak saklanan LiDAR halkalarının kendisi: "saklanan LiDAR'a uzaklık", gerçek değer değil.

## 1. APE'nin yatay ve dikey bileşenleri (T6)

29 tam koşu, bölüm bölüm değerlendirme (`scripts/bolum_degerlendir.py`). APE² = yatay² + dikey².

| Kol | APE = yatay ⊕ dikey (8 koşu, m) |
|---|---|
| zed | 6.33 = 4.58 ⊕ 4.28 |
| pg | 5.47 = 4.63 ⊕ 2.68 |

| Eşleşik fark (aynı koşu), pg − zed | n | ortalama | pg daha iyi | işaret p |
|---|---|---|---|---|
| yatay, 1–8 açık, eski IMU zinciri | 11 | −0.26 m | 5/11 | 1.000 |
| dikey, aynı koşular | 11 | −1.24 m | 9/11 | 0.065 |

pg'nin toplam APE'sindeki üstünlüğü dikeyden; yatayda fark yok. Bu yüzden bundan sonra ana ölçü yatay APE.

## 2. ZED IMU çerçevesi (H5)

TF, ZED IMU'sunu kameranın optik çerçevesine koyuyordu (IMU'nun +z'si base_link'in +x'ine). Kayıt üzerinde denetim
(`scripts/imu_kontrol.py`): dururken özgül kuvvetin +z'den sapması 90.2° → 1.2°; 34 U dönüşünde jiroskobun baskın ekseni
34/34 x → 34/34 z (işaret 34/34 GPS'le aynı); base_link ω_z ile GPS yön hızı korelasyonu +0.004 → +0.983.

| | tam_duz (3 koşu, eski zincir) | imu_govde (2 koşu, `ZED_IMU_GOVDE=true`) |
|---|---|---|
| hizalama eğimi zed / pg | 101° / 90° | 28° / 34° |
| yatay APE zed / pg (m) | 5.31 / 4.21 | 4.32 / 3.94 |
| dikey APE zed / pg (m) | 4.68 / 4.41 | 6.30 / 4.75 |

Başlangıç yönelimi düzeldi; yatay farklar 1 m'nin altında (2 ve 3 koşu). Kalan eğim ve dikey hata H7 (roll/pitch kısıtsız).

## 3. Yol uzaması: 1–8. PG düzeltmelerinin bisection'ı (H1)

IMU düzeltmesi açık, hız 1.0, yalnız zed ve pg; her adım bir koşu (6 koşu) ve iki başvuru koşusu. pg'nin yatay yol oranı
aynı ayarla en çok 0.005 oynuyor; zed bütün koşularda 1.012–1.013.

| Adım | Açık düzeltmeler | pg yatay yol (3B) | zed yatay yol | yatay APE zed / pg (m) | pg − zed (m) |
|---|---|---|---|---|---|
| A | yok (tez) | 1.0064 (1.0127) | 1.0122 | 4.79 / 4.65 | −0.14 |
| 2 | 4, 5, 7, 8 | 0.9721 (0.9757) | 1.0127 | 4.76 / 16.85 | +12.09 |
| 3 | 3–8 | 1.0427 (1.0473) | 1.0132 | 5.11 / 6.64 | +1.53 |
| 4 | 3, 4, 5, 7, 8 | 1.0446 (1.0477) | 1.0121 | 4.17 / 5.46 | +1.29 |
| 5 | 3 dışında hepsi | 0.9757 (0.9796) | 1.0117 | 5.19 / 12.49 | +7.31 |
| 6 | yalnız 3 | 1.0244 (1.0395) | 1.0127 | 5.03 / 10.48 | +5.46 |
| B (2 koşu) | hepsi (varsayılan) | 1.0374 / 1.0373 | 1.0131 / 1.0135 | 4.20 / 4.12, 4.43 / 3.77 | −0.09 / −0.66 |

Uzamayı 3. düzeltme (`PG_HOLE_FILL=lidar`: ZED'in ölçmediği pikseller en yakın LiDAR pikselinden başlar) yapıyor: tam ayarda
gerekli (0.976 → 1.037), 4, 5, 7, 8 açıkken yeterli (0.972 → 1.045). Etkiler toplanmıyor; tek koşular, p yok.

## 4. Mekanizma: boşluk başlangıcının sızması (H1)

PG her yinelemede yalnız LiDAR piksellerini yerine koyuyor; ZED yalnız başlangıç görüntüsü. Süzgeç, ZED'in ölçmediği
piksellerin başlangıç değerini komşu ZED-geçerli piksellere yayıyor; bunlar yayına giriyor. pg kolunun ORB noktalarının %75'i
bir ZED boşluğuna ≤ 3 px. PG'nin LiDAR etkisi yerel: |PG − ZED| / ZED medyanı LiDAR'a 0–1 px %5.2, 3–5 px %3.4, 5–10 px
%2.0; sızıntısız (maskeli) süzgeçle 10–20 px'te %0.5. Görüntüde iki LiDAR halkası arası ~18 px (kenara doğru ~29 px).

Varsayılan kapalı iki seçenek: (a) **maskeli süzgeç** (`PG_LPF_MASKELI`; süz(x·w) / süz(w), boşlukta w = 0), (b) **ZED
başlangıcı** (`PG_HOLE_FILL=zed`; en yakın geçerli ZED pikseli). 240 kare (çevrimdışı), ZED-geçerli piksellerde
|PG − ZED| / ZED medyanı (işaretli):

| Bölge | varsayılan | (a) maskeli | (b) ZED başl. | tez başlangıcı |
|---|---|---|---|---|
| hepsi | %3.8 (+0.7) | %2.1 (+0.2) | %2.2 (+0.2) | %6.0 (−2.9) |
| boşluğa 0–1 px | %7.4 (+3.0) | %2.6 (+0.4) | %2.5 (+0.5) | %18.7 (−15.8) |
| boşluğa ≤ 3 px, LiDAR'a > 10 px | %7.8 (+4.6) | %0.6 | %0.7 | %25.6 (−25.3) |
| LiDAR'a 0–1 px | %5.2 | %4.9 | %4.7 | %6.2 |
| ORB noktaları | %6.1 (+2.7) | %2.4 (+0.5) | %2.3 (+0.5) | %12.5 (−9.2) |

İki seçenek de sızıntıyı kaldırıyor, LiDAR'ın çevresindeki değişimi koruyor.

### Odometri testi: maskeli süzgeç (2 koşu)

Yalnız zed ve pg, IMU düzeltmesi açık, hız 1.0; başvuru imu_govde_1/2 (varsayılan PG, aynı kod yolu). Karar kuralı
(koşulardan önce yazıldı): pg'nin yatay yol oranı iki koşuda da ≥ 0.010 düşerse sızıntı uzamanın o kadarını açıklıyor,
< 0.005 düşerse açıklamıyor, arası belirsiz.

| Koşu | pg yatay yol (3B) | zed yatay yol | yatay APE zed / pg (m) | dikey zed / pg (m) | pg − zed yatay (m) |
|---|---|---|---|---|---|
| maskeli_1 | 1.0311 (1.0358) | 1.0111 | 4.73 / 3.51 | 6.09 / 5.78 | −1.22 |
| maskeli_2 | 1.0293 (1.0347) | 1.0129 | 4.09 / 3.79 | 6.42 / 6.38 | −0.30 |
| imu_govde_1 | 1.0374 (1.0422) | 1.0131 | 4.20 / 4.12 | 6.57 / 5.22 | −0.09 |
| imu_govde_2 | 1.0373 (1.0418) | 1.0135 | 4.43 / 3.77 | 6.04 / 4.29 | −0.66 |

Düşüş 0.0063 / 0.0080: karar kuralına göre **belirsiz** (iki koşuda da aynı yönde, gürültünün üstünde, eşiğin altında).
zed'e göre pg'nin fazlası 0.024'ten 0.016–0.020'ye iniyor (~%25). Kesin permütasyon p = 0.333 (2'ye 2'de en küçük değer).
Yatay APE farkı yorumlanmadı (pg − zed −1.22 / −0.30 ↔ −0.09 / −0.66; p = 0.667).

## 5. Derinlik doğruluğu: saklanan LiDAR halkaları (H8)

Odometri yok. Her saniyenin ilk ZED karesi (1266 kare, 6.0 milyon kaynak); halka % 4 == j saklanır (j = 0..3), PG ve öteki
yöntemler o boşluğu doldurur, saklanan noktalarla karşılaştırılır. Kaynak tekerlek odometrisiyle kamera zamanına taşındı,
örtülüler çıkarıldı. Girdi LU = 1 (tek tarama) ve LU = 10 (hattaki yoğunluk). Ana karşılaştırma **düz bölümler** (735 kare):
LiDAR'dan türeyen yöntemler kaynakla zamanlamayı ve kalibrasyonu paylaşıyor, dönüşler ZED'in aleyhine olabilirdi.

Medyan |göreli hata| [bootstrap %95], düz bölümler:

| Yöntem | LU = 1 | LU = 10 |
|---|---|---|
| ZED ham | 5.2 [5.1, 5.3] | 5.2 [5.1, 5.3] |
| PG varsayılan (1–8 açık) | 5.0 [4.9, 5.2] | 5.7 [5.5, 5.9] |
| PG tez (1–8 kapalı) | 6.4 [6.2, 6.5] | 6.0 [5.9, 6.2] |
| PG varsayılan, tez başlangıcı | 7.7 [7.5, 7.9] | 7.5 [7.2, 7.7] |
| PG (a) maskeli | 5.1 [5.0, 5.2] | 5.3 [5.1, 5.4] |
| PG (b) ZED başlangıcı | 5.0 [4.9, 5.1] | 5.3 [5.1, 5.4] |
| halkalar arası doğrusal (kapsama %67 / %88) | 3.6 [3.6, 3.7] | 5.7 [5.4, 5.9] |
| en yakın LiDAR (kapsama %100) | 13.7 [13.2, 14.2] | 8.3 [7.9, 8.7] |

ZED ve yayınlanan PG'nin kapsaması %66 (aynı pikseller). Aynı noktalarda ortalama |hata| farkı [%95]:

| Karşılaştırma | LU = 1 | LU = 10 |
|---|---|---|
| PG varsayılan − ZED | +0.11 m [+0.09, +0.13]; PG daha iyi %49.6 | +0.31 m [+0.26, +0.36]; %48.2 |
| PG varsayılan − ZED, boşluğa yakın | +0.27 m [+0.22, +0.32] | +0.61 m [+0.52, +0.72] |
| PG varsayılan − doğrusal ara | +0.04 m [+0.01, +0.07]; PG daha iyi %40.6 | −0.62 m [−0.73, −0.51]; %52.4 |
| (a) maskeli − PG varsayılan | −0.11 m [−0.13, −0.09] | −0.18 m [−0.22, −0.16] |
| (a) maskeli − (b) ZED başl. | | −0.001 m [−0.004, +0.001] |

ORB noktalarına ≤ 2 px kaynaklarda işaretli medyan sapma (düz): ZED +%0.2; PG varsayılan +%1.8 (LU = 1) / +%3.4 (LU = 10);
tez başlangıcı −%9.0 / −%4.3; (a) +%0.5 / +%2.4; (b) +%0.7 / +%2.5. Dönüşlerde (514 kare, LU = 1) ZED %4.7, PG %4.7, doğrusal
%3.6. LU = 1'de kaynakların %98'i en yakın görünür LiDAR pikseline > 10 px; LU = 10'da %31'i ≤ 3 px (çoğu eski taramalardan)
ve orada ZED %5.7 (−0.6), PG %5.7 (+3.7), doğrusal %7.3 (+4.3). LU'nun atılan diliminde (bilinen sorun 5) PG %6.1, sınırsız
LU'yla %5.3.

Sonuç: PG derinliği, saklanan LiDAR'a göre ZED'den doğru değil (LU = 1'de aynı, LU = 10'da biraz kötü) ve LU = 1'de halkalar
arası doğrusal ara değeri geçemiyor. PG'nin LiDAR etkisi birkaç piksellik; halkalar arası ~18–29 px.

## 5b. Aşama 1: kamerayla doldurulmuş PG ile tek başına LiDAR (H9)

Ana iddia: PG seyrek LiDAR'ın boşluklarını kamera derinliğiyle dolduruyor; dolu derinlik, LiDAR'ın ölçmediği yerde tek başına
LiDAR'dan daha iyi veri. Düzenek H8'inki (saklanan halkalar, odometri yok); "tek başına LiDAR" = en yakın LiDAR pikseli.
Kaydın ilk yarısında değişken seçildi (önceden yazılmış kural), ikinci yarıda bir kez sınandı. Doğrusal ara değer ve ZED yalnız
başvuru. Son değişken: LU = 1 sınırsız + maskeli süzgeç + `PG_ZED_AGIRLIK=0.25` + 5 yineleme (11 ms / kare).

Düz bölümler, her 4. halka, medyan |göreli hata| [%95] ve ortalama |hata|:

| Satır | Geliştirme (642 kare) | Sınama (631 kare) |
|---|---|---|
| tek başına LiDAR (en yakın), LU = 1 | %11.98 [11.02, 12.82]; 2.97 m | %11.33 [10.77, 11.83]; 1.62 m |
| PG son değişken | %5.11 [4.95, 5.31]; 0.543 m | %5.07 [4.91, 5.24]; 0.519 m |
| PG bugünkü hat (LU = 10, V0) | %5.87 [5.53, 6.25]; 0.983 m | %5.45 [5.25, 5.66]; 0.721 m |
| ZED (başvuru) | %5.16 [4.99, 5.36]; 0.543 m | %5.14 [4.97, 5.31]; 0.521 m |
| doğrusal ara (başvuru; kapsama %76–78) | %3.70 | %3.57 |

| Eşleştirilmiş (aynı noktalar), ortalama |hata| farkı | Geliştirme | Sınama |
|---|---|---|
| PG son − tek başına LiDAR (düz) | −1.44 m [−1.79, −1.10]; PG iyi %65 | −0.66 m [−0.72, −0.59]; %65.5 |
| aynı, dönüşler | | −0.58 m [−0.65, −0.52] |
| aynı, tek halka düzeni | | −0.59 m [−0.70, −0.45] |
| PG son − bugünkü hat | | −0.20 m [−0.23, −0.17] |
| PG son − ZED | | −0.003 m [−0.004, −0.002] |

Kapsama: PG %64–69 (ZED-geçerli ∪ LiDAR), tek başına LiDAR %100. ORB (RTAB-Map gibi derinlik maskesiyle) kare başına nokta: seyrek
LiDAR (LU = 1) ~110, PG ~1710; maskesiz noktaların derinliği geçerli payı %0.9 ile %5.6–6.0. Değişken adımları (geliştirme,
eşleştirilmiş ortalama |hata|): LU = 1 −0.169 m; α = 0.25 −0.009 m; rehberli süzgeç +0.001…+0.015 m (eklenmedi); 5 yineleme
−0.0005 m. Görünür LiDAR'a 10–20 px: LiDAR %18.3, PG %6.6, ZED %6.8. Sonuç: PG, LiDAR'ın ölçmediği yerde tek başına LiDAR'dan
belirgin iyi; bu noktalarda PG'nin değeri ZED'e çok yakın, yani kazanç kameranın ölçümünden geliyor.

Makale metni için (ölçüm: `scripts/pg_harness/lidar_pikseli.py`, bütün kayıt, her 4 s'de bir kare, 318 kare):
- PG'nin kapsaması saklanan halka noktalarında %69 (sınama yarısı, düz): ZED'in ölçmediği pikseller yayınlanmaz (girdi
  LiDAR pikselleri dışında), bu yüzden kapsama ZED'inkiyle aynı.
- Girdi LiDAR piksellerinde yayınlanan PG, LiDAR'a piksellerin %99.97'sinde (LU = 1) / %99.92'sinde (LU = 10) tam eşit
  (PG_FINAL_FORCE). Kalan piksellerin hepsinde |ZED − LiDAR| > 50 m: tezin tutarlılık eşiği (PG_DIFF_MAX) o LiDAR noktasını
  PG'nin girdisinden atıyor.
- Aynı piksellerde (ZED-geçerli) ZED LiDAR'dan medyan |ZED − LiDAR|/LiDAR %6.3 ayrılıyor (LU = 1, en yeni tarama; düz
  %6.4); LU = 10'da %8.2 (düz %7.9; ZED'e bölünce düz %7.8). LU = 10'daki fazlalığın bir kısmı birikimin kendisinden
  (eski taramalar tekerlek odometrisiyle taşınıyor). İşaretli medyan (ZED − LiDAR)/LiDAR +%1.1 (LU = 1), +%1.4 (LU = 10).
  Önceki ölçüm (240 kare, varsayılan LU = 10, |PG − ZED|/ZED LiDAR piksellerinde) %7.84.

## 5c. Aşama 2: aynı görsel odometri, yalnız derinlik kaynağı farklı (H9, H10)

Aynı RTAB-Map `rgbd_odometry` ayarı (F2F, ORB, en çok 2000 öznitelik, en az 10 inlier, Vis/DepthAsMask varsayılan açık,
`Odom/ResetCountdown=0`), IMU düzeltmesi açık, hız 1.0. Beş kol aynı koşuda (eşli); 6 koşu. Kuru başlatmada ve 6 koşunun her
tam dakikasında kare düşmesi yok. Plan koşulardan önce yazıldı (`results/faz2/plan.md`); özet `scripts/faz2_ozet.py`.

| Kol | Derinlik | İz kaybı (6 koşu) | Derinliği geçerli nokta / kare | Inlier / kare | Yatay APE (m) | Yatay yol oranı | Yön payı (m) |
|---|---|---|---|---|---|---|---|
| a `seyrek1` | yalnız LiDAR pikselleri, LU = 1 | 6/6, 6.7 s / 0.12 m'de | 83 | 15.6 | – | – | – |
| b `seyrek10` | yalnız LiDAR pikselleri, LU = 10 sınırsız | 6/6, 46.2 s / 44.4 m'de | 740 | 65.0 | – | – | – |
| c `pg_son` | Aşama 1'in son PG değişkeni | 0/6 | 1714 | 192.2 | 5.35 [4.90, 5.91] | 1.018 | 5.53 |
| d `zed` | ham ZED (son başvuru) | 0/6 | 1713 | 193.5 | 4.58 [4.04, 5.00] | 1.013 | 4.88 |
| e `pg` | bugünkü varsayılan PG (LU = 10) | 0/6 | 1719 | 177.5 | 3.54 [3.20, 3.80] | 1.037 | 2.16 |

Nokta ve inlier çöküşten önceki karelerde (a, b) ya da bütün kayıtta (c, d, e). APE, yol oranı, yön payı 6 koşu ortalaması
[en az, en çok]; yön payı: yalnız yön hataları uygulanmış yapay yörüngenin yatay APE'si.

| Eşli (A − B), 6 koşu | Yatay APE (m) | \|yol oranı − 1\| | Yön payı (m) | İşaret / permütasyon p |
|---|---|---|---|---|
| c − e (Aşama 1 taşınıyor mu) | +1.81 [+1.11, +2.33] (e 6/6 iyi) | −0.019 (c 6/6 iyi) | +3.36 (e 6/6 iyi) | 0.031 / 0.031 |
| c − d (son başvuru) | +0.77 [+0.02, +1.55] (d 6/6 iyi) | +0.006 (d 6/6 iyi) | +0.65 (d 5/6 iyi) | APE, oran 0.031; yön 0.22 / 0.062 |
| e − d | −1.04 [−1.80, −0.30] (e 6/6 iyi) | +0.025 (d 6/6 iyi) | −2.72 (e 6/6 iyi) | 0.031 / 0.031 |

b çökene kadar (44 m, bütün kollar izde): yatay APE b 0.279, c 0.287, d 0.264, e 0.756 m; yol oranı 1.013 / 1.014 / 1.012 /
1.054. Kaydın ilk 46 s'si koşudan koşuya neredeyse aynı tekrarlanıyor (çöküş zamanları birebir aynı); bu bölümde 6 koşu
bağımsız tekrar değil, tek gözlem gibi okunmalı.

Bulgular:
- Ana iddia, odometri düzeyinde: aynı görsel odometri yalnız LiDAR derinliğiyle izi sürdüremiyor (LU = 1 robot hareket etmeden,
  LU = 10 44 m sonra; 6/6); PG ile bütün kayıt (1287 s) boyunca sürüyor. Kazanç kapsamadan: derinliği geçerli nokta 83 / 740
  ile 1714, inlier 16 / 65 ile 192. İz sürdükçe seyrek10'un doğruluğu PG ve ZED'inkiyle aynı (fark 7 mm).
- Aşama 1'in iyileştirmeleri yol uzunluğuna taşınıyor (|oran − 1| 0.037 → 0.018; ZED 0.013), yatay APE'ye taşınmıyor:
  varsayılan pg'nin APE'si 1.81 m daha küçük. Fark yön hatasından: pg'nin parça başına yön hataları en büyük (mutlak kayma 8.5
  °/100 m; zed 6.2, pg_son 6.5) ama birbirini götürüyor (net 0.5; zed 0.9, pg_son 1.4). pg dönüşleri %0.8 eksik ölçüyor (dönüş
  oranı 0.992); zed ve pg_son dönüş büyüklüğünü doğru ölçüp (1.000–1.003) dönüşlerde saat yönü tersine net +2.6 / +2.9
  °/100 m kayma biriktiriyor. Dikey APE: pg_son 3.70, zed 6.26, pg 4.52 m.
- pg_son ZED'e yakın ama 6/6 biraz geride (APE +0.77 m, yol oranı +0.006). Nokta ve inlier sayıları aynı (1714 / 1713; 192 /
  194). LiDAR piksellerinde PG = LiDAR (ZED'den medyan %6.3 farklı) ve çevresindeki birkaç piksel dışında PG ZED'le aynı.
- Sınırlılık: Vis/DepthAsMask öznitelikleri yalnız derinliği geçerli piksellerde arıyor; seyrek LiDAR için özniteliği her yerde
  arayıp derinliği yalnız LiDAR pikselinde kullanan bir görsel odometri denenmedi. ICP kollarında PG dolgusu zararlı (bölüm 6).

## 6. ICP kolları

| Karşılaştırma (aynı koşu içinde, yatay APE) | n | ortalama fark | daha iyi | işaret p |
|---|---|---|---|---|
| pg_derinlik − lidar | 11 | +3.94 m | pg_derinlik 1/11 | 0.012 |
| lidar − pg (görsel) | 11 | +4.27 m | lidar 0/11 | 0.001 |
| pg_derinlik − pg (görsel) | 11 | +8.21 m | pg_derinlik 0/11 | 0.001 |
| eslesme (ham tarama + PG dolgusu) − eslesme_kontrol | 2 | +4.80 m | eslesme 0/2 | 0.500 |

lidar kolu aynı taramalarla deterministik: yatay 8.25 m (3B 9.087 m, 12 758 tarama). Hatası neredeyse tamamen dönüşlerin
yönünden: U dönüşleri ortalama 3.1° eksik, işaret dönüş yönüyle değişiyor (sol −2.0°, sağ +4.3°; H4). `ODOM_3DOF`
(`Reg/Force3DoF`): lidar 7.71 m (aynı 12 758 tarama, deterministik: −0.54 m, tek bag), pg_derinlik 13.56 / 13.04 m (6DoF 11.47,
tek denetim); görsel kollar 3DoF'ta ilk ~9 s'de izini kaybediyor (2/2), görsel kollar için durduruldu.

Sınırlılık: PG dolgusu ICP'yi kötüleştiriyor (pg_derinlik − lidar +3.94 m, 1/11, p = 0.012; ham tarama + PG dolgusu − kontrol
+4.80 m, 2/2). ICP kolları için yeni iş yapılmadı.

## 7. Hipotezlerin son durumu

| # | Hipotez | Son durum |
|---|---|---|
| H1 | ZED'in ölçmediği kenar piksellerindeki bilgisiz derinlik öznitelik derinliğini ve yol uzunluğunu saptırıyor | derinlikte **destekleniyor** (240 kare, H8); odometride **belirsiz** (sızıntıyı kesmek pg'nin yolunu 2/2 koşuda 0.006–0.008 kısaltıyor, eşik 0.010) |
| H2a | LU'nun tekerlek odometrisiyle biriktirmesi PG'ye hata taşıyor | **destekleniyor** (H8: LU = 10'da görünür LiDAR'ın yakınında PG +%3.7, doğrusal +%4.3, ZED −%0.6; doğrusal ara değer %3.6 → %5.7) |
| H2b | Kamera–LiDAR zaman farkı | desteklenmedi |
| H2c | Derinlik süreksizliklerinde hayalet yüzeyler | açık |
| H3 | Yumuşak yüzeyler ICP'yi kısaltıyor | açık |
| H4 | ICP'nin dönüş hatası tarama içi dönmeden (deskew yok) | kısmen destekleniyor |
| H5 | ZED IMU çerçevesi yanlış | **destekleniyor** (düzeltildi, `ZED_IMU_GOVDE`) |
| H6 | Dış kalibrasyon hatası yön sapması yapıyor | açık |
| H7 | Görsel odometride roll/pitch kısıtsız | beklemede (ODOM_3DOF görsel kollarda iz kaybı; F2M + yerçekimi bekliyor) |
| H8 | PG derinliği ZED'den doğru | **reddedildi** (saklanan LiDAR'a göre; LU = 1'de doğrusal ara değeri de geçemiyor) |
| H9 | PG'nin kamerayla doldurduğu derinlik, LiDAR'ın ölçmediği yerde tek başına LiDAR'dan doğru | **destekleniyor** (derinlik: çevrimdışı, iki yarıda; odometri: yalnız LiDAR derinliğiyle aynı görsel odometri izi sürdüremiyor, 6/6) |
| H10 | Aşama 1'in iyileştirmeleri odometriye taşınır | **kısmen**: yol uzunluğunda evet (0.037 → 0.018, 6/6), yatay APE'de hayır (+1.81 m, 6/6; yön hatalarının götürüşmesi) |
| T7 | Koşudan koşuya oynama | açık |

## 8. Açık işler (gelecek çalışma)

- **Deskew (H4, T5):** ICP'nin hatası dönüşlerde; taramalarda nokta zamanı yok. IMU'yla tarama içi dönme düzeltmesi
  (aday Microstrain GX5) ve sonra dönüş yönü testinin yinelenmesi.
- **LU birikimi (H2a):** LU = 10'da eski taramalar şimdiki taramadan ~%4 uzak görünüyor. Tekerlek odometrisiyle hareket
  telafisinin ve tarama zaman damgasının doğrulanması; LU = 1 ile hat koşusu (E3).
- **F2M + yerçekimi (H7):** `ODOM_F2M_YERCEKIMI` hazır, beklemede (yatay APE dikey kaymayı zaten dışarıda bırakıyor).
- **LU kör dilimi odometride:** `LU_MAX_NOKTA=32000` hazır, hatla koşulmadı (derinlikte etkisi: atılan dilimde %6.1 → %5.3).
- Koşudan koşuya oynamanın kaynağı (T7) ve dış kalibrasyonun veriyle denetimi (H6).
- **Seyrek LiDAR için başka görsel odometri:** özniteliği her yerde arayıp derinliği yalnız LiDAR pikselinde kullanan bir
  yöntem (Vis/DepthAsMask kapalı ya da LiDAR'ı ölçek için kullanan yöntemler) denenmedi (bölüm 5c).
- **Dönüşlerdeki net yön kayması (H10):** zed ve pg_son dönüşlerde saat yönü tersine +2.6 / +2.9 °/100 m biriktiriyor;
  varsayılan pg'nin düşük APE'si bunun dönüşleri eksik ölçmesiyle götürülmesinden. Kaynağı açık.
