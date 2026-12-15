# Sonuç özeti: CitrusFarm'da PG derinlik füzyonu ve odometri (2026-12-15)

Dal `hipotez-testleri`. Tezin sonuçlar bölümü için kısa özet; ayrıntılar ve bütün koşular `docs/hipotez_durumu.md`'de.

## Ana sonuçlar

- **Ana iddia, odometri düzeyinde.**
  - Aynı RTAB-Map görsel odometrisi yalnız seyrek LiDAR derinliğiyle izi sürdüremiyor. LU = 1'de 6.7 s'de, LU = 10'da
    (nokta sınırı yok) 46 s / 44 m'de çöküyor (6/6 koşu).
  - PG derinliğiyle bütün diziyi (1287 s, 1.5 km) tamamlıyor.
  - İkisi birlikte izdeyken (ilk 44 m) doğrulukları aynı: yatay APE 0.279 / 0.287 m, fark 7 mm.
  - Kazanç doğrulukta değil kapsamada: derinliği geçerli ORB noktası 740 → 1714, inlier 65 → 192 / kare (bölüm 5c).
- **Yeni ve varsayılan PG.**
  - Aşama 1'in değişkeni (pg_son) varsayılan PG'nin yol uzamasını gideriyor: |yatay yol oranı − 1| 0.037 → 0.018 (6/6).
  - Ama yatay APE'si daha büyük: 5.35 m'ye karşı 3.54 m (6/6).
  - Fark yön hatasının birikiminden:
    - pg_son, ZED gibi, U dönüşlerinde saat yönünün tersine ortalama +0.45° fazla dönüyor; bunun çoğu sol dönüşlerde. 34
      dönüşte bu +15–17°'ye birikiyor.
    - Varsayılan PG'de bu sapma yok. Onun dönüş hatası iki yönde simetrik ve bu rotada (sağ–sol sırayla) kendini götürüyor
      (bölüm 5d).
- **Yön hatası, 01_13B'de (karar, 2026-12-14).**
  - Varsayılan PG'nin (e) APE üstünlüğü, sağ–sol sırayla dönülen bu rotada sol ve sağ dönüş hatalarının birbirini
    götürmesinden geliyor.
  - pg_son (c) ve ZED (d) sol U dönüşlerinde ~1° fazla dönüyor; bu dönüşlerin hepsi tarlanın aynı ucunda.
  - Bu kayma jiroskop sapması değil.
  - Genellik 04_13D'de (art arda aynı yönde dönüşler) sınanacak.
- **Genelleme, 04_13D (2026-12-15; bölüm 5f).**
  - Son PG LU = 10 tekerlek (pg_teker) yatay APE'de ZED'den yine iyi: 4.52 / 5.83 m (6/6 koşu). ZED 36, pg_teker 4 kez
    sıfırlanıyor; ortak sıfırlamasız 10 m bölümlerde RPE ötelemesi pg_teker'de biraz daha kötü (+0.10 puan), yönü biraz daha iyi.
  - 01'deki sol U fazlası 04'te yok. Varsayılan PG 04'te ZED'den kötü (+1.38 m).
  - LU = 10 kollarında düzlerde −6…−9 °/100 m saat yönünde kayma; LU = 1 ve ZED'de yok. Tekerlek aktarımının yaw ve
    görüntü hatası 01'de daha büyük olduğu için bunu açıklamıyor (bölüm 5h).
- **Dayanıklılık (bölüm 5g).** 04'te LU = 10 kolları 4, ZED 36, LU = 1 31 kez iz kaybediyor. LU = 10, ZED'in düştüğü
  karelerde 59 inlier tutuyor (LU = 1: 16); sarsıntılı karelerin genelinde ZED'den az inlier'ı var.
- **Sınırlılık: iki dizi.**
  - Odometri sonuçlarının çoğu 01_13B_Jackal'da; 04_13D'de 6 koşu (bölüm 5f).
  - Koşular aynı kaydı yeniden oynatıyor; bağımsız rota tekrarı değiller (aynı dönüşün hatası koşular arasında r 0.93–0.96).
  - Bu dizide dönüş yönü tarla ucuyla tam örtüşüyor: sol U dönüşleri hep bir uçta, sağlar öbüründe.
  - Dönüş sapmasındaki fark, dönüşler arası saçılmaya göre (34 U + 2 küçük dönüş) pg_son − varsayılan PG için 1.7, ZED −
    varsayılan PG için 1.5 standart hata.
  - Genelleme için başka dizi gerekiyor (bölüm 8).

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

## 5d. Yön hatasının ayrıştırılması (H10; yeni koşu yok)

Kapsam: Aşama 2'nin 6 koşusu; kollar c (pg_son), d (zed), e (pg).

Yöntem:
- Betik `scripts/yon_ayristir.py`. Bölümler bolum_degerlendir.py'ninki; yeniden hesaplanan bölüm değerleri bolum_listesi.csv
  ile birebir denetlenir. Çıktı `results/faz2/yon_ayristir.txt`.
- dphi: bölüm boyunca biriken yön hatası (+: saat yönü tersi).
- Model: U ve küçük dönüşlerde dphi = s·Γ + b (Γ: GPS'in dönüşü).
  - s: ölçek hatası; dönüş yönüne göre işaret değiştirir.
  - b: dönüş başına, yönden bağımsız sapma.

Rota:
- 34 U dönüşü, kesin sırayla sağ–sol (17/17; art arda aynı yön hiç yok). Net dönüş ≈ 0.
- Sol U dönüşlerinin hepsi tarlanın bir ucunda, sağların hepsi öbür ucunda.

| Kol | Sol U, ort. dphi | Sağ U, ort. dphi | s (%) | b (°/dönüş) | Σ sol U | Σ sağ U | Σ düz | Toplam |
|---|---|---|---|---|---|---|---|---|
| c pg_son | +1.02° | +0.04° | +0.26 | +0.48 | +17.4° | +0.7° | +4.6° | +21.8° |
| d zed | +0.90° | +0.05° | +0.22 | +0.42 | +15.2° | +0.8° | −1.9° | +13.3° |
| e pg | −0.43° | +0.59° | −0.28 | +0.05 | −7.2° | +10.0° | +6.1° | +7.9° |

Değerler 6 koşunun ortalaması.

Karşı-olgusal yön payı: yalnız seçilen yön hataları uygulanmış yapay yörüngenin yatay APE'si (m).

| Kol | Hepsi | b çıkarılınca | Yalnız b | Yalnız düzler |
|---|---|---|---|---|
| c pg_son | 5.53 | 2.93 | 2.87 | 3.07 |
| d zed | 4.88 | 2.68 | 2.54 | 2.94 |
| e pg | 2.16 | 2.04 | 0.43 | 2.40 |

Bulgular:
- **e'nin hataları neden götürüşüyor:**
  - e'nin U dönüşü hatası simetrik eksik ölçme: sol −0.43°, sağ +0.59° (s −%0.28, b ≈ 0).
  - Dönüşler sırayla yön değiştirdiği için her çift birbirini götürüyor. Bu bileşenin birikimi −0.2…+0.6° arasında kalıyor.
  - e'nin düzlerdeki parça başına hataları en büyük (mutlak 8.3 °/100 m; c 5.7, d 5.9), ama yön payına katkısı en küçük:
    yalnız düzlerle yön payı e 2.40, c 3.07, d 2.94 m (net düz kayması e +0.67, c +0.50, d −0.21 °/100 m).
  - Bütün kollarda ardışık bölümlerin kalanları ters ilişkili (r −0.24…−0.31): hatanın bir kısmı sonraki bölümde geri dönüyor.
    Bu e'ye özgü değil.
- **c ve d neden biriktiriyor:**
  - Modelde her U dönüşüne yönden bağımsız bir saat yönü tersi sapma düşüyor: b +0.48 / +0.42°.
  - Bu sapma küçük bir ölçek fazlasıyla (s +%0.26 / +%0.22) birleşince hata neredeyse yalnız sol dönüşlerde görünüyor: sol
    +1.0 / +0.9°, sağ ≈ 0.
  - 34 dönüşte +15–17°'ye birikiyor.
  - Yalnız b çıkarılınca yön payı c'de 5.53 → 2.93, d'de 4.88 → 2.68 m oluyor (e'de 2.16 → 2.04).
  - Yani e'nin yön payındaki üstünlüğünün çoğu, bu bileşenin e'de olmamasından.
- **c ile d aynı:**
  - b farkı +0.06°/dönüş (koşu içinde SE 0.14; 4/6 koşu).
  - Aynı dönüşte dphi korelasyonu r = 0.82; sol/sağ düzeni aynı.
  - c'nin d'den fazlası çoğunlukla düzlerden: +0.7 °/100 m (5/6, anlamlı değil).
- **ZED jiroskobu:**
  - z sapması (base_link), üç kestirim:
    - dururken −0.038 °/s (yalnız 2 aralık, 12 s);
    - düzlerde, GPS'e göre −0.029 ± 0.028 °/s (36 bölüm, 691 s);
    - bütün kayıtta, GPS'e göre −0.053 °/s.
  - SDK yöneliminin dururken yaw kayması −0.034 °/s.
  - Hepsi saat yönünde. Tümlevlenseydi U dönüşü başına −0.43° verirdi; bu, gözlenen sapmanın ters işaretlisi.
  - Dönüş kalanları dönüş süresiyle artmıyor (r −0.03…+0.09).
  - RTAB-Map F2F, IMU'yu yalnız dönme tahmini (guess) için kullanıyor (0.23.14, Odometry.cpp). e aynı IMU'yu alıyor ama
    sapması yok.
  - Sonuç: saat yönü tersi kayma jiroskop sapmasıyla açıklanmıyor.
- **Kare başına inlier:** c ve d'de sol U dönüşlerinde sağdakinden 6–7 az (%3); e'de 1.6 az.
- **Sistematik mi, rastlantı mı:**
  - Yeniden oynatmalarda tekrarlanıyor (6/6; aynı dönüşün hatası koşular arasında r 0.93–0.96). Yani koşudan koşuya gürültü
    değil.
  - Koşu içindeki 36 ayrı dönüşe göre (34 U + 2 küçük) c ve d'nin b'si sıfırdan ~2 SE uzak; e ile farkı 1.7 (c) ve 1.5 (d)
    SE.
  - e'nin kendi dönüş hatasının götürüşmesi bu rotada deterministik (dönüşler sırayla). Art arda aynı yönde dönülen bir rotada
    birikir.
  - Sol dönüşler hep aynı uçta. Bu yüzden c ve d'nin hatası dönüş yönünün değil, o ucun sahnesinin özelliği olabilir.
  - Yorum: Bu dizide e'nin APE üstünlüğü tekrarlanabilir ve kaynağı belli: c ve d'deki dönüş başına sapmanın e'de olmaması.
    Genel bir özellik olduğu gösterilmedi.

## 5e. LU aktarımı: tekerlek odometrisi yerine EKF (H2a; çevrimdışı, odometri koşusu yok)

Soru: LU = 10, düzlerde bile LU = 1'den kötü. Taramaları tekerlek odometrisi yerine görsel odometri ağırlıklı bir EKF ile
taşımak birikimi yeniden yararlı kılar mı?

Plan koşulardan önce yazıldı: `results/lu_ekf/plan.md`. Betikler `scripts/lu_ekf/`; düzenek seçenekleri `faz1.py`'de
(varsayılan kapalı).

Tekerlek odometrisinin sorunları (ölçüm, `gurultu.py`):
- **İleri yol:** GPS'e göre 1 s'lik pencerelerde %12.5 uzun (VO %1.9).
- **Roll/pitch:** görmüyor (2B). Düzlerde 1 s'de jiroskoptan:

  | | medyan | p90 |
  |---|---|---|
  | pitch değişimi | 0.83° (7.6 px) | 2.5° (22.9 px) |
  | roll değişimi | 0.59° (görüntü kenarında 6.6 px) | 1.8° (19.7 px) |

  - Görüntüdeki kayma derinlikten neredeyse bağımsız: dönme merkezi kamerada olmadığı için gelen ek terim 10 m'de bile
    < 0.7 px.
  - Metrik kayma (pitch, medyan / p90): 10 m'de 15 / 44 cm, 20 m'de 29 / 87 cm.
  - Halka aralığı 18 px.

EKF:
- **Paket:** robot_localization 3.5.5 ekf_node (konteynerde kurulu). Tam 3B.
- **Girdiler:**
  - ZED kolunun VO'su (faz2_3): diferansiyel modda, 6 serbestlik. Twist değil, çünkü RTAB-Map'in twist'i kendi poz
    artışlarıyla tutmuyor (roll/yaw'da kare başına sd 0.66°).
  - Tekerlek: yalnız ileri hız.
  - Jiroskop: açısal hızlar, sabit sapma çıkarılarak.
- **Kovaryanslar ölçülen gürültüden.** VO'nun kare başına dönme titreşimi (pitch 0.9°) düzeltilecek pitch değişimi kadar
  büyük; bu yüzden kısa vadeli dönmeyi jiroskop belirliyor.
- **Tarama:** doğrusal hız için VO saniye başına tekerlekten k = 10 / 100 / 1000 kat kesin. Pozlar elle ortalanmadı.
- **VO kaybı:** ZED kolunda yok (yalnız ilk kare boş, en uzun boşluk 0.2 s). EKF'nin yalnız tekerlek + IMU ile sürdüğü
  süre ~0.

GPS-RTK doğrulaması (faz2_3):

| Kaynak | Yatay APE (m) | Dikey APE (m) | Yatay yol oranı | U dönüşü medyan \|yön hatası\| | 1 s'de jiroskoba göre pitch sd |
|---|---|---|---|---|---|
| ZED VO | 4.73 | 6.49 | 1.012 | 0.7° | 0.99° |
| EKF k = 10 | 9.93 | 2.06 | 1.026 | 1.2° | 0.17° |
| EKF k = 100 | 9.63 | 2.44 | 1.016 | 1.2° | 0.24° |
| EKF k = 1000 | 9.55 | 2.04 | 1.016 | 1.2° | 0.15° |
| tekerlek | (hizalama aynada) | – | 1.122 | – | 2.32° (roll/pitch yok) |

- EKF'nin uzun vadeli yatay APE'si VO'dan kötü: jiroskop dönüşleri ~%1 az ölçüyor ve durum vektöründe sapma yok.
- LU için önemli olan kısa vadeli dönme jiroskopla örtüşüyor.
- Üç ayar da önceden yazılan akıl sağlığı eşiğini geçti.

Aşama 1 düzeneği, son PG ayarı, saklanan halkalar, ana düzen, düz bölümler. Fark: aynı noktalarda LU = 1'e göre ortalama
|hata| farkı [%95].

| Girdi | Geliştirme: medyan, fark | Sınama: medyan, fark | Sınama: PG − ZED | ≤ 3 px sapma PG / doğrusal |
|---|---|---|---|---|
| LU = 1 (bugünkü son PG) | %5.11 | %5.08 | −0.003 m | — |
| LU = 10 tekerlek (sınırsız) | %5.16, +0.068 [+0.052, +0.084] | %5.01, +0.029 [+0.019, +0.042] | +0.025 m | +%1.3 / +%4.0 |
| LU = 10 EKF (k = 10) | %4.72, +0.030 [+0.015, +0.046] | %4.60, −0.024 [−0.036, −0.013] | −0.027 [−0.039, −0.016] m | +%0.4 / −%0.7 |
| LU = 10 VO | %4.87, +0.053 | — | — | +%0.8 / +%0.1 (geliştirme) |
| LU = 3 tekerlek | %5.09, +0.013 | %5.03, +0.006 [+0.003, +0.010] | +0.003 m | +%0.7 / +%12.2 |
| LU = 5 tekerlek | %5.11, +0.029 | — | — | — |

Bulgular:
- **Hata aktarımdan:** tekerlek aktarımı görünür LiDAR'ın yakınında sapma yapıyor; EKF bunu kaldırıyor (H2a destekleniyor).
  - PG sapması +%1.3 → +%0.4; doğrusal ara değer +%4.0 → −%0.7.
  - Gökyüzüne düşen LiDAR pikseli %3.0 → %2.1 (LU = 1 %1.7).
- **EKF aktarımı medyanı bütün yarılarda düşürüyor:**
  - düzler %5.1 → %4.6–4.7;
  - noktaların %72–76'sında LU = 1'den iyi;
  - EKF ayarları aralarında farksız.
- **Ortalama |hata| tutarsız:**
  - Sınamada EKF LU = 1'den ve ZED'den iyi (önceden yazılan kural sağlandı); dönüşlerde de −0.011 m [−0.022, −0.001].
  - Geliştirmede kötü (+0.030 m). Fazlanın çoğu 4–8 m'deki noktalardan (ağaç tepeleri). Bu, büyük olasılıkla eski
    taramaların başka bakış açısından gördüğü yaprak derinliklerinden; sınanmadı.
- **Yorum:** EKF, birikimi tekerlekle yapılandan açıkça iyi kılıyor ve tipik noktada LU = 1'i geçiyor. Kuyrukta sonuç
  sahneye bağlı.

Hat koşuları (6 tam koşu, öteki her şey Aşama 2 ayarı; `results/lu_ekf/kos.sh`, özet `scripts/lu_ekf/hat_ozet.py` →
`results/lu_ekf/hat_ozet6.txt`):
- lu_ekf_1–3 (2026-12-14): `GORSEL_DENEY="pg_son pg_ekf"`. lu_ekf_4–6 (2026-12-15): `"pg_son pg_ekf pg_teker"`.
- `pg_ekf`: `pg_son`'un PG ayarı, LU = 10, taramalar canlı EKF ile taşınır (`config/citrusfarm_ekf_lu.yaml`, çevrimdışı
  denemenin k = 10 ayarı, ek olarak `smooth_lagged_data`).
- `pg_teker`: `pg_ekf`'nin eşi, taramalar tekerlekle taşınır. LU = 10'un etkisini EKF'ninkinden ayırır.
- Kare düşmesi yok (zed'de üç dakikada 598 kare, eşik 599). EKF ~50 Hz yayınladı.

| Kol | Yatay APE ort. [en az, en çok] (m) | Yol oranı | Yön payı (m) | n |
|---|---|---|---|---|
| zed | 4.60 [3.85, 5.00] | 1.012 | 4.94 | 6 |
| pg (ana hat: varsayılan PG, LU = 10 tekerlek) | 3.81 [3.53, 4.31] | 1.037 | 2.44 | 6 |
| pg_son (son PG, LU = 1) | 5.51 [4.85, 6.65] | 1.019 | 5.58 | 6 |
| pg_ekf (son PG, LU = 10 EKF) | 4.03 [3.38, 4.99] | 1.022 | 4.29 | 6 |
| pg_teker (son PG, LU = 10 tekerlek) | 3.67 [3.29, 4.03] | 1.025 | 3.54 | 3 |
| EKF'nin kendi yörüngesi | 9.94 [9.85, 10.04] | 1.026 | 8.39 | 6 |

Eşli farklar, yatay APE (koşu başına; işaret / permütasyon p):

| Fark | Koşular | Ort. | A küçük | p |
|---|---|---|---|---|
| pg_ekf − zed | +0.00, −1.61, −1.08, −0.01, +0.76, −1.49 | −0.57 | 4/6 | 0.69 / 0.19 |
| pg_ekf − pg_son | −1.48, −1.49, −1.94, +0.14, −0.89, −3.22 | −1.48 | 5/6 | 0.22 / 0.06 |
| pg_ekf − pg_teker | +1.31, +0.77, +0.14 | +0.74 | 0/3 | 0.25 / 0.25 |
| pg_teker − pg_son | −1.17, −1.66, −3.36 | −2.06 | 3/3 | 0.25 / 0.25 |

- **Ayrıştırma:** LU = 1'e göre kazancın tamamı LU = 10'un kendisinden geliyor. Eşli 3 koşuda pg_teker − pg_son −2.06 m.
  EKF aktarımı üstüne kazanç eklemiyor: pg_ekf − pg_teker +0.74 m, 0/3; 1 m'nin altında ve n = 3, işareti yorumlanmıyor.
- pg_ekf'nin ilk 3 koşudaki üstünlüğü (3.65 m) sonraki 3 koşuda tekrarlanmadı (4.99, 4.79, 3.43).
- **Yol oranı:** EKF tekerleğe göre biraz düzeltiyor (−0.003, 3/3). Hiçbiri zed'e yetişmiyor.
- **Yön payı:** pg ana hat en iyi (6/6 pg_ekf'den küçük, p = 0.031). pg_teker pg_ekf'den küçük (3/3).
- **Çevrimdışı sonuçla ilişki:** EKF derinlikte görünür LiDAR yakınındaki sapmayı kaldırdı ve medyanı düşürdü, ama bu
  odometride tekerlekle taşımaya göre APE kazancına dönüşmedi.

## 5f. Genelleme: 04_13D_Jackal (art arda aynı yönde dönüşler; 2026-12-15)

Dizi: 769 s, 880 m yatay yol. 15 U dönüşü (7 sol, 8 sağ), sıra RRRRRRRLLLLLLLR; 14 ardışık çiftin 12'si aynı yönde (01'de
0/33). 8 küçük dönüş; net −359°. Dönüş yönü tarla ucuyla örtüşmüyor (sağ U +5 / −3, sol U −5 / +2 uçta). Dönüş/düz ayrımı
GPS'ten (`PG_BOLUM_GPS`; 01'de varsayılan ayrımı %99.2 aynı veriyor). 8 konu 01'deki gibi çevrildi (`citrusfarm_cevir.sh`
3. bağımsız değişken).

### Aşama 1 derinlik (çevrimdışı, bütün dizi, 771 kare: düz 468, dönüş 297; ana düzen)

| Satır | Düz: medyan \|göreli\|, ort. \|hata\| | Dönüş |
|---|---|---|
| tek başına LiDAR (LU = 1, nn) | %15.8, 1.291 m | %16.2, 1.399 m |
| son PG, LU = 1 | %9.6, 1.007 m | %10.9, 1.554 m |
| son PG, LU = 10 tekerlek | %9.4, 0.989 m | %10.8, 1.472 m |
| varsayılan PG | %10.2, 1.045 m | %11.7, 1.394 m |
| ZED | %9.7, 1.008 m | %11.0, 1.557 m |

- Eşli (ort. \|hata\|, düz / dönüş): son PG LU = 10 − ZED −0.032 [−0.065, −0.000] / −0.084 [−0.131, −0.034] m; LU = 10 −
  LU = 1 −0.030 [−0.063, +0.002] / −0.080 [−0.127, −0.031]; son PG LU = 1 − LiDAR +0.011 [−0.095, +0.129] / +0.389
  [+0.259, +0.528].
- ZED, saklanan LiDAR'a göre +%5.4 sapmalı (01'de +%1.3); 0–12 m'nin her kutusunda +%4–6. PG bunu taşıyor.

### ZED ölçek düzeltmesi (`pg_zed_olcek`, varsayılan kapalı; çevrimdışı, 04 ve 01 bütün dizi)

- Her karede ZED, PG'den önce girdi LiDAR piksellerine uydurulur: tek (LiDAR/ZED oranının medyanı) ya da kutu (0–3, 3–5,
  5–8, 8–12, 12–20 m kutularında medyan oran). Karar kuralı sonuçlardan önce yazıldı (`results/genelleme/olcek/plan.md`).
- Uydurulan tek ölçek: 04 medyan 0.969 (%25–75 0.94–0.99, %5–95 0.88–1.04; beş zaman diliminde 0.965–0.975); 01 0.983–
  0.990. Kutularda 0–3 m ≈ 1.01–1.02, 3 m'den ötesi 04'te 0.90–0.94, 01'de 0.93–0.99.
- LU = 10 tekerlek girdisinde, düzeltmeli − düzeltmesiz ort. \|hata\| (düz / dönüş):

| Mod | 04 | 01 |
|---|---|---|
| tek | −0.037 [−0.054, −0.023] / −0.105 [−0.135, −0.076] | −0.006 [−0.009, −0.003] / **+0.006 [+0.001, +0.011]** |
| kutu | −0.098 [−0.122, −0.079] / −0.199 [−0.240, −0.160] | −0.018 [−0.024, −0.012] / −0.009 [−0.016, −0.002] |

- Kurala göre kutu iki dizide de geçti (tek, 01 dönüşlerde kötüleştiği için geçmedi); hat koluna kutu girdi
  (`pg_teker_olcek`). 04'te saklanan LiDAR'a göre sapma +%5.8 → +%2.9 (düz). 01'de medyan \|göreli\| kötüleşiyor (%5.10 →
  %5.32), ortalama hata biraz iyileşiyor.

### Odometri (6 koşu; `ODOM_SIFIRLA=1` bütün kollarda)

- `ODOM_SIFIRLA` olmadan (kuru başlatma, g04_kuru) zed, pg ve pg_son 9–20 s'de izi kaybedip bir daha başlamadı (engebeli
  zemin, 50–94 °/s jiroskop sıçramaları, sert gölgeler). Onaylı seçenek: iz kaybında 1 kare sonra son başarılı pozdan
  yeniden başla.
- Koşular g04_2–g04_7. g04_1 geçersiz: kuru başlatmadan 27 s sonra başladı, Fast DDS paylaşımlı bellek kilidi
  (`RTPS_TRANSPORT_SHM … open_and_lock_file failed`) ve kayıt 64 s'de veri almayı bıraktı; yerine g04_7 koşuldu (onaylı).
- Kare denetimi: eksik kareler yalnız zed ve pg_son'da, iz kaybı olan dakikalarda (eksik ≈ boş poz sayısı); iz kaybı
  olmayan dakikalar 600, PG düğümleri ≥ 594 / dakika.
- Koşular büyük ölçüde aynı sonucu veriyor (pg_teker 6 koşunun 4'ünde 4.327 m).

| Kol | Yatay APE (m) | Yol oranı | Yön payı (m) | Sıfırlama | Kayıp süre / yol | RPE öteleme (%) | RPE yön (°/10 m) |
|---|---|---|---|---|---|---|---|
| zed | 5.83 [5.56, 6.12] | 0.993 | 5.29 | 36.3 | 10.6 s / 8.4 m | 2.94 | 2.13 |
| pg (varsayılan) | 7.21 [7.16, 7.24] | 1.023 | 6.83 | 4 | 1.2 s / 0.7 m | 3.60 | 2.17 |
| pg_son (LU = 1) | 5.77 [5.69, 5.90] | 0.995 | 4.70 | 30.8 | 9.1 s / 7.3 m | 3.55 | 2.08 |
| pg_teker (LU = 10 tekerlek) | 4.52 [4.33, 5.39] | 1.020 | 4.25 | 4 | 1.2 s / 0.7 m | 3.04 | 2.04 |
| pg_teker_olcek | 5.98 [5.54, 6.78] | 1.006 | 5.61 | 3 | 0.9 s / 0.5 m | 2.67 | 2.05 |

- RPE: GPS yolunda 10 m'lik örtüşen bölümler (2 m çapalar), başındaki yön farkı giderilir; tabloda bütün kollarda
  sıfırlamasız ortak 354 bölüm (`scripts/rpe_ozet.py`). Yön payı: yalnız yön hatalarıyla yatay APE (bölüm 5d).
- Sıfırlama sayıları kollar arasında çok farklı; bu yüzden ana karşılaştırma RPE.

Eşli farklar (n = 6; 6/6'da p 0.031, işaret ve kesin permütasyon):

| Fark | Yatay APE | RPE öteleme | RPE yön | Yön payı |
|---|---|---|---|---|
| pg_teker − zed | −1.32 m (6/6) | +0.10 (0/6) | −0.10 (6/6) | −1.05 m (6/6) |
| pg − zed | +1.38 m (0/6) | +0.67 (0/6) | +0.03 (0/6) | +1.54 m (0/6) |
| pg_teker − pg_son | −1.26 m (6/6) | −0.51 (6/6) | −0.04 (6/6) | −0.45 m (5/6) |
| pg_teker_olcek − pg_teker | +1.46 m (0/6) | −0.37 (6/6) | +0.01 (1/6) | +1.37 m (0/6) |

Parantez: A'nın küçük olduğu koşu sayısı.

Dönüş yönü ayrıştırması (bölüm 5d yöntemi, 6 koşu; `results/genelleme/04_13D/yon_ayristir.txt`):

| Kol | Sol U | Sağ U | s (%) | b (°/dönüş) | Σ küçük dönüş | Düz net (°/100 m) | Σ düz | Toplam |
|---|---|---|---|---|---|---|---|---|
| zed | −0.06° | +0.09° | +0.37 | +0.74 | +15.5° | +1.3 | +7.1° | +22.8° |
| pg | +0.57° | −0.56° | +0.59 | +0.17 | +2.3° | −9.2 | −51.9° | −50.0° |
| pg_son | −0.09° | +0.35° | +0.20 | +0.59 | +10.8° | −0.0 | −0.2° | +12.7° |
| pg_teker | +1.20° | +0.17° | +0.49 | +0.61 | +2.5° | −6.1 | −34.5° | −22.2° |
| pg_teker_olcek | +1.33° | −0.24° | +0.80 | +0.42 | −0.6° | −6.6 | −37.4° | −30.6° |

Bulgular:
- **Anahtar soru.** pg_teker'in ZED'e üstünlüğü yatay APE'de 04'te de var (−1.32 m, 6/6; çoğu yön payından, −1.05 m).
  Ama ZED 36, pg_teker 4 kez sıfırlanıyor; ortak sıfırlamasız bölümlerde pg_teker ötelemede ZED'den iyi değil (+0.10 puan,
  0/6), yönde biraz daha iyi (−0.10 °/10 m, 6/6).
- **01'deki sol dönüş fazlası 04'te yok.** zed ve pg_son'un U dönüşü hatası iki yönde de ≈ 0. 01'de bu fazla tarlanın tek
  ucundaydı; 04'te yön ile uç ayrışınca görünmüyor. zed'in b'si (+0.74) çoğunlukla küçük dönüşlerden (Σ +15.5°).
- **Düzlerde saat yönünde kayma, yalnız LU = 10 kollarında:** pg −9.2, pg_teker −6.1, pg_teker_olcek −6.6 °/100 m; LU = 1
  (pg_son) −0.0, zed +1.3. 01'de düz net kayma bütün kollarda < 1 °/100 m (lu_ekf_4–6: pg_teker +0.12, pg +0.82,
  pg_son +0.46, zed +0.14). LU aktarımının ölçümleri bölüm 5h'de.
- **Varsayılan PG 04'te ZED'den kötü** (+1.38 m, 0/6); 01'deki üstünlüğü (sağ–sol hataların götürüşmesi) bu rotada yok,
  büyük payı düz kaymasından (Σ düz −52°).
- **ZED ölçek düzeltmesi:** yol oranını (1.020 → 1.006) ve RPE ötelemesini (−0.37 puan, 6/6) iyileştiriyor; yatay APE'yi
  kötüleştiriyor (+1.46 m, 0/6), çünkü yön birikimi artıyor (s +0.49 → +0.80 %, Σ düz −34.5 → −37.4°).
- Sınırlılık: 6 koşu, aynı kayıt yeniden oynatılıyor; ölçülen fark koşu oynamasından çok kayıt içi.

## 5g. Dayanıklılık: iz kaybı, sıfırlama ve RPE (iki dizi; yeni koşu yok)

Kaynak: `results/dayaniklilik/` (`scripts/rpe_ozet.py`, `scripts/inlier_sarsinti.py`). 01'de `ODOM_SIFIRLA` yoktu: iz
kaybında odometri son anahtar kareye yeniden kaydolana kadar boş poz verir (çoğu kez hiç dönmez). RPE: sıfırlamasız ortak
10 m bölümler, öteleme % / yön °/10 m.

| Dizi, koşular | Kol | İz kaybı (bölüm) | Kayıp süre / yol | RPE (ortak bölüm) |
|---|---|---|---|---|
| 01, Aşama 2 (faz2_1–6) | seyrek1 (LiDAR, LU = 1) | 15.8 | 1283 s / 1528 m (çöküş 6.7 s, 0.1 m) | — |
| | seyrek10 (LiDAR, LU = 10) | 6.8 | 1242 s / 1485 m (çöküş 46.2 s, 44.4 m) | 1.95 / 1.45 (ilk 44 m, 5–10 bölüm) |
| | pg_son | 0 | 0 | 2.66 / 1.83 (725 bölüm); ilk 44 m 1.50 / 1.33 |
| | zed | 0 | 0 | 2.45 / 1.91; ilk 44 m 1.31 / 1.40 |
| | pg | 0 | 0 | 4.34 / 2.06; ilk 44 m 3.25 / 2.46 |
| 01, LU = 10 (lu_ekf_4–6) | zed | 0 | 0 | 2.42 / 1.89 (725 bölüm) |
| | pg_son | 0 | 0 | 2.73 / 1.85 |
| | pg_ekf | 0 | 0 | 2.91 / 1.81 |
| | pg_teker | 0 | 0 | 3.24 / 1.84 |
| | pg | 0 | 0 | 4.33 / 2.08 |
| 04 (g04_2–7, sıfırlamalı) | zed | 36.3 | 10.6 s / 8.4 m | 2.94 / 2.13 (354 bölüm) |
| | pg_son | 30.8 | 9.1 s / 7.3 m | 3.55 / 2.08 |
| | pg_teker | 4 | 1.2 s / 0.7 m | 3.04 / 2.04 |
| | pg_teker_olcek | 3 | 0.9 s / 0.5 m | 2.67 / 2.05 |
| | pg | 4 | 1.2 s / 0.7 m | 3.60 / 2.17 |

- RPE ötelemesinde ZED iki dizide de en iyilerden (01'de en iyi; 04'te pg_teker_olcek'ten sonra). RPE yönünde PG kolları
  iki dizide de ZED'den biraz daha iyi (01: pg_ekf − zed −0.10 °/10 m, 6/6; 04: pg_teker − zed −0.10, 6/6); varsayılan pg en kötü.
- 01'de ZED ve PG kolları hiç iz kaybetmiyor; yalnız seyrek LiDAR kolları kaybediyor. 04'te ZED ve pg_son (LU = 1) çok
  sık, LU = 10 kolları seyrek kaybediyor.

04'te iz kaybı anları ve inlier (6 koşu; sarsıntı: jiroskobun roll–pitch hızı, ±0.25 s RMS; üst %10 ≥ 25 °/s):
- zed'in kayıp başlangıçları: |ω_xy| medyan 19 °/s (kayıtta 13), %34'ü üst %10'da, %84'ü düzlerde. pg_teker'in 4 kaybı: 45
  °/s, hepsi üst %10'da, 3'ü dönüşte.
- Kare başına inlier (kayıp kareler hariç):

| Kareler | zed | pg_teker | pg_son | pg |
|---|---|---|---|---|
| bütün | 180 | 170 | 177 | 167 |
| sakin (alt %50) | 209 | 207 | 207 | 206 |
| sarsıntılı (üst %10) | 149 | 124 | 146 | 115 |
| zed kaybından önceki 3 s | 129 | 121 | 127 | 118 |
| zed kayıpken | — (kayıp) | 59 (kayıp payı %4) | 16 (kayıp payı %52) | 57 (%4) |

- Yanıt: yoğun LiDAR derinliği (LU = 10) sarsıntılı karelerin genelinde daha çok inlier tutmuyor (pg_teker / zed 0.83);
  ama ZED'in ve LU = 1'in düştüğü karelerde iz için yeterli inlier'ı tutuyor (59'a karşı pg_son 16).

## 5h. LU = 10 kollarında düz kayması: biriktirilen taramaların aktarımı (çevrimdışı, yeni koşu yok)

Betik `scripts/lu_kayma.py`; çıktılar `results/lu_kayma/` (g04.txt, g01.txt). Yalnız düz bölümler (04: 18 bölüm, 554 m;
01: 36 bölüm, 920 m). LU penceresi: en eski (n − 9) ve en yeni tarama (~1.25 m). ICP: aktarılmış en eski tarama en yenisine
(nokta–düzlem, 6 serbestlik; 04'te 198, 01'de 320 çift). EKF: 01'in ayarı (k = 10, robot_localization; 04'te zed VO'su
g04_2'den), 04'te ayrıca 04'te dururken ölçülen jiroskop sapmasıyla.

| Ölçü (düzlerde) | 04 tekerlek | 01 tekerlek | 04 EKF | 01 EKF |
|---|---|---|---|---|
| Aktarımın yön değişimi − GPS, uzun vade (°/100 m) | +24.4 | +37.6 | +7.3 (04 sapmasıyla +4.9) | −0.1 |
| Pencerede aktarım − jiroskop (°) | +0.23 [+0.04, +0.40] | +0.45 [+0.36, +0.55] | +0.03 (+0.00) | −0.01 |
| ICP yaw düzeltmesi δψ (°) | +0.21 [+0.00, +0.39] | +0.46 [+0.32, +0.61] | +0.00 (−0.03) | −0.05 |
| ICP ileri düzeltme δx (cm) | +12.9 | +12.9 | +1.4 | +1.9 |
| Görüntüde Δu, sol / sağ yarı (px) | +8.4 / −8.5 | +5.5 / −12.9 | +0.7 / −1.3 | +2.4 / −0.4 |
| Eski taramanın derinlik hatası, sol / sağ (cm) | −12.1 / −13.5 | −11.1 / −14.4 | −1.4 / −1.5 | −2.1 / −1.8 |
| ICP \|roll\| / \|pitch\| ortalama (°) | 0.80 / 1.00 | 0.57 / 0.84 | 0.36 / 0.68 | 0.31 / 0.37 |

- ICP'nin bulduğu gerçek dönme jiroskopla uyumlu (fark +0.04 / +0.05°, sd 0.39–0.46), yani ICP güvenilir.
- Tekerlek aktarımı düzlerde dönmeyi saat yönü tersine fazla ölçüyor ve ileri yolu ~%10 fazla ölçüyor: eski taramalar
  hafif saat yönünde dönük ve 11–14 cm yakın düşüyor (görüntüde dışa doğru 5–13 px).
- **Bu hatalar 04'te 01'dekinden büyük değil** (yön hatası ve sol–sağ asimetrisi 01'de daha büyük), ama düz kayması yalnız
  04'te. Yani tekerlek yaw sapması ve görüntüdeki yatay kayma, 04'e özgü kaymayı açıklamıyor.
- LiDAR'ın dış yaw'ı (δy ile pencere yolu arasındaki eğimden) bu yöntemle güvenilir ölçülemiyor: 0.3–1.6° arası, aktarıma
  göre değişiyor; iki dizide aynı donanım.
- 04'te büyük olan yalnız eğim değişimi: ICP'nin roll ve pitch düzeltmesi 04'te daha büyük (tekerlek aktarımı 2B; roll/pitch
  taşımıyor). Aday olarak kalıyor, sınanmadı.
- **EKF aktarımı çevrimdışı:** iki dizide de pencere yön hatasını (≤ 0.03°), görüntüdeki kaymayı (≤ 2.4 px) ve derinlik
  hatasını (~−1.5…−2 cm) büyük ölçüde gideriyor; roll/pitch düzeltmesini de azaltıyor (04: 0.80 / 1.00 → 0.36 / 0.68°).
  Odometrideki düz kaymasını giderip gidermediği ancak 04'te `pg_ekf` koluyla bir odometri koşusunda görülebilir (koşulmadı).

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
| H2a | LU'nun tekerlek odometrisiyle biriktirmesi PG'ye hata taşıyor | **destekleniyor** (H8: LU = 10'da görünür LiDAR'ın yakınında PG +%3.7, doğrusal +%4.3, ZED −%0.6; doğrusal ara değer %3.6 → %5.7). EKF aktarımı sapmayı kaldırıyor (+%1.3 → +%0.4) ve medyanı düşürüyor; ortalama hatada sınamada LU = 1'den iyi, geliştirmede kötü. Hatta (6 koşu) odometri kazancı LU = 10'dan; EKF tekerleğe göre kazanç eklemiyor (bölüm 5e) |
| H2b | Kamera–LiDAR zaman farkı | desteklenmedi |
| H2c | Derinlik süreksizliklerinde hayalet yüzeyler | açık |
| H3 | Yumuşak yüzeyler ICP'yi kısaltıyor | açık |
| H4 | ICP'nin dönüş hatası tarama içi dönmeden (deskew yok) | kısmen destekleniyor |
| H5 | ZED IMU çerçevesi yanlış | **destekleniyor** (düzeltildi, `ZED_IMU_GOVDE`) |
| H6 | Dış kalibrasyon hatası yön sapması yapıyor | açık |
| H7 | Görsel odometride roll/pitch kısıtsız | beklemede (ODOM_3DOF görsel kollarda iz kaybı; F2M + yerçekimi bekliyor) |
| H8 | PG derinliği ZED'den doğru | **reddedildi** (saklanan LiDAR'a göre; LU = 1'de doğrusal ara değeri de geçemiyor) |
| H9 | PG'nin kamerayla doldurduğu derinlik, LiDAR'ın ölçmediği yerde tek başına LiDAR'dan doğru | **destekleniyor** (derinlik: çevrimdışı, iki yarıda; odometri: yalnız LiDAR derinliğiyle aynı görsel odometri izi sürdüremiyor, 6/6) |
| H10 | Aşama 1'in iyileştirmeleri odometriye taşınır | **kısmen**: yol uzunluğunda evet (0.037 → 0.018, 6/6), yatay APE'de hayır (+1.81 m, 6/6). Fark: pg_son ve zed'de U dönüşü başına ~+0.45° saat yönü tersi sapma (çoğu sol dönüşlerde), varsayılan pg'de yok; jiroskop sapması değil. Tek dizide, dönüş yönü tarla ucuyla örtüşük (bölüm 5d) |
| T7 | Koşudan koşuya oynama | açık |

## 8. Açık işler (gelecek çalışma)

- **Deskew (H4, T5):** ICP'nin hatası dönüşlerde; taramalarda nokta zamanı yok. IMU'yla tarama içi dönme düzeltmesi
  (aday Microstrain GX5) ve sonra dönüş yönü testinin yinelenmesi.
- **LU birikimi (H2a):**
  - EKF aktarımı çevrimdışı ve hatta (6 koşu) denendi (bölüm 5e). Odometri kazancı LU = 10'dan; EKF ek kazanç vermedi.
  - pg_teker 01'de 3, 04'te 6 koşuda. 04'te LU = 10 kollarında düz kayması (bölüm 5f): tekerlek yaw sapması ve görüntü
    kayması açıklamıyor (bölüm 5h); aday eğim değişimi. Sınama: 04'te `pg_ekf` kolu (odometri koşusu, onay gerekir).
- **F2M + yerçekimi (H7):** `ODOM_F2M_YERCEKIMI` hazır, beklemede (yatay APE dikey kaymayı zaten dışarıda bırakıyor).
- **LU kör dilimi odometride:** `LU_MAX_NOKTA=32000` hazır, hatla koşulmadı (derinlikte etkisi: atılan dilimde %6.1 → %5.3).
- Koşudan koşuya oynamanın kaynağı (T7) ve dış kalibrasyonun veriyle denetimi (H6).
- **Adalet denetimi (Vis/DepthAsMask kapalı):**
  - Plan `results/adalet/plan.md`; onay bekliyor.
  - Çevrimdışı ölçüm (Aşama 1 kareleri): maske kapalıyken derinliği geçerli ORB noktası LU = 1'de 111 → 18, LU = 10'da
    792 → 127 / kare.
  - LiDAR'ı ölçek için kullanan öteki yöntemler denenmedi.
- **Dönüş sapması (H10):**
  - pg_son ve zed sol U dönüşlerinde ~+1° fazla dönüyor.
  - Bu dizide dönüş yönü tarla ucuyla örtüşük; jiroskop sapması değil.
  - 04_13D'de (yön ile uç ayrışık) sol U fazlası görülmedi (bölüm 5f); 07_14B açık.
- **Genelleme (tek dizi):**
  - Öteki 6 Jackal dizisinde aynı 8 konu var.
  - 04_13D yapıldı (bölüm 5f–5h; 6 koşu, g04_1 kayıt hatasıyla yinelendi). 07_14B indirildi, çevrilmedi.
