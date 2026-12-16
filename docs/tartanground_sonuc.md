# TartanGround: 16 halkalı LiDAR'dan maskeli PG derinliğinin doğruluğu (simülasyon, gerçek derinliğe karşı)

Durum: 2026-12-16. Amaç makaledeki derinlik iddialarını gerçek derinlik (GT) olan bir veride sınamak. Burada odometri
yok. CitrusFarm'da derinlik GT'si yok, orada derinlik kaynakları sıralanmıyor.

## Veri ve kurulum

- **Yörüngeler:** TartanGround (AirSim/Unreal), 6 yörünge, hepsi bitki ağırlıklı açık arazi:
  - SeasonalForestAutumn/P1000, SeasonalForestSpring/P1002, SeasonalForestWinter/P1000;
  - ForestEnv/P1000, GreatMarsh/P1000, Gascola/P1001.
  - Değerlendirme her 5. karede: toplam 1931 kare.
- **Kamera:** lcam_front, 640×640, f = 320 px, 90° görüş. Sağ kamera (rcam_front) 0.25 m sağda, SGBM'nin ikinci
  görüntüsü. GT derinlik ≤ 40 m pikseller (gökyüzü ~1e4 m dışarıda).
- **LiDAR:** derinlik küpünden (dört yan kamera) üretiliyor; desenler r16, r32, r64, r128.
  - r16 veri setinin kendi 16 halkalı LiDAR'ıyla aynı: −15…+15°, 2° adım, azimut 0.1°, ≤ 100 m. Sentez onu 28 karede
    noktaların %91.7'sinde 1 cm, %98.7'sinde 10 cm içinde veriyor.
  - r32 / r64 / r128 aynı açıklıkta daha sık halka.
  - **Gürültüsüz:** LiDAR pikselinde derinlik neredeyse GT'nin kendisi. Gerçek LiDAR'dan iyimser.
- **Birikim (10 tarama):** önceki 9 taramanın noktaları GT pozlarıyla şimdiki kareye taşınıyor. CitrusFarm'daki LU = 10'un
  kusursuz pozlu eşi.
  - Taşıma denetimi: 3×3 en yakın komşuda medyan 3 mm. Kalan hata örtme/yaprak sızıntısı.
  - **Görünürlük denetimi** (`sfitc/pg.py visible_mask`, tau 0.2): PG düğümündeki aynı z-tamponu, en yeni tarama başvuru.
    Biriken noktaların r16'da %90.6'sını, r32'de %89.9'unu, r64'te %89.1'ini, r128'de %88.3'ünü tutuyor.

## Yöntemler

- **SGBM** (ZED'in yerine): OpenCV StereoSGBM, MODE_SGBM_3WAY, minDisparity 0, numDisparities 128, blockSize 5,
  P1 200 (8·5²), P2 800 (32·5²), disp12MaxDiff 1, uniquenessRatio 10, speckleWindowSize 100, speckleRange 2. Gri
  görüntü; Z = f·B/d = 80/d (d > 0).
- **Maskeli PG** (pg_son ayarı): harness "B" bağlamı, hole_fill lidar, PG_LPF_MASKELI true, PG_ZED_AGIRLIK 0.25,
  5 yineleme; ZED yerine SGBM. r16 / r32 / r64 girdiyle; 1 tarama, 10 tarama, 10 tarama + görünürlük.
- **Ham LiDAR:** derinlik yalnız LiDAR piksellerinde (z-tamponuyla en yakın nokta).
- **En yakın LiDAR ile doldurma** (başvuru): LiDAR'ın düştüğü dikdörtgende her piksele en yakın LiDAR pikselinin
  derinliği.
- **Ölçüler** (kol − GT):
  - kapsam: kümenin kolun geçerli olduğu payı; ORB'de GT maskesiyle bulunan nokta sayısına oran;
  - medyan |e|/GT;
  - ortalama |e|;
  - yanlılık (ortalama e).
  - Yörüngeler piksel sayısıyla ağırlıklı birleşik.
- Betikler `scripts/tartanground/` (indir.sh, tg_veri.py, tg_pg.py, tg_ozet.py). Bütün tablolar
  `docs/tartanground_tablolar.md`'de.

## Sonuçlar

### Bütün pikseller (GT ≤ 40 m)

| Yöntem | Halka | Tarama | Kapsam % | Medyan göreli hata % | Ort. \|e\| (m) | Yanlılık (m) |
|---|---|---|---:|---:|---:|---:|
| SGBM | – | – | 45.1 | 2.11 | 1.409 | +0.091 |
| maskeli PG | r16 | 1 tarama | 46.6 | 1.95 | 1.290 | +0.155 |
| maskeli PG | r16 | 10 tarama | 52.6 | 1.50 | 1.353 | +0.376 |
| maskeli PG | r16 | 10 tarama + görünürlük | 52.3 | 1.42 | 1.247 | +0.252 |
| maskeli PG | r32 | 1 tarama | 48.1 | 1.56 | 1.185 | +0.174 |
| maskeli PG | r32 | 10 tarama + görünürlük | 57.3 | 0.88 | 1.113 | +0.171 |
| maskeli PG | r64 | 1 tarama | 51.0 | 0.90 | 1.014 | +0.179 |
| maskeli PG | r64 | 10 tarama + görünürlük | 63.4 | 0.60 | 0.958 | -0.006 |
| ham LiDAR | r16 | 1 tarama | 2.8 | 0.00 | 0.003 | -0.000 |
| ham LiDAR | r32 | 1 tarama | 5.6 | 0.00 | 0.003 | -0.000 |
| ham LiDAR | r64 | 1 tarama | 11.1 | 0.00 | 0.003 | -0.000 |
| ham LiDAR | r128 | 1 tarama | 22.3 | 0.00 | 0.003 | -0.000 |
| ham LiDAR | r16 | 10 tarama + görünürlük | 14.8 | 0.24 | 1.215 | +0.523 |
| ham LiDAR | r32 | 10 tarama + görünürlük | 24.5 | 0.23 | 1.014 | +0.243 |
| ham LiDAR | r64 | 10 tarama + görünürlük | 35.5 | 0.24 | 0.798 | -0.102 |
| ham LiDAR | r128 | 10 tarama + görünürlük | 45.2 | 0.27 | 0.665 | -0.404 |
| en yakın LiDAR ile doldurma | r16 | 1 tarama | 41.4 | 3.33 | 1.835 | +0.646 |
| en yakın LiDAR ile doldurma | r32 | 1 tarama | 41.4 | 1.10 | 1.386 | +0.491 |
| en yakın LiDAR ile doldurma | r64 | 1 tarama | 41.4 | 0.21 | 0.992 | +0.367 |
| en yakın LiDAR ile doldurma | r128 | 1 tarama | 41.4 | 0.00 | 0.664 | +0.241 |

### LiDAR'sız pikseller (o girdinin LiDAR pikseli olmayan, GT'li pikseller)

| Yöntem | Halka | Tarama | Kapsam % | Medyan göreli hata % | Ort. \|e\| (m) | Yanlılık (m) |
|---|---|---|---:|---:|---:|---:|
| maskeli PG | r16 | 1 tarama | 45.0 | 2.39 | 1.366 | +0.159 |
| SGBM, aynı pikseller | r16 | 1 tarama | 45.0 | 2.07 | 1.393 | +0.093 |
| maskeli PG | r16 | 10 tarama | 44.1 | 2.50 | 1.272 | +0.170 |
| SGBM, aynı pikseller | r16 | 10 tarama | 44.1 | 1.96 | 1.323 | +0.077 |
| maskeli PG | r16 | 10 tarama + görünürlük | 44.1 | 2.44 | 1.258 | +0.143 |
| SGBM, aynı pikseller | r16 | 10 tarama + görünürlük | 44.1 | 1.96 | 1.326 | +0.077 |
| maskeli PG | r32 | 1 tarama | 45.0 | 2.38 | 1.328 | +0.186 |
| SGBM, aynı pikseller | r32 | 1 tarama | 45.0 | 2.04 | 1.374 | +0.095 |
| maskeli PG | r32 | 10 tarama + görünürlük | 43.5 | 2.24 | 1.171 | +0.101 |
| SGBM, aynı pikseller | r32 | 10 tarama + görünürlük | 43.5 | 1.84 | 1.264 | +0.082 |
| maskeli PG | r64 | 1 tarama | 44.9 | 2.23 | 1.273 | +0.206 |
| SGBM, aynı pikseller | r64 | 1 tarama | 44.9 | 1.95 | 1.334 | +0.100 |
| maskeli PG | r64 | 10 tarama + görünürlük | 43.3 | 2.09 | 1.111 | +0.065 |
| SGBM, aynı pikseller | r64 | 10 tarama + görünürlük | 43.3 | 1.74 | 1.203 | +0.102 |
| en yakın LiDAR ile doldurma | r16 | 1 tarama | 39.8 | 4.24 | 1.966 | +0.692 |
| en yakın LiDAR ile doldurma | r32 | 1 tarama | 38.0 | 1.99 | 1.601 | +0.567 |
| en yakın LiDAR ile doldurma | r64 | 1 tarama | 34.1 | 1.04 | 1.356 | +0.502 |
| en yakın LiDAR ile doldurma | r128 | 1 tarama | 24.6 | 1.46 | 1.432 | +0.521 |

### ORB noktaları

| Yöntem | Halka | Tarama | Kapsam % | Medyan göreli hata % | Ort. \|e\| (m) | Yanlılık (m) |
|---|---|---|---:|---:|---:|---:|
| SGBM | – | – | 69.3 | 2.27 | 1.583 | -0.200 |
| maskeli PG | r16 | 1 tarama | 69.9 | 2.42 | 1.480 | -0.087 |
| maskeli PG | r16 | 10 tarama | 71.3 | 1.95 | 1.519 | +0.151 |
| maskeli PG | r16 | 10 tarama + görünürlük | 71.2 | 1.90 | 1.459 | +0.060 |
| maskeli PG | r32 | 1 tarama | 70.4 | 1.97 | 1.369 | -0.044 |
| maskeli PG | r32 | 10 tarama + görünürlük | 72.5 | 1.08 | 1.339 | +0.007 |
| maskeli PG | r64 | 1 tarama | 71.3 | 1.09 | 1.179 | -0.004 |
| maskeli PG | r64 | 10 tarama + görünürlük | 74.1 | 0.63 | 1.180 | -0.188 |
| ham LiDAR | r16 | 1 tarama | 13.9 | 0.02 | 0.007 | -0.001 |
| ham LiDAR | r32 | 1 tarama | 27.9 | 0.02 | 0.008 | -0.001 |
| ham LiDAR | r64 | 1 tarama | 41.6 | 0.02 | 0.008 | -0.001 |
| ham LiDAR | r128 | 1 tarama | 59.7 | 0.06 | 0.012 | -0.002 |
| ham LiDAR | r16 | 10 tarama + görünürlük | 46.8 | 0.31 | 1.715 | +0.577 |
| ham LiDAR | r32 | 10 tarama + görünürlük | 59.7 | 0.28 | 1.472 | +0.218 |
| ham LiDAR | r64 | 10 tarama + görünürlük | 70.7 | 0.28 | 1.192 | -0.286 |
| ham LiDAR | r128 | 10 tarama + görünürlük | 78.9 | 0.31 | 1.031 | -0.748 |
| en yakın LiDAR ile doldurma | r16 | 1 tarama | 76.7 | 5.50 | 2.655 | +0.732 |
| en yakın LiDAR ile doldurma | r32 | 1 tarama | 76.7 | 1.68 | 2.001 | +0.559 |
| en yakın LiDAR ile doldurma | r64 | 1 tarama | 76.7 | 0.32 | 1.344 | +0.413 |
| en yakın LiDAR ile doldurma | r128 | 1 tarama | 76.7 | 0.16 | 0.913 | +0.290 |

LiDAR'sız kümede SGBM satırı aynı piksellerde. Küme girdiye göre değişiyor; 10 taramada LiDAR pikseli çok olduğu için küme
küçük.

### Yörünge başına tutarlılık (maskeli PG r16, 1 tarama − SGBM)

- **Bütün pikseller:** ortalama |e| 6 yörüngenin 6'sında daha küçük. Medyan 5'inde daha küçük, ForestEnv'de eşit
  (2.66 / 2.64 %).
- **LiDAR'sız pikseller:**
  - medyan 6'sının 6'sında daha büyük (Autumn 2.94 / 2.41, Gascola 1.71 / 1.49, ForestEnv 3.12 / 2.61 %);
  - ortalama |e| 6'sında daha küçük ama fark küçük (ForestEnv 1.726 / 1.728, Spring 1.669 / 1.746 m).
- **10 tarama + görünürlükle, LiDAR'sız pikseller:**
  - medyan 5'inde daha büyük, Winter'da eşit;
  - ortalama |e| 6'sında daha küçük.

### Erim: hata, en yakın LiDAR pikseline uzaklığa göre (r16, 1 tarama)

GT ve SGBM'nin ikisinin de geçerli olduğu ortak pikseller. Hücre: medyan göreli % / ortalama |e| m. "0" LiDAR pikselinin
kendisi.

| Uzaklık (px) | Piksel payı % | SGBM | En yakın LiDAR | Maskeli PG |
|---|---:|---:|---:|---:|
| 0 | 2.9 | 3.29 / 1.956 | 0.00 / 0.001 | 0.00 / 0.189 |
| 0–1 | 5.6 | 3.25 / 1.896 | 0.58 / 1.170 | 4.36 / 1.718 |
| 1–2 | 5.6 | 3.28 / 1.918 | 1.72 / 1.714 | 4.54 / 1.802 |
| 2–3 | 5.7 | 3.30 / 1.947 | 2.88 / 2.072 | 4.59 / 1.872 |
| 3–5 | 11.4 | 3.29 / 1.955 | 4.58 / 2.443 | 4.49 / 1.918 |
| 5–10 | 6.5 | 2.86 / 1.870 | 6.10 / 2.525 | 3.64 / 1.857 |
| 10–20 | 3.4 | 1.90 / 1.412 | 13.39 / 2.746 | 2.17 / 1.408 |
| > 20 | 59.0 | 1.47 / 1.080 | 24.44 / 3.472 | 1.49 / 1.079 |

r16, 10 tarama + görünürlük (uzaklık birikmiş LiDAR piksellerine):

| Uzaklık (px) | Piksel payı % | SGBM | En yakın LiDAR | Maskeli PG |
|---|---:|---:|---:|---:|
| 0 | 16.7 | 2.80 / 1.821 | 0.21 / 1.174 | 0.21 / 1.181 |
| 0–1 | 17.8 | 2.49 / 1.645 | 0.78 / 1.344 | 3.90 / 1.485 |
| 1–2 | 9.3 | 2.17 / 1.484 | 1.53 / 1.303 | 3.40 / 1.345 |
| 2–3 | 5.9 | 1.97 / 1.390 | 2.11 / 1.241 | 2.93 / 1.282 |
| 3–5 | 6.8 | 1.64 / 1.280 | 2.77 / 1.162 | 2.11 / 1.213 |
| 5–10 | 7.2 | 1.08 / 1.095 | 4.03 / 1.103 | 1.17 / 1.075 |
| 10–20 | 6.6 | 1.11 / 1.139 | 7.32 / 1.762 | 1.19 / 1.125 |
| > 20 | 29.7 | 2.08 / 1.182 | 21.80 / 3.390 | 2.14 / 1.174 |

r32 ve r64 (1 tarama) için aynı tablo `docs/tartanground_tablolar.md`'de. r64'te piksellerin %32.7'si LiDAR'a ≤ 1 px.

## Anahtar sorulara yanıt

1. **16 halkadan maskeli PG SGBM'den doğru mu?**
   - Bütün piksellerde evet: 1 taramada medyan 1.95 / 2.11 %, ortalama |e| 1.290 / 1.409 m; 10 tarama + görünürlükte
     1.42 % / 1.247 m. Kazanç büyük ölçüde LiDAR piksellerinin kendisinden.
   - LiDAR'sız piksellerde medyanda SGBM'den kötü (2.39 / 2.07 %, 6 yörüngede 6), ortalama |e|'de az farkla iyi
     (1.366 / 1.393 m).
   - LiDAR'a 0–10 px uzaklıkta PG'nin medyanı SGBM'ninkinden yüksek (4.4–4.6 / 3.3 %); ortalama |e| biraz düşük. PG
     SGBM'nin büyük hatalarını azaltıp küçük hatalarını büyütüyor.
2. **16 halkadan PG, 32 / 64 halkalı LiDAR'la karşılaştırıldığında?**
   - **Kapsam:** PG r16 1 tarama bütün piksellerin %46.6'sı. Ham r32 / r64 tek taramada %5.6 / %11.1, 10 tarama +
     görünürlükle %24.5 / %35.5.
   - **Doğruluk, LiDAR piksellerinde:** ham LiDAR gürültüsüz simülasyonda neredeyse kusursuz (1 tarama: 0.003 m). 10 tarama +
     görünürlükte medyan 0.23–0.24 %; ortalama |e| r32'de 1.014, r64'te 0.798 m (sızıntı kalıyor).
   - **Doğruluk, dolu görüntüde:** PG r32 / r64 r16'dan belirgin iyi (1 tarama: medyan 1.56 / 0.90 %, ortalama
     |e| 1.185 / 1.014 m; r16 1.95 % / 1.290 m). r16 PG'nin medyanı r32 en yakın LiDAR dolgusundan kötü (1.95 / 1.10 %,
     o dolgunun kapsamı %41.4). Ortalama |e|'si o dolgudan düşük (1.290 / 1.386 m).
3. **LiDAR'ın etkisi kaç piksele erişiyor?**
   - **En yakın LiDAR doldurma:** SGBM'den iyi olduğu uzaklık tek taramada medyanda 2–3 px'e (2.88 / 3.30 %), ortalama |e|'de
     1–2 px'e (1.714 / 1.918 m) kadar. 10 tarama + görünürlükte medyanda 1–2 px, ortalama |e|'de 3–5 px.
   - **Maskeli PG:** derinliği SGBM'den farklı kılması 10–20 px'e kadar sürüyor, 20 px'ten sonra iki derinlik aynı.

**İki cümle:** 16 halkadan maskeli PG bütün piksellerde SGBM'den doğru (medyan 1.95 / 2.11 %, ortalama |e| 1.29 /
1.41 m), ama LiDAR'sız piksellerde medyanı SGBM'ninkinden yüksek (2.39 / 2.07 %) ve ortalama hatası yalnız az farkla düşük.
32 / 64 halkalı ham LiDAR'dan çok daha geniş kapsıyor (%46.6 / %5.6 / %11.1), ama doğruluğu PG r32 / r64'ün ve 32 halkalı
en yakın dolgunun medyanından geride; LiDAR'ın doğrudan katkısı en yakın LiDAR pikseline 1–3 px içinde kalıyor, PG derinliği
10–20 px'e kadar değiştiriyor.

## Sınırlar

- Simülasyon: LiDAR gürültüsüz ve pozlar GT. LiDAR pikselindeki doğruluk ve birikimin taşınması gerçekteki üst sınır.
- SGBM ZED'in kendi stereo eşlemesi değil; görüntüler render. ZED'e karşı CitrusFarm'daki farkların büyüklüğü buradan
  aktarılamaz, yalnız yön.
- Bitki ağırlıklı ortamlar; CitrusFarm'a benzer ama aynı değil.
