# LU aktarımı: tekerlek + Microstrain IMU (danışmanın isteği)

Durum: 2026-12-16'da başladı. Görsel odometri değişmedi; EKF RTAB-Map'e girmiyor; ICP yok. Yalnız LU'nun taramaları
taşıdığı poz değişiyor.

## 0. Karar kuralı (H8 sonuçlarından önce yazıldı)

Birincil ölçü: H8 testi (saklanan halkalar), LU = 10 maskeli PG'nin (pg_son ayarı) yayınladığı derinliğin saklanan
noktalarda ortalama |hata|sı. Eşli: üç aktarımda da PG'nin geçerli olduğu noktalar.

- Tekerlek + IMU'nun tekerlekten **iyi** sayılması için iki dizide de (01, 04) iki koşul gerekiyor:
  - ortalama |hata| daha küçük;
  - eşli farkın kare bloklarıyla bootstrap %95 güven aralığı tümüyle 0'ın altında.
- Değilse odometri koşulmaz; durup rapor edilir.
- İkincil ölçüler (karara girmez, yorum için):
  - 1 s'lik doğrultu değişiminin GPS'ten farkı;
  - yuvarlanma/yunuslama değişiminin ZED jiroskobundan farkı;
  - gökyüzüne düşen LiDAR payı;
  - kare başına LiDAR pikseli;
  - en yakın görünür LiDAR pikseline uzaklığa göre hata.

## 1. Microstrain IMU'nun hazırlanması

- **Veri:** `/microstrain/imu/data` (GX5, 200 Hz, çerçeve `microstrain_link`) yalnız ham ROS 1 `base_*.bag`'lerde var.
  `scripts/lu_ekf/microstrain_cevir.sh` onu ayrı bir mcap'e çevirir: `/citrus/<dizi>_microstrain`. Ana bag'e dokunulmadı.
- **Dönüşüm:** base_link → microstrain_link, resmi kalibrasyon zinciri 05 (CAD) · 03 (LiDAR–kamera) · 02 (Kalibr
  T_cam_imu). Sonuç: öteleme (0.068, 0.009, 0.301) m; IMU base_link'e göre z ekseninde 180° dönük. Launch dosyasındaki
  `flir_blackfly → microstrain_link` bununla 0.005° ve 0.05 mm içinde aynı; EKF dönüşümü TF'ten alıyor.
- **Zaman:** Kalibr'in kayması (t_imu = t_cam + 5.7 ms) IMU'yu FLIR kamerasına bağlıyor; FLIR hatta yok, uygulanmadı.
  Hattaki saatlere göre çapraz korelasyonla ölçüldü (aşağıda); IMU damgaları kaydırılmadı.
- **Sapma:** dururken (tekerlek |v| < 0.02 m/s, |ω| < 0.02 rad/s, ≥ 1 s; kayıt başı ve sonu) ortalama açısal hız
  çıkarıldı (`scripts/lu_ekf/microstrain_sapma.json`). Açısal hız kovaryansı dururken ölçülen örnek başına gürültü.

| Denetim | 01_13B | 04_13D |
|---|---|---|
| Dururken özgül kuvvet, base_link (m/s²) | -0.094, -0.108, 9.805 | 0.393, 0.105, 9.794 |
| +z ile açı | 0.83° | 2.38° |
| Duran süre | 12.5 s (2 aralık) | 6.9 s (2 aralık) |
| Jiroskop sapması, base_link (°/s) | +0.057, -0.031, -0.083 | +0.072, -0.003, -0.106 |
| Sapma, kayıt başı / sonu (yaw, °/s) | -0.100 / -0.064 | -0.074 / -0.138 |
| GPS U dönüşlerinde ω_z işareti aynı | 34/34 | 15/15 |
| U dönüşünde jiroskop açısı / GPS açısı (medyan, aralık) | 1.000 (0.963–1.048) | 0.987 (0.872–1.083) |
| 2 s parçalarda ω_z ↔ GPS yön hızı: korelasyon, eğim | +0.981, +1.031 | +0.968, +1.045 |
| Zaman kayması: IMU'ya göre tekerlek ω_z / ZED jiroskobu | -110 / -20 ms | -105 / +10 ms |

Tekerleğin açısal hızı IMU'dan ~105–110 ms geride; IMU ile GPS'in bag–başlık farkı ~1 ms, ZED jiroskobuyla fark 10–20 ms.
Gecikme tekerlek odometrisinin kendisinde. Tekerlek kolunun dönmesi bu gecikmeyi taşıyor; EKF'de dönme IMU'dan geliyor,
ileri hız yine tekerlekten.

## 2. Aktarım: EKF (tekerlek vx + Microstrain açısal hızları)

- robot_localization 3.5.5 `ekf_node`, `config/citrusfarm_ekf_teker_imu.yaml`: two_d_mode false, 50 Hz; tekerlekten yalnız
  vx (σ 0.05 m/s), IMU'dan yalnız açısal hızlar; görsel odometri yok.
- `scripts/lu_ekf/teker_imu_girdi.py` IMU'yu ayrı bag'den `/clock`'a uyarak yayınlar (oynatıcının `/clock`'u best effort).
- Canlı kol `GORSEL_DENEY=pg_teker_imu` (LU = 10, varsayılan kapalı; commit 9a15ffe). Çevrimdışı koşu
  `scripts/lu_ekf/teker_imu_kos.sh` aynı düğümlerle TUM üretir (04: 38 118 poz, 01: 63 319 poz, ~50 Hz).

## 3. Çevrimdışı denetim

### 3a. 1 s'lik dönme (scripts/lu_ekf/aktarim_denetim.py)

Doğrultu değişimi GPS gidişine karşı (hız ≥ 0.3 m/s); yuvarlanma/yunuslama/yaw değişimi ZED jiroskobuna karşı (bağımsız
sensör; EKF ve başvuru Microstrain'i kullanıyor). Başvuru yumuşatıcısı doğrultuyu yavaşça GPS'e bağlıyor; GPS
karşılaştırmasında ondan bağımsız değil. Değerler derece.

**04** (1525 pencere; gerçek |Δyuvarlanma| medyan 0.62°, |Δyunuslama| medyan 0.90°)

| Kaynak | Doğrultu − GPS medyan \|e\| | RMS | Dönüşte RMS | Yuvarlanma − ZED medyan / RMS | Yunuslama − ZED medyan / RMS | Yaw − ZED RMS |
|---|---:|---:|---:|---:|---:|---:|
| tekerlek | 1.41 | 3.38 | 5.98 | 0.62 / 1.33 | 0.90 / 3.12 | 1.23 |
| tekerlek + IMU | 1.34 | 3.19 | 5.58 | 0.11 / 0.19 | 0.17 / 0.36 | 0.22 |
| başvuru | 1.37 | 3.27 | 5.73 | 0.06 / 0.11 | 0.08 / 0.17 | 0.15 |

**01** (2554 pencere; gerçek |Δyuvarlanma| medyan 0.65°, |Δyunuslama| medyan 0.90°)

| Kaynak | Doğrultu − GPS medyan \|e\| | RMS | Dönüşte RMS | Yuvarlanma − ZED medyan / RMS | Yunuslama − ZED medyan / RMS | Yaw − ZED RMS |
|---|---:|---:|---:|---:|---:|---:|
| tekerlek | 1.29 | 3.24 | 5.34 | 0.65 / 1.33 | 0.90 / 2.19 | 1.16 |
| tekerlek + IMU | 1.22 | 3.22 | 5.33 | 0.12 / 0.31 | 0.18 / 0.60 | 0.39 |
| başvuru | 1.19 | 3.04 | 5.02 | 0.13 / 0.29 | 0.17 / 0.53 | 0.34 |

GPS'e karşı doğrultu farkı üç kaynakta da ~1.2–1.4° medyan: bu ölçekte GPS gidişinin kendi gürültüsü baskın. ZED
jiroskobuna karşı tekerlek + IMU başvuruya yakın; tekerlek eğim değişimini hiç taşımıyor.

### 3b. H8 derinlik testi (scripts/lu_ekf/teker_imu_h8.sh, teker_imu_ozet.py)

LU = 10 (nokta sınırı yok), maskeli PG M_a25_i5 (pg_son ayarı), saklanan halkalar; bütün kayıt, saniyede bir kare.
Aktarım: tekerlek (H10s), tekerlek + IMU (H10@ti), başvuru (H10@ref). Hata: PG yayınının saklanan noktadaki derinliği −
noktanın derinliği; eşli: üçünde de geçerli noktalar.

**04** (771 kare, 3425691 saklanan nokta, eşli 1870775)

| Aktarım | LiDAR pikseli/kare | Gökyüzüne düşen LiDAR % | Ort. \|e\| (m) | Medyan göreli % | Yanlılık (m) |
|---|---:|---:|---:|---:|---:|
| tekerlek | 47406 | 2.18 | 1.172 | 9.99 | +0.818 |
| tekerlek + IMU | 50102 | 1.60 | 1.081 | 9.07 | +0.723 |
| başvuru | 51226 | 1.66 | 1.094 | 9.23 | +0.729 |

| Fark | Ort. \|e\| (m) | %95 GA (kare bootstrap) |
|---|---:|---|
| tekerlek + IMU − tekerlek | -0.092 | [-0.108, -0.076] |
| tekerlek + IMU − başvuru | -0.013 | [-0.017, -0.010] |
| tekerlek − başvuru | +0.078 | [+0.062, +0.095] |

Görünür LiDAR pikseline uzaklığa göre (her aktarım kendi uzaklığıyla; kümeler farklı, satır içi karşılaştırma dikkatle):

| Uzaklık (px) | tekerlek: n, ort. \|e\|, medyan göreli % | tekerlek + IMU | başvuru |
|---|---|---|---|
| 0–1 | 339271, 1.211, 11.85 | 474973, 0.938, 6.86 | 472365, 0.941, 7.20 |
| 1–2 | 238171, 1.055, 10.67 | 322965, 1.041, 9.24 | 317199, 0.982, 9.13 |
| 2–3 | 177967, 0.982, 9.89 | 267941, 0.994, 9.15 | 262259, 0.953, 9.09 |
| 3–5 | 169196, 1.112, 10.65 | 281866, 1.029, 9.38 | 280810, 1.041, 9.45 |
| 5–10 | 235945, 1.397, 11.18 | 293667, 1.199, 10.00 | 312875, 1.342, 10.57 |
| 10–20 | 579799, 1.239, 9.32 | 281133, 1.322, 9.72 | 280447, 1.354, 9.89 |
| 20–∞ | 182075, 1.051, 7.68 | 32168, 1.257, 10.20 | 29982, 1.229, 10.40 |

**01** (1269 kare, 6034830 saklanan nokta, eşli 3956916)

| Aktarım | LiDAR pikseli/kare | Gökyüzüne düşen LiDAR % | Ort. \|e\| (m) | Medyan göreli % | Yanlılık (m) |
|---|---:|---:|---:|---:|---:|
| tekerlek | 43726 | 3.60 | 0.646 | 5.00 | +0.217 |
| tekerlek + IMU | 47048 | 2.66 | 0.598 | 4.66 | +0.174 |
| başvuru | 48041 | 2.46 | 0.588 | 4.62 | +0.165 |

| Fark | Ort. \|e\| (m) | %95 GA (kare bootstrap) |
|---|---:|---|
| tekerlek + IMU − tekerlek | -0.048 | [-0.058, -0.039] |
| tekerlek + IMU − başvuru | +0.010 | [+0.007, +0.014] |
| tekerlek − başvuru | +0.058 | [+0.048, +0.069] |

Görünür LiDAR pikseline uzaklığa göre (her aktarım kendi uzaklığıyla; kümeler farklı, satır içi karşılaştırma dikkatle):

| Uzaklık (px) | tekerlek: n, ort. \|e\|, medyan göreli % | tekerlek + IMU | başvuru |
|---|---|---|---|
| 0–1 | 584576, 0.726, 6.57 | 960448, 0.740, 4.17 | 969744, 0.686, 3.85 |
| 1–2 | 421674, 0.323, 5.00 | 685776, 0.508, 4.53 | 679900, 0.487, 4.52 |
| 2–3 | 310583, 0.333, 4.91 | 552212, 0.479, 4.66 | 542142, 0.466, 4.67 |
| 3–5 | 295775, 0.564, 5.45 | 594024, 0.507, 4.82 | 588130, 0.517, 4.86 |
| 5–10 | 480503, 0.863, 5.07 | 660978, 0.642, 4.96 | 676016, 0.646, 5.02 |
| 10–20 | 1409432, 0.816, 4.88 | 477578, 0.865, 5.02 | 478547, 0.870, 5.07 |
| 20–∞ | 523703, 0.510, 4.22 | 134231, 0.738, 5.25 | 131635, 0.734, 5.28 |

Tekerlek aktarımında saklanan noktaların çoğu görünür LiDAR'dan 10–20 px uzakta (komşu halka). Tekerlek eğimi
taşımadığı için önceki taramaların halkaları şimdiki taramanınkilerle aynı satırlara düşüyor, aradaki boşluğu
doldurmuyor. EKF ve başvuruda önceki taramalar halkalar arasına dağılıyor.

**Karar (§0):** tekerlek + IMU iki dizide de tekerlekten iyi: 04 −0.092 m [−0.108, −0.076], 01 −0.048 m [−0.058, −0.039].
Odometri koşuları yapılacak (A'nın değerlendirmesi bittikten sonra).

## 4. Odometri: tarama sayısı x poz kaynağı ızgarası (kullanıcının eki, 2026-12-16; koşulardan önce yazıldı)

### Tasarım

- **Kollar** (aynı koşuda, 04 ve 01'de 6'şar koşu):
  - ZED;
  - maskeli PG, {5, 10} tarama × {tekerlek, tekerlek + Microstrain IMU, başvuru (ref_C)}: `pg_ideal_teker`,
    `pg_ideal_ti`, `pg_ideal`, `pg_ideal_teker10`, `pg_ideal_ti10`, `pg_ideal10`.
- **Aynı düğüm:** altı PG kolu `ideal_lidar` (deskew, TUM'da ara değer, LiDAR kolu) + pg_son PG ayarıyla çalışıyor;
  yalnız tarama sayısı ve poz dosyası değişiyor. Tekerlek + IMU pozları çevrimdışı EKF'nin TUM'u (§2; canlı kol
  `pg_teker_imu` ile aynı düğümler ve ayar).
  - Canlı LU kolları (`pg_teker`, `pg_teker_imu`: deskew yok, en yakın odometri iletisi, LiDAR kolu yok,
    LU_MAX_NOKTA 32000) ızgarada yok. Ayarları ideal_lidar kollarınınkinden farklı.
- **Görünürlük denetimi** altı kolda açık (PG_VISIBILITY=true, tau 0.2). Atılan nokta payı PG günlüğünden kol başına
  raporlanıyor.
- **Mevcut kolları yeniden kullanma:** çözünürlük deneyinin 5 taramalı `pg_ideal` ve `pg_ideal_teker` koşuları
  görünürlük denetimi kapalıyken yapılmıştı. Ayar aynı değil, yeniden kullanılmadı; altı kol aynı koşularda baştan.
- **Ortak RTAB-Map ayarı** çözünürlük deneyiyle aynı: ZED_IMU_GOVDE=true, ODOM_SIFIRLA=1, ODOM_BILGI=true, ICP yok,
  KUCUK_SHM_PROFIL, hız 1.0.
- **Koşu düzeni:**
  - önce 150 s'lik kuru başlatma; kare düşmesi ölçütü `results/cozunurluk/kare.py` (zed ≥ 599/dk, öteki kollar
    ≥ zed − 3);
  - her koşudan önce ros2 daemon durdurulur ve fastdds shm temizlenir; koşular arasında 60 s;
  - ağır değerlendirme (TartanGround) sürerken odometri koşulmaz.
- Koşucu `scripts/lu_ekf/izgara_kos.sh`; özet `scripts/lu_ekf/izgara_ozet.py`.

### Ölçüler ve testler (n = 6, aynı koşu eşli; işaret testi ve tam permütasyon testi, iki yanlı)

- **Kol başına:** yatay APE (kayıp > %5 ise yok), yol oranı, iz kaybı (bölüm, süre), RPE öteleme ve yön (10 m),
  kare oranı.
- **İstenen farklar** (yeni = tekerlek + IMU, 10 tarama):
  - yeni − şimdiki (tekerlek, 10 tarama);
  - yeni − ZED;
  - yeni − I16 (başvuru, 5 tarama = `pg_ideal`).
- **Tarama sayısının etkisi:** 10 − 5, her poz kaynağında; ana etki üç kaynağın ortalaması.
- **Poz kaynağının etkisi:** aynı tarama sayısında kaynak farkları; ana etki iki tarama sayısının ortalaması.
- **Etkileşim:** (başvuru − tekerlek) 10 taramada − 5 taramada.
- **"İyileştirir" demek için:** 6 koşunun hepsinde aynı işaret (işaret testi p = 0.031) ve APE'de ortalama fark
  ≥ 0.5 m; RPE'de göreli fark ≥ %10. Çözünürlük deneyinin kuralıyla aynı.

### 3c. H8, ızgara ve görünürlük denetimi (faz1 --gorunurluk 0.2; koşulardan sonra eklendi)

Aynı test, 6 girdi: {5, 10} tarama × {tekerlek, tekerlek + IMU, başvuru}; birikmiş buluta PG düğümünün görünürlük
denetimi (en yeni taramanın saklanmayan halkaları başvuru). Ort. |e| eşli noktalarda (bütün girdilerde PG geçerli).
Görünürlüksüz 10 taramalı değerler §3b'den (eşli küme neredeyse aynı).

| Girdi (poz, tarama) | 04: LiDAR px/kare | görünürlüğün attığı % | ort. \|e\| (m) | görünürlüksüz | 01: LiDAR px/kare | görünürlüğün attığı % | ort. \|e\| (m) | görünürlüksüz |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| tekerlek, 5 | 26093 | 4.6 | 1.176 | – | 24557 | 3.3 | 0.590 | – |
| tekerlek + IMU, 5 | 28333 | 2.9 | 1.148 | – | 26820 | 1.9 | 0.578 | – |
| başvuru, 5 | 28483 | 3.2 | 1.154 | – | 27124 | 1.8 | 0.574 | – |
| tekerlek, 10 | 44193 | 6.6 | 1.122 | 1.172 | 41653 | 5.1 | 0.592 | 0.646 |
| tekerlek + IMU, 10 | 48604 | 4.4 | 1.073 | 1.081 | 46024 | 3.4 | 0.567 | 0.598 |
| başvuru, 10 | 49534 | 4.8 | 1.084 | 1.094 | 47176 | 3.4 | 0.560 | 0.588 |

| Etki (eşli, ort. \|e\| farkı, m; %95 GA kare bootstrap) | 04 | 01 |
|---|---|---|
| poz, 5 tarama: tekerlek + IMU − tekerlek | -0.028 [-0.035, -0.021] | -0.013 [-0.015, -0.010] |
| poz, 5 tarama: tekerlek + IMU − başvuru | -0.006 [-0.009, -0.003] | +0.004 [+0.002, +0.005] |
| poz, 5 tarama: tekerlek − başvuru | +0.022 [+0.015, +0.030] | +0.016 [+0.014, +0.019] |
| poz, 10 tarama: tekerlek + IMU − tekerlek | -0.049 [-0.059, -0.039] | -0.024 [-0.028, -0.021] |
| poz, 10 tarama: tekerlek + IMU − başvuru | -0.011 [-0.014, -0.007] | +0.008 [+0.005, +0.010] |
| poz, 10 tarama: tekerlek − başvuru | +0.038 [+0.028, +0.049] | +0.032 [+0.028, +0.036] |
| tarama sayısı, tekerlek: 10 − 5 | -0.054 [-0.061, -0.047] | +0.001 [-0.000, +0.003] |
| tarama sayısı, tekerlek + IMU: 10 − 5 | -0.075 [-0.082, -0.068] | -0.011 [-0.013, -0.008] |
| tarama sayısı, başvuru: 10 − 5 | -0.070 [-0.077, -0.063] | -0.015 [-0.017, -0.013] |
| tarama sayısı ana etkisi (10 − 5, kaynakların ortalaması) | -0.066 [-0.073, -0.060] | -0.008 [-0.010, -0.006] |
| poz ana etkisi: tekerlek + IMU − tekerlek (tarama sayılarının ortalaması) | -0.039 [-0.047, -0.031] | -0.019 [-0.022, -0.016] |
| poz ana etkisi: başvuru − tekerlek (tarama sayılarının ortalaması) | -0.030 [-0.040, -0.022] | -0.024 [-0.028, -0.021] |
| poz ana etkisi: tekerlek + IMU − başvuru (tarama sayılarının ortalaması) | -0.008 [-0.011, -0.005] | +0.006 [+0.004, +0.007] |
| etkileşim: (başvuru − tekerlek) 10 taramada − 5 taramada | -0.016 [-0.021, -0.011] | -0.016 [-0.018, -0.014] |
| tekerlek + IMU 10 tarama − başvuru 5 tarama (I16 kolu) | -0.081 [-0.089, -0.073] | -0.007 [-0.009, -0.004] |

- Poz kaynağının etkisi iki dizide de aynı yönde: tekerlek + IMU ve başvuru tekerlekten iyi, 10 taramada daha çok.
  Tekerlek + IMU ile başvuru arasındaki fark küçük ve iki dizide ters işaretli (04 −0.008, 01 +0.006 m).
- Tarama sayısının etkisi (10 − 5) 04'te −0.054…−0.075 m. 01'de tekerlekle 0 (+0.001 [−0.000, +0.003]), IMU ve
  başvuruyla −0.011 / −0.015 m. Kötü pozla tarama biriktirmek 01'de kazanç getirmiyor (etkileşim iki dizide −0.016 m).
- Görünürlük denetimi birikmiş noktaların %1.8–6.6'sını atıyor (tekerlekte daha çok). 04'te 10 taramalı ort. |e|'yi
  tekerlekte 1.172 → 1.122, IMU'da 1.081 → 1.073, başvuruda 1.094 → 1.084 m indiriyor; 01'de 0.646 → 0.592,
  0.598 → 0.567, 0.588 → 0.560 m.
- Bunlar derinlik ölçüsü; odometriye nasıl yansıdığını §4'teki koşular gösterecek.

### Kuru başlatma (04, 150 s, `ti04_kuru1`)

- **Yük:** ortalama 13–26 (32 çekirdek), GPU %50–60.
- **PG düğümleri:** altısı da her dakikada 604 / 595 çıktı verdi (öteki PG düğümleri gibi, ZED–LiDAR eşleme kaybı).
  Geri çağırma süresi p50 58–62 ms, p99 79–82 ms (100 ms'nin altında).
- **Görsel kollar:** dakikada 581–595 kare, zed 593–600. Kollar zed'in en çok 12 kare (%2) gerisinde; çözünürlük deneyinin
  kabul ettiği düzey (≤ %2.5) içinde. Kare oranı 0.983–0.994.
- **Görünürlük denetimi:**
  - attığı pay: 5 taramada %2.6–4.4, 10 taramada %3.7–6.2;
  - en yeni ham taraması bulunamayan kare ~1400'de 25–32 (o kareler denetimsiz geçiyor).
- `citrusfarm_degerlendir.sh` yeni kolları tanımıyordu; eklendi (commit aşağıda). Kuru başlatmanın APE'si
  kullanılmıyor. Tam koşular başladı: 04 ve 01 sırayla, 6'şar.
