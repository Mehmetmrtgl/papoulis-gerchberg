# CitrusFarm final koşuları (gece serisi, 2026-12-16/17)

- Betik: `scripts/son_gece.sh 10` → `scripts/son_kos.sh`.
- Koşular: son04_1..10 ve son01_1..10. 04 ve 01 sırayla; koşular arasında 60 s, ros2 daemon durdurulup shm temizlenerek.
- Özet: `scripts/final_ozet.py` → `results/final/ozet.{md,json}`. Şekiller ve tablolar `make_all.py` ile.

## Kollar (hepsi aynı oynatmada)

| kol | açıklama |
|---|---|
| Stereo (ZED) | `zed` |
| Sparse LiDAR, 1 scan | `seyrek_ti1`: 16 halka, 1 tarama, PG yok |
| Sparse LiDAR, 10 scans | `seyrek_ti10`: 16 halka, 10 tarama, PG yok |
| Fused 10 scans (final) | `pg_ideal_ti10`: final yöntem |

- Seyrek kollar final yöntemle aynı zinciri kullanır (ideal_lidar): tekerlek + Microstrain IMU EKF pozları, deskew ve
  görünürlük denetimi (tau 0.2, 1800 açı bölmesi). Tek fark PG yok; derinlik görünürlük filtresinden sonraki LiDAR
  görüntüsü.
- Ortak ayarlar: RTAB-Map çözünürlük deneyindeki gibi (ODOM_SIFIRLA=1, ZED_IMU_GOVDE=true, küçük shm profili),
  hız 1.0, kaydın tamamı.
- Metrikler: yatay APE (birincil), yol oranı, iz kaybı, RPE (10 m).
  - Kayıp payı > %5 olan kol-koşunun "yatay APE"si boş kalır. "Ham APE" geçerli pozlarla hesaplanır.

## Sonuçlar (10 koşu; ortalama [en az – en çok])

| dizi | kol | yatay APE (m) | yol oranı | kayıp bölümü | RPE öteleme (%) | RPE yön (°/10 m) |
|---|---|---|---|---|---|---|
| 04_13D | Stereo (ZED) | 6.08 [5.89–6.17] | 0.993 | 35.3 | 2.92 | 2.13 |
| | Sparse LiDAR, 1 scan | iz 10/10 koşuda kayıp (769 s'nin 757 s'si); ham 23.1 | 0.009 | 2554 | — | — |
| | Sparse LiDAR, 10 scans | 4.16 [4.05–4.22] | 0.974 | 10.0 | 4.05 | 2.25 |
| | Fused 10 scans (final) | **3.95 [3.95–3.95]** | 1.019 | 0.0 | 2.68 | 1.79 |
| 01_13B | Stereo (ZED) | 4.68 [3.98–5.32] | 1.013 | 0.0 | 2.46 | 1.92 |
| | Sparse LiDAR, 1 scan | iz 10/10 koşuda kayıp (1287 s'nin 1278 s'si); ham 65.2 | 0.003 | 4336 | — | — |
| | Sparse LiDAR, 10 scans | 6.78 [5.90–7.42] | 1.024 | 5.6 | 3.45 | 1.82 |
| | Fused 10 scans (final) | **2.66 [1.89–3.52]** | 1.024 | 0.0 | 3.04 | 1.86 |

## Eşli testler (n = 10, koşu başına A − B; işaret testi p / kesin permütasyon p)

| dizi | A − B | yatay APE (m) | A < B | p (işaret / perm.) | not |
|---|---|---|---|---|---|
| 04 | final − ZED | −2.14 | 10/10 | 0.002 / 0.002 | RPE öteleme −0.14 %, yön −0.33 °/10 m (10/10) |
| 04 | final − seyrek 1 tarama | −19.18 (ham) | 10/10 | 0.002 / 0.002 | seyrek 1 tarama her koşuda izini kaybediyor |
| 04 | final − seyrek 10 tarama | −0.22 | 10/10 | 0.002 / 0.002 | RPE öteleme −1.58 %, yön −0.58 (10/10) |
| 04 | seyrek 10 − seyrek 1 | −18.96 (ham) | 10/10 | 0.002 / 0.002 | kayıp süresi −754 s |
| 01 | final − ZED | −2.02 | 10/10 | 0.002 / 0.002 | RPE öteleme **+0.58 %** (ZED 10/10 düşük), yön −0.06 (10/10) |
| 01 | final − seyrek 1 tarama | −62.50 (ham) | 10/10 | 0.002 / 0.002 | seyrek 1 tarama her koşuda izini kaybediyor |
| 01 | final − seyrek 10 tarama | −4.12 | 10/10 | 0.002 / 0.002 | yol oranı farkı 0; RPE öteleme −0.43; yön **+0.02** (seyrek 10 10/10 düşük) |
| 01 | seyrek 10 − seyrek 1 | −58.38 (ham) | 10/10 | 0.002 / 0.002 | kayıp süresi −1276 s |

- n = 10'da iki yönlü işaret testinin ve permütasyon testinin alabileceği en küçük p 0.002 (2 / 2¹⁰).
- 1 taramalı seyrek kol için "ham APE" anlamlı bir konum hatası değil: kol zamanın %98–99'unda izini kaybediyor.

## Tutarlılık denetimi: önceki ızgara koşuları (ti04_1..6, ti01_1..6; aynı zed ve final kolları, 7 kol birlikte)

| dizi | kol | yeni | önceki | fark | iki örneklem perm. p |
|---|---|---|---|---|---|
| 04 | ZED | 6.08 [5.89–6.17] | 5.99 [5.76–6.26] | +0.09 | 0.187 |
| 04 | final | 3.95 [3.95–3.95] | 4.13 [4.01–4.34] | −0.19 | < 0.001 |
| 04 | final − ZED (eşli) | −2.14 | −1.86 | −0.28 | 0.002 |
| 01 | ZED | 4.68 [3.98–5.32] | 4.96 [4.60–5.42] | −0.28 | 0.134 |
| 01 | final | 2.66 [1.89–3.52] | 3.23 [2.69–3.95] | −0.56 | 0.048 |
| 01 | final − ZED (eşli) | −2.02 | −1.74 | −0.28 | 0.394 |

- ZED iki dizide de önceki koşularla tutarlı.
- Final kol 01'de tutarlı: önceki ortalama yeni aralığın içinde.
- **04'te final kol 10 koşunun hepsinde aynı sonucu verdi** (7623 poz, APE 3.95 m). Önceki 6 ızgara koşusunda poz sayısı
  7619–7624 arasında değişiyordu, APE 4.01–4.34 m idi.
  - Izgara koşularında 7 kol birlikte çalışıyordu; burada 4 kol var.
  - En olası açıklama: daha az yükle final kol her koşuda aynı kareleri alıyor ve RTAB-Map aynı girdide aynı sonucu
    veriyor.
  - Bu, 04'teki final kolun koşular arası yayılımının bu düzende sıfır olduğu anlamına geliyor. Eşli testler buna
    rağmen geçerli: ZED ve seyrek 10 tarama kolu koşudan koşuya değişiyor.

## Notlar

- **son01_1'in değerlendirmesi ilk seferde kesildi.** Seri sürerken container'da çalıştırdığım KITTI EKF işleri,
  `stop_inside.sh`'nin süreç desenine (`ros2 run`, `ekf_node`, `rtabmap`) uydu. Durdurmanın KILL adımı evo_ape'yi de
  öldürdü.
  - Koşunun kendisi etkilenmedi: kare sayıları öteki koşularla aynı.
  - Seri bitince yeniden değerlendirildi (`results/son01_1.yeniden.log`).
- **ZED'in kare eksikleri her 04 koşusunda aynı dakikalarda** (0, 3, 7, 8, 10, 11. dakikalar; 591–597/600). Yani kayıttan
  geliyor, yükten değil.
- **Seyrek 1 tarama kolu her koşuda karelerin ~%68'ini işliyor** (04: 0.681–0.685, 01: 0.679–0.682). Bu kolun kendi
  özelliği; kuru başlatmada da aynıydı.

## Saklı halka derinliği, final yöntem (2026-12-17)

`scripts/pg_harness/final_h8.sh <04|01>` ve `final_h8_ozet.py`. Çıktı: `results/cf_final_derinlik/ozet.{md,json}`.
Makale çıktıları: `fig_cf_depth.py`. Bunlar `depth_citrusfarm.tex`, `cf_depth_accuracy_bars` ve `cf_depth_panels`'i üretir;
port edilen sunum figürleri a1/b1 artık kullanılmıyor.

**Ayar**
- faz1.py'ye `--deskew ti` eklendi. Final kolun ideal_lidar birikimiyle aynı: nokta zamanları "son", dönüş 0.1 s,
  LiDAR ofseti. Eşdeğerlik denetimi: aynı nokta sayısı, en büyük fark 7.6e-6 m.
- Pozlar: `results/microstrain/ekf/<D>.tum`. Görünürlük tau 0.2. Maskeli PG M_a25_i5.
- Kareler: bütün kayıt, saniyede bir. Her 4. halka sırayla saklı (dört düzen).
- %95 aralık: 10 s'lik blok bootstrap'ı.

**Kümeler**
- **Tüm noktalar.**
- **> 2 px LiDAR'dan:** Sparse LiDAR bu kümede hiçbir noktayı kapsamaz.
- **ORB:** maskesiz ORB noktasına ≤ 2 px.

**Sonuç (tüm noktalar; |e|/z medyanı %, ortalama |e| m, sapma m)**

| Kol | 04 | 01 |
|---|---|---|
| ZED | %10.2 / 1.22 / +0.85, kapsam %54.7 | %5.04 / 0.59 / +0.14, kapsam %65.6 |
| Sparse 10 | %4.3 / 0.53 / +0.07, kapsam %5.6 | %3.8 / 0.94 / +0.24, kapsam %6.0 |
| Final | %8.6 / 1.05 / +0.67, kapsam %57.2 | %4.5 / 0.60 / +0.14, kapsam %67.6 |

- **> 2 px kümesi:** final ZED'den biraz daha düşük medyan verir (04: 9.6 [8.9, 10.4] ve 10.0 [9.2, 10.8]; 01: 4.77 ve
  4.97). Aralıklar örtüşüyor.
- **ORB:** final kapsamı ZED'in yaklaşık 1.6–1.8 katı (04: %10.4 ve %5.9; 01: %13.8 ve %8.8).
- Saklı LiDAR yer gerçeği değil. Sıralama iddiası yok.
