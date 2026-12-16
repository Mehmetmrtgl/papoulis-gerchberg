# Çözünürlük deneyi: sonuçlar (danışman planı, results/plan_cozunurluk.md)

Başladı 2026-12-15 22:51. Bu dosya her bloktan sonra güncellenir; kopyası `docs/cozunurluk_sonuc.md` (commit'li).

Onaylanan değişiklikler (kullanıcı, 2026-12-15):
- Her halka sayısı için üç PG kolu: 1 tarama (`pg_son` ayarı), 10 tarama tekerlekle taşıma (`pg_teker`), ideal (şimdiki + 4
  önceki tarama, referans pozla).
- 04'te `pg_ekf` yok.
- Sıra: kod + çevrimdışı hazırlık → 04 görsel → 01 görsel → ICP ve kamerasız tabanlar.

Benim eklediğim bir kol: `pg_ideal_teker`. Aynı ideal_lidar düğümü, aynı 5 tarama ve deskew; yalnız pozlar tekerlek
odometrisinden. `pg_ideal` ile `pg_teker` arasında hem poz kaynağı hem tarama sayısı (5 ↔ 10) değişiyor; poz kalitesini tek
başına `pg_ideal_teker` ↔ `pg_ideal` ayırıyor.

## 1. Hazırlık (çevrimdışı, koşu yok)

### 1a. Ham kayıtlardan yeni konular

`scripts/ref_poz/cikar_ros1.py` (host, rosbags), `/dataset/mehmet/citrus_farm/<dizi>/base_*.bag` + `odom_*.bag`:

| Dizi | GX5 IMU (`/microstrain/imu/data`) | Piksi fix | Piksi alıcı durumu | Tekerlek |
|---|---|---|---|---|
| 04 | 153 903 (~200 Hz) | 7 694, hepsi durum 2 | 10 005, hepsi `FIXED_RTK` | 38 453 |
| 01 | 257 428 | 12 869, hepsi durum 2 | 16 734, hepsi `FIXED_RTK` | 64 330 |

İki dizide de RTK çözümü baştan sona sabit (fixed); hiçbir GPS örneğinin ağırlığını düşürmek gerekmedi.

### 1b. Referans poz yumuşatıcısı (C seçeneği)

`scripts/ref_poz/yumusat.py`. GPS-RTK konumu + GX5 jiroskobu ve ivmeölçeri + tekerlek ileri hızı; ileri–geri (RTS).
- GX5 → base_link dönmesi TF zincirinden (velodyne → flir_blackfly → microstrain_link).
- Yönelim: sapması dururken ölçülmüş jiroskobun integrali. Üstüne yavaş bir düzeltme: yuvarlanma ve yunuslama ivmeölçerden,
  doğrultu GPS izinin gidişinden (Gauss, σ = 20 s).
- Konum: anten konumu − R·kol, tekerlek hızı girdi, eksen başına Kalman + RTS, 100 Hz.
- Gecikmeler (hepsi ZED jiroskobunun zaman çizgisine göre):
  - GX5 – ZED jiroskobu çapraz ilintisinden;
  - tekerlek – jiroskop yön hızından;
  - GPS: GPS artığını en küçük yapan değer, 0.03–0.15 s ızgarasında. Hız ilintisi 04'te 0.033 s, 01'de 0.062 s verdi;
    artık 04'te 0.08 s'de, 01'de 0.06 s'de en küçük.

Denetim (`results/ref_poz/<dizi>/rapor.json`):

| Ölçü | 04 | 01 |
|---|---|---|
| GX5 yerçekimi, dururken gövde z'sinden açı | 2.4° | 0.8° |
| GX5 ↔ ZED jiroskobu ilinti / eksen farkı | 0.998 / 0.53° | 0.976 / 0.34° |
| GX5 gecikmesi (ZED'e göre) | +9 ms | |
| Tekerlek gecikmesi (jiroskoba göre) | 115 ms | 95 ms |
| Tekerlek ölçeği (düz kesim, GPS / tekerlek) | 0.889 | 0.892 |
| GPS artığı (anten), yatay ortanca / p95 / en çok | 0.70 / 2.1 / 6.2 cm | 0.75 / 2.3 / 7.2 cm |
| GPS artığı, düşey ortanca / p95 | 0.47 / 1.8 cm | 0.34 / 1.2 cm |
| Doğrultu − GPS gidişi (düz, ≥ 0.3 m/s), ortanca / p95 mutlak | 0.47° / 1.9° | 0.41° / 1.6° |
| Yavaş düzeltmenin 0.4 s'deki değişimi, en çok | 0.031° | 0.061° |
| 0.4 s göreli öteleme − GPS, ortanca / p95 | 1.5 / 5.7 cm | 1.6 / 6.2 cm |

Doğrultu − GPS gidişi farkı çoğunlukla GPS gidişinin gürültüsü: 1 s tabanda 1 cm konum gürültüsü ~0.8° eder.

### 1c. Yönelim seçeneklerinin karşılaştırması

0.4 s'lik göreli doğrultu, bağımsız ZED jiroskobunun integraline göre (ZED IMU'su yumuşatıcıya girmiyor):

| Seçenek | 04 ortanca / p95 | 04 dönüşte ortanca | 01 ortanca / p95 | 01 dönüşte ortanca |
|---|---|---|---|---|
| C: GPS + GX5 + tekerlek yumuşatıcısı | **0.04° / 0.23°** | **0.08°** | **0.08° / 0.47°** | **0.15°** |
| A: doğrultu GPS izinden (1 s taban) | 0.72° / 3.15° | 1.50° | 0.68° / 3.09° | 1.45° |
| tekerlek odometrisi | 0.28° / 1.21° | 0.41° | 0.31° / 1.12° | 0.44° |

İdeal bulutun tutarlılığı (`scripts/ref_poz/ideal_denetim.py`, 04, üç 15 s'lik pencere, 73 an). k − 4. tarama şimdiki taramaya
taşınıyor; taşınan noktaların (2–25 m) şimdiki taramaya en yakın komşu uzaklığının ortancası ölçülüyor. Değerler örnekleme
aralığını da içeriyor; yalnız satırlar arası fark anlamlı. LiDAR gerçek değer değil; bu bir tutarlılık denetimi.

| Poz kaynağı | Hepsi | Dönüşte (≥ 5° / 0.4 s, 6 an) | Düzde | k − 1 |
|---|---|---|---|---|
| C + deskew (I16'nın kullandığı) | **9.19 cm** | **11.03** | **9.14** | **7.78** |
| A + deskew | 9.81 | 16.47 | 9.68 | 8.14 |
| tekerlek + deskew | 10.60 | 12.35 | 10.49 | 8.10 |
| tekerlek, deskew yok (LU'nun yaptığı) | 10.66 | 13.23 | 10.66 | 7.96 |
| C, deskew yok | 10.14 | 12.53 | 9.99 | 8.63 |
| C + deskew, damga taramanın başı sayılırsa | 11.00 | 14.04 | 10.85 | 9.80 |

Sonuç: **C seçildi.** Göreli dönmede A'dan ~15–20 kat, tekerlekten ~5–7 kat daha tutarlı; bulut tutarlılığında da en iyisi.
- Tarama damgası taramanın sonu sayıldı (`damga_kurali=son`). Veri bunu destekliyor: başı sayılınca tutarlılık 9.2 → 11.0 cm
  kötüleşiyor.
- Taramalarda nokta zamanı yok. Zaman azimuttan üretildi: VLP-16 saat yönünde dönüyor; tarama ~358° süpürüyor, başlangıç
  açısı taramadan taramaya kayıyor. Nokta sırası ile açı ilintisi 0.9996–0.9999.

### 1d. Kod (hepsi varsayılan kapalı; ayrı commit'ler, `hipotez-testleri`)

- 1bbb458 `lu.launch.py`: `pc_topic` argümanı.
- 7a315d3 `lidar_halka` düğümü: R8 = halkalar 0, 2, …, 14; R4 = 0, 4, 8, 12.
- e8f068b `scripts/ref_poz/`: çıkarım, yumuşatıcı, ideal bulut denetimi.
- d88afb0 `ideal_lidar` düğümü (n tarama, TUM pozlarıyla, azimuttan zaman, deskew) ve `odom_tf` (tekerlek → TF).
- c85eb97 ideal_lidar, lidar_halka: BLAS tek iş parçacığı.
- 7f93775 hat dosyası ve betikler: yeni `GORSEL_DENEY` kolları, `IDEAL_TUM`, `IDEAL_TEKER_TUM`, `ICP_HALKA`, `KAMERASIZ`,
  `OYNAT_KONULAR`, `KUCUK_SHM_PROFIL`, `ANA_PG`; değerlendirme listeleri; `scripts/cozunurluk_ozet.py`.
- 22f6a79 ideal_lidar, lidar_halka: bulut verisi `array.array` ile (rclpy'de `bytes` ataması 1.6 MB'ta 80 ms).

## 2. Kuru başlatmalar (04) ve oturum kararı

Birleşik oturum (planın kısaltması): zed, pg + 15 deney kolu (10 PG kolu, 5 seyrek kol); 17 görsel odometri, 11 PG düğümü.
- 1. deneme: maskesiz seyrek kollar açılmadı. `Vis/DepthAsMask` RTAB-Map'te metin parametresi; bool verilince düğüm çöktü.
  Düzeltildi.
- 2. deneme: container'ın 8 GB `/dev/shm`'i doldu ("Problem creating RTPSParticipant"). Önceki koşulardan kalmış bayat Fast DDS
  bölütleri yer tutuyordu (7.9 GB). `fastdds shm clean` ile temizlendi; artık her koşudan önce temizleniyor. Ek pay için
  deney kollarının odometri süreçleri küçük bölütlü bir profille koşuyor (`KUCUK_SHM_PROFIL`, varsayılan kapalı).
- 3. deneme (`cz04_kuru`): yük ortalaması 32 çekirdekte ~130. Ana neden ideal_lidar düğümleri: numpy'nin çok iş parçacıklı
  BLAS'ı her birinde 3–5 çekirdek yiyordu. Tek iş parçacığına indirildi (çevrimdışı ölçüm: tarama başına 11 ms).
- 4. deneme (`cz04_kuru2`): yük ortalaması hâlâ 63–75, GPU %83–95, PG düğümlerinin füzyon süresi ortanca 70–84 ms (g04
  serisinde 29–41 ms). PG düğümleri 16 halkalı ideal bulutlar dışında dakikada ~600 kare yetiştirdi, ama görsel odometri
  kollarının çoğu dakikada 30–300 kare işleyebildi (zed 587–592). **Birleşik oturum kare düşürüyor; kısaltma kullanılamaz.**

Karar: görsel kollar iki oturumda; ana hattın varsayılan PG kolu (`pg`, deneyin parçası değil) kapalı (`ANA_PG=false`,
varsayılan kapalı yeni seçenek). Her oturumda zed başvuru olarak var.
- Oturum A (16 halka ve ideal): `pg_son`, `pg_teker`, `pg_ideal`, `pg_ideal_teker`, `seyrek1` (maskeli), `seyrek1_maskesiz`,
  `seyrek_ideal_maskesiz`. 8 odometri, 4 PG düğümü.
- Oturum B (8 ve 4 halka): `pg_son_r8`, `pg_teker_r8`, `pg_ideal_r8`, `pg_son_r4`, `pg_teker_r4`, `pg_ideal_r4`,
  `seyrek1_r8_maskesiz`, `seyrek1_r4_maskesiz`. 9 odometri, 6 PG düğümü.
- A ile B'deki kollar eşsiz. R8 ↔ R16 gibi oturumlar arası karşılaştırmalar, her kolun aynı koşudaki zed'e göre farkıyla
  yapılır (koşudan koşuya ortak oynamayı kısmen giderir).
- Koşular A ve B sırayla (A_1, B_1, A_2, …): kesilirse iki oturum da eşit sayıda koşuya sahip olur.

İlk tam koşuda (`cz04_A_1`) 16 halkalı ideal kollar yine kare düşürdü (dakikada 464–590, zed 583–597), ama yük
düşüktü (ortalama ~20, GPU %20–30). Neden: ideal_lidar düğümü çıktı bulutunu `bytes` olarak atıyordu; rclpy bu atamada
türü bayt bayt Python'da denetliyor. 135 bin noktalık (1.6 MB) bulutta bu 80 ms tutuyor (ölçüldü; `array.array` ile
0.6 ms), yani düğüm 10 Hz'i ancak yetiştiriyordu. Düzeltildi (commit 22f6a79, çıktı aynı). `cz04_A_1` kenara alındı
(`results/cozunurluk/eski/cz04_A_1_bytes`) ve 04 serisinin sonunda yeniden koşulacak. 8 ve 4 halkalı oturum B
(`cz04_B_1`) temiz geçti: PG kolları zed'in en çok birkaç kare gerisinde.

Sonraki koşularda (A_2 – A_6, B_2 – B_6) PG kolları her dakikada zed'in en çok ~6–15 kare gerisinde (≤ %2.5), PG
düğümleri her karede çıktı verdi. İki istisna:
- `cz04_B_5`: `pg_ideal_r8` ilk 8 dakikada dakikada 292–543 kare aldı (toplam %22 eksik). PG i8 düğümü bütün kareleri
  yayımladı, VO'nun kare başına süresi olağan (ortanca 29 ms); kareler düğümler arası aktarımda kayboldu (o sırada yük
  ortalaması 30–37, öteki koşularda ~20). Koşu kenara alındı (`eski/cz04_B_5_aktarim`), serinin sonunda yeniden koşuluyor.
- `cz04_A_5`: başvuru kolu zed ilk 6 dakikada dakikada 572–585 kare işledi (toplam %1.4 eksik); PG kolları tam. zed'in
  yatay APE'si 6.35 m, son tablodaki öteki 11 koşunun aralığının (5.71–6.31 m) 0.03 m üstünde (2026-12-16 metrik
  denetimi: bu satırda önce `ozet.txt`'teki 3B APE yazılmıştı, 9.10 m ve 9.3–10.1 m). Koşu tutuldu.

Seyrek kollar her iki oturumda da dakikada ~390–430 kare işliyor. Bu yükten bağımsız, kolun kendi özelliği: seyrek
derinlikle VO'nun kare başına süresi p90 ~135–180 ms (PG kollarında ~37 ms). RTAB-Map meşgulken gelen kareyi atlayıp en
yenisine geçiyor. Seyrek kolların sonucu bu yüzden "gerçek zamanda koşturulan seyrek derinlik" olarak okunmalı.

Süre: iki oturum, 6'şar koşu, hız 1.0 → 04 ~2.8 sa, 01 ~4.6 sa. Bu, 8 saati aşıyor. Kullanıcının kuralına göre önce taban
bloklarının koşu sayısı kesilir (ICP ve kamerasız: dizi başına 1 koşu); PG kollarının koşu sayısı kesilmez. Toplamda ~1 saat
taşma bekleniyor.

## 3. 04_13D görsel blok (12 koşu, hız 1.0, 2026-12-15 23:29 – 12-16 02:46)

Koşular: oturum A `cz04_A_1` – `cz04_A_6`, oturum B `cz04_B_1` – `cz04_B_6` (A_1 ve B_5 yeniden koşuldu, bkz. 2). Her
kolda 6 geçerli koşu; kare oranı (kolun poz sayısı / aynı koşudaki zed) PG kollarında 0.967–1.010. Tam tablo ve bütün
eşli karşılaştırmalar: `docs/cozunurluk_ozet04.md` (`scripts/cozunurluk_ozet.py`). Karar kuralı koşudan önce yazıldı:
6 koşunun hepsinde aynı işaret ve APE'de ortalama fark ≥ 0.5 m, RPE'de göreli fark ≥ %10.

### 3a. Kol başına (ortalama [en az – en çok], 6 koşu; zed 12 koşu)

| Kol | Girdi | Yatay APE (m) | Yol oranı | İz kaybı (bölüm / s) | RPE öteleme (%) | RPE yön (°/10 m) |
|---|---|---|---|---|---|---|
| `zed` | ZED derinliği | 6.12 [5.71–6.35] | 0.994 | 35 / 10.7 | 2.92 | 2.15 |
| `pg_son` | PG, R16, 1 tarama | 6.00 [5.67–6.64] | 0.992 | 32 / 9.4 | 3.67 | 2.09 |
| `pg_son_r8` | PG, R8, 1 tarama | 5.75 [5.22–6.29] | 1.001 | 36 / 10.8 | 3.12 | 2.22 |
| `pg_son_r4` | PG, R4, 1 tarama | 7.00 [6.45–7.59] | 1.002 | 34 / 10.3 | 3.07 | 2.20 |
| `pg_teker` | PG, R16, 10 tarama, tekerlek | 4.33 [4.16–4.46] | 1.020 | 4 / 1.2 | 2.94 | 1.98 |
| `pg_teker_r8` | PG, R8, 10 tarama, tekerlek | 4.57 [4.41–4.68] | 0.996 | 15 / 4.5 | 3.90 | 2.04 |
| `pg_teker_r4` | PG, R4, 10 tarama, tekerlek | 5.41 [4.98–5.84] | 1.004 | 26 / 7.8 | 3.15 | 2.15 |
| `pg_ideal` | PG, I16 (5 tarama, referans poz) | 3.79 [3.66–3.81] | 1.017 | 2 / 0.6 | 2.83 | 1.80 |
| `pg_ideal_r8` | PG, I8 | 4.01 [3.73–4.58] | 1.013 | 12 / 3.7 | 2.87 | 1.98 |
| `pg_ideal_r4` | PG, I4 | 5.21 [5.03–5.60] | 0.994 | 21 / 6.3 | 3.72 | 1.98 |
| `pg_ideal_teker` | PG, 5 tarama, tekerlek pozu | 3.69 [3.51–3.81] | 1.017 | 8 / 2.4 | 3.06 | 2.02 |
| `seyrek1` | seyrek R16, maskeli | — (kayıp) | 0.013 | 2560 / 755 | — | — |
| `seyrek1_maskesiz` | seyrek R16 | — (kayıp) | 0.192 | 1890 / 575 | — | — |
| `seyrek1_r8_maskesiz` | seyrek R8 | — (kayıp) | 0.023 | 2443 / 746 | — | — |
| `seyrek1_r4_maskesiz` | seyrek R4 | — (kayıp) | 0.000 | 1713 / 523 | — | — |
| `seyrek_ideal_maskesiz` | seyrek I16 | 22.03 [21.42–22.47] | 0.792 | 108 / 33 | 18.57 | 5.58 |

Kayıt 769 s. Seyrek kollar (I16 dışında) sürenin %68–98'inde kayıp; APE tanımsız. Bu kolların VO'su gerçek zamandan
yavaş (bkz. 2). Yavaşlık ile kayıp birbirine bağlı: iz kaybında VO her karede yeniden eşleştirmeye çalışıyor. 5 taramalı
seyrek I16 ise hem hızlı (dakikada ~585 kare) hem %4 kayıpla koşuyor.

### 3b. Eşli karşılaştırmalar (A − B, negatif = A iyi; 6 koşu)

| Soru | A ↔ B | APE farkı (m) | RPE öteleme (puan) | RPE yön (°/10 m) |
|---|---|---|---|---|
| R8 ↔ R16, 1 tarama* | `pg_son_r8` ↔ `pg_son` | −0.34 [−1.46…+0.63] gürültü içinde | −0.53 **R8 iyi** | +0.15 belirsiz |
| R8 ↔ R16, 10 tarama* | `pg_teker_r8` ↔ `pg_teker` | +0.17 [−0.08…+0.57] gürültü içinde | +0.91 **R16 iyi** | +0.05 gürültü içinde |
| R4 ↔ R16, 1 tarama* | `pg_son_r4` ↔ `pg_son` | +0.92 [+0.35…+1.99] **R16 iyi** | −0.60 **R4 iyi** | +0.11 belirsiz |
| R4 ↔ R16, 10 tarama* | `pg_teker_r4` ↔ `pg_teker` | +1.00 [+0.61…+1.77] **R16 iyi** | +0.13 gürültü içinde | +0.12 belirsiz |
| R16 1 tarama ↔ I16 | `pg_son` ↔ `pg_ideal` | +2.22 [+1.85…+2.97] **I16 iyi** | +0.76 **I16 iyi** | +0.27 **I16 iyi** |
| R16 10 tarama tekerlek ↔ I16 | `pg_teker` ↔ `pg_ideal` | +0.54 [+0.35…+0.70] **I16 iyi** | +0.14 belirsiz | +0.22 **I16 iyi** |
| poz: 5 tarama, tekerlek ↔ referans | `pg_ideal_teker` ↔ `pg_ideal` | −0.10 [−0.30…+0.04] gürültü içinde | +0.23 belirsiz | +0.28 **referans iyi** |
| poz: R8, 10 tarama tekerlek ↔ I8 | `pg_teker_r8` ↔ `pg_ideal_r8` | +0.56 [−0.09…+0.83] gürültü içinde | +1.04 **I8 iyi** | +0.03 gürültü içinde |
| poz: R4, 10 tarama tekerlek ↔ I4 | `pg_teker_r4` ↔ `pg_ideal_r4` | +0.19 [−0.24…+0.66] gürültü içinde | −0.56 **tekerlek iyi** | +0.18 belirsiz |
| PG ↔ seyrek, I16 | `pg_ideal` ↔ `seyrek_ideal_maskesiz` | −18.24 **PG iyi** | −15.82 **PG iyi** | −4.10 **PG iyi** |
| başvuru: R16 1 tarama ↔ ZED | `pg_son` ↔ `zed` | −0.08 gürültü içinde | +0.75 **ZED iyi** | −0.07 belirsiz |
| başvuru: R16 10 tarama ↔ ZED | `pg_teker` ↔ `zed` | −1.76 **PG iyi** | +0.12 belirsiz | −0.12 belirsiz |
| başvuru: I16 ↔ ZED | `pg_ideal` ↔ `zed` | −2.30 **PG iyi** | −0.01 gürültü içinde | −0.34 **PG iyi** |

\* Oturumlar arası: (A − aynı koşunun zed'i) − (B − aynı koşunun zed'i), aynı sıra numaralı koşular.

PG R8 ↔ seyrek R16 (ham 16 halka doğrudan derinlik olarak): seyrek kollar sürenin çoğunda kayıp, APE ve ortak RPE bölümü
yok. Kayıp süresi farkı PG R8 lehine ~570–750 s.

### 3c. 04 için kısa okuma

- **8 halkada PG, ham 16 halkayla aynı mı?** PG'nin kendi 16 halkasıyla karşılaştırınca APE'de fark gürültü içinde (1 tarama
  5.75 ↔ 6.00 m, 10 tarama 4.57 ↔ 4.33 m). RPE ötelemede yön karışık: 1 taramada R8 daha iyi (3.12 ↔ 3.67 %), 10 taramada
  R16 daha iyi (2.94 ↔ 3.90 %). Ham 16 halkayı doğrudan seyrek derinlik olarak verince VO çoğu zaman iz tutamıyor; PG R8
  bundan açıkça iyi. 4 halkada APE ~1 m kötüleşiyor (iki tarama ayarında da, 6/6 koşu).
- **16 halkada PG ideal I16'ya yaklaşıyor mu?** 1 taramada hayır: I16 2.2 m daha iyi (6.00 → 3.79 m), RPE de daha iyi.
  10 tarama tekerlekle aradaki fark 0.54 m'ye iniyor (4.33 → 3.79 m, 6/6 koşu aynı yönde), yönelim RPE'si I16'da daha iyi
  (1.98 → 1.80 °/10 m), öteleme RPE'si aynı.
- **Poz kalitesi ne kadar katkı veriyor?** Aynı düğüm ve aynı 5 taramada yalnız pozu değiştirince (tekerlek ↔ referans) APE
  değişmiyor (3.69 ↔ 3.79 m, gürültü içinde); yönelim RPE'si referans pozla %14 iyi (2.02 → 1.80), öteleme RPE'si %8 iyi
  (karar eşiğinin altında). `pg_teker` ↔ `pg_ideal` farkının (0.54 m) çoğu poz kaynağından değil, toplama biçiminden
  (LU'nun tekerlekle 10 tarama taşıması ↔ deskew'li 5 tarama) geliyor gibi görünüyor; bunu 01 sınayacak.
- Başvuru: ZED derinliğiyle (6.12 m) PG R16 1 tarama aynı düzeyde; 10 taramalı PG (4.33 m) ve I16 (3.79 m) ZED'den iyi.
- Uyarı: PG kollarının yol oranı çok taramalı ayarlarda 1.017–1.020 (ZED 0.994): yol %2 uzun ölçülüyor.

## 4. LiDAR tabanları: kuru başlatma (04, 150 s, hız 2.0)

Altı kol (`icp_r16/r8/r4`, `kamerasiz_r16/r8/r4`) açıldı ve çıktı verdi. Hız 2'de ICP kolları karelerin bir kısmını
işleyemedi (bag dakikası başına icp_r16 ~300, kamerasiz_r16 ~270, r8 ~340–440; tam olan 600). Yük düşüktü (ortalama 6–11),
darboğaz ICP'nin kare başına süresi: 16 halkada ortanca 70 ms, p90 97 ms, p99 115 ms; 8 halkada 42–49 / 75 / 91–94 ms.
Hız 1'de (100 ms bütçe) 16 halkalı kollar karelerin ~%5–10'unu atlardı. Karar: LiDAR bloğu hız 0.8'de (125 ms bütçe;
p99'un üstünde). Kuru başlatmanın APE değerleri kare kaybı yüzünden kullanılmıyor.

## 5. 01_13B görsel blok (12 koşu, hız 1.0, 2026-12-16 02:49 – 08:02, yeniden koşular dahil)

Koşular: `cz01_A_1` – `cz01_A_6`, `cz01_B_1` – `cz01_B_6` (A_2, B_1, B_2 yeniden koşuldu). Kayıt 1286 s. Tam tablo:
`docs/cozunurluk_ozet01.md`.

Gözlem (`cz01_A_1`): başvuru kolu zed ilk 6 dakikada dakikada 513–571 kare işledi (sonra 588–600), PG kolları ve PG
düğümleri her dakikada ~590–596. Yani bu dizinin başında ZED derinliğiyle VO gerçek zamanı ara ara kaçırıyor; PG kolları
kaçırmıyor. Kolların zed'e göre kare oranı bu yüzden 1'in biraz üstünde (≈1.02).

`cz01_B_1` ilk denemesi: `seyrek1_r4_maskesiz` süreci çalıştığı ve abone olduğu hâlde DDS keşfinde görünmedi
(`ros2 node list`'te 11 dakika sonra da yok). Oynatma betiği 2 dakika bekleyip hata verdi, oynatma hiç başlamadı. Hat
03:24'te durduruldu (`eski/cz01_B_1_kesif`); B_1 01 serisinin sonunda yeniden koşulacak. Aynı şey yinelenirse 90 dakika
boşa gitmesin diye bir bekçi eklendi: oynatma koşu başladıktan 4 dakika sonra hâlâ başlamadıysa hattı durdurup
`results/cozunurluk/bekci.log`'a yazıyor.

Bekçi aynı şeyi hemen `cz01_A_2`'de yakaladı (bu kez `pg_son` düğümü listede yok). Neden: konteynerdeki ros2 daemon
(`ros2 node list` buna soruyor) 4 sa 16 dk'dır açıktı, 530 MB tutuyordu ve gece boyunca gelip giden yüzlerce düğümden sonra
yeni düğümleri listelemez olmuştu. Daemon durdurulunca sonraki koşu (`cz01_B_2`) oynatmaya 13 s'de başladı. Artık her koşu
bittiğinde daemon durduruluyor (`results/cozunurluk/daemon_tazele.sh`). `cz01_A_2` ve `cz01_B_1` serinin sonunda yeniden
koşuluyor (`eski/*_kesif`).

`cz01_B_2`: ilk 8 dakikada zed dahil birkaç kol kare kaybetti (pg_son_r8 dakikada 353–434; toplamda zed'in %91'i →
kurala göre bu koşuda geçersiz; pg_teker_r8/r4 %97–98, geçerli). VO'nun kare başına süresi olağan (ortanca 30 ms), PG
düğümleri her kareyi yayımladı: kayıp aktarımda, yük ortalaması 16–34 iken. Seri değiştirilmedi; pg_son_r8'in 6 geçerli
koşusu olsun diye B_2 de serinin sonunda yeniden koşuluyor (`eski/cz01_B_2_aktarim`). B_3 ve B_4'te bütün PG kolları
geçerli (en düşük kare oranı 0.96 ve 0.98).

Süre: 01 serisi yeniden koşularla 08:02'de bitti; LiDAR bloğu (hız 0.8, dizi başına 1 koşu) 08:02–08:47 (bkz. 7).
8 saatlik bütçe 06:50'de doldu; toplam ~2 sa aştı. PG kollarının koşu sayısı kesilmedi.

### 5a. Yeniden koşular ve geçerlilik

`cz01_A_2` ve `cz01_B_1` 06:54–07:39 arasında yeniden koşuldu; oynatma 8–13 s'de başladı, bütün PG kolları geçerli (kare
oranı ≥ 0.98). `cz01_B_2` 07:40'ta ikinci kez koşuldu. İlk 8 dakikada yine aktarım kaybı oldu, bu kez başka kollarda:
pg_teker_r4 dakikada 483–551 kare (toplamda zed'in %94'ü → bu koşuda geçersiz), pg_ideal_r8 517–555 (%96, geçerli).
pg_son_r8 bu kez temiz. Sonuç: pg_teker_r4 5 geçerli koşuyla kaldı (karar kuralının alt sınırı), öteki bütün PG
kollarında 6. B_2 üçüncü kez koşulmadı (süre). İlk B_2 denemesi `eski/cz01_B_2_aktarim`'da.

### 5b. Kol başına (ortalama [en az – en çok]; zed 12 koşu)

| Kol | Girdi | Koşu | Yatay APE (m) | Yol oranı | İz kaybı (bölüm / s) | RPE öteleme (%) | RPE yön (°/10 m) |
|---|---|---|---|---|---|---|---|
| `zed` | ZED derinliği | 12 | 4.92 [4.58–5.59] | 1.013 | 0 / 0 | 2.43 | 1.89 |
| `pg_son` | PG, R16, 1 tarama | 6 | 5.18 [4.42–5.59] | 1.018 | 0 / 0 | 2.65 | 1.83 |
| `pg_son_r8` | PG, R8, 1 tarama | 6 | 6.09 [5.61–6.77] | 1.017 | 0 / 0 | 2.58 | 1.82 |
| `pg_son_r4` | PG, R4, 1 tarama | 6 | 4.61 [4.00–5.45] | 1.016 | 0 / 0 | 2.55 | 1.84 |
| `pg_teker` | PG, R16, 10 tarama, tekerlek | 6 | 3.55 [2.81–4.02] | 1.025 | 0 / 0 | 3.22 | 1.81 |
| `pg_teker_r8` | PG, R8, 10 tarama, tekerlek | 6 | 4.94 [4.59–5.36] | 1.022 | 0 / 0 | 2.92 | 1.83 |
| `pg_teker_r4` | PG, R4, 10 tarama, tekerlek | 5 | 4.57 [4.32–4.89] | 1.019 | 0 / 0 | 2.71 | 1.84 |
| `pg_ideal` | PG, I16 (5 tarama, referans poz) | 6 | 4.80 [4.45–5.15] | 1.021 | 0 / 0 | 2.83 | 1.83 |
| `pg_ideal_r8` | PG, I8 | 6 | 5.00 [4.85–5.31] | 1.019 | 0 / 0 | 2.68 | 1.82 |
| `pg_ideal_r4` | PG, I4 | 6 | 5.53 [4.56–6.01] | 1.017 | 0 / 0 | 2.59 | 1.86 |
| `pg_ideal_teker` | PG, 5 tarama, tekerlek pozu | 6 | 5.97 [5.37–6.29] | 1.022 | 0 / 0 | 2.95 | 1.85 |
| `seyrek1` | seyrek R16, maskeli | 6 | — (kayıp) | 0.005 | 4320 / 1274 | — | — |
| `seyrek1_maskesiz` | seyrek R16 | 6 | — (kayıp) | 0.140 | 3518 / 1071 | — | — |
| `seyrek1_r8_maskesiz` | seyrek R8 | 6 | — (kayıp) | 0.015 | 4116 / 1261 | — | — |
| `seyrek1_r4_maskesiz` | seyrek R4 | 6 | — (kayıp) | 0.001 | 2160 / 659 | — | — |
| `seyrek_ideal_maskesiz` | seyrek I16 | 6 | — (kayıp %9; ham 23.79) | 0.907 | 371 / 115 | 2.71 | 1.93 |

Kayıt 1286 s. PG kollarının hiçbirinde iz kaybı yok. Seyrek kollar (I16 dışında) sürenin %51–99'unda kayıp. Seyrek I16
sürenin %9'unda kayıp, eşik %5 olduğu için APE tanımsız.

### 5c. Eşli karşılaştırmalar (A − B, negatif = A iyi; 6 koşu, pg_teker_r4 içeren çiftler 5)

| Soru | A ↔ B | APE farkı (m) | RPE öteleme (puan) | RPE yön (°/10 m) |
|---|---|---|---|---|
| R8 ↔ R16, 1 tarama* | `pg_son_r8` ↔ `pg_son` | +1.08 [+0.35…+2.18] **R16 iyi** | −0.08 gürültü içinde | −0.02 gürültü içinde |
| R8 ↔ R16, 10 tarama* | `pg_teker_r8` ↔ `pg_teker` | +1.57 [+0.94…+2.31] **R16 iyi** | −0.30 belirsiz | +0.01 gürültü içinde |
| R4 ↔ R16, 1 tarama* | `pg_son_r4` ↔ `pg_son` | −0.40 [−1.25…+1.90] gürültü içinde | −0.11 belirsiz | +0.01 gürültü içinde |
| R4 ↔ R16, 10 tarama* | `pg_teker_r4` ↔ `pg_teker` | +1.28 [+0.42…+1.67] **R16 iyi** | −0.52 **R4 iyi** | +0.01 gürültü içinde |
| R16 1 tarama ↔ I16 | `pg_son` ↔ `pg_ideal` | +0.38 [−0.34…+1.10] gürültü içinde | −0.18 belirsiz | −0.00 gürültü içinde |
| R16 10 tarama tekerlek ↔ I16 | `pg_teker` ↔ `pg_ideal` | −1.25 [−1.64…−0.74] **tekerlek iyi** | +0.39 **I16 iyi** | −0.02 gürültü içinde |
| poz: 5 tarama, tekerlek ↔ referans | `pg_ideal_teker` ↔ `pg_ideal` | +1.17 [+0.52…+1.64] **referans iyi** | +0.12 belirsiz | +0.02 gürültü içinde |
| poz: R8, 10 tarama tekerlek ↔ I8 | `pg_teker_r8` ↔ `pg_ideal_r8` | −0.06 [−0.55…+0.26] gürültü içinde | +0.24 belirsiz | +0.01 gürültü içinde |
| poz: R4, 10 tarama tekerlek ↔ I4 | `pg_teker_r4` ↔ `pg_ideal_r4` | −1.15 [−1.69…−0.67] **tekerlek iyi** | +0.13 belirsiz | −0.02 gürültü içinde |
| PG ↔ seyrek, I16 | `pg_ideal` ↔ `seyrek_ideal_maskesiz` | APE yok (seyrek %9 kayıp) | −0.07 gürültü içinde | −0.35 **PG iyi** |
| başvuru: R16 1 tarama ↔ ZED | `pg_son` ↔ `zed` | +0.18 [−1.17…+0.74] gürültü içinde | +0.23 belirsiz | −0.06 belirsiz |
| başvuru: R16 10 tarama ↔ ZED | `pg_teker` ↔ `zed` | −1.45 [−2.00…−0.98] **PG iyi** | +0.80 **ZED iyi** | −0.07 belirsiz |
| başvuru: I16 ↔ ZED | `pg_ideal` ↔ `zed` | −0.20 [−0.83…+0.28] gürültü içinde | +0.41 **ZED iyi** | −0.06 belirsiz |

\* Oturumlar arası, zed'e göre (bkz. 3b).

PG R8 ↔ seyrek R16: seyrek kollar sürenin %83–99'unda kayıp, APE ve ortak RPE bölümü yok.

### 5d. 01 için kısa okuma ve 04 ile karşılaştırma

- **8 halkada PG, ham 16 halkayla aynı mı?** Ham 16 halkayı doğrudan seyrek derinlik olarak verince VO iki dizide de çoğu
  zaman iz tutamıyor; PG R8 hiç iz kaybetmiyor. PG'nin kendi 16 halkasıyla: 01'de R8 APE'de 1.1–1.6 m kötü (6/6 koşu, iki
  tarama ayarında da); 04'te fark gürültü içindeydi. RPE'de iki dizide de belirgin fark yok ya da yön karışık.
- **16 halkada PG ideal I16'ya yaklaşıyor mu?** 01'de 1 taramalı R16 ile I16 APE'de ayrışmıyor (5.18 ↔ 4.80, gürültü
  içinde); 04'te I16 2.2 m iyiydi. 10 tarama tekerlekli R16 01'de APE'de I16'dan 1.25 m iyi (6/6), ama öteleme RPE'si %14
  kötü (3.22 ↔ 2.83 %). 04'te I16 bu koldan 0.54 m iyiydi.
- **Poz kalitesi ne kadar katkı veriyor?** Aynı düğümde 5 tarama, yalnız poz değişince: 01'de referans poz APE'yi 1.17 m
  iyileştiriyor (5.97 → 4.80, 6/6); 04'te APE değişmiyordu, yalnız yönelim RPE'si %14 iyiydi. Toplama biçimi (LU'nun
  tekerlekle 10 taraması ↔ deskew'li 5 tarama) dizi başına farklı yönde: 01'de `pg_teker` `pg_ideal_teker`'den 2.4 m iyi,
  04'te 0.6 m kötü.
- İki dizide aynı yönde olanlar: R4, 10 taramada R16'dan ~1.0–1.3 m kötü; 10 taramalı PG ZED'den APE'de 1.45–1.76 m iyi;
  PG kollarının yol oranı ZED'den büyük (01'de 1.016–1.025 ↔ 1.013, 04'te çok taramalılar 1.017–1.020 ↔ 0.994).
- Uyarı: 01'de `pg_teker` APE'de en iyi kol, öteleme RPE'sinde en kötü PG kolu. APE ile RPE ters yön gösterdiğinde tek
  sayılık bir "daha iyi" demiyorum.

## 6. Doğrulama veri seti: AgriGen erişimi (hafif iş, koşulara paralel)

Denetlendi 2026-12-15 (proje sayfası, arXiv sayfası, GitHub kullanıcı sayfası):
- Proje sayfası `baj31415.github.io/agrigen`: "Code (Coming Soon) Data (Coming Soon) Documentation (Coming Soon)"; bağlantı yok.
- arXiv 2609.25725 (v1, 22 Eylül 2026): yorum alanı "Presented at the ICRA 2026 Workshop on Agricultural Robotics"; kod
  bağlantısı yok. CC BY 4.0 rozeti yalnız makaleyi kapsıyor.
- GitHub `baj31415`: 23 depo, AgriGen yok.
- Isaac Sim ve ROS 2 sürümleri yazılmamış.

Sonuç: AgriGen'in kodu ve sahneleri bugün kullanılamıyor, lisansı yok. **Benzetim yolu için yedek: TartanGround**
(veri CC BY 4.0, araç kodu MIT; piksel başına gerçek derinlik ve 6 serbestlik dereceli poz; orman ortamları; LiDAR'ı
derinlikten istediğimiz kanal sayısıyla biz üretiriz). AgriGen sayfası ileride yeniden denetlenebilir. KITTI hazırlanmadı
(kullanıcının isteği).

## 7. LiDAR tabanları (hız 0.8, dizi başına 1 koşu; 2026-12-16 08:02 – 08:47)

Koşular `cz04_L_1`, `cz01_L_1`. Kollar: `icp_r*` yalnız LiDAR ICP; `kamerasiz_r*` LiDAR + IMU + tekerlek (kamera yok).
Halka sayısı R16/R8/R4, görsel bloktaki halka seçimiyle aynı. Taban bloğu en sonda olduğu ve 8 saat aşıldığı için dizi
başına 1 koşu (plan: süre aşılırsa önce taban koşuları kesilir).

### 7a. Kare kaybı: hız 0.8 de yetmedi

Kolun poz sayısı / (kayıt süresi × 10 Hz):

| Kol | 04 | 01 |
|---|---|---|
| `icp_r16` | 0.87 | 0.96 |
| `icp_r8` | 0.98 | 0.99 |
| `icp_r4` | 0.99 | 0.99 |
| `kamerasiz_r16` | 0.77 | 0.90 |
| `kamerasiz_r8` | 0.92 | 0.96 |
| `kamerasiz_r4` | 0.96 | 0.98 |

(r4/r8'deki ~0.99, halka düğümünün kendi çıkışı olan dakikada ~595 kareye denk; tam sayılır.) Yük ortalaması 17–23,
kuru başlatmadakinin (6–11) iki katı. Her `icp_odometry` süreci 1.2–2.5 çekirdek kullanıyor, makinenin %58'i boştaydı:
darboğaz toplam CPU değil, kare başına süre. 16 halkalı kollar karelerin %4–23'ünü atladı; bu kolların sayıları
kare kayıplı koşudan, düzgün karşılaştırma için değil. Düzgün koşu için seçenekler (koşulmadı): hız 0.5, ya da ICP ve
kamerasız kolları ayrı oturumlarda (oturum başına 3 süreç).

### 7b. Sonuçlar (tek koşu)

| Kol | 04 APE (m) | 04 yol oranı | 04 RPE öt. (%) / yön (°/10 m) | 01 APE (m) | 01 yol oranı | 01 RPE öt. (%) / yön (°/10 m) |
|---|---|---|---|---|---|---|
| `icp_r16` | 32.93 | 0.982 | 6.49 / 3.10 | 9.26 | 1.004 | 2.01 / 1.86 |
| `icp_r8` | 4.74 | 0.949 | 5.50 / 1.74 | 6.03 | 0.985 | 2.29 / 1.57 |
| `icp_r4` | — (kayıp %93) | 0.723 | — | 6.69 | 0.844 | 14.95 / 2.69 |
| `kamerasiz_r16` | 5.89 | 0.989 | 1.89 / 1.30 | 8.11 | 1.005 | 1.64 / 1.43 |
| `kamerasiz_r8` | 4.20 | 0.953 | 5.09 / 1.63 | 6.97 | 0.987 | 2.02 / 1.53 |
| `kamerasiz_r4` | 11.11 | 0.712 | 28.55 / 5.10 | 7.03 | 0.844 | 14.91 / 2.72 |

Hiçbir LiDAR kolunda iz kaybı bölümü yok (icp_r4 04 dışında).

### 7c. Kısa okuma

- 04'te `kamerasiz_r8` (4.20 m) ve `icp_r8` (4.74 m) R16/R8 çok taramalı PG kollarıyla aynı düzeyde (3.69–4.57 m). 16 halkalı
  ICP 04'te dönüşlerde yönelimi kaybediyor (dönüş kesimlerinde 100 m'de 95° yön kayması; düz kesimlerde 5.5°); bu kolun
  karelerinin %13'ü atlanmıştı.
- 01'de bütün LiDAR kolları (6.0–9.3 m) ZED'den (4.92 m) ve en iyi PG kolundan (3.55 m) APE'de kötü.
- `kamerasiz_r16` iki dizide de öteleme RPE'si en düşük kol (04: 1.89 % ↔ görsel en iyi 2.83 %; 01: 1.64 % ↔ 2.43 %),
  yönelim RPE'si de en düşük (1.30 ve 1.43 °/10 m). Yerelde en doğru, ama 01'de genel sapması (APE) görsel kollardan büyük.
- R4'te yol %16–29 kısa ölçülüyor (yol oranı 0.71–0.84), öteleme RPE'si %15–29.
- Tek koşu: görsel kollarda aynı ayarın koşular arası yayılımı (en az–en çok) 0.15–1.5 m; LiDAR sayıları bu yayılımla birlikte okunmalı.
