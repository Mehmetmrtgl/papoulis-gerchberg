# KITTI / CitrusFarm arama: PG ile zenginleştirilmiş 16 kanal (LVI-SAM, FAST-LIVO2)

Dal `lvio-deneyleri`. Çıktılar `results/lvio/kitti_arama/` (KITTI) ve `results/lvio/citrus_arama/` (CitrusFarm). Başvurular:
K3 (`docs/lvio_kitti_kanal.md`; gerçek 64 / 32 / 16), Aşama 1 ve kontroller (`docs/lvio_kitti_zengin.md`; pg64, pg64_20, 16 + 10 tarama).

## 1. Yöntem

### 1.1 Ortak
- Algoritmalar ve yapılandırma K3 ile aynı (`lvio/kitti/kyapilandir.py`); girdi kolları 64 halkalı bag (`N_SCAN` / `scan_line` 64).
- Koşu `lvio/kitti/akos.sh`, seri `lvio/kitti/aseri.sh` (aynı anda tek koşu; bellek bekçisi 50 GiB; disk kullanımı df'te %90'ı
  aşarsa ya da 3 koşu üst üste başlatılamazsa seri durur), değerlendirme `lvio/kitti/aeval.py` (keval.py ile aynı ölçüler ve
  başarısızlık / ıraksama kuralları), özet `lvio/kitti/aozet.py`.
- Bag'ler `lvio/kitti/abag.sh` (tek seferlik `pg_ros2` container'ı, GPU) → `lvio/kitti/zbag.py --kok kitti_arama --varyant <kol>
  --tur pg64 ...`. Kol tanımları `lvio/kitti/arama_kollar.txt`, liste üretimi `lvio/kitti/aliste.py`. Bag'ler koşulardan sonra
  silinir (`SIL` satırı); kayıt (`kayit_<kol>.json`: seçenekler, sayımlar, derinlik doğrulaması) kalır, bag aynı komutla yeniden
  üretilir.
- Disk: başlangıçta %93 idi; Aşama 1 / teşhis bag'lerinden 20'si (z16x10, z16x10oz, 07 / 09 teşhis bag'leri) onayla silindi
  (%90).
- Bilgi kaynakları:
  - "64 yer": sanal noktaların yönü gerçek 64 kanal noktalarının yönü (pg64 ailesi).
  - "OXTS (EKF: deskew, PG)": `~/veri/kitti/ekf/<D>.tum` (OXTS ileri hız + açısal hızlar). pg64 ailesinde gerçek 64
    noktalarının tetik zamanına deskew'i ve PG derinliğinin (`pg_16_1`, `pg_16_10`) girdisi bununla.
  - "K3 gerçek 16 odometrisi": aynı algoritmanın K3 gerçek 16 koşusunun (`kk_<alg>_16_<D>_1/tum.txt`) pozları.
  - GT yalnız değerlendirmede.
- Gerçek 64 uzaklığı yalnız doğrulamada ve adı "kopya" olan teşhis kollarında.

### 1.2 Kod değişiklikleri (hepsi varsayılan kapalı)
- FAST-LIVO2 (`lvio/patches/FAST-LIVO2_teshis.patch`, `lvio/patches/FAST-LIVO2_arama.patch`): işaretli nokta = indirgenmiş
  bulutta intensity < −500 (bag'de sanal noktalara −1000). `lvio/isaret_mod` 1: işaretliler haritaya eklenmez (A4a);
  `lvio/isaretli_dept_err`: işaretlilerin uzaklık std'si 4 kutuda (A5).
- FAST-LIVO2 Bölüm C (aynı yama): `lvio/isaret_mod` 3: işaretli nokta, haritada eşleştiği düzleme uzaklığı 3σ içindeyse
  eklenir (C2); 4: işaretli nokta 0.2 m'lik vokselde 3 ardışık karede görülürse eklenir (C3); `lvio/isaretli_agirlik` w:
  işaretlilerin düzlem uydurmada ağırlığı (C4, 0.1). Denetim: yamalı (C dahil), bayrak kapalı, gerçek 64, 07: 0.288 m (K3
  0.28–0.30).
- LVI-SAM (`lvio/patches/LVI_SAM_arama.patch`): `/lvio/isaret_mod` 1: işaretli noktalar anahtar kare köşe / yüzey bulutlarına
  eklenmez (tarama-harita eşleştirmesinde kullanılır); 3: işaretli nokta son LM yinelemesinde eşleşmişse eklenir (C2 karşılığı);
  `/lvio/isaretli_agirlik` w: işaretlilerin kalıntı katsayısı × w (C4 karşılığı). Denetim: bayrak kapalı, gerçek 64, 07: yatay
  APE 0.558 m (K3 10 koşu 0.547–0.562); C kodu eklendikten sonra ikinci denetim S2 serisinin ilk koşusu.

### 1.3 Eleme yöntemi
- Adım 1 (koşusuz): bag üretilirken derinlik doğrulaması (sanal nokta uzaklığı − aynı yöndeki deskew'li gerçek 64 uzaklığı;
  kutular 0–10 / 10–20 / 20–40 / 40+ m; ortanca bağıl hata, ortalama |e|, işaretli sapma, |e| > 1 m payı, kare başına sanal
  nokta). Sabit desende gerçek değer: aynı halkanın azimutça 0.09° içindeki gerçek noktası.
- Adım 2: FAST-LIVO2, 07, 1 koşu. Elenir: yatay APE > 0.48 m (gerçek 16, K3) ve tüm kutu ortalama |e| pg64'ünkünden (07:
  1.55 m) %20'den az düşük.
- Adım 3: geçenler 05, 07, 09'da 3'er koşu. Adım 4: en iyi 3 girdi (üç dizi yatay APE ortalaması; ıraksayan koşu 20 m sayılır)
  iki algoritmada 10'ar koşu.

## 2. B9: biçim (FAST-LIVO2, 07, 1 koşu; sanal uzaklık = gerçek 64 uzaklığı)

| kol | gizli halka noktaları | uzaklık | konum / zaman | nokta/kare (sanal) | yatay APE (m) / t_err (%) |
|---|---|---|---|---|---|
| gerçek 64 (K3, 10 koşu) | hepsi | gerçek | ham / kendi | 122 560 | 0.29 [0.28, 0.30] / 0.81 |
| b9_k360_kendi | hepsi (360°) | gerçek | ham / kendi | 122 560 (91 596) | 0.290 / 0.80 |
| b9_kh_kendi | kameradaki hepsi | gerçek | ham / kendi | 45 590 (14 596) | 0.490 / 0.79 |
| b9_kh_tetik | kameradaki hepsi | gerçek | deskew'li / tetik | 45 590 (14 596) | 0.508 / 0.80 |
| b9_kopya_kendi | kamerada PG'si olanlar | gerçek | ham / kendi | 42 974 (12 111) | 0.565 / 0.79 |
| pg64_kopya (teşhis, 3 koşu) | kamerada PG'si olanlar | gerçek | deskew'li / tetik | 42 974 (12 111) | 0.56 [0.55, 0.57] / 0.83 |
| gerçek 16 (K3, 10 koşu) | – | – | – | 30 979 | 0.48 [0.45, 0.51] / 0.77 |

- b9_k360_kendi'nin bulutu K3 gerçek 64 bag'iyle aynı nokta sayısında, (halka, zaman) eşlemesinde konum farkı ≤ 1.5e-5 m (ilk 5
  bulut, `lvio/kitti/bulut_karsilastir.py`).
- B9 şunu gösterdi: kopya ile gerçek 64 arasındaki 0.27 m'lik farkın 0.20 m'si kamera görüş alanı dışındaki gizli halka
  noktalarının olmamasından (0.290 → 0.490); zaman biçimi (0.490 / 0.508; 0.565 / 0.56) ve doldurulmayan noktalar
  (0.49–0.51 → 0.56) birer koşuda 0.07 m'nin altında. Biçim düzeltmesi B kollarına uygulanmadı (sanal noktalar tetik zamanında,
  deskew'li). scan_line ve nokta sırası ayrıca denenmedi: 360° kopya gerçek 64 ile aynı sonucu verdi.

## 3. Eleme, Adım 1–2 (FAST-LIVO2, 07, 1 koşu)

Derinlik doğrulaması 07, tüm kutular; eşik: yatay APE ≤ 0.48 m ya da ortalama |e| < 1.24 m (pg64 1.55 m'nin %80'i).

| kol | sanal/kare | ort. \|e\| (m) / sapma | yatay APE (m) / t_err (%) | karar |
|---|---|---|---|---|
| pg64 (Aşama 1, 3 koşu) | 12 111 | 1.55 / +0.53 | 1.30 / 1.26 | – |
| ref_ara (kamera yok, halkalar arası) | 11 721 | 0.62 / −0.01 | 0.500 / 0.92 | geçti (derinlik) |
| B1 ≤ 10 m | 3 705 | 0.50 / −0.33 | 0.479 / 0.78 | geçti |
| B1 ≤ 15 m | 7 024 | 0.54 / −0.28 | 0.605 / 0.88 | geçti (derinlik) |
| B2a ≤ 3 px | 417 | 4.48 / −1.30 | 0.420 / 0.74 | geçti (APE) |
| B2a ≤ 6 px | 5 522 | 1.83 / +0.29 | 1.124 / 1.05 | elendi |
| B2b SGBM sol-sağ | 12 105 | 1.55 / +0.53 | 1.323 / 1.20 | elendi |
| B2c düzlem 0.1 m | 8 789 | 0.52 / −0.14 | 0.793 / 1.06 | geçti (derinlik) |
| B2c düzlem %2 | 10 801 | 0.69 / −0.08 | 1.184 / 1.21 | geçti (derinlik) |
| B2d halkalar arasında | 7 491 | 0.61 / −0.11 | 0.650 / 1.10 | geçti (derinlik) |
| B3 {1, 3} | 8 115 | 1.56 / +0.54 | 1.000 / 1.16 | elendi |
| B3 {2} | 4 007 | 1.54 / +0.51 | 0.790 / 0.94 | elendi |
| B4 her 2. | 6 062 | 1.57 / +0.54 | 0.777 / 1.12 | elendi |
| B4 her 4. | 3 039 | 1.60 / +0.57 | 0.588 / 0.97 | elendi |
| B5 ortanca | 12 111 | 1.42 / +0.22 | 1.488 / 1.25 | elendi |
| B5 tutarlı %3 | 7 182 | 0.34 / +0.02 | 0.921 / 1.02 | geçti (derinlik) |
| B6 16 + 10, EKF pozları | 12 252 | 1.53 / +0.39 | 1.147 / 1.16 | elendi |
| B6 16 + 10, K3 FL 16 pozları | 12 272 | 1.49 / +0.43 | 1.014 / 1.08 | elendi |
| B7 sabit desen | 10 661 | 1.05 / +0.34 | 1.317 / 1.16 | geçti (derinlik) |
| B7 + B1 10 m | 2 889 | 0.20 / −0.05 | 0.548 / 0.84 | geçti (derinlik) |
| B7 + B2d | 6 439 | 0.50 / −0.06 | 0.706 / 1.07 | geçti (derinlik) |
| B7 + B2d + B1 10 m | 2 173 | 0.11 / −0.03 | 0.467 / 0.82 | geçti |
| B7 + B5 tutarlı | 6 488 | 0.34 / +0.02 | 0.899 / 1.00 | geçti (derinlik) |
| B8 B2d + B1 10 m | 2 797 | 0.22 / −0.12 | 0.459 / 0.80 | geçti |
| B8 B2c 0.1 + B1 10 m | 3 208 | 0.26 / −0.16 | 0.494 / 0.79 | geçti (derinlik) |
| B8 B5 tutarlı + B1 10 m | 2 517 | 0.10 / −0.01 | 0.490 / 0.84 | geçti (derinlik) |
| B8 B2d + B5 tutarlı | 4 757 | 0.25 / −0.00 | 0.569 / 0.97 | geçti (derinlik) |
| B8 B2d + B5 tutarlı + B1 10 m | 2 148 | 0.08 / −0.00 | 0.507 / 0.77 | geçti (derinlik) |
| B8 B2a 3 px + B2d | 260 | 3.83 / −1.40 | 0.425 / 0.78 | geçti (APE) |
| C1 haritaya eklenmez + std | 12 111 | 1.55 / +0.53 | 0.383 / 0.76 | geçti |
| C2 doğrulanmış ekleme 3σ | 12 111 | 1.55 / +0.53 | 0.252 / 0.68 | geçti |
| C3 gecikmeli ekleme | 12 111 | 1.55 / +0.53 | 0.218 / 0.67 | geçti |
| C4 ağırlık 0.1 | 12 111 | 1.55 / +0.53 | 0.767 / 0.86 | elendi |

- B6 (EKF pozları) kolu OXTS EKF'siyle (ileri hız + açısal hız; GPS konumu yok) koşuldu; pg64 ailesinin bütün PG girdisi aynı
  EKF'ye dayanıyor. Başta bu kolu GPS gerekçesiyle koşmayacağımı yazmıştım; EKF'nin GPS kullanmadığı görülünce koşuldu.
- Doğrulama sayıları süzgeçlerden sonra yazılan sanal noktalar üzerinde; Aşama 1 `kitti_zengin` kayıtları (pg64m20 dahil)
  süzgeç öncesi.
- `fl_b1_10_07_3` CitrusFarm PG ön hesabıyla ~1 dk çakıştı; `runs_cakisma/`'ya taşındı, yeniden koşulacak.
- B1 şunu gösterdi: 10 m üstü sanal noktaları atmak 07'de derinlik hatasını 1.55'ten 0.50 m'ye, APE'yi 1.30'dan 0.48 m'ye indirdi;
  15 m'de 0.61 m.
- B2a şunu gösterdi: 3 px kolu kare başına 417 sanal noktayla gerçek 16'nın biraz altında (0.42) ama sanal noktalar en hatalı
  (|e| 4.48 m); 6 px pg64'ten kötü.
- B2b şunu gösterdi: SGBM sol-sağ denetimi pg64'ün sanal noktalarının yalnız 6'sını atıyor; etkisi yok.
- B2c / B2d şunu gösterdi: komşu gerçek halkalara dayalı süzgeçler derinlik hatasını 0.5–0.7 m'ye indiriyor, APE 0.65–1.18 m.
- B3 / B4 şunu gösterdi: halka ya da azimut seyreltmesi derinlik hatasını değiştirmiyor; APE nokta sayısıyla birlikte düşüyor
  (0.59–1.00 m) ama gerçek 16'ya ulaşmıyor.
- B5 şunu gösterdi: 3 karede %3 tutarlılık derinlik hatasını 0.34 m'ye indiriyor (sapma +0.02), APE 0.92 m; ortanca hatayı
  azaltmıyor.
- B6 şunu gösterdi: PG'ye 10 tarama vermek (EKF ya da K3 FL 16 pozlarıyla) derinlik hatasını değiştirmiyor (1.49–1.53 m).
- B7 şunu gösterdi: gerçek 64 yerleri yerine sabit desen tek başına pg64 düzeyinde (1.32 m); 10 m ve halkalar arası süzgeçle
  0.47 m.
- B8 şunu gösterdi: birleşimlerin derinlik hatası 0.08–0.26 m'ye iniyor, APE 0.46–0.57 m; hiçbiri tek koşuda gerçek 16'dan
  belirgin iyi değil.
- C şunu gösterdi: sanal noktaları haritaya hiç koymamak (A), doğrulanınca koymak (C2) ya da gecikmeli koymak (C3) 07'de tek koşuda
  0.22–0.38 m; düzlem uydurmada ağırlığı düşürmek (C4) 0.77 m.

