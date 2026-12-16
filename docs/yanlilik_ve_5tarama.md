# Birikim yanlılığı (TartanGround) ve 5 taramalı tekerlek + IMU kolu

2026-12-16. Yöntem dondurulmuş durumda: "Fused, 10 tarama, tekerlek + Microstrain IMU aktarımı, görünürlük denetimi,
maskeli PG". Bu belgedeki iki analiz yeni odometri koşusu içermiyor. APE her yerde yatay APE.

## 1. Birikimin eklediği pozitif derinlik yanlılığı (TartanGround)

Soru: PG çıktısının yanlılığı 1 taramada +0.155 m, 10 taramada +0.376 m, görünürlük denetimiyle +0.252 m
(`docs/tartanground_sonuc.md`). Bu yanlılık nereden geliyor (uzaklık, derinlik kenarları, engel arkasında kalan eski
taramalar)? CitrusFarm'daki yol oranı > 1 ve 01'deki kötü öteleme RPE'si ile örtüşüyor mu?

### Yöntem

`scripts/analiz/tg_yanlilik.py`, `tg_pg.py` ile aynı kareler (6 yörünge, 1931 kare, adım 5, H = 10), aynı r16 deseni,
aynı PG ayarı (maskeli, ZED ağırlığı 0.25, 5 yineleme) ve aynı görünürlük denetimi (τ = 0.2). Pozlar GT. Çıktı
`results/analiz/tg_yanlilik.json`, süre 17 dakika.

- LiDAR pikseli sınıfları (e = derinlik − GT, tolerans max(0.3 m, GT'nin %5'i)):
  - "arkada": e > tolerans. Eski bir taramanın noktası bu karede görünen yüzeyin arkasında kalıyor.
  - "önde": e < −tolerans.
  - "doğru": aradaki.
- Kenar: GT'nin 3×3 en büyük / en küçük oranı > 1.15. Kenara uzaklık piksel cinsinden.
- Yaş: noktanın geldiği taramanın en yeni taramaya uzaklığı (0 = en yeni).
- Görünürlük denetiminin attığı pay: z-tamponundan önce, nokta sayısıyla.

### Bulgular

Birikmiş ham LiDAR pikselleri (10 tarama, görünürlük yok):

| Sınıf | LiDAR piksellerinin payı | Ortalama e | Yanlılığa katkı |
|---|---:|---:|---:|
| arkada | %13.6 | +9.16 m | +1.248 m |
| önde | %7.8 | −4.05 m | −0.316 m |
| doğru | %78.6 | −0.01 m | −0.006 m |
| toplam | | | +0.926 m |

1 taramada iki sınıf da yok denecek kadar az (%0.02 / %0.04); yanlılık 0.000. Görünürlükle: arkada %11.0
(+7.75 m), önde %8.0. LiDAR pikseli yanlılığı +0.523 m.

- **Kaynak, eski taramaların engel arkasında kalan noktaları.** Pozitif yanlılığın tamamını bunlar taşıyor; "önde"
  noktalar bir kısmını götürüyor.
- **Yaş.** Arkada payı ve büyüklüğü yaşla artıyor:
  - 1–3 tarama: %13.8, +7.2 m;
  - 4–6 tarama: %16.6, +9.5 m;
  - 7–9 tarama: %18.8, +11.1 m;
  - en yeni tarama: yok.
- **Uzaklık.** Arkada piksellerin %86'sı GT 0–10 m'de. Payları 0–10 m'de %15.2, 10–20 m'de %10.0, 20–40 m'de %6.3.
  Büyüklükleri uzakta daha fazla (+8.2 / +14.8 / +15.5 m).
- **Kenarlar.** Arkada piksellerin %78.5'i bir GT derinlik kenarına 1 px içinde; doğru piksellerde bu pay %56.7.
  Ormanda kenar her yerde, yine de arkada pikseller kenarda yoğunlaşıyor (görünürlükten sonra %86.3).
- **Görünürlük denetimi.** Arkada noktaların %20.0 / %23.2 / %25.1'ini (yaşa göre), doğru noktaların %0.5'ini atıyor.
  Attığı noktaların %92.9'u arkada sınıfında. Yani isabetli ama kapsamı dar: denetim eski noktayı yalnız en yeni
  taramanın aynı ışın hücresinde dönüşü varsa sınıyor. 16 halkada eski noktaların çoğunun önünde sınanacak bir ışın yok.
- **PG'ye geçiş.** PG LiDAR değerini koruyor (keep_lidar). Bu yüzden eklenen yanlılık LiDAR piksellerinde duruyor:

  | | 1 tarama | 10 tarama | 10 + görünürlük |
  |---|---:|---:|---:|
  | PG yanlılığı (bütün pikseller) | +0.155 | +0.376 | +0.252 |
  | katkı: LiDAR pikselleri | +0.005 | +0.255 | +0.149 |
  | katkı: LiDAR'sız, bir arkada pikseline ≤ 2 px | 0 | +0.053 | +0.039 |
  | katkı: öteki pikseller | +0.149 | +0.068 | +0.064 |
  | LiDAR'sız piksellerin kendi yanlılığı | +0.159 | +0.170 | +0.143 |

  PG yanlılığı arkada pikselinden en çok 2 px yayıyor (1–2 px: +1.20 m; 2–5 px: 0.00 m).
- **ORB noktaları (VO'ya giden derinlik).** Ortalama yanlılık 1 / 10 / 10 + görünürlük taramada −0.087 / +0.151 /
  +0.060 m. Ama işaretli göreli hatanın medyanı üçünde de 0 (±%0.12, histogram çözünürlüğü; SGBM de 0). Fark yalnız
  kuyrukta: göreli hatası > +%10 olan noktaların payı %13.4 / %14.9 / %14.2. Ortalama yanlılık, PnP'nin RANSAC'la
  büyük ölçüde atacağı uç noktalardan geliyor; noktaların çoğunluğunda ölçek kayması yok.

### CitrusFarm ile karşılaştırma

Saklanan halka testi (H8), görünürlük açık, maskeli PG, tekerlek + IMU aktarımı. 1 taramalı girdi bu analiz için koşuldu
(`results/microstrain/h8b1_04`, `h8b1_01`; `teker_imu_h8.sh <dizi> h8b1_<dizi> H1s,H5@ti,H10@ti --gorunurluk 0.2`;
yaklaşık 4 + 4 dakika, odometri yok). Saklanan LiDAR gerçek değer değil, başvuru.

| Dizi | 1 tarama | 5 tarama | 10 tarama |
|---|---:|---:|---:|
| 04: yanlılık (m) | +0.847 | +0.781 | +0.709 |
| 04: ort. \|e\| (m) | 1.218 | 1.148 | 1.073 |
| 01: yanlılık (m) | +0.141 | +0.142 | +0.138 |
| 01: ort. \|e\| (m) | 0.588 | 0.578 | 0.567 |

- CitrusFarm'da saklanan halkalara göre yanlılık birikimle büyümüyor: 04'te azalıyor, 01'de düz. 04'teki büyük pozitif
  yanlılık 1 taramada da var; birikimden gelmiyor.
- Yol oranı:
  - Izgara (6 koşu): 5'ten 10 taramaya çıkınca yükselmiyor. Tekerlek 1.012 → 1.007 (04) / 1.019 → 1.019 (01);
    tekerlek + IMU 1.019 → 1.019 / 1.022 → 1.024; başvuru 1.017 → 1.014 / 1.019 → 1.017.
  - Çözünürlük koşularında 1 taramadan (pg_son) birikmiş kollara: 04'te 0.992 → 1.017 / 1.020, 01'de
    1.018 → 1.021 / 1.026.
  - Yani 04'te birikimli kolların yol oranı 1 taramadan +0.025 yüksek. Aynı dizide saklanan halka yanlılığı ise
    1 → 10 taramada düşüyor. Yol oranındaki artış bu ölçülen yanlılıkla açıklanmıyor.
- 01'de öteleme RPE'si en kötü kollar tekerlek + IMU kolları: 5 taramada 2.93 %, 10 taramada 3.06 %; başvuru
  2.68 / 2.56, tekerlek 2.67 / 2.70. Yol oranları da en yüksek: 1.022 / 1.024.
  - Bu kolların saklanan halka yanlılığı başvuruyla aynı: H5 +0.142 / +0.139, H10 +0.138 / +0.133 m.
  - Yani tekerlek + IMU kolunun yüksek yol oranı ve RPE'si de derinlik yanlılığıyla açıklanmıyor; nedeni açık.

**Sonuç.** TartanGround'da birikimin eklediği pozitif yanlılığın kaynağı, eski taramaların bu karede bir engelin
arkasında kalan noktaları. Bunlar yakın mesafede ve derinlik kenarlarında yoğunlaşıyor; payları ve büyüklükleri yaşla
artıyor. Bugünkü görünürlük denetimi bunların yalnız %20–25'ini atıyor. CitrusFarm'ın saklanan halka testinde aynı etki
ölçülmüyor. 04'teki yol oranı > 1 ve 01'deki RPE farkı bu yanlılıkla örtüşmüyor. Sınırlama: CitrusFarm'da gerçek derinlik
yok; saklanan halkalar yalnız LiDAR halkalarının düştüğü piksellerde ölçüyor, ORB noktalarında değil.

### Düzeltme önerisi (uygulanmadı)

Basit ve ilkeli bir değişiklik var: görünürlük denetimini aynı ışın hücresinden görüntüde küçük bir komşuluğa
genişletmek.
- Kural: biriken eski bir noktayı, izdüşümünün (2r+1)² komşuluğunda daha yeni bir taramadan, oranı (1 − τ) altında
  kalan daha yakın bir nokta varsa at (öneri: r = 1–2 px, τ = %5–10).
- Gerekçe: arkada noktaların %78–86'sı bir derinlik kenarına 1 px içinde. Önlerindeki yüzeyi en yeni tarama çoğu kez
  aynı hücrede değil, birkaç piksel yanında görüyor.
- Ölçme: TartanGround'da GT'ye karşı yapılabilir (arkada payı, doğru noktaların kaybı).
- Riskler:
  - Kenarın arkasındaki doğru arka plan noktalarını da atabilir.
  - CitrusFarm'da etkisi ölçülemiyor, çünkü orada bu yanlılık görünmüyor.
- Yöntem dondurulduğu için önerinin ötesine geçilmedi.

## 2. 5 taramalı tekerlek + IMU kolu neden iki dizide de en kötü

Izgarada (6 koşu, yatay APE) `pg_ideal_ti` (5 tarama, tekerlek + IMU) 04'te 5.17 m, 01'de 5.36 m. Öteki kollar 3.23–4.59 m;
ZED 5.99 / 4.96 m.

### Hata mı? Denetlenenler

- **Yapılandırma.** `ideal_lidar` günlükleri (iti16 / iw16 / i16 / iti16n10) aynı parametreleri gösteriyor:
  - n_tarama 5 ya da 10;
  - deskew açık;
  - aynı LiDAR kolu (lever arm);
  - tekerlek + IMU kollarında aynı TUM (`microstrain/ekf/<dizi>.tum`, 04'te 38118 poz);
  - "atlanan 0".
- **Kare başına biriken tarama.** 5 taramalı kolların bulut başına nokta sayısı aynı (ör. 128983). 10 taramada yaklaşık
  iki katı (254740). Kol gerçekten 5 tarama biriktiriyor.
- **Görünürlük payı.** Attığı nokta payı:

  | Dizi | ti5 | başvuru5 | tekerlek5 | ti10 |
  |---|---:|---:|---:|---:|
  | 04 | %2.8 | %3.0 | %4.9 | %4.1 |
  | 01 | %1.9 | %2.0 | %3.5 | %3.3 |

  ti5, başvuruyla aynı düzeyde.
- **Zamanlama.**
  - EKF ile başvurunun dönme hızları arasında çapraz ilinti gecikmesi +0.01 s (04) ve −0.02 s (01); r = 0.99 / 0.98.
  - 0.4 s pencerede başvuruya göre göreli dönme hatası EKF'de 0.235° RMS (04) ve 0.451° (01). Tekerlekte 3.14° /
    2.40°.
- **VO iç değerleri.** Kare başına medyan özellik / inlier, 6 koşu ortalaması:

  | Kol | 04 | 01 |
  |---|---|---|
  | ti5 | 1541 / 153 | 1745 / 185 |
  | başvuru5 | 1542 / 153 | 1745 / 185 |
  | tekerlek5 | 1542 / 142 | 1745 / 177 |
  | ti10 | 1546 / 164 | 1746 / 192 |

  ti5'in yerel girdisi başvuru5 ile aynı kalitede.
- **H8 derinlik.** ti5'in saklanan halka hatası başvuru5 ile aynı:

  | Dizi | ti5 | başvuru5 |
  |---|---:|---:|
  | 04 | 1.148 m | 1.154 m |
  | 01 | 0.578 m | 0.574 m |

### Fark nereden

`scripts/yon_ayristir.py` (`results/analiz/yon04.txt`, `yon01.txt`): ti5'in fazlası yön birikiminden.
- Yalnız yön hatası bırakılınca hesaplanan APE: ti5 4.32 / 5.28 m, başvuru5 3.54 / 4.06 m (04 / 01).
- 04: ti5'in dönüş ölçek hatası +%0.40, başvuru5'te +%0.07.
- 04: dönüş başına yön hatası ti5 ile başvuru5 arasında r = 0.74 ilintili. Aynı kolun koşuları arasında r ≈ 0.98.
- 01: net yön kayması (Φ_son) ti5'te +20.5°, başvuru5'te +12.0°, tekerlek5'te +13.0°.
- 04'te tekerlek5'in düşük APE'si götürüşmeden geliyor: dönüşlerde +1.2°/dönüş, düzlüklerde −28.5°, Φ_son +0.4°.

**Sonuç: hata değil.** Yapılandırma, tarama sayısı, zamanlama ve görünürlük doğru. ti5'in yerel derinlik ve VO kalitesi
başvuru5 ile aynı. Yerel kalitesi eşit kollar, rotaya bağlı yön hatası birikimi ve götürüşmeyle ~1 m APE ayrışıyor.
6/6 işaret tutarlılığı tekrar oynatmanın belirlenimciliğini gösteriyor (girdi aynı); girdiler üstünde genellemeyi değil.
Öteleme RPE'si de ti5'te biraz daha kötü (3.04 / 2.93 % karşı başvuru 2.86 / 2.68 %); bunun bir kısmı yön kaynaklı.
