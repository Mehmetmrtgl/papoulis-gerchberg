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
- LVI-SAM (`lvio/patches/LVI_SAM_arama.patch`): `/lvio/isaret_mod` 1: işaretli noktalar anahtar kare köşe / yüzey bulutlarına
  eklenmez (tarama-harita eşleştirmesinde kullanılır). Denetim: bayrak kapalı, gerçek 64, 07: yatay APE 0.558 m (K3 10 koşu
  0.547–0.562).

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
