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
