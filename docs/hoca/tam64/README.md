# Ayrı yapı: PG 48 boş satırı 360° dolduruyor

Esas yapı bu değil; esas yapı ve hocaya giden sonuçlar [../README.md](../README.md) içinde. Bu sürüm karşılaştırma için saklanıyor.

**Farkı.** Girdi yalnız o anki 16 kanal: önceki taramalar, poz ve GPS yok. PG, 48 boş satırı kameranın görmediği yanlar ve arka dahil bütün çevrede doldurur. Matris ham taramanın kendisinden kurulur (satır = lazer kanalı). Süzgeç 1/uzaklık üzerinde çalışır, düşey genişlik 0,5, yatay 1,0, 50 yineleme; ayar ayrı bir dizide (KITTI 10) seçildi. Üst ve alt komşu kanalın ikisi de boşsa (gökyüzü, cam) değer yazılmaz.

![Dört matris](dort_matris_07_0669.png)

## Doğruluk

<!-- tablo:dogruluk -->
| PG ile dolan 48 kanal, gerçek 64 kanala göre | KITTI 05 | KITTI 07 | KITTI 09 |
| --- | --- | --- | --- |
| Karşılaştırılan nokta (milyon) | 233,4 | 90,6 | 134,7 |
| Ortanca hata (cm) | 8,8 | 6,7 | 9,4 |
| Ortalama hata (cm) | 64 | 50 | 63 |
| RMSE (m) | 2,20 | 1,89 | 2,22 |
| Hatası 10 cm altında (%) | 53 | 61 | 52 |
| Hatası 20 cm altında (%) | 68 | 74 | 66 |
| Hatası 50 cm altında (%) | 80 | 85 | 80 |
| Hatası 1 m altında (%) | 87 | 90 | 88 |
| Ortanca bağıl hata (uzaklığın %'si) | 1,1 | 0,8 | 1,1 |
| Gerçek noktalardan karşılığı üretilen (%) | 99 | 99 | 99 |
| Gerçek ölçümü olmayan yere yazılan (%) | 7 | 8 | 7 |
<!-- /tablo -->

<!-- tablo:uzaklik -->
| Uzaklık | KITTI 05: ortanca hata (cm) | KITTI 07: ortanca hata (cm) | KITTI 09: ortanca hata (cm) | Noktaların payı (%) |
| --- | --- | --- | --- | --- |
| 1–10 m | 6 | 5 | 6 | 62 / 65 / 59 |
| 10–20 m | 15 | 12 | 17 | 26 / 25 / 28 |
| 20–40 m | 50 | 47 | 58 | 10 / 8 / 10 |
| 40–80 m | 310 | 268 | 215 | 2 / 2 / 3 |
<!-- /tablo -->

<!-- tablo:yontem -->
| 48 kanal nasıl dolduruldu (ortanca / RMSE) | KITTI 05 | KITTI 07 | KITTI 09 |
| --- | --- | --- | --- |
| PG | 8,8 cm / 2,20 m | 6,7 cm / 1,89 m | 9,4 cm / 2,22 m |
| İki kanal arasında doğrusal ara değer | 8,1 cm / 2,27 m | 6,3 cm / 1,95 m | 8,9 cm / 2,28 m |
| En yakın kanalı kopyalama | 16,3 cm / 2,65 m | 13,5 cm / 2,27 m | 21,1 cm / 2,66 m |
<!-- /tablo -->

PG'nin doğruluğu, iki kanal arasında düz doğrusal ara değer almakla hemen hemen aynı: ortancası biraz büyük, RMSE'si biraz küçük. Kameradan gelen başlangıç değeri sonucu değiştirmiyor (ortanca fark 0,0000 m).

![Hata dağılımı](dogruluk.png)

Yalnız kameranın gördüğü bölgede iki sürüm:

<!-- tablo:bolge -->
| Yalnız kameranın gördüğü bölgede | KITTI 05 | KITTI 07 | KITTI 09 |
| --- | --- | --- | --- |
| Ortanca hata (cm), esas yapı | 15,2 | 16,3 | 15,4 |
| Ortanca hata (cm), bu sürüm | 12,7 | 10,3 | 13,2 |
| RMSE (m), esas yapı | 2,30 | 2,05 | 2,31 |
| RMSE (m), bu sürüm | 2,72 | 2,26 | 2,59 |
| Hatası 20 cm altında (%), esas yapı | 56 | 55 | 56 |
| Hatası 20 cm altında (%), bu sürüm | 59 | 64 | 58 |
| Bütün boş hücrelerden dolan (%), esas yapı | 13 | 13 | 13 |
| Bütün boş hücrelerden dolan (%), bu sürüm | 99 | 99 | 99 |
<!-- /tablo -->

## APE

<!-- tablo:ape -->
| Yatay APE (m) | KITTI 05 | KITTI 07 | KITTI 09 |
| --- | --- | --- | --- |
| 16 kanal | 3,55 (2,97–3,63) | 0,50 (0,48–0,51) | 5,26 (4,98–5,30) |
| PG ile dolu 64 kanal (bu sürüm) | 3,04 | 0,36 (0,35–0,38) | 4,53 |
| Gerçek 64 kanal | 2,12 (2,08–2,34) | 0,29 (0,29–0,33) | 3,38 (3,06–3,45) |
| Esas yapı (PG yalnız önde + 9 eski tarama) | 0,92 (0,70–1,01) | 0,29 (0,23–0,34) | 2,45 (2,07–2,72) |

| 3B APE (m) | KITTI 05 | KITTI 07 | KITTI 09 |
| --- | --- | --- | --- |
| 16 kanal | 4,60 (3,55–4,63) | 0,58 (0,55–0,59) | 5,75 (5,48–5,88) |
| PG ile dolu 64 kanal (bu sürüm) | 3,62 | 0,71 (0,62–0,74) | 4,66 |
| Gerçek 64 kanal | 2,77 (2,77–2,87) | 0,46 (0,46–0,48) | 4,05 (3,77–4,10) |
| Esas yapı (PG yalnız önde + 9 eski tarama) | 1,98 (1,81–1,99) | 0,37 (0,32–0,39) | 2,80 (2,59–2,99) |
<!-- /tablo -->

Parantez içi, taramanın farklı üçte biriyle yapılan tekrarların en küçüğü ve en büyüğü. Bu sürümün yatay APE'si üç dizide de 16 kanal ile gerçek 64 kanalın arasında; 05'teki fark 16 kanalın kendi tekrarlarının içinde kalıyor. 3B APE 07'de 16 kanaldan kötü (0,71 m'ye karşı 0,58 m). 05 ve 09'da bu sürümün tek koşusu var.

![KITTI 05](yorunge_05.png)
![KITTI 07](yorunge_07.png)
![KITTI 09](yorunge_09.png)

## evo

<!-- tablo:evo -->
| Dizi | Koşu | Bizim yatay APE | evo yatay APE | Bizim 3B APE | evo 3B APE | evo RPE, 100 m (%) |
| --- | --- | --- | --- | --- | --- | --- |
| KITTI 05 | 16 kanal | 3,550 | 3,544 | 4,599 | 4,596 | 0,90 |
| KITTI 05 | PG ile dolu 64 kanal | 3,041 | 3,034 | 3,618 | 3,611 | 0,60 |
| KITTI 05 | Gerçek 64 kanal | 2,076 | 2,069 | 2,770 | 2,764 | 0,83 |
| KITTI 05 | Esas yapı | 1,009 | 1,005 | 1,992 | 1,990 | 0,74 |
| KITTI 07 | 16 kanal | 0,499 | 0,490 | 0,579 | 0,570 | 0,82 |
| KITTI 07 | PG ile dolu 64 kanal | 0,355 | 0,352 | 0,740 | 0,741 | 0,62 |
| KITTI 07 | Gerçek 64 kanal | 0,295 | 0,286 | 0,458 | 0,451 | 0,81 |
| KITTI 07 | Esas yapı | 0,289 | 0,284 | 0,374 | 0,369 | 0,69 |
| KITTI 09 | 16 kanal | 5,265 | 5,283 | 5,753 | 5,771 | 0,89 |
| KITTI 09 | PG ile dolu 64 kanal | 4,532 | 4,531 | 4,659 | 4,658 | 1,07 |
| KITTI 09 | Gerçek 64 kanal | 3,382 | 3,397 | 4,050 | 4,063 | 0,89 |
| KITTI 09 | Esas yapı | 2,455 | 2,463 | 2,798 | 2,808 | 0,75 |

27 koşunun hepsinde en büyük fark: yatay 1,9 cm, 3B 1,8 cm.
<!-- /tablo -->

## Rastgele 5 kare

[KITTI 05](KITTI_05_5_kare.pdf), [KITTI 07](KITTI_07_5_kare.pdf), [KITTI 09](KITTI_09_5_kare.pdf)

## Yeniden üretme

```bash
P=~/micromamba/envs/adaptive/bin/python
vc/tam64_uret.sh 15 "07:16 09:24 05:40"   # bag'ler ve ölçümler
$P vc/tam64_olc.py; $P vc/hoca_sekil.py tam; $P vc/tam64_kare.py
$P vc/hoca_yorunge.py --tam; $P vc/hoca_evo.py --tam; $P vc/tam64_tablo.py --yaz
```
