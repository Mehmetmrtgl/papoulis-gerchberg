# Hocanın soruları: algoritmanın 64 kanalı ile gerçek 64 kanal

Veri: KITTI 05, 07, 09 (toplam 5453 kare). Odometri: FAST-LIVO2. Doğru kabul edilen: ham HDL-64E taramasının 64 kanalı.

**Algoritma (esas yapı).** Matris 64 satır (kanal) × 2008 sütun (yön). Satırların 16'sı ölçüm (1/4), 48'i boş. Önceki 9 tarama aynı ana taşınıp eklenir. PG boş hücreleri yalnız kameranın gördüğü yerde doldurur. Ölçülen hücreler her yinelemede aynen geri konur; stereo derinliği yalnız başlangıç değeridir.

## Özet

- **Doğruluk:** PG'nin ürettiği noktaların ortanca hatası 15–16 cm. Noktaların %55'inin hatası 20 cm'den, %83'ününki 1 m'den küçük. Yakında (10 m'ye kadar) 7–8 cm, 40 m'den uzakta 2–3 m.
- **Yörüngeler:** Üç dizide de kopma, sıçrama ya da ölçek hatası yok; yol referansla örtüşüyor.
- **APE neden gerçek 64'ten iyi:** İki koşu aynı bilgiyi kullanmıyor. PG yalnız 16 kanalı kullanınca gerçek 64 kanalı geçemiyor. Algoritma buna stereo kameranın derinliğini ve OXTS'nin hızıyla (konumuyla değil) yerleştirilmiş önceki 9 taramayı ekliyor. 05'te kazanç esas olarak kameradan, 09'da ön tarafın dolmasından ve OXTS hızıyla yapılan hizalamadan geliyor; 07'de fark yok.
- **PG'nin APE'deki payı:** Aynı hücreler PG'siz, yalnız kamera derinliğiyle dolunca APE üç dizide de aynı ya da daha düşük. PG büyük derinlik hatalarını azaltıyor, APE'yi değil.
- **Çakışan ölçümler:** Aynı hücreye iki ölçüm düşerse sensöre yakın olan yazılıyor. Kuralı değiştirmek PG'nin ortanca hatasını en çok 0,3 cm oynatıyor.
- **evo:** Aynı pozlar verilince sonuç birebir aynı; ham çıktılarla en büyük fark 2 cm.

## 1. Gerçek 64 kanala göre doğruluk

Gerçek taramanın gizlenen 48 kanalı doğru kabul edildi. PG'nin ürettiği her nokta, matriste aynı hücredeki gerçek ölçümle karşılaştırıldı; bütün kareler kullanıldı.

<!-- tablo:dogruluk -->
| PG'nin ürettiği noktalar, gerçek 64 kanala göre | KITTI 05 | KITTI 07 | KITTI 09 |
| --- | --- | --- | --- |
| Karşılaştırılan nokta (milyon) | 29,5 | 11,2 | 16,6 |
| Ortanca hata (cm) | 15,2 | 16,3 | 15,4 |
| Ortalama hata (cm) | 84 | 75 | 81 |
| RMSE (m) | 2,30 | 2,05 | 2,31 |
| Hatası 10 cm altında (%) | 38 | 37 | 38 |
| Hatası 20 cm altında (%) | 56 | 55 | 56 |
| Hatası 50 cm altında (%) | 73 | 73 | 73 |
| Hatası 1 m altında (%) | 82 | 83 | 83 |
| Ortanca bağıl hata (uzaklığın %'si) | 1,3 | 1,3 | 1,3 |
<!-- /tablo -->

Ortalama ve RMSE ortancadan çok büyük, çünkü nesne kenarlarında ve uzakta az sayıda nokta metrelerce sapıyor.

<!-- tablo:uzaklik -->
| Uzaklık | KITTI 05: ortanca hata (cm) | KITTI 07: ortanca hata (cm) | KITTI 09: ortanca hata (cm) | Noktaların payı (%) |
| --- | --- | --- | --- | --- |
| 1–10 m | 7 | 8 | 7 | 35 / 33 / 31 |
| 10–20 m | 17 | 18 | 16 | 44 / 46 / 45 |
| 20–40 m | 73 | 68 | 67 | 18 / 18 / 19 |
| 40–80 m | 254 | 269 | 228 | 4 / 3 / 5 |
<!-- /tablo -->

PG'nin doldurduğu alan:

<!-- tablo:kapsam -->
| Dolan yer | KITTI 05 | KITTI 07 | KITTI 09 |
| --- | --- | --- | --- |
| Boş hücrelerden kameranın gördüğü (%) | 17 | 17 | 17 |
| Kameranın gördüğü boş hücrelerden PG ile dolan (%) | 79 | 77 | 78 |
| Bütün boş hücrelerden PG ile dolan (%) | 13 | 13 | 13 |
<!-- /tablo -->

Kameranın gördüğü boş hücrelerin %5–7'sine eski taramaların ölçümü düşüyor. Geri kalan %15–17 boş kalıyor, çünkü orada stereo eşleşme yok: sol kenardaki dar şerit, camlar, nesne kenarları.

Aynı hücreler daha basit yollarla doldurulsaydı:

<!-- tablo:yontem -->
| Aynı hücreler neyle doldurulursa (ortanca / RMSE) | KITTI 05 | KITTI 07 | KITTI 09 |
| --- | --- | --- | --- |
| PG (algoritma) | 15,2 cm / 2,30 m | 16,3 cm / 2,05 m | 15,4 cm / 2,31 m |
| Yalnız LiDAR: üst ve alt ölçüm arasında ara değer | 11,1 cm / 2,67 m | 10,1 cm / 2,44 m | 12,4 cm / 2,54 m |
| Yalnız kamera derinliği | 13,9 cm / 3,03 m | 15,4 cm / 2,97 m | 15,4 cm / 3,19 m |
<!-- /tablo -->

PG'nin büyük hataları en az (RMSE en düşük). Tipik (ortanca) hatada düz LiDAR ara değeri daha iyi; yalnız kamera derinliği de PG'den kötü değil.

![Hata dağılımı](dogruluk.png)

## 2. Yörüngeler

![KITTI 05](yorunge_05.png)
![KITTI 07](yorunge_07.png)
![KITTI 09](yorunge_09.png)

<!-- tablo:ape -->
| Yatay / 3B APE (m) | KITTI 05 | KITTI 07 | KITTI 09 |
| --- | --- | --- | --- |
| 16 kanal | 3,61 / 4,04 | 0,49 / 0,58 | 5,17 / 5,63 |
| Gerçek 64 kanal | 2,49 / 2,97 | 0,30 / 0,53 | 3,26 / 3,95 |
| Algoritma: 16 kanal + önceki 9 tarama + PG | 1,02 / 1,76 | 0,27 / 0,41 | 1,93 / 2,45 |
<!-- /tablo -->

Ardışık pozlar arasında boşluk yok (en çok 0,105 s). Yol uzunluğunun referansa oranı 0,998–1,000.

## 3. APE nasıl gerçek 64 kanaldan iyi çıkıyor?

İki koşu aynı bilgiyi kullanmıyor. Gerçek 64 kanal koşusu tek taramayla çalışıyor. Algoritma 16 kanala iki bilgi daha ekliyor: stereo kameranın derinliği ve OXTS hızıyla yerleştirilmiş önceki 9 tarama. OXTS'den yalnız ileri hız ve dönüş hızları alınır, GPS konumu alınmaz; hız OXTS'nin GPS ile ataletli ölçümü birleştiren çıktısıdır. Stereo her karede yalnız PG'nin başlangıç değeridir, ama 5 yinelemeden sonra PG noktalarındaki ağırlığı hâlâ %62–64'tür (100 yinelemede %1; `vc/hoca_unut.py`, 12 kare).

PG yalnız 16 kanalı kullandığında sonuç beklendiği gibi: APE gerçek 64 kanaldan kötü (tablonun ikinci satırı).

Hangi bilginin ne kattığını görmek için girdi sabit tutuldu (16 kanal + önceki 9 tarama), yalnız öndeki boş hücrelere konan değer değiştirildi. Parantez içi, taramanın farklı üçte biriyle yapılan tekrarların en küçüğü ve en büyüğü; parantez yoksa tek koşu var. Bu koşular bağımsız tekrar olduğu için sayılar bölüm 2'dekilerden biraz farklı; 09'da algoritmanın tekrarları (2,07–2,72 m) oradaki tek koşudan (1,93 m) kötü.

<!-- tablo:kontrol -->
| Yatay APE (m) | KITTI 05 | KITTI 07 | KITTI 09 |
| --- | --- | --- | --- |
| 16 kanal, tek tarama | 3,55 (2,97–3,63) | 0,50 (0,48–0,51) | 5,26 (4,98–5,30) |
| PG yalnız 16 kanaldan, tek tarama, kamera yok (ayrı yapı) | 3,04 | 0,36 (0,35–0,38) | 4,53 |
| Gerçek 64 kanal, tek tarama | 2,12 (2,08–2,34) | 0,29 (0,29–0,33) | 3,38 (3,06–3,45) |
| Gerçek 64 kanal + önceki 9 tarama | 2,04 (1,82–2,27) | 0,37 (0,36–0,38) | 3,15 (3,01–3,25) |
| 16 kanal + 9 tarama, öndeki boş hücreler boş | 1,86 (1,69–1,89) | 0,39 (0,33–0,50) | 4,22 (3,94–4,62) |
| … yalnız LiDAR ara değeriyle dolu | 1,89 (1,78–2,02) | 0,44 (0,40–0,48) | 2,84 (2,52–3,12) |
| … gerçek 64 kanalın ölçümüyle dolu | 1,62 (1,52–1,76) | 0,38 (0,30–0,44) | 1,73 (1,68–2,00) |
| … yalnız kamera derinliğiyle dolu (PG yok) | 0,80 (0,63–0,87) | 0,24 (0,23–0,26) | 1,88 (1,49–2,12) |
| … PG + kamera başlangıcıyla dolu (algoritma) | 0,92 (0,70–1,01) | 0,29 (0,23–0,34) | 2,45 (2,07–2,72) |
| Algoritma, eski taramalar GPS'siz pozla | 1,36 (1,13–1,61) | 0,25 (0,24–0,28) | 3,27 (3,15–3,29) |
<!-- /tablo -->

![Kontrol koşuları](kontrol.png)

- **05: kazanç esas olarak kameradan.** Öndeki boş hücreler gerçek 64 kanalın ölçümüyle dolunca APE 1,86 m'den 1,62 m'ye, kamera derinliğiyle dolunca 0,80 m'ye iniyor. Eski taramaları OXTS hızıyla hizalamanın da payı var (16 kanallı koşunun kendi pozuyla 1,36 m).
- **07: fark yok.** Algoritma ile gerçek 64 kanal arasındaki fark, tekrarlar arasındaki oynamadan küçük.
- **09: kazanç ön tarafın dolmasından ve OXTS hızıyla yapılan hizalamadan.** Hücreler hangi kaynakla dolarsa dolsun APE belirgin düşüyor; en iyi sonuç gerçek ölçüm ve kamera derinliğiyle, algoritma onlardan biraz kötü. Eski taramalar GPS'siz konumla yerleştirilince kazancın çoğu gidiyor.
- **PG'nin kendisi APE'yi düşürmüyor.** Aynı hücreler PG'siz, yalnız kamera derinliğiyle dolunca APE üç dizide de aynı ya da daha düşük. PG'nin katkısı büyük derinlik hatalarını azaltmak (bölüm 1, RMSE).

APE noktaların doğruluğunu değil, yol boyunca biriken konum hatasını ölçer. 05 ve 09'da bu hatanın neredeyse tamamı yavaş biriken yön kaymasıdır:

<!-- tablo:yon -->
| Biriken yön kayması (100 m'de derece) | KITTI 05 | KITTI 07 | KITTI 09 |
| --- | --- | --- | --- |
| 16 kanal | 0,24 | 0,19 | 0,26 |
| Gerçek 64 kanal | 0,12 | 0,09 | 0,16 |
| Algoritma | 0,05 | 0,12 | 0,10 |
<!-- /tablo -->

Tek noktadaki 15 cm'lik hata, her karede binlerce nokta birlikte kullanıldığı için ortalanır. 100 m'de 0,1°'lik yön kayması ise ortalanmaz, 2 km'de metrelere çıkar. Olası açıklama: LiDAR kanalını artırmak aynı sensörün aynı hatasını taşır, kameranın hatası bundan bağımsızdır; bu yüzden kamera kaymayı daha çok azaltıyor.

## 4. Rastgele 5 kare

Kareler her dizide bir kez, rastgele çekildi; sonuca bakılıp değiştirilmedi. Her sayfada sırayla ham 64 kanal, maskelenmiş 16 kanal (1/4), önceki 9 taramadan kalan noktalar eklenmiş hâli (PG'nin girdisi), PG'nin doldurduğu 64 kanal ve hata haritası var.

- [KITTI 05](kareler/KITTI_05_5_kare.pdf): 203, 1098, 1354, 1977, 2515
- [KITTI 07](kareler/KITTI_07_5_kare.pdf): 62, 237, 629, 669, 865
- [KITTI 09](kareler/KITTI_09_5_kare.pdf): 491, 576, 643, 913, 1166

![KITTI 09, kare 913](kareler/09_0913.png)

## 5. 10 tarama birleşirken hangi ölçüm alınıyor?

1. 10 tarama, aracın konumuyla kameranın çekim anına taşınır.
2. Eski nokta, şimdiki taramanın komşu iki kanalda gördüğü yüzeyin %20'den fazla arkasındaysa atılır.
3. Ortam 50 cm'lik küplere bölünür. Küpte şimdiki taramanın noktası varsa eski nokta alınmaz; yoksa yalnız en yeni eski nokta alınır.
4. Kalan noktalar matrise yazılır. Satır, noktanın açısına en yakın kanaldır. Bir hücreye birden çok nokta düşerse **sensöre en yakın olan** yazılır; ortalama alınmaz. Gerekçesi: LiDAR bir yönde yalnız ilk çarptığı yüzeyi görür.

<!-- tablo:cakisma -->
| Kare başına | KITTI 05 | KITTI 07 | KITTI 09 |
| --- | --- | --- | --- |
| Önceki 9 taramadaki nokta | 283 bin | 273 bin | 281 bin |
| … arkada kaldığı için atılan (%) | 7 | 5 | 5 |
| … küpünde şimdiki tarama olduğu için alınmayan (%) | 62 | 67 | 56 |
| … matrise giren (%) | 2,2 | 2,0 | 3,1 |
| Dolu hücrelerden şimdiki ölçümle eski noktanın çakıştığı (%) | 4,3 | 3,9 | 5,3 |
| Bu çakışmalarda eski noktanın yazıldığı (%) | 50 | 49 | 52 |
<!-- /tablo -->

Kural yalnız PG'nin kullandığı matris için geçerli; odometriye giden nokta bulutunda çakışan iki nokta da kalıyor. Zayıf yanı: eski nokta daha yakınsa şimdiki ölçümün yerine geçebiliyor. Öteki kurallar da denendi (her onuncu kare):

<!-- tablo:kural -->
| PG'nin hatası: ortanca / RMSE | KITTI 05 | KITTI 07 | KITTI 09 |
| --- | --- | --- | --- |
| En yakın nokta (algoritma) | 14,9 cm / 2,28 m | 16,4 cm / 2,06 m | 15,4 cm / 2,32 m |
| Önce şimdiki tarama, sonra en yeni | 14,9 cm / 2,28 m | 16,3 cm / 2,06 m | 15,3 cm / 2,32 m |
| Aynısı + önde kalmış eski noktalar da atılır | 14,9 cm / 2,27 m | 16,1 cm / 2,05 m | 15,3 cm / 2,31 m |
<!-- /tablo -->

PG'nin hatası neredeyse değişmiyor. APE'ye etkisi ayrıca koşulmadı.

## 6. evo ile karşılaştırma

[evo](https://github.com/MichaelGrupp/evo) 1.38.3 kullanıldı: `evo_ape` (ölçeksiz hizalama, 3B ve yatay düzlem), `evo_rpe`, `evo_traj`. İki ayrı denetim yapıldı:

- **Aynı pozlar:** Bizim ölçümün kullandığı pozlar evo'ya verildi; fark 0,000000 m.
- **Ham çıktı:** Programın ham çıktısı evo'ya verildi, eşleştirmeyi evo yaptı. Küçük fark, zaman eşlemesinden ve pozun IMU ile LiDAR merkezinden okunmasından geliyor.

<!-- tablo:evo -->
| Dizi | Koşu | Bizim yatay APE (m) | evo yatay APE (m) | Bizim 3B APE (m) | evo 3B APE (m) | evo RPE, 100 m'de (%) |
| --- | --- | --- | --- | --- | --- | --- |
| KITTI 05 | 16 kanal | 3,615 | 3,613 | 4,044 | 4,042 | 0,86 |
| KITTI 05 | Gerçek 64 kanal | 2,490 | 2,483 | 2,970 | 2,964 | 0,83 |
| KITTI 05 | Algoritma | 1,015 | 1,011 | 1,762 | 1,759 | 0,73 |
| KITTI 07 | 16 kanal | 0,490 | 0,479 | 0,577 | 0,567 | 0,81 |
| KITTI 07 | Gerçek 64 kanal | 0,296 | 0,288 | 0,533 | 0,526 | 0,81 |
| KITTI 07 | Algoritma | 0,272 | 0,265 | 0,407 | 0,402 | 0,68 |
| KITTI 09 | 16 kanal | 5,170 | 5,190 | 5,630 | 5,649 | 0,89 |
| KITTI 09 | Gerçek 64 kanal | 3,257 | 3,271 | 3,948 | 3,961 | 0,89 |
| KITTI 09 | Algoritma | 1,933 | 1,940 | 2,453 | 2,461 | 0,78 |

Karşılaştırılan 104 koşuda en büyük fark: yatay 2,0 cm, 3B 1,9 cm.
<!-- /tablo -->

evo'nun yörünge ve hata çizimleri: `evo/05`, `evo/07`, `evo/09`. evo, kendi deposundan alınan kaynakla (`veri/evo/kaynak`, d50976e) `evo:latest` Docker görüntüsünde koşuyor.

## 7. Yeniden üretme

```bash
P=~/micromamba/envs/adaptive/bin/python
vc/hoca_uret.sh 15 --faz 0,1,2        # ölçümler ve kontrol girdileri (veri/hoca, veri/bag); --kol c: yalnız kamera, --oz: GPS'siz poz
vc/hoca_kos.sh is.txt "t p g k i" 0 "07 09 05"; python3 vc/seri.py 6 is.txt 18   # kontrol koşuları
$P vc/hoca_olc.py                     # doğruluk -> olcum.json
$P vc/hoca_sekil.py dogruluk; $P vc/hoca_sekil.py kontrol
$P vc/hoca_yorunge.py                 # yörüngeler -> yorunge_*.png
$P vc/hoca_kare.py                    # rastgele 5 kare -> kareler/
$P vc/hoca_cakisma.py                 # çakışan ölçümler -> cakisma.json
$P vc/hoca_kayma.py                   # yön kayması -> kayma.json
$P vc/hoca_evo.py                     # evo (vc/evo.sh ile Docker'da) -> evo/
$P vc/hoca_tablo.py --yaz             # bu belgedeki tablolar
```

Bölüm 1, 2, 4 ve 6'daki algoritma koşuları son sürümün kendi çıktılarıdır; kontrol koşuları aynı girdiyi üreten bağımsız tekrarla yapıldı (üretilen bulut 5453 karenin hepsinde birebir aynı).

## Ayrı yapı: 360° dolgu

PG'nin 48 boş satırı kameradan bağımsız, aracın bütün çevresinde doldurduğu sürüm ayrı tutuluyor: [tam64/README.md](tam64/README.md). Bu belgede o sürümden yalnız bölüm 3'teki ikinci satır var.
