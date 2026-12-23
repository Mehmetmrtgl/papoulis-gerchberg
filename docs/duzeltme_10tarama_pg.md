# 10 tarama ve PG neden APE'yi artırıyordu, ne düzeltti (KITTI, 2026-12-23)

Dal `version-claude`, klasör `~/papoulis-gerchberg-version-claude`. Sayılar yatay APE (m).

Girdiler:
- Yeni kollar yalnız LiDAR, kamera ve OXTS'nin ham IMU'sunu (ivme, açısal hız) kullanıyor. LVI-SAM'da ilk yönelim OXTS'den geliyor
  (GPS destekli, yalnız ilk örnek).
- "EKF pozu" eski 10 tarama kollarının pozu: OXTS'nin ileri hızı ve jiroskobu (`docs/kitti_kanal.md` §2e). OXTS hızı GPS
  destekli olduğundan o kollar dolaylı olarak GPS'e de dayanıyordu; yeni kollar bu pozu kullanmıyor.
- GT yalnız ölçmek ve teşhis için kullanıldı; "GT" yazan satırlar yöntem değil, teşhistir.

Koşu türleri:
- **FAST-LIVO2 (yeni)**: çevrimdışı ve belirlenimci. Aynı ikili ve aynı girdi bit bit aynı yörüngeyi verir. Tekrar sayısı,
  nokta seyreltmesinin başlangıç kaydırması (faz 0–2) değiştirilerek elde edildi: aynı bulutun farklı üçte birleri.
- **FAST-LIVO2 (eski), LVI-SAM, RTAB-Map**: canlı, `rosbag play` 1×.
- Hücreler: ortanca [en küçük–en büyük] (koşu sayısı). Iraksayan (APE > 20 m) ya da yarıda kalan koşular ortancaya girmez,
  ayrıca sayılır.

## 1. Sonuç

**Nedenler**
- **PG neden düz 16'dan kötüydü** (FAST-LIVO2'de 05, 07, 10, 08; LVI-SAM'da 05 ve 10): PG noktaları kalıcı haritaya yazılıyordu;
  sonraki taramalar PG'nin kendi yanlış düzlemlerine tutunuyordu. LVI-SAM'da ek olarak görsel ilk tahmini bozuyordu.
- **10 tarama neden APE'yi artırıyordu (FAST-LIVO2, RTAB-Map):** eski taramalar EKF pozuyla birleştiriliyordu. FAST-LIVO2'de konum
  güncellemesindeki bilginin %94'ü onlardan geldiği için sistem LiDAR'ı değil, EKF'nin hatasını izliyordu.

**Düzeltme**
- PG yalnız konum güncellemesinde kullanılıyor, haritaya yazılmıyor.
- Eski taramalar algoritmanın kendi pozuyla birleştiriliyor ve yalnız haritaya yazılıyor, güncellemede kullanılmıyor.
- LVI-SAM'da ayrıca görsel ilk tahmin denetleniyor, tarama içi öteleme düzeltmesi açıldı, düzlemden 15 cm'den uzak PG noktası
  atılıyor.

**Yatay APE, m**

<!-- tablo:fl_ana -->
| FAST-LIVO2 | 05 | 07 | 09 | 10 (doğrulama) | 08 (doğrulama) |
|---|---|---|---|---|---|
| düz 16 (eski, canlı) | 3,57 [2,61–3,87] (10) | 0,48 [0,45–0,51] (10) | 5,13 [4,97–5,35] (10) | – | – |
| düz 16 | 3,26 [2,97–3,55] (2) | 0,50 [0,48–0,51] (3) | 5,26 [4,98–5,30] (3) | 1,62 [1,59–1,65] (2) | 5,70 (1) |
| PG, eski (canlı) | 5,27 [5,19–5,42] (3) | 1,29 [1,27–1,34] (3) | 4,45 [4,23–4,45] (3) | – | – |
| PG, eski ayar, yeni düzen | 4,87 (1) | 1,40 [1,22–1,43] (3) | 4,08 [3,96–4,53] (3) | 1,85 [1,81–1,90] (2) | 6,63 (1) |
| **PG, yeni** | 0,84 [0,82–0,86] (2) | 0,23 [0,21–0,35] (3) | 3,12 [3,01–3,33] (3) | 1,02 [1,01–1,03] (2) | 2,59 (1) |
| **PG, yeni, sabit desen** | 0,89 (1) | 0,18 [0,17–0,23] (3) | 3,66 [3,62–3,81] (3) | 0,94 (1) | 3,62 (1) |
| 16 + 10 tarama, eski (canlı) | 5,47 [5,43–5,50] (2), 1 yarıda kaldı | 3,55 [1,97–8,91] (3) | 8,22 (1), 2 ıraksadı | – | – |
| **16 + 10 tarama, yeni** | 2,45 (1) | 0,41 [0,39–0,45] (3) | 2,65 [2,46–2,75] (3) | 1,50 [1,44–1,55] (2) | 3,09 (1) |
| **16 + 10 tarama + PG, yeni** | 0,41 [0,40–0,43] (2) | 0,30 [0,28–0,31] (3) | 1,11 [0,92–1,30] (3) | 1,02 [0,94–1,04] (3) | 1,31 (1) |
| **16 + 10 tarama + PG, yeni, sabit desen** | – | 0,30 (1) | 0,83 (1) | – | – |
| 16 + 3 tarama + PG, yeni | – | 0,30 (1) | 0,89 (1) | 1,09 (1) | – |
| gerçek 64 (eski, canlı) | 2,34 [1,98–2,68] (10) | 0,29 [0,28–0,30] (10) | 3,21 [3,01–3,34] (10) | – | – |
| gerçek 64 | 2,08 (1) | 0,29 [0,29–0,33] (3) | 3,38 [3,06–3,45] (3) | 1,31 (1) | – |
<!-- /tablo -->

<!-- tablo:lv_ana -->
| LVI-SAM | 05 | 07 | 09 | 10 (doğrulama) | 08 (doğrulama) |
|---|---|---|---|---|---|
| düz 16, eski | 2,43 [2,38–18,57] (9), 1 ıraksadı | 0,59 [0,58–0,61] (11) | 9,84 [9,81–9,94] (10) | 1,20 (1) | – |
| **düz 16, yeni** | 1,75 [1,71–1,78] (2) | 0,41 [0,41–0,41] (2) | 1,66 [1,66–1,67] (2) | 1,04 (1) | 3,03 (1) |
| PG, eski | 1,83 (1), 2 ıraksadı | 0,51 [0,50–0,51] (3) | 9,55 [9,14–9,61] (3) | 1,54 (1) | – |
| **PG, yeni** | 0,78 [0,76–0,80] (2) | 0,25 [0,25–0,26] (2) | 0,70 [0,70–0,70] (2) | 0,81 (1) | 1,34 (1) |
| **PG, yeni, sabit desen** | – | 0,25 (1) | 0,74 (1) | 0,83 (1) | – |
| 16 + 10 tarama, eski | 1,72 [1,69–1,74] (3) | 0,50 [0,46–0,51] (3) | 1,95 [1,86–1,98] (3) | – | – |
| 16 + 10 tarama, yeni | 1,73 (1) | 0,46 (1) | 2,06 (1) | 1,10 (1) | – |
| gerçek 64, eski | 1,17 [1,02–1,19] (9), 1 ıraksadı | 0,55 [0,55–0,56] (10) | 7,32 [7,29–7,38] (10) | – | – |
| gerçek 64, yeni | – | 0,33 (1) | 1,25 (1) | – | – |
<!-- /tablo -->

- "Yeni düzen": çevrimdışı koşucu ve belirlenimci mod. Düz 16'nın iki satırı aynı düzeyde, yani karşılaştırma zemini kaymadı.
- **Sabit desen:** öteki PG satırlarında noktalar, gizli 48 halkanın gerçekte dönüş verdiği yönlere konuyor (eski deneylerdeki gibi).
  Derinlik oradan gelmiyor, ama yön bilgisi gerçek kullanımda olmaz. Sabit desen satırı bu bilgiyi kullanmaz; gerçek kullanımın
  karşılığı odur.
- 3 tarama, 10 tarama kadar iyi, ama yalnız PG ile birlikteyken. PG olmadan 09'da 3 tarama 3,55, 10 tarama 2,65 m.

<!-- tablo:olculer -->
3B APE, m (ortanca):

|  | 05 | 07 | 09 | 10 (doğrulama) | 08 (doğrulama) |
|---|---|---|---|---|---|
| FAST-LIVO2 düz 16 | 4,07 | 0,58 | 5,75 | 3,01 | 7,52 |
| FAST-LIVO2 PG, yeni | 2,12 | 0,33 | 3,71 | 2,73 | 5,71 |
| FAST-LIVO2 16 + 10 tarama, yeni | 3,05 | 0,62 | 3,28 | 2,84 | 5,05 |
| FAST-LIVO2 16 + 10 tarama + PG, yeni | 1,39 | 0,40 | 2,19 | 2,63 | 4,21 |
| LVI-SAM düz 16, yeni | 2,18 | 0,52 | 3,25 | 1,42 | 4,34 |
| LVI-SAM PG, yeni | 1,24 | 0,51 | 2,62 | 1,13 | 3,44 |

KITTI göreli öteleme hatası, % (ortanca):

|  | 05 | 07 | 09 | 10 (doğrulama) | 08 (doğrulama) |
|---|---|---|---|---|---|
| FAST-LIVO2 düz 16 | 1,31 | 0,77 | 1,75 | 1,98 | 1,42 |
| FAST-LIVO2 PG, yeni | 1,02 | 0,66 | 1,54 | 1,79 | 1,30 |
| FAST-LIVO2 16 + 10 tarama, yeni | 1,03 | 0,69 | 1,41 | 1,60 | 1,23 |
| FAST-LIVO2 16 + 10 tarama + PG, yeni | 0,74 | 0,56 | 1,17 | 1,48 | 1,16 |
| LVI-SAM düz 16, yeni | 0,59 | 0,39 | 0,84 | 0,83 | 0,96 |
| LVI-SAM PG, yeni | 0,57 | 0,42 | 0,79 | 0,67 | 0,95 |
<!-- /tablo -->

## 2. Nedenler

### 2.1 FAST-LIVO2 + PG: sorun PG noktalarının haritaya girmesiydi
- FAST-LIVO2 her noktayı kalıcı voxel haritasına ekliyor ve sonraki taramaları bu haritadaki düzlemlere oturtuyor.
- PG noktalarının %78'i herhangi bir LiDAR pikselinden 5 pikselden uzakta (halka aralığı 17–25 piksel, PG'nin süzgeci
  yaklaşık 4,5 piksel yayıyor). Oralarda derinlik, yumuşatılmış stereodur; %23–25'inin yüzeye dik hatası 0,2 m'den büyük.
- PG haritadayken PG noktalarının %63–72'si bir düzlem buluyor. Harita yalnız gerçek noktalardan kurulunca bu pay %38–53.
  Aradaki fark, PG'nin kendi kurduğu yanlış düzlemlere tutunan noktalar.
- PG yalnız konum güncellemesinde kullanılıp haritaya yazılmayınca yanlış noktaları 3σ kapısı eliyor, doğruları işe yarıyor.
  Tersi (PG yalnız haritada) düz 16'dan kötü: 05/07/09/10'da 5,76 / 1,05 / 6,68 / 2,37 m; düz 16: 3,26 / 0,50 / 5,26 / 1,62.

### 2.2 FAST-LIVO2 + 10 tarama: sorun eski taramaların pozuydu
- 0,9 saniyelik pencerede ortanca göreli poz hatası:

| dizi | EKF: öteleme (m) / dönme (°) / dönüşlerde (°) | düz 16 FAST-LIVO2'nin kendi pozu |
|---|---|---|
| 05 | 0,119 / 0,214 / 0,517 | 0,048 / 0,118 / 0,102 |
| 07 | 0,120 / 0,255 / 0,773 | 0,052 / 0,118 / 0,121 |
| 09 | 0,146 / 0,246 / 0,324 | 0,075 / 0,133 / 0,125 |
| 10 | 0,131 / 0,288 / 0,496 | 0,060 / 0,131 / 0,129 |

- Eski taramalar konum güncellemesindeki bilginin %94'ünü taşıyor, şimdiki tarama %6'sını. Sistem bu yüzden LiDAR'ı değil,
  eski taramaları birleştiren EKF hareketini izliyor. Şimdiki taramanın artığı buna bağlı kayıyor: 07'de −11 mm, 09'da −17 mm;
  GT pozuyla +0,8 ve −1,5 mm.
- Aynı 10 tarama, kullanıldığı yere ve poz kaynağına göre:

<!-- tablo:fl_yer -->
| 10 taramanın kullanıldığı yer, poz | 05 | 07 | 09 | 10 (doğrulama) | 08 (doğrulama) |
|---|---|---|---|---|---|
| (düz 16) | 3,26 [2,97–3,55] (2) | 0,50 [0,48–0,51] (3) | 5,26 [4,98–5,30] (3) | 1,62 [1,59–1,65] (2) | 5,70 (1) |
| harita + güncelleme, EKF | – | 1,06 (1) | 9,56 (1) | – | – |
| harita + güncelleme, GT (teşhis) | – | 0,42 (1) | 3,30 (1) | – | – |
| harita + güncelleme, kendi pozu | – | 0,38 (1) | 3,70 (1) | – | – |
| yalnız güncelleme, EKF | – | 1,66 (1) | 1 ıraksadı | – | – |
| yalnız güncelleme, kendi pozu | – | 0,49 (1) | 5,34 (1) | 1,41 (1) | – |
| yalnız harita, EKF | – | 0,50 (1) | 3,09 (1) | – | – |
| **yalnız harita, kendi pozu** | 2,45 (1) | 0,41 [0,39–0,45] (3) | 2,65 [2,46–2,75] (3) | 1,50 [1,44–1,55] (2) | 3,09 (1) |
| yalnız harita, kendi pozu, son 3 tarama | – | 0,41 (1) | 3,55 (1) | – | – |
<!-- /tablo -->

- Aynı veriyle yalnız poz kaynağı değişince (harita + güncelleme satırları) 09'da APE 9,56 m'den GT pozuyla 3,30'a, kendi pozuyla
  3,70'e iniyor: zararın kaynağı EKF pozu. EKF pozlu taramalar yalnız haritaya yazılınca da zarar kalkıyor (0,50 / 3,09), çünkü
  güncellemeyi artık onlar yönetmiyor.
- Güncellemeye girmek, doğru pozla bile 07 ve 09'da kazanç getirmiyor (0,49 / 5,34; düz 16: 0,50 / 5,26), 10'da küçük bir kazanç
  var (1,41; düz 16: 1,62). Kazanç esas olarak haritadan geliyor.
- Eski bulut biçimi bir de zaman hatası taşıyordu: yalnız başlık 4 ms geri alınınca 07'de APE 2,00 m'den
  1,03 m'ye iniyor (çevrimdışı, birer koşu).
- FAST-LIVO2 eski taramaları zaten haritasında tutuyor. 10 tarama yeni ölçüm getirmiyor; işe yaradığı yer, seyrek
  haritadaki boş voxel'leri doldurması: 09'da gerçek noktaların düzlem bulan payı %68'den %85'e çıkıyor.

### 2.3 LVI-SAM + PG
- **Görsel ilk tahmin denetlenmiyor.** LVI-SAM, tarama eşlemesine görsel kısmın (VINS) verdiği hareketle başlıyor. PG noktaları
  VINS'in nokta–derinlik eşlemesini bozuyor: 05'in ilk dakikasında PG ile 222 tahminin 113'ü, 263 tahminin 173'ü yanlış;
  düz 16'da hiçbiri. Eski PG koşuları bu yüzden 05'te 31. saniyede kopuyordu. Kopmayı önleyen, bu tahminin denetlenmesi (sağ sütun):

<!-- tablo:lv_ayri -->
| LVI-SAM | 09, düz 16, bütün dizi | 05, PG, ilk 60 s |
|---|---|---|
| ikisi de kapalı (özgün) | 9,84 [9,81–9,94] (10) | 3 ıraksadı |
| yalnız görsel tahmin denetimi | 9,87 (1) | 0,43 (1) |
| yalnız öteleme düzeltmesi | 1,61 (1) | 1 ıraksadı |
| ikisi de açık | 1,66 [1,66–1,67] (2) | 0,31 [0,31–0,31] (2) |
<!-- /tablo -->

- **PG haritaya giriyor.** Yanlış düzlemlere tutunma FAST-LIVO2'de ölçüldü (2.1); burada yalnız APE'ye etkisi ölçüldü.
- **Düzleme uzaklık sınırı gevşek** (yaklaşık 1 m); PG noktaları için 15 cm'ye indirildi.
- Son iki düzeltmenin ayrı ayrı etkisi, 07'de birer birer kapatılarak (öteki düzeltmeler açık):

<!-- tablo:lv_secenek -->
| LVI-SAM, PG | 07 |
|---|---|
| yeni ayar | 0,25 [0,25–0,26] (2) |
| PG haritaya da yazılır | 0,64 (1) |
| 15 cm sınırı yok | 0,50 (1) |
| PG'den köşe seçilebilir | 0,23 (1) |
| ayrı seyreltme yok | 0,27 (1) |
<!-- /tablo -->

- PG'nin köşe sayılmasını engellemenin ve ayrı seyreltmenin etkisi görülmedi.

### 2.4 LVI-SAM + 10 tarama
- LVI-SAM'da 10 tarama zarar vermiyordu, tersine düz 16'dan iyiydi (05/07/09: 1,72 / 0,50 / 1,95; düz 16: 2,43 / 0,59 / 9,84,
  05'te 10 koşunun 1'i ıraksadı).
- Bu fark birikimden gelmiyor. Birikmiş bulut, taramanın içindeki hareketi düzeltilmiş olarak veriliyordu; LVI-SAM'ın kendi
  öteleme düzeltmesi ise kapalı (bölüm 7). Yalnız o açılınca düz 16, 09'da 9,84'ten 1,61 m'ye iniyor (yukarıdaki tablo).
- Üstüne kendi pozuyla 10 tarama eklemek bir şey kazandırmıyor: 05/07/09/10'da 1,73 / 0,46 / 2,06 / 1,10 m (birer koşu), eklenmeden
  1,75 / 0,41 / 1,66 / 1,04. LVI-SAM bulutu 16 × 1800'lük
  bir görüntüye koyduğu için eski noktalar yalnız boş hücrelere girebiliyor.

### 2.5 RTAB-Map, dizi 09
- Birikim derinlik görüntüsüne giriyor ve EKF'nin poz hatası dönüşlerde derinliği bozuyordu (`docs/kitti_kanal.md` §8).
- Aynı birikim, düz 16 FAST-LIVO2'nin kendi pozlarıyla (5 koşu; eski sütun 10 koşu):

| girdi | eski (EKF pozu) | yeni (kendi pozu) | GT pozu (teşhis) |
|---|---|---|---|
| Fused 16, tek tarama | 9,26 ± 0,07 | 9,03 ± 0,07 (aynı girdi) | – |
| Fused 16 + 10 tarama | 11,65 ± 0,06 | 9,24 ± 0,09 | 9,57 ± 0,08 |
| stereo | 8,95 ± 0,03 | 8,84 ± 0,10 (aynı girdi) | – |

- 10 taramanın getirdiği artış 2,39 m'den 0,21 m'ye indi. Tek taramadan iyi olmadı: 5 koşunun 5'inde de tek tarama önde.
- Yeni koşular ayrı konteynerde, yavaş çekirdeklerde yapıldı; açılışta 0,8–1,7 s'lik kare boşluğu var (eskilerde 0,4–0,6 s).
  Bu yüzden iki sütun değil, aynı koşu içindeki farklar karşılaştırılmalı.

## 3. Derinliğin kaynağı: PG mi, kamera mı
PG'nin yaptığı işin ne kadarı PG'den, ne kadarı stereodan geliyor? Aynı yönlerdeki aynı noktalar üç uzaklıkla verildi: final PG,
aynı süzgeçten LiDAR'sız geçirilmiş stereo, ham stereo (SGBM). Geri kalan her şey aynı.

<!-- tablo:kaynak -->
| FAST-LIVO2, aynı noktalar | 05 | 07 | 09 | 10 |
|---|---|---|---|---|
| PG | 0,83 (1) | 0,23 (1) | 2,78 (1) | 1,10 (1) |
| aynı süzgeç, LiDAR'sız | – | 0,23 (1) | 3,48 (1) | 1,02 (1) |
| ham stereo | 0,83 (1) | 0,23 [0,17–0,28] (2) | 3,05 [2,95–3,15] (2) | 1,04 (1) |
| (düz 16) | 3,26 [2,97–3,55] (2) | 0,50 [0,48–0,51] (3) | 5,26 [4,98–5,30] (3) | 1,62 [1,59–1,65] (2) |

| LVI-SAM, aynı yönler | 05 | 07 | 09 | 10 |
|---|---|---|---|---|
| PG | 0,78 [0,76–0,80] (2) | 0,25 [0,25–0,26] (2) | 0,70 [0,70–0,70] (2) | 0,81 (1) |
| ham stereo | – | 0,26 (1) | 0,69 (1) | 0,82 (1) |
| (düz 16) | 1,75 [1,71–1,78] (2) | 0,41 [0,41–0,41] (2) | 1,66 [1,66–1,67] (2) | 1,04 (1) |
<!-- /tablo -->

- İki algoritmada da ham stereo, PG kadar iyi. FAST-LIVO2'de LiDAR'sız süzülmüş stereo da öyle; 09'daki 2,78–3,48 m farkı
  tek koşulardan geliyor, sıralama çıkarmaya yetmez.
- Yani bu iki sistemde kazancı PG'nin kendisi değil, kameranın derinliği getiriyor. PG'nin ham stereoya üstünlüğü görülmedi.

Denenen öteki derinlik biçimleri:

<!-- tablo:oteki -->
| FAST-LIVO2 | 05 | 07 | 09 | 10 |
|---|---|---|---|---|
| PG, yeni | 0,84 [0,82–0,86] (2) | 0,23 [0,21–0,35] (3) | 3,12 [3,01–3,33] (3) | 1,02 [1,01–1,03] (2) |
| PG, görsel haritaya da verilir | 0,89 [0,85–0,93] (2) | 0,20 [0,18–0,42] (3) | 3,06 [2,94–3,16] (3) | 1,07 [1,04–1,09] (2) |
| PG'nin girdisi 16 + 10 tarama | 1,16 [1,10–1,22] (2) | 0,21 [0,18–0,22] (3) | 3,69 [3,09–3,84] (3) | 1,15 [1,14–1,22] (3) |
| fark PG'si (LiDAR ile stereonun farkı yayılır) | – | 0,57 (1) | 4,26 (1) | – |
| halkalar arası ara değer, stereo onaylı | – | 0,53 (1) | 5,10 (1) | – |
| PG, ayrı seyreltme olmadan | 1,05 (1) | 0,22 [0,19–0,38] (3) | 2,90 [2,82–3,11] (3) | 1,01 [1,00–1,02] (2) |
| bir üsttekinin aynısı, derinlik gizli halkaların gerçeği (denetim) | 2,42 (1) | 0,38 [0,36–0,46] (3) | 3,08 [2,92–3,31] (3) | 1,26 (1) |
| PG yalnız haritada | 5,76 (1) | 1,05 [1,03–1,07] (2) | 6,68 (1) | 2,37 (1) |
| (düz 16) | 3,26 [2,97–3,55] (2) | 0,50 [0,48–0,51] (3) | 5,26 [4,98–5,30] (3) | 1,62 [1,59–1,65] (2) |
| düz 16, 3 kat sık nokta | – | 0,47 (1) | 4,17 (1) | – |
| düz 16, dikey açı düzeltilmiş | 3,44 (1) | 0,53 (1) | 4,29 (1) | 1,74 (1) |
<!-- /tablo -->

LiDAR'a daha çok yaslanan biçimler (fark PG'si, halka ara değeri, 16 + 10 taramayla beslenen PG, gizli halkaların gerçek
derinliği) final PG'den iyi değil. İki bulgu birlikte, kazancın LiDAR'da olmayan bilgiden, kameranın bağımsız derinliğinden
geldiğine işaret ediyor. Kamera derinliğinin gerçek 64 kanaldan neden daha iyi sonuç verdiği açıklanmış değil: KITTI'nin bilinen
dikey açı kayması (0,205°) sınandı; düz 16'da düzeltilince yalnız 09'da iyileşme var (5,26 → 4,29 m, tek koşu), kazancı açıklamıyor.

## 4. Doğrulama dizileri
Ayar 05, 07 ve 09'a bakılarak seçildi; 10 ve 08 seçimde kullanılmadı. Bölüm 1'deki tabloların son iki sütunu bu dizilerdir.
- PG'nin yeni ayarı iki algoritmada da, iki dizide de düz 16'dan iyi. Eski ayarı FAST-LIVO2'de ikisinde de, LVI-SAM'da 10'da düz
  16'dan kötüydü (LVI-SAM'ın eski ayarı 08'de koşulmadı).
- 16 + 10 taramanın yeni kullanımı FAST-LIVO2'de iki dizide de düz 16'dan iyi; 10'da kazanç küçük (1,62 → 1,50 m).
- 08'in bütün hücreleri tek koşu.

## 5. Canlı koşu denetimi (FAST-LIVO2)
Çevrimdışı koşular canlıyı temsil ediyor mu, sistem akışa yetişiyor mu? Aynı bulutlar `rosbag play` 1× ile verildi.

| girdi, dizi | canlı APE | çevrimdışı APE | kayıt bittikten sonra süren işlem |
|---|---|---|---|
| düz 16, 07 | 0,51 | 0,51 | yok |
| PG, 07 | 0,35 | 0,35 | yok |
| PG, 09 | 3,25 | 3,01 | yok |
| 16 + 3 tarama + PG, 07 | 0,30 | 0,30 | 21 s (113 s'lik kayıt) |
| 16 + 3 tarama + PG, 09 | 0,89 | 0,89 | 52 s (164 s'lik kayıt) |
| 16 + 10 tarama, 07 | 0,39 | 0,39 | 71 s |
| 16 + 10 tarama, 09 | 2,28 | 2,46 | 166 s |

- Yedi koşunun beşinde canlı yörünge çevrimdışıyla bit bit aynı. 09'daki PG ve 16 + 10 koşuları ilk karedeki 0,1 mm'lik farktan
  ayrılıyor; APE'leri tekrar koşularının aralığına yakın.
- Kare başına süre:

<!-- tablo:sure -->
| girdi (09) | kare başına ortanca, ms | %95 |
|---|---|---|
| düz 16 | 23 | 28 |
| PG | 52 | 60 |
| 16 + 3 tarama + PG | 112 | 138 |
| 16 + 10 tarama | 165 | 223 |
| 16 + 10 tarama + PG | 208 | 265 |
<!-- /tablo -->

LiDAR 100 ms'de bir tarama veriyor. Süreler yalnız yavaş (E) çekirdeklerde ve başka koşular
sürerken ölçüldü; hızlı çekirdeklerde ölçülmedi.

## 6. Değişiklikler
Hepsi varsayılan kapalı; kapalıyken özgün davranış sürüyor. Yamalar `vc/yamalar/`, temiz kaynağa uygulanışı denetlendi.

| kod | anahtar | ne yapar |
|---|---|---|
| FAST-LIVO2 | `lvio/isaret_mod: 1` | işaretli noktalar (PG) haritaya yazılmaz, yalnız konum güncellemesinde kullanılır |
| | `preprocess/harita_maske` | seçilen kaynaklar (eski taramalar) yalnız haritaya yazılır, güncellemede kullanılmaz |
| | `preprocess/ayri_seyreltme`, `vc/ayri_voksel` | gerçek ve işaretli noktalar ayrı seyreltilir; gerçek noktalar düz 16 koşusundakiyle aynı kalır |
| | `vc/isaret_vio: 1` | işaretli noktalar görsel haritaya aday olmaz |
| | `vc/deterministik` | bölüm 7'deki hataların düzeltmesi; aynı girdi aynı sonucu verir |
| | `fastlivo_cevrimdisi` | bag'i doğrudan okuyan, zamandan bağımsız sürüm |
| LVI-SAM | `lvio/gorsel_denetim: 3.0` | görsel tahmin, son eşleşmiş hızdan 3 m/s'den çok ayrılırsa reddedilir; yerine sabit hız + IMU dönmesi |
| | `lvio/oteleme_deskew: 1` | tarama içindeki öteleme düzeltmesi |
| | `lvio/isaret_vio`, `isaret_mod`, `isaret_ayri`, `isaret_kose: 1` | PG noktaları görsel derinliğe, haritaya ve köşelere girmez, ayrı seyreltilir |
| | `lvio/isaretli_kapi: 0.15` | düzlemden 15 cm'den uzak PG noktası kullanılmaz |

LVI-SAM'daki ilk iki düzeltme PG'den bağımsız; düz 16 ve gerçek 64 kanal koşularında da açık.

## 7. Özgün kodlarda bulunan hatalar
- FAST-LIVO2 `vio.cpp`: `updateReferencePatch`'te iki ortalama değişkeni sıfırlanmadan toplanıyor; `updateState` görüntü
  dışındaki pikselleri okuyabiliyor. İkisi de aynı girdide farklı sonuç üretiyordu. Düzeltme `vc/deterministik` altında.
- LVI-SAM `imageProjection.cpp`: taramanın içindeki öteleme düzeltmesi yorum satırı yapılmış (`findPosition`). Araç
  10 m/s giderken bir taramanın başı ile sonu arasında 1 m kayma kalıyor.
- LVI-SAM `mapOptmization.cpp`: görsel kısmın verdiği ilk tahmin denetlenmeden kabul ediliyor, görsel kısım susunca öteleme
  tahmini hiç yapılmıyor.

## 8. Sınırlar
- **Dizi 00, 04, 06**: araç kayda 7–12 m/s ile hareket hâlinde başlıyor, FAST-LIVO2 ise başlangıç hızını sıfır sayıyor. Düz 16
  bu dizilerde ilk saniyelerde kopuyor (26,9 / 110,7 / 58,2 m). Buradaki düzeltmeler bunu çözmüyor; bu diziler doğrulamada yok.
- **Hız**: süreler bölüm 5'te. 10 taramalı FAST-LIVO2 bizim ayırdığımız yavaş çekirdeklerde canlı akışa yetişmiyor.
- **Kendi pozu**: birikim, aynı dizinin düz 16 koşusunun pozlarıyla yapıldı. Canlı sistemde bu, düz 16'nın yanda koşması ya da
  birikimin algoritmanın içine alınması demek.
- **Koşu sayısı** hücrelerde yazılı; tek koşuluk hücreler eğilim gösterir, kesin sayı değildir. Bütün yeni koşular, ıraksayanlar
  dahil, `docs/duzeltme_kosular.csv` içinde.
- **Iraksayan yeni koşular**: 00, 04 ve 06'daki dört koşu (düz 16 üç, PG bir), 09'da EKF pozlu eski taramaların yalnız güncellemeye girdiği kol ve
  05'te LVI-SAM'ın görsel denetimi kapalı dört 60 saniyelik koşusu. Yeni ayarlardan hiçbiri 05, 07, 08, 09 ve 10'da ıraksamadı.
- **LVI-SAM, gerçek 64, 09**: bu çekirdeklerde akışın gerisinde kalıyor (gecikmenin %95'i 0,56 s, 795 karenin 6'sı işlenmedi). Aynı
  nedenle sayılmayan ilk koşu 1,22 m, tablodaki tekrarı 1,25 m.
- **RTAB-Map** yalnız 09'da yeniden koşuldu.

## 9. Nasıl koşulur
```bash
cd ~/papoulis-gerchberg-version-claude
# derleme: yamalar temiz kaynağa uygulanır (vc/yamalar/FAST-LIVO2_0d2c034.patch, LVI_SAM_fixed_6f83060.patch)
./vc/derle.sh <sürüm>; ./vc/derle_lv.sh <sürüm>                          # lvio_ws/ikili/fl_<sürüm>, lv_<sürüm>

# bulutlar (<dizi>:<parça sayısı>); --poz: FAST-LIVO2 düz 16 koşusunun fastlivo2_poz.txt'si
./vc/uret_hepsi.sh 3 bilesen.py 07:3                                      # s*.bag   gerçek 16 + PG kaynakları (FAST-LIVO2)
./vc/uret_hepsi.sh 3 bilesen.py 07:3 -- --lvisam --ek isr                 # isr*.bag aynı PG, LVI-SAM biçimi (--ham_stereo --ek ist: ham stereo)
./vc/uret_hepsi.sh 3 bilesen.py 07:3 -- --kontrol --ek k                  # k*.bag   PG / ham stereo / LiDAR'sız, aynı noktalar
./vc/uret_hepsi.sh 2 birikim.py 07:2 -- --poz <poz> --ek boz              # boz*.bag 10 tarama, kendi pozuyla
./vc/uret_hepsi.sh 2 birikim.py 07:2 -- --poz <LVI-SAM tum.txt> --poz_cerceve velo --ek loz   # aynısı LVI-SAM için
# lvio_claude konteynerinde: vc/birlestir.py bp.bag 3 -- boz*.bag -- s*.bag (3:2 sabit desen), vc/lvisam_sabit.py isf.bag s*.bag

# koşular
python3 vc/liste.py 3 07 0 k16,p1,pf,boz_m2,bp,b3p > isler.txt            # kol tanımları -> iş satırları
python3 vc/seri.py 8 isler.txt 18                                         # çevrimdışı FAST-LIVO2, bellek bütçesi 18 GB
./vc/seri_canli.sh kos_flc.sh <liste>; ./vc/seri_lv2.sh <liste>           # canlı koşular, aynı anda tek koşu
python3 vc/lv_denetim.py                                                  # canlı LVI-SAM'ın zamanlama denetimi
python3 vc/belge_tablo.py --yaz docs/duzeltme_10tarama_pg.md; python3 vc/kosular_csv.py       # tablolar ve koşu listesi
```
Kollar `vc/liste.py` içinde açıklamalı. Koşu çıktıları `sonuc/`, bulutlar `veri/` altında; ikisi de depoya girmez. Yalnız denetimde
kullanılan bulutlar (k, ist, isf, loz, bpf, dikey açı düzeltmesi) ve dizi 00, yer açmak için silindi; yukarıdaki komutlarla üretilir.
