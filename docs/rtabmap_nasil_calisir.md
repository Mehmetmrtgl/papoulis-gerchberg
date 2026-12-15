# RTAB-Map görsel odometrisi bizim ayarımızda nasıl çalışıyor

Yazıldı 2026-12-15. Her bilgi kurulu sürümün kaynağından ve bizim ayar dosyalarımızdan doğrulandı, bellekten yazılmadı.

- Kurulu sürümler: RTAB-Map çekirdeği 0.23.14 (`ros-humble-rtabmap 0.23.14-2jammy`), ROS sarmalayıcıları 0.23.13
  (`ros-humble-rtabmap-odom 0.23.13-1jammy`).
- Kaynak:
  - çekirdek `introlab/rtabmap` etiketi `0.23.14-humble`;
  - ROS düğümü `introlab/rtabmap_ros` etiketi `0.23.13-humble` (`4084dca`).
  - Satır numaraları bu etiketlere göre.
- Varsayılanlar kurulu başlık dosyasından: `/opt/ros/humble/include/rtabmap-0.23/rtabmap/core/Parameters.h`.
- Derleme seçenekleri (`rtabmap-console --version`):
  - g2o: var, GTSAM: var, ORB_SLAM: yok, OpenGV: yok;
  - LOAM, FLOAM, LIO-SAM: yok.
- Bizim ayarlar:
  - `ros_ws/src/sensor_system/config/citrusfarm_odom.yaml`;
  - düğüm satırları `citrusfarm.yaml` (pencereler `odometri` ve `gorsel_deney`).
  - Düğüm günlüğü yalnız varsayılandan farklı parametreleri yazıyor. Günlükte görünenler: `Odom/Strategy=1`,
    `Vis/FeatureType=2`, `Vis/MaxFeatures=2000`, `Vis/CorNNDR=0.7`, `Vis/MinInliers=10`. `ODOM_SIFIRLA=1` ise ayrıca
    `Odom/ResetCountdown=1`.

## 1. Ayarlar: bizim değerimiz ve kurulu varsayılan

| Parametre | Bizde | Anlamı |
|---|---|---|
| `Odom/Strategy` | 1 (yaml) | Kareden kareye (F2F): yeni kare yalnız son **anahtar kareyle** eşleştirilir. Yerel harita yok. |
| `Vis/EstimationType` | 1 (varsayılan) | 3B → 2B (PnP): anahtar karenin 3B noktaları, yeni karenin 2B noktaları. |
| `Vis/CorType` | 0 (varsayılan) | Öznitelik eşleştirme (optik akış değil). |
| `Vis/FeatureType` | 2 (yaml) | ORB. Kurulu varsayılan 8 (GFTT/ORB); yaml açıkça 2 veriyor. |
| `Vis/MaxFeatures` | 2000 (yaml) | Karede en çok 2000 nokta. ORB: ölçek 2, 3 seviye, kenar 19, Harris puanı, yama 31 (varsayılanlar). |
| `Vis/CorNNDR` | 0.7 (yaml) | En iyi eş / ikinci en iyi eş uzaklık oranı < 0.7 olmalı (varsayılan 0.8). |
| `Vis/CorGuessWinSize` | 40 (varsayılan) | Ön tahmin varsa eş, izdüşen noktanın 40 piksel çevresinde aranır. |
| `Vis/MinInliers` | 10 (yaml) | 10'dan az inlier: kare "kayıp". |
| `Vis/PnPReprojError` | 2 (varsayılan) | Yeniden izdüşüm hatası 2 pikselden küçükse inlier. |
| `Vis/Iterations` | 300 (varsayılan) | RANSAC yinelemesi. |
| `Vis/BundleAdjustment` | 1 (varsayılan, g2o derlenmiş) | PnP'den sonra iki karelik paket ayarlaması (BA). g2o olduğu için `Vis/PnPRefineIterations` varsayılanı 0. |
| `Vis/DepthAsMask` | true (varsayılan) | Öznitelik yalnız derinliği geçerli piksellerde aranır. **İki karede de.** |
| `Vis/MinDepth`, `Vis/MaxDepth` | 0, 0 (varsayılan) | Derinlik sınırı yok. |
| `Odom/KeyFrameThr`, `Odom/VisKeyFrameThr` | 0.3, 150 (varsayılan) | inlier ≤ 0.3 × anahtar karenin nokta sayısı ya da inlier ≤ 150 ise yeni kare anahtar kare olur. |
| `Odom/GuessMotion` | true (varsayılan) | Ön tahmin: son hızla sabit hız. |
| `Odom/FilteringStrategy` | 0 (varsayılan) | Çıkışta süzgeç yok (1 Kalman, 2 parçacık; ikisi de kapalı). |
| `Odom/ResetCountdown` | 0; `ODOM_SIFIRLA=1` ile 1 | İz kaybında yeniden başlama. |
| `Optimizer/Baseline` | 0.075 m (varsayılan) | BA'da RGB-D derinliği sahte bir stereo tabanıyla "eşdeğer fark" (disparity) olarak girer. |
| `Optimizer/PixelVariance`, `Optimizer/DisparityVariance` | 1, 1 (varsayılan) | BA'da u, v ve fark için 1 piksel² varyans. |
| `Optimizer/RobustKernelDelta` | 8 (varsayılan) | BA'da Huber; ayrık gözlemler atılır. |
| `frame_id`, `publish_tf`, `guess_frame_id` | base_link, false, boş | TF yayınlanmaz; dış ön tahmin (tekerlek vb.) **yok**. |
| `approx_sync`, `approx_sync_max_interval` | true, 0.05 s | Renk, derinlik ve camera_info en çok 0.05 s farkla eşleşir. |
| `wait_imu_to_init` | true | IMU'ya abone olunur; ilk IMU gelene kadar kare işlenmez. |

## 2. Girdiler nerede kullanılıyor

Her görsel kol aynı üç konuyu alır, yalnız derinlik konusu farklıdır:
- renk: `/zed2i/zed_node/left/image_rect_color`;
- iç parametreler: `/zed2i/zed_node/left/camera_info`;
- IMU: `/zed2i/zed_node/imu/data`;
- derinlik:
  - zed kolu: `/zed2i/zed_node/depth/depth_registered`;
  - pg kolları: `/islam/.../pg_depth`;
  - seyrek kolları: `/islam/.../vlp_depth`.

### 2a. Sol renkli görüntü

Gri tona çevrilir. Hareketin kendisi buradan çıkar:

1. ORB noktaları ve tanımlayıcıları çıkarılır. Yeni kare (`RegistrationVis.cpp` ~854) ve anahtar kare (~493) için aynı
   işlem.
2. Eşleştirme (`RegistrationVis.cpp` 1073–1220):
   - anahtar karenin 3B noktaları ön tahminle yeni görüntüye izdüşürülür;
   - her izdüşen noktanın eşi 40 piksellik pencerede, Hamming uzaklığıyla aranır;
   - NNDR < 0.7 olan eş kabul edilir.
3. PnP'nin gözlemi: yeni karedeki 2B konumlar.
4. BA'nın gözlemi: iki karedeki 2B konumlar.

### 2b. Derinlik görüntüsü: hangi kare, ne için

| Kullanım | Hangi karenin derinliği | Kaynak |
|---|---|---|
| Öznitelik maskesi (`Vis/DepthAsMask`) | **iki kare de** (yeni kare de anahtar kare de) | `RegistrationVis.cpp` 493, 854; maske = 0 < d ≤ MaxDepth ve sonlu (`Features2d.cpp` 837–870) |
| Noktaların 3B konumu: P = d · K⁻¹ [u, v, 1]ᵀ | anahtar karenin (o kare "yeni kare" iken kendi derinliğiyle hesaplanıp saklanır) | `util3d_features.cpp` 54–100: d = yuvarlanmış pikseldeki değer; değer yoksa komşudan tahmin yok, nokta NaN |
| Eşleştirmede izdüşüm (40 px pencerenin merkezi) | anahtar kare | `RegistrationVis.cpp` 1088–1120 |
| PnP: min_{R,t} Σ ‖u_i − π(K (R P_i + t))‖² | anahtar kare (P_i); yeni karenin derinliği **girmez** | `RegistrationVis.cpp` 1751–1870 |
| PnP kovaryansı (yalnız çıkıştaki belirsizlik) | yeni kare (3B noktaları varsa) | `util3d_motion_estimation.cpp` 175–250 |
| BA'da derinlik ölçümü (sahte stereo farkı f_x · 0.075 / d) | **iki kare de**: anahtar karede noktanın derinliği, yeni karede o pikselin derinliği (varsa) | `RegistrationVis.cpp` 2069, 2095; `OptimizerG2O.cpp` 1582, 1920 |
| Sonraki karelerin başvurusu | yeni kare anahtar kare olursa, onun derinliği | `OdometryF2F.cpp` 238–262 |

Kısaca: hareketi esas olarak **anahtar karenin derinliği** ile **yeni karenin 2B noktaları** belirler. Yeni karenin
derinliği üç yerde girer:
- maske, yani noktaların nerede aranacağı;
- BA'daki derinlik ölçümü;
- kare anahtar kare olunca sonraki karelerin başvurusu.

BA'da derinliğin ağırlığı:
- sahte taban 0.075 m ve f_x = 525 px ile f_x · b = 39 px·m;
- 1 piksel fark varyansı derinlikte σ_z ≈ z² / 39 demek: 1 m'de 2.5 cm, 2 m'de 10 cm, 5 m'de 63 cm, 10 m'de 2.5 m.
- Yani yakın noktaların derinliği BA'da güçlü, uzak noktalarınki zayıf bir kısıt.

### 2c. IMU

- ROS düğümü IMU'ya yalnız `wait_imu_to_init=true` ise abone olur (`OdometryROS.cpp` 437–447). Bizde true.
- Her IMU mesajı "yalnız IMU" verisi olarak odometriye verilir (`OdometryROS.cpp` 670–680). Bunun için TF'den
  `base_link → zed2i_imu_link` dönüşümü okunur. `ZED_IMU_GOVDE` bu dönüşümü değiştirir.
- Kullanılan yalnız mesajın **yönelim** (quaternion) alanıdır (`Odometry.cpp` 315–347). Açısal hız ve ivme F2F'de
  kullanılmaz.
  - Bu yönelim ZED'in kendi içinde, jiroskop ve ivmeölçerden hesapladığı hazır yönelimdir. Kayıtta dolu: günlükte
    "Updated initial pose ... with IMU orientation" satırı var.
  - Yönelim alanı boş olsaydı IMU tümüyle yok sayılırdı.
- İki kullanımı var:
  1. **Başlangıç duruşu:** ilk kare işlenmeden önce odometrinin ilk pozuna IMU'nun yuvarlanma, yunuslama ve sapması
     konur (`Odometry.cpp` 325–336).
  2. **Dönme ön tahmini:** iki kare arasındaki IMU yönelim farkı, sabit hız tahmininin dönme kısmının yerine geçer.
     Öteleme kısmı son hızdan kalır (`Odometry.cpp` 612–654).
     - Ön tahmin yalnız eşleştirme penceresini ve PnP'nin başlangıç değerini belirler.
     - Ön tahminle çözüm bulunamazsa ön tahminsiz bir kez daha denenir (`OdometryF2F.cpp` 153).
- F2F'de IMU kestirime ölçüm olarak **girmez**. Yerçekimi kısıtı da yoktur (yalnız F2M + BA'da var; bizde kapalı).

### 2d. Poz birleştirme ve anahtar kare

- T_rel, anahtar kareden yeni kareye dönüşümdür (PnP + BA).
- Çıkış: T_odom(k) = T_odom(anahtar) · T_rel (`Odometry.cpp` 1045; `OdometryF2F.cpp` 233).
- Anahtar kare kuralı: inlier ≤ 0.3 × anahtar karenin nokta sayısı ya da inlier ≤ 150 ise yeni kare anahtar kare olur
  (`OdometryF2F.cpp` 238–241).
  - Az inlier üreten kol daha sık anahtar kare değiştirir. Her değişimde zincire yeni bir hata halkası eklenir.
  - 04'te (g04_7) ortanca inlier 134–152. Bu, 150 eşiğinin hemen çevresi, yani anahtar kare sık değişiyor.

## 3. Durum düzeyinde füzyon var mı

Yok. RTAB-Map'e yalnız ham görüntü, ham derinlik ve IMU yönelimi giriyor:

- **ZED SDK konum izleme:** kayıtta yok.
  - Kullandığımız kayıttaki 8 konu: LiDAR, tekerlek odometrisi, ZED IMU, ZED derinliği ve camera_info, sol görüntü ve
    camera_info, GPS. `/tf` yok.
  - Ham `zed_*.bag` parçalarında da ZED'in yalnız bu 5 konusu var; poz ya da odometri konusu yok.
- **Tekerlek odometrisi:** `guess_frame_id` boş, yani RTAB-Map tekerlek odometrisini görmüyor.
  - Tekerlek odometrisi yalnız LU'da (LiDAR biriktirme) taramaları taşımak için kullanılıyor.
  - Yani yalnız PG ve seyrek kolların **derinlik görüntüsüne** dolaylı giriyor.
- **EKF:** RTAB-Map'e bağlı değil.
  - `pg_ekf` kolundaki EKF yalnız LU'da taramaları taşıyor, odometriye girmiyor.
  - O EKF'nin girdisi zed kolunun görsel odometrisi. Yani `pg_ekf`'nin derinliği zed kolunun çıktısına bağlı.
- **RTAB-Map'in kendi süzgeci:** `Odom/FilteringStrategy=0`, kapalı.
- **Dolaylı olanlar:**
  - ZED derinliği, ZED SDK'nın kayıt sırasında stereo görüntüden hesapladığı ham ölçüm.
  - IMU yönelimi, ZED'in kendi IMU füzyonunun çıktısı. Yalnız başlangıç duruşu ve dönme ön tahmini için kullanılıyor.

## 4. Akış (bir kare)

```
ZED sol renkli görüntü ─► gri ─► ORB (≤2000, maske = bu karenin geçerli derinliği) ─► 2B noktalar + tanımlayıcılar
                                                                                          │
derinlik görüntüsü (kola göre: ZED / PG / seyrek LiDAR) ─► (a) maske  (b) nokta derinliği d │
                                                                                          ▼
ZED IMU yönelimi ─► iki kare arası dönme ┐                                       ┌─ yeni kare
son hız (sabit hız) ─► öteleme ──────────┴─► ön tahmin T̂                          │
                                              │                                   │
anahtar kare: 3B noktalar P = d·K⁻¹[u,v,1]ᵀ ──┴─► T̂ ile izdüşür ─► 40 px pencerede eşle (Hamming, NNDR<0.7)
                                                                   │
                                                                   ▼
                              PnP RANSAC (2 px, ≥10 inlier; yoksa "kayıp" → ODOM_SIFIRLA ile yeniden başla)
                                                                   │
                                                                   ▼
                g2o iki kare BA (2B gözlemler + iki karenin derinliği, sahte taban 0.075 m) ─► T_rel
                                                                   │
                                                                   ▼
                               T_odom(k) = T_odom(anahtar) · T_rel ─► /rtabmap/<kol>/odom
                                                                   │
                         inlier ≤ 0.3·nokta ya da ≤ 150 ─► yeni kare anahtar kare olur (kendi derinliğiyle)
```

## 5. Karşılaştırma adil mi

### Bütün görsel kollarda aynı olanlar

- Aynı ikili program ve aynı ayar dosyası (`citrusfarm_odom.yaml` + aynı `ODOM_EK_GORSEL`).
- Aynı görüntü, camera_info ve IMU konuları; aynı IMU dönüşümü (`ZED_IMU_GOVDE`).
- Aynı ORB ayarları, aynı eşleştirme, PnP, BA ve anahtar kare eşikleri.
- Aynı koşuda, aynı kayıt oynatımında, aynı makinede.
- Kare düşmesi her seride denetlendi (Aşama 2, 04 serileri: düşme yok).

### Kollar arasında değişen ve sonucu kaydırabilecekler

1. **Maske (`Vis/DepthAsMask`): en büyük etken.** Öznitelikler yalnız derinliği geçerli piksellerde aranıyor.
   - zed ve pg kollarında geçerli bölge neredeyse aynı. PG yayını, ZED'in geçerli olduğu yerler ile LiDAR piksellerinin
     birleşimi.
   - Seyrek kollarda bölge yalnız LiDAR pikselleri. Kare başına nokta: LU = 1 ~111, LU = 10 ~792 (01, Aşama 1
     kareleri).
   - zed ve PG kollarında kare başına ortanca 1539–1551 nokta, 209–216 eşleşme, 134–152 inlier (04, g04_7,
     odom_info_lite; kayıp kareler hariç). Yani maske farkı zed ile PG arasında nokta sayısını değiştirmiyor.
   - Yani seyrek kolların erken çöküşü yalnız "LiDAR derinliği yetersiz" demek değil. Öznitelik sayısı da maskeyle
     kısılıyor.
   - Denetimi: aynı seyrek derinlikle `Vis/DepthAsMask=false` (planı `results/adalet/plan.md`, ilke olarak onaylı,
     bekletiliyor). O durumda bile derinliği olan nokta az kalır (LU = 1: ~18 / kare). Bu, kolun başka nedenle
     zayıfladığını gösterir.
2. **Maskenin büyüklüğü öznitelik seçimini değiştiriyor.**
   - ORB maskenin içindeki en güçlü 2000 köşeyi alır. Maske büyüdükçe bazı noktalar başka noktalarla yer değiştirir.
   - Aynı derinlik değerleri farklı maskeyle farklı noktalara dağılır.
   - Temiz bir denetim: bütün kollara aynı ortak maske (yalnız derinlik değerleri farklı). Bugün kodda yok.
3. **Derinlik iki yoldan giriyor:** PnP'de anahtar karenin 3B noktaları, BA'da iki karenin derinliği.
   - Derinliğin yanlılığı (ZED 04'te LiDAR'a göre +%5.4) ötelemenin ölçeğine gider: yol oranı.
   - Dönme daha çok 2B geometriden ve IMU ön tahmininden gelir. Bu, PG kollarında yön RPE'sinin ZED'e yakın olmasıyla
     uyumlu.
4. **Anahtar kare sıklığı:** daha az inlier → daha sık anahtar kare → daha çok zincir halkası.
   - Inlier sayısı derinliğe ve maskeye bağlı olduğu için bu, kollar arasında dolaylı bir fark yaratır.
   - 04, sarsıntılı kareler: zed 149, pg_teker 124 inlier.
5. **Zamanlama:**
   - PG derinliği ZED'den sonra yayınlanır. Eşleşme 0.05 s içinde, damga ZED karesininki.
   - Aynı girdiyle iki koşu ilk farklılaşan karede ayrılabiliyor: zed kolu 21.8 s, pg kolu 10.8 s
     (`docs/hipotez_durumu.md`).
   - Bu, koşudan koşuya gürültü demek. Bu yüzden her karşılaştırma aynı koşudaki eşli farklarla ve en az 5–6 koşuyla
     yapılıyor.
6. **Kovaryans:** yeni karenin derinliği yalnız çıkış kovaryansına girer. Odometriyi kullanan yok, tek istisna `pg_ekf`
   zincirinin EKF'si. Onun kovaryansları da `ekf_kovaryans.py`'den, RTAB-Map'ten değil.
7. **IMU herkese aynı, ama etkisi aynı değil.** Ön tahmin kötü olunca, derinliği seyrek olan kolda 40 px pencerede eş
   bulmak daha zor. Ön tahminsiz ikinci deneme de az noktayla daha sık başarısız olur.

### Sonuç

- zed ve PG kolları arasında karşılaştırma büyük ölçüde adil.
  - Fark derinlik değerlerinden ve küçük bir maske farkından geliyor.
  - Kalan yanlılık kaynağı anahtar kare sıklığı ile koşudan koşuya zamanlama gürültüsü. İkincisi eşli koşularla
    karşılanıyor.
- Seyrek LiDAR kolları için karşılaştırma maske yüzünden bu kollar aleyhine eğik.
  - Sonuç "bu ayarlarla RTAB-Map seyrek derinlikle izde kalamıyor" diye yazılmalı.
  - "LiDAR derinliği işe yaramaz" diye yazılmamalı.
  - Maskesiz denetim koşusu yapılmadan ikisi ayrılamaz.
