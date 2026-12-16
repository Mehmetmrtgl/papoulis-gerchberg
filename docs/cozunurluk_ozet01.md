# Çözünürlük deneyi özeti (01_13B)

Görsel koşular: cz01_A_1, cz01_A_3, cz01_A_4, cz01_A_5, cz01_A_6, cz01_B_3, cz01_B_4, cz01_B_5, cz01_B_6. LiDAR koşuları: —.

Ortalama [en az–en çok] koşular üstünden. APE: yatay, m; kayıp süresi koşunun %5'ini aşan kolda verilmez. RPE: 10 m'lik sıfırlamasız bölümlerde, kolun kendi geçerli bölümleri (kollar arası doğrudan karşılaştırma için aşağıdaki eşli tablo).

Kare oranı: kolun poz sayısı / aynı koşudaki zed'in poz sayısı. 95%'in altındaki PG kolu o koşuda geçersiz (APE ve RPE'ye girmez; 'geçersiz' sütunu). Seyrek kollar gerçek zamandan yavaş, işaretlenmez.

| Kol | Açıklama | Koşu | Yatay APE (m) | Yol oranı | İz kaybı (bölüm) | Kayıp süresi (s) | RPE öteleme (%) | RPE yön (°/10 m) | RPE bölüm | Kare oranı | Geçersiz |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `zed` | ZED derinliği (başvuru) | 9 | 4.96 [4.73–5.59] | 1.013 [1.012–1.013] | 0 [0–0] | 0.0 [0.0–0.0] | 2.42 [2.38–2.48] | 1.89 [1.85–1.94] | 724 | — | — |
| `seyrek1` | seyrek R16, maskeli | 5 | — | 0.005 [0.005–0.006] | 4322 [4300–4339] | 1274.2 [1273.6–1274.6] | — | — | 0 | 0.687 [0.679–0.700] | — |
| `seyrek1_maskesiz` | seyrek R16, maskesiz | 5 | — | 0.140 [0.133–0.144] | 3517 [3511–3532] | 1070.7 [1068.5–1072.4] | — | — | 0 | 0.720 [0.714–0.736] | — |
| `pg_son` | PG, R16, 1 tarama | 5 | 5.20 [4.42–5.59] | 1.018 [1.018–1.019] | 0 [0–0] | 0.0 [0.0–0.0] | 2.65 [2.58–2.71] | 1.83 [1.81–1.84] | 725 | 0.998 [0.992–1.021] | — |
| `pg_teker` | PG, R16, 10 tarama, tekerlek | 5 | 3.51 [2.81–4.02] | 1.025 [1.025–1.026] | 0 [0–0] | 0.0 [0.0–0.0] | 3.22 [3.20–3.28] | 1.82 [1.79–1.85] | 725 | 0.998 [0.991–1.020] | — |
| `seyrek1_r8_maskesiz` | seyrek R8, maskesiz | 4 | — | 0.015 [0.014–0.016] | 4129 [4075–4181] | 1261.2 [1249.2–1267.6] | — | — | 0 | 0.662 [0.660–0.665] | — |
| `pg_son_r8` | PG, R8, 1 tarama | 4 | 5.88 [5.61–6.13] | 1.017 [1.016–1.017] | 0 [0–0] | 0.0 [0.0–0.0] | 2.57 [2.52–2.63] | 1.82 [1.81–1.83] | 724 | 0.985 [0.960–0.994] | — |
| `pg_teker_r8` | PG, R8, 10 tarama, tekerlek | 4 | 4.95 [4.59–5.36] | 1.022 [1.021–1.022] | 0 [0–0] | 0.0 [0.0–0.0] | 2.91 [2.89–2.93] | 1.83 [1.80–1.87] | 725 | 0.989 [0.986–0.992] | — |
| `seyrek1_r4_maskesiz` | seyrek R4, maskesiz | 4 | — | 0.001 [0.000–0.001] | 2158 [2146–2179] | 659.3 [659.0–659.5] | — | — | 0 | 0.654 [0.645–0.661] | — |
| `pg_son_r4` | PG, R4, 1 tarama | 4 | 4.64 [4.00–5.45] | 1.016 [1.014–1.016] | 0 [0–0] | 0.0 [0.0–0.0] | 2.54 [2.49–2.60] | 1.84 [1.81–1.87] | 725 | 0.992 [0.991–0.993] | — |
| `pg_teker_r4` | PG, R4, 10 tarama, tekerlek | 4 | 4.58 [4.32–4.89] | 1.019 [1.018–1.019] | 0 [0–0] | 0.0 [0.0–0.0] | 2.70 [2.67–2.73] | 1.84 [1.82–1.85] | 725 | 0.984 [0.970–0.993] | — |
| `seyrek_ideal_maskesiz` | seyrek I16, maskesiz | 5 | — | 0.908 [0.904–0.912] | 371 [368–376] | 115.1 [114.2–117.5] | 2.72 [2.55–3.06] | 1.91 [1.84–1.99] | 303 | 0.968 [0.963–0.983] | — |
| `pg_ideal` | PG, I16 (5 tarama, referans poz) | 5 | 4.79 [4.45–5.15] | 1.021 [1.020–1.021] | 0 [0–0] | 0.0 [0.0–0.0] | 2.83 [2.79–2.85] | 1.83 [1.80–1.84] | 725 | 0.998 [0.991–1.020] | — |
| `pg_ideal_r8` | PG, I8 (5 tarama, referans poz) | 4 | 4.94 [4.85–5.10] | 1.019 [1.018–1.020] | 0 [0–0] | 0.0 [0.0–0.0] | 2.70 [2.65–2.74] | 1.81 [1.78–1.86] | 725 | 0.987 [0.970–0.994] | — |
| `pg_ideal_r4` | PG, I4 (5 tarama, referans poz) | 4 | 5.86 [5.72–6.01] | 1.017 [1.016–1.017] | 0 [0–0] | 0.0 [0.0–0.0] | 2.58 [2.54–2.61] | 1.86 [1.84–1.89] | 725 | 0.993 [0.991–0.994] | — |
| `pg_ideal_teker` | PG, 5 tarama, tekerlek pozu (aynı düğüm) | 5 | 6.09 [6.01–6.29] | 1.022 [1.021–1.022] | 0 [0–0] | 0.0 [0.0–0.0] | 2.96 [2.95–2.97] | 1.85 [1.82–1.88] | 725 | 0.997 [0.991–1.019] | — |

## Eşli karşılaştırmalar (A − B, koşu başına; negatif = A daha iyi)

Oturumlar arası çiftlerde (A ile B ayrı oturumda) fark, her kolun aynı koşudaki zed'e göre farkı üzerinden: (A − zed) − (B − zed), aynı sıra numaralı koşular eşlenir; RPE'de her kol zed'le ortak bölümlerinde.

| Soru | A | B | APE farkı (m) | APE kararı | RPE öteleme farkı (puan) | karar | RPE yön farkı (°/10 m) | karar | ortak bölüm | kayıp süresi farkı (s) |
|---|---|---|---|---|---|---|---|---|---|---|
| K1: PG R8 (1 tarama) ↔ seyrek R16 (oturumlar arası) | `pg_son_r8` | `seyrek1_maskesiz` | — | APE yok (kayıp > %5) | — | ortak bölüm yok | — | ortak bölüm yok | — | -1068, -1070, -1072, -1071 (ort. -1070) |
| K1: PG R8 (1 tarama) ↔ seyrek R16 maskeli (oturumlar arası) | `pg_son_r8` | `seyrek1` | — | APE yok (kayıp > %5) | — | ortak bölüm yok | — | ortak bölüm yok | — | -1275, -1274, -1274, -1274 (ort. -1274) |
| K1: PG R8 (10 tarama) ↔ seyrek R16 (oturumlar arası) | `pg_teker_r8` | `seyrek1_maskesiz` | — | APE yok (kayıp > %5) | — | ortak bölüm yok | — | ortak bölüm yok | — | -1068, -1070, -1072, -1071 (ort. -1070) |
| K1: PG R8 ↔ PG R16 (1 tarama) (oturumlar arası) | `pg_son_r8` | `pg_son` | +0.73, +0.35, +2.18, +0.66 (ort. +0.98) | az koşu (n=4) | +0.04, -0.10, -0.04, -0.22 (ort. -0.08) | az koşu (n=4) | +0.04, -0.02, -0.07, -0.09 (ort. -0.03) | az koşu (n=4) | 719, 725, 725, 725 | +0, +0, +0, +0 (ort. +0) |
| K1: PG R8 ↔ PG R16 (10 tarama) (oturumlar arası) | `pg_teker_r8` | `pg_teker` | +1.19, +2.31, +1.72, +1.34 (ort. +1.64) | az koşu (n=4) | -0.33, -0.22, -0.35, -0.35 (ort. -0.31) | az koşu (n=4) | +0.05, +0.01, -0.07, -0.04 (ort. -0.01) | az koşu (n=4) | 725, 725, 725, 725 | +0, +0, +0, +0 (ort. +0) |
| K2: PG R16 (1 tarama) ↔ seyrek I16 | `pg_son` | `seyrek_ideal_maskesiz` | — | APE yok (kayıp > %5) | -0.06, -0.30, -0.01, -0.54, -0.09 (ort. -0.20) | belirsiz | -0.21, -0.38, -0.32, -0.29, -0.27 (ort. -0.29) | A daha iyi | 306, 303, 302, 303, 303 | -117, -115, -114, -114, -115 (ort. -115) |
| K2: PG R16 (10 tarama) ↔ seyrek I16 | `pg_teker` | `seyrek_ideal_maskesiz` | — | APE yok (kayıp > %5) | +0.49, +0.27, +0.43, -0.02, +0.43 (ort. +0.32) | belirsiz | -0.25, -0.41, -0.36, -0.34, -0.30 (ort. -0.33) | A daha iyi | 306, 303, 302, 303, 303 | -117, -115, -114, -114, -115 (ort. -115) |
| K2: PG R16 (1 tarama) ↔ PG I16 | `pg_son` | `pg_ideal` | +0.44, +0.24, +1.10, -0.34, +0.60 (ort. +0.41) | gürültü içinde | -0.16, -0.26, -0.15, -0.20, -0.14 (ort. -0.18) | belirsiz | +0.02, -0.00, -0.00, +0.02, -0.01 (ort. +0.00) | gürültü içinde | 725, 725, 725, 725, 725 | +0, +0, +0, +0, +0 (ort. +0) |
| K2/poz: PG 10 tarama tekerlek ↔ PG I16 | `pg_teker` | `pg_ideal` | -1.64, -0.74, -1.64, -1.03, -1.37 (ort. -1.29) | A daha iyi | +0.41, +0.38, +0.35, +0.48, +0.36 (ort. +0.40) | B daha iyi | -0.01, -0.03, +0.01, +0.03, -0.05 (ort. -0.01) | gürültü içinde | 725, 725, 725, 725, 725 | +0, +0, +0, +0, +0 (ort. +0) |
| poz: aynı düğüm 5 tarama, tekerlek ↔ referans | `pg_ideal_teker` | `pg_ideal` | +0.90, +1.52, +1.64, +1.26, +1.18 (ort. +1.30) | B daha iyi | +0.18, +0.13, +0.10, +0.15, +0.10 (ort. +0.13) | belirsiz | +0.05, +0.05, -0.02, +0.05, -0.00 (ort. +0.03) | gürültü içinde | 725, 725, 725, 725, 725 | +0, +0, +0, +0, +0 (ort. +0) |
| poz: R8, 10 tarama tekerlek ↔ I8 | `pg_teker_r8` | `pg_ideal_r8` | +0.25, +0.26, -0.31, -0.18 (ort. +0.01) | az koşu (n=4) | +0.16, +0.29, +0.19, +0.22 (ort. +0.21) | az koşu (n=4) | -0.06, +0.07, +0.01, +0.04 (ort. +0.02) | az koşu (n=4) | 725, 725, 725, 725 | +0, +0, +0, +0 (ort. +0) |
| poz: R4, 10 tarama tekerlek ↔ I4 | `pg_teker_r4` | `pg_ideal_r4` | -1.69, -1.12, -1.47, -0.83 (ort. -1.28) | az koşu (n=4) | +0.15, +0.10, +0.15, +0.12 (ort. +0.13) | az koşu (n=4) | +0.01, -0.04, -0.01, -0.05 (ort. -0.02) | az koşu (n=4) | 725, 725, 725, 725 | +0, +0, +0, +0 (ort. +0) |
| K3: PG R4 ↔ R16 (1 tarama) (oturumlar arası) | `pg_son_r4` | `pg_son` | -0.88, -1.25, +1.90, -0.82 (ort. -0.26) | az koşu (n=4) | -0.06, -0.16, -0.00, -0.19 (ort. -0.10) | az koşu (n=4) | +0.09, -0.02, -0.04, -0.08 (ort. -0.01) | az koşu (n=4) | 725, 725, 725, 725 | +0, +0, +0, +0 (ort. +0) |
| K3: PG R4 ↔ R16 (10 tarama) (oturumlar arası) | `pg_teker_r4` | `pg_teker` | +0.42, +1.67, +1.52, +1.48 (ort. +1.27) | az koşu (n=4) | -0.49, -0.48, -0.59, -0.51 (ort. -0.52) | az koşu (n=4) | +0.10, -0.03, -0.06, -0.01 (ort. -0.00) | az koşu (n=4) | 725, 725, 725, 725 | +0, +0, +0, +0 (ort. +0) |
| K4: PG ↔ seyrek, R16 | `pg_son` | `seyrek1_maskesiz` | — | APE yok (kayıp > %5) | — | ortak bölüm yok | — | ortak bölüm yok | — | -1072, -1068, -1070, -1072, -1071 (ort. -1071) |
| K4: PG ↔ seyrek, R8 | `pg_son_r8` | `seyrek1_r8_maskesiz` | — | APE yok (kayıp > %5) | — | ortak bölüm yok | — | ortak bölüm yok | — | -1261, -1267, -1268, -1249 (ort. -1261) |
| K4: PG ↔ seyrek, R4 | `pg_son_r4` | `seyrek1_r4_maskesiz` | — | APE yok (kayıp > %5) | — | ortak bölüm yok | — | ortak bölüm yok | — | -659, -659, -659, -659 (ort. -659) |
| K4: PG ↔ seyrek, I16 | `pg_ideal` | `seyrek_ideal_maskesiz` | — | APE yok (kayıp > %5) | +0.05, -0.15, +0.12, -0.41, +0.01 (ort. -0.08) | gürültü içinde | -0.25, -0.41, -0.33, -0.34, -0.30 (ort. -0.33) | A daha iyi | 306, 303, 302, 303, 303 | -117, -115, -114, -114, -115 (ort. -115) |
| başvuru: PG R16 1 tarama ↔ ZED | `pg_son` | `zed` | +0.72, +0.01, +0.74, -1.17, +0.54 (ort. +0.17) | gürültü içinde | +0.26, +0.17, +0.25, +0.18, +0.26 (ort. +0.22) | belirsiz | -0.08, -0.07, -0.05, -0.02, -0.05 (ort. -0.05) | belirsiz | 719, 725, 725, 725, 725 | +0, +0, +0, +0, +0 (ort. +0) |
| başvuru: PG R16 10 tarama ↔ ZED | `pg_teker` | `zed` | -1.36, -0.98, -2.00, -1.86, -1.43 (ort. -1.53) | A daha iyi | +0.83, +0.81, +0.75, +0.86, +0.76 (ort. +0.80) | B daha iyi | -0.10, -0.10, -0.03, -0.00, -0.09 (ort. -0.06) | belirsiz | 719, 725, 725, 725, 725 | +0, +0, +0, +0, +0 (ort. +0) |
| başvuru: PG I16 ↔ ZED | `pg_ideal` | `zed` | +0.28, -0.24, -0.36, -0.83, -0.06 (ort. -0.24) | gürültü içinde | +0.42, +0.43, +0.40, +0.38, +0.40 (ort. +0.41) | B daha iyi | -0.10, -0.07, -0.05, -0.04, -0.04 (ort. -0.06) | belirsiz | 719, 725, 725, 725, 725 | +0, +0, +0, +0, +0 (ort. +0) |
