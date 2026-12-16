# Çözünürlük deneyi özeti (04_13D)

Görsel koşular: cz04_A_1, cz04_A_2, cz04_A_3, cz04_A_4, cz04_A_5, cz04_A_6, cz04_B_1, cz04_B_2, cz04_B_3, cz04_B_4, cz04_B_5, cz04_B_6. LiDAR koşuları: cz04_L_1.

Ortalama [en az–en çok] koşular üstünden. APE: yatay, m; kayıp süresi koşunun %5'ini aşan kolda verilmez. RPE: 10 m'lik sıfırlamasız bölümlerde, kolun kendi geçerli bölümleri (kollar arası doğrudan karşılaştırma için aşağıdaki eşli tablo).

Kare oranı: kolun poz sayısı / aynı koşudaki zed'in poz sayısı. 95%'in altındaki PG kolu o koşuda geçersiz (APE ve RPE'ye girmez; 'geçersiz' sütunu). Seyrek kollar gerçek zamandan yavaş, işaretlenmez.

| Kol | Açıklama | Koşu | Yatay APE (m) | Yol oranı | İz kaybı (bölüm) | Kayıp süresi (s) | RPE öteleme (%) | RPE yön (°/10 m) | RPE bölüm | Kare oranı | Geçersiz |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `zed` | ZED derinliği (başvuru) | 12 | 6.12 [5.71–6.35] | 0.994 [0.993–0.995] | 35 [35–35] | 10.7 [10.6–10.8] | 2.92 [2.89–2.99] | 2.15 [2.12–2.26] | 355 | — | — |
| `seyrek1` | seyrek R16, maskeli | 6 | — | 0.013 [0.012–0.014] | 2560 [2546–2574] | 755.3 [754.8–755.8] | — | — | 0 | 0.689 [0.685–0.693] | — |
| `seyrek1_maskesiz` | seyrek R16, maskesiz | 6 | — | 0.192 [0.189–0.195] | 1890 [1880–1897] | 575.1 [574.4–576.5] | — | — | 0 | 0.748 [0.744–0.756] | — |
| `pg_son` | PG, R16, 1 tarama | 6 | 6.00 [5.67–6.64] | 0.992 [0.990–0.994] | 32 [30–33] | 9.4 [9.0–9.6] | 3.67 [3.55–3.80] | 2.09 [2.08–2.10] | 358 | 0.994 [0.992–1.006] | — |
| `pg_teker` | PG, R16, 10 tarama, tekerlek | 6 | 4.33 [4.16–4.46] | 1.020 [1.019–1.020] | 4 [4–4] | 1.2 [1.2–1.2] | 2.94 [2.92–2.95] | 1.98 [1.98–1.99] | 409 | 0.998 [0.995–1.010] | — |
| `seyrek1_r8_maskesiz` | seyrek R8, maskesiz | 6 | — | 0.023 [0.022–0.024] | 2443 [2354–2485] | 746.1 [728.3–752.4] | — | — | 0 | 0.666 [0.660–0.671] | — |
| `pg_son_r8` | PG, R8, 1 tarama | 6 | 5.75 [5.22–6.29] | 1.001 [1.000–1.002] | 36 [35–38] | 10.8 [10.4–11.4] | 3.12 [3.05–3.21] | 2.22 [2.20–2.25] | 353 | 0.993 [0.991–0.998] | — |
| `pg_teker_r8` | PG, R8, 10 tarama, tekerlek | 6 | 4.57 [4.41–4.68] | 0.996 [0.993–1.005] | 15 [14–15] | 4.5 [4.2–4.6] | 3.90 [3.36–4.16] | 2.04 [1.99–2.07] | 376 | 0.991 [0.967–1.000] | — |
| `seyrek1_r4_maskesiz` | seyrek R4, maskesiz | 6 | — | 0.000 [0.000–0.001] | 1713 [1263–2261] | 523.4 [390.4–699.3] | — | — | 0 | 0.659 [0.649–0.664] | — |
| `pg_son_r4` | PG, R4, 1 tarama | 6 | 7.00 [6.45–7.59] | 1.002 [1.001–1.004] | 34 [34–35] | 10.3 [10.1–10.4] | 3.07 [3.00–3.15] | 2.20 [2.19–2.23] | 357 | 0.992 [0.988–0.997] | — |
| `pg_teker_r4` | PG, R4, 10 tarama, tekerlek | 6 | 5.41 [4.98–5.84] | 1.004 [1.002–1.005] | 26 [25–26] | 7.8 [7.6–7.8] | 3.15 [2.96–3.32] | 2.15 [2.11–2.17] | 361 | 0.991 [0.986–0.994] | — |
| `seyrek_ideal_maskesiz` | seyrek I16, maskesiz | 6 | 22.03 [21.42–22.47] | 0.792 [0.783–0.803] | 108 [106–109] | 33.0 [32.6–33.2] | 18.57 [17.57–19.50] | 5.58 [4.94–6.28] | 225 | 0.984 [0.981–0.995] | — |
| `pg_ideal` | PG, I16 (5 tarama, referans poz) | 6 | 3.79 [3.66–3.81] | 1.017 [1.017–1.017] | 2 [2–2] | 0.6 [0.6–0.6] | 2.83 [2.82–2.84] | 1.80 [1.79–1.80] | 410 | 0.998 [0.995–1.010] | — |
| `pg_ideal_r8` | PG, I8 (5 tarama, referans poz) | 6 | 4.01 [3.73–4.58] | 1.013 [1.012–1.014] | 12 [12–13] | 3.7 [3.6–4.0] | 2.87 [2.83–2.95] | 1.98 [1.97–2.01] | 377 | 0.995 [0.991–0.999] | — |
| `pg_ideal_r4` | PG, I4 (5 tarama, referans poz) | 6 | 5.21 [5.03–5.60] | 0.994 [0.991–0.997] | 21 [17–22] | 6.3 [5.1–6.7] | 3.72 [3.59–3.95] | 1.98 [1.95–2.07] | 364 | 0.990 [0.967–0.999] | — |
| `pg_ideal_teker` | PG, 5 tarama, tekerlek pozu (aynı düğüm) | 6 | 3.69 [3.51–3.81] | 1.017 [1.017–1.017] | 8 [8–8] | 2.4 [2.4–2.4] | 3.06 [3.05–3.07] | 2.02 [1.99–2.02] | 392 | 0.997 [0.995–1.010] | — |
| `icp_r16` | ICP, R16 | 1 | 32.93 | 0.982 | 0 | 0.0 | 6.49 | 3.10 | 420 | — | — |
| `icp_r8` | ICP, R8 | 1 | 4.74 | 0.949 | 0 | 0.0 | 5.50 | 1.74 | 420 | — | — |
| `icp_r4` | ICP, R4 | 1 | — | 0.723 | 1 | 717.5 | 26.14 | 3.68 | 20 | — | — |
| `kamerasiz_r16` | kamerasız ICP+IMU+tekerlek, R16 | 1 | 5.89 | 0.989 | 0 | 0.0 | 1.89 | 1.30 | 420 | — | — |
| `kamerasiz_r8` | kamerasız, R8 | 1 | 4.20 | 0.953 | 0 | 0.0 | 5.09 | 1.63 | 420 | — | — |
| `kamerasiz_r4` | kamerasız, R4 | 1 | 11.11 | 0.712 | 0 | 0.0 | 28.55 | 5.10 | 420 | — | — |

## Eşli karşılaştırmalar (A − B, koşu başına; negatif = A daha iyi)

Oturumlar arası çiftlerde (A ile B ayrı oturumda) fark, her kolun aynı koşudaki zed'e göre farkı üzerinden: (A − zed) − (B − zed), aynı sıra numaralı koşular eşlenir; RPE'de her kol zed'le ortak bölümlerinde.

| Soru | A | B | APE farkı (m) | APE kararı | RPE öteleme farkı (puan) | karar | RPE yön farkı (°/10 m) | karar | ortak bölüm | kayıp süresi farkı (s) |
|---|---|---|---|---|---|---|---|---|---|---|
| K1: PG R8 (1 tarama) ↔ seyrek R16 (oturumlar arası) | `pg_son_r8` | `seyrek1_maskesiz` | — | APE yok (kayıp > %5) | — | ortak bölüm yok | — | ortak bölüm yok | — | -566, -564, -564, -564, -564, -563 (ort. -564) |
| K1: PG R8 (1 tarama) ↔ seyrek R16 maskeli (oturumlar arası) | `pg_son_r8` | `seyrek1` | — | APE yok (kayıp > %5) | — | ortak bölüm yok | — | ortak bölüm yok | — | -745, -745, -744, -744, -745, -744 (ort. -745) |
| K1: PG R8 (10 tarama) ↔ seyrek R16 (oturumlar arası) | `pg_teker_r8` | `seyrek1_maskesiz` | — | APE yok (kayıp > %5) | — | ortak bölüm yok | — | ortak bölüm yok | — | -572, -570, -570, -571, -571, -570 (ort. -571) |
| K1: PG R8 ↔ PG R16 (1 tarama) (oturumlar arası) | `pg_son_r8` | `pg_son` | -0.88, -0.55, -1.46, -0.04, +0.63, +0.29 (ort. -0.34) | gürültü içinde | -0.61, -0.74, -0.33, -0.51, -0.50, -0.50 (ort. -0.53) | A daha iyi | +0.14, +0.11, +0.14, +0.11, +0.28, +0.13 (ort. +0.15) | belirsiz | 353, 353, 353, 353, 353, 352 | +1, +1, +1, +1, +2, +2 (ort. +1) |
| K1: PG R8 ↔ PG R16 (10 tarama) (oturumlar arası) | `pg_teker_r8` | `pg_teker` | +0.06, +0.31, -0.08, +0.14, +0.57, +0.01 (ort. +0.17) | gürültü içinde | +0.36, +1.14, +1.22, +1.10, +0.83, +0.81 (ort. +0.91) | B daha iyi | +0.04, +0.04, +0.05, -0.01, +0.16, -0.00 (ort. +0.05) | gürültü içinde | 354, 354, 354, 354, 354, 354 | +3, +3, +3, +3, +3, +3 (ort. +3) |
| K2: PG R16 (1 tarama) ↔ seyrek I16 | `pg_son` | `seyrek_ideal_maskesiz` | -15.96, -15.89, -15.63, -15.50, -16.58, -16.61 (ort. -16.03) | A daha iyi | -14.48, -15.33, -16.24, -15.03, -16.25, -16.76 (ort. -15.68) | A daha iyi | -3.31, -3.68, -4.19, -3.40, -4.68, -4.79 (ort. -4.01) | A daha iyi | 203, 203, 202, 203, 202, 202 | -23, -23, -24, -24, -24, -24 (ort. -24) |
| K2: PG R16 (10 tarama) ↔ seyrek I16 | `pg_teker` | `seyrek_ideal_maskesiz` | -17.64, -17.46, -17.91, -17.10, -18.31, -17.83 (ort. -17.71) | A daha iyi | -14.83, -15.66, -16.22, -15.13, -16.45, -16.83 (ort. -15.85) | A daha iyi | -3.25, -3.62, -4.07, -3.32, -4.52, -4.66 (ort. -3.91) | A daha iyi | 219, 219, 218, 219, 218, 218 | -31, -32, -32, -32, -32, -32 (ort. -32) |
| K2: PG R16 (1 tarama) ↔ PG I16 | `pg_son` | `pg_ideal` | +2.19, +2.09, +2.97, +2.11, +2.08, +1.85 (ort. +2.22) | B daha iyi | +0.87, +0.89, +0.64, +0.65, +0.81, +0.69 (ort. +0.76) | B daha iyi | +0.28, +0.29, +0.26, +0.27, +0.26, +0.28 (ort. +0.27) | B daha iyi | 358, 358, 358, 358, 358, 358 | +9, +9, +9, +9, +9, +8 (ort. +9) |
| K2/poz: PG 10 tarama tekerlek ↔ PG I16 | `pg_teker` | `pg_ideal` | +0.51, +0.51, +0.70, +0.51, +0.35, +0.64 (ort. +0.54) | B daha iyi | +0.15, +0.15, +0.11, +0.15, +0.15, +0.15 (ort. +0.14) | belirsiz | +0.23, +0.23, +0.21, +0.22, +0.22, +0.21 (ort. +0.22) | B daha iyi | 404, 404, 404, 404, 404, 404 | +1, +1, +1, +1, +1, +1 (ort. +1) |
| poz: aynı düğüm 5 tarama, tekerlek ↔ referans | `pg_ideal_teker` | `pg_ideal` | -0.30, -0.12, +0.04, -0.11, -0.12, -0.01 (ort. -0.10) | gürültü içinde | +0.25, +0.23, +0.21, +0.23, +0.23, +0.24 (ort. +0.23) | belirsiz | +0.26, +0.29, +0.28, +0.28, +0.29, +0.28 (ort. +0.28) | B daha iyi | 392, 392, 392, 392, 392, 392 | +2, +2, +2, +2, +2, +2 (ort. +2) |
| poz: R8, 10 tarama tekerlek ↔ I8 | `pg_teker_r8` | `pg_ideal_r8` | -0.09, +0.77, +0.63, +0.83, +0.54, +0.68 (ort. +0.56) | gürültü içinde | +0.48, +1.33, +1.22, +1.33, +0.93, +0.94 (ort. +1.04) | B daha iyi | +0.03, +0.03, +0.03, +0.04, +0.02, -0.00 (ort. +0.03) | gürültü içinde | 370, 370, 370, 370, 370, 370 | +0, +1, +1, +1, +1, +1 (ort. +1) |
| poz: R4, 10 tarama tekerlek ↔ I4 | `pg_teker_r4` | `pg_ideal_r4` | -0.03, -0.05, +0.66, +0.38, +0.43, -0.24 (ort. +0.19) | gürültü içinde | -0.79, -0.63, -0.52, -0.45, -0.49, -0.49 (ort. -0.56) | A daha iyi | +0.04, +0.20, +0.20, +0.22, +0.21, +0.21 (ort. +0.18) | belirsiz | 360, 360, 360, 360, 360, 360 | +3, +1, +1, +1, +1, +1 (ort. +2) |
| K3: PG R4 ↔ R16 (1 tarama) (oturumlar arası) | `pg_son_r4` | `pg_son` | +0.35, +1.04, +0.41, +0.88, +0.84, +1.99 (ort. +0.92) | B daha iyi | -0.84, -0.71, -0.47, -0.56, -0.49, -0.54 (ort. -0.60) | A daha iyi | +0.10, +0.08, +0.12, +0.06, +0.23, +0.09 (ort. +0.11) | belirsiz | 355, 355, 355, 355, 355, 355 | +1, +1, +1, +1, +1, +1 (ort. +1) |
| K3: PG R4 ↔ R16 (10 tarama) (oturumlar arası) | `pg_teker_r4` | `pg_teker` | +0.61, +0.61, +1.08, +0.97, +1.77, +0.97 (ort. +1.00) | B daha iyi | -0.13, +0.29, +0.19, +0.07, +0.22, +0.15 (ort. +0.13) | gürültü içinde | +0.05, +0.11, +0.11, +0.08, +0.26, +0.13 (ort. +0.12) | belirsiz | 354, 354, 354, 354, 354, 354 | +7, +6, +7, +7, +7, +7 (ort. +7) |
| K4: PG ↔ seyrek, R16 | `pg_son` | `seyrek1_maskesiz` | — | APE yok (kayıp > %5) | — | ortak bölüm yok | — | ortak bölüm yok | — | -567, -565, -565, -566, -566, -566 (ort. -566) |
| K4: PG ↔ seyrek, R8 | `pg_son_r8` | `seyrek1_r8_maskesiz` | — | APE yok (kayıp > %5) | — | ortak bölüm yok | — | ortak bölüm yok | — | -718, -742, -736, -740, -741, -735 (ort. -735) |
| K4: PG ↔ seyrek, R4 | `pg_son_r4` | `seyrek1_r4_maskesiz` | — | APE yok (kayıp > %5) | — | ortak bölüm yok | — | ortak bölüm yok | — | -689, -630, -476, -427, -476, -380 (ort. -513) |
| K4: PG ↔ seyrek, I16 | `pg_ideal` | `seyrek_ideal_maskesiz` | -18.15, -17.98, -18.60, -17.61, -18.66, -18.47 (ort. -18.24) | A daha iyi | -14.82, -15.64, -16.17, -15.12, -16.41, -16.78 (ort. -15.82) | A daha iyi | -3.46, -3.83, -4.26, -3.54, -4.70, -4.81 (ort. -4.10) | A daha iyi | 225, 225, 224, 225, 224, 224 | -32, -32, -33, -33, -33, -32 (ort. -32) |
| başvuru: PG R16 1 tarama ↔ ZED | `pg_son` | `zed` | -0.22, -0.17, +0.92, -0.12, -0.45, -0.45 (ort. -0.08) | gürültü içinde | +0.89, +0.91, +0.61, +0.66, +0.73, +0.69 (ort. +0.75) | B daha iyi | -0.04, -0.04, -0.05, -0.05, -0.19, -0.05 (ort. -0.07) | belirsiz | 355, 355, 355, 355, 355, 355 | -1, -1, -1, -1, -1, -2 (ort. -1) |
| başvuru: PG R16 10 tarama ↔ ZED | `pg_teker` | `zed` | -1.89, -1.74, -1.35, -1.71, -2.19, -1.66 (ort. -1.76) | A daha iyi | +0.15, +0.15, +0.07, +0.14, +0.07, +0.14 (ort. +0.12) | belirsiz | -0.09, -0.10, -0.11, -0.09, -0.23, -0.12 (ort. -0.12) | belirsiz | 354, 354, 354, 354, 354, 354 | -10, -9, -9, -9, -10, -10 (ort. -9) |
| başvuru: PG I16 ↔ ZED | `pg_ideal` | `zed` | -2.41, -2.26, -2.05, -2.23, -2.53, -2.30 (ort. -2.30) | A daha iyi | +0.02, +0.02, -0.03, +0.02, -0.08, +0.01 (ort. -0.01) | gürültü içinde | -0.31, -0.32, -0.31, -0.31, -0.45, -0.33 (ort. -0.34) | A daha iyi | 355, 355, 355, 355, 355, 355 | -10, -10, -10, -10, -10, -10 (ort. -10) |
