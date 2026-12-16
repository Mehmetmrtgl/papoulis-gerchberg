# APE metric audit: which APE each reported number uses

> Copied from results/analiz/metrik_denetim.md (2026-12-16). The two docs lines listed as changed were corrected in the same commit (cozunurluk_sonuc.md, hipotez_durumu.md); the rounding-level mismatches are left as they are.

Date: 2026-12-16. Read-only audit; no doc changed. Values recomputed from the saved `results/<run>/degerlendirme/bolumler.csv`
('hepsi' row) and `ozet.txt`, with light Python (scratch scripts, not committed). Paired tests reuse
`scripts/faz2_ozet.py` `isaret_p` / `permutasyon_p`.

Definitions used below:
- **horizontal** = `bolumler.csv` `ape_yatay` (SE(3) Umeyama on all axes, RMS of the xy residual; same as
  `evo_ape -a --project_to_plane xy`).
- **3D** = `ozet.txt` `APE` / `APE_temiz` (evo `-a`, RMSE over xyz) or `bolumler.csv` `ape_evo` (= sqrt(yatay² + dikey²),
  equal to `APE_temiz`).
- **vertical** = `ape_dikey`. **synthetic horizontal** = `ape_yalniz*` ("yön payı": horizontal APE of a synthetic
  trajectory with only selected heading/length errors applied).

## 1. Summary

**Scope checked.** About 760 individual APE numbers or APE-derived numbers (means, ranges, paired differences, sign
counts, p values) in about 120 table rows/text passages:

| File | APE-derived numbers checked (approx.) |
|---|---|
| docs/cozunurluk_sonuc.md | ~100 |
| docs/cozunurluk_ozet04.md, docs/cozunurluk_ozet01.md | ~60 statistics (each paired row also lists 5–6 per-run values) |
| docs/hipotez_durumu.md | ~190 |
| docs/son_ozet.md | ~190 |
| docs/teker_imu_sonuc.md | ~70 |
| docs/teker_imu_izgara_tablolar.md | ~50 statistics (plus per-run values) |
| docs/rtabmap_nasil_calisir.md, docs/tartanground_sonuc.md, docs/tartanground_tablolar.md | 0 (no APE in them; confirmed) |
| README.md | 6 |
| results/sunum/INDEX.md, results/sunum/26_F_summary_table.md | ~25 + 16 |
| results/sunum/tablolar/*.csv | ~60 (E2, E7, E8, D3, F_ozet hold APE; the other 14 CSVs have no APE) |

There is no `paper/` directory (confirmed with `ls`).

**Result.**
- **3D used without a 3D label (in a horizontal context): 4 numbers in 2 places.**
  - `docs/cozunurluk_sonuc.md:135`: "zed'in APE'si (9.10 m) öteki koşuların aralığında (9.3–10.1 m)". These are raw
    `ozet.txt` APE values (3D, and not even APE_temiz).
  - `docs/hipotez_durumu.md:26` (T7): "(7 koşu 9.092); 4 kare eksik koşu 12.35". These are `ozet.txt` APE values (3D).
  - Neither changes a conclusion or a significance call (Section 3).
- **3D numbers with a correct label: no change needed.**
  - T6 "APE = yatay ⊕ dikey" (hipotez_durumu.md:31, son_ozet.md:62–63).
  - "3B 9.087 m" (hipotez_durumu.md:127, son_ozet.md:630).
  - The GPS-frame "APE_temiz" differences (hipotez_durumu.md:55–57, README.md:188–190).
- **All other APE numbers are horizontal** (or vertical / synthetic horizontal, labeled as such), and they match the
  saved CSVs. Small rounding-level mismatches are listed at the end of Section 3; none of them is a metric problem.
- **The numbers the user named are horizontal, and they are correct.** They are the means of `ape_yatay`:
  - 01 (cz01_*): ZED 4.92 m [4.58–5.59], 12 runs; 10-scan wheel arm (`pg_teker`) 3.55 m [2.81–4.02], 6 runs.
  - 04 (cz04_*): ZED 6.12 m [5.71–6.35]; `pg_teker` 4.33 m [4.16–4.46].
  - The 3D values for the same runs would be ZED 7.75 / 9.07 m and `pg_teker` 6.32 / 5.37 m. Anyone who quotes `ozet.txt`
    gets these 3D values.
- **Why the label matters here.** If 3D were used, several resolution-experiment decisions would flip. Examples, recomputed
  with `ape_evo`:
  - 04, R8 ↔ R16 with 10 scans: +2.23 m with 6/6 same sign, instead of +0.17 m "within noise".
  - 01, `pg_teker` ↔ `pg_ideal`: +0.13 m with mixed signs, instead of −1.25 m "wheel better".
  - 01, `pg_son` ↔ ZED: −1.54 m with 6/6 same sign, instead of +0.18 m "within noise".

  The docs use horizontal, so they are not affected.

**Which script produces which metric (verified in code, not docstrings):**

| Script | Output | APE metric |
|---|---|---|
| `scripts/citrusfarm_degerlendir.sh` | `ozet.txt` `APE`, `APE_temiz` | 3D (evo `-a`, lines 79–82) |
| `scripts/bolum_degerlendir.py` | `bolumler.csv`: `ape_yatay` (horizontal), `ape_dikey`, `ape_evo` (3D), `ape_ozet_temiz` (3D copied from ozet.txt), `ape_yalniz*` (synthetic horizontal) | all labeled by column (lines 166–172, 228–241) |
| `scripts/cozunurluk_ozet.py` | docs/cozunurluk_ozet04/01.md | horizontal: line 90 reads `ape_yatay` from 'hepsi' (docstring correct) |
| `scripts/faz2_ozet.py` | `faz2.json` 'tam' and 'ortak' | horizontal (`ape_yatay`, lines 114, 135); `ape_evo` stored but not reported |
| `scripts/lu_ekf/izgara_ozet.py` | docs/teker_imu_izgara_tablolar.md | horizontal (imports `cozunurluk_ozet.kosu`) |
| `scripts/lu_ekf/hat_ozet.py` | results/lu_ekf/hat_ozet*.txt | horizontal (faz2.json 'tam', EKF via `bolumler.csv` `ape_yatay`) |
| `scripts/lu_ekf/dogrula.py` | results/lu_ekf/dogrulama | horizontal + vertical |
| `scripts/rpe_ozet.py` | results/dayaniklilik | horizontal APE (faz2.json 'tam'), plus RPE |
| `scripts/yon_ayristir.py` | yon_ayristir.txt / results/analiz/yon*.txt | no full-run APE; "yön payı" counterfactuals = synthetic horizontal |
| `results/yatay_ozet.py`, `bisection_ozet.py`, `dof3_ozet.py`, `maskeli_ozet.py` | *.log | horizontal (`ape_yatay`), vertical and 3D columns labeled |
| `scripts/sunum/sekil_e.py` (E1–E8), `scripts/sunum/ozet_f.py` (F) | figures, E2/E7/E8/F CSVs | horizontal (`ape_yatay`); E7 also `ape_dikey` |
| `scripts/sunum/sekil_d.py` (D3) | D3_dikey.csv | vertical (own SE(3) computation, labeled) |
| `scripts/sunum/sekil_a.py`, `sekil_b.py`, `sekil_c.py` | A/B/C figures | no APE (depth, path ratio) |

## 2. Number-by-number table

H = horizontal, V = vertical, 3D, SH = synthetic horizontal (yön payı / ape_yalniz). "Correct horizontal value" is
recomputed from `bolumler.csv` with the same runs and the same aggregation as the doc.

### docs/cozunurluk_sonuc.md

| file:line | quantity | value in doc | metric used | correct horizontal value | changed? | source runs and script |
|---|---|---|---|---|---|---|
| cozunurluk_sonuc.md:135 | cz04_A_5 ZED APE; range of the other 04 runs | 9.10 m; 9.3–10.1 m | **3D** (ozet.txt raw APE, unlabeled) | 6.35 m; 5.71–6.64 m (same run set, incl. set-aside cz04_A_1_bytes, cz04_B_5_aktarim); 5.71–6.31 m vs the 11 other runs in the final table | **yes** | cz04_A/B_*, results/cozunurluk/eski/*; ozet.txt vs bolumler.csv |
| cozunurluk_sonuc.md:156–171 | §3a 04 arm means [min–max], 12 arms | zed 6.12 [5.71–6.35]; pg_son 6.00; pg_son_r8 5.75; pg_son_r4 7.00; pg_teker 4.33 [4.16–4.46]; pg_teker_r8 4.57; pg_teker_r4 5.41; pg_ideal 3.79; pg_ideal_r8 4.01; pg_ideal_r4 5.21; pg_ideal_teker 3.69; seyrek_ideal_maskesiz 22.03 | H | identical | no | cz04_A_1–6, cz04_B_1–6; cozunurluk_ozet.py |
| cozunurluk_sonuc.md:181–193 | §3b 04 paired APE differences, 13 rows | −0.34, +0.17, +0.92, +1.00, +2.22, +0.54, −0.10, +0.56, +0.19, −18.24, −0.08, −1.76, −2.30 (ranges and decisions as in the doc) | H | identical, incl. cross-session (A − zed) − (B − zed) | no | same |
| cozunurluk_sonuc.md:202–214 | §3c text | 5.75↔6.00; 4.57↔4.33; ~1 m (R4); 2.2 m (6.00→3.79); 0.54 (4.33→3.79); 3.69↔3.79; ZED 6.12; 4.33; 3.79 | H | identical | no | same |
| cozunurluk_sonuc.md:266–281 | §5b 01 arm means, 12 arms | zed 4.92 [4.58–5.59]; pg_son 5.18; pg_son_r8 6.09; pg_son_r4 4.61; pg_teker 3.55 [2.81–4.02]; pg_teker_r8 4.94; pg_teker_r4 4.57 (5 runs); pg_ideal 4.80; pg_ideal_r8 5.00; pg_ideal_r4 5.53; pg_ideal_teker 5.97; seyrek_ideal "ham 23.79" | H | identical (pg_teker_r4 = 4.57 with cz01_B_2 excluded by the frame rule; 4.71 if included) | no | cz01_A_1–6, cz01_B_1–6; cozunurluk_ozet.py |
| cozunurluk_sonuc.md:290–302 | §5c 01 paired APE differences, 12 rows | +1.08, +1.57, −0.40, +1.28 (n=5), +0.38, −1.25, +1.17, −0.06, −1.15 (n=5), +0.18, −1.45, −0.20 | H | identical | no | same |
| cozunurluk_sonuc.md:311–321 | §5d text | 1.1–1.6 m; 5.18↔4.80; 2.2; 1.25; 0.54; 1.17 (5.97→4.80); 2.4 / 0.6 (pg_teker vs pg_ideal_teker); R4 1.0–1.3; 10-scan PG vs ZED 1.45–1.76 | H | identical | no | cz01_*, cz04_* |
| cozunurluk_sonuc.md:368–373 | §7b LiDAR single-run APE | 04: icp_r16 32.93, icp_r8 4.74, kamerasiz_r16 5.89, kamerasiz_r8 4.20, kamerasiz_r4 11.11; 01: 9.26, 6.03, 6.69, 8.11, 6.97, 7.03 | H | identical | no | cz04_L_1, cz01_L_1; cozunurluk_ozet.py |
| cozunurluk_sonuc.md:379–386 | §7c text | 4.20; 4.74; 3.69–4.57; 6.0–9.3; ZED 4.92; best PG 3.55; spread 0.15–1.5 m | H | identical | no | same |

### docs/cozunurluk_ozet04.md, docs/cozunurluk_ozet01.md (generated by cozunurluk_ozet.py)

| file:line | quantity | value in doc | metric used | correct horizontal value | changed? | source runs and script |
|---|---|---|---|---|---|---|
| cozunurluk_ozet04.md:11–32 | "Yatay APE" column, 12 visual + 5 LiDAR arms | as in cozunurluk_sonuc §3a / §7b | H | identical | no | cz04_A/B_1–6, cz04_L_1 |
| cozunurluk_ozet04.md:43–60 | APE difference column, 13 rows with 6 per-run values | as in §3b | H | identical (per-run values recomputed) | no | same |
| cozunurluk_ozet01.md:11–32 | "Yatay APE" column, 12 visual + 6 LiDAR arms | as in §5b / §7b | H | identical | no | cz01_A/B_1–6, cz01_L_1 |
| cozunurluk_ozet01.md:43–60 | APE difference column, 12 rows | as in §5c | H | identical | no | same |

### docs/hipotez_durumu.md

| file:line | quantity | value in doc | metric used | correct horizontal value | changed? | source runs and script |
|---|---|---|---|---|---|---|
| hipotez_durumu.md:14 | H1: masked filter, pg APE (reference imu_govde) | 3.51 / 3.79 (4.12 / 3.77) | H | identical | no | maskeli_1–2, imu_govde_1–2; maskeli_ozet.py |
| hipotez_durumu.md:15 | H2a: lu_ekf means; pg_teker; pairs | pg_ekf 4.03, pg_son 5.51, zed 4.60, pg 3.81; pg_teker 3.67; pg_teker − pg_son −2.06 (3/3); pg_ekf − pg_teker +0.74 (0/3) | H | identical | no | lu_ekf_1–6; hat_ozet.py |
| hipotez_durumu.md:19 | H4: lidar, APE from turn heading only / straights only | 8.3 / 1.3 | SH (ape_yalniz, turn/straight rows) | current CSVs: turn 8.01–8.05 (deterministic runs), mean of 11 ICP runs 8.39 (yon) / 8.48; straight 1.31–1.33 | no (metric is horizontal); "8.3" is not reproduced exactly | bolumler.csv 'donus'/'duz' rows |
| hipotez_durumu.md:20 | H5: imu_govde vs tam_duz | H 4.32 / 3.94 (5.31 / 4.21); V 6.30 / 4.75 (4.68 / 4.41) | H, V (labeled) | identical | no | imu_govde_1–2, tam_duz_1–3 |
| hipotez_durumu.md:22 | H7: pg − zed vertical, 11 runs; ICP 3DoF / 6DoF | V −1.24 (9/11, p 0.065); lidar 7.68, 7.71 / 8.25; pg_derinlik 13.56, 13.04 / 11.47; −0.54 | V; H | identical | no | GORSEL_11; dof3_1, dof3_2, dof3_kontrol |
| hipotez_durumu.md:24 | H9: pg_son − seyrek10 on the common 44 m | +0.007 | H | +0.0068 | no | faz2_1–6 faz2.json 'ortak' |
| hipotez_durumu.md:25 | H10 | +1.81 [+1.11, +2.33] (6/6, p 0.031); yön payı +3.36; 5.53→2.93, 4.88→2.68, 2.16→2.04 | H; SH | identical | no | faz2_1–6; faz2_ozet.py, yon_ayristir.py |
| hipotez_durumu.md:26 | T7: lidar determinism | 9.092 (7 runs); 12.35 (run with 4 missing frames) | **3D** (ozet.txt APE, unlabeled) | 8.247 (identical to 4 decimals in 10 runs: tam_icp_1, tam_ofset_1–3, tam_pgbulut_1, tam_pgbulut_3, tam_deney_1, eslesme_tam_1–2, dof3_kontrol); 12.19 (tam_pgbulut_2) | **yes** | ozet.txt vs bolumler.csv |
| hipotez_durumu.md:31 | T6: APE = yatay ⊕ dikey, 8 runs | zed 6.33 = 4.58 ⊕ 4.28; pg 5.47 = 4.63 ⊕ 2.68 | 3D, labeled as total and split into H and V | identical (3D 6.33 / 5.47; H 4.58 / 4.63; V 4.28 / 2.68) | no | tam_icp_1–2, tam_pgbulut_1–3, tam_deney_1, eslesme_tam_1–2 (per sekil_e.py) |
| hipotez_durumu.md:55–57 | GPS frame vs default | APE_temiz −0.019 (visual), −0.036 (ICP), max 0.09 | 3D, labeled APE_temiz | (H equivalents −0.022 / −0.036, from results/gps_cercevesi_karsilastir.log) | no | 29 runs, degerlendirme_gps |
| hipotez_durumu.md:59–60 | imu_govde per run | H zed 4.20 / 4.43, pg 4.12 / 3.77; V 6.57 / 6.04, 5.22 / 4.29 | H, V | identical | no | imu_govde_1–2 |
| hipotez_durumu.md:65 | tam_duz_1 check vs evo | zed 6.442, pg 3.803 | H | 6.4418, 3.8028 | no | tam_duz_1 |
| hipotez_durumu.md:66–69 | pairs (yatay_ozet) | pg − zed −0.26 (5/11, p 1.0); V −1.24 (9/11, p 0.065); imu_govde −0.37 (2/2), V −1.55; tam_taban −0.91 (3/3, p 0.25); pg_derinlik − lidar +3.94 (better 1/11, p 0.012); lidar − pg +4.27 (0/11, p 0.001) | H (V labeled) | identical | no | GORSEL_11, ICP_11, imu_govde, tam_taban; results/yatay_ozet.py |
| hipotez_durumu.md:87–95 | bisection table: zed / pg APE, vertical, pg − zed (7 rows) | e.g. bis_A 4.79 / 4.65, V 6.28 / 7.74, −0.14; bis_d4578 4.76 / 16.85, +12.09; …; B 4.20 / 4.12, 4.43 / 3.77 | H, V | identical, all rows | no | bis_*, imu_govde_1–2; bisection_ozet.py |
| hipotez_durumu.md:99–101 | bisection text | −0.14; −0.91; +5.46; +12.09 → +1.29; +7.31 → −0.09 / −0.66 | H | identical | no | same |
| hipotez_durumu.md:119–123 | dof3 table | 7.68, 13.56; 7.71, 13.04; zed 4.63, pg 3.48, lidar 8.25, pg_derinlik 11.47 | H | identical | no | dof3_1, dof3_2, dof3_kontrol; dof3_ozet.py |
| hipotez_durumu.md:127 | lidar control run | "3B 9.087 m" | 3D, labeled | (H 8.247) | no | dof3_kontrol |
| hipotez_durumu.md:128 | dof3_kontrol pg − zed | −1.15 | H | −1.155 | no | dof3_kontrol |
| hipotez_durumu.md:177 | lidar 3DoF effect | −0.54 | H | identical | no | dof3_2 vs dof3_kontrol |
| hipotez_durumu.md:181 | masked filter test | zed / pg 4.73 / 3.51, 4.09 / 3.79 (4.20 / 4.12, 4.43 / 3.77); p 0.667 | H | identical | no | maskeli_1–2, imu_govde_1–2; maskeli_ozet.py |
| hipotez_durumu.md:186 | ICP limitation | +3.94 (1/11, p 0.012); +4.80 (2/2) | H | identical | no | ICP_11, eslesme_tam_1–2 |
| hipotez_durumu.md:212–216 | Phase 2 | pg_son 5.35 [4.90, 5.91], zed 4.58 [4.04, 5.00], pg 3.54 [3.20, 3.80]; yön payı 5.53 / 4.88 / 2.16; pg_son − pg +1.81; pg_son − zed +0.77 [+0.02, +1.55]; pg − zed −1.04; yön payı +3.36, +0.65; 44 m: 0.279 / 0.287 / 0.264 / 0.756; +0.007 | H; SH | identical (44 m: 0.279 is faz2_1; 6-run mean 0.2800) | no | faz2_1–6; faz2_ozet.py |
| hipotez_durumu.md:231–237 | yön payı counterfactuals | 5.53→2.93 etc.; +3.36 | SH | not recomputed (synthetic; out of the 3D/H question) | no | yon_ayristir.py |
| hipotez_durumu.md:277 | offline EKF vs GPS | H 9.6–9.9 (VO 4.7); V 2.0–2.4 (VO 6.5) | H, V | H 9.55–9.93 (VO 4.73); V 2.04–2.44 (VO 6.49) | no | results/lu_ekf/dogrulama (faz2_3 inputs); dogrula.py |
| hipotez_durumu.md:295–298 | lu_ekf_1–3 | EKF 9.95; pg_ekf 3.65, pg_son 5.29, zed 4.54, pg 3.81; −1.48, −1.49, −1.94; pg_son 4.87–5.91 (9 runs); pg_ekf 3.38–3.85; pg_ekf − zed +0.00, −1.61, −1.08 | H | identical (last value −1.0745, i.e. −1.07: rounding only) | no | lu_ekf_1–3 (+ faz2_1–6 for the 9-run range); hat_ozet.py |
| hipotez_durumu.md:302–306 | lu_ekf_1–6 | 4.03 [3.38, 4.99], 5.51, 4.60, 3.81; pg_teker 3.67 [3.29, 4.03]; pg_ekf − zed −0.57 (4/6, p 0.69 / 0.19); pg_ekf − pg_son −1.48 (5/6, p 0.22 / 0.06); +1.31, +0.77, +0.14; −1.17, −1.66, −3.36; 3.65 | H | identical | no | lu_ekf_1–6; hat_ozet.py |
| hipotez_durumu.md:315–319 | g04, 5 runs | zed 5.88, pg 7.22, pg_son 5.78, pg_teker 4.56, pg_teker_olcek 6.06; pg_teker − zed −1.33 (5/5); pg − zed +1.34 (0/5); pg_teker − pg_son −1.22 (5/5); olcek − pg_teker +1.51 (0/5) | H | identical (pg_son 5.775: rounding) | no | g04_2–6; rpe_ozet.py |
| hipotez_durumu.md:322 | g04, 6 runs | pg_teker − zed −1.32 (p 0.031) | H | −1.315, 6/6, p 0.031 | no | g04_2–7 |

### docs/son_ozet.md

| file:line | quantity | value in doc | metric used | correct horizontal value | changed? | source runs and script |
|---|---|---|---|---|---|---|
| son_ozet.md:11 | common 44 m | 0.279 / 0.287, 7 mm | H | identical (6-run mean of seyrek10 0.2800) | no | faz2_1–6 'ortak' |
| son_ozet.md:15 | pg_son vs pg | 5.35 vs 3.54 (6/6) | H | identical | no | faz2_1–6 |
| son_ozet.md:28, 30 | 04: pg_teker / ZED; pg − ZED | 4.52 / 5.83 (6/6); +1.38 | H | identical | no | g04_2–7 |
| son_ozet.md:58–63 | T6 | 6.33 = 4.58 ⊕ 4.28; 5.47 = 4.63 ⊕ 2.68 | 3D, labeled (total + H + V) | identical | no | 8 runs (see hipotez_durumu.md:31) |
| son_ozet.md:67–68 | pairs | −0.26 (5/11, p 1.000); V −1.24 (9/11, p 0.065) | H, V | identical | no | GORSEL_11 |
| son_ozet.md:81–82 | H5 table | H 5.31 / 4.21 → 4.32 / 3.94; V 4.68 / 4.41 → 6.30 / 4.75 | H, V | identical | no | tam_duz_1–3, imu_govde_1–2 |
| son_ozet.md:93–99 | bisection table | as hipotez_durumu.md:89–95 | H | identical | no | bis_*, imu_govde |
| son_ozet.md:133–140 | masked filter table + text | 4.73 / 3.51; 4.09 / 3.79; 4.20 / 4.12; 4.43 / 3.77; V 6.09 / 5.78, 6.42 / 6.38, 6.57 / 5.22, 6.04 / 4.29; pg − zed −1.22, −0.30, −0.09, −0.66; p 0.667 | H, V | identical | no | maskeli_1–2, imu_govde_1–2 |
| son_ozet.md:231–235 | Phase 2 arm table | 5.35 [4.90, 5.91], 4.58 [4.04, 5.00], 3.54 [3.20, 3.80]; yön payı 5.53 / 4.88 / 2.16 | H; SH | identical | no | faz2_1–6; faz2_ozet.py |
| son_ozet.md:242–244 | Phase 2 pairs | +1.81 [+1.11, +2.33]; +0.77 [+0.02, +1.55]; −1.04 [−1.80, −0.30]; p 0.031 / 0.031; yön payı +3.36, +0.65, −2.72 | H; SH | identical (signs, counts and p values reproduced) | no | same |
| son_ozet.md:246 | 44 m | 0.279, 0.287, 0.264, 0.756 | H | identical | no | 'ortak' |
| son_ozet.md:255, 258, 259 | text | 1.81; V pg_son 3.70, zed 6.26, pg 4.52; +0.77 | H; V | identical | no | faz2_1–6 |
| son_ozet.md:292–294, 309 | yön payı table and text | 5.53 / 2.93 / 2.87 / 3.07 etc. | SH | not recomputed | no | yon_ayristir.py |
| son_ozet.md:377–380 | EKF validation | H 4.73, 9.93, 9.63, 9.55; V 6.49, 2.06, 2.44, 2.04 | H, V | identical | no | results/lu_ekf/dogrulama; dogrula.py |
| son_ozet.md:424–429 | lu_ekf arm table | zed 4.60 [3.85, 5.00]; pg 3.81 [3.53, 4.31]; pg_son 5.51 [4.85, 6.65]; pg_ekf 4.03 [3.38, 4.99]; pg_teker 3.67 [3.29, 4.03]; EKF 9.94 [9.85, 10.04]; yön payı column | H; SH | identical | no | lu_ekf_1–6; hat_ozet.py (results/lu_ekf/hat_ozet6.txt) |
| son_ozet.md:435–438 | lu_ekf pairs | pg_ekf − zed −0.57 (4/6, 0.69 / 0.19); pg_ekf − pg_son −1.48 (5/6, 0.22 / 0.06); pg_ekf − pg_teker +0.74 (0/3); pg_teker − pg_son −2.06 (3/3) | H | identical (per-run −1.08 = −1.0745: rounding) | no | same |
| son_ozet.md:440–442 | text | −2.06; +0.74; 3.65; 4.99, 4.79, 3.43 | H | identical | no | same |
| son_ozet.md:496 | g04 | pg_teker 4.327 m in 4 of 6 runs | H | identical | no | g04_2–7 |
| son_ozet.md:500–504 | g04 arm table | zed 5.83 [5.56, 6.12]; pg 7.21 [7.16, 7.24]; pg_son 5.77 [5.69, 5.90]; pg_teker 4.52 [4.33, 5.39]; olcek 5.98 [5.54, 6.78]; yön payı column | H; SH | identical | no | g04_2–7; rpe_ozet.py |
| son_ozet.md:514–517 | g04 pairs | −1.32 (6/6); +1.38 (0/6); −1.26 (6/6); +1.46 (0/6); p 0.031 | H | identical (−1.2545 → −1.25: rounding) | no | same |
| son_ozet.md:532, 540, 543 | text | −1.32, −1.05 (yön payı); +1.38; +1.46 | H; SH | identical | no | same |
| son_ozet.md:625–628 | ICP table | +3.94 (1/11, 0.012); +4.27 (0/11, 0.001); +8.21 (0/11, 0.001); +4.80 (0/2, 0.500) | H | identical | no | ICP_11, GORSEL∩ICP, eslesme_tam |
| son_ozet.md:630–632 | lidar | H 8.25 (3B 9.087); 3DoF 7.71, −0.54; pg_derinlik 13.56 / 13.04 (6DoF 11.47) | H; 3D labeled | identical | no | dof3_*, eslesme_tam etc. |
| son_ozet.md:635, 653 | text | +3.94, +4.80; +1.81 | H | identical | no | as above |

### docs/teker_imu_sonuc.md, docs/teker_imu_izgara_tablolar.md

| file:line | quantity | value in doc | metric used | correct horizontal value | changed? | source runs and script |
|---|---|---|---|---|---|---|
| teker_imu_sonuc.md:250–251 | note that the log APE is 3D and the tables are horizontal | — | correct | — | no | — |
| teker_imu_sonuc.md:258–264 | 04 arm table (7 arms) | ZED 5.99 [5.76–6.26]; 3.79; 5.17; 4.33; 4.10; 4.13; 3.96 | H | identical | no | ti04_1–6; izgara_ozet.py |
| teker_imu_sonuc.md:270–276 | 01 arm table (7 arms) | ZED 4.96 [4.60–5.42]; 4.59; 5.36; 4.10; 4.18; 3.23; 3.48 | H | identical | no | ti01_1–6 |
| teker_imu_sonuc.md:283–288 | requested pairs | 04: +0.04 (4/6), −1.86 (6/6), −0.20 (4/6); 01: −0.96 (6/6), −1.74 (6/6), −0.87 (5/6), with p values | H | identical (04 new − I16 = −0.195; the tables print −0.19) | no | ti04/ti01 |
| teker_imu_sonuc.md:294–306 | effects table (13 rows × 2 sequences) | e.g. scan count, wheel+IMU −1.04 / −2.13; main effect −0.37 / −1.05; pose main effect +0.71 / −0.09; interaction −0.67 / −0.22 | H | identical (spot-recomputed: main effects, interaction, requested pairs) | no | same |
| teker_imu_sonuc.md:310–331 | interpretation | −1.86 / −1.74; −0.96, +0.04; +1.38 / +0.77; −1.04 / −2.13; −0.36 / −0.62; +0.31 / −0.40; +0.20, −0.59; −0.67 / −0.22; +0.85 / +1.26; 3.79, 3.23; 3.96 / 3.48 | H | identical | no | same |
| teker_imu_izgara_tablolar.md:13–19, 51–57 | arm tables | as above | H | identical | no | izgara_ozet.py |
| teker_imu_izgara_tablolar.md:25–41, 63–79 | paired APE columns (per-run, mean, p) | 34 rows | H | identical (spot-checked) | no | same |

### README.md

| file:line | quantity | value in doc | metric used | correct horizontal value | changed? | source runs and script |
|---|---|---|---|---|---|---|
| README.md:188–190 | GPS-frame change | APE_temiz −0.019 (−0.066…+0.036), ICP −0.036 (−0.090…+0.019), −0.3 % | 3D, labeled APE_temiz | (H equivalents −0.022 / −0.036) | no | 29 runs; gps_cercevesi_karsilastir.py |
| README.md:372 | V vs H, imu_govde | zed 6.30 / 4.32, pg 4.75 / 3.94 | V / H | identical | no | imu_govde_1–2 |

### results/sunum/INDEX.md, results/sunum/26_F_summary_table.md, results/sunum/tablolar/*.csv

| file:line | quantity | value in doc | metric used | correct horizontal value | changed? | source runs and script |
|---|---|---|---|---|---|---|
| INDEX.md:132 | E1, faz2_3 | 5.14 / 4.73 / 3.66 | H | identical | no | faz2_3; sekil_e.py |
| INDEX.md:139 | E2 | +1.81 (p 0.031); +0.77 (6/6) | H | identical | no | faz2_1–6 |
| INDEX.md:146 | E3 (qualitative, per-distance horizontal error) | — | H (`np.hypot` of xy after SE(3)) | — | no | faz2_3 |
| INDEX.md:174 | E7 | V −1.24 (9/11); H −0.26 (5/11) | V, H | identical | no | GORSEL_11; sekil_e.py |
| INDEX.md:181 | E8 | +3.94 (1/11, p 0.012); +4.80 (2/2) | H | identical | no | ICP_11, eslesme_tam |
| INDEX.md:205–233 = 26_F_summary_table.md:17–45 | F rows with APE | 44 m: 0.280 / 0.287 / 0.264 / 0.756; full run 5.35 / 4.58 / 3.54; pairs +1.81, +0.77, −1.04 (sign / perm 0.031); IMU fix 5.31 → 4.32, 4.21 → 3.94; ICP +3.94 (p 0.012), +4.80 (p 0.500) | H | identical | no | ozet_f.py (faz2.json 'ortak' and `ape_yatay`) |
| tablolar/E2_yatay_ape.csv | per-run APE, faz2_1–6 × 3 arms | 18 values | H | identical | no | sekil_e.py |
| tablolar/E7_yatay_dikey.csv | means / min / max, 6 arms × H, V | e.g. ZED H 4.779, V 4.388; LiDAR ICP H 8.832 | H, V | identical | no | bolum_ozet.csv; sekil_e.py |
| tablolar/E8_icp.csv | ICP pairs | 3.935 (1/11, 0.0117); 4.805 (0/2, 0.5) | H | identical | no | same |
| tablolar/D3_dikey.csv | vertical APE per run | 10 values (e.g. zed tam_duz_1 4.771) | V (labeled) | consistent (means 4.68 / 4.41, 6.30 / 4.75) | no | sekil_d.py |
| tablolar/F_ozet.csv | same as 26_F | — | H | identical | no | ozet_f.py |

## 3. Numbers that change (old → new)

### docs/cozunurluk_sonuc.md

- Line 135, "`cz04_A_5`: … zed'in APE'si (9.10 m) öteki koşuların aralığında (9.3–10.1 m). Koşu tutuldu."
  - What the old numbers were: `ozet.txt` raw APE (3D, including track-loss poses; not APE_temiz). cz04_A_5 zed 9.099.
    The other runs: cz04_A_1_bytes 9.589, B_1 9.818, A_2 9.593, B_2 9.580, A_3 9.311, B_3 9.580, A_4 9.581, B_4 9.635,
    B_5_aktarim 10.067, A_6 9.579, B_6 9.551, i.e. 9.31–10.07.
  - **9.10 m → 6.35 m** (horizontal, cz04_A_5 zed `ape_yatay` 6.347).
  - **9.3–10.1 m → 5.71–6.64 m**, with the same set of runs (cz04_A_1_bytes 6.09, cz04_B_5_aktarim 6.64 included).
  - Against the 11 other zed runs in the final 04 table (A_1 and B_5 re-runs instead of the set-aside ones), the range is
    **5.71–6.31 m**.
  - Conclusion:
    - With the same run set, cz04_A_5 is still inside the range, so the sentence holds and "Koşu tutuldu" is unaffected.
    - Against the final 11 runs, cz04_A_5 is the highest of the 12 zed values (6.35 vs next 6.31, +0.04 m). There it is
      not strictly "inside" the range. Its effect on the reported zed mean is small: 6.12 m with A_5, 6.10 m without.
    - No decision depends on it.
    - The 3D APE_temiz of the same run (8.57 m) would have been the lowest of all runs. The value quoted, 9.10, is the
      raw APE, which counts the track-loss poses.

### docs/hipotez_durumu.md

- Line 26 (T7), "lidar kolu aynı kareleri işleyince bit bit aynı (7 koşu 9.092); 4 kare eksik koşu 12.35"
  - **9.092 → 8.247** (horizontal). 9.092 was `ozet.txt` APE (3D). The horizontal value is identical to 4 decimals in
    every run that processed the same scans. Today that is 10 runs: tam_icp_1, tam_ofset_1–3, tam_pgbulut_1,
    tam_pgbulut_3, tam_deney_1, eslesme_tam_1–2, dof3_kontrol. The "7 runs" count dates from before eslesme_tam and
    dof3_kontrol.
  - **12.35 → 12.19** (tam_pgbulut_2; 3D 12.346 → horizontal 12.185).
  - Conclusion: the determinism statement is unchanged under the horizontal metric.
  - Side note, not a metric issue: tam_icp_2 also differs (lidar H 10.75 / 3D 11.22), and T7 mentions only one deviating
    run.

### Sentences or conclusions whose direction or significance flips

None. Every paired difference, sign count and p value in the scope was computed on horizontal APE and reproduces from
`ape_yatay`. The decision rules in docs/cozunurluk_ozet04/01.md, docs/teker_imu_izgara_tablolar.md, hipotez_durumu.md
and son_ozet.md stand as written.

### Minor, non-metric discrepancies seen while checking (rounding or aggregation only; no change of metric)

- hipotez_durumu.md:298 and son_ozet.md:435: lu_ekf_3 pg_ekf − zed is printed −1.08. At full precision it is −1.0745
  (→ −1.07).
- hipotez_durumu.md:315: g04 pg_son, 5-run mean, is printed 5.78. At full precision it is 5.7749.
- son_ozet.md:516: g04 pg_teker − pg_son is printed −1.26. At full precision it is −1.2545.
- teker_imu_sonuc.md:287: 04 new − I16 is −0.20 in the text and −0.19 in teker_imu_izgara_tablolar.md:27 (exact −0.195).
- Common 44 m, seyrek10: the docs say 0.279, which is the faz2_1 value from faz2.txt. 26_F / F_ozet.csv say 0.280, the
  6-run mean (0.2800). Both are horizontal.
- hipotez_durumu.md:19 (H4): "8.3" turn-only APE does not match current CSVs exactly (8.01–8.05 in the deterministic
  runs; 8.39 / 8.48 as an 11-run mean). It is a synthetic horizontal metric either way.
