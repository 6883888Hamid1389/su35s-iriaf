# Su-35S Physics Test Results

Generated: 2026-12-27T16:51:04.120Z

Passed: **18/18**

| # | Test | Result | Notes |
|---|---|---|---|
| 01-straight | پرواز مستقیم سرعت کم و بالا (10s هر کدام) | PASS | low: 562 km/h, dAlt -4 m, AoA 3.6° / high: 1039 km/h, dAlt -1 m, AoA 1.1° |
| 02-accel | شتاب‌گیری موتور عادی در برابر پس‌سوز (15s) | PASS | dry 812 km/h (36 kg) / AB 1000 km/h (175 kg), Mach 0.85 |
| 03-climb | اوج‌گیری و مصرف انرژی (15s، AB) | PASS | climb: +1087 m, 1001 km/h, fuel 198 kg / level AB: 1113 km/h |
| 04-turn | گردش افقی با سرعت‌های 150/220/300 m/s | PASS | 540 km/h: bank 70°, turn 5.8°/s, R 2005 m, G 2.1 / 792 km/h: bank 70°, turn 4.3°/s, R 3611 m, G 2.2 / 1080 km/h: bank 70°, turn 3.7°/s, R 4681 m, G 2.2 |
| 05-rolls | رول ۳۶۰° و سه رول پیوسته پشت‌سرهم | PASS | roll total 2321° / 360°@2.30s, 720°@4.33s, 1080°@6.41s / alt 3096 m, TAS 989 km/h |
| 06-loops | لوپ کامل و دو لوپ پیوسته | PASS | loop1 21.71s alt 3017m / loop2 43.13s alt 2997m / maxAoA 18.7°, maxG 7.5, minTAS 517 km/h |
| 07-stall | ورود به واماندگی و بازیابی | PASS | peak AoA 40.1° at 2.43s / recovered to 7.0°, TAS 334 km/h, alt 3108 m |
| 08-cobra | مانور کبرا با TVC و پس‌سوز | PASS | peak AoA 114.5° at 4.83s / time >=90°: 1.96s / end AoA 5.8°, TAS 283 km/h, alt +539 m |
| 09-tvc | اثر TVC در سرعت پایین/بالا و گاز صفر | PASS | low 30.72→36.28°/s (+5.57, 18.1%) / high 29.20→31.36°/s (+2.16, 7.4%) / zero-gas delta 0.291°/s |
| 10-altitude | اثر ارتفاع بر عملکرد موتور (0 تا 15 km) | PASS | 0 km: 162.4 kN, rho 1.225 / 5 km: 105.4 kN, rho 0.736 / 10 km: 64.4 kN, rho 0.413 / 15 km: 33.9 kN, rho 0.194 |
| 11-weight | اثر وزن و سوخت بر مانورپذیری | PASS | heavy 28319 kg: roll 159.2°/s, pitch 38.4°/s / light 18319 kg: roll 171.9°/s, pitch 39.7°/s |
| 12-crosswind | پرواز با باد جانبی 30 m/s | PASS | wind: betaMax 8.5°, heading 354.2°, ground track 0.7° (diff 6.5°), drift 35 m / no wind drift 0.0 m |
| 13-lowfps | پایداری شبیه‌سازی در نرخ فریم پایین موبایل | PASS | 120 fps: alt 2546 m, TAS 875, roll 1335°, /q/ 1.000000 / 60 fps: alt 2546 m, TAS 875, roll 1335°, /q/ 1.000000 / 30 fps: alt 2546 m, TAS 875, roll 1335°, /q/ 1.000000 / 15 fps: alt 2546 m, TAS 875, roll 1335°, /q/ 1.000000 / 10 fps: alt 2546 m, TAS 875, roll 1335°, /q/ 1.000000 |
| 14-combined | ترکیب هم‌زمان رول + پیچ + یاو (Barrel/Combined) | PASS | roll 814°, pitch 91°, yaw 90.6° / alt 2896 m, TAS 777 km/h, AoA 6.9° |
| 15-maneuvers | Immelmann و Split-S (توالی ورودی‌های فیزیکی) | PASS | Immelmann: alt 4167 m, heading 176° (dot -1.00) / Split-S: alt 3719 m, heading 179° (dot -1.00) |
| 16-components | مدل آیرودینامیکی جزء‌به‌جزء (بال چپ/راست، بدنه، دم افقی/عمودی) | PASS | CL_L 0.640, CL_R -0.182, fus 0.114, htail -0.452, vtail CY -0.291 / sums: lift 0.471 vs CL 0.470, drag 0.045 vs CD 0.045 |
| 17-spin | ورود به Spin، ادامه در حالت خنثی و بازیابی با کنترل خلاف جهت | PASS | spin: maxAoA 40.3°, max yaw 38.8°/s, max roll 62.8°/s, alt loss 124 m / neutral 1.5s: yaw 38.4→-1.1°/s, yaw rotation 42.2° / recovered AoA 7.8°, yaw rate -12.6°/s |
| 18-mobile-perf | عملکرد موبایل: هزینهٔ CPU فیزیک و حلقهٔ 10 fps | PASS | 0.0161 ms/step, 62075 steps/s, 1.93 ms CPU per 1 s sim / 10 fps frame (12 substeps): 0.050 ms / heap Δ 0.91 MB (VM, not Galaxy A06) |

Data files: `tests/data/*.csv` and charts: `tests/charts/*.svg`.
