# Su-35S Physics Test Results

Generated: 2026-12-28T03:41:43.109Z

Passed: **18/18**

| # | Test | Result | Notes |
|---|---|---|---|
| 01-straight | پرواز مستقیم سرعت کم و بالا (10s هر کدام) | PASS | low: 577 km/h, dAlt -4 m, AoA 3.4° / high: 1047 km/h, dAlt -1 m, AoA 1.1° |
| 02-accel | شتاب‌گیری موتور عادی در برابر پس‌سوز (15s) | PASS | dry 813 km/h (36 kg) / AB 1007 km/h (181 kg), Mach 0.85 |
| 03-climb | اوج‌گیری و مصرف انرژی (15s، AB) | PASS | climb: +1093 m, 1005 km/h, fuel 199 kg / level AB: 1114 km/h |
| 04-turn | گردش افقی با سرعت‌های 150/220/300 m/s | PASS | 540 km/h: 19.2°/s, R 422 m, bank 86°, G 4.5–4.9, AoA max 28°, end 509 km/h / 792 km/h: 22.6°/s, R 394 m, bank 87°, G 6.6–8.7, AoA max 28°, end 560 km/h / 1080 km/h: 18.2°/s, R 852 m, bank 86°, G 9.0–9.2, AoA max 12°, end 974 km/h |
| 05-rolls | رول ۳۶۰° و سه رول پیوسته پشت‌سرهم | PASS | roll total 2321° / 360°@2.30s, 720°@4.33s, 1080°@6.41s / alt 3096 m, TAS 990 km/h |
| 06-loops | لوپ کامل و دو لوپ پیوسته | PASS | loop1 20.81s alt 3013m / loop2 40.91s alt 2995m / maxAoA 18.4°, maxG 8.4, minTAS 546 km/h |
| 07-stall | ورود به واماندگی و بازیابی | PASS | peak AoA 40.1° at 2.65s / recovered to 7.2°, TAS 317 km/h, alt 3144 m |
| 08-cobra | مانور کبرا با TVC و پس‌سوز | PASS | peak AoA 114.7° at 5.15s / time >=90°: 2.06s / end AoA 8.7°, TAS 208 km/h, alt +707 m |
| 09-tvc | اثر TVC در سرعت پایین/بالا و گاز صفر | PASS | low 30.73→36.30°/s (+5.57, 18.1%) / high 29.16→31.31°/s (+2.15, 7.4%) / zero-gas delta 0.291°/s |
| 10-altitude | اثر ارتفاع بر عملکرد موتور (0 تا 15 km) | PASS | 0 km: 189.8 kN, rho 1.225 / 5 km: 123.1 kN, rho 0.736 / 10 km: 75.3 kN, rho 0.413 / 15 km: 39.6 kN, rho 0.194 |
| 11-weight | اثر وزن و سوخت بر مانورپذیری | PASS | heavy 28316 kg: roll 159.2°/s, pitch 38.3°/s / light 18316 kg: roll 171.8°/s, pitch 39.6°/s |
| 12-crosswind | پرواز با باد جانبی 30 m/s | PASS | wind: betaMax 8.5°, heading 354.2°, ground track 0.5° (diff 6.4°), drift 31 m / no wind drift 0.0 m |
| 13-lowfps | پایداری شبیه‌سازی در نرخ فریم پایین موبایل | PASS | 120 fps: alt 2544 m, TAS 893, roll 1328°, /q/ 1.000000 / 60 fps: alt 2544 m, TAS 893, roll 1328°, /q/ 1.000000 / 30 fps: alt 2544 m, TAS 893, roll 1328°, /q/ 1.000000 / 15 fps: alt 2544 m, TAS 893, roll 1328°, /q/ 1.000000 / 10 fps: alt 2544 m, TAS 893, roll 1328°, /q/ 1.000000 |
| 14-combined | ترکیب هم‌زمان رول + پیچ + یاو (Barrel/Combined) | PASS | roll 809°, pitch 89°, yaw 89.9° / alt 2894 m, TAS 796 km/h, AoA 6.9° |
| 15-maneuvers | Immelmann و Split-S (توالی ورودی‌های فیزیکی) | PASS | Immelmann: alt 4167 m, heading 176° (dot -1.00) / Split-S: alt 3681 m, heading 179° (dot -1.00) |
| 16-components | مدل آیرودینامیکی جزء‌به‌جزء (بال چپ/راست، بدنه، دم افقی/عمودی) | PASS | CL_L 0.638, CL_R -0.181, fus 0.114, htail -0.450, vtail CY -0.290 / sums: lift 0.470 vs CL 0.469, drag 0.041 vs CD 0.041 |
| 17-spin | ورود به Spin، ادامه در حالت خنثی و بازیابی با کنترل خلاف جهت | PASS | spin: maxAoA 40.6°, max yaw 38.6°/s, max roll 64.8°/s, alt loss 127 m / neutral 1.5s: yaw 36.8→9.9°/s, rotation 48.1° / recovery: rudder held 0.21s (yaw -0.3°/s then centred), reverse rotation 14.3°, final AoA 0.2°, yaw rate -3.0°/s |
| 18-mobile-perf | عملکرد موبایل: هزینهٔ CPU فیزیک و حلقهٔ 10 fps | PASS | 0.0043 ms/step, 231934 steps/s, 0.52 ms CPU per 1 s sim / 10 fps frame (12 substeps): 0.037 ms / heap Δ -1.85 MB (VM, not Galaxy A06) |

Data files: `tests/data/*.csv` and charts: `tests/charts/*.svg`.
