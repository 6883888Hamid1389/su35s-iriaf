# Su-35S Physics Test Results

Generated: 2026-12-28T20:29:43.626Z

Passed: **19/19**

| # | Test | Result | Notes |
|---|---|---|---|
| 01-straight | پرواز مستقیم سرعت کم و بالا (10s هر کدام) | PASS | low: 577 km/h, dAlt -4 m, AoA 3.4° / high: 1047 km/h, dAlt -1 m, AoA 1.1° |
| 02-accel | شتاب‌گیری موتور عادی در برابر پس‌سوز (15s) | PASS | dry 813 km/h (36 kg) / AB 1007 km/h (181 kg), Mach 0.85 |
| 03-climb | اوج‌گیری و مصرف انرژی (15s، AB) | PASS | climb: +1093 m, 1005 km/h, fuel 199 kg / level AB: 1114 km/h |
| 04-turn | گردش افقی با سرعت‌های 150/220/300 m/s | PASS | 540 km/h: 19.0°/s, R 422 m, bank 86°, G 4.5–4.9, AoA max 28°, end 504 km/h / 792 km/h: 22.2°/s, R 394 m, bank 88°, G 6.4–8.7, AoA max 28°, end 551 km/h / 1080 km/h: 18.4°/s, R 830 m, bank 86°, G 9.0–9.2, AoA max 13°, end 960 km/h |
| 05-rolls | رول ۳۶۰° و سه رول پیوسته پشت‌سرهم | PASS | roll total 2316° / 360°@2.30s, 720°@4.33s, 1080°@6.42s / alt 3148 m, TAS 983 km/h |
| 06-loops | لوپ کامل و دو لوپ پیوسته | PASS | loop1 20.80s alt 3013m / loop2 40.90s alt 2995m / maxAoA 18.4°, maxG 8.4, minTAS 546 km/h |
| 07-stall | ورود به واماندگی و بازیابی | PASS | peak AoA 40.2° at 1.67s / recovered to 5.3°, TAS 357 km/h, alt 3044 m |
| 08-cobra | مانور کبرا با TVC و پس‌سوز | PASS | peak AoA 146.5° at 2.96s / time >=90°: 1.79s / end AoA 3.5°, TAS 522 km/h, alt +60 m |
| 09-tvc | اثر TVC در سرعت پایین/بالا و گاز صفر | PASS | low 40.87→48.31°/s (+7.44, 18.2%) / high 36.62→39.29°/s (+2.67, 7.3%) / zero-gas delta 0.388°/s |
| 10-altitude | اثر ارتفاع بر عملکرد موتور (0 تا 15 km) | PASS | 0 km: 189.8 kN, rho 1.225 / 5 km: 123.1 kN, rho 0.736 / 10 km: 75.3 kN, rho 0.413 / 15 km: 39.6 kN, rho 0.194 |
| 11-weight | اثر وزن و سوخت بر مانورپذیری | PASS | heavy 28316 kg: roll 159.1°/s, pitch 49.4°/s / light 18316 kg: roll 171.7°/s, pitch 52.3°/s |
| 12-crosswind | پرواز با باد جانبی 30 m/s | PASS | wind: betaMax 8.5°, heading 354.9°, ground track 1.1° (diff 6.2°), drift 53 m / no wind drift 0.0 m |
| 13-lowfps | پایداری شبیه‌سازی در نرخ فریم پایین موبایل | PASS | 120 fps: alt 2572 m, TAS 882, roll 1295°, /q/ 1.000000 / 60 fps: alt 2572 m, TAS 882, roll 1295°, /q/ 1.000000 / 30 fps: alt 2572 m, TAS 882, roll 1295°, /q/ 1.000000 / 15 fps: alt 2572 m, TAS 882, roll 1295°, /q/ 1.000000 / 10 fps: alt 2572 m, TAS 882, roll 1295°, /q/ 1.000000 |
| 14-combined | ترکیب هم‌زمان رول + پیچ + یاو (Barrel/Combined) | PASS | roll 783°, pitch 122°, yaw 86.9° / alt 2900 m, TAS 792 km/h, AoA 7.2° |
| 15-maneuvers | Immelmann و Split-S (توالی ورودی‌های فیزیکی) | PASS | Immelmann: alt 4166 m, heading 177° (dot -1.00) / Split-S: alt 3682 m, heading 179° (dot -1.00) |
| 16-components | مدل آیرودینامیکی جزء‌به‌جزء (بال چپ/راست، بدنه، دم افقی/عمودی) | PASS | CL_L 0.671, CL_R -0.146, fus 0.131, htail -0.418, vtail CY -0.366 / sums: lift 0.562 vs CL 0.561, drag 0.050 vs CD 0.050 |
| 17-spin | ورود به Spin، ادامه در حالت خنثی و بازیابی با کنترل خلاف جهت | PASS | spin: maxAoA 66.5°, max yaw 36.4°/s, max roll 63.7°/s, alt loss 119 m / neutral 1.5s: yaw 31.8→39.1°/s, rotation 55.7° / recovery: rudder held 1.07s (yaw -0.3°/s then centred), reverse rotation 0.0°, final AoA 1.5°, yaw rate 3.7°/s |
| 18-mobile-perf | عملکرد موبایل: هزینهٔ CPU فیزیک و حلقهٔ 10 fps | PASS | 0.0051 ms/step, 196601 steps/s, 0.61 ms CPU per 1 s sim / 10 fps frame (12 substeps): 0.063 ms / heap Δ -1.90 MB (VM, not Galaxy A06) |
| 19-quaternion | پایداری Quaternion در چرخش‌های پیوسته و ترکیبی | PASS | norm dev 0.000000000, max step jump 1.53°, NaN: false, finite telemetry: true |

Data files: `tests/data/*.csv` and charts: `tests/charts/*.svg`.
