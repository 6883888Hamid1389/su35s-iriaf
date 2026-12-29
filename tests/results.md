# Su-35S Physics Test Results

Generated: 2026-12-29T14:25:55.711Z

Passed: **20/20**

| # | Test | Result | Notes |
|---|---|---|---|
| 01-straight | پرواز مستقیم سرعت کم و بالا (10s هر کدام) | PASS | low: 577 km/h, dAlt -4 m, AoA 3.4° / high: 1047 km/h, dAlt -1 m, AoA 1.1° |
| 02-accel | شتاب‌گیری موتور عادی در برابر پس‌سوز (15s) | PASS | dry 813 km/h (36 kg) / AB 1007 km/h (181 kg), Mach 0.85 |
| 03-climb | اوج‌گیری و مصرف انرژی (15s، AB) | PASS | climb: +1091 m, 1005 km/h, fuel 199 kg / level AB: 1114 km/h |
| 04-turn | گردش افقی با سرعت‌های 150/220/300 m/s | PASS | 540 km/h: 19.3°/s, R 425 m, bank 86°, G 4.6–4.9, AoA max 28°, end 515 km/h / 792 km/h: 22.5°/s, R 398 m, bank 88°, G 6.5–8.7, AoA max 28°, end 564 km/h / 1080 km/h: 18.5°/s, R 826 m, bank 87°, G 9.0–9.2, AoA max 13°, end 957 km/h |
| 05-rolls | رول ۳۶۰° و سه رول پیوسته پشت‌سرهم | PASS | roll total 2544° / 360°@2.19s, 720°@4.09s, 1080°@6.02s / alt 3149 m, TAS 983 km/h |
| 06-loops | لوپ کامل و دو لوپ پیوسته | PASS | loop1 20.79s alt 3012m / loop2 40.89s alt 2995m / maxAoA 18.4°, maxG 8.4, minTAS 546 km/h |
| 07-stall | ورود به واماندگی و بازیابی | PASS | peak AoA 40.2° at 1.70s / recovered to 4.7°, TAS 376 km/h, alt 3058 m |
| 08-cobra | مانور کبرا با TVC و پس‌سوز | PASS | peak AoA 114.6° at 2.22s / time >=90°: 1.08s / end AoA 3.1°, TAS 582 km/h, alt +126 m |
| 09-tvc | اثر TVC در سرعت پایین/بالا و گاز صفر | PASS | low 41.19→50.98°/s (+9.80, 23.8%) / high 56.37→59.87°/s (+3.50, 6.2%) / zero-gas delta 0.512°/s |
| 10-altitude | اثر ارتفاع بر عملکرد موتور (0 تا 15 km) | PASS | 0 km: 189.8 kN, rho 1.225 / 5 km: 123.1 kN, rho 0.736 / 10 km: 75.3 kN, rho 0.413 / 15 km: 39.6 kN, rho 0.194 |
| 11-weight | اثر وزن و سوخت بر مانورپذیری | PASS | heavy 28316 kg: roll 167.5°/s, pitch 71.4°/s / light 18316 kg: roll 181.0°/s, pitch 75.7°/s |
| 12-crosswind | پرواز با باد جانبی 30 m/s | PASS | wind: betaMax 8.5°, heading 355.1°, ground track 1.3° (diff 6.2°), drift 59 m / no wind drift 0.0 m |
| 13-lowfps | پایداری شبیه‌سازی در نرخ فریم پایین موبایل | PASS | 120 fps: alt 2567 m, TAS 852, roll 1373°, /q/ 1.000000 / 60 fps: alt 2567 m, TAS 852, roll 1373°, /q/ 1.000000 / 30 fps: alt 2567 m, TAS 852, roll 1373°, /q/ 1.000000 / 15 fps: alt 2567 m, TAS 852, roll 1373°, /q/ 1.000000 / 10 fps: alt 2567 m, TAS 852, roll 1373°, /q/ 1.000000 |
| 14-combined | ترکیب هم‌زمان رول + پیچ + یاو (Barrel/Combined) | PASS | roll 810°, pitch 178°, yaw 119.0° / alt 2908 m, TAS 767 km/h, AoA 9.2° |
| 15-maneuvers | Immelmann و Split-S (توالی ورودی‌های فیزیکی) | PASS | Immelmann: alt 4166 m, heading 178° (dot -1.00) / Split-S: alt 3675 m, heading 180° (dot -1.00) |
| 16-components | مدل آیرودینامیکی جزء‌به‌جزء (بال چپ/راست، بدنه، دم افقی/عمودی) | PASS | CL_L 0.777, CL_R -0.081, fus 0.174, htail -0.601, vtail CY -0.476 / sums: lift 0.734 vs CL 0.733, drag 0.069 vs CD 0.069 |
| 17-spin | ورود به Spin، ادامه در حالت خنثی و بازیابی با کنترل خلاف جهت | PASS | spin: maxAoA 45.8°, max yaw 36.5°/s, max roll 61.7°/s, alt loss 120 m / neutral 1.5s: yaw 35.0→14.8°/s, rotation 49.9° / recovery: rudder held 0.28s (yaw -0.2°/s then centred), reverse rotation 11.4°, final AoA 2.9°, yaw rate -1.0°/s |
| 18-mobile-perf | عملکرد موبایل: هزینهٔ CPU فیزیک و حلقهٔ 10 fps | PASS | 0.0030 ms/step, 337418 steps/s, 0.36 ms CPU per 1 s sim / 10 fps frame (12 substeps): 0.028 ms / heap Δ -1.86 MB (VM, not Galaxy A06) |
| 19-quaternion | پایداری Quaternion در چرخش‌های پیوسته و ترکیبی | PASS | norm dev 0.000000000, max step jump 1.74°, NaN: false, finite telemetry: true |
| 20-maneuver | مانور کبرا در حالت مانور (400 تا 1100 km/h) | PASS | 400km/h AoA100@2.64s (30@0.97,70@1.94), peak 119.2deg, pitchRate 72.6deg/s, FPA 4.3deg, TAS 400→412 (min 319) / 500km/h AoA100@2.28s (30@0.85,70@1.65), peak 115.9deg, pitchRate 80deg/s, FPA 6.9deg, TAS 500→472 (min 374) / 600km/h AoA100@1.72s (30@0.7,70@1.27), peak 117.7deg, pitchRate 93.9deg/s, FPA 7.4deg, TAS 600→557 (min 443) / 700km/h AoA100@1.77s (30@0.71,70@1.32), peak 118deg, pitchRate 105.6deg/s, FPA 10.4deg, TAS 700→600 (min 495) / 900km/h AoA100@2.32s (30@0.82,70@1.68), peak 112.9deg, pitchRate 108.9deg/s, FPA 20.2deg, TAS 900→601 (min 535) / 1100km/h AoA100@2.89s (30@0.89,70@2.02), peak 111deg, pitchRate 104deg/s, FPA 30.7deg, TAS 1100→555 (min 517) |

Data files: `tests/data/*.csv` and charts: `tests/charts/*.svg`.
