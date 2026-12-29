# Su-35S Physics Test Results

Generated: 2026-12-29T12:11:13.130Z

Passed: **20/20**

| # | Test | Result | Notes |
|---|---|---|---|
| 01-straight | پرواز مستقیم سرعت کم و بالا (10s هر کدام) | PASS | low: 577 km/h, dAlt -4 m, AoA 3.4° / high: 1047 km/h, dAlt -1 m, AoA 1.1° |
| 02-accel | شتاب‌گیری موتور عادی در برابر پس‌سوز (15s) | PASS | dry 813 km/h (36 kg) / AB 1007 km/h (181 kg), Mach 0.85 |
| 03-climb | اوج‌گیری و مصرف انرژی (15s، AB) | PASS | climb: +1091 m, 1005 km/h, fuel 199 kg / level AB: 1114 km/h |
| 04-turn | گردش افقی با سرعت‌های 150/220/300 m/s | PASS | 540 km/h: 19.0°/s, R 422 m, bank 86°, G 4.5–4.9, AoA max 28°, end 504 km/h / 792 km/h: 22.2°/s, R 395 m, bank 88°, G 6.3–8.7, AoA max 28°, end 550 km/h / 1080 km/h: 18.5°/s, R 825 m, bank 87°, G 9.0–9.2, AoA max 13°, end 957 km/h |
| 05-rolls | رول ۳۶۰° و سه رول پیوسته پشت‌سرهم | PASS | roll total 2544° / 360°@2.19s, 720°@4.09s, 1080°@6.02s / alt 3149 m, TAS 983 km/h |
| 06-loops | لوپ کامل و دو لوپ پیوسته | PASS | loop1 20.78s alt 3013m / loop2 40.89s alt 2994m / maxAoA 18.4°, maxG 8.4, minTAS 545 km/h |
| 07-stall | ورود به واماندگی و بازیابی | PASS | peak AoA 40.2° at 1.67s / recovered to 5.3°, TAS 357 km/h, alt 3044 m |
| 08-cobra | مانور کبرا با TVC و پس‌سوز | PASS | peak AoA 179.9° at 1.92s / time >=90°: 1.63s / end AoA 1.7°, TAS 682 km/h, alt +-414 m |
| 09-tvc | اثر TVC در سرعت پایین/بالا و گاز صفر | PASS | low 41.32→51.10°/s (+9.79, 23.7%) / high 62.38→66.81°/s (+4.43, 7.1%) / zero-gas delta 0.512°/s |
| 10-altitude | اثر ارتفاع بر عملکرد موتور (0 تا 15 km) | PASS | 0 km: 189.8 kN, rho 1.225 / 5 km: 123.1 kN, rho 0.736 / 10 km: 75.3 kN, rho 0.413 / 15 km: 39.6 kN, rho 0.194 |
| 11-weight | اثر وزن و سوخت بر مانورپذیری | PASS | heavy 28316 kg: roll 167.5°/s, pitch 79.1°/s / light 18316 kg: roll 181.0°/s, pitch 83.9°/s |
| 12-crosswind | پرواز با باد جانبی 30 m/s | PASS | wind: betaMax 8.5°, heading 355.1°, ground track 1.3° (diff 6.2°), drift 59 m / no wind drift 0.0 m |
| 13-lowfps | پایداری شبیه‌سازی در نرخ فریم پایین موبایل | PASS | 120 fps: alt 2569 m, TAS 838, roll 1363°, /q/ 1.000000 / 60 fps: alt 2569 m, TAS 838, roll 1363°, /q/ 1.000000 / 30 fps: alt 2569 m, TAS 838, roll 1363°, /q/ 1.000000 / 15 fps: alt 2569 m, TAS 838, roll 1363°, /q/ 1.000000 / 10 fps: alt 2569 m, TAS 838, roll 1363°, /q/ 1.000000 |
| 14-combined | ترکیب هم‌زمان رول + پیچ + یاو (Barrel/Combined) | PASS | roll 800°, pitch 196°, yaw 130.2° / alt 2907 m, TAS 756 km/h, AoA 10.3° |
| 15-maneuvers | Immelmann و Split-S (توالی ورودی‌های فیزیکی) | PASS | Immelmann: alt 4166 m, heading 178° (dot -1.00) / Split-S: alt 3675 m, heading 180° (dot -1.00) |
| 16-components | مدل آیرودینامیکی جزء‌به‌جزء (بال چپ/راست، بدنه، دم افقی/عمودی) | PASS | CL_L 0.807, CL_R -0.050, fus 0.189, htail -0.665, vtail CY -0.508 / sums: lift 0.796 vs CL 0.795, drag 0.078 vs CD 0.078 |
| 17-spin | ورود به Spin، ادامه در حالت خنثی و بازیابی با کنترل خلاف جهت | PASS | spin: maxAoA 66.5°, max yaw 36.4°/s, max roll 63.7°/s, alt loss 119 m / neutral 1.5s: yaw 31.8→39.1°/s, rotation 55.7° / recovery: rudder held 1.07s (yaw -0.3°/s then centred), reverse rotation 0.0°, final AoA 1.5°, yaw rate 3.7°/s |
| 18-mobile-perf | عملکرد موبایل: هزینهٔ CPU فیزیک و حلقهٔ 10 fps | PASS | 0.0029 ms/step, 348621 steps/s, 0.34 ms CPU per 1 s sim / 10 fps frame (12 substeps): 0.029 ms / heap Δ -1.89 MB (VM, not Galaxy A06) |
| 19-quaternion | پایداری Quaternion در چرخش‌های پیوسته و ترکیبی | PASS | norm dev 0.000000000, max step jump 1.79°, NaN: false, finite telemetry: true |
| 20-maneuver | مانور کبرا در حالت مانور (700/900/1100 km/h) | PASS | 700km/h AoA100@1.23s, peak 179.7deg@1.74s, final 1.7deg, pitchRate 184.5deg/s / 900km/h AoA100@1.42s, peak 167.6deg@2.04s, final 2.5deg, pitchRate 215.4deg/s / 1100km/h AoA100@1.53s, peak 152.2deg@2.08s, final 2.4deg, pitchRate 221.7deg/s |

Data files: `tests/data/*.csv` and charts: `tests/charts/*.svg`.
