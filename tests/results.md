# Su-35S Physics Test Results

Generated: 2026-12-29T11:54:08.242Z

Passed: **20/20**

| # | Test | Result | Notes |
|---|---|---|---|
| 01-straight | پرواز مستقیم سرعت کم و بالا (10s هر کدام) | PASS | low: 577 km/h, dAlt -4 m, AoA 3.4° / high: 1047 km/h, dAlt -1 m, AoA 1.1° |
| 02-accel | شتاب‌گیری موتور عادی در برابر پس‌سوز (15s) | PASS | dry 813 km/h (36 kg) / AB 1007 km/h (181 kg), Mach 0.85 |
| 03-climb | اوج‌گیری و مصرف انرژی (15s، AB) | PASS | climb: +1092 m, 1005 km/h, fuel 199 kg / level AB: 1114 km/h |
| 04-turn | گردش افقی با سرعت‌های 150/220/300 m/s | PASS | 540 km/h: 19.0°/s, R 422 m, bank 86°, G 4.5–4.9, AoA max 28°, end 504 km/h / 792 km/h: 22.2°/s, R 394 m, bank 88°, G 6.4–8.7, AoA max 28°, end 550 km/h / 1080 km/h: 18.4°/s, R 827 m, bank 87°, G 9.0–9.2, AoA max 13°, end 958 km/h |
| 05-rolls | رول ۳۶۰° و سه رول پیوسته پشت‌سرهم | PASS | roll total 2544° / 360°@2.19s, 720°@4.09s, 1080°@6.02s / alt 3149 m, TAS 983 km/h |
| 06-loops | لوپ کامل و دو لوپ پیوسته | PASS | loop1 20.80s alt 3013m / loop2 40.90s alt 2995m / maxAoA 18.4°, maxG 8.4, minTAS 546 km/h |
| 07-stall | ورود به واماندگی و بازیابی | PASS | peak AoA 40.2° at 1.67s / recovered to 5.3°, TAS 357 km/h, alt 3044 m |
| 08-cobra | مانور کبرا با TVC و پس‌سوز | PASS | peak AoA 150.2° at 2.78s / time >=90°: 1.80s / end AoA 3.3°, TAS 546 km/h, alt +-9 m |
| 09-tvc | اثر TVC در سرعت پایین/بالا و گاز صفر | PASS | low 40.87→50.69°/s (+9.82, 24.0%) / high 41.37→44.87°/s (+3.50, 8.5%) / zero-gas delta 0.512°/s |
| 10-altitude | اثر ارتفاع بر عملکرد موتور (0 تا 15 km) | PASS | 0 km: 189.8 kN, rho 1.225 / 5 km: 123.1 kN, rho 0.736 / 10 km: 75.3 kN, rho 0.413 / 15 km: 39.6 kN, rho 0.194 |
| 11-weight | اثر وزن و سوخت بر مانورپذیری | PASS | heavy 28316 kg: roll 167.5°/s, pitch 51.9°/s / light 18316 kg: roll 181.0°/s, pitch 55.1°/s |
| 12-crosswind | پرواز با باد جانبی 30 m/s | PASS | wind: betaMax 8.5°, heading 355.1°, ground track 1.3° (diff 6.2°), drift 59 m / no wind drift 0.0 m |
| 13-lowfps | پایداری شبیه‌سازی در نرخ فریم پایین موبایل | PASS | 120 fps: alt 2564 m, TAS 881, roll 1397°, /q/ 1.000000 / 60 fps: alt 2564 m, TAS 881, roll 1397°, /q/ 1.000000 / 30 fps: alt 2564 m, TAS 881, roll 1397°, /q/ 1.000000 / 15 fps: alt 2564 m, TAS 881, roll 1397°, /q/ 1.000000 / 10 fps: alt 2564 m, TAS 881, roll 1397°, /q/ 1.000000 |
| 14-combined | ترکیب هم‌زمان رول + پیچ + یاو (Barrel/Combined) | PASS | roll 833°, pitch 133°, yaw 91.7° / alt 2905 m, TAS 792 km/h, AoA 6.7° |
| 15-maneuvers | Immelmann و Split-S (توالی ورودی‌های فیزیکی) | PASS | Immelmann: alt 4166 m, heading 177° (dot -1.00) / Split-S: alt 3673 m, heading 180° (dot -1.00) |
| 16-components | مدل آیرودینامیکی جزء‌به‌جزء (بال چپ/راست، بدنه، دم افقی/عمودی) | PASS | CL_L 0.702, CL_R -0.158, fus 0.136, htail -0.440, vtail CY -0.395 / sums: lift 0.580 vs CL 0.579, drag 0.052 vs CD 0.052 |
| 17-spin | ورود به Spin، ادامه در حالت خنثی و بازیابی با کنترل خلاف جهت | PASS | spin: maxAoA 66.5°, max yaw 36.4°/s, max roll 63.7°/s, alt loss 119 m / neutral 1.5s: yaw 31.8→39.1°/s, rotation 55.7° / recovery: rudder held 1.07s (yaw -0.3°/s then centred), reverse rotation 0.0°, final AoA 1.5°, yaw rate 3.7°/s |
| 18-mobile-perf | عملکرد موبایل: هزینهٔ CPU فیزیک و حلقهٔ 10 fps | PASS | 0.0043 ms/step, 233995 steps/s, 0.51 ms CPU per 1 s sim / 10 fps frame (12 substeps): 0.064 ms / heap Δ -0.68 MB (VM, not Galaxy A06) |
| 19-quaternion | پایداری Quaternion در چرخش‌های پیوسته و ترکیبی | PASS | norm dev 0.000000000, max step jump 1.65°, NaN: false, finite telemetry: true |
| 20-maneuver | مانور کبرا در حالت مانور (700/900/1100 km/h) | PASS | 700km/h peak 157.2deg@2.67s, final 3.4deg, pitchRate 149.7deg/s / 900km/h peak 93deg@3.02s, final 2.7deg, pitchRate 122.3deg/s / 1100km/h peak 28.7deg@2.58s, final 1.3deg, pitchRate 56.8deg/s |

Data files: `tests/data/*.csv` and charts: `tests/charts/*.svg`.
