# Su-35S Physics Test Results

Generated: 2026-12-27T12:05:11.293Z

Passed: **15/15**

| # | Test | Result | Notes |
|---|---|---|---|
| 01-straight | پرواز مستقیم سرعت کم و بالا (10s هر کدام) | PASS | low: 562 km/h, dAlt -4 m, AoA 3.6° / high: 1039 km/h, dAlt -1 m, AoA 1.1° |
| 02-accel | شتاب‌گیری موتور عادی در برابر پس‌سوز (15s) | PASS | dry 812 km/h (36 kg) / AB 1000 km/h (175 kg), Mach 0.85 |
| 03-climb | اوج‌گیری و مصرف انرژی (15s، AB) | PASS | climb: +1087 m, 1001 km/h, fuel 198 kg / level AB: 1113 km/h |
| 04-turn | گردش افقی با سرعت‌های 150/220/300 m/s | PASS | 540 km/h: bank 70°, turn 5.8°/s, R 1996 m, G 2.2 / 792 km/h: bank 70°, turn 4.3°/s, R 3609 m, G 2.2 / 1080 km/h: bank 70°, turn 3.7°/s, R 4684 m, G 2.2 |
| 05-rolls | رول ۳۶۰° و سه رول پیوسته پشت‌سرهم | PASS | roll total 1159° / 360°@4.34s, 720°@8.56s, 1080°@13.00s / alt 3158 m, TAS 980 km/h |
| 06-loops | لوپ کامل و دو لوپ پیوسته | PASS | loop1 21.73s alt 3017m / loop2 43.18s alt 2997m / maxAoA 18.7°, maxG 7.5, minTAS 517 km/h |
| 07-stall | ورود به واماندگی و بازیابی | PASS | peak AoA 40.0° at 2.42s / recovered to 6.9°, TAS 334 km/h, alt 3107 m |
| 08-cobra | مانور کبرا با TVC و پس‌سوز | PASS | peak AoA 114.4° at 4.83s / time >=90°: 1.97s / end AoA 7.8°, TAS 268 km/h, alt +560 m |
| 09-tvc | اثر TVC در سرعت پایین/بالا و گاز صفر | PASS | low 30.71→36.27°/s (+5.56, 18.1%) / high 29.19→31.35°/s (+2.16, 7.4%) / zero-gas delta 0.291°/s |
| 10-altitude | اثر ارتفاع بر عملکرد موتور (0 تا 15 km) | PASS | 0 km: 162.4 kN, rho 1.225 / 5 km: 105.4 kN, rho 0.736 / 10 km: 64.4 kN, rho 0.413 / 15 km: 33.9 kN, rho 0.194 |
| 11-weight | اثر وزن و سوخت بر مانورپذیری | PASS | heavy 28319 kg: roll 79.6°/s, pitch 38.4°/s / light 18319 kg: roll 85.9°/s, pitch 39.7°/s |
| 12-crosswind | پرواز با باد جانبی 30 m/s | PASS | wind: betaMax 8.5°, heading 354.2°, ground track 0.8° (diff 6.6°), drift 39 m / no wind drift 0.0 m |
| 13-lowfps | پایداری شبیه‌سازی در نرخ فریم پایین موبایل | PASS | 120 fps: alt 2538 m, TAS 863, roll 678°, /q/ 1.000000 / 60 fps: alt 2538 m, TAS 863, roll 678°, /q/ 1.000000 / 30 fps: alt 2538 m, TAS 863, roll 678°, /q/ 1.000000 / 15 fps: alt 2538 m, TAS 863, roll 678°, /q/ 1.000000 / 10 fps: alt 2538 m, TAS 863, roll 678°, /q/ 1.000000 |
| 14-combined | ترکیب هم‌زمان رول + پیچ + یاو (Barrel/Combined) | PASS | roll 414°, pitch 70°, yaw 65.2° / alt 2874 m, TAS 755 km/h, AoA 9.9° |
| 15-maneuvers | Immelmann و Split-S (توالی ورودی‌های فیزیکی) | PASS | Immelmann: alt 4172 m, heading 175° (dot -1.00) / Split-S: alt 3692 m, heading 180° (dot -1.00) |

Data files: `tests/data/*.csv` and charts: `tests/charts/*.svg`.
