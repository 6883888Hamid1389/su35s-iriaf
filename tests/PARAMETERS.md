# Su-35S Parameter Register

Requirement 14: values that are not public Su-35S data are marked **EST** and kept in
`CONST` in `sim/physics.js` so they can be tuned. Values marked **PUB** are rounded
public / manufacturer-level figures. This is **not** a proprietary War Thunder dataset.

| Parameter | Value | Tag | Source / confidence |
|---|---:|---|---|
| Empty-base mass used (`dryMass`) | 17,320 kg | PUB approx | Public Su-35 empty weight is often listed around 17.2–19 t depending on equipment; used as a tunable base. Medium confidence. |
| Internal fuel (`fuelMax`) | 11,500 kg | PUB approx | Public Su-35 figure ~11,500 kg. Medium confidence. |
| Wing area (`S`) | 62.0 m² | PUB | Widely published Su-27/35 family figure. High confidence. |
| Span (`b`) | 15.3 m | PUB | Widely published. High confidence. |
| MAC (`c`) | 5.0 m | EST | Approximate from planform. Low–medium confidence. |
| Inertia `Ixx/Iyy/Izz` | 70k / 250k / 320k kg·m² | EST | Generic twin-engine fighter estimates at 25 t; scaled linearly with mass. Low confidence. |
| Engine dry thrust (per engine) | 86 kN | PUB approx | AL-41F1S public dry rating ~86 kN. Medium confidence. |
| Engine afterburner thrust (per engine) | 142 kN | PUB approx | AL-41F1S public AB rating ~142 kN. Medium confidence. |
| Idle thrust | 7 kN | EST | Tunable. Low confidence. |
| Spool up/down time constants | 1.25 s / 2.1 s | EST | Tunable response lag. Low confidence. |
| Dry / AB SFC | 2.2e-5 / 5.8e-5 kg/(N·s) | EST | Typical fighter turbofan range. Low–medium confidence. |
| TVC max deflection / slew | 15° / 60°/s | EST | Su-35 TVC is public; exact limits are estimates. Low–medium confidence. |
| `Cm_de`, `Cm_q`, `Cm_alpha`, `Cm_post` | 1.30, -50, -0.45, -0.01 | EST | Tuned to give ~20°/s sustainable pitch, ~7–8 G loops, and a controllable Cobra with TVC. Low confidence. |
| `Cl_da`, `Cl_p`, `Cl_beta` | 0.36, -1.0, -0.09 | EST | Tuned to public Su-27/Su-35 roll rate: Su-27 manual max ~180°/s at ~700 km/h clean (quoted on DCS forum); model gives 184°/s peak at 755 km/h, 1500 m, 23 t (test 11: 159–172°/s at 0.5 s; test 05: 360° in 2.30 s, 3 rolls in 6.41 s). Low–medium confidence. |
| `Cn_dr`, `Cn_r`, `Cn_beta` | 0.09, -0.9, 0.32 | EST | Generic fighter weathercock/damping values. Low confidence. |
| `deltaMax`, surface rate | 25° / 2.4 s⁻¹ | EST | Actuator/limit estimate. Low confidence. |
| Lift curve `CL_T`, post-stall drag `CD_POST` | tables | EST | Generic fighter attached + post-stall shapes. Low confidence. |
| `CD0`, induced factor | 0.022, 0.105 | EST | Generic fighter estimate; tuned to ~L/D 10 subsonic. Low confidence. |
| Structural G warning | 10.5 G | EST | Display warning only; not a hard limiter. Low confidence. |
| Atmosphere | ISA 0–25 km | PUB | Standard atmosphere equations. High confidence. |
| Horizontal tail area / arm (`St`, `xTail`) | 14 m² / 5.5 m | EST | Component build-up geometry; tail lift capped at `hTailCLmax` 1.35. Low confidence. |
| Vertical tail area / arm (`Sv`, `xTail`) | 8 m² / 5.5 m | EST | Component build-up geometry; fin side force capped at `vTailCYmax` 1.30. Low confidence. |
| Wing reference point (`xWing`, y) | 0.15 m, ±b/4 | EST | Half-wing centroid used for panel forces and roll moment. Low confidence. |
| Vertical tail height (`zVtail`) | -0.9 m | EST | Above CG in body z-down axes. Low confidence. |
| Spin damping loss (`1 - 0.55·spinOver` yaw, `1 - 0.35·spinOver` roll) | spinOver=(AoA-30)/30 clamp 0..1 | EST | Post-stall autorotation model; scaled by sideslip asymmetry so symmetric Cobra stays clean. Low confidence. |
| Spin coupling terms | yaw 0.006·qSb, roll 0.004·qSb | EST | Autorotation feedback above 28° AoA with sideslip asymmetry. Low confidence. |

## Physics step
- Fixed 1/120 s. If the caller supplies a larger `dt` (low FPS), `FlightModel.step`
  divides it into up to 12 equal substeps. Test `13-lowfps` compares 120/60/30/15/10 fps.
- Orientation uses a quaternion (body → world) and integrates angular velocity with
  rigid-body Euler equations. No Euler-angle clamp exists anywhere.
- Body axes: x forward, y right, z down. World axes: x north, y east, z down.

## 3D page touch steering (`sim/3d/index.html`, `sim/pursuit.js`)
Control scheme copied from War Thunder Mobile (reference clip analysed frame by frame: 360×640, 30 fps,
11.7 s; white dot = cursor dragged by the finger, red ring = current flight direction, which chases
the dot and merges into it; the dot starts near the centre, stays put when released, and the view
rolls/follows the aircraft with the horizon level).
- The circle is a cursor: it is visible from the start **in the centre of the screen** (`stick = W/2, H/2`, `STICK_PAD = 30 px` margin).
- A tap (down + up, no movement) does **not** move the circle. Only dragging moves it: the circle moves by the finger's travel since the last pointer event (`stick += (dx, dy)`), clamped to the screen margin. The circle keeps its position after the finger lifts.
- Aim direction = the camera ray through the circle (`Vector3.unproject`), so the screen centre means straight ahead and the circle marks the point the fighter should fly to. Circle vs centre gives the steering vector `sx, sy ∈ [-1, 1]` (dead zone 0.05) shown as `steer`.
- Camera: chase camera. `camLook` follows the flight-path (velocity) direction with a first-order lag `CAM_FOLLOW_TAU = 0.45 s` (damped rotation, never passes through zero). The horizon stays level (`camUp` = world up projected) in normal flight and banked turns. There is no pitch limit: the camera looks along the flight path in any direction (climb, dive, vertical, loop, inverted). Near the vertical the horizon reference is undefined, so the camera up blends to the carried up vector (parallel transport of the previous `camUp`, blend at `|look.y|` 0.90→0.985, pitch ~64°→80°), keeping roll continuous through vertical passage (`CAM_ROLL_TAU = 0.35 s`, max re-levelling roll rate `CAM_ROLL_RATE = 1.6 rad/s` ≈ 92°/s). Camera sits at `plane − camLook·32 + camUp·8` and looks along `camLook`, so the aircraft appears in the lower part of the screen. While the circle is off-centre the fighter turns, the view follows, so the turn continues until the circle is dragged back to the centre; no auto-levelling when centred.
- Browser check of the full-attitude camera (cloud browser, 384×659, software WebGL, ~10–24 fps): pull circle to top edge → camera pitch rises 0→89.7° with the climb, `camUp` stays continuous (no flip, no NaN, max change 9.3°/frame at 10 fps = the 92°/s rate limit), aircraft stays lower-centre (screen y ≈ 417 of 659 at 77° camera pitch, screenshot `tests/3d-page-vertical.png`); hard right turn (circle to right edge, Instructor) → 79° bank, camera pitch ≈ 0°, horizon error ≤ 1.8°, `camUp ≈ (0, 1, 0)`; straight flight after release: `camUp = (0,1,0)`.
- Red ring (`#nosering`): screen projection of the current flight-path direction (2 km ahead point); it chases the white circle and hides when within 14 px of it. Clamped to the screen edge when pointing behind the camera.
- Fighter steering (`pursuitRates`): bank-to-turn pursuit. The controller rolls body-up toward the desired lift vector, commands pitch from the required load factor (AoA/load caps per mode) and feeds body rates to the physics FBW rate interface. Measured in a 60 Hz Node harness (camera + pursuit + physics): centre → straight flight (heading 0°, roll 0°, G 1.0); `sx=0.25` → steady 72° bank, 2.3 G, ~5°/s turn; `sx=1` → 80–85° bank, 3.6–5.5 G, 14–15°/s; `sx=-0.74` → left turn 13–14°/s; `sy=0.33` → climb, holds the new flight path when centred; return to centre → rolls wings level and flies straight. No NaNs, no oscillation.
- Mode limits (public Su-27/Su-35 figures: +9 G, sustained turn ~21–23°/s — DCS Su-27 ~21°/s at ~880 km/h, Flanker manual 22.5°/s sustained, 28.5°/s instantaneous; roll ~180°/s at ~700 km/h): sim 11.0 G / 30° AoA / 3.6 rad·s⁻¹ roll; realistic 9.0 G / 28° / 3.14 (180°/s); instructor 8.0 G / 25° / 2.8 (160°/s). No attitude or rotation limit; rotations stay unlimited. Auto Cobra still uses direct surface commands. Keyboard arrows / dpad draw the circle at the matching screen position while held.
- Pursuit gain `kTurn` (sim 5.0, realistic 5.0, instructor 3.8) is scaled by circle deflection `0.30 + 0.70·|stick|` so a circle at the screen edge commands the full load factor while small offsets stay gentle. Browser turn with the circle at the right edge, flight-path heading rate measured in simulation time (384×659, software WebGL, ~14 fps, start 200 m/s / 2000 m / full fuel 28.8 t): instructor 16.9°/s at 5.9 G (bank 85°, AoA 18°), sim 18.7°/s at 6.2 G (AoA 24°), realistic 18.0°/s at 6.1 G (AoA 22°), speed ~700 km/h (lift-limited: CL max 1.60 at 28.8 t gives ~6.5 G at 700 km/h). Circle 60 px off centre (sx 0.37) in instructor: 5.7°/s at 2.3 G, bank 71° (gentle, as before). Node model with 50% fuel (24.3 t), 1000 m, AB, 80° bank, 28° AoA: 21.7°/s peak (5.3 G) from 648 km/h, 24.5°/s (6.2 G) from 792 km/h, 27.2°/s (7.5 G) from 900 km/h, 28.8°/s (8.9 G) from 1008 km/h — instantaneous rates with speed loss, matching the manual's instantaneous 28.5°/s; TVC on adds ~0.3–0.4°/s.
- Roll rate in the browser (realistic mode, circle dragged to the left edge): peak 167°/s at ~730 km/h; physics test 11: 159–172°/s at 0.5 s.
- Screen shake fix: the camera is re-placed (`placeCamera()`) after the physics steps and the second `updatePlaneTransform()`, so camera and aircraft use the same aircraft position in a frame. Before, the camera sat at the previous frame's aircraft position while the aircraft was drawn at the new one, so the gap changed by speed × frame-time whenever the frame time changed. Measured straight flight in the browser: camera–aircraft distance constant 32.985 m and aircraft screen y constant −0.433 (NDC) across frames.
- Performance meter (`#perf`): displays FPS, average frame time (ms) and average physics step time (ms/step), updated twice per second. The physics step timer includes only `model.step` calls.
- Browser check (cloud browser, 384×659, software WebGL ~12 fps — not a Galaxy A06 figure): start circle at (192, 329.5); tap leaves it unchanged; 60 px drag → (252, 329.5), `sx=0.37`, bank 63.6°, 5.5°/s turn; drag to edge → `sx=1`, bank 79°, 3.6 G, ~9.5°/s at 220 m/s, view turns; after release the turn continues; drag back to centre → roll 0°, straight flight; keyboard ArrowRight works; mode cycle and Auto Cobra OK (peak AoA 111.7°); no JS errors. Screenshots: `tests/3d-page.png` (idle, circle centred), `tests/3d-page-touch.png` (circle at right edge, banked turn, red ring chasing).

## Component aerodynamics (`sim/physics.js`)
Five components are computed every substep: **left wing, right wing, fuselage, horizontal tail, vertical tail**.
Each component has local flow (global air-relative velocity plus body-rate induced velocity), a local
lift/drag/side-force coefficient, a position `r`, and a moment `r × F`.
- Left/right wings: half-wing lift, aileron differential (±`dAil`), local-alpha roll damping, induced/parasitic drag.
- Fuselage: lift share, side force (beta/rudder), drag.
- Horizontal tail: lift from alpha/elevator with tail-stall cap; produces pitch moment at `x = -xTail`.
- Vertical tail: side force from beta/rudder with fin-stall cap; produces yaw moment at `x = -xTail`.
- The remaining stability-derivative moment (interference/downwash/panel effects) is applied as a residual so the total tuned moment stays consistent. `model.comp` exposes the per-component coefficients, forces, moments and residual.
- Tests 16, 17 and 18 verify the component sums, spin entry/sustain/recovery, and CPU budget respectively.
