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
| Afterburner throttle / spool thresholds (`abThrottle`, `abSpool`) | 0.80 / 0.75 | EST | Afterburner lights above 80% throttle (`abBlend` 0 at 0.80, 0.10 at 0.85, 0.30 at 0.90, 1.0 at 1.0) once the engine is spooled; changed from 0.88 / 0.85 on request. Low confidence. |
| `Cm_de`, `Cm_q`, `Cm_alpha`, `Cm_post` | 1.30, -50, -0.45, -0.01 | EST | Tuned to give ~20°/s sustainable pitch, ~7–8 G loops, and a controllable Cobra with TVC. Low confidence. |
| `Cl_da`, `Cl_p`, `Cl_beta` | 0.36, -1.0, -0.09 | EST | Tuned to public Su-27/Su-35 roll rate: Su-27 manual max ~180°/s at ~700 km/h clean (quoted on DCS forum); model gives 184°/s peak at 755 km/h, 1500 m, 23 t (test 11: 159–172°/s at 0.5 s; test 05: 360° in 2.30 s, 3 rolls in 6.41 s). Low–medium confidence. |
| `Cn_dr`, `Cn_r`, `Cn_beta` | 0.09, -0.9, 0.32 | EST | Generic fighter weathercock/damping values. Low confidence. |
| `deltaMax`, surface rate | 25° / 2.4 s⁻¹ | EST | Actuator/limit estimate. Low confidence. |
| Lift curve `CL_T`, post-stall drag `CD_POST` | tables | EST | Attached 0–15° unchanged; LERX/vortex lift raises the clean peak to **1.90 at 30°** (1.74 at 25°, 1.50 at 20°, 1.46 at 40°), tuned to public Su-27/35 turn figures (sustained ~22–23°/s, instantaneous ~28°/s). Low–medium confidence. |
| `CD0`, induced factor | 0.022, 0.088 | EST | Generic fighter estimate with LERX vortex lift (effective Oswald ~0.95); L/D max ~11 subsonic. Low confidence. |
| Vertical-tail blanking in stall/spin (`finBlank`) | `clamp((50−AoA)/30, 0.15, 1)` | EST | Weathercock `Cn_beta·beta` and yaw damping `Cn_r` fade in stall/spin so a developed spin persists with neutral controls and recovers cleanly with rudder. Low confidence. |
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
- Fighter steering (`pursuitRates`): bank-to-turn pursuit. The controller rolls body-up toward the desired lift vector, commands pitch from the required load factor (AoA/load caps per mode) and feeds body rates to the physics FBW rate interface. Pitch-rate feed-forward adds the flight-path rotation rate of the **actual current lift** (`aNet = lift − gravity component it cancels`, `qFF = body pitch part of (v̂ × aNet)/V`) to the proportional alpha loop. Before this, the pure P alpha loop lost about 5–7° of AoA while the flight path was curving (turn-rate droop: instructor reached only 18° of 25° AoA, realistic 22° of 28°); now AoA settles at the mode cap and the turn reaches the real lift/load limit. The 3D page starts at 100% throttle (afterburner, HUD slider 100) and at 60% internal fuel (`START_FUEL` = 6,900 kg → 24.2 t, close to normal take-off weight; full ferry tanks 28.8 t made it sluggish). Sustained high-G turns need AB; 70% dry throttle still bleeds speed in a full turn.
- Mode limits (public Su-27/Su-35 figures: +9 G, sustained turn ~21–23°/s — DCS Su-27 ~21°/s at ~880 km/h, Flanker manual 22.5°/s sustained, 28.5°/s instantaneous; roll ~180°/s at ~700 km/h): sim 15 G / 30° AoA / 3.6 rad·s⁻¹ roll; realistic 12 G / 28° / 3.1; instructor 10 G / 26° / 2.8. No attitude or rotation limit; rotations stay unlimited. Auto Cobra still uses direct surface commands. Keyboard arrows / dpad move the circle while held.
- 3D page aiming: the circle is the **flight-path** aim direction (`cfg.nose = false`), not the nose direction. The controller turns the velocity vector onto it and the red ring (nose) chases the circle. Nose-aim (`nose: true`) needed an AoA rotation that swings with bank; with hard turns that fed back into a full-roll oscillation, which earlier forced very low gains (kTurn 0.6–0.8, 1.2–1.5 G only). With flight-path aim the same controller is stable at full gain: it rolls to ~90° bank, pulls 5–7 G in instructor and returns to wings level (roll 0°) after every turn.
- Pursuit gains (after the fix): kTurn sim 3.4 / realistic 3.0 / instructor 2.6 with `rateCmd = kTurn·angle − kDamp·current turn rate` (kDamp 0.5, converges without overshoot); kRoll 4.6/4.3/4.0 with roll-rate damping 2.5; kPitch 3.0/2.7/2.4. The aim lock (`aim.p = velocity`) only triggers when the flight path is within 2° of the target and the finger is not dragging (250 ms guard), so slow drags are never snapped back.
- Node simulation of the 3D page control loop (200 m/s, 2000 m, 60% fuel, AB, instructor limits, fixed aim 3°/8°/15°/25° off the flight path, lock at 2°): 205 m/s: aim 15° → align 1.7 s (bank 92°, 5.1 G); aim 25° → 2.1 s (bank 90°, 7.1 G); final bank 0°, heading overshoot ≤ 1°. At 300 m/s: 5.2 G / 5.4 G; realistic 5.8 / 7.8 G; sim 6.3 / 8.0 G (10.5 G at 300 m/s). Before the fix (kTurn 0.6–0.8) the same cases gave only 1.2–2.3 G and took more than 8 s.
- Test 04 (same pursuit controller, 7000 kg fuel = 24.3 t, 3000 m, AB, 9 G / 28° realistic limits, continuous 20° target, 4–14 s): 540 km/h → **19.1°/s** (4.5–4.9 G, alpha 28°, radius ~422 m); 792 km/h → **22.4°/s** (6.5–8.6 G, alpha 28°, radius ~394 m, speed bleeds to 556 km/h); 1080 km/h → **18.4°/s** (9.0–9.2 G at 12° AoA, radius ~833 m). AoA stays at the mode cap, no overshoot.
- Turn / spin balance: the new peak CL 1.90 and induced factor 0.088 raise the maximum lift-limited load at 700 km/h / 28.8 t from ~6.5 G to ~7.9 G (at 24.2 t: ~22–23°/s at ~680 km/h, ~19°/s sustained at 560–600 km/h). Spin test 17: max AoA 40.6°, max yaw 38.6°/s, max roll 64.8°/s, altitude loss 127 m; neutral 1.5 s keeps rotating (yaw 36.8→9.9°/s, 48.1° rotation). Recovery now follows the real procedure: neutral ailerons, stick forward, full opposite rudder only until yaw rate reaches zero (0.21 s here), then rudder centred. Reverse rotation 14.3°, final AoA 0.2°, final yaw rate −3.0°/s. The old script held full opposite rudder for 3.5 s after rotation stopped, which yawed the aircraft back 66° at up to −38°/s — that was the excess recovery rotation, not a spin-model failure. Fin blanking (`finBlank`) also keeps the spin turning during the neutral phase instead of weathercocking the nose back immediately.
- Roll rate in the browser (realistic mode, circle dragged to the left edge): peak 167°/s at ~730 km/h; physics test 11: 159–172°/s at 0.5 s.
- Screen shake fix: the camera is re-placed (`placeCamera()`) after the physics steps and the second `updatePlaneTransform()`, so camera and aircraft use the same aircraft position in a frame. Before, the camera sat at the previous frame's aircraft position while the aircraft was drawn at the new one, so the gap changed by speed × frame-time whenever the frame time changed. Measured straight flight in the browser: camera–aircraft distance constant 32.985 m and aircraft screen y constant −0.433 (NDC) across frames.
- Performance meter (`#perf`): displays FPS, average frame time (ms) and average physics step time (ms/step), updated twice per second. The physics step timer includes only `model.step` calls.
- TVC nozzle animation: the reference GLB has one airframe mesh (no nozzle nodes), so the 3D page rotates the nozzle vertices of that mesh around each engine gimbal (pivot `(±1.19, −0.155, −5.40)` m, 2,596 / 2,597 vertices selected from the geometry). Angle comes from the physics nozzle state (`model.nozzle`: pitch `pL/pR`, yaw `yL/yR`, up to 15°, 60°/s slew, zero when TVC is off); rotation `R = Ry(a)·Rx(p)` with `sin a = sin(y)/cos(p)` matches the thrust vector used in `physics.js` (pitch > 0 tilts the jet up, nose-up TVC). The afterburner flame anchors use the same rotation, so flames follow the nozzle. Only the nozzle vertices are rewritten and only while an angle changes. Browser check (cloud, 384×659): TVC on + pull-up 8 G → nozzle pitch 14.5°, max vertex travel 0.206 m; plus yaw (`E`) → yaw 15°, pitch 12.5°/8.1° (differential), travel 0.27 m; TVC off → 0° and travel 0.000 m.
- Afterburner flame: two additive plumes per engine (outer orange, inner blue-white) + an additive glow sprite at the nozzle exit, length/brightness scaled by per-engine `abL`/`abR` (new in `telemetry()`) with flicker. Visible only when AB blend > 0.02. HUD `AB` and the button reflect the same state. Browser check: 100% throttle → `ab 0.97`, flames on; 75% → AB off, flames hidden; 85% → `ab 0.10`, flames on, HUD «روشن».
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
