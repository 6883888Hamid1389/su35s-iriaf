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
| `Cl_da`, `Cl_p`, `Cl_beta` | 0.18, -1.0, -0.09 | EST | Tuned to give ~80–90°/s roll. Low confidence. |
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
- The touch circle is a movable pointer (not a fixed centre stick). Touch anywhere on the canvas: the circle appears under the finger and follows it. Circle position vs screen centre gives the steering vector (centre = straight, screen edge = full deflection).
- Camera (not locked to aircraft attitude): slow pan whose angular rate is proportional to deflection: yaw 0.14 rad/s, pitch 0.26 rad/s at full deflection (~8°/s, ~15°/s). When the circle is held at the screen edge the view keeps turning along that direction. Release stops the camera pan.
- Fighter steering (`pursuitRates`): bank-to-turn pursuit. Target direction = camera look direction turned by steer offsets (38° yaw, 32° pitch at screen edge). The controller rolls body-up toward the desired lift vector, then commands pitch from the required load factor (AoA/load caps per mode) and feeds body rates to the physics FBW rate interface.
- Mode limits: sim 11.5 G / 30° AoA / 3.4 rad·s⁻¹ roll; realistic 9.5 G / 27° / 2.6; instructor 7.0 G / 24° / 1.8. No attitude or rotation limit; rotations stay unlimited. Auto Cobra still uses direct surface commands.
- Performance meter (`#perf`): displays FPS, average frame time (ms) and average physics step time (ms/step), updated twice per second. The physics step timer includes only `model.step` calls.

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
