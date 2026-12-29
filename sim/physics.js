// 6-DOF rigid-body flight physics for Su-35S.
// Body axes: x = forward, y = right, z = down. World: x = north, y = east, z = down.
// Quaternion q maps body -> world (Hamilton, [w,x,y,z]).  No Euler angle limits are used.
//
// Engineering note (requirement 14): values marked [EST] are tuned estimates because a
// public, exact Su-35S aero dataset is not available.  They are kept in CONST so they can
// be changed without touching the solver.  Values marked [PUB] are rounded public figures.

export function clamp(x, a, b) { return x < a ? a : (x > b ? b : x); }
export function lerp(a, b, t) { return a + (b - a) * t; }
function smoothstep(a, b, x) { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); }

function qmul(a, b) {
  const [aw, ax, ay, az] = a, [bw, bx, by, bz] = b;
  return [
    aw * bw - ax * bx - ay * by - az * bz,
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
  ];
}
function qconj(q) { return [q[0], -q[1], -q[2], -q[3]]; }
function qnorm(q) {
  const n = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}
export function qrot(q, v) {
  const p = qmul(qmul(q, [0, v[0], v[1], v[2]]), qconj(q));
  return [p[1], p[2], p[3]];
}
export function qrotInv(q, v) { return qrot(qconj(q), v); }

function cross(a, b) {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}
function dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
function vlen(a) { return Math.hypot(a[0], a[1], a[2]); }
function vnorm(a) { const l = vlen(a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; }

function table(xs, ys, x) {
  if (x <= xs[0]) return ys[0];
  const n = xs.length;
  if (x >= xs[n - 1]) return ys[n - 1];
  for (let i = 1; i < n; i++) {
    if (x <= xs[i]) {
      const t = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
      return lerp(ys[i - 1], ys[i], t);
    }
  }
  return ys[n - 1];
}

// --- Aerodynamic tables (body-axis alpha, degrees) ---------------------------------
// Attached-flow + post-stall lift curve.  Odd in alpha. [EST, generic fighter]
const A_DEG = [0, 5, 10, 15, 20, 25, 30, 32, 35, 40, 45, 50, 60, 70, 80, 90, 100, 110, 120, 135, 150, 160, 170, 180];
// LERX/vortex lift raises the clean peak to ~1.90 at 30 deg (Su-27/35 class,
// tuned to public sustained turn ~22-23 deg/s and instantaneous ~28 deg/s).
const CL_T = [0.00, 0.47, 0.92, 1.24, 1.50, 1.74, 1.90, 1.55, 1.10, 0.82, 0.62, 0.48, 0.34, 0.22, 0.11, 0.00, -0.34, -0.64, -0.87, -1.00, -0.87, -0.64, -0.34, 0.00];
// Extra separated-flow drag after stall (added to CD0 + induced + wave drag).
const CD_POST = [0, 0, 0, 0, 0, 0.012, 0.05, 0.10, 0.18, 0.30, 0.41, 0.49, 0.65, 0.80, 0.90, 0.94, 0.90, 0.80, 0.65, 0.40, 0.22, 0.12, 0.05, 0.025];

// --- ISA standard atmosphere (0..25 km) --------------------------------------------
function isaAt(alt) {
  const T0 = 288.15, L = 0.0065, g = 9.81, R = 287.05;
  const h = clamp(alt, 0, 25000);
  let T, p;
  if (h <= 11000) {
    T = T0 - L * h;
    p = 101325 * Math.pow(T / T0, g / (L * R));
  } else {
    const T11 = T0 - L * 11000;
    const p11 = 101325 * Math.pow(T11 / T0, g / (L * R));
    T = 216.65;
    p = p11 * Math.exp(-g * (h - 11000) / (R * T));
  }
  const rho = p / (R * T);
  const a = Math.sqrt(1.4 * R * T);
  return { rho, a, T, p };
}

export const CONST = {
  g: 9.81,
  // Mass / geometry
  dryMass: 17320,        // [PUB approx] empty-ish operating mass used as dry base (kg); adjustable
  fuelMax: 11500,        // [PUB approx] internal fuel (kg)
  S: 62.0,               // [PUB] wing area (m2)
  c: 5.0,                // [EST] mean aerodynamic chord (m)
  b: 15.3,               // [PUB] span (m)
  Ixx: 70000,            // [EST] roll inertia at 25 t (kg m2)
  Iyy: 250000,           // [EST] pitch inertia at 25 t
  Izz: 320000,           // [EST] yaw inertia at 25 t
  massRef: 25000,        // inertia reference mass (kg)
  xEng: 4.2,             // [EST] nozzle distance behind CG (m)
  yEng: 1.05,            // [EST] lateral engine offset from CG (m)
  // Component build-up geometry [EST]
  St: 14.0,              // horizontal tail area (m2)
  Sv: 8.0,               // vertical tail area (m2)
  xTail: 5.5,            // tail aerodynamic centre behind CG (m)
  xWing: 0.15,           // wing aerodynamic centre vs CG (m)
  zVtail: -0.9,          // vertical tail centre above CG (m, body z down)
  hTailCLmax: 1.35,      // tail lift coefficient cap
  vTailCYmax: 1.30,      // fin side-force coefficient cap

  // Two AL-41F1S engines (values are PER ENGINE)
  TmaxDry: 86000,        // [PUB approx] 86 kN dry, per engine
  TmaxAB: 142000,        // [PUB approx] 142 kN afterburner, per engine
  Tidle: 7000,           // [EST] idle thrust per engine (N)
  spoolUpTau: 1.25,      // [EST] spool-up time constant (s)
  spoolDownTau: 2.1,     // [EST] spool-down time constant (s)
  abThrottle: 0.80,      // [EST] throttle threshold for afterburner (lights above 80% throttle)
  abSpool: 0.75,         // [EST] spool threshold for afterburner
  sfcDry: 2.2e-5,        // [EST] kg/(N s), ~0.78 lb/lbf/hr
  sfcAB: 5.8e-5,         // [EST] kg/(N s), ~2.05 lb/lbf/hr
  idleRpm: 60,           // [EST] N2 % at idle
  maxNozzle: 20 * Math.PI / 180, // [EST] max TVC deflection
  nozzleRate: 60 * Math.PI / 180, // [EST] nozzle slew rate

  // Aerodynamic coefficients [EST, generic fighter / tuned]
  CD0: 0.022,
  kInduced: 0.088,       // 1/(pi*AR*e), AR~3.78, e~0.95 (LERX vortex lift raises effective Oswald)
  alphaStallDeg: 32,
  alphaCritDeg: 28,
  Cm_alpha: -0.45,
  // Deep-stall nose-down moment [EST]: stops the Cobra nose near 110-120 deg AoA
  // instead of letting it rotate over the top.
  Cm_post: -0.10,
  Cm0: 0.020,            // small positive zero-alpha moment (trim near ~2.5 deg)
  // Pitch authority: base value for low speed / spin; Cm_deHigh blends in above
  // ~430-660 km/h so a held manual pull still reaches 110+ deg AoA at 700-1100 km/h.
  // Kept moderate so the nose rises gradually (~50-80 deg/s) instead of snapping up.
  Cm_de: 1.30,
  Cm_deHigh: 1.8,
  Cm_q: -32,
  // Strong pitch damping is kept in deep stall [EST] so the nose does not overshoot
  // past ~110-120 deg AoA into a backflip after the stall break.
  Cm_qDeep: -34,
  Cl_da: 0.36,           // aileron roll authority: tuned to Su-27/35 manual max roll rate ~180°/s at ~700 km/h clean
  Cl_p: -1.0,
  Cl_beta: -0.09,
  Cl_r: 0.02,
  Cn_dr: 0.090,
  Cn_r: -1.8,
  Cn_beta: 0.32,
  Cn_p: -0.03,
  Cy_beta: -0.35,
  Cy_rudder: 0.10,
  deltaMax: 25 * Math.PI / 180, // max control surface deflection (rad)
  surfRate: 2.4,         // [EST] command units per second (actuator lag)

  // Fly-by-wire rate tracking (used only when inp.rates is supplied)
  fcsGain: 16,

  // Flight envelope / effects
  gLimit: 10.5,          // [EST] soft warning threshold (display only; not a hard limiter)
  groundRoll: 0.30,      // [EST] wheel rolling deceleration on paved ground (m/s2, ~mu 0.03)
  fuelSFC: 1.1e-5,       // legacy compatibility (not used)
  mass: 25000,           // compat (runtime mass is this.mass)
};

export class FlightModel {
  constructor() { this.env = { wind: [0, 0, 0], turbulence: 0 }; this.groundAlt = 0; this.reset(); }

  // Optional environment controls (tests / UI)
  setEnvironment(env) {
    if (!env) return;
    if (env.wind) this.env.wind = [env.wind[0] || 0, env.wind[1] || 0, env.wind[2] || 0];
    if (env.turbulence !== undefined) this.env.turbulence = clamp(env.turbulence, 0, 1);
  }
  setFuel(kg) {
    this.fuel = clamp(kg, 0, CONST.fuelMax);
    this.mass = CONST.dryMass + this.fuel;
    this.fuelL = this.fuel * 0.5; this.fuelR = this.fuel * 0.5;
  }
  setEngineFailure(side, failed) {
    if (side === 'L') this.failL = !!failed;
    if (side === 'R') this.failR = !!failed;
  }

  // Parked on the runway: zero speed, throttle at idle, wheels on the ground at `alt`
  // (landing-gear height above the ground plane).  Used by the 3D airbase start.
  groundPark(alt = 0, fuel = CONST.fuelMax) {
    this.groundAlt = clamp(alt, 0, 20);
    this.reset();
    this.pos = [0, 0, -this.groundAlt];
    this.vel = [0, 0, 0];
    this.throttle = 0;
    this.time = 0;
    this.engineL = { spool: 0, ab: 0, thrust: CONST.Tidle, rpm: CONST.idleRpm, sfc: CONST.sfcDry };
    this.engineR = { spool: 0, ab: 0, thrust: CONST.Tidle, rpm: CONST.idleRpm, sfc: CONST.sfcDry };
    this.onGround = true;
    this.setFuel(fuel);
  }

  reset() {
    this.pos = [0, 0, -(2000 + (this.groundAlt || 0))];
    this.vel = [200, 0, 0];
    this.q = [1, 0, 0, 0];
    this.omega = [0, 0, 0];
    this.throttle = 0.7;
    this.tvcOn = false;
    this.time = 0;
    this.groundImpact = 0;   // downward speed (m/s) at the last ground contact, for landing damage
    this.buffet = 0;
    this.fuel = CONST.fuelMax;
    this.fuelL = this.fuel * 0.5; this.fuelR = this.fuel * 0.5;
    this.mass = CONST.dryMass + this.fuel;
    this.engineL = { spool: 0.7, ab: 0, thrust: CONST.Tidle, rpm: 76, sfc: CONST.sfcDry };
    this.engineR = { spool: 0.7, ab: 0, thrust: CONST.Tidle, rpm: 76, sfc: CONST.sfcDry };
    this.failL = false; this.failR = false;
    this.nozzle = { pL: 0, pR: 0, yL: 0, yR: 0 };
    this.surfPitch = 0; this.surfRoll = 0; this.surfYaw = 0;
    this.rollAccum = 0; this.pitchAccum = 0; this.yawAccum = 0;
    this.comp = null;
    this.tbl = { alpha: 0, beta: 0, V: 0, qbar: 0, CL: 0, CD: 0, CY: 0, thrust: 0, mach: 0, gLoad: 1, ias: 0, vs: 0, wind: [0, 0, 0], ge: 1 };
  }

  // Fixed-step entry point: internal substepping keeps integration stable at low FPS.
  step(dt, inp) {
    if (!(dt > 0)) return;
    dt = Math.min(dt, 0.25);
    const maxStep = 1 / 120;
    const n = Math.min(12, Math.max(1, Math.ceil(dt / maxStep)));
    const h = dt / n;
    for (let i = 0; i < n; i++) this._substep(h, inp || {});
  }

  _substep(dt, inp) {
    const C = CONST, g = C.g;
    const q = this.q;
    const gAlt = this.groundAlt || 0;
    const alt = Math.max(0, -this.pos[2] - gAlt);
    const atmo = isaAt(alt);
    const rho = atmo.rho, aSound = atmo.a;

    // --- Wind + gust (world axes, m/s) ---
    const wBase = this.env.wind;
    let gustX = 0, gustY = 0, gustZ = 0;
    if (this.env.turbulence > 0) {
      const tu = this.env.turbulence;
      const t = this.time;
      gustX = tu * (2.5 * Math.sin(t * 0.7 + 0.3) + 1.4 * Math.sin(t * 2.3 + 1.1));
      gustY = tu * (3.0 * Math.sin(t * 0.5 + 2.0) + 1.8 * Math.sin(t * 1.9 + 0.4));
      gustZ = tu * (1.2 * Math.sin(t * 0.9 + 1.7) + 0.7 * Math.sin(t * 2.7));
    }
    const wind = [wBase[0] + gustX, wBase[1] + gustY, wBase[2] + gustZ];

    // Air-relative velocity in body axes
    const vb = qrotInv(q, [this.vel[0] - wind[0], this.vel[1] - wind[1], this.vel[2] - wind[2]]);
    const V = vlen(vb);
    const alpha = V > 1 ? Math.atan2(vb[2], vb[0]) : 0;
    let beta = V > 1 ? Math.asin(clamp(vb[1] / V, -1, 1)) : 0;
    const alphaDeg = Math.abs(alpha) * 180 / Math.PI;
    const mach = aSound > 1 ? V / aSound : 0;
    const qbar = 0.5 * rho * V * V;
    const qS = qbar * C.S;
    const qSc = qS * C.c;
    const qSb = qS * C.b;
    // Elevator authority grows at high speed (EST tuning for manual high-AoA entry).
    const cmdeEff = C.Cm_de + (C.Cm_deHigh - C.Cm_de) * smoothstep(120, 185, V);
    const vhat = V > 1 ? [vb[0] / V, vb[1] / V, vb[2] / V] : [1, 0, 0];
    const ph = this.omega[0], qh = this.omega[1], rh = this.omega[2];

    // --- Lift / drag / side-force coefficients ---
    const sgn = alpha >= 0 ? 1 : -1;
    const CmqEff = C.Cm_q + ((C.Cm_qDeep !== undefined ? C.Cm_qDeep : C.Cm_q) - C.Cm_q) * clamp((alphaDeg - 30) / 25, 0, 1);
    const CLtab = sgn * table(A_DEG, CL_T, alphaDeg);
    const CDpost = table(A_DEG, CD_POST, alphaDeg);
    const machCl = 1 - 0.12 * smoothstep(0.75, 1.25, mach);
    const geH = alt < C.b ? 1 + 0.28 * (1 - alt / C.b) : 1; // ground effect on lift
    const CL = CLtab * machCl * geH;
    // CD0 + induced + post-stall + compressibility wave drag
    const cd0m = C.CD0 * (1 + 0.35 * smoothstep(0.70, 0.95, mach)) + 0.0006 * Math.max(mach - 1.35, 0) ** 2;
    const wave = 0.045 * Math.exp(-Math.pow((mach - 1.0) / 0.11, 2));
    const geInd = 1 - 0.22 * (geH - 1) / 0.28; // ground reduces induced drag
    const CDind = C.kInduced * CLtab * CLtab * geInd;
    const CD = cd0m + CDind + CDpost + wave;
    const CY = C.Cy_beta * beta + C.Cy_rudder * (inp.yaw || 0);

    // Lift acts perpendicular to air-relative velocity, in the body x-z symmetry plane
    let liftDir = cross(vhat, [0, 1, 0]);
    liftDir = vnorm([-liftDir[0], -liftDir[1], -liftDir[2]]);
    if (!isFinite(liftDir[0])) liftDir = [0, 0, -1];

    // --- Engines (two independent AL-41F1S models) ---
    const thrIn = clamp(inp.throttle !== undefined ? inp.throttle : this.throttle, 0, 1);
    this.throttle = thrIn;
    const thrL = inp.throttleL !== undefined ? clamp(inp.throttleL, 0, 1) : thrIn;
    const thrR = inp.throttleR !== undefined ? clamp(inp.throttleR, 0, 1) : thrIn;
    const sigma = Math.pow(rho / 1.225, 0.85); // thrust lapse with density
    const speedFactor = 1 - 0.20 * clamp((V - 260) / 260, 0, 1); // net thrust lapse with speed
    const fuelOK = this.fuel > 0;
    const engL = this._engineStep(this.engineL, thrL, dt, sigma, speedFactor, fuelOK, this.failL);
    const engR = this._engineStep(this.engineR, thrR, dt, sigma, speedFactor, fuelOK, this.failR);
    const TL = engL.thrust, TR = engR.thrust, T = TL + TR;
    // fuel burn (kg)
    const burn = (engL.thrust * engL.sfc + engR.thrust * engR.sfc) * dt;
    this.fuel = Math.max(0, this.fuel - burn);
    this.fuelL = Math.max(0, this.fuelL - burn * 0.5);
    this.fuelR = Math.max(0, this.fuelR - burn * 0.5);
    this.mass = C.dryMass + this.fuel;
    const abLevel = 0.5 * (engL.ab + engR.ab);

    // --- Control inputs: direct surface command OR FBW rate command ---
    let pitch, roll, yaw;
    if (inp.rates) {
      const rt = inp.rates;
      const effBase = clamp((150 - alphaDeg) / 100, 0.30, 1);
      const dampEff = clamp((120 - alphaDeg) / 85, 0.35, 1);
      const auth = V <= 170 ? 1 : Math.max(0.5, Math.pow(170 / Math.max(V, 1), 1.2));
      const machAuth = mach < 0.8 ? 1 : (mach > 1.25 ? 0.75 : 1 + 0.12 * Math.sin((mach - 0.8) / 0.45 * Math.PI));
      const eff = effBase * auth * machAuth;
      // Vertical tail is blanked in stall/spin: weathercock stability and yaw damping fade.
      const finBlank = clamp((50 - alphaDeg) / 30, 0.15, 1);
      const K = C.fcsGain;

      const CmBase = C.Cm0 + (alphaDeg <= C.alphaStallDeg
        ? C.Cm_alpha * alpha
        : sgn * (C.Cm_alpha * C.alphaStallDeg * Math.PI / 180 + C.Cm_post * (Math.abs(alpha) - C.alphaStallDeg * Math.PI / 180)));
      const qScale = C.c / (2 * Math.max(V, 10));
      const yScale = C.b / (2 * Math.max(V, 10));
      const dP = qSc * cmdeEff * eff * C.deltaMax;
      const dR = qSb * C.Cl_da * eff * C.deltaMax;
      const dY = qSb * C.Cn_dr * eff * C.deltaMax;
      if (dP > 10) {
        const base = qSc * (CmBase + CmqEff * dampEff * qh * qScale);
        pitch = clamp((C.Iyy * this.mass / C.massRef * K * ((rt.pitch || 0) - qh) - base) / dP, -1, 1);
      } else pitch = 0;
      if (dR > 10) {
        const base = qSb * (C.Cl_beta * beta + C.Cl_p * dampEff * ph * yScale + C.Cl_r * dampEff * rh * yScale);
        roll = clamp((C.Ixx * this.mass / C.massRef * K * ((rt.roll || 0) - ph) - base) / dR, -1, 1);
      } else roll = 0;
      if (dY > 10) {
        const base = qSb * (C.Cn_beta * beta * finBlank + C.Cn_r * dampEff * finBlank * rh * yScale + C.Cn_p * dampEff * ph * yScale);
        yaw = clamp((C.Izz * this.mass / C.massRef * K * ((rt.yaw || 0) - rh) - base) / dY, -1, 1);
      } else yaw = 0;
    } else {
      pitch = clamp(inp.pitch || 0, -1, 1);
      roll = clamp(inp.roll || 0, -1, 1);
      yaw = clamp(inp.yaw || 0, -1, 1);
    }

    // Actuator lag
    const sr = C.surfRate;
    this.surfPitch += clamp(pitch - this.surfPitch, -sr * dt, sr * dt);
    this.surfRoll += clamp(roll - this.surfRoll, -sr * dt, sr * dt);
    this.surfYaw += clamp(yaw - this.surfYaw, -sr * dt, sr * dt);
    pitch = this.surfPitch; roll = this.surfRoll; yaw = this.surfYaw;

    // --- Control surface effectiveness (speed, Mach, alpha) ---
    const effBase = clamp((150 - alphaDeg) / 100, 0.30, 1);
    const dampEff = clamp((120 - alphaDeg) / 85, 0.35, 1);
    const auth = V <= 170 ? 1 : Math.max(0.5, Math.pow(170 / Math.max(V, 1), 1.2));
    const machAuth = mach < 0.8 ? 1 : (mach > 1.25 ? 0.75 : 1 + 0.12 * Math.sin((mach - 0.8) / 0.45 * Math.PI));
    const eff = effBase * auth * machAuth;
    const finBlank = clamp((50 - alphaDeg) / 30, 0.15, 1);
    const qScale = C.c / (2 * Math.max(V, 10));
    const yScale = C.b / (2 * Math.max(V, 10));

    // --- Component aerodynamic build-up -------------------------------------------
    // Components: left wing, right wing, fuselage, horizontal tail, vertical tail.
    // Each component sees the local flow (global + body-rate induced velocity), produces
    // its own lift/drag/side force, and its moment is r x F.  The remaining stability-
    // derivative moment (e.g. fuselage/panel interference and downwash not resolved by the
    // 5 panel forces) is applied as a residual so the tuned total moments stay unchanged.
    const spinOver = clamp((alphaDeg - 30) / 30, 0, 1); // post-stall spin region
    const CmBase = C.Cm0 + (alphaDeg <= C.alphaStallDeg
      ? C.Cm_alpha * alpha
      : sgn * (C.Cm_alpha * C.alphaStallDeg * Math.PI / 180 + C.Cm_post * (Math.abs(alpha) - C.alphaStallDeg * Math.PI / 180)));
    const Cm = CmBase + cmdeEff * pitch * eff * C.deltaMax + CmqEff * dampEff * qh * qScale;
    const Cl = C.Cl_beta * beta + C.Cl_da * roll * eff * C.deltaMax + C.Cl_p * dampEff * (1 - 0.35 * spinOver) * ph * yScale + C.Cl_r * dampEff * rh * yScale;
    const Cn = C.Cn_beta * beta * finBlank + C.Cn_dr * yaw * eff * C.deltaMax + C.Cn_r * dampEff * (1 - 0.55 * spinOver) * finBlank * rh * yScale + C.Cn_p * dampEff * ph * yScale;
    const tauDesired = [qSb * Cl, qSc * Cm, qSb * Cn];

    const hVol = (C.xTail / C.c) * (C.St / C.S);   // ~0.248
    const vVol = (C.xTail / C.b) * (C.Sv / C.S);   // ~0.046
    const hBlank = clamp((120 - alphaDeg) / 40, 0.25, 1); // tail blanking in deep stall
    const vBlank = clamp((115 - alphaDeg) / 35, 0.22, 1);

    // Horizontal tail: lift from alpha/elevator at x=-xTail; capped at tail stall.
    const CmStatic = CmBase + cmdeEff * pitch * eff * C.deltaMax;
    const CLt = clamp(-CmStatic / hVol, -C.hTailCLmax, C.hTailCLmax) * hBlank;
    const CLwf = CL - (C.St / C.S) * CLt; // wing + fuselage lift budget (keeps total lift = CL)
    const CLwingTotal = 0.80 * CLwf;
    const CLfuse = 0.20 * CLwf;

    // Local alpha at a body point includes roll/pitch/yaw rate (natural damping).
    const alphaAt = (rx, ry, rz) => {
      const ox = qh * rz - rh * ry, oz = ph * ry - qh * rx;
      return Math.atan2(vb[2] - oz, vb[0] - ox);
    };
    const wingSlope = 3.4 * dampEff; // panel lift slope per rad (attached flow)
    const dAil = 4 * C.Cl_da * roll * eff * C.deltaMax; // aileron lift difference per panel
    const aL = alphaAt(C.xWing, -C.b / 4, 0);
    const aR = alphaAt(C.xWing, C.b / 4, 0);
    const CL_L = 0.5 * CLwingTotal + dAil + wingSlope * (aL - alpha);
    const CL_R = 0.5 * CLwingTotal - dAil + wingSlope * (aR - alpha);
    const CDwingEach = 0.5 * 0.62 * CD;
    const tailDragCoef = 0.012 * CLt * CLt * (C.St / C.S);
    const CDfuse = Math.max(0, 0.38 * CD - tailDragCoef);

    // Forces per component (qS * coefficient * direction)
    const wingF = (CLp, CDp) => [
      -qS * CDp * vhat[0] + qS * CLp * liftDir[0],
      -qS * CDp * vhat[1] + qS * CLp * liftDir[1],
      -qS * CDp * vhat[2] + qS * CLp * liftDir[2],
    ];
    const FL = wingF(CL_L, CDwingEach);
    const FR = wingF(CL_R, CDwingEach);
    const rL = [C.xWing, -C.b / 4, 0], rR = [C.xWing, C.b / 4, 0];
    const tL = cross(rL, FL), tR = cross(rR, FR);

    // Vertical tail: fin side force from beta/rudder at x=-xTail, capped at fin stall.
    const CnStatic = C.Cn_beta * beta * finBlank + C.Cn_dr * yaw * eff * C.deltaMax;
    const CYv = clamp(-CnStatic / vVol, -C.vTailCYmax, C.vTailCYmax) * vBlank;
    const CYvShare = (C.Sv / C.S) * CYv;
    const CYfuse = CY - CYvShare;
    const FF = [
      -qS * CDfuse * vhat[0] + qS * CLfuse * liftDir[0],
      -qS * CDfuse * vhat[1] + qS * CLfuse * liftDir[1] + qS * CYfuse,
      -qS * CDfuse * vhat[2] + qS * CLfuse * liftDir[2],
    ];
    const rF = [C.xWing, 0, 0];
    const tF = cross(rF, FF);

    const FT = [
      -qS * tailDragCoef * vhat[0] + qS * (C.St / C.S) * CLt * liftDir[0],
      -qS * tailDragCoef * vhat[1] + qS * (C.St / C.S) * CLt * liftDir[1],
      -qS * tailDragCoef * vhat[2] + qS * (C.St / C.S) * CLt * liftDir[2],
    ];
    const rT = [-C.xTail, 0, 0];
    const tT = cross(rT, FT);

    const FV = [0, qS * CYvShare, 0];
    const rV = [-C.xTail, 0, C.zVtail];
    const tV = cross(rV, FV);

    const F_aero = [
      FL[0] + FR[0] + FF[0] + FT[0] + FV[0],
      FL[1] + FR[1] + FF[1] + FT[1] + FV[1],
      FL[2] + FR[2] + FF[2] + FT[2] + FV[2],
    ];
    const tauComp = [
      tL[0] + tR[0] + tF[0] + tT[0] + tV[0],
      tL[1] + tR[1] + tF[1] + tT[1] + tV[1],
      tL[2] + tR[2] + tF[2] + tT[2] + tV[2],
    ];
    // Residual stability-derivative moment (total moment still equals tuned tauDesired)
    this.comp = {
      CL_L, CL_R, CLfuse, CLt, CYv, CYfuse, CDwingEach, CDfuse, tailDragCoef,
      CLwf, dAil, aL, aR,
      wingL: { x: rL[0], y: rL[1], z: 0, F: FL, M: tL },
      wingR: { x: rR[0], y: rR[1], z: 0, F: FR, M: tR },
      fuselage: { x: rF[0], y: 0, z: 0, F: FF, M: tF },
      htail: { x: rT[0], y: 0, z: 0, F: FT, M: tT },
      vtail: { x: rV[0], y: 0, z: rV[2], F: FV, M: tV },
      tauComp, residual: [tauDesired[0] - tauComp[0], tauDesired[1] - tauComp[1], tauDesired[2] - tauComp[2]],
    };


    // --- TVC: independent nozzles, real torques from each engine thrust ---
    this.tvcOn = !!inp.tvc;
    const tvcPitchCmd = this.tvcOn ? pitch * C.maxNozzle : 0;
    const tvcYawCmd = this.tvcOn ? yaw * C.maxNozzle : 0;
    const tvcRollCmd = this.tvcOn ? roll * C.maxNozzle * 0.85 : 0; // differential pitch
    const n = this.nozzle;
    const nStep = C.nozzleRate * dt;
    n.pL += clamp((tvcPitchCmd - tvcRollCmd) - n.pL, -nStep, nStep);
    n.pR += clamp((tvcPitchCmd + tvcRollCmd) - n.pR, -nStep, nStep);
    n.yL += clamp(tvcYawCmd - n.yL, -nStep, nStep);
    n.yR += clamp(tvcYawCmd - n.yR, -nStep, nStep);
    const sPL = Math.sin(n.pL), sPR = Math.sin(n.pR), sYL = Math.sin(n.yL), sYR = Math.sin(n.yR);
    // Nozzle thrust vector in body axes (z down, y right)
    const F_thrust = [
      TL * Math.cos(n.pL) * Math.cos(n.yL) + TR * Math.cos(n.pR) * Math.cos(n.yR),
      -(TL * sYL + TR * sYR),
      TL * sPL + TR * sPR,
    ];
    const tauTvc = [
      C.yEng * (TR * sPR - TL * sPL),
      C.xEng * (TL * sPL + TR * sPR),
      C.xEng * (TL * sYL + TR * sYR),
    ];
    // Asymmetric thrust yaw torque (engine at +y offset)
    tauTvc[2] += -C.yEng * (TR - TL);

    let tauPitch = tauDesired[1] + tauTvc[1];
    let tauRoll = tauDesired[0] + tauTvc[0];
    let tauYaw = tauDesired[2] + tauTvc[2];

    // --- Stall buffet, wing rock, asymmetric departure, spin tendency ---
    this.buffet = 0;
    if (alphaDeg > C.alphaCritDeg && V > 8) {
      const over = clamp((alphaDeg - C.alphaCritDeg) / 55, 0, 1);
      this.buffet = over;
      const wob = Math.sin(this.time * 6.7 + beta * 5) * 0.6 + Math.sin(this.time * 2.0) * 0.4;
      // modest asymmetric stall roll/yaw so Cobra does not flip to knife-edge
      tauRoll += qSb * 0.0045 * over * (beta * 4 + wob);
      tauYaw += qSb * 0.0020 * over * (beta * 3 + wob * 0.5);
      if (alphaDeg > 45 && V > 12) {
        const amp = (alphaDeg - 45) / 60;
        tauRoll += qSb * 0.0040 * amp * Math.sin(this.time * 2.1 + alpha * 3);
      }
    }
    // Dynamic stall / spin autorotation.  Scaled by sideslip asymmetry so a symmetric
    // Cobra stays clean while a yawed, stalled aircraft can sustain a spin.
    if (alphaDeg > 60) {
      tauYaw += qSb * 0.0030 * (alphaDeg - 60) / 60 * Math.sin(this.time * 3.3 + beta * 2);
    }
    if (alphaDeg > C.alphaCritDeg && V > 8) {
      const spin = clamp((alphaDeg - 30) / 35, 0, 1);
      const asym = clamp(Math.abs(beta) / 0.10, 0, 1);
      if (asym > 0.02) {
        tauYaw += qSb * 0.006 * spin * asym * (beta * 3 + clamp(rh * 2.5, -1, 1) * 0.9);
        tauRoll += qSb * 0.004 * spin * asym * (beta * 2 + clamp(ph * 2.5, -1, 1) * 0.8);
      }
    }

    // --- Integration: angular (rigid body Euler equations) ---
    const massRatio = this.mass / C.massRef;
    const I = [C.Ixx * massRatio, C.Iyy * massRatio, C.Izz * massRatio];
    const tau = [tauRoll, tauPitch, tauYaw];
    const w = this.omega;
    const Iw = [I[0] * w[0], I[1] * w[1], I[2] * w[2]];
    const gyro = cross(w, Iw);
    for (let i = 0; i < 3; i++) w[i] += ((tau[i] - gyro[i]) / I[i]) * dt;
    // numerical safety on angular rate (keeps solver finite, not an attitude limit)
    const wMag = vlen(w);
    if (wMag > 25) { const k = 25 / wMag; w[0] *= k; w[1] *= k; w[2] *= k; }
    const dq = qmul(q, [0, w[0], w[1], w[2]]);
    this.q = qnorm([q[0] + 0.5 * dq[0] * dt, q[1] + 0.5 * dq[1] * dt, q[2] + 0.5 * dq[2] * dt, q[3] + 0.5 * dq[3] * dt]);

    // --- Linear motion ---
    const F_body = [F_aero[0] + F_thrust[0], F_aero[1] + F_thrust[1], F_aero[2] + F_thrust[2]];
    const F_world = qrot(this.q, F_body);
    const m = this.mass;
    this.vel[0] += (F_world[0] / m) * dt;
    this.vel[1] += (F_world[1] / m) * dt;
    this.vel[2] += (F_world[2] / m + g) * dt;
    this.pos[0] += this.vel[0] * dt;
    this.pos[1] += this.vel[1] * dt;
    this.pos[2] += this.vel[2] * dt;

    // Ground contact (simple, no penetration).  Wheels roll with light rolling
    // friction so the fighter can accelerate and take off; the brake holds it still.
    const groundZ = -gAlt;
    if (this.pos[2] > groundZ) {
      this.pos[2] = groundZ;
      if (this.vel[2] > 0) { this.groundImpact = Math.max(this.groundImpact || 0, this.vel[2]); this.vel[2] = 0; }
      if (inp.brake) { this.vel[0] = 0; this.vel[1] = 0; }
      else {
        const vh = Math.hypot(this.vel[0], this.vel[1]);
        if (vh > 0) {
          const dv = Math.min(vh, C.groundRoll * dt);
          this.vel[0] -= (this.vel[0] / vh) * dv;
          this.vel[1] -= (this.vel[1] / vh) * dv;
        }
      }
      this.onGround = true;
    } else {
      this.onGround = false;
    }

    // --- Derived telemetry quantities ---
    const gLoad = -(F_aero[2] + F_thrust[2]) / (m * g);
    const ias = qbar > 0 ? Math.sqrt(2 * qbar / 1.225) : 0;
    const vs = -this.vel[2];

    this.rollAccum += w[0] * dt;
    this.pitchAccum += w[1] * dt;
    this.yawAccum += w[2] * dt;
    this.time += dt;

    this.tbl = {
      alpha, beta, V, qbar, CL, CD, CY, thrust: T, mach, gLoad, ias, vs, wind, ge: geH,
      alphaDeg, betaDeg: beta * 180 / Math.PI, rho, aSound, qS,
      TL, TR, abL: engL.ab, abR: engR.ab, abLevel, iasKmh: ias * 3.6,
      // surface deflections (for tests / debugging)
      surf: { pitch, roll, yaw },
      // internal moments (coefficients / N m) for tests
      Cm, Cl, Cn,
    };
  }

  _engineStep(eng, target, dt, sigma, speedFactor, fuelOK, failed) {
    const C = CONST;
    const thr = failed ? 0 : target;
    const tau = thr > eng.spool ? C.spoolUpTau : C.spoolDownTau;
    eng.spool += (thr - eng.spool) * clamp(dt / Math.max(tau, 0.05), 0, 1);
    eng.spool = clamp(eng.spool, 0, 1);
    let dry = (C.Tidle + eng.spool * (C.TmaxDry - C.Tidle)) * sigma * speedFactor;
    if (failed || !fuelOK) dry = 0;
    const abOn = !failed && fuelOK && eng.spool > C.abSpool && thr > C.abThrottle;
    const abBlend = abOn ? clamp((eng.spool - C.abSpool) / (1 - C.abSpool), 0, 1) * clamp((thr - C.abThrottle) / (1 - C.abThrottle), 0, 1) : 0;
    eng.ab = abBlend;
    eng.thrust = dry + (abBlend > 0 ? abBlend * (C.TmaxAB - C.TmaxDry) * sigma * speedFactor : 0);
    if (failed || !fuelOK) eng.thrust = 0;
    eng.rpm = C.idleRpm + (100 - C.idleRpm) * eng.spool;
    eng.sfc = eng.ab > 0 ? C.sfcAB : C.sfcDry;
    return eng;
  }

  telemetry() {
    const q = this.q;
    const fwd = qrot(q, [1, 0, 0]);
    const up = qrot(q, [0, 0, -1]);
    const right = qrot(q, [0, 1, 0]);
    const pitchDeg = Math.asin(clamp(-fwd[2], -1, 1)) * 180 / Math.PI;
    const rollDeg = Math.atan2(right[2], -up[2]) * 180 / Math.PI;
    const headingDeg = (Math.atan2(fwd[1], fwd[0]) * 180 / Math.PI + 360) % 360;
    const flightPathDeg = Math.asin(clamp(-this.vel[2] / Math.max(vlen(this.vel), 1), -1, 1)) * 180 / Math.PI;
    const T = this.tbl;
    const DEG = 180 / Math.PI;
    const alphaDeg = T.alphaDeg !== undefined ? T.alphaDeg : (T.alpha || 0) * DEG;
    const betaDeg = T.betaDeg !== undefined ? T.betaDeg : (T.beta || 0) * DEG;
    const spdKmh = vlen(this.vel) * 3.6;
    return {
      alphaDeg, betaDeg, pitchDeg, rollDeg, headingDeg, flightPathDeg, spdKmh,
      alt: -this.pos[2] - (this.groundAlt || 0),
      onGround: !!this.onGround,
      throttle: this.throttle,
      tvc: this.tvcOn,
      nozzlePitchDeg: (this.nozzle.pL + this.nozzle.pR) * 0.5 * DEG,
      nozzleYawDeg: (this.nozzle.yL + this.nozzle.yR) * 0.5 * DEG,
      buffet: this.buffet,
      fuel: this.fuel,
      fuelPct: this.fuel / CONST.fuelMax * 100,
      q: q.slice(), omega: this.omega.slice(),
      // extended flight data (all derived from the simulation state)
      iasKmh: T.iasKmh !== undefined ? T.iasKmh : 0,
      tasMs: T.V || 0,
      tasKmh: (T.V || 0) * 3.6,
      mach: T.mach || 0,
      vsMs: T.vs || 0,
      gForce: T.gLoad || 1,
      rollRateDeg: this.omega[0] * DEG,
      pitchRateDeg: this.omega[1] * DEG,
      yawRateDeg: this.omega[2] * DEG,
      rollTotalDeg: this.rollAccum * DEG,
      pitchTotalDeg: this.pitchAccum * DEG,
      yawTotalDeg: this.yawAccum * DEG,
      rpmL: this.engineL.rpm, rpmR: this.engineR.rpm,
      rpm: 0.5 * (this.engineL.rpm + this.engineR.rpm),
      afterburner: (T.abLevel || 0) > 0.02,
      abLevel: T.abLevel || 0,
      abL: T.abL || 0, abR: T.abR || 0,
      thrust: T.thrust || 0,
      thrustL: T.TL || 0, thrustR: T.TR || 0,
      aoaStall: alphaDeg > CONST.alphaStallDeg,
      overG: (T.gLoad || 1) > CONST.gLimit,
      wind: (T.wind || [0, 0, 0]).slice(),
    };
  }
}
