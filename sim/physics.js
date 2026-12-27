// 6-DOF flight physics tuned toward War Thunder PC feel for Su-35S.
// Body axes: x = forward, y = right, z = down. World: x = north, y = east, z = down.
// Quaternion q maps body -> world (Hamilton, [w,x,y,z]).

export function clamp(x, a, b) { return x < a ? a : (x > b ? b : x); }
export function lerp(a, b, t) { return a + (b - a) * t; }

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

// Lift and drag vs |AoA| (attached + post-stall). Odd CL, even CD.
const A_DEG = [0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 60, 70, 80, 90, 100, 110, 120, 135, 150, 160, 170, 180];
const CL_T = [0.00, 0.47, 0.92, 1.24, 1.44, 1.56, 1.60, 1.45, 1.25, 1.05, 0.94, 0.87, 0.64, 0.34, 0.00, -0.34, -0.64, -0.87, -1.00, -0.87, -0.64, -0.34, 0.00];
const CD_T = [0.02, 0.03, 0.06, 0.10, 0.16, 0.24, 0.36, 0.55, 0.78, 1.00, 1.15, 1.50, 1.80, 1.95, 2.00, 1.95, 1.80, 1.50, 1.00, 0.50, 0.30, 0.14, 0.10];

// ISA atmosphere helpers
function isaDensity(alt) {
  // alt in meters; returns kg/m3
  const T0 = 288.15, L = 0.0065, g = 9.81, R = 287.05;
  if (alt < 11000) {
    const T = T0 - L * alt;
    const p = 101325 * Math.pow(T / T0, g / (L * R));
    return p / (R * T);
  }
  // stratosphere: constant T
  const T11 = T0 - L * 11000;
  const p11 = 101325 * Math.pow(T11 / T0, g / (L * R));
  const rho11 = p11 / (R * T11);
  return rho11 * Math.exp(-g * (alt - 11000) / (R * T11));
}
function isaSpeedOfSound(alt) {
  const T0 = 288.15, L = 0.0065, gamma = 1.4, R = 287.05;
  const T = alt < 11000 ? T0 - L * alt : T0 - L * 11000;
  return Math.sqrt(gamma * R * Math.max(T, 216.65));
}

export const CONST = {
  g: 9.81,
  dryMass: 17320,        // Su-35S base mass (kg), matches WT
  fuelMax: 11500,        // internal fuel (kg)
  S: 62.0,               // wing area (m2)
  c: 5.0,                // MAC (m)
  b: 15.3,               // span (m)
  Ixx: 70000,
  Iyy: 250000,
  Izz: 320000,
  TmaxDry: 2 * 137000,   // two AL-41F1S dry-ish total (N)
  TmaxAB: 2 * 142200,    // with afterburner total (N)
  Tidle: 2 * 20000,
  Cm_de: 1.20,
  Cl_da: 0.085,
  Cn_dr: 0.090,
  fcsGain: 22,
  Cm_alpha: -0.55,
  Cm_post: -0.12,
  alphaStallDeg: 32,
  Cm_q: -38,
  Cl_p: -1.1,
  Cn_r: -0.9,
  Cl_beta: -0.09,
  Cn_beta: 0.32,
  alphaCritDeg: 30,
  maxNozzle: 15 * Math.PI / 180,
  nozzleRate: 60 * Math.PI / 180,
  tvcLever: 4.2,
  fuelSFC: 1.1e-5,       // kg per N per s (approx)
  // control authority effective speeds (m/s) and power
  effSpeed: 190,
  effMin: 0.30,
  effPower: 2.0,
  // FBW limits
  aoaLimit: 28 * Math.PI / 180,
  aoaNeg: -16 * Math.PI / 180,
  gLimit: 12,
  mass: 25000,           // compat (updated at runtime via this.mass)
};

export class FlightModel {
  constructor() { this.reset(); }

  reset() {
    this.pos = [0, 0, -2000];
    this.vel = [200, 0, 0];
    this.q = [1, 0, 0, 0];
    this.omega = [0, 0, 0];
    this.throttle = 0.7;
    this.tvcOn = false;
    this.nozzlePitch = 0;
    this.nozzleYaw = 0;
    this.time = 0;
    this.buffet = 0;
    this.fuel = CONST.fuelMax;
    this.engineOmega = 0.7; // 0..1 spool
    this.surfPitch = 0; this.surfRoll = 0; this.surfYaw = 0;
    this.mass = CONST.dryMass + this.fuel;
    this.tbl = { alpha: 0, beta: 0, V: 0, qbar: 0, CL: 0, CD: 0, thrust: 0, mach: 0 };
  }

  // inputs: { pitch, roll, yaw } each -1..1; throttle 0..1; tvc bool; rates optional
  step(dt, inp) {
    const C = CONST;
    const q = this.q;
    const vb = qrotInv(q, this.vel);
    const V = vlen(vb);

    const alpha = V > 1 ? Math.atan2(vb[2], vb[0]) : 0;
    const beta = V > 1 ? Math.asin(clamp(vb[1] / V, -1, 1)) : 0;
    const alphaDeg = Math.abs(alpha) * 180 / Math.PI;

    const alt = Math.max(0, -this.pos[2]);
    const rho = isaDensity(alt);
    const aSound = isaSpeedOfSound(alt);
    const mach = aSound > 1 ? V / aSound : 0;
    const qbar = 0.5 * rho * V * V;

    const sgn = alpha >= 0 ? 1 : -1;
    let CL = sgn * table(A_DEG, CL_T, alphaDeg);
    let CD = table(A_DEG, CD_T, alphaDeg);
    // compressibility wave drag near Mach 1
    CD += 0.06 * Math.exp(-Math.pow((mach - 1.0) / 0.12, 2));
    // ground effect (lift increase near ground)
    const geAlt = alt < C.b ? 1 + 0.35 * (1 - alt / C.b) : 1;
    CL *= geAlt;

    const stallRad = C.alphaStallDeg * Math.PI / 180;
    const Cm0 = alphaDeg <= C.alphaStallDeg
      ? C.Cm_alpha * alpha
      : sgn * (C.Cm_alpha * stallRad + C.Cm_post * (Math.abs(alpha) - stallRad));

    const effBase = clamp((125 - alphaDeg) / 90, 0.25, 1);
    const dampEff = clamp((120 - alphaDeg) / 85, 0.35, 1);
    // speed-dependent control authority (WT style)
    const auth = V <= C.effSpeed ? 1 : Math.max(C.effMin, Math.pow(C.effSpeed / Math.max(V, 1), C.effPower));
    // Mach effect on control authority (transonic bump then high-Mach drop)
    const machAuth = mach < 0.8 ? 1.0 : (mach > 1.2 ? 0.78 : 1.0 + 0.12 * Math.sin((mach - 0.8) / 0.4 * Math.PI));
    const eff = effBase * auth * machAuth;

    let pitch = clamp(inp.pitch || 0, -1, 1);
    let roll = clamp(inp.roll || 0, -1, 1);
    let yaw = clamp(inp.yaw || 0, -1, 1);

    const vhat = V > 1 ? [vb[0] / V, vb[1] / V, vb[2] / V] : [1, 0, 0];
    let liftDir = cross(vhat, [0, 1, 0]);
    liftDir = vnorm([-liftDir[0], -liftDir[1], -liftDir[2]]);
    if (!isFinite(liftDir[0])) liftDir = [0, 0, -1];

    const qS = qbar * C.S;
    const F_aero = [
      -qS * CD * vhat[0] + qS * CL * liftDir[0],
      -qS * CD * vhat[1] + qS * CL * liftDir[1],
      -qS * CD * vhat[2] + qS * CL * liftDir[2],
    ];

    const qSc = qbar * C.S * C.c;
    const qSb = qbar * C.S * C.b;
    const rateScale = C.c / (2 * Math.max(V, 10));
    const yawRateScale = C.b / (2 * Math.max(V, 10));

    // Fly-by-wire rate command
    if (inp.rates) {
      const rt = inp.rates;
      const K = C.fcsGain;
      const w = this.omega;
      const dP = qSc * C.Cm_de * eff;
      const dR = qSb * C.Cl_da * eff;
      const dY = qSb * C.Cn_dr * eff;
      if (dP > 10) {
        const base = qSc * (Cm0 + C.Cm_q * dampEff * w[1] * rateScale);
        let cmd = (C.Iyy * K * ((rt.pitch || 0) - w[1]) - base) / dP;
        if (!inp.unlimited) {
          const allowedUp = C.fcsGain * (C.aoaLimit - alpha);
          const allowedDn = C.fcsGain * (C.aoaNeg - alpha);
          if (cmd > allowedUp) cmd = allowedUp;
          if (cmd < allowedDn) cmd = allowedDn;
        }
        pitch = clamp(cmd, -1, 1);
      } else pitch = 0;
      if (dR > 10) {
        const base = qSb * (C.Cl_beta * beta + C.Cl_p * dampEff * w[0] * yawRateScale);
        roll = clamp((C.Ixx * K * ((rt.roll || 0) - w[0]) - base) / dR, -1, 1);
      } else roll = 0;
      if (dY > 10) {
        const base = qSb * (C.Cn_beta * beta + C.Cn_r * dampEff * w[2] * yawRateScale);
        yaw = clamp((C.Izz * K * ((rt.yaw || 0) - w[2]) - base) / dY, -1, 1);
      } else yaw = 0;
      if (!inp.unlimited) {
        const nLoad = (qS * CL) / (this.mass * C.g) + 1;
        if (nLoad > C.gLimit) pitch = Math.min(pitch, 0);
      }
    }

    // Control surface rate limiting (realistic actuator lag)
    const SR = 2.2; // command units per second
    this.surfPitch = this.surfPitch + clamp(pitch - this.surfPitch, -SR * dt, SR * dt);
    this.surfRoll = this.surfRoll + clamp(roll - this.surfRoll, -SR * dt, SR * dt);
    this.surfYaw = this.surfYaw + clamp(yaw - this.surfYaw, -SR * dt, SR * dt);
    pitch = this.surfPitch; roll = this.surfRoll; yaw = this.surfYaw;

    let tauPitch = qSc * (Cm0 + C.Cm_de * pitch * eff + C.Cm_q * dampEff * this.omega[1] * rateScale);
    let tauRoll = qSb * (C.Cl_beta * beta + C.Cl_da * roll * eff + C.Cl_p * dampEff * this.omega[0] * yawRateScale);
    let tauYaw = qSb * (C.Cn_beta * beta + C.Cn_dr * yaw * eff + C.Cn_r * dampEff * this.omega[2] * yawRateScale);

    // Thrust + TVC (with spool and afterburner)
    this.throttle = clamp(inp.throttle !== undefined ? inp.throttle : this.throttle, 0, 1);
    this.tvcOn = !!inp.tvc;
    // afterburner auto when throttle high
    const ab = this.throttle > 0.88;
    const thrTarget = this.throttle;
    const tauSpool = 1.2;
    this.engineOmega += (thrTarget - this.engineOmega) * (dt / tauSpool);
    this.engineOmega = clamp(this.engineOmega, 0, 1);

    // thrust derate by altitude and speed
    const rhoRatio = rho / 1.225;
    const speedFactor = 1 - 0.22 * clamp((V - 260) / 260, 0, 1);
    let T = (C.Tidle + this.engineOmega * (C.TmaxDry - C.Tidle)) * rhoRatio * speedFactor;
    if (ab && this.engineOmega > 0.85) {
      const abBlend = clamp((this.engineOmega - 0.85) / 0.15, 0, 1);
      T = T + abBlend * (C.TmaxAB - C.TmaxDry) * rhoRatio * speedFactor;
    }
    if (this.fuel <= 0) T = C.Tidle;

    const cmdPitch = this.tvcOn ? pitch * C.maxNozzle : 0;
    const cmdYaw = this.tvcOn ? yaw * C.maxNozzle : 0;
    const maxStep = C.nozzleRate * dt;
    this.nozzlePitch += clamp(cmdPitch - this.nozzlePitch, -maxStep, maxStep);
    this.nozzleYaw += clamp(cmdYaw - this.nozzleYaw, -maxStep, maxStep);

    const tvcP = C.tvcLever * T * Math.sin(this.nozzlePitch);
    const tvcY = C.tvcLever * T * Math.sin(this.nozzleYaw);
    tauPitch += tvcP;
    tauYaw += tvcY;

    const F_thrust = [T, 0, 0];

    // Stall buffet & asymmetric departure / wing rock
    this.buffet = 0;
    if (alphaDeg > C.alphaCritDeg && V > 8) {
      const over = (alphaDeg - C.alphaCritDeg) / 55;
      this.buffet = clamp(over, 0, 1);
      const wob = Math.sin(this.time * 7.3 + beta * 5) * 0.6 + Math.sin(this.time * 2.1) * 0.4;
      tauRoll += qSb * 0.012 * over * (beta * 6 + wob);
      tauYaw += qSb * 0.005 * over * (beta * 4 + wob * 0.5);
      // wing rock at high alpha
      if (alphaDeg > 25) {
        const amp = (alphaDeg - 25) / 35;
        tauRoll += qSb * 0.018 * amp * Math.sin(this.time * 2.4 + alpha * 4);
      }
    }

    // Euler equations (inertia scales with mass)
    const massRatio = this.mass / 25000;
    const I = [C.Ixx * massRatio, C.Iyy * massRatio, C.Izz * massRatio];
    const tau = [tauRoll, tauPitch, tauYaw];
    const w = this.omega;
    const Iw = [I[0] * w[0], I[1] * w[1], I[2] * w[2]];
    const gyro = cross(w, Iw);
    for (let i = 0; i < 3; i++) {
      w[i] += ((tau[i] - gyro[i]) / I[i]) * dt;
    }

    // Quaternion update
    const dq = qmul(q, [0, w[0], w[1], w[2]]);
    this.q = qnorm([q[0] + 0.5 * dq[0] * dt, q[1] + 0.5 * dq[1] * dt, q[2] + 0.5 * dq[2] * dt, q[3] + 0.5 * dq[3] * dt]);

    // Linear motion
    const F_body = [F_aero[0] + F_thrust[0], F_aero[1], F_aero[2]];
    const F_world = qrot(this.q, F_body);
    const m = this.mass;
    this.vel[0] += (F_world[0] / m) * dt;
    this.vel[1] += (F_world[1] / m) * dt;
    this.vel[2] += (F_world[2] / m + C.g) * dt;
    this.pos[0] += this.vel[0] * dt;
    this.pos[1] += this.vel[1] * dt;
    this.pos[2] += this.vel[2] * dt;

    // fuel burn
    this.fuel -= T * C.fuelSFC * dt;
    if (this.fuel < 0) this.fuel = 0;
    this.mass = C.dryMass + this.fuel;

    // floor
    if (this.pos[2] > 0) { this.pos[2] = 0; if (this.vel[2] > 0) this.vel[2] = 0; }
    this.time += dt;

    this.tbl = { alpha, beta, V, qbar, CL, CD, thrust: T, mach };
  }

  telemetry() {
    const q = this.q;
    const fwd = qrot(q, [1, 0, 0]);
    const up = qrot(q, [0, 0, -1]);
    const pitchDeg = Math.asin(clamp(-fwd[2], -1, 1)) * 180 / Math.PI;
    const right = qrot(q, [0, 1, 0]);
    const rollDeg = Math.atan2(right[2], -up[2]) * 180 / Math.PI;
    const alphaDeg = this.tbl.alpha * 180 / Math.PI;
    const betaDeg = this.tbl.beta * 180 / Math.PI;
    const spdKmh = vlen(this.vel) * 3.6;
    return {
      alphaDeg, betaDeg, pitchDeg, rollDeg, spdKmh,
      alt: -this.pos[2], throttle: this.throttle,
      tvc: this.tvcOn,
      nozzlePitchDeg: this.nozzlePitch * 180 / Math.PI,
      buffet: this.buffet,
      fuel: this.fuel,
      q: q.slice(), omega: this.omega.slice(),
    };
  }
}