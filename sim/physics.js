// Lightweight 6-DOF flight physics for Su-35 style supermaneuverability.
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
// Rotate vector v by quaternion q (body -> world).
export function qrot(q, v) {
  const p = qmul(qmul(q, [0, v[0], v[1], v[2]]), qconj(q));
  return [p[1], p[2], p[3]];
}
// Inverse rotation (world -> body).
export function qrotInv(q, v) { return qrot(qconj(q), v); }

function cross(a, b) {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}
function dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
function vlen(a) { return Math.hypot(a[0], a[1], a[2]); }
function vnorm(a) { const l = vlen(a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; }

// Table lookup with linear interpolation.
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

// Lift and drag vs |AoA|. Attached flow up to the stall (~35 deg), then a
// flat-plate-like post-stall blend: CL = 2 sin(a) cos(a), CD = 2 sin^2(a).
// CL is an odd function (negative above 90 deg); CD is even.
const A_DEG = [0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 60, 70, 80, 90, 100, 110, 120, 135, 150, 160, 170, 180];
const CL_T = [0.00, 0.47, 0.92, 1.24, 1.44, 1.56, 1.60, 1.45, 1.25, 1.05, 0.94, 0.87, 0.64, 0.34, 0.00, -0.34, -0.64, -0.87, -1.00, -0.87, -0.64, -0.34, 0.00];
const CD_T = [0.02, 0.03, 0.06, 0.10, 0.16, 0.24, 0.36, 0.55, 0.78, 1.00, 1.15, 1.50, 1.80, 1.95, 2.00, 1.95, 1.80, 1.50, 1.00, 0.50, 0.30, 0.14, 0.10];

export const CONST = {
  g: 9.81,
  mass: 25000,
  S: 62,
  c: 5.0,
  b: 15.3,
  Ixx: 70000,   // roll (about forward axis)
  Iyy: 250000,  // pitch (about right axis)
  Izz: 320000,  // yaw (about down axis)
  Tmax: 290000,
  Tidle: 20000,
  Cm_de: 1.20,  // elevator pitch effectiveness
  Cl_da: 0.085, // aileron roll effectiveness
  Cn_dr: 0.090, // rudder yaw effectiveness
  fcsGain: 18,  // fly-by-wire rate-tracking gain (1/s)
  // Static pitch stability: nose-down moment as AoA grows above trim.
  // Attached flow slope (per rad) and gentler post-stall slope (per rad).
  Cm_alpha: -0.45,
  Cm_post: -0.04,
  alphaStallDeg: 35,
  // Aerodynamic rate damping (per rad of nondimensional rate)
  Cm_q: -35,
  Cl_p: -1.0,
  Cn_r: -0.8,
  Cl_beta: -0.08, // dihedral effect
  Cn_beta: 0.30,  // weathervane stability
  alphaCritDeg: 35, // stall buffet starts here
  maxNozzle: 15 * Math.PI / 180,
  nozzleRate: 50 * Math.PI / 180, // rad/s
  tvcLever: 4.2,
};

export class FlightModel {
  constructor() {
    this.reset();
  }

  reset() {
    this.pos = [0, 0, -2000];      // altitude 2000 m
    this.vel = [200, 0, 0];        // 200 m/s forward (level)
    this.q = [1, 0, 0, 0];         // level, nose along world +x
    this.omega = [0, 0, 0];        // roll, pitch, yaw rates in body (rad/s)
    this.throttle = 0.7;
    this.tvcOn = false;
    this.nozzlePitch = 0;          // rad, + = nose-up moment
    this.nozzleYaw = 0;            // rad, + = yaw-right moment
    this.time = 0;
    this.buffet = 0;
    this.tbl = { alpha: 0, beta: 0, V: 0, qbar: 0, CL: 0, CD: 0, thrust: 0 };
  }

  // inputs: { pitch, roll, yaw } each -1..1; pitch + = nose up; throttle 0..1; tvc bool
  step(dt, inp) {
    const C = CONST;
    const q = this.q;
    const vb = qrotInv(q, this.vel);
    const V = vlen(vb);

    // Aerodynamic angles
    const alpha = V > 1 ? Math.atan2(vb[2], vb[0]) : 0; // + nose up
    const beta = V > 1 ? Math.asin(clamp(vb[1] / V, -1, 1)) : 0; // + nose right
    const alphaDeg = alpha * 180 / Math.PI;
    const absDeg = Math.abs(alphaDeg);

    const alt = Math.max(0, -this.pos[2]);
    const rho = 1.225 * Math.exp(-alt / 8500);
    const qbar = 0.5 * rho * V * V;

    // Lift and drag from tables (attached + post-stall flat-plate blend)
    const sgn = alpha >= 0 ? 1 : -1;
    const CL = sgn * table(A_DEG, CL_T, absDeg);
    const CD = table(A_DEG, CD_T, absDeg);

    // Natural pitch stability: nose-down with AoA in attached flow, gentler after stall
    const stallRad = C.alphaStallDeg * Math.PI / 180;
    const Cm0 = absDeg <= C.alphaStallDeg
      ? C.Cm_alpha * alpha
      : sgn * (C.Cm_alpha * stallRad + C.Cm_post * (Math.abs(alpha) - stallRad));

    // Control effectiveness drops as the wings and tail get blanketed
    const eff = clamp((125 - absDeg) / 90, 0.25, 1);
    // Aero rate damping also drops when the tail is in separated flow
    const dampEff = clamp((120 - absDeg) / 85, 0.4, 1);

    let pitch = clamp(inp.pitch || 0, -1, 1);
    let roll = clamp(inp.roll || 0, -1, 1);
    let yaw = clamp(inp.yaw || 0, -1, 1);

    // Aerodynamic forces in body frame
    const vhat = V > 1 ? [vb[0] / V, vb[1] / V, vb[2] / V] : [1, 0, 0];
    // Lift direction: perpendicular to velocity, toward body up (-z)
    let liftDir = cross(vhat, [0, 1, 0]);
    liftDir = vnorm([-liftDir[0], -liftDir[1], -liftDir[2]]);
    if (!isFinite(liftDir[0])) liftDir = [0, 0, -1];

    const qS = qbar * C.S;
    const F_aero = [
      -qS * CD * vhat[0] + qS * CL * liftDir[0],
      -qS * CD * vhat[1] + qS * CL * liftDir[1],
      -qS * CD * vhat[2] + qS * CL * liftDir[2],
    ];

    // Aerodynamic moments in body frame (roll x, pitch y, yaw z)
    const qSc = qbar * C.S * C.c;
    const qSb = qbar * C.S * C.b;
    const rateScale = C.c / (2 * Math.max(V, 10));
    const yawRateScale = C.b / (2 * Math.max(V, 10));

    // Fly-by-wire rate command: inp.rates = { roll, pitch, yaw } in body rad/s.
    // The FCS trims out the natural moments and commands the surfaces to track
    // the wanted body rates, so zero rate holds attitude and zero stick is trimmed.
    if (inp.rates) {
      const rt = inp.rates;
      const K = C.fcsGain;
      const w = this.omega;
      const dP = qSc * C.Cm_de * eff;
      const dR = qSb * C.Cl_da * eff;
      const dY = qSb * C.Cn_dr * eff;
      if (dP > 10) {
        const base = qSc * (Cm0 + C.Cm_q * dampEff * w[1] * rateScale);
        pitch = clamp((C.Iyy * K * ((rt.pitch || 0) - w[1]) - base) / dP, -1, 1);
      } else pitch = 0;
      if (dR > 10) {
        const base = qSb * (C.Cl_beta * beta + C.Cl_p * dampEff * w[0] * yawRateScale);
        roll = clamp((C.Ixx * K * ((rt.roll || 0) - w[0]) - base) / dR, -1, 1);
      } else roll = 0;
      if (dY > 10) {
        const base = qSb * (C.Cn_beta * beta + C.Cn_r * dampEff * w[2] * yawRateScale);
        yaw = clamp((C.Izz * K * ((rt.yaw || 0) - w[2]) - base) / dY, -1, 1);
      } else yaw = 0;
    }

    let tauPitch = qSc * (Cm0 + C.Cm_de * pitch * eff + C.Cm_q * dampEff * this.omega[1] * rateScale);
    let tauRoll = qSb * (C.Cl_beta * beta + C.Cl_da * roll * eff + C.Cl_p * dampEff * this.omega[0] * yawRateScale);
    let tauYaw = qSb * (C.Cn_beta * beta + C.Cn_dr * yaw * eff + C.Cn_r * dampEff * this.omega[2] * yawRateScale);

    // Thrust + TVC
    this.throttle = clamp(inp.throttle !== undefined ? inp.throttle : this.throttle, 0, 1);
    this.tvcOn = !!inp.tvc;
    const T = C.Tidle + this.throttle * (C.Tmax - C.Tidle);

    const cmdPitch = this.tvcOn ? pitch * C.maxNozzle : 0;
    const cmdYaw = this.tvcOn ? yaw * C.maxNozzle : 0;
    const maxStep = C.nozzleRate * dt;
    this.nozzlePitch += clamp(cmdPitch - this.nozzlePitch, -maxStep, maxStep);
    this.nozzleYaw += clamp(cmdYaw - this.nozzleYaw, -maxStep, maxStep);

    // TVC torque scales with thrust (zero throttle => almost no authority)
    const tvcP = C.tvcLever * T * Math.sin(this.nozzlePitch);
    const tvcY = C.tvcLever * T * Math.sin(this.nozzleYaw);
    tauPitch += tvcP;
    tauYaw += tvcY;

    const F_thrust = [T, 0, 0];

    // Stall buffet & asymmetric departure above critical AoA
    this.buffet = 0;
    if (absDeg > C.alphaCritDeg && V > 8) {
      const over = (absDeg - C.alphaCritDeg) / 55;
      this.buffet = clamp(over, 0, 1);
      // Mild asymmetric wing rock / yaw wobble above stall (unsteady flow separation)
      const wob = Math.sin(this.time * 7.3 + beta * 5) * 0.6 + Math.sin(this.time * 2.1) * 0.4;
      tauRoll += qSb * 0.010 * over * (beta * 6 + wob);
      tauYaw += qSb * 0.004 * over * (beta * 4 + wob * 0.5);
    }

    // Total moments -> angular acceleration (Euler's equations, diagonal inertia)
    const I = [C.Ixx, C.Iyy, C.Izz];
    const tau = [tauRoll, tauPitch, tauYaw];
    const w = this.omega;
    const Iw = [I[0] * w[0], I[1] * w[1], I[2] * w[2]];
    const gyro = cross(w, Iw);
    for (let i = 0; i < 3; i++) {
      w[i] += ((tau[i] - gyro[i]) / I[i]) * dt;
    }

    // Quaternion attitude update: q += 0.5 * q * (0, omega) * dt
    const dq = qmul(q, [0, w[0], w[1], w[2]]);
    this.q = qnorm([q[0] + 0.5 * dq[0] * dt, q[1] + 0.5 * dq[1] * dt, q[2] + 0.5 * dq[2] * dt, q[3] + 0.5 * dq[3] * dt]);

    // Linear motion (world) : aero + thrust rotated to world, plus gravity
    const F_body = [F_aero[0] + F_thrust[0], F_aero[1], F_aero[2]];
    const F_world = qrot(this.q, F_body);
    const m = C.mass;
    this.vel[0] += (F_world[0] / m) * dt;
    this.vel[1] += (F_world[1] / m) * dt;
    this.vel[2] += (F_world[2] / m + C.g) * dt;
    this.pos[0] += this.vel[0] * dt;
    this.pos[1] += this.vel[1] * dt;
    this.pos[2] += this.vel[2] * dt;

    // Soft floor
    if (this.pos[2] > 0) { this.pos[2] = 0; if (this.vel[2] > 0) this.vel[2] = 0; }
    this.time += dt;

    this.tbl = { alpha, beta, V, qbar, CL, CD, thrust: T };
  }

  telemetry() {
    const q = this.q;
    // Body forward vector in world
    const fwd = qrot(q, [1, 0, 0]);
    const up = qrot(q, [0, 0, -1]);
    const pitchDeg = Math.asin(clamp(-fwd[2], -1, 1)) * 180 / Math.PI; // nose up positive
    // Roll: angle of body right/up relative to horizontal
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
      q: q.slice(), omega: this.omega.slice(),
    };
  }
}
