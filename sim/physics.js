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

const A_DEG = [0, 5, 10, 15, 20, 25, 30, 35, 40, 50, 60, 70, 80, 90, 110, 150, 180];
const CL_T = [0.00, 0.30, 0.55, 0.78, 0.96, 1.10, 1.20, 1.18, 1.10, 0.92, 0.75, 0.60, 0.50, 0.42, 0.30, 0.12, 0.00];
const CD_T = [0.02, 0.03, 0.05, 0.08, 0.13, 0.20, 0.30, 0.45, 0.65, 1.00, 1.40, 1.80, 2.20, 2.60, 3.20, 4.00, 4.50];
// Cm0: negative = nose-down restoring; near/above zero at high AoA = post-stall departure.
export const CM0_T = [0.00, -0.03, -0.06, -0.09, -0.12, -0.14, -0.15, -0.13, -0.09, -0.05, -0.04, -0.08, -0.30, -0.38, -0.36, -0.20, 0.00];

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
  Cm_de: 1.40,  // elevator pitch effectiveness
  Cl_da: 0.050, // aileron roll effectiveness
  Cn_dr: 0.055, // rudder yaw effectiveness
  Cm_q: -11,
  Cl_p: -0.55,
  Cn_r: -0.18,
  Cl_beta: -0.10, // dihedral effect
  Cn_beta: 0.30,  // weathervane stability
  alphaCritDeg: 34,
  maxNozzle: 15 * Math.PI / 180,
  nozzleRate: 50 * Math.PI / 180, // rad/s
  tvcLever: 4.2,
  // Base rotational damping (N*m per rad/s) so high-AoA rotation can be arrested
  damp: { x: 0.30e6, y: 0.80e6, z: 0.55e6 },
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

    // Coefficients from tables
    const sgn = alpha >= 0 ? 1 : -1;
    const CL = sgn * table(A_DEG, CL_T, absDeg);
    const CD = table(A_DEG, CD_T, absDeg);
    const Cm0 = table(A_DEG, CM0_T, absDeg);

    // Control effectiveness drops at high AoA (wings blanketed)
    const eff = clamp((95 - absDeg) / 65, 0.50, 1);

    const pitch = clamp(inp.pitch || 0, -1, 1);
    const roll = clamp(inp.roll || 0, -1, 1);
    const yaw = clamp(inp.yaw || 0, -1, 1);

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

    let tauPitch = qSc * (Cm0 + C.Cm_de * pitch * eff + C.Cm_q * this.omega[1] * rateScale);
    let tauRoll = qSb * (C.Cl_beta * beta + C.Cl_da * roll * eff + C.Cl_p * this.omega[0] * yawRateScale);
    let tauYaw = qSb * (C.Cn_beta * beta + C.Cn_dr * yaw * eff + C.Cn_r * this.omega[2] * yawRateScale);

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
      // Asymmetric wing drop / yaw kick, biased by sideslip and a slow oscillation
      const wob = Math.sin(this.time * 7.3 + beta * 5) * 0.6 + Math.sin(this.time * 2.1) * 0.4;
      const kick = qSb * 0.035 * over;
      tauRoll += kick * (beta * 8 + wob);
      tauYaw += qSb * 0.02 * over * (beta * 6 + wob * 0.5);
    }

    // Base rotational damping
    tauRoll -= C.damp.x * this.omega[0];
    tauPitch -= C.damp.y * this.omega[1];
    tauYaw -= C.damp.z * this.omega[2];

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
