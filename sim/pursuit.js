// Direction-pursuit steering controller for the 3D page's movable touch circle.
// The fighter steers its flight path toward a target direction the best feasible way:
// roll the lift vector toward the target, then pull within AoA and load limits
// (bank-to-turn).  Output is a body-rate command {roll, pitch, yaw} in rad/s for the
// physics FBW rate interface.  No attitude or rotation limit is applied here.
// World axes match physics.js: x north, y east, z down.
import { CONST, clamp, qrot, qrotInv } from './physics.js';

const DEG = Math.PI / 180;
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const vlen = (a) => Math.hypot(a[0], a[1], a[2]);
const vnorm = (a) => { const l = vlen(a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
// Rotate vector v about unit axis k by angle ang (right-hand rule).
function rotAxis(v, k, ang) {
  const c = Math.cos(ang), s = Math.sin(ang);
  const d = dot(k, v);
  const cr = cross(k, v);
  return [
    v[0] * c + cr[0] * s + k[0] * d * (1 - c),
    v[1] * c + cr[1] * s + k[1] * d * (1 - c),
    v[2] * c + cr[2] * s + k[2] * d * (1 - c),
  ];
}

// Inverse of the attached-flow lift curve used by the physics (CL -> alpha, rad).
export function alphaForCL(cl) {
  const s = cl < 0 ? -1 : 1, c = Math.abs(cl);
  if (c <= 0.92) return s * c * (10 / 0.92) * DEG;
  return s * Math.min(30, 10 + (c - 0.92) * 20) * DEG;
}

// Attached-flow lift coefficient at an AoA (deg); mirrors the physics CL table
// (0.92 at 10 deg, 1.24 at 15, 1.50 at 20, 1.74 at 25, 1.90 at 30).
function clForAlpha(deg) {
  const a = Math.abs(deg), s = deg < 0 ? -1 : 1;
  const pts = [[0, 0], [5, 0.47], [10, 0.92], [15, 1.24], [20, 1.50], [25, 1.74], [30, 1.90], [35, 1.74]];
  for (let i = 1; i < pts.length; i++) {
    if (a <= pts[i][0]) {
      const [a0, c0] = pts[i - 1], [a1, c1] = pts[i];
      return s * (c0 + (c1 - c0) * (a - a0) / (a1 - a0));
    }
  }
  return s * 1.74;
}

// st: { vel (world m/s), q, omega, alpha (rad), mass (kg), qbar (Pa), rho }
// target: desired flight-path direction (world unit vector)
// cfg: { kTurn, nMax, alphaMax (rad), rollMax, pitchMax, yawMax, kRoll, kPitch, yawIn, nose,
//        captureV (deg, default 6), captureOn (deg, default 2) }
// cfg.nose = true: target is the direction the NOSE must point (red ring on the
// screen circle).  Far from the target, bank-to-turn steers the flight path: in
// level flight the nose sits above the flight path by the 1 G trim alpha, so the
// flight-path target is lowered by that trim alpha about the body right axis.  This
// offset fades out with bank (full below 8 deg bank, zero above 25 deg): while
// banked the turn stays a pure flight-path pursuit, so the fast pull does not feed
// alpha back into the target and cannot oscillate.  Near level flight a small lift
// demand pointing below the wings is flown by pushing (negative alpha) instead of
// rolling inverted.
// Capture: when the nose is within `captureOn` degrees of the target (aim locked
// or nose already on the circle), OR the flight path is within `captureV` degrees
// of the target, bank-to-turn ends.  The controller rolls the wings level and points
// the nose straight at the target with damped pitch/yaw body rates; the flight path
// then follows the nose as alpha unwinds.  This holds the nose on the circle with
// zero bank and no roll after the aim lock, and stops a low-speed turn from
// overshooting and rolling inverted to reverse.  The flight-path gate keeps a
// normal turn a real banked turn until the turn is nearly finished.
// Without cfg.nose, target is a flight-path direction.
export function pursuitRates(st, target, cfg) {
  const v = st.vel;
  const V = vlen(v);
  const q = st.q;
  const f = qrot(q, [1, 0, 0]);
  const ub = qrot(q, [0, 0, -1]);
  let d = vnorm(target);
  if (cfg.nose && V > 25) {
    const bank = Math.atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
    const k = clamp((25 * DEG - Math.abs(bank)) / (17 * DEG), 0, 1);
    if (k > 0) {
      // 1 G trim alpha: the steady offset between velocity and nose.  Using the
      // trim value (not the current pull alpha) keeps the offset small and static,
      // so a hard low-speed pull cannot feed alpha back into the target.
      const qb = st.qbar > 1 ? st.qbar : 0.5 * 1.225 * V * V;
      const a1G = alphaForCL((st.mass * CONST.g) / Math.max(qb * CONST.S, 1));
      d = vnorm(rotAxis(d, qrot(q, [0, 1, 0]), -k * a1G));
    }
  }
  const yawLim = cfg.yawMax || 0.35;
  const yawCmd = clamp((cfg.yawIn || 0) * yawLim, -yawLim, yawLim);
  if (cfg.nose) {
    // Final capture: nose and flight path are both close to the target.  Level the
    // wings and aim the nose directly instead of bank-to-turn (see header comment).
    const t = vnorm(target);
    const eN = Math.acos(clamp(dot(f, t), -1, 1));
    const eV = Math.acos(clamp(dot(vnorm(v), t), -1, 1));
    const onNose = eN < (cfg.captureOn ?? 2) * DEG;
    const nearPath = eV < (cfg.captureV ?? 6) * DEG;
    if (onNose || nearPath) {
      const eb = qrotInv(q, cross(f, t));            // small rotation from nose to target, body axes
      const p = st.omega || [0, 0, 0];                // body rates (physics omega is body-frame)
      const bankC = Math.atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
      const lvl = clamp(-cfg.kRoll * bankC - (cfg.kRollRate || 0) * p[0], -cfg.rollMax, cfg.rollMax);
      const aimK = 2 * cfg.kPitch;
      return {
        roll: lvl,
        pitch: clamp(aimK * eb[1] - 0.5 * p[1], -cfg.pitchMax, cfg.pitchMax),
        yaw: clamp(yawCmd + aimK * eb[2] - 0.5 * p[2], -yawLim, yawLim),
      };
    }
  }

  if (!(V > 25)) {
    // Too slow for aerodynamic turning: point the nose toward the target.
    const eb = qrotInv(q, cross(f, d));
    return {
      roll: 0,
      pitch: clamp(cfg.kPitch * 2 * eb[1], -cfg.pitchMax, cfg.pitchMax),
      yaw: clamp(yawCmd + cfg.kPitch * 2 * eb[2], -(cfg.yawMax || 0.35), cfg.yawMax || 0.35),
    };
  }

  const vh = [v[0] / V, v[1] / V, v[2] / V];
  const proj = dot(d, vh);
  let ev = [d[0] - vh[0] * proj, d[1] - vh[1] * proj, d[2] - vh[2] * proj];
  let evM = vlen(ev);
  if (evM < (cfg.dead !== undefined ? cfg.dead : (cfg.nose ? 0.016 : 0.02))) {
    // Target is (nearly) along the flight path: fly straight, no turn.
    // Small drags must still steer, so this deadband is only ~1 degree.
    if (proj > 0.5) {
      // Aligned: roll the wings level at the full roll command and unload to ~1 G
      // so the remaining bank does not keep turning the flight path past the aim.
      const bank = Math.atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
      const lvl = clamp(-cfg.kRoll * bank, -cfg.rollMax, cfg.rollMax);
      const qb = st.qbar > 1 ? st.qbar : 0.5 * 1.225 * V * V;
      const cl1 = (st.mass * CONST.g) / Math.max(qb * CONST.S, 1);
      const pitch = clamp(cfg.kPitch * (alphaForCL(cl1) - (st.alpha || 0)), -cfg.pitchMax, cfg.pitchMax);
      return { roll: lvl, pitch, yaw: yawCmd };
    }
    let alt = [0, 0, -1];
    ev = [alt[0] - vh[0] * dot(alt, vh), alt[1] - vh[1] * dot(alt, vh), alt[2] - vh[2] * dot(alt, vh)];
    evM = vlen(ev);
    if (evM < 1e-4) {
      alt = [0, 1, 0];
      ev = [alt[0] - vh[0] * dot(alt, vh), alt[1] - vh[1] * dot(alt, vh), alt[2] - vh[2] * dot(alt, vh)];
      evM = vlen(ev);
    }
  }

  const gvec = [0, 0, CONST.g];
  const gp = dot(gvec, vh);
  const qbar = st.qbar > 1 ? st.qbar : 0.5 * 1.225 * V * V;

  // Actual flight-path rotation rate right now (omW / V): body-up projected lift minus
  // the gravity component it cancels, from the lift the aircraft actually has.
  const ubPerp = [ub[0] - vh[0] * dot(ub, vh), ub[1] - vh[1] * dot(ub, vh), ub[2] - vh[2] * dot(ub, vh)];
  const ubN = vnorm(ubPerp);
  const clNow = st.cl !== undefined ? st.cl : 0;
  const aLiftNow = (qbar * CONST.S * clNow) / st.mass;
  const aLiftAct = [ubN[0] * aLiftNow, ubN[1] * aLiftNow, ubN[2] * aLiftNow];
  const gPerp = [gvec[0] - vh[0] * gp, gvec[1] - vh[1] * gp, gvec[2] - vh[2] * gp];
  const aNet = [aLiftAct[0] - gPerp[0], aLiftAct[1] - gPerp[1], aLiftAct[2] - gPerp[2]];
  const omW = cross(vh, aNet); // flight-path rotation rate vector = omW / V

  // Desired lateral acceleration to rotate the flight path toward the target,
  // minus the gravity component that lift must cancel.
  // Optional damping (cfg.kDamp, rad/s per rad/s): subtract the part of the current
  // flight-path turn rate that is already closing the error, so an absolute target
  // (the 3D page circle) converges to zero error without overshoot or roll oscillation.
  // Damping scales with the angular error so large errors still command full load.
  // Load cap: mode G limit, and never more lift than the alpha cap can make at the
  // current dynamic pressure.  Capping the turn-rate command at the real lift limit
  // stops it winding up far past what the aircraft can fly at low speed (that made
  // the turn overshoot and roll 180 to reverse).
  const clLim = clForAlpha((cfg.alphaMax || 30 * DEG) / DEG);
  const liftMax = (qbar * CONST.S * clLim) / st.mass;
  const aMax = Math.min(cfg.nMax * CONST.g, liftMax);
  let aDes = [cfg.kTurn * V * ev[0], cfg.kTurn * V * ev[1], cfg.kTurn * V * ev[2]];
  if (cfg.kDamp) {
    const ang = Math.atan2(evM, proj);                  // angle between flight path and target
    const eu = [ev[0] / evM, ev[1] / evM, ev[2] / evM]; // unit error direction (perp. to vh)
    // angular rate of the flight path toward the target = (omW / V) . (vh x eu)
    const omegaE = dot(omW, cross(vh, eu)) / V;
    const rateMax = aMax / V;
    // desired turn rate to close the error, plus extra rate proportional to the
    // remaining rate error (damping).  The lateral acceleration IS the turn rate
    // (omega = a / V), so the damping adds to the desired rate; it must never be
    // subtracted from it, or the turn sags and never settles.
    // Rate command = turn-rate gain on the angle error, minus damping of the
    // flight-path turn rate that is already happening.  (The old form added
    // kDamp * wDes at zero rate, which doubled the initial command and made
    // the bank-to-turn overshoot into a full roll.)
    const rateCmd = clamp(cfg.kTurn * ang - cfg.kDamp * omegaE, -rateMax, rateMax);
    aDes = [rateCmd * V * eu[0], rateCmd * V * eu[1], rateCmd * V * eu[2]];
  }
  const aDesCmd = aDes.slice(); // commanded lateral acceleration (drives the turn)
  const aLift = [aDes[0] - (gvec[0] - vh[0] * gp), aDes[1] - (gvec[1] - vh[1] * gp), aDes[2] - (gvec[2] - vh[2] * gp)];
  let aMag = vlen(aLift);
  if (aMag > aMax) { const k = aMax / aMag; aLift[0] *= k; aLift[1] *= k; aLift[2] *= k; aMag = aMax; }

  // Required lift coefficient -> alpha command.
  const CLreq = (st.mass * aMag) / Math.max(qbar * CONST.S, 1);

  // Roll so body-up (lift direction) points along the desired lift vector.
  let lhat, pushSign = 1;
  if (cfg.nose && aMag < 0.1 * CONST.g) {
    // Nearly zero load needed (push release): keep the wings as they are; the
    // direction of a near-zero lift vector is meaningless and would chatter the roll.
    lhat = ub.slice();
  } else {
    lhat = aMag > 0.2 ? [aLift[0] / aMag, aLift[1] / aMag, aLift[2] / aMag] : [0, 0, -1];
    // A small lift demand pointing clearly below the wings is flown by pushing
    // with negative alpha while the wings stay level, instead of rolling inverted
    // to pull toward it.
    if (cfg.nose && dot(lhat, ub) < -0.35 && CLreq < 0.6) {
      pushSign = -1;
      lhat = [-lhat[0], -lhat[1], -lhat[2]];
    }
  }
  let lProj = [lhat[0] - f[0] * dot(lhat, f), lhat[1] - f[1] * dot(lhat, f), lhat[2] - f[2] * dot(lhat, f)];
  if (vlen(lProj) < 1e-3) {
    // Target lift vector is along the nose: use the velocity-perpendicular part.
    lProj = [-vh[0] * dot(ub, vh), -vh[1] * dot(ub, vh), -vh[2] * dot(ub, vh)];
    if (vlen(lProj) < 1e-3) lProj = ub.slice();
  }
  lProj = vnorm(lProj);
  const rollErr = Math.atan2(dot(cross(ub, lProj), f), dot(ub, lProj));
  const bank = Math.atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
  const bankExcess = bank - clamp(bank, -1.0, 1.0);
  const omB = qrotInv(q, [omW[0] / V, omW[1] / V, omW[2] / V]);
  const pCmd = clamp(cfg.kRoll * rollErr - (cfg.kRollRate || 0) * omB[0] - 0.5 * bankExcess, -cfg.rollMax, cfg.rollMax);

  const alphaCmd = clamp(pushSign * alphaForCL(CLreq), -8 * DEG, cfg.alphaMax);

  // Pitch-rate feed-forward: rotate the body with the flight path at the lift the
  // aircraft actually has now.  This removes the turn-rate droop of a pure
  // proportional alpha loop without over-pitching past the alpha command.
  // Body-rate feed-forward is only for the continuous-turn controller (no kDamp).
  // With a fixed aim target (kDamp set, as on the 3D page) feeding the flight-path
  // pitch rate back made the pitch loop keep pulling after the turn was finished,
  // which caused the bank-to-turn overshoot into a full roll.
  // Pitch-rate feed-forward from the COMMANDED flight-path turn (not the current
  // one): in a steady banked turn the body must pitch at the commanded turn rate
  // about its right axis.  Without it the P loop leaves alpha several degrees
  // below the command at high turn rate (lift droop: instructor settled at ~6 G
  // instead of its limit).  The command falls to zero when the target is reached,
  // so it cannot keep pulling past the target like feeding the actual turn rate did.
  let qFF = 0, rFF = 0;
  if (!cfg.kDamp) {
    // Continuous-turn controller (fixed angle off the flight path, tests 04):
    // feed the actual flight-path pitch rate forward.
    qFF = clamp(omB[1], -cfg.pitchMax, cfg.pitchMax);
  } else if (cfg.ff !== false && aDesCmd) {
    const by = qrot(q, [0, 1, 0]);
    const bz = qrot(q, [0, 0, 1]);
    // Only the turn the commanded alpha can actually produce (no feed-forward beyond
    // the alpha cap, or alpha would overshoot the cap before the P loop pulls back).
    const clAvail = clForAlpha(Math.abs(alphaCmd) / DEG);
    const liftAvail = (qbar * CONST.S * clAvail) / st.mass;
    const kFF = clamp(liftAvail / Math.max(aMag, 1e-6), 0, 1);
    const wW = cross(vh, aDesCmd);
    wW[0] /= V; wW[1] /= V; wW[2] /= V; // flight-path turn rate vector, rad/s
    qFF = clamp(kFF * dot(wW, by), -cfg.pitchMax, cfg.pitchMax);
    if (cfg.ffYaw) rFF = clamp(kFF * dot(wW, bz), -(cfg.yawMax || 0.35), cfg.yawMax || 0.35);
  }
  const qCmd = clamp(qFF + cfg.kPitch * (alphaCmd - (st.alpha || 0)), -cfg.pitchMax, cfg.pitchMax);

  return { roll: pCmd, pitch: qCmd, yaw: clamp(yawCmd + rFF, -yawLim, yawLim) };
}
