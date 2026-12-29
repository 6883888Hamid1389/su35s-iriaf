// Collision, CCD and component damage for the Su-35 (pure JS; no Three, no DOM).
// World frame used here = Three frame: x right, y up, z forward (aircraft nose +z).
// Aircraft-local parts are expressed in planeGroup local metres (x left, y up, z forward).
import { terrainHeight } from './terrain.js';

export const COL = {
  fixedStep: 1 / 120,      // s, physics step (<= 0.01)
  skin: 0.03,              // m, contact margin / skin width
  solverIterations: 12,    // iterative depenetration passes (>= 12)
  sleepSpeed: 0.15,        // m/s, debris below this speed goes to sleep
  bounce: 0.12,            // physics material restitution (near 0)
  friction: 0.85,          // physics material friction (ground/debris)
  groundScratch: 5,        // m/s: below this only scratches
  groundHigh: 15,          // m/s: the touching part detaches
  groundExtreme: 30,       // m/s: full shatter
  heavyMassRatio: 5,       // a body heavier than 5x the aircraft counts as heavy
  heavyExplode: 20,        // m/s against a heavy body (mass > 5x aircraft)
  heavyShatter: 40,        // m/s: full shatter
  contactPen: 0.22,        // m, a body part must sink this far into ground to count as contact
  partNeighborDamage: 22,  // hp lost by neighbours when a part tears off
};

// Compound collider: each part has one or more spheres { c: centre, r: radius } and its own health.
export const AIRCRAFT_PARTS = [
  { id: 'Nose',    hp: 45,  colliders: [{ c: [0, 0.2, 8.4], r: 1.15 }] },
  { id: 'Cockpit', hp: 55,  colliders: [{ c: [0, 0.9, 6.0], r: 1.05 }] },
  { id: 'WingL',   hp: 70,  colliders: [{ c: [-2.7, 0.3, 0.3], r: 1.25 }, { c: [-5.0, 0.3, 0.2], r: 1.25 }, { c: [-6.8, 0.2, 0.5], r: 0.8 }] },
  { id: 'WingR',   hp: 70,  colliders: [{ c: [2.7, 0.3, 0.3], r: 1.25 }, { c: [5.0, 0.3, 0.2], r: 1.25 }, { c: [6.8, 0.2, 0.5], r: 0.8 }] },
  { id: 'Tail',    hp: 60,  colliders: [{ c: [0, 1.25, -8.4], r: 0.95 }, { c: [-3.3, 1.15, -8.0], r: 0.95 }, { c: [3.3, 1.15, -8.0], r: 0.95 }] },
  { id: 'EngineL', hp: 80,  colliders: [{ c: [-1.2, -0.05, -4.9], r: 1.0 }, { c: [-1.2, -0.05, -6.2], r: 0.85 }] },
  { id: 'EngineR', hp: 80,  colliders: [{ c: [1.2, -0.05, -4.9], r: 1.0 }, { c: [1.2, -0.05, -6.2], r: 0.85 }] },
  { id: 'Fuselage', hp: 140, colliders: [{ c: [0, 0.25, 1.4], r: 1.25 }, { c: [0, 0.2, -2.2], r: 1.25 }, { c: [0, 0.1, 4.0], r: 1.05 }] },
];
const NEIGHBORS = {
  Nose: ['Cockpit'], Cockpit: ['Nose', 'Fuselage'], WingL: ['Fuselage'], WingR: ['Fuselage'],
  Tail: ['Fuselage', 'EngineL', 'EngineR'], EngineL: ['Tail'], EngineR: ['Tail'], Fuselage: [],
};

// Quaternion [x, y, z, w] rotates vector v.
export function qrot3(q, v) {
  const x = q[0], y = q[1], z = q[2], w = q[3];
  const vx = v[0], vy = v[1], vz = v[2];
  const ix = w * vx + y * vz - z * vy, iy = w * vy + z * vx - x * vz;
  const iz = w * vz + x * vy - y * vx, iw = -x * vx - y * vy - z * vz;
  return [
    ix * w + iw * -x + iy * -z - iz * -y,
    iy * w + iw * -y + iz * -x - ix * -z,
    iz * w + iw * -z + ix * -y - iy * -x,
  ];
}

// Sphere vs AABB. Returns push depth along the separation normal (0 if apart).
export function sphereAABB(c, r, min, max) {
  const cx = Math.max(min[0], Math.min(c[0], max[0]));
  const cy = Math.max(min[1], Math.min(c[1], max[1]));
  const cz = Math.max(min[2], Math.min(c[2], max[2]));
  const dx = c[0] - cx, dy = c[1] - cy, dz = c[2] - cz;
  const d2 = dx * dx + dy * dy + dz * dz;
  if (d2 > r * r) return { depth: 0, nx: 0, ny: 0, nz: 0 };
  if (d2 > 1e-10) {
    const d = Math.sqrt(d2);
    return { depth: r - d, nx: dx / d, ny: dy / d, nz: dz / d };
  }
  // centre inside the box: push out along the nearest face
  const px = Math.min(c[0] - min[0], max[0] - c[0]);
  const py = Math.min(c[1] - min[1], max[1] - c[1]);
  const pz = Math.min(c[2] - min[2], max[2] - c[2]);
  if (px <= py && px <= pz) return { depth: r + px, nx: c[0] - min[0] < max[0] - c[0] ? -1 : 1, ny: 0, nz: 0 };
  if (py <= pz) return { depth: r + py, nx: 0, ny: c[1] - min[1] < max[1] - c[1] ? -1 : 1, nz: 0 };
  return { depth: r + pz, nx: 0, ny: 0, nz: c[2] - min[2] < max[2] - c[2] ? -1 : 1 };
}

// Continuous (swept) sphere vs AABB: segment p0 -> p0+seg, sphere radius r.
// Returns the entry fraction t in [0, 1], or null.  A start inside the expanded box gives 0.
export function sweepSphereAABB(p0, seg, r, min, max) {
  let t0 = 0, t1 = 1;
  for (let i = 0; i < 3; i++) {
    const a = p0[i], d = seg[i];
    const lo = min[i] - r, hi = max[i] + r;
    if (Math.abs(d) < 1e-9) {
      if (a < lo || a > hi) return null;
    } else {
      let ta = (lo - a) / d, tb = (hi - a) / d;
      if (ta > tb) { const s = ta; ta = tb; tb = s; }
      if (ta > t0) t0 = ta;
      if (tb < t1) t1 = tb;
      if (t0 > t1) return null;
    }
  }
  return t0;
}

// Segment test for bullets (CCD): terrain first, then static colliders.
export function bulletHit(p0, p1, colliders) {
  let best = null;
  const steps = 20;
  for (let i = 1; i <= steps; i++) {
    const t = i / steps;
    const x = p0[0] + (p1[0] - p0[0]) * t, y = p0[1] + (p1[1] - p0[1]) * t, z = p0[2] + (p1[2] - p0[2]) * t;
    if (y <= Math.max(terrainHeight(x, z), 0)) { best = { t: (i - 1) / steps, kind: 'ground' }; break; }
  }
  const seg = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
  for (const box of colliders || []) {
    const t = sweepSphereAABB(p0, seg, 0.06, box.min, box.max);
    if (t !== null && (!best || t < best.t)) best = { t, kind: box.kind || 'object', box };
  }
  if (best) best.point = [p0[0] + seg[0] * best.t, p0[1] + seg[1] * best.t, p0[2] + seg[2] * best.t];
  return best;
}

// Debris rigid body step: gravity, ground contact with restitution ~0, friction, sleep threshold.
export function stepDebris(d, dt, sleepSpeed = COL.sleepSpeed) {
  if (d.sleep) return;
  d.vel[1] -= 9.81 * dt;
  d.pos[0] += d.vel[0] * dt; d.pos[1] += d.vel[1] * dt; d.pos[2] += d.vel[2] * dt;
  const gy = Math.max(terrainHeight(d.pos[0], d.pos[2]), 0);
  if (d.pos[1] < gy) {
    d.pos[1] = gy;
    if (d.vel[1] < 0) d.vel[1] = -d.vel[1] * COL.bounce;
    d.vel[0] *= 1 - COL.friction * Math.min(1, dt * 8); d.vel[2] *= 1 - COL.friction * Math.min(1, dt * 8);
    d.spin *= 0.9;
    if (Math.hypot(d.vel[0], d.vel[1], d.vel[2]) < sleepSpeed) { d.sleep = true; d.vel[0] = d.vel[1] = d.vel[2] = 0; }
  }
}

export class DamageSystem {
  constructor(parts = AIRCRAFT_PARTS) {
    this.parts = parts.map((p) => ({ ...p, hp: p.hp, maxHp: p.hp, detached: false, cooldown: 0, scratch: 0 }));
    this.reset();
  }
  reset() {
    for (const p of this.parts) { p.hp = p.maxHp; p.detached = false; p.cooldown = 0; p.scratch = 0; }
    this.exploded = false; this.crashed = false; this.damageTotal = 0;
  }
  get(id) { return this.parts.find((p) => p.id === id); }
  alive() { return this.parts.filter((p) => !p.detached).length; }

  report(part, amount, impact, events) {
    if (part.detached || amount <= 0) return;
    part.hp = Math.max(0, part.hp - amount);
    this.damageTotal += amount;
    events.push({ type: 'damage', part: part.id, hp: part.hp, amount, impact });
    if (part.hp <= 0) {
      part.detached = true;
      events.push({ type: 'detach', part: part.id });
      for (const n of NEIGHBORS[part.id] || []) {
        const q = this.get(n);
        if (!q || q.detached) continue;
        q.hp = Math.max(0, q.hp - COL.partNeighborDamage);
        if (q.hp <= 0) { q.detached = true; events.push({ type: 'detach', part: n }); }
      }
    }
  }
  shatter(events, why) {
    if (this.exploded) return;
    this.exploded = true;
    for (const p of this.parts) if (!p.detached) { p.detached = true; p.hp = 0; events.push({ type: 'detach', part: p.id }); }
    events.push({ type: 'shatter', why });
  }

  // s = { pos:[x,y,z], prevPos, q:[x,y,z,w], vel:[vx,vy,vz], angVel, verticalImpact, onGround, colliders, mass }
  update(dt, s) {
    const events = [];
    let push = null;
    if (this.exploded) return { events, push };
    const [px, py, pz] = s.pos, q = s.q, v = s.vel, w = s.angVel || [0, 0, 0];
    // --- 1. Ground contact for each compound collider (localised damage) ---
    // While the wheels carry the fighter on the runway (onGround, no hard vertical
    // impact) the other parts never take scratch damage: a banked roll or take-off
    // rotation is supported by the ground shape, not punished as a crash.
    const rolling = !!s.onGround && (s.verticalImpact || 0) <= COL.groundScratch;
    let lowest = 1e9;
    const bottoms = [];
    for (const part of this.parts) {
      if (part.detached) continue;
      part.cooldown = Math.max(0, part.cooldown - dt);
      let pmin = 1e9;
      for (const c of part.colliders) {
        const wc = qrot3(q, c.c);
        const cx = px + wc[0], cy = py + wc[1], cz = pz + wc[2];
        const gy = Math.max(terrainHeight(cx, cz), 0);
        const bottom = cy - c.r;
        if (bottom < pmin) pmin = bottom;
        const pen = gy + COL.skin - bottom;
        if (pen > COL.contactPen) {
          // velocity of the contact point: v + w x r
          const r = [wc[0], wc[1] - c.r, wc[2]];
          const vp = [
            v[0] + w[1] * r[2] - w[2] * r[1],
            v[1] + w[2] * r[0] - w[0] * r[2],
            v[2] + w[0] * r[1] - w[1] * r[0],
          ];
          const hs = Math.hypot(vp[0], vp[2]);
          if (hs > 2.5 && !rolling) {
            const rate = hs * (2.0 + pen * 3.0);
            this.report(part, rate * dt, hs, events);
          }
          if (!rolling) {
            part.scratch += hs * dt;
            if (pen > 0.9 && hs > COL.groundExtreme) this.shatter(events, 'ground');
          }
        }
      }
      bottoms.push([part, pmin]);
      if (pmin < lowest) lowest = pmin;
    }
    // Vertical touchdown impact (hard landing / belly landing)
    const vi = s.verticalImpact || 0;
    if (vi > COL.groundScratch && !this.exploded) {
      if (vi > COL.groundExtreme) this.shatter(events, 'ground-impact');
      else {
        const touching = bottoms.filter((b) => b[1] < lowest + 0.14).map((b) => b[0]);
        for (const part of touching) {
          if (part.detached) continue;
          if (vi > COL.groundHigh) { part.hp = 0; this.report(part, 1e6, vi, events); }
          else this.report(part, (vi - COL.groundScratch) * 7.5, vi, events);
        }
      }
    }
    // --- 2. CCD sweep of every collider sphere against heavy static colliders ---
    if (s.colliders && s.prevPos && !this.exploded) {
      const a = s.prevPos, b = s.pos;
      const seg = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
      let best = null;
      for (const part of this.parts) {
        if (part.detached) continue;
        for (const c of part.colliders) {
          const off = qrot3(q, c.c);
          const p0 = [a[0] + off[0], a[1] + off[1], a[2] + off[2]];
          for (const box of s.colliders) {
            const t = sweepSphereAABB(p0, seg, c.r + COL.skin, box.min, box.max);
            if (t !== null && (!best || t < best.t)) best = { t, part, box };
          }
        }
      }
      if (best) {
        const speed = Math.hypot(v[0], v[1], v[2]);
        const heavy = (best.box.mass || 1e9) > COL.heavyMassRatio * (s.mass || 24000);
        if (speed > COL.heavyShatter || (heavy && speed > COL.heavyExplode)) this.shatter(events, 'collision');
        else if (speed > COL.groundScratch) this.report(best.part, (speed - COL.groundScratch) * 6, speed, events);
        push = [b[0] - seg[0] * (1 - best.t), b[1] - seg[1] * (1 - best.t), b[2] - seg[2] * (1 - best.t)];
        events.push({ type: 'hit-static', part: best.part.id, box: best.box.name || 'object', speed });
      }
    }
    // --- 3. Depenetration: iterative separation from static colliders ---
    if (s.colliders && !events.some((e) => e.type === 'shatter')) {
      const cur = [px, py, pz];
      const total = [0, 0, 0];
      for (let it = 0; it < COL.solverIterations; it++) {
        let moved = false;
        for (const part of this.parts) {
          if (part.detached) continue;
          for (const c of part.colliders) {
            const wc = qrot3(q, c.c);
            const cc = [cur[0] + wc[0], cur[1] + wc[1], cur[2] + wc[2]];
            for (const box of s.colliders) {
              const d = sphereAABB(cc, c.r + COL.skin, box.min, box.max);
              if (d.depth > 0.001) {
                cur[0] += d.nx * d.depth; cur[1] += d.ny * d.depth; cur[2] += d.nz * d.depth;
                total[0] += d.nx * d.depth; total[1] += d.ny * d.depth; total[2] += d.nz * d.depth;
                moved = true;
                if (d.depth > 0.25 && Math.hypot(v[0], v[1], v[2]) > COL.heavyExplode * 0.5) this.shatter(events, 'collision');
              }
            }
          }
        }
        if (!moved) break;
      }
      if (total[0] || total[1] || total[2]) push = push || total;
    }
    return { events, push };
  }
}
