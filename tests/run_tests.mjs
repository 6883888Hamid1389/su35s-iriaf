// Automated engineering tests for the Su-35S flight model.
// Run: npm test  (node tests/run_tests.mjs)
// Every test drives the real FlightModel and writes CSV data + SVG charts.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { FlightModel, CONST } from '../sim/physics.js';
import { pursuitRates } from '../sim/pursuit.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const DATA = path.join(__dirname, 'data');
const CHARTS = path.join(__dirname, 'charts');
fs.mkdirSync(DATA, { recursive: true });
fs.mkdirSync(CHARTS, { recursive: true });

const DEG = Math.PI / 180;
const RAD = 180 / Math.PI;
const clamp = (x, a, b) => x < a ? a : (x > b ? b : x);
const fmt = (x, n = 1) => (Number.isFinite(x) ? x.toFixed(n) : String(x));
const wrap360 = (a) => ((a % 360) + 360) % 360;

// --- model setup helpers ------------------------------------------------------------
function init(o = {}) {
  const m = new FlightModel();
  m.reset();
  m.setEnvironment({ wind: o.wind || [0, 0, 0], turbulence: o.turb || 0 });
  m.setFuel(o.fuel ?? 7000);
  m.pos = [0, 0, -(o.alt ?? 2000)];
  m.vel = [o.V ?? 200, 0, 0];
  const sp = o.spool !== undefined ? o.spool : 0.7;
  for (const e of [m.engineL, m.engineR]) { e.spool = sp; e.rpm = CONST.idleRpm + (100 - CONST.idleRpm) * sp; }
  if (o.throttle !== undefined) m.throttle = o.throttle;
  return m;
}

function quatNorm(q) { return Math.hypot(q[0], q[1], q[2], q[3]); }
function finiteTelemetry(T) {
  const keys = ['alt', 'tasKmh', 'iasKmh', 'mach', 'vsMs', 'alphaDeg', 'betaDeg', 'pitchDeg', 'rollDeg', 'gForce', 'fuel'];
  return keys.every(k => Number.isFinite(T[k]));
}
function groundTrackDeg(m) { return wrap360(Math.atan2(m.vel[1], m.vel[0]) * RAD); }
function headingDot(m, h0) {
  const h = Math.atan2(m.vel[1], m.vel[0]);
  // heading vs initial +X (north)
  return Math.cos(h - h0);
}

class Rec {
  constructor(m, name, dt = 0.25) { this.m = m; this.name = name; this.dt = dt; this.next = 0; this.rows = []; }
  maybe(t) { if (t + 1e-9 >= this.next) { this.record(t); this.next += this.dt; } }
  record(t) {
    const m = this.m, T = m.telemetry();
    this.rows.push({
      t: +t.toFixed(3), x: +m.pos[0].toFixed(2), y: +m.pos[1].toFixed(2), z: +m.pos[2].toFixed(2),
      alt: +T.alt.toFixed(1), tasKmh: +T.tasKmh.toFixed(1), iasKmh: +T.iasKmh.toFixed(1), mach: +T.mach.toFixed(3),
      vsMs: +T.vsMs.toFixed(2), aoaDeg: +T.alphaDeg.toFixed(2), betaDeg: +T.betaDeg.toFixed(2),
      pitchDeg: +T.pitchDeg.toFixed(2), rollDeg: +T.rollDeg.toFixed(2), headingDeg: +T.headingDeg.toFixed(2),
      gForce: +T.gForce.toFixed(3), rollRateDeg: +T.rollRateDeg.toFixed(2), pitchRateDeg: +T.pitchRateDeg.toFixed(2),
      yawRateDeg: +T.yawRateDeg.toFixed(2), rollTotalDeg: +T.rollTotalDeg.toFixed(2),
      pitchTotalDeg: +T.pitchTotalDeg.toFixed(2), yawTotalDeg: +T.yawTotalDeg.toFixed(2),
      rpm: +T.rpm.toFixed(1), thrust: +T.thrust.toFixed(0), fuelKg: +T.fuel.toFixed(1),
      ab: T.afterburner ? 1 : 0, tvc: T.tvc ? 1 : 0, nozzlePitchDeg: +T.nozzlePitchDeg.toFixed(2),
      qw: +m.q[0].toFixed(6), qx: +m.q[1].toFixed(6), qy: +m.q[2].toFixed(6), qz: +m.q[3].toFixed(6),
    });
  }
  save() {
    if (!this.rows.length) return;
    const keys = Object.keys(this.rows[0]);
    const csv = [keys.join(','), ...this.rows.map(r => keys.map(k => r[k]).join(','))].join('\n') + '\n';
    fs.writeFileSync(path.join(DATA, this.name + '.csv'), csv);
  }
}

function writeChart(name, title, xs, series) {
  const W = 880, panelH = 112, top = 38, left = 68, right = 18, bottom = 16;
  const H = top + series.length * panelH + bottom;
  const plotW = W - left - right;
  const minX = Math.min(...xs), maxX = Math.max(...xs) || 1;
  const X = (x) => left + ((x - minX) / (maxX - minX || 1)) * plotW;
  let out = `<svg xmlns="http://www.w3.org/2000/svg" width="${W}" height="${H}" viewBox="0 0 ${W} ${H}" font-family="Arial, sans-serif">`;
  out += `<rect width="${W}" height="${H}" fill="#0e141b"/><text x="12" y="22" fill="#cfe2f3" font-size="15" font-weight="bold">${title}</text>`;
  series.forEach((s, idx) => {
    const y0 = top + idx * panelH + 18;
    const ph = panelH - 34;
    const ys = s.ys;
    let mn = Math.min(...ys), mx = Math.max(...ys);
    if (mn === mx) { mn -= 1; mx += 1; }
    const Y = (v) => y0 + ph - ((v - mn) / (mx - mn)) * ph;
    out += `<rect x="${left}" y="${y0}" width="${plotW}" height="${ph}" fill="#131d28" stroke="#26384a"/>`;
    for (let g = 0; g <= 2; g++) {
      const gy = y0 + (ph * g) / 2;
      out += `<line x1="${left}" y1="${gy}" x2="${left + plotW}" y2="${gy}" stroke="#223140" stroke-width="1"/>`;
    }
    let d = '';
    for (let i = 0; i < xs.length; i++) {
      d += (i ? 'L' : 'M') + X(xs[i]).toFixed(1) + ',' + Y(ys[i]).toFixed(1);
    }
    out += `<path d="${d}" fill="none" stroke="${s.color || '#6fb4e8'}" stroke-width="2"/>`;
    out += `<text x="${left + 6}" y="${y0 + 13}" fill="${s.color || '#6fb4e8'}" font-size="12">${s.label}  [min ${mn.toFixed(2)}, max ${mx.toFixed(2)}]</text>`;
    out += `<text x="${left}" y="${y0 + ph + 12}" fill="#7f98ad" font-size="10">${minX.toFixed(1)}s</text>`;
    out += `<text x="${left + plotW}" y="${y0 + ph + 12}" fill="#7f97ad" font-size="10" text-anchor="end">${maxX.toFixed(1)}s</text>`;
  });
  out += '</svg>';
  fs.writeFileSync(path.join(CHARTS, name + '.svg'), out);
}

const results = [];
function recordResult(name, title, pass, metrics, notes = '') {
  results.push({ name, title, pass: !!pass, metrics, notes });
  console.log((pass ? 'PASS ' : 'FAIL ') + name + ' | ' + title + ' | ' + notes);
  if (!pass) console.log('   metrics:', JSON.stringify(metrics));
}

// --- Test 1: straight flight, low and high speed -----------------------------------
function test01() {
  const rows = [];
  for (const [V, label] of [[120, 'low'], [280, 'high']]) {
    const m = init({ V, alt: 3000, fuel: 8000, spool: 0.85, throttle: 0.85 });
    const rec = new Rec(m, '01_straight_' + label, 0.25);
    const alt0 = -m.pos[2];
    for (let i = 0; i < 10 * 120; i++) {
      const t = i / 120, T = m.telemetry();
      const qCmd = clamp(-0.012 * T.vsMs - 0.00025 * (T.alt - alt0), -0.35, 0.35);
      m.step(1 / 120, { rates: { roll: 0, pitch: qCmd, yaw: 0 }, throttle: 0.85, tvc: false });
      rec.maybe(t);
    }
    rec.save();
    const T = m.telemetry();
    rows.push({ label, V0: V * 3.6, tas: T.tasKmh, ias: T.iasKmh, mach: T.mach, alt: T.alt, dAlt: T.alt - alt0, vs: T.vsMs, aoa: T.alphaDeg, g: T.gForce, fuel: T.fuel });
  }
  const ok = rows.every(r => Math.abs(r.dAlt) < 150 && Math.abs(r.vs) < 6 && r.aoa > -5 && r.aoa < 25 && r.g > 0.6 && r.g < 2.5);
  recordResult('01-straight', 'پرواز مستقیم سرعت کم و بالا (10s هر کدام)', ok,
    { low: rows[0], high: rows[1] },
    `low: ${fmt(rows[0].tas,0)} km/h, dAlt ${fmt(rows[0].dAlt,0)} m, AoA ${fmt(rows[0].aoa,1)}° | high: ${fmt(rows[1].tas,0)} km/h, dAlt ${fmt(rows[1].dAlt,0)} m, AoA ${fmt(rows[1].aoa,1)}°`);
  return ok;
}

// --- Test 2: acceleration dry vs afterburner ---------------------------------------
function test02() {
  const out = {};
  for (const [thr, label] of [[0.8, 'dry'], [1.0, 'ab']]) {
    const m = init({ V: 180, alt: 3000, fuel: 8000, spool: 0.7, throttle: thr });
    const rec = new Rec(m, '02_accel_' + label, 0.25);
    const alt0 = -m.pos[2];
    for (let i = 0; i < 15 * 120; i++) {
      const t = i / 120, T = m.telemetry();
      const qCmd = clamp(-0.012 * T.vsMs - 0.00025 * (T.alt - alt0), -0.35, 0.35);
      m.step(1 / 120, { rates: { roll: 0, pitch: qCmd, yaw: 0 }, throttle: thr, tvc: false });
      rec.maybe(t);
    }
    rec.save();
    const T = m.telemetry();
    out[label] = { tas: T.tasKmh, mach: T.mach, fuelUsed: 8000 - T.fuel, ab: T.afterburner, thrust: T.thrust, rpm: T.rpm, alt: T.alt };
  }
  const ok = out.ab.tas > out.dry.tas + 20 && out.ab.fuelUsed > out.dry.fuelUsed && out.ab.ab && !out.dry.ab;
  recordResult('02-accel', 'شتاب‌گیری موتور عادی در برابر پس‌سوز (15s)', ok, out,
    `dry ${fmt(out.dry.tas,0)} km/h (${fmt(out.dry.fuelUsed,0)} kg) | AB ${fmt(out.ab.tas,0)} km/h (${fmt(out.ab.fuelUsed,0)} kg), Mach ${fmt(out.ab.mach,2)}`);
  return ok;
}

// --- Test 3: climb and energy ------------------------------------------------------
function test03() {
  function runClimb(climb) {
    const m = init({ V: 220, alt: 2000, fuel: 8000, spool: 0.95, throttle: 1.0 });
    const rec = new Rec(m, climb ? '03_climb' : '03_level_ab', 0.25);
    const alt0 = -m.pos[2], E0 = 9.81 * alt0 + 0.5 * 220 * 220;
    for (let i = 0; i < 15 * 120; i++) {
      const t = i / 120;
      const pitch = climb ? (t < 3 ? 0.12 : 0) : 0;
      m.step(1 / 120, { rates: { roll: 0, pitch, yaw: 0 }, throttle: 1, tvc: false });
      rec.maybe(t);
    }
    rec.save();
    const T = m.telemetry();
    const E = 9.81 * T.alt + 0.5 * T.tasMs * T.tasMs;
    return { alt: T.alt, altGain: T.alt - alt0, tas: T.tasKmh, fuelUsed: 8000 - T.fuel, E, dE: E - E0, aoa: T.alphaDeg, g: T.gForce };
  }
  const climb = runClimb(true), level = runClimb(false);
  const ok = climb.altGain > 100 && climb.dE > level.dE - 1e5 && Number.isFinite(climb.dE);
  recordResult('03-climb', 'اوج‌گیری و مصرف انرژی (15s، AB)', ok, { climb, level },
    `climb: +${fmt(climb.altGain,0)} m, ${fmt(climb.tas,0)} km/h, fuel ${fmt(climb.fuelUsed,0)} kg | level AB: ${fmt(level.tas,0)} km/h`);
  return ok;
}

// --- Test 4: sustained full-deflection turns at different speeds --------------------
// Drives the same pursuit controller as the 3D page (circle at the screen edge): target on
// the horizon 20 deg to the right of the current flight path, realistic mode limits
// (9 G / 28 deg AoA), full afterburner. Turn rate is the integrated flight-path heading rate.
const TURN_CFG = { kTurn: 5.0, nMax: 9.0, alphaMax: 28 * DEG, rollMax: 3.14, pitchMax: 0.60, kRoll: 4.2, kPitch: 3.0, yawMax: 0.40, yawIn: 0 };
function turnPilot(m, rec, duration) {
  const stats = { hdg: 0, sumG: 0, nG: 0, maxG: 0, maxAoa: 0, minAlt: 1e9, maxAlt: -1e9, prevH: null };
  for (let i = 0; i < duration * 120; i++) {
    const t = i / 120, T = m.telemetry();
    const h = Math.atan2(m.vel[1], m.vel[0]);
    const tgt = [Math.cos(h + 20 * DEG), Math.sin(h + 20 * DEG), 0]; // horizon, 20 deg right
    const rates = pursuitRates({
      vel: m.vel, q: m.q, omega: m.omega, alpha: T.alphaDeg * DEG, mass: m.mass,
      qbar: (m.tbl && m.tbl.qbar) || 0, cl: (m.tbl && m.tbl.CL) || 0,
    }, tgt, TURN_CFG);
    m.step(1 / 120, { rates, throttle: 1.0, tvc: false });
    rec.maybe(t);
    if (t >= 4) {
      const h2 = Math.atan2(m.vel[1], m.vel[0]);
      if (stats.prevH !== null) {
        let dh = h2 - stats.prevH; if (dh > Math.PI) dh -= 2 * Math.PI; if (dh < -Math.PI) dh += 2 * Math.PI;
        stats.hdg += dh * RAD;
      }
      stats.prevH = h2;
      const T1 = m.telemetry();
      stats.sumG += T1.gForce; stats.nG++;
      stats.maxG = Math.max(stats.maxG, T1.gForce); stats.maxAoa = Math.max(stats.maxAoa, T1.alphaDeg);
      stats.minAlt = Math.min(stats.minAlt, T1.alt); stats.maxAlt = Math.max(stats.maxAlt, T1.alt);
    }
  }
  return stats;
}
function test04() {
  const out = [];
  for (const V of [150, 220, 300]) {
    const m = init({ V, alt: 3000, fuel: 7000, spool: 0.9, throttle: 1.0 });
    const rec = new Rec(m, '04_turn_' + V, 0.25);
    const s = turnPilot(m, rec, 14);
    rec.save();
    const T = m.telemetry();
    const turnRate = s.hdg / 10;
    out.push({ V0: V * 3.6, tas: T.tasKmh, bank: T.rollDeg, hdgChange: s.hdg, turnRateDegS: turnRate, radiusM: T.tasMs / Math.max(Math.abs(turnRate) * DEG, 1e-4), g: s.sumG / Math.max(s.nG, 1), maxG: s.maxG, maxAoA: s.maxAoa, alt: T.alt, altMin: s.minAlt, altMax: s.maxAlt, aoa: T.alphaDeg });
  }
  const ok = out.every(r => Math.abs(r.bank) > 60 && r.turnRateDegS > 12 && r.turnRateDegS < 40 && r.maxG > 1.3 && r.maxG < 9.6 && r.altMin > 2300 && r.altMax < 3700);
  recordResult('04-turn', 'گردش افقی با سرعت‌های 150/220/300 m/s', ok, { turns: out },
    out.map(o => `${fmt(o.V0,0)} km/h: ${fmt(o.turnRateDegS,1)}°/s, R ${fmt(o.radiusM,0)} m, bank ${fmt(o.bank,0)}°, G ${fmt(o.g,1)}–${fmt(o.maxG,1)}, AoA max ${fmt(o.maxAoA,0)}°, end ${fmt(o.tas,0)} km/h`).join(' | '));
  return ok;
}

// --- Test 5: one full roll + three continuous rolls --------------------------------
function test05() {
  const m = init({ V: 200, alt: 4000, fuel: 7000, spool: 0.8, throttle: 0.8 });
  const rec = new Rec(m, '05_rolls', 0.2);
  const cross = {};
  let prev = 0;
  for (let i = 0; i < 14 * 120; i++) {
    const t = i / 120;
    m.step(1 / 120, { pitch: 0, roll: 1, yaw: 0, throttle: 0.8, tvc: false });
    rec.maybe(t);
    const r = m.telemetry().rollTotalDeg;
    for (const target of [360, 720, 1080]) if (cross[target] === undefined && r >= target && prev < target) cross[target] = t;
    prev = r;
  }
  rec.save();
  const T = m.telemetry();
  const rows = rec.rows;
  writeChart('05_rolls', 'Three continuous rolls: roll angle, altitude, TAS', rows.map(r => r.t),
    [{ label: 'Roll total (deg)', ys: rows.map(r => r.rollTotalDeg), color: '#6fb4e8' }, { label: 'Altitude (m)', ys: rows.map(r => r.alt), color: '#7be08a' }, { label: 'TAS (km/h)', ys: rows.map(r => r.tasKmh), color: '#f2d24a' }]);
  const ok = cross[360] !== undefined && cross[720] !== undefined && cross[1080] !== undefined && T.alt > 0 && Math.abs(quatNorm(m.q) - 1) < 1e-6;
  recordResult('05-rolls', 'رول ۳۶۰° و سه رول پیوسته پشت‌سرهم', ok,
    { rollTotal: T.rollTotalDeg, t360: cross[360], t720: cross[720], t1080: cross[1080], finalAlt: T.alt, finalTas: T.tasKmh, quatNorm: quatNorm(m.q) },
    `roll total ${fmt(T.rollTotalDeg,0)}° | 360°@${fmt(cross[360] ?? -1,2)}s, 720°@${fmt(cross[720] ?? -1,2)}s, 1080°@${fmt(cross[1080] ?? -1,2)}s | alt ${fmt(T.alt,0)} m, TAS ${fmt(T.tasKmh,0)} km/h`);
  return ok;
}

// --- Test 6: full loop + two continuous loops --------------------------------------
function test06() {
  const m = init({ V: 200, alt: 3000, fuel: 7000, spool: 0.95, throttle: 1.0 });
  const rec = new Rec(m, '06_loops', 0.25);
  const cross = {};
  let prev = 0, maxAlt = -1e9, minAlt = 1e9, maxAoA = 0, maxG = 0, minSpd = 1e9;
  for (let i = 0; i < 66 * 120; i++) {
    const t = i / 120;
    const Tx = m.telemetry();
    // Pilot eases the pull as AoA approaches 24 deg (keeps the loop attached and repeatable).
    const qCmd = Math.min(0.35, Math.max(0, 0.35 * (24 - Tx.alphaDeg) / 7));
    m.step(1 / 120, { rates: { roll: 0, pitch: qCmd, yaw: 0 }, throttle: 1, tvc: false });
    rec.maybe(t);
    const T = m.telemetry();
    for (const target of [360, 720, 1080]) if (cross[target] === undefined && T.pitchTotalDeg >= target && prev < target) cross[target] = { t, alt: T.alt, spd: T.tasKmh, heading: T.headingDeg };
    prev = T.pitchTotalDeg;
    maxAlt = Math.max(maxAlt, T.alt); minAlt = Math.min(minAlt, T.alt);
    maxAoA = Math.max(maxAoA, T.alphaDeg); maxG = Math.max(maxG, T.gForce); minSpd = Math.min(minSpd, T.tasKmh);
  }
  rec.save();
  const T = m.telemetry();
  const rows = rec.rows;
  writeChart('06_loops', 'Two continuous loops: pitch angle, altitude, TAS, G', rows.map(r => r.t),
    [{ label: 'Pitch total (deg)', ys: rows.map(r => r.pitchTotalDeg), color: '#6fb4e8' }, { label: 'Altitude (m)', ys: rows.map(r => r.alt), color: '#7be08a' }, { label: 'TAS (km/h)', ys: rows.map(r => r.tasKmh), color: '#f2d24a' }, { label: 'G load', ys: rows.map(r => r.gForce), color: '#ff8a6a' }]);
  const ok = cross[360] && cross[720] && maxAoA < 40 && maxG < 12 && Math.abs(quatNorm(m.q) - 1) < 1e-6 && T.alt > 0;
  recordResult('06-loops', 'لوپ کامل و دو لوپ پیوسته', ok,
    { loop1: cross[360], loop2: cross[720], loop3: cross[1080], pitchTotal: T.pitchTotalDeg, maxAlt, minAlt, maxAoA, maxG, minSpd, finalAlt: T.alt, finalTas: T.tasKmh, quatNorm: quatNorm(m.q) },
    cross[360] && cross[720] ? `loop1 ${fmt(cross[360].t,2)}s alt ${fmt(cross[360].alt,0)}m | loop2 ${fmt(cross[720].t,2)}s alt ${fmt(cross[720].alt,0)}m | maxAoA ${fmt(maxAoA,1)}°, maxG ${fmt(maxG,1)}, minTAS ${fmt(minSpd,0)} km/h` : 'loops did not complete');
  return ok;
}

// --- Test 7: stall entry and recovery ----------------------------------------------
function test07() {
  const m = init({ V: 110, alt: 3000, fuel: 6000, spool: 0.2, throttle: 0.0 });
  const rec = new Rec(m, '07_stall', 0.15);
  let peak = 0, tPeak = 0, t = 0;
  for (let i = 0; i < 3.5 * 120; i++) {
    m.step(1 / 120, { pitch: 1, roll: 0, yaw: 0, throttle: 0, tvc: false });
    const T = m.telemetry(); peak = Math.max(peak, T.alphaDeg); if (T.alphaDeg === peak) tPeak = t;
    rec.maybe(t); t += 1 / 120;
    if (T.alphaDeg >= 40) break;
  }
  for (let i = 0; i < 1.0 * 120; i++) { m.step(1 / 120, { pitch: 0, roll: 0, yaw: 0, throttle: 0.8, tvc: false }); rec.maybe(t); t += 1 / 120; }
  for (let i = 0; i < 1.5 * 120; i++) { m.step(1 / 120, { pitch: -0.25, roll: 0, yaw: 0, throttle: 0.8, tvc: false }); rec.maybe(t); t += 1 / 120; }
  for (let i = 0; i < 1.5 * 120; i++) { m.step(1 / 120, { pitch: 0, roll: 0, yaw: 0, throttle: 0.8, tvc: false }); rec.maybe(t); t += 1 / 120; }
  rec.save();
  const T = m.telemetry(), recov = T.alphaDeg;
  const rows = rec.rows;
  writeChart('07_stall', 'Stall entry and recovery: AoA, TAS, altitude', rows.map(r => r.t),
    [{ label: 'AoA (deg)', ys: rows.map(r => r.aoaDeg), color: '#ff8a6a' }, { label: 'TAS (km/h)', ys: rows.map(r => r.tasKmh), color: '#f2d24a' }, { label: 'Altitude (m)', ys: rows.map(r => r.alt), color: '#7be08a' }]);
  const ok = peak >= CONST.alphaStallDeg && peak > 38 && recov < 20 && T.alt > 0;
  recordResult('07-stall', 'ورود به واماندگی و بازیابی', ok,
    { peakAoA: peak, tPeak, recoveredAoA: recov, finalTas: T.tasKmh, finalAlt: T.alt, finalRollTotal: T.rollTotalDeg, beta: T.betaDeg },
    `peak AoA ${fmt(peak,1)}° at ${fmt(tPeak,2)}s | recovered to ${fmt(recov,1)}°, TAS ${fmt(T.tasKmh,0)} km/h, alt ${fmt(T.alt,0)} m`);
  return ok;
}

// --- Test 8: Cobra with TVC (physics-driven state machine) -------------------------
function test08() {
  const m = init({ V: 200, alt: 2000, fuel: CONST.fuelMax, spool: 0.7, throttle: 0.7 });
  const rec = new Rec(m, '08_cobra', 0.15);
  let peak = 0, tPeak = 0, tAbove90 = 0, phase = 'pull', tPhase = 0, t = 0;
  for (let i = 0; i < 12 * 120; i++) {
    const T = m.telemetry();
    let sy = 0, tvc = true, thr = 1;
    if (phase === 'pull') {
      sy = 1;
      if (T.alphaDeg >= 105 || t - tPhase > 6.5) { phase = 'hold'; tPhase = t; tvc = false; thr = 0.85; }
    } else if (phase === 'hold') {
      sy = 0; tvc = false; thr = 0.85;
      if (t - tPhase > 1.0) { phase = 'recover'; tPhase = t; thr = 1; }
    } else if (phase === 'recover') {
      sy = -0.42; tvc = false; thr = 1;
      if ((T.alphaDeg < 20 && T.pitchDeg < 15) || t - tPhase > 4.5) { phase = 'done'; }
    } else { sy = 0; tvc = false; thr = 0.7; }
    if (T.alphaDeg > peak) { peak = T.alphaDeg; tPeak = t; }
    if (T.alphaDeg >= 90) tAbove90 += 1 / 120;
    m.step(1 / 120, { pitch: sy, roll: 0, yaw: 0, throttle: thr, tvc });
    rec.maybe(t); t += 1 / 120;
  }
  rec.save();
  const T = m.telemetry();
  const rows = rec.rows;
  writeChart('08_cobra', 'Cobra with TVC: AoA, pitch, TAS, altitude', rows.map(r => r.t),
    [{ label: 'AoA (deg)', ys: rows.map(r => r.aoaDeg), color: '#ff8a6a' }, { label: 'Pitch (deg)', ys: rows.map(r => r.pitchDeg), color: '#6fb4e8' }, { label: 'TAS (km/h)', ys: rows.map(r => r.tasKmh), color: '#f2d24a' }, { label: 'Altitude (m)', ys: rows.map(r => r.alt), color: '#7be08a' }]);
  const ok = peak >= 100 && tAbove90 >= 0.5 && T.alphaDeg < 25 && T.alt > 1000 && Math.abs(quatNorm(m.q) - 1) < 1e-6;
  recordResult('08-cobra', 'مانور کبرا با TVC و پس‌سوز', ok,
    { peakAoA: peak, tPeak, timeAbove90: tAbove90, finalAoA: T.alphaDeg, finalPitch: T.pitchDeg, finalTas: T.tasKmh, finalAlt: T.alt, finalRollTotal: T.rollTotalDeg, finalBeta: T.betaDeg, phase },
    `peak AoA ${fmt(peak,1)}° at ${fmt(tPeak,2)}s | time >=90°: ${fmt(tAbove90,2)}s | end AoA ${fmt(T.alphaDeg,1)}°, TAS ${fmt(T.tasKmh,0)} km/h, alt +${fmt(T.alt - 2000,0)} m`);
  return ok;
}

// --- Test 9: TVC at low/high speed and zero throttle --------------------------------
function pitchResponse(V, tvcOn, throttle, spool, dur = 0.8) {
  const m = init({ V, alt: 3000, fuel: 7000, spool, throttle });
  for (let i = 0; i < dur * 120; i++) m.step(1 / 120, { pitch: 1, roll: 0, yaw: 0, throttle, tvc: tvcOn });
  const T = m.telemetry();
  return { pitchRate: T.pitchRateDeg, aoa: T.alphaDeg, g: T.gForce, spd: T.tasKmh };
}
function test09() {
  const lowOff = pitchResponse(120, false, 1.0, 1.0), lowOn = pitchResponse(120, true, 1.0, 1.0);
  const highOff = pitchResponse(260, false, 1.0, 1.0), highOn = pitchResponse(260, true, 1.0, 1.0);
  const zeroOff = pitchResponse(120, false, 0.0, 0.0), zeroOn = pitchResponse(120, true, 0.0, 0.0);
  const dLow = lowOn.pitchRate - lowOff.pitchRate;
  const dHigh = highOn.pitchRate - highOff.pitchRate;
  const dZero = zeroOn.pitchRate - zeroOff.pitchRate;
  const relLow = dLow / Math.max(Math.abs(lowOff.pitchRate), 1e-6);
  const relHigh = dHigh / Math.max(Math.abs(highOff.pitchRate), 1e-6);
  const ok = dLow > 0.5 && relLow > Math.abs(relHigh) * 1.15 && Math.abs(dZero) < Math.abs(dLow) * 0.5;
  recordResult('09-tvc', 'اثر TVC در سرعت پایین/بالا و گاز صفر', ok,
    { low: { off: lowOff, on: lowOn, delta: dLow, rel: relLow }, high: { off: highOff, on: highOn, delta: dHigh, rel: relHigh }, zero: { off: zeroOff, on: zeroOn, delta: dZero } },
    `low ${fmt(lowOff.pitchRate,2)}→${fmt(lowOn.pitchRate,2)}°/s (+${fmt(dLow,2)}, ${fmt(relLow*100,1)}%) | high ${fmt(highOff.pitchRate,2)}→${fmt(highOn.pitchRate,2)}°/s (+${fmt(dHigh,2)}, ${fmt(relHigh*100,1)}%) | zero-gas delta ${fmt(dZero,3)}°/s`);
  return ok;
}

// --- Test 10: altitude effect on engines -------------------------------------------
function test10() {
  const out = [];
  for (const alt of [0, 5000, 10000, 15000]) {
    const m = init({ V: 200, alt, fuel: 7000, spool: 0.9, throttle: 0.9 });
    for (let i = 0; i < 1.0 * 120; i++) m.step(1 / 120, { rates: { roll: 0, pitch: 0, yaw: 0 }, throttle: 0.9, tvc: false });
    const T = m.telemetry();
    out.push({ alt, rho: m.tbl.rho, temp: m.tbl.T, pressure: m.tbl.p, thrust: T.thrust, spoolL: m.engineL.spool, rpm: T.rpm, ias: T.iasKmh, tas: T.tasKmh, fuelFlow: (7000 - T.fuel) });
  }
  let mono = true; for (let i = 1; i < out.length; i++) if (out[i].thrust >= out[i - 1].thrust) mono = false;
  const ok = mono && out.every(o => Number.isFinite(o.thrust) && o.thrust > 0);
  recordResult('10-altitude', 'اثر ارتفاع بر عملکرد موتور (0 تا 15 km)', ok, { points: out },
    out.map(o => `${fmt(o.alt/1000,0)} km: ${fmt(o.thrust/1000,1)} kN, rho ${fmt(o.rho,3)}`).join(' | '));
  return ok;
}

// --- Test 11: weight/fuel effect on maneuverability -------------------------------
function test11() {
  const out = {};
  for (const [fuel, label] of [[11000, 'heavy'], [1000, 'light']]) {
    // roll response
    let m = init({ V: 200, alt: 3000, fuel, spool: 0.9, throttle: 0.85 });
    for (let i = 0; i < 0.5 * 120; i++) m.step(1 / 120, { pitch: 0, roll: 1, yaw: 0, throttle: 0.85, tvc: false });
    const rT = m.telemetry();
    // pitch response
    m = init({ V: 200, alt: 3000, fuel, spool: 0.9, throttle: 0.85 });
    for (let i = 0; i < 0.5 * 120; i++) m.step(1 / 120, { pitch: 1, roll: 0, yaw: 0, throttle: 0.85, tvc: false });
    const pT = m.telemetry();
    out[label] = { mass: m.mass, rollRate: rT.rollRateDeg, pitchRate: pT.pitchRateDeg, aoa: pT.alphaDeg, g: pT.gForce };
  }
  const ok = out.heavy.rollRate < out.light.rollRate && out.heavy.pitchRate < out.light.pitchRate;
  recordResult('11-weight', 'اثر وزن و سوخت بر مانورپذیری', ok, out,
    `heavy ${fmt(out.heavy.mass,0)} kg: roll ${fmt(out.heavy.rollRate,1)}°/s, pitch ${fmt(out.heavy.pitchRate,1)}°/s | light ${fmt(out.light.mass,0)} kg: roll ${fmt(out.light.rollRate,1)}°/s, pitch ${fmt(out.light.pitchRate,1)}°/s`);
  return ok;
}

// --- Test 12: crosswind ------------------------------------------------------------
function test12() {
  function run(wind) {
    const m = init({ V: 200, alt: 3000, fuel: 7000, spool: 0.85, throttle: 0.85, wind });
    const rec = new Rec(m, wind[1] ? '12_crosswind' : '12_nowind', 0.25);
    const alt0 = 3000; let betaEarly = 0, betaMax = 0, hdgStart = m.telemetry().headingDeg;
    for (let i = 0; i < 15 * 120; i++) {
      const t = i / 120, T = m.telemetry();
      const qCmd = clamp(-0.012 * T.vsMs - 0.00025 * (T.alt - alt0), -0.35, 0.35);
      m.step(1 / 120, { rates: { roll: 0, pitch: qCmd, yaw: 0 }, throttle: 0.85, tvc: false });
      rec.maybe(t);
      if (t <= 3) { betaMax = Math.max(betaMax, Math.abs(T.betaDeg)); if (t >= 0.5 && betaEarly === 0) betaEarly = T.betaDeg; }
    }
    rec.save();
    const T = m.telemetry();
    const rows = rec.rows;
    writeChart(wind[1] ? '12_crosswind' : '12_nowind', 'Crosswind: beta, ground track vs heading, lateral drift', rows.map(r => r.t),
      [{ label: 'Beta (deg)', ys: rows.map(r => r.betaDeg), color: '#ff8a6a' }, { label: 'Heading (deg)', ys: rows.map(r => r.headingDeg), color: '#6fb4e8' }, { label: 'Ground track (deg)', ys: rows.map(r => wrap360(Math.atan2(r.y - 0, r.x) * RAD)), color: '#f2d24a' }, { label: 'Lateral drift y (m)', ys: rows.map(r => r.y), color: '#7be08a' }]);
    return { betaEarly, betaMax, finalBeta: T.betaDeg, heading: T.headingDeg, groundTrack: groundTrackDeg(m), yDrift: m.pos[1], alt: T.alt, tas: T.tasKmh };
  }
  const noWind = run([0, 0, 0]), wind = run([0, 30, 0]);
  const dTrack = Math.abs(((wind.groundTrack - wind.heading + 540) % 360) - 180);
  const ok = wind.betaMax > 1.0 && dTrack > 2.0 && Math.abs(wind.yDrift) > 25 && Math.abs(noWind.yDrift) < 50;
  recordResult('12-crosswind', 'پرواز با باد جانبی 30 m/s', ok, { noWind, wind: { ...wind, trackMinusHeading: dTrack } },
    `wind: betaMax ${fmt(wind.betaMax,1)}°, heading ${fmt(wind.heading,1)}°, ground track ${fmt(wind.groundTrack,1)}° (diff ${fmt(dTrack,1)}°), drift ${fmt(wind.yDrift,0)} m | no wind drift ${fmt(noWind.yDrift,1)} m`);
  return ok;
}

// --- Test 13: low FPS stability ----------------------------------------------------
function test13() {
  const dts = [1 / 120, 1 / 60, 1 / 30, 1 / 15, 1 / 10];
  const out = [];
  for (const dt of dts) {
    const m = init({ V: 200, alt: 3000, fuel: 7000, spool: 0.85, throttle: 0.85 });
    const steps = Math.round(10 / dt);
    for (let i = 0; i < steps; i++) m.step(dt, { pitch: 0.25, roll: 0.8, yaw: 0.15, throttle: 0.85, tvc: false });
    const T = m.telemetry();
    out.push({ fps: Math.round(1 / dt), dt, alt: T.alt, tas: T.tasKmh, pitch: T.pitchDeg, rollTotal: T.rollTotalDeg, pitchTotal: T.pitchTotalDeg, qNorm: quatNorm(m.q), finite: finiteTelemetry(T) });
  }
  const base = out[0];
  const ok = out.every(o => o.finite && Math.abs(o.qNorm - 1) < 1e-5 && Math.abs(o.alt - base.alt) < 60 && Math.abs(o.tas - base.tas) < Math.max(30, base.tas * 0.05) && Math.abs(o.rollTotal - base.rollTotal) < 45);
  recordResult('13-lowfps', 'پایداری شبیه‌سازی در نرخ فریم پایین موبایل', ok, { cases: out },
    out.map(o => `${o.fps} fps: alt ${fmt(o.alt,0)} m, TAS ${fmt(o.tas,0)}, roll ${fmt(o.rollTotal,0)}°, |q| ${o.qNorm.toFixed(6)}`).join(' | '));
  return ok;
}

// --- Test 14: combined roll + pitch + yaw (barrel-roll style input) ----------------
function test14() {
  const m = init({ V: 200, alt: 3000, fuel: 7000, spool: 0.9, throttle: 0.9 });
  const rec = new Rec(m, '14_combined', 0.15);
  for (let i = 0; i < 5 * 120; i++) {
    const t = i / 120;
    m.step(1 / 120, { pitch: 0.4, roll: 1, yaw: 0.25, throttle: 0.9, tvc: false });
    rec.maybe(t);
  }
  rec.save();
  const T = m.telemetry(); const rows = rec.rows;
  writeChart('14_combined', 'Combined roll + pitch + yaw: body rates and trajectory', rows.map(r => r.t),
    [{ label: 'Roll rate (deg/s)', ys: rows.map(r => r.rollRateDeg), color: '#6fb4e8' }, { label: 'Pitch rate (deg/s)', ys: rows.map(r => r.pitchRateDeg), color: '#f2d24a' }, { label: 'Yaw rate (deg/s)', ys: rows.map(r => r.yawRateDeg), color: '#7be08a' }, { label: 'Altitude (m)', ys: rows.map(r => r.alt), color: '#ff8a6a' }]);
  const ok = T.rollTotalDeg > 180 && T.pitchTotalDeg > 30 && Math.abs(T.yawTotalDeg) > 3 && T.alt > 0 && Math.abs(quatNorm(m.q) - 1) < 1e-6;
  recordResult('14-combined', 'ترکیب هم‌زمان رول + پیچ + یاو (Barrel/Combined)', ok,
    { rollTotal: T.rollTotalDeg, pitchTotal: T.pitchTotalDeg, yawTotal: T.yawTotalDeg, alt: T.alt, tas: T.tasKmh, aoa: T.alphaDeg, beta: T.betaDeg, pos: m.pos.map(v => +v.toFixed(1)), quatNorm: quatNorm(m.q) },
    `roll ${fmt(T.rollTotalDeg,0)}°, pitch ${fmt(T.pitchTotalDeg,0)}°, yaw ${fmt(T.yawTotalDeg,1)}° | alt ${fmt(T.alt,0)} m, TAS ${fmt(T.tasKmh,0)} km/h, AoA ${fmt(T.alphaDeg,1)}°`);
  return ok;
}

// --- Test 15: Immelmann and Split-S (scripted physics-input sequences) -------------
function test15() {
  // Immelmann: half loop (180 deg pitch) then roll upright.
  let m = init({ V: 220, alt: 3000, fuel: 7000, spool: 0.95, throttle: 1.0 });
  const recI = new Rec(m, '15_immelmann', 0.2);
  let t = 0, phase = 0, hdg0 = m.telemetry().headingDeg;
  for (let i = 0; i < 16 * 120; i++) {
    const T = m.telemetry();
    let rates = { roll: 0, pitch: 0, yaw: 0 };
    if (phase === 0) {
      rates.pitch = 0.35;
      if (T.pitchTotalDeg >= 180) { phase = 1; }
    } else if (phase === 1) {
      rates.roll = 2.0;
      if (m.rollAccum * RAD >= 180) { phase = 2; break; }
    }
    m.step(1 / 120, { rates, throttle: 1, tvc: false });
    recI.maybe(t); t += 1 / 120;
  }
  recI.save();
  const TI = m.telemetry();
  const hdgRevI = Math.cos((TI.headingDeg - hdg0) * DEG);

  // Split-S: roll inverted (180 deg) then half loop downward.
  m = init({ V: 220, alt: 5000, fuel: 7000, spool: 0.95, throttle: 0.9 });
  const recS = new Rec(m, '15_splits', 0.2);
  t = 0; phase = 0; hdg0 = m.telemetry().headingDeg;
  for (let i = 0; i < 18 * 120; i++) {
    const T = m.telemetry();
    let rates = { roll: 0, pitch: 0, yaw: 0 };
    if (phase === 0) {
      rates.roll = 2.0;
      if (m.rollAccum * RAD >= 180) { phase = 1; }
    } else if (phase === 1) {
      rates.pitch = 0.35;
      if (T.pitchTotalDeg >= 180) { phase = 2; break; }
    }
    m.step(1 / 120, { rates, throttle: 0.9, tvc: false });
    recS.maybe(t); t += 1 / 120;
  }
  recS.save();
  const TS = m.telemetry();
  const hdgRevS = Math.cos((TS.headingDeg - hdg0) * DEG);
  const ok = hdgRevI < -0.4 && TI.alt > 3000 && hdgRevS < -0.4 && TS.alt < 5000 && TI.alt > 0 && TS.alt > 0;
  recordResult('15-maneuvers', 'Immelmann و Split-S (توالی ورودی‌های فیزیکی)', ok,
    { immelmann: { heading: TI.headingDeg, alt: TI.alt, pitch: TI.pitchDeg, rollTotal: TI.rollTotalDeg, pitchTotal: TI.pitchTotalDeg, headingDot: hdgRevI }, splitS: { heading: TS.headingDeg, alt: TS.alt, pitch: TS.pitchDeg, rollTotal: TS.rollTotalDeg, pitchTotal: TS.pitchTotalDeg, headingDot: hdgRevS } },
    `Immelmann: alt ${fmt(TI.alt,0)} m, heading ${fmt(TI.headingDeg,0)}° (dot ${fmt(hdgRevI,2)}) | Split-S: alt ${fmt(TS.alt,0)} m, heading ${fmt(TS.headingDeg,0)}° (dot ${fmt(hdgRevS,2)})`);
  return ok;
}

// --- Test 16: component aerodynamic breakdown -------------------------------------
function test16() {
  const m = init({ V: 200, alt: 3000, fuel: 7000, spool: 0.9, throttle: 0.9 });
  for (let i = 0; i < 0.5 * 120; i++) m.step(1 / 120, { pitch: 0.3, roll: 0.6, yaw: 0.3, throttle: 0.9, tvc: false });
  const c = m.comp, T = m.telemetry();
  if (!c) throw new Error('component breakdown missing');
  const liftSum = c.CL_L + c.CL_R + c.CLfuse + c.CLt * (CONST.St / CONST.S);
  const dragSum = 2 * c.CDwingEach + c.CDfuse + c.tailDragCoef;
  const sideSum = c.CYfuse + c.CYv * (CONST.Sv / CONST.S);
  const allFinite = [c.CL_L, c.CL_R, c.CLfuse, c.CLt, c.CYfuse, c.CYv, c.dAil, ...c.tauComp, ...c.residual].every(Number.isFinite);
  const comps = ['wingL', 'wingR', 'fuselage', 'htail', 'vtail'];
  const forcesOk = comps.every(k => c[k].F.length === 3 && c[k].F.every(Number.isFinite) && c[k].M.every(Number.isFinite));
  const ok = allFinite && forcesOk && Math.abs(liftSum - m.tbl.CL) < 0.03 && Math.abs(dragSum - m.tbl.CD) < 1e-6 && Math.abs(sideSum - m.tbl.CY) < 1e-6 && c.CL_L > c.CL_R && c.dAil > 0;
  recordResult('16-components', 'مدل آیرودینامیکی جزء‌به‌جزء (بال چپ/راست، بدنه، دم افقی/عمودی)', ok,
    { CL_L: c.CL_L, CL_R: c.CL_R, CLfuse: c.CLfuse, CLt: c.CLt, CYv: c.CYv, CYfuse: c.CYfuse, dAil: c.dAil, CDwingEach: c.CDwingEach, CDfuse: c.CDfuse, liftSum, CL: m.tbl.CL, dragSum, CD: m.tbl.CD, sideSum, CY: m.tbl.CY, tauComp: c.tauComp, residual: c.residual, forces: { wingL: c.wingL.F, wingR: c.wingR.F, fuselage: c.fuselage.F, htail: c.htail.F, vtail: c.vtail.F } },
    `CL_L ${fmt(c.CL_L,3)}, CL_R ${fmt(c.CL_R,3)}, fus ${fmt(c.CLfuse,3)}, htail ${fmt(c.CLt,3)}, vtail CY ${fmt(c.CYv,3)} | sums: lift ${fmt(liftSum,3)} vs CL ${fmt(m.tbl.CL,3)}, drag ${fmt(dragSum,3)} vs CD ${fmt(m.tbl.CD,3)}`);
  return ok;
}

// --- Test 17: spin entry, sustain and recovery -------------------------------------
// Recovery follows the real spin-recovery procedure: throttle up, stick forward,
// neutral ailerons, full opposite rudder ONLY until rotation stops, then rudder centred.
// Holding full opposite rudder after rotation stops would yaw the aircraft the other way
// (excess reverse rotation), so the anti-spin input is released at zero yaw rate.
function test17() {
  const m = init({ V: 90, alt: 4000, fuel: 6000, spool: 0.2, throttle: 0.0 });
  const rec = new Rec(m, '17_spin', 0.1);
  let t = 0, maxAoA = 0, maxYaw = 0, maxRoll = 0, altAt5 = 4000, yawAt5 = 0, yawAt65 = 0, yawTotal5 = 0, yawTotal65 = 0;
  let antiTime = 0, releaseT = null, minYawTotal = 0, minRecYaw = 0, yawAtRelease = 0;
  for (let i = 0; i < 10 * 120; i++) {
    let inp;
    if (t < 5) inp = { pitch: 1, roll: 0.6, yaw: 1, throttle: 0, tvc: false };
    else if (t < 6.5) inp = { pitch: 0, roll: 0, yaw: 0, throttle: 0.3, tvc: false };
    else {
      if (releaseT === null) antiTime += 1 / 120;
      const Tr = m.telemetry();
      if (releaseT === null && (Tr.yawRateDeg <= 0 || antiTime >= 2.0)) { releaseT = t; yawAtRelease = Tr.yawRateDeg; }
      if (releaseT === null) inp = { pitch: -0.2, roll: 0, yaw: -1, throttle: 0.8, tvc: false };
      else inp = { pitch: -0.2, roll: 0, yaw: 0, throttle: 0.8, tvc: false };
    }
    m.step(1 / 120, inp);
    rec.maybe(t);
    const T = m.telemetry();
    if (T.alphaDeg > maxAoA) maxAoA = T.alphaDeg;
    if (t >= 2.5 && t < 5) { maxYaw = Math.max(maxYaw, Math.abs(T.yawRateDeg)); maxRoll = Math.max(maxRoll, Math.abs(T.rollRateDeg)); }
    if (Math.abs(t - 5) < 0.005) { altAt5 = T.alt; yawAt5 = T.yawRateDeg; yawTotal5 = T.yawTotalDeg; }
    if (Math.abs(t - 6.5) < 0.005) { yawAt65 = T.yawRateDeg; yawTotal65 = T.yawTotalDeg; minYawTotal = T.yawTotalDeg; }
    if (t >= 6.5) {
      minYawTotal = Math.min(minYawTotal, T.yawTotalDeg);
      minRecYaw = Math.min(minRecYaw, T.yawRateDeg);
    }
    t += 1 / 120;
  }
  rec.save();
  const T = m.telemetry();
  const rows = rec.rows;
  const yawRotDelta = Math.abs(yawTotal65 - yawTotal5);
  const reverseRot = Math.abs(minYawTotal - yawTotal65);
  writeChart('17_spin', 'Spin: AoA, yaw rate, roll rate, altitude', rows.map(r => r.t),
    [{ label: 'AoA (deg)', ys: rows.map(r => r.aoaDeg), color: '#ff8a6a' }, { label: 'Yaw rate (deg/s)', ys: rows.map(r => r.yawRateDeg), color: '#6fb4e8' }, { label: 'Roll rate (deg/s)', ys: rows.map(r => r.rollRateDeg), color: '#f2d24a' }, { label: 'Altitude (m)', ys: rows.map(r => r.alt), color: '#7be08a' }]);
  const ok = maxAoA >= 35 && maxYaw >= 35 && maxRoll >= 25 && (4000 - altAt5) > 30 && yawRotDelta > 20
    && yawAt65 > 0 && releaseT !== null && reverseRot < 25 && T.alphaDeg < 20 && Math.abs(T.yawRateDeg) < 5 && T.alt > 0;
  recordResult('17-spin', 'ورود به Spin، ادامه در حالت خنثی و بازیابی با کنترل خلاف جهت', ok,
    { maxAoA, maxYawRate: maxYaw, maxRollRate: maxRoll, altAt5, yawAt5, yawAt65, yawRotDelta, releaseT, antiTime, yawAtRelease, minRecYaw, reverseRot, finalAoA: T.alphaDeg, finalYawRate: T.yawRateDeg, finalRollRate: T.rollRateDeg, finalTas: T.tasKmh, finalAlt: T.alt, beta: T.betaDeg },
    `spin: maxAoA ${fmt(maxAoA,1)}°, max yaw ${fmt(maxYaw,1)}°/s, max roll ${fmt(maxRoll,1)}°/s, alt loss ${fmt(4000 - altAt5,0)} m | neutral 1.5s: yaw ${fmt(yawAt5,1)}→${fmt(yawAt65,1)}°/s, rotation ${fmt(yawRotDelta,1)}° | recovery: rudder held ${fmt(antiTime,2)}s (yaw ${fmt(yawAtRelease,1)}°/s then centred), reverse rotation ${fmt(reverseRot,1)}°, final AoA ${fmt(T.alphaDeg,1)}°, yaw rate ${fmt(T.yawRateDeg,1)}°/s`);
  return ok;
}

// --- Test 18: mobile CPU performance budget ----------------------------------------
function test18() {
  const N = 5000, dt = 1 / 120;
  const m = init({ V: 200, alt: 3000, fuel: 7000, spool: 0.85, throttle: 0.85 });
  const mem0 = process.memoryUsage().heapUsed;
  const t0 = performance.now();
  for (let i = 0; i < N; i++) {
    m.step(dt, { pitch: 0.2 * Math.sin(i * 0.011), roll: 0.6 * Math.cos(i * 0.007), yaw: 0.12 * Math.sin(i * 0.003), throttle: 0.85, tvc: false });
  }
  const t1 = performance.now();
  const avgMs = (t1 - t0) / N;
  const cpuPerSimSec = avgMs * 120;
  const mem1 = process.memoryUsage().heapUsed;
  // Low-FPS outer loop: 10 fps for 10 s, each frame uses internal substeps
  const m2 = init({ V: 200, alt: 3000, fuel: 7000, spool: 0.85, throttle: 0.85 });
  const t2 = performance.now();
  let frames = 0;
  for (let tt = 0; tt < 10; tt += 0.1) {
    m2.step(0.1, { pitch: 0.25, roll: 0.8, yaw: 0.15, throttle: 0.85, tvc: false });
    frames++;
  }
  const t3 = performance.now();
  const msPer10fpsFrame = (t3 - t2) / frames;
  const T = m2.telemetry();
  const ok = Number.isFinite(T.tasKmh) && avgMs < 0.5 && msPer10fpsFrame < 4.0 && cpuPerSimSec < 60;
  recordResult('18-mobile-perf', 'عملکرد موبایل: هزینهٔ CPU فیزیک و حلقهٔ 10 fps', ok,
    { steps: N, avgMsPerStep: avgMs, stepsPerSec: 1000 / avgMs, physicsCpuMsPerSimSec: cpuPerSimSec, msPer10fpsFrame, substepsAt10fps: 12, heapDeltaMB: (mem1 - mem0) / 1048576, lowFpsFinite: Number.isFinite(T.tasKmh), lowFpsTas: T.tasKmh, lowFpsAlt: T.alt },
    `${fmt(avgMs,4)} ms/step, ${fmt(1000 / avgMs,0)} steps/s, ${fmt(cpuPerSimSec,2)} ms CPU per 1 s sim | 10 fps frame (12 substeps): ${fmt(msPer10fpsFrame,3)} ms | heap Δ ${fmt((mem1 - mem0) / 1048576,2)} MB (VM, not Galaxy A06)`);
  return ok;
}


// --- Test 19: quaternion stability under continuous and combined rotations -----------
function test19() {
  const m = init({ V: 220, alt: 3000, fuel: 7000, spool: 0.85, throttle: 0.85 });
  let maxNormDev = 0, maxJumpDeg = 0, hadNaN = false, allFinite = true;
  let prevQ = m.q.slice();
  const N = 6 * 120;
  for (let i = 0; i < N; i++) {
    const t = i / 120;
    m.step(1 / 120, {
      pitch: 0.8 * Math.sin(t * 1.7) + 0.3 * Math.sin(t * 4.1),
      roll: 0.9 * Math.cos(t * 2.3) + 0.2 * Math.sin(t * 5.7),
      yaw: 0.5 * Math.sin(t * 1.1) + 0.25 * Math.cos(t * 3.9),
      throttle: 0.85, tvc: false,
    });
    const q = m.q;
    const n = quatNorm(q);
    if (!Number.isFinite(n) || n === 0) hadNaN = true;
    maxNormDev = Math.max(maxNormDev, Math.abs(n - 1));
    const dotq = Math.abs(q[0]*prevQ[0] + q[1]*prevQ[1] + q[2]*prevQ[2] + q[3]*prevQ[3]);
    const ang = 2 * Math.acos(clamp(dotq, 0, 1)) * 180 / Math.PI;
    maxJumpDeg = Math.max(maxJumpDeg, ang);
    prevQ = q.slice();
    const T = m.telemetry();
    if (!finiteTelemetry(T)) allFinite = false;
  }
  const T = m.telemetry();
  const ok = !hadNaN && allFinite && maxNormDev < 1e-6 && maxJumpDeg < 20 && Number.isFinite(T.alphaDeg);
  recordResult('19-quaternion', 'پایداری Quaternion در چرخش‌های پیوسته و ترکیبی', ok,
    { maxNormDev, maxJumpDeg, hadNaN, allFinite, finalAoA: T.alphaDeg, finalPitch: T.pitchDeg, finalRoll: T.rollDeg, finalQ: T.q },
    `norm dev ${fmt(maxNormDev,9)}, max step jump ${fmt(maxJumpDeg,2)}°, NaN: ${hadNaN}, finite telemetry: ${allFinite}`);
  return ok;
}

// --- Run all -----------------------------------------------------------------------

// --- Test 20: maneuver-mode cobra, gradual manual pitch-up --------------------------
// The pilot model holds full pitch up (as the maneuver-mode stick does), releases
// at 110 deg AoA, lets the nose fall 0.4 s with neutral controls, then recovers with
// a small forward input.  400-600 km/h is the cobra band from the 3D-page hint:
// there the nose must rise gradually (not snap up), peak near 110-120 deg (no flip
// over the top), the flight path must stay near level (nose up, not a loop) and the
// speed must not collapse.  700-1100 km/h still reach 110 deg on the first pull.
function test20() {
  const speeds = [400, 500, 600, 700, 900, 1100];
  let allOk = true;
  const summary = [];
  for (const kmh of speeds) {
    const m = init({ V: kmh / 3.6, alt: 3000, fuel: 7000, spool: 1.0, throttle: 1.0 });
    const rec = new Rec(m, '20_maneuver_' + kmh, 0.1);
    let peak = 0, tPeak = 0, t30 = null, t70 = null, t100 = null, maxPitchRate = 0, maxG = 0, maxFpa = 0, minTas = 1e9, t = 0;
    let phase = 'hold', tPhase = 0;
    for (let i = 0; i < 8 * 120; i++) {
      const T = m.telemetry();
      let pitch = 0;
      if (t30 === null && T.alphaDeg >= 30) t30 = t;
      if (t70 === null && T.alphaDeg >= 70) t70 = t;
      if (t100 === null && T.alphaDeg >= 100) t100 = t;
      if (phase === 'hold') {
        pitch = 1;
        if (T.alphaDeg >= 110 || t - tPhase >= 4.0) { phase = 'neutral'; tPhase = t; }
      } else if (phase === 'neutral') {
        pitch = 0;
        if (t - tPhase >= 0.4) { phase = 'recover'; tPhase = t; }
      } else if (phase === 'recover') {
        pitch = -0.35;
        if (T.alphaDeg < 12 || t - tPhase >= 2.5) { phase = 'done'; tPhase = t; }
      } else pitch = 0;
      if (phase === 'hold') maxFpa = Math.max(maxFpa, Math.abs(T.flightPathDeg));
      if (T.alphaDeg > peak) { peak = T.alphaDeg; tPeak = t; }
      maxPitchRate = Math.max(maxPitchRate, Math.abs(T.pitchRateDeg));
      maxG = Math.max(maxG, T.gForce);
      m.step(1 / 120, { pitch, roll: 0, yaw: 0, throttle: 1, tvc: true });
      minTas = Math.min(minTas, m.telemetry().tasKmh);
      rec.maybe(t); t += 1 / 120;
    }
    rec.save();
    const T = m.telemetry();
    const rows = rec.rows;
    writeChart('20_maneuver_' + kmh, 'Maneuver cobra ' + kmh + ' km/h: AoA, pitch, flight path, TAS', rows.map(r => r.t),
      [{ label: 'AoA (deg)', ys: rows.map(r => r.aoaDeg), color: '#ff8a6a' },
       { label: 'Pitch (deg)', ys: rows.map(r => r.pitchDeg), color: '#6fb4e8' },
       { label: 'Flight path (deg)', ys: rows.map(r => r.flightPathDeg), color: '#b08af0' },
       { label: 'TAS (km/h)', ys: rows.map(r => r.tasKmh), color: '#f2d24a' },
       { label: 'Altitude (m)', ys: rows.map(r => r.alt), color: '#7be08a' }]);
    const lowBand = kmh <= 600;
    const gradual = t100 !== null && t100 >= 1.5 && t100 <= 3.2 && t30 !== null && t70 !== null && (t70 - t30) >= 0.4;
    const ok = peak >= 110 && peak <= 140 && gradual && T.alphaDeg < 25
      && Number.isFinite(T.alphaDeg) && Math.abs(quatNorm(m.q) - 1) < 1e-6 && finiteTelemetry(T)
      && (!lowBand || (maxFpa <= 15 && maxPitchRate <= 100 && T.tasKmh >= kmh * 0.70));
    allOk = allOk && ok;
    summary.push({ kmh, peak: +peak.toFixed(1), tPeak: +tPeak.toFixed(2), t30: t30 === null ? null : +t30.toFixed(2), t70: t70 === null ? null : +t70.toFixed(2), t100: t100 === null ? null : +t100.toFixed(2), finalAoA: +T.alphaDeg.toFixed(1), maxPitchRate: +maxPitchRate.toFixed(1), maxFpa: +maxFpa.toFixed(1), maxG: +maxG.toFixed(2), minTas: +minTas.toFixed(0), finalTas: +T.tasKmh.toFixed(0), finalQ: T.q });
  }
  const ok = allOk;
  recordResult('20-maneuver', 'مانور کبرا در حالت مانور (400 تا 1100 km/h)', ok,
    { cases: summary },
    summary.map(s => s.kmh + 'km/h AoA100@' + s.t100 + 's (30@' + s.t30 + ',70@' + s.t70 + '), peak ' + s.peak + 'deg, pitchRate ' + s.maxPitchRate + 'deg/s, FPA ' + s.maxFpa + 'deg, TAS ' + s.kmh + '→' + s.finalTas + ' (min ' + s.minTas + ')').join(' | '));
  return ok;
}

const tests = [test01, test02, test03, test04, test05, test06, test07, test08, test09, test10, test11, test12, test13, test14, test15, test16, test17, test18, test19, test20];
for (const fn of tests) {
  try { fn(); }
  catch (err) { recordResult(fn.name, 'ERROR', false, { error: String(err && err.stack || err) }, 'exception'); }
}
const passed = results.filter(r => r.pass).length;
const summary = {
  generatedAt: new Date().toISOString(),
  model: 'Su-35S 6-DOF rigid body (sim/physics.js)',
  physicsStep: '1/120 s fixed + internal substepping (max 12)',
  total: results.length, passed, failed: results.length - passed, results,
};
fs.writeFileSync(path.join(__dirname, 'results.json'), JSON.stringify(summary, null, 2));
let md = `# Su-35S Physics Test Results\n\nGenerated: ${summary.generatedAt}\n\nPassed: **${passed}/${results.length}**\n\n| # | Test | Result | Notes |\n|---|---|---|---|\n`;
for (const r of results) md += `| ${r.name} | ${r.title} | ${r.pass ? 'PASS' : 'FAIL'} | ${String(r.notes).replace(/\|/g, '/')} |\n`;
md += `\nData files: \`tests/data/*.csv\` and charts: \`tests/charts/*.svg\`.\n`;
fs.writeFileSync(path.join(__dirname, 'results.md'), md);
console.log(`\nSUMMARY: ${passed}/${results.length} passed`);
process.exitCode = passed === results.length ? 0 : 1;
