// Procedural terrain height (metres, Three world frame: x/z ground, y up).
// Flat around the airbase; hills rise outside the flat radius and tall mountain
// ranges stand farther out.  The same height is used by the 3D terrain mesh,
// tree placement and bullet / aircraft ground contact.
function hash2(ix, iz) {
  let h = Math.imul(ix, 374761393) + Math.imul(iz, 668265263);
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  h ^= h >>> 16;
  return (h >>> 0) % 100000 / 100000;
}
function vnoise(x, z) {
  const ix = Math.floor(x), iz = Math.floor(z);
  const fx = x - ix, fz = z - iz;
  const ux = fx * fx * (3 - 2 * fx), uz = fz * fz * (3 - 2 * fz);
  const a = hash2(ix, iz), b = hash2(ix + 1, iz), c = hash2(ix, iz + 1), d = hash2(ix + 1, iz + 1);
  return a + (b - a) * ux + (c - a) * uz + (a - b - c + d) * ux * uz;
}
export function fbm(x, z, oct = 5) {
  let s = 0, amp = 0.5, f = 1, norm = 0;
  for (let i = 0; i < oct; i++) { s += amp * vnoise(x * f, z * f); norm += amp; amp *= 0.5; f *= 2.03; }
  return s / norm;
}
export const AIRFIELD = { cx: 0, cz: 400, flatR: 3200, fullR: 6800 };

// Ground height (y) at world x, z.
export function terrainHeight(x, z) {
  const d = Math.hypot(x - AIRFIELD.cx, z - AIRFIELD.cz);
  if (d <= AIRFIELD.flatR) return 0;
  const t = Math.min(1, (d - AIRFIELD.flatR) / (AIRFIELD.fullR - AIRFIELD.flatR));
  const ramp = t * t * (3 - 2 * t);
  const n = fbm(x * 0.00045 + 11.3, z * 0.00045 - 4.7, 5);
  const rn = 1 - Math.abs(fbm(x * 0.00105 - 3.1, z * 0.00105 + 8.2, 4) * 2 - 1);
  const ridge = rn * rn;
  const h = Math.max(0, n * n * 1.15 + ridge * 0.55 - 0.18);
  let hh = ramp * ramp * h * 780;
  // Far mountain ranges: sharp ridges and high peaks from ~5 km out to ~9 km.
  if (d > 5000) {
    const far = Math.min(1, (d - 5000) / 4200);
    const fr = far * far * (3 - 2 * far);
    const n2 = fbm(x * 0.00017 - 7.7, z * 0.00017 + 3.4, 5);
    const r2 = 1 - Math.abs(fbm(x * 0.00046 + 21.1, z * 0.00046 - 13.6, 4) * 2 - 1);
    const peak = Math.pow(Math.max(0, n2 - 0.2) * 1.55, 1.35) + Math.pow(r2, 3) * 0.42;
    hh += fr * peak * 1000;
  }
  return hh;
}
