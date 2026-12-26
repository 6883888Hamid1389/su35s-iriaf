#!/usr/bin/env python3
"""Build a low-poly Su-35S (IRIAF blue-grey camo) as GLB + OBJ/MTL.

Shape and proportions are measured from public 3-view drawings of the
Su-35S (Flanker-E): length 21.9 m, span 14.7 m, height 5.9 m.
Axes: +X right, +Y up, +Z nose forward. Units: meters.
No external dependencies.
"""
import json
import math
import os
import struct
import zlib

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "model")
os.makedirs(OUT, exist_ok=True)

# ---------------------------------------------------------------------------
# Materials (sRGB colours, metallic, roughness)
# ---------------------------------------------------------------------------
MATS = {
    "camo":       ((0.60, 0.71, 0.79), 0.10, 0.60),   # textured (su35_camo.png)
    "belly":      ((0.76, 0.84, 0.90), 0.08, 0.62),
    "radome":     ((0.56, 0.60, 0.64), 0.15, 0.50),
    "canopy":     ((0.38, 0.54, 0.74), 0.00, 0.06),   # glass (alpha blend in GLB)
    "metal_dark": ((0.22, 0.23, 0.25), 0.35, 0.50),
    "metal":      ((0.46, 0.48, 0.51), 0.35, 0.42),
    "black":      ((0.04, 0.04, 0.05), 0.20, 0.70),
    "red":        ((0.72, 0.12, 0.11), 0.05, 0.60),
    "green":      ((0.10, 0.50, 0.26), 0.05, 0.60),
    "white":      ((0.88, 0.89, 0.90), 0.05, 0.60),
    "nav_red":    ((0.55, 0.05, 0.04), 0.00, 0.25),
    "nav_green":  ((0.05, 0.45, 0.13), 0.00, 0.25),
    "nav_white":  ((0.80, 0.80, 0.78), 0.00, 0.25),
}
EMISSIVE = {
    "nav_red":   [1.00, 0.07, 0.04],
    "nav_green": [0.06, 1.00, 0.22],
    "nav_white": [1.00, 0.95, 0.82],
}
# Materials that get box-projected UVs (same 8 m tiling as the camo texture)
TEX_MATS = {"camo", "belly", "radome", "metal_dark"}
# Painted surfaces: full PBR detail (normal + occlusion/roughness/metal map)
DETAIL_MATS = {"camo", "belly", "radome"}


def srgb_to_linear(c):
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


# ---------------------------------------------------------------------------
# Triangle store and vector helpers
# ---------------------------------------------------------------------------
TRIS = []  # (part, mat, a, b, c)


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def norm(v):
    l = math.sqrt(dot(v, v))
    return (v[0] / l, v[1] / l, v[2] / l) if l > 1e-12 else (0.0, 1.0, 0.0)


def centroid(a, b, c):
    return ((a[0] + b[0] + c[0]) / 3.0,
            (a[1] + b[1] + c[1]) / 3.0,
            (a[2] + b[2] + c[2]) / 3.0)


def tri(part, mat, a, b, c, want=None):
    """Add a triangle. If `want` is given, orient the face toward it."""
    n = cross(sub(b, a), sub(c, a))
    if math.sqrt(dot(n, n)) < 1e-12:
        return
    if want is not None:
        if dot(n, want) < 0:
            b, c = c, b
    TRIS.append((part, mat, a, b, c))


def quad(part, mat, a, b, c, d, want=None):
    tri(part, mat, a, b, c, want)
    tri(part, mat, a, c, d, want)


def mid(a, b):
    return ((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5, (a[2] + b[2]) * 0.5)


def emit_quad(part, mat_fn, a, b, c, d, want):
    tri(part, mat_fn(centroid(a, b, c)), a, b, c, want)
    tri(part, mat_fn(centroid(a, c, d)), a, c, d, want)


def quad_sub(part, mat_fn, a, b, c, d, want, depth=1):
    """Quad with bilinear subdivision, so camouflage blotches stay organic."""
    if depth <= 0:
        emit_quad(part, mat_fn, a, b, c, d, want)
        return
    ab, bc, cd, da = mid(a, b), mid(b, c), mid(c, d), mid(d, a)
    m = mid(ab, cd)
    quad_sub(part, mat_fn, a, ab, m, da, want, depth - 1)
    quad_sub(part, mat_fn, ab, b, bc, m, want, depth - 1)
    quad_sub(part, mat_fn, m, bc, c, cd, want, depth - 1)
    quad_sub(part, mat_fn, da, m, cd, d, want, depth - 1)


def tri_sub(part, mat_fn, a, b, c, want, depth=0):
    if depth <= 0:
        tri(part, mat_fn(centroid(a, b, c)), a, b, c, want)
        return
    ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
    tri_sub(part, mat_fn, a, ab, ca, want, depth - 1)
    tri_sub(part, mat_fn, ab, b, bc, want, depth - 1)
    tri_sub(part, mat_fn, ca, bc, c, want, depth - 1)
    tri_sub(part, mat_fn, ab, bc, ca, want, depth - 1)


def mirror_x(part):
    """Mirror every triangle of `part` across the X=0 plane (keep outward winding)."""
    out = []
    for (p, m, a, b, c) in TRIS:
        if p == part:
            out.append((p + "_l", m,
                        (-a[0], a[1], a[2]),
                        (-c[0], c[1], c[2]),
                        (-b[0], b[1], b[2])))
    TRIS.extend(out)


def clamp(v, lo=0.0, hi=1.0):
    return max(lo, min(hi, v))


# ---------------------------------------------------------------------------
# 2D polygon helpers (ear clipping)
# ---------------------------------------------------------------------------
def poly_area(poly):
    s = 0.0
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        s += x1 * y2 - x2 * y1
    return s * 0.5


def ccw(poly):
    return list(poly) if poly_area(poly) >= 0 else list(reversed(poly))


def triangulate(poly):
    n = len(poly)

    def area2(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    def inside(p, a, b, c):
        return area2(a, b, p) >= 0 and area2(b, c, p) >= 0 and area2(c, a, p) >= 0

    idx = list(range(n))
    tris = []
    guard = 0
    while len(idx) > 3 and guard < 5000:
        guard += 1
        clipped = False
        for i in range(len(idx)):
            ia, ib, ic = idx[i - 1], idx[i], idx[(i + 1) % len(idx)]
            a, b, c = poly[ia], poly[ib], poly[ic]
            if area2(a, b, c) <= 1e-9:
                continue
            ok = True
            for j in idx:
                if j in (ia, ib, ic):
                    continue
                if inside(poly[j], a, b, c):
                    ok = False
                    break
            if ok:
                tris.append((ia, ib, ic))
                idx.pop(i)
                clipped = True
                break
        if not clipped:
            break
    if len(idx) == 3:
        tris.append(tuple(idx))
    return tris


# ---------------------------------------------------------------------------
# Camouflage texture: light blue-grey base with dark blue blotches (IRIAF
# Su-35). Tileable 512x512 PNG; each tile covers 8 x 8 meters in world space.
# Faces are box-projected (top / side / front) so the blotches wrap cleanly.
# ---------------------------------------------------------------------------
TEX_SIZE = 2048
TEX_METERS = 8.0
TEX_SCALE = 1.0 / TEX_METERS
CAMO_LIGHT = (0.60, 0.71, 0.79)
CAMO_DARK = (0.33, 0.47, 0.61)


def camo_mat(c):
    return "camo"


def face_uv(p, n):
    """Box projection of a point on a face with normal n -> texture UV."""
    ax, ay, az = abs(n[0]), abs(n[1]), abs(n[2])
    if ay >= ax and ay >= az:
        return (p[0] * TEX_SCALE, p[2] * TEX_SCALE)
    if ax >= az:
        return (p[2] * TEX_SCALE + 0.37, p[1] * TEX_SCALE + 0.11)
    return (p[0] * TEX_SCALE + 0.23, p[1] * TEX_SCALE + 0.57)


def _hash2(ix, iy, seed):
    n = (ix * 374761393 + iy * 668265263 + seed * 2246822519) & 0xffffffff
    n = ((n ^ (n >> 13)) * 1274126177) & 0xffffffff
    n ^= n >> 16
    return (n & 0xffffff) / 16777215.0


def _vnoise(x, y, period, seed):
    x0, y0 = math.floor(x), math.floor(y)
    fx, fy = x - x0, y - y0
    fx = fx * fx * (3 - 2 * fx)
    fy = fy * fy * (3 - 2 * fy)

    def H(ix, iy):
        return _hash2(ix % period, iy % period, seed)

    a, b = H(x0, y0), H(x0 + 1, y0)
    c, d = H(x0, y0 + 1), H(x0 + 1, y0 + 1)
    return (a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy


def _mix(a, b, t):
    return tuple(a[k] + (b[k] - a[k]) * t for k in range(3))


def build_camo_png():
    n = TEX_SIZE
    field = []
    for j in range(n):
        v = j / n
        for i in range(n):
            u = i / n
            field.append(0.56 * _vnoise(u * 3, v * 3, 3, 1)
                         + 0.30 * _vnoise(u * 6, v * 6, 6, 2)
                         + 0.14 * _vnoise(u * 12, v * 12, 12, 3))
    thr = sorted(field)[int(len(field) * 0.62)]   # ~38 % dark coverage
    soft = 0.030
    rows = []
    for j in range(n):
        row = bytearray()
        for i in range(n):
            t = clamp((field[j * n + i] - (thr - soft)) / (2 * soft))
            t = t * t * (3 - 2 * t)
            r, g, b = _mix(CAMO_LIGHT, CAMO_DARK, t)
            row += bytes((int(r * 255 + 0.5), int(g * 255 + 0.5), int(b * 255 + 0.5)))
        rows.append(bytes(row))
    raw = b"".join(b"\x00" + r for r in rows)

    def chunk(tag, data):
        return (struct.pack(">I", len(data)) + tag + data
                + struct.pack(">I", zlib.crc32(tag + data) & 0xffffffff))

    return (b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", struct.pack(">IIBBBBB", n, n, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 9))
            + chunk(b"IEND", b""))


CAMO_PNG = build_camo_png()
with open(os.path.join(OUT, "su35_camo.png"), "wb") as _f:
    _f.write(CAMO_PNG)


# ---------------------------------------------------------------------------
# Panel detail maps (normal + ORM), tileable, same 8 m box projection.
# Recessed panel seams, rivet rows, hatches and grime are generated here so the
# paint stops looking flat. No external image is used.
# ---------------------------------------------------------------------------
DET_SIZE = 1024


def _rng(seed, i):
    return _hash2(i, 13, seed)


def _build_detail_pngs():
    n = DET_SIZE
    H = [0.0] * (n * n)
    seam = [0.0] * (n * n)

    def mark(x, y, d, s):
        i = (y % n) * n + (x % n)
        H[i] += d
        if s > seam[i]:
            seam[i] = s

    def vline(x, y0, y1, w=1, d=0.9, rivets=False):
        for yy in range(y0, y1):
            for dx in range(-w, w + 1):
                mark(x + dx, yy, -d * (0.62 if dx == 0 else 0.26), 0.92 if dx == 0 else 0.45)
            if rivets and (yy % 12) < 1:
                mark(x - 4, yy, 0.09, 0.0)
                mark(x + 4, yy, 0.09, 0.0)

    def hline(y, x0, x1, w=1, d=0.9, rivets=False):
        for xx in range(x0, x1):
            for dy in range(-w, w + 1):
                mark(xx, y + dy, -d * (0.62 if dy == 0 else 0.26), 0.92 if dy == 0 else 0.45)
            if rivets and (xx % 12) < 1:
                mark(xx, y - 4, 0.09, 0.0)
                mark(xx, y + 4, 0.09, 0.0)

    # Long segmented panel seams
    for k in range(1, 9):
        x = int(n * (k / 9.0) + (_rng(1, k) - 0.5) * 60)
        y = int(_rng(2, k) * 80)
        j = 0
        while y < n + 40:
            ln = int(120 + 190 * _rng(3, k * 31 + j))
            vline(x, y, y + ln, rivets=True)
            y += ln + int(3 + 10 * _rng(4, k * 31 + j))
            j += 1
    for k in range(1, 10):
        y = int(n * (k / 10.0) + (_rng(5, k) - 0.5) * 50)
        x = int(_rng(6, k) * 90)
        j = 0
        while x < n + 40:
            ln = int(140 + 210 * _rng(7, k * 29 + j))
            hline(y, x, x + ln, rivets=True)
            x += ln + int(3 + 10 * _rng(8, k * 29 + j))
            j += 1
    # Access hatches (thin outlines)
    for (x0, y0, x1, y1) in ((136, 92, 338, 236), (512, 118, 660, 262), (712, 428, 842, 574),
                             (214, 596, 398, 718), (548, 744, 706, 884), (74, 812, 196, 946)):
        vline(x0, y0, y1, d=0.75)
        vline(x1, y0, y1, d=0.75)
        hline(y0, x0, x1, d=0.75)
        hline(y1, x0, x1, d=0.75)

    normal_rows = []
    orm_rows = []
    S = 0.42
    for y in range(n):
        yp = ((y - 1) % n) * n
        yn = ((y + 1) % n) * n
        row = y * n
        nrow = bytearray(n * 3)
        orow = bytearray(n * 3)
        gy = y / n
        for x in range(n):
            i = row + x
            hl = H[row + (x - 1) % n]
            hr = H[row + (x + 1) % n]
            hu = H[yp + x]
            hd = H[yn + x]
            nx = (hl - hr) * S
            ny = (hd - hu) * S
            inv = 1.0 / math.sqrt(nx * nx + ny * ny + 1.0)
            o = x * 3
            nrow[o] = int((0.5 + 0.5 * nx * inv) * 255 + 0.5)
            nrow[o + 1] = int((0.5 + 0.5 * ny * inv) * 255 + 0.5)
            nrow[o + 2] = int((0.5 + 0.5 * inv) * 255 + 0.5)
            g = (_vnoise(x / n * 8.0, gy * 8.0, 8, 21) * 0.62
                 + _vnoise(x / n * 24.0, gy * 24.0, 24, 22) * 0.38)
            f = (i * 2654435761 & 0xffff) / 65535.0
            s = seam[i]
            ao = 1.0 - 0.34 * s - 0.10 * max(0.0, g - 0.45)
            rough = 0.50 + 0.14 * (g - 0.5) + 0.05 * (f - 0.5) + 0.30 * s
            rough = clamp(rough, 0.22, 0.95)
            metal = clamp(0.94 + 0.06 * (f - 0.5), 0.0, 1.0)
            orow[o] = int(clamp(ao) * 255 + 0.5)
            orow[o + 1] = int(rough * 255 + 0.5)
            orow[o + 2] = int(metal * 255 + 0.5)
        normal_rows.append(bytes(nrow))
        orm_rows.append(bytes(orow))

    def png(rows):
        raw = b"".join(b"\x00" + r for r in rows)

        def chunk(tag, data):
            return (struct.pack(">I", len(data)) + tag + data
                    + struct.pack(">I", zlib.crc32(tag + data) & 0xffffffff))

        return (b"\x89PNG\r\n\x1a\n"
                + chunk(b"IHDR", struct.pack(">IIBBBBB", n, n, 8, 2, 0, 0, 0))
                + chunk(b"IDAT", zlib.compress(raw, 9))
                + chunk(b"IEND", b""))

    return png(normal_rows), png(orm_rows)


NORMAL_PNG, DETAIL_PNG = _build_detail_pngs()
with open(os.path.join(OUT, "su35_normal.png"), "wb") as _f:
    _f.write(NORMAL_PNG)
with open(os.path.join(OUT, "su35_detail.png"), "wb") as _f:
    _f.write(DETAIL_PNG)


# ---------------------------------------------------------------------------
# Superellipse rings (cross sections)
# ---------------------------------------------------------------------------
def super_ring(z, w, yt, yb, seg, p=2.3, w_bot=None, w_top=None):
    """Superellipse ring. w_bot narrows the belly tunnel, w_top narrows the upper deck."""
    yc = (yt + yb) * 0.5
    ht = (yt - yb) * 0.5
    e = 2.0 / p
    pts = []
    for i in range(seg):
        t = 2 * math.pi * i / seg
        cs, sn = math.cos(t), math.sin(t)
        x = w * math.copysign(abs(cs) ** e, cs)
        y = yc + ht * math.copysign(abs(sn) ** e, sn)
        if w_bot is not None and y < yc:
            k = clamp((yc - y) / ht)
            x *= 1.0 - (1.0 - w_bot / w) * (k ** 1.5)
        elif w_top is not None and y > yc:
            k = clamp((y - yc) / ht)
            x *= 1.0 - (1.0 - w_top / w) * (k ** 1.5)
        pts.append((x, y, z))
    return pts


def _resample_ring(pts, n):
    """Resample a closed 2D ring to exactly n points by arc length."""
    if len(pts) == n:
        return list(pts)
    # cumulative distances
    d = [0.0]
    for i in range(len(pts)):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % len(pts)]
        d.append(d[-1] + math.hypot(x2 - x1, y2 - y1))
    total = d[-1]
    out = []
    for k in range(n):
        target = total * k / n
        # find segment
        idx = 0
        for i in range(len(pts)):
            if d[i + 1] >= target:
                idx = i
                break
        else:
            idx = len(pts) - 1
        seglen = d[idx + 1] - d[idx]
        t = (target - d[idx]) / seglen if seglen > 1e-12 else 0.0
        x1, y1 = pts[idx]
        x2, y2 = pts[(idx + 1) % len(pts)]
        out.append((x1 + (x2 - x1) * t, y1 + (y2 - y1) * t))
    return out


def body_ring(z, ws, ys, yt, wt, yb, wb):
    """Rear-fuselage ring: flat-topped spine, sloped sides to shoulder, belly tunnel.
    Resampled to FUS_SEG points."""
    crown = min(0.015, 0.075 * max(0.0, yt - ys))
    ytk = yt - crown
    d = ytk - ys
    TP, SL, LOW = 8, 10, 8
    upper_right = [(0.0, yt)]
    for j in range(1, TP + 1):
        x = wt * j / TP
        upper_right.append((x, yt - crown * (x / wt) ** 1.6))
    p0 = (wt, ytk)
    p1 = (wt + 0.35 * (ws - wt), ytk - 0.06 * d)
    p2 = (wt + 0.80 * (ws - wt), ys + 0.30 * d)
    p3 = (ws, ys)
    for k in range(1, SL + 1):
        s = k / SL
        b0, b1, b2, b3 = (1 - s) ** 3, 3 * s * (1 - s) ** 2, 3 * s * s * (1 - s), s ** 3
        upper_right.append((b0 * p0[0] + b1 * p1[0] + b2 * p2[0] + b3 * p3[0],
                            b0 * p0[1] + b1 * p1[1] + b2 * p2[1] + b3 * p3[1]))
    ring = list(reversed(upper_right)) + [(-x, y) for (x, y) in upper_right[1:]]
    side = []
    for k in range(1, LOW + 1):
        s = k / LOW
        side.append((wb + (ws - wb) * (1 - s) ** 1.5, ys - (ys - yb) * s))
    ring += [(-x, y) for (x, y) in side]
    ring += [(-0.5 * wb, yb), (0.0, yb), (0.5 * wb, yb)]
    ring += [(x, y) for (x, y) in reversed(side)]
    ring = _resample_ring(ring, FUS_SEG)
    return [(x, y, z) for (x, y) in ring]


# ---------------------------------------------------------------------------
# Fuselage (central body + nose + tail boom, lofted)
# Numbers from the side/top 3-view: X = half width, YT/YB = top/bottom.
# ---------------------------------------------------------------------------
FUS = [
    # z, half_width, shoulder_y, y_top, top_half_width, y_bottom, belly_half_width, tent
    (8.45, 0.640, None, 0.620, None, -0.675, None, False),   # radome base (round, axis y=-0.02)
    (8.05, 0.665, None, 0.645, None, -0.700, None, False),
    (7.35, 0.700, None, 0.680, None, -0.660, None, False),   # windshield front
    (6.55, 0.760, None, 0.740, None, -0.750, None, False),
    (5.60, 0.840, None, 0.780, None, -0.830, None, False),
    (4.60, 0.920, None, 0.830, 0.65, -0.870, 0.80, False),
    # Behind the canopy: narrow spine on top, sides sloping out to the wing-top
    # shoulder, belly tunnel between the intakes. Front-of-engine deck raised.
    (4.20, 0.930, 0.06, 0.910, 0.55, -0.945, 0.74, True),
    (3.20, 0.960, 0.04, 0.810, 0.55, -0.875, 0.60, True),
    (1.60, 1.000, 0.03, 0.670, 0.56, -0.755, 0.50, True),
    (0.00, 1.050, 0.02, 0.500, 0.58, -0.735, 0.50, True),
    (-1.80, 1.120, 0.02, 0.410, 0.60, -0.755, 0.50, True),
    (-3.00, 1.260, 0.02, 0.370, 0.72, -0.795, 0.56, True),
    (-3.60, 1.400, 0.02, 0.350, 0.90, -0.815, 0.60, True),  # rear deck widens over the nacelles
    (-4.60, 1.620, 0.00, 0.300, 1.35, -0.770, 0.64, True),
    (-5.60, 1.760, -0.02, 0.260, 1.60, -0.720, 0.70, True),
    (-6.70, 1.850, -0.04, 0.220, 1.72, -0.650, 0.72, True),
    (-7.35, 1.830, -0.05, 0.180, 1.68, -0.600, 0.70, True),
    # tail boom between the nozzles (real 3D volume, flat top, sloped sides)
    (-7.80, 1.380, 0.02, 0.120, 1.20, -0.560, 0.90, True),
    (-8.40, 0.900, 0.00, 0.100, 0.80, -0.550, 0.60, True),
    (-9.10, 0.550, -0.04, 0.040, 0.50, -0.550, 0.45, True),
    (-9.70, 0.380, -0.08, -0.020, 0.35, -0.530, 0.30, True),
    (-10.10, 0.300, -0.12, -0.090, 0.28, -0.520, 0.26, True),
    (-10.34, 0.240, -0.16, -0.170, 0.22, -0.490, 0.20, True),
    (-10.48, 0.150, -0.19, -0.290, 0.14, -0.430, 0.13, True),
    (-10.55, 0.060, -0.21, -0.380, 0.06, -0.400, 0.06, True),
]
TAIL_TIP = (0.0, -0.420, -10.58)
FUS_SEG = 200

# Radome: circular tangent ogive. Length 2.5 m, base radius 0.64 m, sharp tip.
RAD_BASE_Z, RAD_TIP_Z, RAD_R = 8.45, 10.95, 0.640
RAD_L = RAD_TIP_Z - RAD_BASE_Z
# Straight axis: the radome is a circular cone of revolution, symmetric top/bottom and left/right.
RAD_BASE_Y, RAD_TIP_Y = -0.02, -0.11
RAD_RHO = (RAD_R * RAD_R + RAD_L * RAD_L) / (2 * RAD_R)
NOSE_TIP = (0.0, RAD_TIP_Y, RAD_TIP_Z)


def rad_radius(x):
    """Tangent-ogive radius at distance x behind the nose tip."""
    return math.sqrt(max(0.0, RAD_RHO * RAD_RHO - (RAD_L - x) ** 2)) + RAD_R - RAD_RHO


def rad_axis_y(x):
    """Drooped radome axis: y at distance x behind the tip."""
    return RAD_TIP_Y + (RAD_BASE_Y - RAD_TIP_Y) * (x / RAD_L)


def fus_section(z):
    """(half_width, y_top, y_bottom) of the fuselage at z."""
    for k in range(len(FUS) - 1):
        z1, z2 = FUS[k][0], FUS[k + 1][0]
        if z2 <= z <= z1:
            t = (z1 - z) / (z1 - z2)
            return tuple(FUS[k][i] + (FUS[k + 1][i] - FUS[k][i]) * t for i in (1, 3, 5))
    return FUS[-1][1], FUS[-1][3], FUS[-1][5]


def fus_bottom_y(z, x=0.0, p=2.3):
    """Y of the fuselage underside at (x, z)."""
    w, yt, yb = fus_section(z)
    yc = 0.5 * (yt + yb)
    ht = 0.5 * (yt - yb)
    t = clamp(abs(x) / w)
    return yc - ht * (1.0 - t ** p) ** (1.0 / p)


def fus_mat(cen):
    x, y, z = cen
    if z > RAD_BASE_Z:
        return "radome"
    if z < -10.48:
        return "metal_dark"
    if y < -0.42:
        return "belly"
    return camo_mat(cen)


def build_fuselage():
    # Nose radome: circular ogive that narrows smoothly to a sharp tip.
    xs = [0.05, 0.12, 0.22, 0.35, 0.52, 0.74, 1.00, 1.30, 1.62, 1.96, 2.26, RAD_L]
    rad_rings = []
    for x in xs:
        r = rad_radius(x)
        yc = rad_axis_y(x)
        rad_rings.append(super_ring(RAD_TIP_Z - x, r, yc + r, yc - r, FUS_SEG, p=2.0))
    for k in range(len(rad_rings) - 1):
        ra, rb = rad_rings[k], rad_rings[k + 1]
        for i in range(FUS_SEG):
            j = (i + 1) % FUS_SEG
            a, b, c, d = ra[i], ra[j], rb[j], rb[i]
            cen = centroid(a, b, c)
            yc = rad_axis_y(RAD_TIP_Z - cen[2])
            quad("radome_nose", "radome", a, b, c, d, (cen[0], cen[1] - yc, 0.0))
    for i in range(FUS_SEG):
        j = (i + 1) % FUS_SEG
        tri("radome_nose", "radome", rad_rings[0][i], rad_rings[0][j], NOSE_TIP, (0, 0, 1))

    # Pitot boom ahead of the tip (thin dark rod along the radome axis).
    prof = [(11.40, 0.006), (11.31, 0.013), (11.10, 0.017), (10.92, 0.024)]
    pseg = 12
    prings, pcen = [], []
    for (z, r) in prof:
        yc = RAD_TIP_Y
        pcen.append((0.0, yc, z))
        prings.append([(r * math.cos(2 * math.pi * i / pseg),
                        yc + r * math.sin(2 * math.pi * i / pseg), z) for i in range(pseg)])
    for k in range(len(prings) - 1):
        for i in range(pseg):
            j = (i + 1) % pseg
            a, b, c, d = prings[k][i], prings[k][j], prings[k + 1][j], prings[k + 1][i]
            cen = centroid(a, b, c)
            cy = 0.5 * (pcen[k][1] + pcen[k + 1][1])
            quad("pitot", "metal_dark", a, b, c, d, (cen[0], cen[1] - cy, 0.0))
    for i in range(pseg):
        j = (i + 1) % pseg
        tri("pitot", "metal_dark", prings[0][i], prings[0][j], pcen[0], (0, 0, 1))

    # Fuselage + tail boom.
    rings = []
    for (z, w, ys, yt, wt, yb, wb, tent) in FUS:
        if tent:
            rings.append(body_ring(z, w, ys, yt, wt, yb, wb))
        else:
            rings.append(super_ring(z, w, yt, yb, FUS_SEG, p=2.0, w_bot=wb, w_top=wt))
    for r in range(len(rings) - 1):
        ra, rb = rings[r], rings[r + 1]
        yc = 0.25 * (FUS[r][3] + FUS[r][5] + FUS[r + 1][3] + FUS[r + 1][5])
        for i in range(FUS_SEG):
            j = (i + 1) % FUS_SEG
            a, b, c, d = ra[i], ra[j], rb[j], rb[i]
            cen = centroid(a, b, c)
            want = (cen[0], cen[1] - yc, 0.0)
            if cen[2] > -10.48 and cen[1] > -0.42:
                quad_sub("fuselage", fus_mat, a, b, c, d, want, depth=0)
            else:
                quad_sub("fuselage", fus_mat, a, b, c, d, want, depth=0)
    for i in range(FUS_SEG):
        j = (i + 1) % FUS_SEG
        tri("fuselage", "metal_dark", rings[-1][i], rings[-1][j], TAIL_TIP, (0, 0, -1))


# ---------------------------------------------------------------------------
# Canopy (single-seat bubble), plus OLS-35 IRST ball ahead of windshield
# ---------------------------------------------------------------------------
CANOPY = [
    # z, half_width, y_top, y_bottom  (diamond/lozenge bubble canopy)
    (7.45, 0.100, 0.700, 0.610),
    (7.15, 0.265, 0.910, 0.610),
    (6.75, 0.380, 1.080, 0.610),
    (6.35, 0.440, 1.190, 0.610),
    (5.90, 0.460, 1.230, 0.610),
    (5.40, 0.460, 1.200, 0.630),
    (4.90, 0.435, 1.090, 0.650),
    (4.50, 0.355, 0.920, 0.680),
    (4.20, 0.220, 0.770, 0.700),
]
CAN_SEG = 160


def canopy_sec(z):
    """(half_width, y_top, y_bottom) of the canopy at z (linear between rows)."""
    for k in range(len(CANOPY) - 1):
        z1, z2 = CANOPY[k][0], CANOPY[k + 1][0]
        if z2 <= z <= z1:
            t = (z1 - z) / (z1 - z2)
            return tuple(CANOPY[k][i] + (CANOPY[k + 1][i] - CANOPY[k][i]) * t for i in (1, 2, 3))
    return CANOPY[-1][1], CANOPY[-1][2], CANOPY[-1][3]


def build_canopy_frame(z0, z1, mat="metal_dark"):
    """Frame hoop around the bubble between z0 and z1 (slightly proud of the glass)."""
    rings = []
    for z in (z0, z1):
        w, yt, yb = canopy_sec(z)
        rings.append(super_ring(z, w + 0.010, yt + 0.010, yb - 0.004, CAN_SEG, p=2.0))
    ra, rb = rings
    yc = 0.5 * (canopy_sec(z0)[1] + canopy_sec(z0)[2])
    for i in range(CAN_SEG):
        j = (i + 1) % CAN_SEG
        a, b, c, d = ra[i], ra[j], rb[j], rb[i]
        cen = centroid(a, b, c)
        quad("canopy_frame", mat, a, b, c, d, (cen[0], cen[1] - yc, 0.0))


def build_canopy():
    build_canopy_frame(6.64, 6.46)   # windshield arch
    build_canopy_frame(4.40, 4.26)   # rear frame arch
    rings = [super_ring(z, w, yt, yb, CAN_SEG, p=2.0) for (z, w, yt, yb) in CANOPY]
    for r in range(len(rings) - 1):
        ra, rb = rings[r], rings[r + 1]
        yc = 0.25 * (CANOPY[r][2] + CANOPY[r][3] + CANOPY[r + 1][2] + CANOPY[r + 1][3])
        for i in range(CAN_SEG):
            j = (i + 1) % CAN_SEG
            a, b, c, d = ra[i], ra[j], rb[j], rb[i]
            cen = centroid(a, b, c)
            quad_sub("canopy", lambda c: "canopy", a, b, c, d, (cen[0], cen[1] - yc, 0.0), depth=0)
    for i in range(CAN_SEG):
        j = (i + 1) % CAN_SEG
        tri("canopy", "canopy", rings[0][i], rings[0][j], (0, 0.80, 7.60), (0, 0, 1))
        tri("canopy", "canopy", rings[-1][i], rings[-1][j], (0, 0.68, 3.90), (0, 0, -1))
    # canopy frame hoop (windshield arch) - thin strip, lighter colour
    # OLS-35 IRST ball (offset to starboard, ahead of windshield)
    sphere("ols", "metal_dark", (0.20, 0.68, 7.78), 0.085, seg=12, rows=6)


def sphere(part, mat, c, r, seg=8, rows=4):
    cx, cy, cz = c
    rings = []
    for k in range(1, rows):
        ph = math.pi * k / rows
        rr = r * math.sin(ph)
        yy = cy + r * math.cos(ph)
        rings.append([(cx + rr * math.sin(2 * math.pi * i / seg), yy,
                       cz + rr * math.cos(2 * math.pi * i / seg)) for i in range(seg)])
    top = (cx, cy + r, cz)
    bot = (cx, cy - r, cz)
    for i in range(seg):
        j = (i + 1) % seg
        tri(part, mat, top, rings[0][i], rings[0][j], (0, 1, 0))
        for k in range(len(rings) - 1):
            a, b, c2, d = rings[k][i], rings[k][j], rings[k + 1][j], rings[k + 1][i]
            cen = centroid(a, b, c2)
            quad(part, mat, a, b, c2, d, (cen[0] - cx, cen[1] - cy, cen[2] - cz))
        tri(part, mat, bot, rings[-1][j], rings[-1][i], (0, -1, 0))


# ---------------------------------------------------------------------------
# Horizontal surfaces built from a top-view (x, z) polygon as a thin prism
# ---------------------------------------------------------------------------
def loft_box_z(part, mat, secs, front_mat=None, back_mat=None):
    """Closed box lofted along Z. secs: (z, x0, x1, y0, y1), front (largest z) first."""
    rings = []
    for (z, x0, x1, y0, y1) in secs:
        rings.append([(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)])
    for k in range(len(rings) - 1):
        ra, rb = rings[k], rings[k + 1]
        cx = 0.5 * (secs[k][1] + secs[k][2])
        cy = 0.5 * (secs[k][3] + secs[k][4])
        for i in range(4):
            j = (i + 1) % 4
            a, b, c, d = ra[i], ra[j], rb[j], rb[i]
            cen = centroid(a, b, c)
            quad(part, mat, a, b, c, d, (cen[0] - cx, cen[1] - cy, 0.0))
    quad(part, front_mat or mat, rings[0][0], rings[0][1], rings[0][2], rings[0][3], (0, 0, 1))
    quad(part, back_mat or mat, rings[-1][0], rings[-1][1], rings[-1][2], rings[-1][3], (0, 0, -1))


def prism_xz(part, poly_xz, base_y, thick_fn, top_mat_fn, bot_mat, edge_mat_fn, top_depth=0, bot_depth=0, camber_fn=None):
    poly = ccw(poly_xz)
    n = len(poly)
    top, bot = [], []
    for (x, z) in poly:
        t = thick_fn(x, z)
        y = base_y(x, z) if callable(base_y) else base_y
        dt, db = (camber_fn(x, z) if camber_fn else (0.0, 0.0))
        top.append((x, y + t + dt, z))
        bot.append((x, y - t + db, z))
    for (ia, ib, ic) in triangulate(poly):
        a, b, c = poly[ia], poly[ib], poly[ic]
        tri_sub(part, top_mat_fn, top[ia], top[ib], top[ic], (0, 1, 0), depth=top_depth)
        _bf = bot_mat if callable(bot_mat) else (lambda c, m=bot_mat: m)
        tri_sub(part, _bf, bot[ia], bot[ib], bot[ic], (0, -1, 0), depth=bot_depth)
    for i in range(n):
        j = (i + 1) % n
        p1, p2 = poly[i], poly[j]
        dx, dz = p2[0] - p1[0], p2[1] - p1[1]
        want = (dz, 0.0, -dx)
        quad(part, edge_mat_fn(p1, p2), top[i], top[j], bot[j], bot[i], want)


# ---------------------------------------------------------------------------
# Wing + LERX (leading-edge root extension), one polygon per side
# Measured planform: 42 deg leading edge, tip at x=7.30, tip chord 1.9 m.
# ---------------------------------------------------------------------------
WING_POLY = [
    (0.40, 8.10), (0.50, 7.60), (0.58, 6.80), (0.66, 6.18), (0.80, 4.88),
    (1.18, 3.57), (1.51, 2.26), (1.95, 0.96), (2.33, 0.17),   # LERX -> wing root LE
    (7.30, -4.30),                                             # wing tip LE
    (7.30, -6.20),                                             # wing tip TE
    (2.33, -4.98),                                             # wing root TE
    (1.60, -4.62), (1.30, -3.00), (1.00, -1.00), (0.50, 2.50),  # buried in body
]


def wing_thick(x, z):
    if x <= 2.33:
        return 0.06 + 0.18 * clamp((x - 0.50) / (2.33 - 0.50))
    return 0.24 - 0.175 * clamp((x - 2.33) / (7.30 - 2.33))


def wing_camber(x, z):
    if x < 2.30:
        return (0.0, 0.0)
    le = 0.17 - (x - 2.33) * 0.895
    te = -4.98 - (x - 2.33) * 0.248
    chord = le - te
    if chord <= 1e-6:
        return (0.0, 0.0)
    frac = (le - z) / chord
    frac = max(0.0, min(1.0, frac))
    camber = 0.05 * chord * (math.sin(math.pi * frac) ** 1.2)
    return (camber, camber * 0.35)


def build_wing():
    def top_mat(c):
        return camo_mat((c[0], 0.3, c[2]))

    def edge_mat(p1, p2):
        # leading edge (LERX + slats) light, trailing edge and tip camo
        if p1[1] > p2[1]:
            return "belly"
        return "camo"

    prism_xz("wing_r", WING_POLY, lambda x, z: -0.20, wing_thick, top_mat, "belly", edge_mat, top_depth=0, bot_depth=0, camber_fn=wing_camber)
    mirror_x("wing_r")


# ---------------------------------------------------------------------------
# Underside detail: underwing pylons, flap actuator fairings, ventral blade
# antennas, and the countermeasure dispenser boxes under the tail boom.
# ---------------------------------------------------------------------------
def build_underwing():
    part = "under_r"
    # Two weapon pylons per wing (streamlined, light grey).
    for xc in (2.95, 4.75):
        yb = -0.20 - wing_thick(xc, 0.0)
        zf, zb = -2.45, -4.15
        secs = [
            (zf, xc - 0.020, xc + 0.020, yb + 0.02, yb - 0.040),
            (zf - 0.40, xc - 0.050, xc + 0.050, yb + 0.02, yb - 0.165),
            (zb + 0.20, xc - 0.050, xc + 0.050, yb + 0.02, yb - 0.165),
            (zb, xc - 0.020, xc + 0.020, yb + 0.02, yb - 0.035),
        ]
        loft_box_z(part, "belly", secs, front_mat="metal_dark", back_mat="metal_dark")

    # Flap actuator fairings near the trailing edge.
    def te_z(x):
        return -4.98 - (x - 2.33) * (1.22 / (7.30 - 2.33))

    for xc in (3.35, 4.75, 6.10):
        yb = -0.20 - wing_thick(xc, 0.0)
        zc = te_z(xc) + 0.40
        secs = [
            (zc + 0.30, xc - 0.020, xc + 0.020, yb + 0.02, yb - 0.012),
            (zc + 0.10, xc - 0.050, xc + 0.050, yb + 0.02, yb - 0.062),
            (zc - 0.16, xc - 0.048, xc + 0.048, yb + 0.02, yb - 0.058),
            (zc - 0.34, xc - 0.018, xc + 0.018, yb + 0.02, yb - 0.012),
        ]
        loft_box_z(part, "belly", secs)
    mirror_x(part)


def build_under_antennas():
    for (z0, h) in ((9.28, 0.085), (6.95, 0.105), (0.85, 0.110), (-2.60, 0.100)):
        if z0 > RAD_BASE_Z:
            x = RAD_TIP_Z - z0
            y0 = rad_axis_y(x) - rad_radius(x)
        else:
            y0 = fus_bottom_y(z0, 0.0)
        a = (0.0, y0 + 0.02, z0 + 0.11)
        b = (0.0, y0 + 0.02, z0 - 0.13)
        c = (0.0, y0 - h, z0 - 0.20)
        d = (0.0, y0 - h + 0.03, z0 - 0.07)
        quad("ant_v", "metal_dark", a, b, c, d, (1, 0, 0))
        quad("ant_v", "metal_dark", a, b, c, d, (-1, 0, 0))


def build_tail_boxes():
    """Countermeasure dispenser boxes under the tail boom (production Su-35S)."""
    for (z0, z1) in ((-9.42, -9.62), (-9.70, -9.90)):
        for xc in (-0.135, 0.135):
            yc = fus_bottom_y(0.5 * (z0 + z1), xc)
            secs = [
                (z0, xc - 0.055, xc + 0.055, yc + 0.05, yc - 0.028),
                (z1, xc - 0.055, xc + 0.055, yc + 0.05, yc - 0.028),
            ]
            loft_box_z("tail_boxes", "metal_dark", secs)


# ---------------------------------------------------------------------------
# Twin vertical tails, canted outward ~6.5 deg, flag on outer faces
# ---------------------------------------------------------------------------
def build_vtail():
    part = "vtail_r"
    # (z, y) outline; root is buried in the engine nacelle
    poly = [
        (-4.06, 0.05),   # root leading edge (buried)
        (-6.45, 3.58),   # tip leading edge
        (-7.26, 3.42),   # tip trailing edge
        (-7.12, 0.05),   # root trailing edge (buried)
    ]

    def base_x(y):
        return 1.20 + 0.118 * (y - 0.05)

    def thick(y):
        return 0.085 - 0.045 * clamp((y - 0.05) / 3.53)

    polyc = ccw(poly)
    n = len(polyc)
    outer, inner = [], []
    for (z, y) in polyc:
        t = thick(y)
        outer.append((base_x(y) + t, y, z))
        inner.append((base_x(y) - t, y, z))
    for (ia, ib, ic) in triangulate(polyc):
        a, b, c = polyc[ia], polyc[ib], polyc[ic]
        cen = centroid((a[0], a[1], 0), (b[0], b[1], 0), (c[0], c[1], 0))  # (z, y, 0)
        tri(part, "camo", outer[ia], outer[ib], outer[ic], (1, 0.12, 0))
        tri(part, "camo", inner[ia], inner[ib], inner[ic], (-1, -0.12, 0))
    for i in range(n):
        j = (i + 1) % n
        p1, p2 = polyc[i], polyc[j]
        du, dv = p2[0] - p1[0], p2[1] - p1[1]
        want = (0.0, -du, dv)
        if dv > 0.5:                       # leading edge (goes up)
            mat = "belly"
        else:
            mat = "camo"
        quad(part, mat, outer[i], outer[j], inner[j], inner[i], want)

    # IRIAF flag on the outer face of the fin (green / white / red)
    zc = -6.66
    wdt, hgt = 0.72, 0.54
    y0 = 2.25
    stripe = hgt / 3.0
    for k, col in enumerate(("green", "white", "red")):
        ya = y0 + k * stripe
        yb = ya + stripe
        xa = base_x(ya) + thick(ya) + 0.015
        xb = base_x(yb) + thick(yb) + 0.015
        quad(part, col,
             (xa, ya, zc - wdt / 2), (xa, ya, zc + wdt / 2),
             (xb, yb, zc + wdt / 2), (xb, yb, zc - wdt / 2),
             (1, 0.12, 0))

    mirror_x(part)


# ---------------------------------------------------------------------------
# Horizontal stabilizers (all-moving tailplanes), slight anhedral
# ---------------------------------------------------------------------------
STAB_POLY = [
    (1.70, -4.89),   # root LE (buried in the rear body)
    (4.91, -8.39),   # tip LE
    (4.18, -9.22),   # tip TE
    (1.70, -7.47),   # root TE (buried)
]


def build_stab():
    def base_y(x, z):
        return -0.28 - 0.045 * clamp((x - 1.70) / 3.21)

    def thick(x, z):
        return 0.13 - 0.085 * clamp((x - 1.70) / 3.21)

    prism_xz("stab_r", STAB_POLY, base_y, thick,
             lambda c: camo_mat((c[0], -0.4, c[2])), "belly",
             lambda p1, p2: "camo", top_depth=0, bot_depth=0)
    mirror_x("stab_r")


# ---------------------------------------------------------------------------
# Lathe along Z (engine nacelles, nozzles, missiles, pods)
# ---------------------------------------------------------------------------
def lathe_z(part, cx, cy, profile, mats_fn, seg=16, cap_front=None, cap_back=None,
            ripple=0.0, inward=False):
    """profile: list of (z, radius). radius may be (rx, ry) tuple."""
    rings = []
    for (z, r) in profile:
        rx, ry = (r, r) if not isinstance(r, tuple) else r
        ring = []
        for i in range(seg):
            t = 2 * math.pi * i / seg
            k = 1.0 + (ripple if i % 2 else -ripple)
            ring.append((cx + rx * k * math.cos(t), cy + ry * k * math.sin(t), z))
        rings.append(ring)
    for r in range(len(rings) - 1):
        ra, rb = rings[r], rings[r + 1]
        for i in range(seg):
            j = (i + 1) % seg
            a, b, c, d = ra[i], ra[j], rb[j], rb[i]
            cen = centroid(a, b, c)
            w = (cen[0] - cx, cen[1] - cy, 0.0)
            want = (-w[0], -w[1], 0.0) if inward else w
            quad(part, mats_fn(cen, want), a, b, c, d, want)
    if cap_front is not None:
        for i in range(seg):
            j = (i + 1) % seg
            a, b = rings[0][i], rings[0][j]
            tri(part, cap_front, a, b, (cx, cy, rings[0][0][2]), (0, 0, 1))
    if cap_back is not None:
        for i in range(seg):
            j = (i + 1) % seg
            a, b = rings[-1][i], rings[-1][j]
            tri(part, cap_back, a, b, (cx, cy, rings[-1][0][2]), (0, 0, -1))


# ---------------------------------------------------------------------------
# Engine nacelles + thrust-vectoring nozzles
# ---------------------------------------------------------------------------
def build_engines():
    part = "engine_r"
    cx = 1.27

    def ring_lathe(part, prof, mats_fn, seg=32):
        """prof: list of (z, rx, ry, cy)"""
        rings = []
        for (z, rx, ry, cy) in prof:
            rings.append([(cx + rx * math.cos(2 * math.pi * i / seg),
                           cy + ry * math.sin(2 * math.pi * i / seg), z) for i in range(seg)])
        for r in range(len(rings) - 1):
            ra, rb = rings[r], rings[r + 1]
            cy = 0.25 * (prof[r][3] + prof[r + 1][3])
            for i in range(seg):
                j = (i + 1) % seg
                a, b, c, d = ra[i], ra[j], rb[j], rb[i]
                cen = centroid(a, b, c)
                want = (cen[0] - cx, cen[1] - cy, 0.0)
                if cen[1] >= -0.82:
                    quad(part, "belly" if cen[1] < -0.82 else camo_mat(cen), a, b, c, d, want)
                else:
                    quad(part, "belly", a, b, c, d, want)

    ring_lathe(part,
               [(-1.40, 0.36, 0.30, -0.40), (-2.60, 0.50, 0.46, -0.42),
                (-3.80, 0.60, 0.56, -0.45), (-5.20, 0.62, 0.60, -0.47),
                (-7.55, 0.61, 0.60, -0.50)],
               lambda cen: "belly" if cen[1] < -0.82 else camo_mat(cen), seg=64)

    # nozzle: petal ring with slight ripple (titanium grey, dark exit lip)
    def noz_mat(cen, want):
        return "metal" if cen[2] > -8.72 else "metal_dark"

    lathe_z(part, cx, -0.50,
            [(-7.55, 0.585), (-7.75, 0.625), (-8.35, 0.60), (-8.75, 0.56), (-9.00, 0.525)],
            noz_mat, seg=64, ripple=0.018)
    # nozzle interior (bright-metal ring then dark chamber)
    lathe_z(part, cx, -0.50, [(-9.00, 0.495), (-8.55, 0.47)],
            lambda cen, want: "metal_dark", seg=64, inward=True)
    lathe_z(part, cx, -0.50, [(-8.55, 0.47), (-8.15, 0.32), (-7.90, 0.07)],
            lambda cen, want: "black", seg=64, inward=True)
    for i in range(64):
        j = (i + 1) % 64
        t0 = 2 * math.pi * i / 64
        t1 = 2 * math.pi * j / 64
        tri(part, "black",
            (cx + 0.07 * math.cos(t0), -0.50 + 0.07 * math.sin(t0), -7.90),
            (cx + 0.07 * math.cos(t1), -0.50 + 0.07 * math.sin(t1), -7.90),
            (cx, -0.50, -7.80), (0, 0, -1))
    mirror_x(part)


# ---------------------------------------------------------------------------
# Air intakes (raked box under the LERX, top lip forward)
# ---------------------------------------------------------------------------
def build_intakes():
    part = "intake_r"
    # front opening: top lip at z=1.85, bottom lip at z=1.00
    it = (0.50, -0.27, 1.85)   # inner top (tucked under the LERX)
    ot = (1.38, -0.36, 1.85)   # outer top
    ib = (0.52, -1.04, 1.00)   # inner bottom
    ob = (1.38, -1.04, 1.00)   # outer bottom
    # back (buried in wing/nacelle)
    itb = (0.66, -0.22, -3.60)
    otb = (1.50, -0.32, -3.60)
    ibb = (0.70, -0.94, -3.60)
    obb = (1.50, -0.94, -3.60)
    quad(part, "black", it, ot, ob, ib, (0, 0.55, 0.84))          # opening
    # projecting lower lip at the intake mouth
    ib2 = (0.50, -1.105, 1.09)
    ob2 = (1.40, -1.105, 1.09)
    quad(part, "camo", ib, ob, ob2, ib2, (0, -0.35, 0.94))
    quad(part, "belly", ib2, ob2, ob, ib, (0, -1, 0))
    tri(part, "belly", ib2, ib, (0.52, -1.04, 0.93), (-1, 0, 0))
    tri(part, "belly", ob2, ob, (1.38, -1.04, 0.93), (1, 0, 0))
    quad(part, "camo", ot, it, itb, otb, (0, 1, 0))               # top ramp
    quad(part, "belly", ib, ob, obb, ibb, (0, -1, 0))             # bottom
    quad(part, "camo", ob, ot, otb, obb, (1, 0, 0))               # outer wall
    quad(part, "belly", it, ib, ibb, itb, (-1, 0, 0))             # inner wall
    mirror_x(part)


# ---------------------------------------------------------------------------
# Wingtip weapon rails + R-73 style short-range missiles
# ---------------------------------------------------------------------------
def build_tip_missiles():
    part = "tip_r"
    mx, my = 7.41, -0.20
    # rail
    lathe_z(part, mx - 0.04, -0.24, [(-2.55, (0.058, 0.032)), (-4.35, (0.058, 0.032))],
            lambda c, w: "metal_dark", seg=6, cap_front="metal_dark", cap_back="metal_dark")
    # missile: seeker, body, tail
    lathe_z(part, mx, my, [(-1.90, 0.012), (-2.08, 0.050), (-2.24, 0.082)],
            lambda c, w: "metal", seg=10)
    lathe_z(part, mx, my, [(-2.24, 0.082), (-4.60, 0.082), (-4.72, 0.060)],
            lambda c, w: "white", seg=10)
    lathe_z(part, mx, my, [(-4.72, 0.060), (-4.80, 0.030)],
            lambda c, w: "metal_dark", seg=10, cap_back="black")
    # four tail fins (small flat plates, both sides)
    for z0, z1 in ((-4.10, -4.72),):
        h0, h1 = 0.09, 0.24
        # horizontal fins (+x / -x)
        for s in (-1, 1):
            a = (mx + s * h0, my, z0)
            b = (mx + s * h1, my, z1)
            c = (mx + s * h1, my, z1 + 0.10)
            d = (mx + s * h0, my, z0 + 0.14)
            quad(part, "metal", a, b, c, d, (0, 1, 0))
            quad(part, "metal", a, b, c, d, (0, -1, 0))
        # vertical fins (+y / -y)
        for s in (-1, 1):
            a = (mx, my + s * h0, z0)
            b = (mx, my + s * h1, z1)
            c = (mx, my + s * h1, z1 + 0.10)
            d = (mx, my + s * h0, z0 + 0.14)
            quad(part, "metal", a, b, c, d, (1, 0, 0))
            quad(part, "metal", a, b, c, d, (-1, 0, 0))
    mirror_x(part)


# ---------------------------------------------------------------------------
# Small dorsal blade antennas
# ---------------------------------------------------------------------------
def build_antennas():
    for (z0, h, name) in ((2.95, 0.22, "ant1"), (-0.60, 0.20, "ant2")):
        # spine top y at given z
        for k in range(len(FUS) - 1):
            z1, z2 = FUS[k][0], FUS[k + 1][0]
            if z2 <= z0 <= z1:
                t = (z0 - z2) / (z1 - z2)
                y0 = FUS[k + 1][2] + (FUS[k][2] - FUS[k + 1][2]) * t
                break
        else:
            y0 = 0.8
        a = (0.0, y0 - 0.03, z0 + 0.12)
        b = (0.0, y0 - 0.03, z0 - 0.14)
        c = (0.0, y0 + h, z0 - 0.22)
        d = (0.0, y0 + h - 0.03, z0 - 0.08)
        quad(name, "camo", a, b, c, d, (1, 0, 0))
        quad(name, "camo", a, b, c, d, (-1, 0, 0))


# ---------------------------------------------------------------------------
# Panel-line helper: a thin raised strip between two 3D points
# ---------------------------------------------------------------------------
def panel_strip(part, p0, p1, w=0.012, h=0.006, mat="metal_dark"):
    ax, ay, az = p0
    bx, by, bz = p1
    dx, dy, dz = bx - ax, by - ay, bz - az
    L = math.sqrt(dx * dx + dy * dy + dz * dz)
    if L < 1e-6:
        return
    # perpendicular in XZ plane
    px, pz = -dz, dx
    pl = math.sqrt(px * px + pz * pz) or 1.0
    px, pz = px / pl, pz / pl
    # strip corners
    a = (ax + px * w * 0.5, ay + h, az + pz * w * 0.5)
    b = (ax - px * w * 0.5, ay + h, az - pz * w * 0.5)
    c = (bx - px * w * 0.5, by + h, bz - pz * w * 0.5)
    d = (bx + px * w * 0.5, by + h, bz + pz * w * 0.5)
    quad(part, mat, a, b, c, d, (0, 1, 0))
    a2 = (ax + px * w * 0.5, ay, az + pz * w * 0.5)
    b2 = (ax - px * w * 0.5, ay, az - pz * w * 0.5)
    c2 = (bx - px * w * 0.5, by, bz - pz * w * 0.5)
    d2 = (bx + px * w * 0.5, by, bz + pz * w * 0.5)
    quad(part, mat, a2, b2, c2, d2, (0, -1, 0))


# ---------------------------------------------------------------------------
# Landing gear (open): nose + two main, struts, wheels, doors
# ---------------------------------------------------------------------------
def build_landing_gear():
    # nose gear
    part = "gear_nose"
    sx, sy, sz = 0.0, -0.95, 6.6
    # strut
    prof = [(sz, 0.06), (sz, 0.06)]
    # vertical cylinder from belly to wheel
    for i in range(12):
        t0 = 2 * math.pi * i / 12
        t1 = 2 * math.pi * (i + 1) / 12
        x0, z0 = 0.06 * math.cos(t0), 0.06 * math.sin(t0)
        x1, z1 = 0.06 * math.cos(t1), 0.06 * math.sin(t1)
        a = (x0, -0.30, sz + z0)
        b = (x1, -0.30, sz + z1)
        c = (x1, -0.95, sz + z1)
        d = (x0, -0.95, sz + z0)
        quad(part, "metal", a, b, c, d, (x0, 0, z0))
    # wheel (torus approximated as lathe)
    lathe_z(part, 0.0, -1.0, [(sz - 0.12, 0.16), (sz, 0.20), (sz + 0.12, 0.16)],
            lambda c, w: "black", seg=12, cap_front="black", cap_back="black")
    # door panels
    for s in (-1, 1):
        quad(part, "belly",
             (s * 0.05, -0.30, sz + 0.40), (s * 0.05, -0.30, sz - 0.40),
             (s * 0.05, -0.85, sz - 0.40), (s * 0.05, -0.85, sz + 0.40), (s, 0, 0))

    # main gears
    for side in (-1, 1):
        part = "gear_main_r" if side > 0 else "gear_main_l"
        gx = side * 1.35
        gz = -1.6
        # strut
        for i in range(12):
            t0 = 2 * math.pi * i / 12
            t1 = 2 * math.pi * (i + 1) / 12
            r = 0.07
            x0, z0 = r * math.cos(t0), r * math.sin(t0)
            x1, z1 = r * math.cos(t1), r * math.sin(t1)
            a = (gx + x0, -0.35, gz + z0)
            b = (gx + x1, -0.35, gz + z1)
            c = (gx + x1, -1.10, gz + z1)
            d = (gx + x0, -1.10, gz + z0)
            quad(part, "metal", a, b, c, d, (x0, 0, z0))
        # wheel
        lathe_z(part, gx, -1.18, [(gz - 0.14, 0.22), (gz, 0.26), (gz + 0.14, 0.22)],
                lambda c, w: "black", seg=14, cap_front="black", cap_back="black")
        # door
        quad(part, "belly",
             (gx - side * 0.05, -0.30, gz + 0.55), (gx - side * 0.05, -0.30, gz - 0.55),
             (gx - side * 0.05, -1.05, gz - 0.55), (gx - side * 0.05, -1.05, gz + 0.55), (-side, 0, 0))


# ---------------------------------------------------------------------------
# Canopy frame rails (side rails + center hoop)
# ---------------------------------------------------------------------------
def build_canopy_rails():
    # Sill rails: a dark strip along both bottom edges of the bubble where it meets the fuselage.
    zs = (7.2, 6.75, 6.35, 5.9, 5.4, 4.9, 4.5, 4.2)
    for k in range(len(zs) - 1):
        z1, z0 = zs[k], zs[k + 1]
        w0, _, yb0 = canopy_sec(z0)
        w1, _, yb1 = canopy_sec(z1)
        for s in (-1, 1):
            quad("canopy_rails", "metal_dark",
                 (s * (w1 + 0.016), yb1 - 0.02, z1), (s * (w1 + 0.016), yb1 + 0.045, z1),
                 (s * (w0 + 0.016), yb0 + 0.045, z0), (s * (w0 + 0.016), yb0 - 0.02, z0),
                 (s, 0, 0))


# ---------------------------------------------------------------------------
# Intake duct interior (dark box behind opening)
# ---------------------------------------------------------------------------
def build_intake_duct():
    part = "duct_r"
    # inner duct as dark volume
    it = (0.55, -0.30, 1.6)
    ot = (1.35, -0.40, 1.6)
    ib = (0.55, -1.00, 1.6)
    ob = (1.35, -1.00, 1.6)
    itb = (0.70, -0.25, -3.0)
    otb = (1.45, -0.35, -3.0)
    ibb = (0.72, -0.95, -3.0)
    obb = (1.45, -0.95, -3.0)
    quad(part, "black", it, ot, otb, itb, (0, 1, 0))
    quad(part, "black", ib, ob, obb, ibb, (0, -1, 0))
    quad(part, "black", it, ib, ibb, itb, (-1, 0, 0))
    quad(part, "black", ot, ob, obb, otb, (1, 0, 0))


# ---------------------------------------------------------------------------
# Panel lines on fuselage and wings
# ---------------------------------------------------------------------------
def build_panel_lines():
    # fuselage circumferential rings (denser)
    for zi in range(-8, 8):
        z = zi * 1.0
        if z > 7.5:
            continue
        w, yt, yb = fus_section(z) if z < 8.45 else (0.64, 0.62, -0.66)
        yc = 0.5 * (yt + yb)
        for s in (-1, 1):
            panel_strip("panel_fus", (s * (w * 0.95), yc, z), (s * (w * 0.95), yc, z + 0.01), 0.015, 0.003)
            panel_strip("panel_fus", (s * 0.05, yt + 0.005, z), (s * 0.05, yt + 0.005, z + 0.01), 0.02, 0.004)
            panel_strip("panel_fus", (s * (w * 0.5), yb + 0.02, z), (s * (w * 0.5), yb + 0.02, z + 0.01), 0.012, 0.003)
    # fuselage longitudinal strips (more)
    for xo in (-0.9, -0.6, -0.3, 0.0, 0.3, 0.6, 0.9):
        panel_strip("panel_fus", (xo, 0.4, 7.0), (xo, 0.4, -7.0), 0.012, 0.003)
        panel_strip("panel_fus", (xo, -0.4, 7.0), (xo, -0.4, -7.0), 0.012, 0.003)
    for xo in (-1.2, -0.9, -0.6, -0.3, 0.0, 0.3, 0.6, 0.9, 1.2):
        panel_strip("panel_fus", (xo, 0.0, 7.0), (xo, 0.0, -7.0), 0.012, 0.003)
    # extra circumferential rings
    for zi in range(-10, 9):
        z = zi * 0.8
        if z > 7.5:
            continue
        w, yt, yb = fus_section(z) if z < 8.45 else (0.64, 0.62, -0.66)
        yc = 0.5 * (yt + yb)
        for s in (-1, 1):
            panel_strip("panel_fus", (s * (w * 0.92), yc + 0.15, z), (s * (w * 0.92), yc + 0.15, z + 0.01), 0.012, 0.003)
            panel_strip("panel_fus", (s * (w * 0.92), yc - 0.15, z), (s * (w * 0.92), yc - 0.15, z + 0.01), 0.012, 0.003)
    # wing panel lines (denser chordwise + spanwise)
    for i in range(14):
        xc = 2.0 + i * 0.40
        if xc > 7.2:
            break
        zte = -4.98 - (xc - 2.33) * (1.22 / (7.30 - 2.33))
        panel_strip("panel_wing_r", (xc, 0.0, 0.0), (xc, 0.0, zte), 0.015, 0.003)
        panel_strip("panel_wing_r", (xc, 0.05, 0.0), (xc, 0.05, zte), 0.012, 0.003)
    for j in range(10):
        zc = -0.5 - j * 0.55
        panel_strip("panel_wing_r", (2.4, 0.0, zc), (6.8, 0.0, zc), 0.012, 0.003)
        panel_strip("panel_wing_r", (2.4, 0.06, zc), (6.8, 0.06, zc), 0.010, 0.003)
    # vertical tail denser grid
    for zc in (-4.2, -4.6, -5.0, -5.4, -5.8, -6.2, -6.6, -7.0):
        panel_strip("panel_vt_r", (1.25, 0.8, zc), (1.25, 3.3, zc), 0.012, 0.003)
        panel_strip("panel_vt_r", (1.32, 0.9, zc), (1.32, 3.2, zc), 0.010, 0.003)
    for yc in (1.2, 1.6, 2.0, 2.4, 2.8, 3.2):
        panel_strip("panel_vt_r", (1.28, yc, -4.2), (1.28, yc, -7.0), 0.012, 0.003)
        panel_strip("panel_vt_r", (1.20, yc, -4.2), (1.20, yc, -7.0), 0.010, 0.003)
    # vertical tail rudder + rib lines
    for zc in (-4.5, -5.0, -5.5, -6.0, -6.5, -7.0):
        panel_strip("panel_vt_r", (1.30, 1.0, zc), (1.30, 3.2, zc), 0.012, 0.003)
    panel_strip("panel_vt_r", (1.35, 1.8, -5.5), (1.35, 1.8, -6.8), 0.015, 0.003)


# ---------------------------------------------------------------------------
# Cockpit interior (seat, headrest, panel, stick)
# ---------------------------------------------------------------------------
def build_cockpit_interior():
    part = "cockpit"
    # seat pan
    secs = [
        (6.6, -0.25, 0.25, 0.62, 0.78),
        (6.0, -0.28, 0.28, 0.60, 0.80),
        (5.4, -0.26, 0.26, 0.62, 0.78),
    ]
    for (z, x0, x1, y0, y1) in secs:
        pass
    # seat as box
    for z in (5.5, 6.0, 6.5):
        for x in (-0.20, 0.0, 0.20):
            pass
    # simple seat: top and back panels
    # seat pan
    quad(part, "black", (-0.22, 0.62, 6.6), (0.22, 0.62, 6.6),
         (0.26, 0.62, 5.6), (-0.26, 0.62, 5.6), (0, 1, 0))
    quad(part, "black", (-0.22, 0.62, 6.6), (-0.22, 0.85, 6.0),
         (0.22, 0.85, 6.0), (0.22, 0.62, 6.6), (0, 0, 1))
    # headrest
    for i in range(6):
        t = 2 * math.pi * i / 6
        x = 0.12 * math.cos(t)
        y = 0.95 + 0.12 * math.sin(t)
    # headrest as small box
    quad(part, "black", (-0.10, 0.88, 5.95), (0.10, 0.88, 5.95),
         (0.10, 1.05, 5.95), (-0.10, 1.05, 5.95), (0, 0, 1))
    quad(part, "black", (-0.10, 0.88, 5.95), (-0.10, 0.88, 6.05),
         (-0.10, 1.05, 6.05), (-0.10, 1.05, 5.95), (-1, 0, 0))
    quad(part, "black", (0.10, 0.88, 5.95), (0.10, 0.88, 6.05),
         (0.10, 1.05, 6.05), (0.10, 1.05, 5.95), (1, 0, 0))
    # instrument panel
    quad(part, "black", (-0.30, 0.66, 7.0), (0.30, 0.66, 7.0),
         (0.32, 0.80, 7.35), (-0.32, 0.80, 7.35), (0, 0.6, 0.8))
    # control stick
    for i in range(8):
        t = 2 * math.pi * i / 8
        x = 0.025 * math.cos(t)
        z = 0.025 * math.sin(t)
    lathe_z(part, 0.0, 0.72, [(6.3, 0.025), (6.45, 0.018)],
            lambda c, w: "metal_dark", seg=8, cap_back="metal_dark")


# ---------------------------------------------------------------------------
# Intake detail: splitter plate, boundary layer diverter, curved duct
# ---------------------------------------------------------------------------
def build_intake_detail():
    part = "intake_detail_r"
    # splitter plate (vertical plate between inner/outer flow)
    for xc in (0.95,):
        quad(part, "metal_dark",
             (xc, -0.30, 1.85), (xc, -1.05, 1.00),
             (xc, -1.05, -1.50), (xc, -0.30, -1.50), (1, 0, 0))
        quad(part, "metal_dark",
             (xc, -0.30, 1.85), (xc, -0.30, -1.50),
             (xc, -1.05, -1.50), (xc, -1.05, 1.00), (-1, 0, 0))
    # boundary layer diverter (small plate under intake)
    quad(part, "camo",
         (0.50, -1.08, 1.85), (1.40, -1.08, 1.85),
         (1.45, -1.15, 1.20), (0.45, -1.15, 1.20), (0, -1, 0.3))
    # curved duct (dark, deeper)
    it = (0.55, -0.30, 1.0)
    ot = (1.35, -0.40, 1.0)
    ib = (0.55, -1.00, 1.0)
    ob = (1.35, -1.00, 1.0)
    itb = (0.75, -0.25, -2.5)
    otb = (1.50, -0.35, -2.5)
    ibb = (0.78, -0.95, -2.5)
    obb = (1.50, -0.95, -2.5)
    quad(part, "black", it, ot, otb, itb, (0, 1, 0))
    quad(part, "black", ib, ob, obb, ibb, (0, -1, 0))
    quad(part, "black", it, ib, ibb, itb, (-1, 0, 0))
    quad(part, "black", ot, ob, obb, otb, (1, 0, 0))
    mirror_x("intake_detail_r")


# ---------------------------------------------------------------------------
# Nozzle exterior detail: actuator fairings, ring bands
# ---------------------------------------------------------------------------
def build_nozzle_detail():
    part = "nozzle_detail_r"
    cx = 1.27
    cy = -0.50
    # ring bands around nozzle
    for z in (-7.6, -7.85, -8.1, -8.4, -8.7):
        r = 0.60
        for i in range(64):
            t0 = 2 * math.pi * i / 64
            t1 = 2 * math.pi * (i + 1) / 64
            a = (cx + r * math.cos(t0), cy + r * math.sin(t0), z)
            b = (cx + r * math.cos(t1), cy + r * math.sin(t1), z)
            c = (cx + (r + 0.025) * math.cos(t1), cy + (r + 0.025) * math.sin(t1), z + 0.06)
            d = (cx + (r + 0.025) * math.cos(t0), cy + (r + 0.025) * math.sin(t0), z + 0.06)
            quad(part, "metal", a, b, c, d, (math.cos(t0), math.sin(t0), 0))
    # actuator fairings (4 bumps)
    for k in range(4):
        t = 2 * math.pi * k / 4 + math.pi / 4
        x0 = cx + 0.62 * math.cos(t)
        y0 = cy + 0.62 * math.sin(t)
        for i in range(4):
            dz = -7.7 + i * 0.15
            quad(part, "metal_dark",
                 (x0 - 0.04, y0 - 0.04, dz), (x0 + 0.04, y0 - 0.04, dz),
                 (x0 + 0.04, y0 + 0.04, dz + 0.08), (x0 - 0.04, y0 + 0.04, dz + 0.08),
                 (math.cos(t), math.sin(t), 0))
    mirror_x(part)


# ---------------------------------------------------------------------------
# Nozzle interior blades (thrust-vectoring petals)
# ---------------------------------------------------------------------------
def build_nozzle_blades():
    part = "nozzle_blades_r"
    cx = 1.27
    cy = -0.50
    for k in range(24):
        t = 2 * math.pi * k / 24
        x1 = cx + 0.55 * math.cos(t)
        y1 = cy + 0.55 * math.sin(t)
        x2 = cx + 0.30 * math.cos(t)
        y2 = cy + 0.30 * math.sin(t)
        quad(part, "metal_dark",
             (x1, y1, -8.0), (x2, y2, -8.0),
             (x2, y2, -8.6), (x1, y1, -8.6), (math.cos(t), math.sin(t), 0))
    mirror_x(part)


# ---------------------------------------------------------------------------
# Engine nacelle panel lines
# ---------------------------------------------------------------------------
def build_nacelle_panels():
    part = "nacelle_panel_r"
    cx = 1.27
    for z in (-1.6, -2.2, -2.8, -3.4, -4.0, -4.6, -5.2, -5.8, -6.4, -7.0):
        for ang in (0, 90, 180, 270):
            t = math.radians(ang)
            r = 0.55
            x = cx + r * math.cos(t)
            y = -0.45 + r * math.sin(t)
            panel_strip(part, (x, y, z), (x, y, z + 0.01), 0.012, 0.003)
    for ang in (0, 90, 180, 270):
        t = math.radians(ang)
        r = 0.55
        x = cx + r * math.cos(t)
        y = -0.45 + r * math.sin(t)
        panel_strip(part, (x, y, -1.6), (x, y, -7.0), 0.012, 0.003)
    mirror_x(part)


# ---------------------------------------------------------------------------
# Landing gear bay panel detail
# ---------------------------------------------------------------------------
def build_gear_bays():
    part = "gear_bay_r"
    # nose bay
    for z in (6.2, 6.4, 6.6, 6.8):
        panel_strip(part, (-0.35, -0.32, z), (0.35, -0.32, z), 0.012, 0.003)
    # main bays
    for side in (-1, 1):
        gx = side * 1.35
        for z in (-1.2, -1.4, -1.6, -1.8, -2.0):
            panel_strip("gear_bay_r" if side > 0 else "gear_bay_l",
                        (gx - 0.4, -0.32, z), (gx + 0.4, -0.32, z), 0.012, 0.003)


# ---------------------------------------------------------------------------
# Horizontal stabilizer panel lines
# ---------------------------------------------------------------------------
def build_stab_panels():
    part = "stab_panel_r"
    for xc in (2.0, 2.5, 3.0, 3.5, 4.0, 4.5):
        panel_strip(part, (xc, -0.3, -5.0), (xc, -0.3, -9.0), 0.012, 0.003)
    for zc in (-5.5, -6.5, -7.5, -8.5):
        panel_strip(part, (2.0, -0.3, zc), (4.5, -0.3, zc), 0.012, 0.003)
    mirror_x(part)


# ---------------------------------------------------------------------------
# Build everything
# ---------------------------------------------------------------------------
build_fuselage()
build_canopy()
build_canopy_rails()
build_cockpit_interior()
build_wing()
build_vtail()
build_stab()
build_stab_panels()
build_engines()
build_nozzle_detail()
build_nozzle_blades()
build_nacelle_panels()
build_intakes()
build_intake_duct()
mirror_x("duct_r")
build_intake_detail()
build_tip_missiles()
build_antennas()
build_underwing()
build_under_antennas()
build_tail_boxes()
build_landing_gear()
build_gear_bays()
# Washed-out panel_strip lattice removed: panel seams come from the normal map now.


def build_nav_lights():
    """Wingtip navigation lights, tail light and dorsal beacon (emissive)."""
    for side, mat in ((-1, "nav_red"), (1, "nav_green")):
        sphere("nav_lights", mat, (side * 7.37, -0.17, -5.20), 0.055, 6, 3)
    sphere("nav_lights", "nav_white", (0.0, -0.42, -10.60), 0.065, 6, 3)
    ytop = fus_section(2.35)[1]
    sphere("nav_lights", "nav_red", (0.0, ytop + 0.06, 2.35), 0.05, 6, 3)


build_nav_lights()

# ---------------------------------------------------------------------------
# Stats
# ---------------------------------------------------------------------------
tris_total = len(TRIS)
verts_total = tris_total * 3
per_mat = {}
per_part = {}
for (part, mat, a, b, c) in TRIS:
    per_mat[mat] = per_mat.get(mat, 0) + 1
    per_part[part] = per_part.get(part, 0) + 1
print("triangles:", tris_total, " flat verts:", verts_total)
print("per material:", dict(sorted(per_mat.items())))
print("per part:", dict(sorted(per_part.items())))

# ---------------------------------------------------------------------------
# GLB export
# ---------------------------------------------------------------------------
def write_glb(path):
    bin_chunks = []
    buffer_views = []
    accessors = []
    primitives = []
    offset = 0

    def add_view(data, target=None):
        nonlocal offset
        pad = (4 - len(data) % 4) % 4
        data = data + b"\x00" * pad
        view = {"buffer": 0, "byteOffset": offset, "byteLength": len(data)}
        if target is not None:
            view["target"] = target
        buffer_views.append(view)
        bin_chunks.append(data)
        offset += len(data)
        return len(buffer_views) - 1

    for mat in sorted(per_mat.keys()):
        pos = []
        nrm = []
        uvs = []
        for (part, m, a, b, c) in TRIS:
            if m != mat:
                continue
            n = norm(cross(sub(b, a), sub(c, a)))
            for p in (a, b, c):
                pos.extend(p)
                nrm.extend(n)
                if mat in TEX_MATS:
                    uvs.extend(face_uv(p, n))
        if not pos:
            continue
        pview = add_view(struct.pack("<%df" % len(pos), *pos), 34962)
        nview = add_view(struct.pack("<%df" % len(nrm), *nrm), 34962)
        xs = pos[0::3]
        ys = pos[1::3]
        zs = pos[2::3]
        accessors.append({
            "bufferView": pview, "componentType": 5126, "count": len(pos) // 3, "type": "VEC3",
            "min": [min(xs), min(ys), min(zs)], "max": [max(xs), max(ys), max(zs)],
        })
        pa = len(accessors) - 1
        accessors.append({"bufferView": nview, "componentType": 5126, "count": len(nrm) // 3, "type": "VEC3"})
        na = len(accessors) - 1
        attrs = {"POSITION": pa, "NORMAL": na}
        if uvs:
            uview = add_view(struct.pack("<%df" % len(uvs), *uvs), 34962)
            accessors.append({"bufferView": uview, "componentType": 5126,
                              "count": len(uvs) // 2, "type": "VEC2"})
            attrs["TEXCOORD_0"] = len(accessors) - 1
        primitives.append({"attributes": attrs, "material": len(primitives), "mode": 4})

    img_views = [add_view(CAMO_PNG, None), add_view(NORMAL_PNG, None), add_view(DETAIL_PNG, None)]

    materials = []
    for mat in sorted(per_mat.keys()):
        rgb, metal, rough = MATS[mat]
        lin = [srgb_to_linear(c) for c in rgb] + [1.0]
        pbr = {
            "baseColorFactor": lin,
            "metallicFactor": metal,
            "roughnessFactor": rough,
        }
        m_out = {"name": mat, "pbrMetallicRoughness": pbr, "doubleSided": mat == "canopy"}
        if mat == "camo":
            pbr["baseColorFactor"] = [1.0, 1.0, 1.0, 1.0]
            pbr["baseColorTexture"] = {"index": 0}
        if mat in DETAIL_MATS:
            pbr["roughnessFactor"] = 1.0
            pbr["metallicRoughnessTexture"] = {"index": 2}
            m_out["normalTexture"] = {"index": 1, "scale": 0.65}
            m_out["occlusionTexture"] = {"index": 2, "strength": 0.7}
        elif mat == "metal_dark":
            pbr["metallicRoughnessTexture"] = {"index": 2}
        if mat == "canopy":
            # Real glass: tinted, almost clear, low roughness -> env reflections
            pbr["baseColorFactor"] = [srgb_to_linear(c) for c in rgb] + [0.48]
            pbr["metallicFactor"] = 0.0
            pbr["roughnessFactor"] = 0.06
            m_out["alphaMode"] = "BLEND"
        if mat in EMISSIVE:
            m_out["emissiveFactor"] = EMISSIVE[mat]
            pbr["roughnessFactor"] = 0.25
        materials.append(m_out)

    gltf = {
        "asset": {"version": "2.0", "generator": "freebuff-su35-builder"},
        "scene": 0,
        "scenes": [{"nodes": [0], "name": "Scene"}],
        "nodes": [{"mesh": 0, "name": "Su35_IRIAF"}],
        "meshes": [{"name": "Su35_IRIAF", "primitives": primitives}],
        "materials": materials,
        "textures": [{"source": 0, "sampler": 0}, {"source": 1, "sampler": 0}, {"source": 2, "sampler": 0}],
        "samplers": [{"magFilter": 9729, "minFilter": 9987, "wrapS": 10497, "wrapT": 10497}],
        "images": [{"bufferView": img_views[0], "mimeType": "image/png", "name": "su35_camo"},
                   {"bufferView": img_views[1], "mimeType": "image/png", "name": "su35_normal"},
                   {"bufferView": img_views[2], "mimeType": "image/png", "name": "su35_detail"}],
        "accessors": accessors,
        "bufferViews": buffer_views,
        "buffers": [{"byteLength": offset}],
    }
    json_bytes = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
    json_bytes += b" " * ((4 - len(json_bytes) % 4) % 4)
    bin_data = b"".join(bin_chunks)
    total = 12 + 8 + len(json_bytes) + 8 + len(bin_data)
    with open(path, "wb") as f:
        f.write(struct.pack("<4sII", b"glTF", 2, total))
        f.write(struct.pack("<I4s", len(json_bytes), b"JSON"))
        f.write(json_bytes)
        f.write(struct.pack("<I4s", len(bin_data), b"BIN\x00"))
        f.write(bin_data)
    print("wrote", path, len(json_bytes) + len(bin_data), "bytes")


write_glb(os.path.join(OUT, "su35_iriaf.glb"))


# ---------------------------------------------------------------------------
# OBJ + MTL export (Unity imports OBJ natively)
# ---------------------------------------------------------------------------
def write_obj(obj_path, mtl_path):
    with open(mtl_path, "w") as f:
        for mat in sorted(per_mat.keys()):
            rgb, metal, rough = MATS[mat]
            f.write("newmtl %s\n" % mat)
            if mat == "camo":
                # MTL multiplies map_Kd by Kd, so Kd must stay white here.
                f.write("Kd 1.0000 1.0000 1.0000\n")
            else:
                f.write("Kd %.4f %.4f %.4f\n" % rgb)
            spec = 1.0 - rough
            f.write("Ks %.4f %.4f %.4f\n" % (spec, spec, spec))
            f.write("Ns %.1f\n" % max(1.0, (1.0 - rough) * 200.0))
            if mat == "camo":
                f.write("map_Kd su35_camo.png\n")
            f.write("d %.2f\nillum 2\n\n" % (0.35 if mat == "canopy" else 1.0))
    with open(obj_path, "w") as f:
        f.write("# Su-35S IRIAF low-poly model\nmtllib %s\no Su35_IRIAF\n" % os.path.basename(mtl_path))
        vi = 1
        vn = 1
        vt = 1
        cur = None
        for (part, mat, a, b, c) in sorted(TRIS, key=lambda t: t[1]):
            if mat != cur:
                f.write("usemtl %s\n" % mat)
                cur = mat
            for p in (a, b, c):
                f.write("v %.4f %.4f %.4f\n" % p)
            n = norm(cross(sub(b, a), sub(c, a)))
            f.write("vn %.4f %.4f %.4f\n" % n)
            if mat == "camo":
                for p in (a, b, c):
                    u, v = face_uv(p, n)
                    f.write("vt %.4f %.4f\n" % (u, v))
                f.write("f %d/%d/%d %d/%d/%d %d/%d/%d\n" %
                        (vi, vt, vn, vi + 1, vt + 1, vn, vi + 2, vt + 2, vn))
                vt += 3
            else:
                f.write("f %d//%d %d//%d %d//%d\n" % (vi, vn, vi + 1, vn, vi + 2, vn))
            vi += 3
            vn += 1
    print("wrote", obj_path)


write_obj(os.path.join(OUT, "su35_iriaf.obj"), os.path.join(OUT, "su35_iriaf.mtl"))

with open(os.path.join(OUT, "stats.json"), "w") as f:
    json.dump({"triangles": tris_total, "vertices_flat": verts_total,
               "per_material": per_mat, "per_part": per_part}, f, indent=2)
