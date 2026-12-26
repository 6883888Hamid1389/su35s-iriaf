#!/usr/bin/env python3
"""Sanity checks for the Unity (OBJ + MTL + PNG) import set of the Su-35 model.

Run from the project root:  python3 tools/check_unity_import.py
Exits with code 1 if any check fails.
"""
import math
import os
import struct
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODEL = os.path.join(ROOT, "model")
OBJ = os.path.join(MODEL, "su35_iriaf.obj")
MTL = os.path.join(MODEL, "su35_iriaf.mtl")

fails = []
notes = []


def check(ok, msg):
    if not ok:
        fails.append(msg)
    return ok


# ---------------------------------------------------------------------------
# MTL
# ---------------------------------------------------------------------------
mats = {}
cur = None
with open(MTL) as f:
    for line in f:
        p = line.split()
        if not p:
            continue
        if p[0] == "newmtl":
            cur = p[1]
            mats[cur] = {"kd": None, "map_kd": None}
        elif cur and p[0] == "Kd":
            mats[cur]["kd"] = tuple(float(v) for v in p[1:4])
        elif cur and p[0] == "map_Kd":
            mats[cur]["map_kd"] = p[-1]

notes.append("MTL materials: %d -> %s" % (len(mats), ", ".join(sorted(mats))))
check(len(mats) >= 1, "MTL has no materials")
for name, m in sorted(mats.items()):
    check(m["kd"] is not None, "MTL %s: missing Kd" % name)
    if m["map_kd"]:
        tex = os.path.join(MODEL, m["map_kd"])
        check(os.path.isfile(tex), "MTL %s: texture file missing: %s" % (name, m["map_kd"]))
        check(not os.path.isabs(m["map_kd"]), "MTL %s: texture path must be relative" % name)
        if os.path.isfile(tex):
            with open(tex, "rb") as tf:
                head = tf.read(24)
            ok = head[:8] == b"\x89PNG\r\n\x1a\n" and head[12:16] == b"IHDR"
            if ok:
                w, h = struct.unpack(">II", head[16:24])
                notes.append("texture %s: PNG %dx%d%s" % (
                    m["map_kd"], w, h, " (power of two)" if (w & (w - 1)) == 0 and (h & (h - 1)) == 0 else " (NOT power of two)"))
                check((w & (w - 1)) == 0 and (h & (h - 1)) == 0, "texture must be power of two")
            else:
                check(False, "texture is not a valid PNG: %s" % m["map_kd"])
    for c in m["kd"]:
        check(0.0 <= c <= 1.0, "MTL %s: Kd out of range" % name)

# camo material: texture and white Kd (MTL multiplies map_Kd by Kd)
check("camo" in mats, "MTL has no 'camo' material")
if "camo" in mats:
    check(mats["camo"]["map_kd"] is not None, "camo material has no map_Kd")
    check(mats["camo"]["kd"] == (1.0, 1.0, 1.0),
          "camo Kd must be 1 1 1 (texture already holds the colours), got %s" % (mats["camo"]["kd"],))

# ---------------------------------------------------------------------------
# OBJ
# ---------------------------------------------------------------------------
verts, uvs, norms = [], [], []
faces = []          # (mtl, [ (vi, ti, ni) x3 ])
mtllib = None
unknown_mtl = set()
too_few_indices = 0
non_tri = 0
cur_mtl = None
with open(OBJ) as f:
    for line in f:
        p = line.split()
        if not p:
            continue
        tag = p[0]
        if tag == "mtllib":
            mtllib = p[1]
        elif tag == "v":
            verts.append(tuple(float(v) for v in p[1:4]))
        elif tag == "vt":
            uvs.append(tuple(float(v) for v in p[1:3]))
        elif tag == "vn":
            norms.append(tuple(float(v) for v in p[1:4]))
        elif tag == "usemtl":
            cur_mtl = p[1]
            if cur_mtl not in mats:
                unknown_mtl.add(cur_mtl)
        elif tag == "f":
            if len(p) - 1 != 3:
                non_tri += 1
                continue
            idx = []
            for tok in p[1:]:
                parts = tok.split("/")
                vi = int(parts[0])
                ti = int(parts[1]) if len(parts) > 1 and parts[1] else None
                ni = int(parts[2]) if len(parts) > 2 and parts[2] else None
                if ti is None and ni is None:
                    too_few_indices += 1
                idx.append((vi, ti, ni))
            faces.append((cur_mtl, idx, line.strip()))

check(mtllib == os.path.basename(MTL), "mtllib should be %s, got %r" % (os.path.basename(MTL), mtllib))
check(len(verts) > 0 and len(faces) > 0, "OBJ has no geometry")
nv, nt, nn = len(verts), len(uvs), len(norms)
bad_idx = 0
missing_n = 0
missing_t = 0
zero_area = 0
uv_camo = []
mat_tris = {}
for (m, idx, _) in faces:
    mat_tris[m] = mat_tris.get(m, 0) + 1
    check(m in mats, "OBJ uses material %r that is not in the MTL" % m) if m not in mats else None
    pts = []
    for (vi, ti, ni) in idx:
        if not (1 <= vi <= nv):
            bad_idx += 1
            pts.append((0.0, 0.0, 0.0))
        else:
            pts.append(verts[vi - 1])
        if ni is None or not (1 <= ni <= nn):
            missing_n += 1
        if ti is not None:
            if not (1 <= ti <= nt):
                bad_idx += 1
            elif m == "camo":
                uv_camo.append(uvs[ti - 1])
        else:
            missing_t += 1
    a, b, c = pts
    u = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    v = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
    cr = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
    if math.sqrt(sum(k * k for k in cr)) * 0.5 < 1e-9:
        zero_area += 1

check(bad_idx == 0, "OBJ has %d face indices out of range" % bad_idx)
check(non_tri == 0, "OBJ has %d non-triangle faces (Unity expects triangles)" % non_tri)
check(missing_n == 0, "OBJ has %d face corners without a normal" % missing_n)
check(len(unknown_mtl) == 0, "OBJ usemtl names missing from MTL: %s" % sorted(unknown_mtl))
check(zero_area == 0, "OBJ has %d zero-area triangles" % zero_area)

# camo faces must carry texture coordinates
camo_faces = sum(1 for (m, _, _) in faces if m == "camo")
check(len(uv_camo) == camo_faces * 3,
      "camo faces need vt on every corner (have %d of %d)" % (len(uv_camo), camo_faces * 3))
if uv_camo:
    us = [p[0] for p in uv_camo]
    vs = [p[1] for p in uv_camo]
    notes.append("camo UV range: u %.2f..%.2f, v %.2f..%.2f (needs Wrap = Repeat)" % (min(us), max(us), min(vs), max(vs)))
    check(max(us) - min(us) > 0.2 and max(vs) - min(vs) > 0.2, "camo UVs look degenerate")
    check(all(math.isfinite(x) for x in us + vs), "camo UVs contain NaN/Inf")
    # how much of the UV span repeats beyond 0..1 (Repeat wrap is needed)
    notes.append("camo UVs outside 0..1: %s" % ("yes" if (min(us) < 0 or min(vs) < 0 or max(us) > 1 or max(vs) > 1) else "no"))

# normals must be unit length
bad_norm = 0
for n in norms:
    l = math.sqrt(sum(k * k for k in n))
    if abs(l - 1.0) > 0.02:
        bad_norm += 1
check(bad_norm == 0, "OBJ has %d non-unit normals" % bad_norm)

# bounding box / scale
xs = [p[0] for p in verts]
ys = [p[1] for p in verts]
zs = [p[2] for p in verts]
bbox = (max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs))
notes.append("vertices %d, normals %d, uvs %d, triangles %d" % (nv, nn, nt, len(faces)))
notes.append("size: span %.2f m (with wingtip missiles), height %.2f m, length %.2f m" % (bbox[0], bbox[1], bbox[2]))
notes.append("per material (triangles): %s" % ", ".join("%s=%d" % (k, mat_tris[k]) for k in sorted(mat_tris)))
check(14.6 <= bbox[0] <= 15.4, "span should be ~14.7 m (wing) to 15.3 m (with wingtip missiles), got %.2f" % bbox[0])
check(21.5 <= bbox[2] <= 22.2, "length should be ~21.9 m, got %.2f" % bbox[2])
check(bbox[1] <= 5.3, "height should be below 5.3 m (with landing gear), got %.2f" % bbox[1])

# every material in the MTL should be used
unused = sorted(set(mats) - set(mat_tris))
check(not unused, "MTL materials not used by the OBJ: %s" % unused)

# ---------------------------------------------------------------------------
# Report
# ---------------------------------------------------------------------------
for n in notes:
    print("INFO ", n)
if fails:
    print("FAILED (%d):" % len(fails))
    for m in fails:
        print("  -", m)
    sys.exit(1)
print("PASS: OBJ/MTL/PNG import set is consistent.")
