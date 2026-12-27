#!/usr/bin/env python3
"""Build model/su35_iriaf.glb from the reference Su-35 GLB, changing only the camo colours.

Source geometry, UVs, normal map and roughness/metal map stay exactly as in the
reference file (Sukhoi Su-35 by bohmerang, Sketchfab, CC-BY-NC-SA-4.0).
Only the base colour atlas is repainted: its grey camouflage is re-mapped to the
IRIAF blue-grey two-tone camo. Markings, cockpit, stars and dark parts stay.

Usage: python3 tools/ref_to_iriaf.py [src.glb] [out.glb]
"""
import io, json, os, struct, sys
import numpy as np
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "_ref", "ref.glb")
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ROOT, "model", "su35_iriaf.glb")
ATLAS_OUT = os.path.join(ROOT, "model", "su35_camo.png")

# IRIAF camo (same colours as the old build_su35.py): light and dark blue-grey
CAMO_LIGHT = np.array([0.60, 0.71, 0.79]) * 255.0
CAMO_DARK = np.array([0.33, 0.47, 0.61]) * 255.0
REF_DARK_L = 80.0     # grey value of the reference dark camo
REF_LIGHT_L = 160.0   # grey value of the reference light camo


def recolor_atlas(rgb):
    """Map neutral grey pixels (the grey camo) onto the blue-grey camo ramp."""
    a = rgb.astype(np.float32) / 255.0
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    mx = a.max(-1); mn = a.min(-1)
    luma = 0.299 * r + 0.587 * g + 0.114 * b
    sat = (mx - mn) / np.maximum(mx, 1e-4)
    # weight: 1 = camo grey, 0 = coloured marking / very dark / very bright part
    w_sat = np.clip((0.14 - sat) / 0.07, 0.0, 1.0)
    w_lo = np.clip((luma * 255.0 - 38.0) / 18.0, 0.0, 1.0)
    w_hi = np.clip((222.0 - luma * 255.0) / 16.0, 0.0, 1.0)
    w = (w_sat * w_lo * w_hi)[..., None]
    # ramp: t=0 -> dark camo, t=1 -> light camo (keeps weathering/panel detail)
    t = (luma * 255.0 - REF_DARK_L) / (REF_LIGHT_L - REF_DARK_L)
    t = np.clip(t, -0.30, 1.50)[..., None]
    blue = CAMO_DARK + t * (CAMO_LIGHT - CAMO_DARK)
    # slight saturation boost for the blue tones, matching the old camo texture
    out = a * 255.0 * (1.0 - w) + blue * w
    return np.clip(out, 0, 255).astype(np.uint8)


def main():
    d = open(SRC, "rb").read()
    jl = struct.unpack("<I", d[12:16])[0]
    j = json.loads(d[20:20 + jl])
    bin0 = 20 + jl + 8
    bin_len = struct.unpack("<I", d[20 + jl:24 + jl])[0]
    bin_data = bytearray(d[bin0:bin0 + bin_len])

    # --- base colour atlas -> IRIAF camo ---
    img0 = j["images"][0]
    bv = j["bufferViews"][img0["bufferView"]]
    raw = bytes(bin_data[bv.get("byteOffset", 0):bv.get("byteOffset", 0) + bv["byteLength"]])
    atlas = np.asarray(Image.open(io.BytesIO(raw)).convert("RGB"))
    camo = recolor_atlas(atlas)
    buf = io.BytesIO()
    Image.fromarray(camo).save(buf, format="PNG", optimize=True)
    camo_png = buf.getvalue()
    with open(ATLAS_OUT, "wb") as f:
        f.write(camo_png)

    # --- keep needed meshes, drop gear-down + its lights ---
    keep_nodes = ["Object_4", "Object_6", "Object_8", "Object_10", "Object_12", "Object_14"]
    # world matrices of the reference
    def node_mat(n):
        if "matrix" in n:
            return np.array(n["matrix"], dtype=np.float64).reshape(4, 4).T
        return np.eye(4)
    world = {}
    def walk(i, p):
        m = p @ node_mat(j["nodes"][i])
        world[i] = m
        for c in j["nodes"][i].get("children", []):
            walk(c, m)
    walk(0, np.eye(4))
    node_by_mesh_obj = {}
    for i, n in enumerate(j["nodes"]):
        if "mesh" in n:
            node_by_mesh_obj[n["name"]] = (i, n["mesh"])

    # --- target frame: +Z forward (nose), +Y up, metres, centred on airframe ---
    # ref world: forward +X, up +Y, span Z, units 0.1 m
    S = 0.1
    A = np.array([[0, 0, -S, 0],
                  [0, S, 0, 0],
                  [S, 0, 0, 0],
                  [0, 0, 0, 1]], dtype=np.float64)
    # airframe bbox in ref world (from accessor limits, ref axes: X fwd, Y up, Z span)
    cx, cy, cz = (138.11377 - 80.649658) / 2, (37.10794 - (-11.51488)) / 2, 0.0
    # note: ref accessor limits are in local axes; world limits measured from the mesh
    # (X -80.65..138.11, Y -11.51..37.11, Z -73.92..73.92)
    C = np.array([cx, cy, cz])
    # world origin in ref world: T = -A*C
    T = np.eye(4)
    T[:3, 3] = -(A[:3, :3] @ C)

    new_nodes = [{"name": "Su35", "children": []}]
    new_meshes = []
    mesh_names = {"Object_4": "Airframe", "Object_6": "Canopy", "Object_8": "Cockpit",
                  "Object_10": "HUD", "Object_12": "InstrGlass", "Object_14": "GearDoors"}
    used_mats = {}
    for nm in keep_nodes:
        ni, mi = node_by_mesh_obj[nm]
        wnode = A @ world[ni]
        m = j["meshes"][mi]
        for p in m["primitives"]:
            attrs = p["attributes"]
            attrs.pop("TEXCOORD_1", None)
            attrs.pop("TEXCOORD_2", None)
            attrs.pop("TEXCOORD_3", None)
            used_mats[p["material"]] = True
        new_meshes.append({"name": mesh_names[nm], "primitives": m["primitives"]})
        new_nodes.append({"name": mesh_names[nm], "mesh": len(new_meshes) - 1,
                          "matrix": [float(x) for x in wnode.T.reshape(-1)]})
        new_nodes[0]["children"].append(len(new_nodes) - 1)

    # materials: rename and keep only used ones
    mat_map = {}
    old_mats = j["materials"]
    new_mats = []
    for old_i in sorted(used_mats):
        mat_map[old_i] = len(new_mats)
        new_mats.append(old_mats[old_i])
    names = {0: "su35_airframe", 1: "glass", 2: "hud_glass", 3: "landing_lights"}
    for new_i, old_i in enumerate(sorted(used_mats)):
        new_mats[new_i]["name"] = names.get(old_i, old_mats[old_i].get("name", "mat"))
    for m in new_meshes:
        for p in m["primitives"]:
            p["material"] = mat_map[p["material"]]

    # buffers: rebuild binary with 4-byte alignment, new atlas image
    new_bin = bytearray()
    def add_view(data, target=None):
        while len(new_bin) % 4:
            new_bin.append(0)
        off = len(new_bin)
        new_bin.extend(data)
        v = {"buffer": 0, "byteOffset": off, "byteLength": len(data)}
        if target:
            v["target"] = target
        j["bufferViews"].append(v)
        return len(j["bufferViews"]) - 1
    # old accessor -> new accessor (reordered by first use)
    acc_map = {}
    new_accs = []
    def port_acc(i):
        if i in acc_map:
            return acc_map[i]
        a = dict(j["accessors"][i])
        bv = j["bufferViews"][a["bufferView"]]
        comps = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}[a["type"]]
        csize = {5120: 1, 5121: 1, 5122: 2, 5123: 2, 5125: 4, 5126: 4}[a["componentType"]]
        o = bv.get("byteOffset", 0) + a.get("byteOffset", 0)
        stride = bv.get("byteStride", comps * csize)
        if stride == comps * csize:
            data = bytes(bin_data[o:o + a["count"] * stride])
        else:
            data = b"".join(bytes(bin_data[o + k * stride:o + k * stride + comps * csize]) for k in range(a["count"]))
        a["byteOffset"] = 0
        a["bufferView"] = add_view(data, 34963 if a["type"] == "SCALAR" else 34962)
        acc_map[i] = len(new_accs)
        new_accs.append(a)
        return acc_map[i]
    for m in new_meshes:
        for p in m["primitives"]:
            p["attributes"] = {k: port_acc(v) for k, v in p["attributes"].items()}
            p["indices"] = port_acc(p["indices"])
    # images: atlas (new), metallic-roughness, normal
    new_images = []
    atlas_view = add_view(camo_png)
    new_images.append({"bufferView": atlas_view, "mimeType": "image/png", "name": "su35_camo"})
    for i in (1, 2):
        im = dict(j["images"][i])
        bview = j["bufferViews"][im["bufferView"]]
        o = bview.get("byteOffset", 0)
        im["bufferView"] = add_view(bytes(bin_data[o:o + bview["byteLength"]]))
        im["name"] = "su35_detail" if i == 1 else "su35_normal"
        new_images.append(im)

    out_json = {
        "asset": {"version": "2.0", "generator": "ref_to_iriaf.py",
                  "extras": {"source": j["asset"].get("extras", {}),
                             "note": "Geometry/textures from the reference Su-35; camo atlas repainted to IRIAF blue-grey."}},
        "scene": 0,
        "scenes": [{"name": "Su35_IRIAF", "nodes": [0]}],
        "nodes": new_nodes,
        "meshes": new_meshes,
        "materials": new_mats,
        "textures": j["textures"],
        "samplers": j.get("samplers", []),
        "images": new_images,
        "accessors": new_accs,
        "bufferViews": j["bufferViews"],
        "buffers": [{"byteLength": 0}],
    }
    while len(new_bin) % 4:
        new_bin.append(0)
    out_json["buffers"][0]["byteLength"] = len(new_bin)
    js = json.dumps(out_json, separators=(",", ":")).encode("utf-8")
    while len(js) % 4:
        js += b" "
    total = 12 + 8 + len(js) + 8 + len(new_bin)
    with open(OUT, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, total))
        f.write(struct.pack("<II", len(js), 0x4E4F534A)); f.write(js)
        f.write(struct.pack("<II", len(new_bin), 0x004E4942)); f.write(new_bin)
    tris = sum(new_accs[p["indices"]]["count"] // 3 for m in new_meshes for p in m["primitives"])
    print(f"wrote {OUT}: {os.path.getsize(OUT)} bytes, {tris} triangles, {len(new_mats)} materials, {len(new_images)} images")
    for m in new_meshes:
        print(" ", m["name"], [new_accs[p["indices"]]["count"] // 3 for p in m["primitives"]])


if __name__ == "__main__":
    main()
