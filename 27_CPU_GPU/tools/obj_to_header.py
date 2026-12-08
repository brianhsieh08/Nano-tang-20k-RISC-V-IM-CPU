#!/usr/bin/env python3
"""Turn the .obj models into mesh_data.h for the FPGA renderer.

    python3 obj_to_header.py MODELS_DIR PROTOCOL_H OUT_H

The FPGA has no files, so the models are compiled into the program as const
arrays. Which file is which mesh id comes from the MeshId enum in protocol.h:

    MESH_PLAYER  = 0   ->  MODELS_DIR/player.obj
    MESH_ENEMY   = 1   ->  MODELS_DIR/enemy.obj
    ...                    (MESH_CAMERA, MESH_CAMERA_UP and MESH_END_FRAME are not models)

So adding a model is: add an enum line in protocol.h, drop name.obj in models/.

What it writes, per mesh:
  * vertices as int16 in 1/256 units (0.5 in the .obj becomes 128)
  * triangles as 3 vertex indices + the face normal (int16, 16384 = 1.0),
    normal = (v1 - v0) x (v2 - v0), same as Triangle::getSurfaceNormal()
  * a colour per triangle (RGB565). A line "# color R G B" (0-255) in the .obj
    sets the colour of the whole model. A model with several colours uses
    materials, the way Blender exports them: "mtllib name.mtl" names a file
    next to the .obj, each "newmtl NAME" / "Kd r g b" (0 to 1) in it is one
    colour, and "usemtl NAME" in the .obj paints the faces that follow it
  * glows: a line "# glow" in the .obj makes the model always full brightness
    (stars, the sun, laser bolts, the crosshair), instead of lit by the sun
  * background: a line "# background" in the .obj (the stars) makes the model
    always drawn behind everything else
  * a bounding radius, so whole objects behind the camera are skipped early

Faces with more than 3 corners are split into a fan of triangles. Texture and
normal indices in faces (f 1/2/3 ...) are ignored. Run by build.sh.
"""
import math
import re
import sys
from pathlib import Path

VERT_SCALE = 256          # .obj units -> int16 (must match MESH_VERT_SHIFT = 8)
NORMAL_ONE = 16384

DEFAULT_COLORS = [(230, 230, 240), (90, 220, 90), (255, 220, 60),
                  (240, 90, 80), (90, 160, 255), (220, 120, 255)]


def rgb565(r, g, b):
    return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)


def mesh_names(protocol_text):
    """[(id, name)] for every model in the MeshId enum, sorted by id."""
    body = re.search(r"enum\s+MeshId[^{]*\{(.*?)\}", protocol_text, re.S)
    if not body:
        sys.exit("ERROR: no 'enum MeshId { ... }' in protocol.h")
    text = re.sub(r"//[^\n]*", "", body.group(1))
    out = []
    for name, value in re.findall(r"MESH_(\w+)\s*=\s*(\d+)", text):
        if name in ("CAMERA", "CAMERA_UP", "END_FRAME"):
            continue
        out.append((int(value), name.lower()))
    out.sort()
    ids = [i for i, _ in out]
    if ids != list(range(len(ids))):
        sys.exit(f"ERROR: model ids must be 0, 1, 2, ... with no gaps (got {ids})")
    return out


def load_materials(path):
    """{name: (r, g, b)} from a .mtl file: "newmtl NAME" then "Kd r g b" (0 to 1)."""
    materials, name = {}, None
    for line in path.read_text().splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[0] == "newmtl":
            name = parts[1]
        elif len(parts) == 4 and parts[0] == "Kd" and name is not None:
            materials[name] = tuple(max(0, min(255, round(float(p) * 255))) for p in parts[1:4])
    return materials


def load_obj(path):
    verts, tris, color, glows, background = [], [], None, False, False
    materials = {}
    paint = None                 # the colour of the faces being read (None = the model's colour)
    for lineno, line in enumerate(path.read_text().splitlines(), 1):
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "#" and len(parts) == 5 and parts[1] == "color":
            color = tuple(max(0, min(255, int(p))) for p in parts[2:5])
        elif parts[0] == "mtllib" and len(parts) == 2:
            if not (path.parent / parts[1]).exists():
                sys.exit(f"ERROR: {path.name}: line {lineno} names {parts[1]}, which isn't next to it")
            materials = load_materials(path.parent / parts[1])
        elif parts[0] == "usemtl" and len(parts) == 2:
            if parts[1] not in materials:
                sys.exit(f"ERROR: {path.name}: line {lineno} uses material '{parts[1]}', which has no Kd colour")
            paint = materials[parts[1]]
        elif parts[0] == "#" and len(parts) == 2 and parts[1] == "glow":
            glows = True
        elif parts[0] == "#" and len(parts) == 2 and parts[1] == "background":
            background = True
        elif parts[0] == "v":
            verts.append(tuple(float(p) for p in parts[1:4]))
        elif parts[0] == "f":
            idx = []
            for p in parts[1:]:
                i = int(p.split("/")[0])
                idx.append(i - 1 if i > 0 else len(verts) + i)
            for k in range(1, len(idx) - 1):          # fan: (0,1,2), (0,2,3) ...
                tris.append((idx[0], idx[k], idx[k + 1], paint))
    for t in tris:
        if max(t[:3]) >= len(verts) or min(t[:3]) < 0:
            sys.exit(f"ERROR: {path.name}: face uses a vertex that doesn't exist")
    return verts, tris, color, glows, background


def convert(mesh_id, name, path):
    verts, tris, color, glows, background = load_obj(path)
    if color is None:
        color = DEFAULT_COLORS[mesh_id % len(DEFAULT_COLORS)]

    iv = [tuple(round(c * VERT_SCALE) for c in v) for v in verts]
    for v in iv:
        if any(c < -32768 or c > 32767 for c in v):
            sys.exit(f"ERROR: {path.name}: model is bigger than +-127 units")

    out_tris, skipped = [], 0
    for a, b, c, paint in tris:
        v0, v1, v2 = verts[a], verts[b], verts[c]
        e1 = [v1[i] - v0[i] for i in range(3)]
        e2 = [v2[i] - v0[i] for i in range(3)]
        n = (e1[1] * e2[2] - e1[2] * e2[1],
             e1[2] * e2[0] - e1[0] * e2[2],
             e1[0] * e2[1] - e1[1] * e2[0])
        length = math.sqrt(sum(x * x for x in n))
        if length < 1e-9:
            skipped += 1                       # zero-area triangle, draws nothing
            continue
        nq = tuple(round(x / length * NORMAL_ONE) for x in n)
        out_tris.append((a, b, c) + nq + (rgb565(*(paint or color)),))

    radius = math.ceil(max(math.sqrt(sum(c * c for c in v)) for v in iv)) if iv else 0
    return {"id": mesh_id, "name": name, "verts": iv, "tris": out_tris, "colors": len(set(t[6] for t in out_tris)),
            "rgb": color, "glows": glows, "background": background, "radius": radius, "skipped": skipped}


def write_header(meshes, out_path, src_dir):
    L = []
    L.append("// mesh_data.h -- GENERATED by 27_CPU_GPU/tools/obj_to_header.py from")
    L.append(f"// {src_dir.name}/*.obj. Don't edit by hand: change the .obj and rebuild.")
    L.append("#pragma once")
    L.append("#include <stdint.h>")
    L.append("")
    L.append("const int MESH_VERT_SHIFT = 8;      // vertex units: 256 = 1.0 world unit")
    L.append("")
    L.append("struct MeshVert { int16_t x, y, z; };")
    L.append("struct MeshTri  { uint16_t a, b, c; int16_t nx, ny, nz; uint16_t color; };   // normal: 16384 = 1.0, colour: RGB565")
    L.append("struct MeshData {")
    L.append("    const MeshVert* verts;")
    L.append("    const MeshTri*  tris;")
    L.append("    uint16_t numVerts, numTris;")
    L.append("    bool     glows;                 // always full brightness (not lit by the sun)")
    L.append("    bool     background;            // drawn behind everything else (the stars)")
    L.append("    int32_t  radius;                // bounding sphere, vertex units")
    L.append("};")
    for m in meshes:
        up = m["name"].upper()
        L.append("")
        L.append(f"// {m['name']}.obj: {len(m['verts'])} vertices, {len(m['tris'])} triangles,"
                 + (f" colour {m['rgb']}" if m["colors"] == 1 else f" {m['colors']} colours")
                 + (", glows" if m["glows"] else "") + (", background" if m["background"] else ""))
        L.append(f"static const MeshVert {up}_VERTS[] = {{")
        for v in m["verts"]:
            L.append(f"    {{ {v[0]}, {v[1]}, {v[2]} }},")
        L.append("};")
        L.append(f"static const MeshTri {up}_TRIS[] = {{")
        for t in m["tris"]:
            L.append(f"    {{ {t[0]}, {t[1]}, {t[2]}, {t[3]}, {t[4]}, {t[5]}, 0x{t[6]:04X} }},")
        L.append("};")
    L.append("")
    L.append("// indexed by MeshId (protocol.h)")
    L.append("static const MeshData MESH_DATA[] = {")
    for m in meshes:
        up = m["name"].upper()
        L.append(f"    {{ {up}_VERTS, {up}_TRIS, {len(m['verts'])}, {len(m['tris'])}, "
                 f"{'true' if m['glows'] else 'false'}, {'true' if m['background'] else 'false'}, "
                 f"{m['radius']} }},   // {m['id']} MESH_{up}")
    L.append("};")
    L.append(f"const int MESH_COUNT = {len(meshes)};")
    L.append("")
    out_path.write_text("\n".join(L))


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    models, protocol, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
    meshes = []
    for mesh_id, name in mesh_names(protocol.read_text()):
        path = models / f"{name}.obj"
        if not path.exists():
            sys.exit(f"ERROR: protocol.h has MESH_{name.upper()} = {mesh_id} "
                     f"but there is no {path}")
        meshes.append(convert(mesh_id, name, path))
    write_header(meshes, out, models)
    for m in meshes:
        note = f", {m['skipped']} zero-area skipped" if m["skipped"] else ""
        print(f"    mesh {m['id']} {m['name']}: {len(m['verts'])} verts, "
              f"{len(m['tris'])} tris{note}")


if __name__ == "__main__":
    main()
