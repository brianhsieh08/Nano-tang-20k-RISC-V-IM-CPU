#!/usr/bin/env python3
"""make_game_models.py -- writes the game's low-poly models as .obj files.

    python3 make_game_models.py ../software/space_renderer/models

Every model is built from simple convex parts (boxes, diamonds, cylinders,
cones, spheres). Each triangle is wound so (v1 - v0) x (v2 - v0) points out of
its part, which is what the renderer's back-face culling expects. The first
line of each file sets its colour ("# color R G B"), read by obj_to_header.py.
A "# glow" line makes a model always full brightness instead of lit by the sun.

A model with more than one colour (your ship, the planets) names a paint for
each face as it's built. Those are written the way Blender does it: "usemtl
NAME" lines in the .obj and the colours themselves in a .mtl file next to it.

A "# background" line (the stars) makes the renderer draw a model behind
everything else.

The shapes drawn on the screen (crosshair, markers, digits) are flat and face
-z: the game sends them with the camera's own rotation, so that side always
faces the camera. They're tiny because they sit 5 units in front of it.

Units: 1.0 = one world unit. Models face +z (their front), y is up.
(Your ship's origin is the middle of the ship, level with its guns.
The first, hand-made ship is kept as player_handmade.obj; the game doesn't use it.)
Keep triangle counts low: the CPU transforms every vertex every frame.
"""
import math
import random
import sys
from pathlib import Path


class Model:
    def __init__(self):
        self.verts = []
        self.faces = []
        self.paints = []          # one per face: the name of its paint, or None for the model's own colour

    def _add(self, vs, polys, centre, paints=None):
        vs = [tuple(round(v, 6) + 0.0 for v in p) for p in vs]
        base = len(self.verts)
        self.verts += vs
        for number, poly in enumerate(polys):
            # drop repeated corners (a cone's tip, a sphere's pole)
            poly = tuple(i for k, i in enumerate(poly) if vs[i] != vs[poly[k - 1]])
            if len(poly) < 3:
                continue
            p = [vs[i] for i in poly]
            e1 = [p[1][k] - p[0][k] for k in range(3)]
            e2 = [p[2][k] - p[0][k] for k in range(3)]
            n = (e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0])
            fc = [sum(v[k] for v in p) / len(p) for k in range(3)]
            if sum(n[k] * (fc[k] - centre[k]) for k in range(3)) < 0:
                poly = tuple(reversed(poly))
            for i in range(1, len(poly) - 1):          # fan into triangles
                self.faces.append((base + poly[0], base + poly[i], base + poly[i + 1]))
                self.paints.append(paints[number] if paints else None)
        return self

    def loft(self, a, b, sides, cap_a=None, cap_b=None):
        """A solid stretched between two outlines, a and b: lists of the same
        number of (x, y, z) corners, going round the same way. Must be convex.

        sides: the paint of each side face (side i joins corners i and i + 1 of
        both outlines). cap_a / cap_b: the paint of the two end faces.
        A paint of None leaves that face out: use it where the face would be
        hidden against another part."""
        n = len(a)
        vs = list(a) + list(b)
        polys, paints = [], []
        for i in range(n):
            if sides[i] is not None:
                polys.append((i, (i + 1) % n, n + (i + 1) % n, n + i))
                paints.append(sides[i])
        if cap_a is not None:
            polys.append(tuple(range(n)))
            paints.append(cap_a)
        if cap_b is not None:
            polys.append(tuple(range(n, 2 * n)))
            paints.append(cap_b)
        centre = [sum(v[k] for v in vs) / len(vs) for k in range(3)]
        return self._add(vs, polys, centre, paints)

    def box(self, lo, hi):
        (x0, y0, z0), (x1, y1, z1) = lo, hi
        vs = [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
        quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
        return self._add(vs, quads, ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))

    def diamond(self, c, r):
        """octahedron: centre c, radii r along x, y, z"""
        (cx, cy, cz), (rx, ry, rz) = c, r
        vs = [(cx + rx, cy, cz), (cx - rx, cy, cz), (cx, cy + ry, cz),
              (cx, cy - ry, cz), (cx, cy, cz + rz), (cx, cy, cz - rz)]
        tris = [(a, b, c) for a in (0, 1) for b in (2, 3) for c in (4, 5)]
        return self._add(vs, tris, c)

    def spindle(self, length, r):
        """a laser bolt: a 3-sided needle along z, pointed at both ends"""
        mid = [(r * math.cos(a), r * math.sin(a), 0.0) for a in (math.pi / 2, math.pi * 7 / 6, math.pi * 11 / 6)]
        vs = [(0.0, 0.0, length), (0.0, 0.0, -length)] + mid
        tris = [(0, 2 + i, 2 + (i + 1) % 3) for i in range(3)] + [(1, 2 + i, 2 + (i + 1) % 3) for i in range(3)]
        return self._add(vs, tris, (0, 0, 0))

    def flat(self, points):
        """a flat convex shape in the xy plane that can be seen from -z (the camera's side)"""
        vs = [(x, y, 0.0) for x, y in points]
        return self._add(vs, [tuple(range(len(vs)))], (0, 0, 1.0))

    def two_sided(self, points):
        """the same, visible from both sides (two triangles back to back)"""
        vs = [(x, y, 0.0) for x, y in points]
        self._add(vs, [tuple(range(len(vs)))], (0, 0, 1.0))
        return self._add(vs, [tuple(range(len(vs)))], (0, 0, -1.0))

    def annulus(self, n, r_in, r_out, y=0.0, paint=None):
        """a flat ring around the y axis, visible from above and below
        (each piece is two quads facing opposite ways, since back faces are culled)"""
        for i in range(n):
            a0 = 2 * math.pi * i / n
            a1 = 2 * math.pi * (i + 1) / n
            vs = [(r_in * math.cos(a0), y, r_in * math.sin(a0)), (r_out * math.cos(a0), y, r_out * math.sin(a0)),
                  (r_out * math.cos(a1), y, r_out * math.sin(a1)), (r_in * math.cos(a1), y, r_in * math.sin(a1))]
            mid = ((r_in + r_out) / 2 * math.cos((a0 + a1) / 2), y, (r_in + r_out) / 2 * math.sin((a0 + a1) / 2))
            self._add(vs, [(0, 1, 2, 3)], (mid[0], y - 1.0, mid[2]), [paint])      # facing up
            self._add(vs, [(0, 1, 2, 3)], (mid[0], y + 1.0, mid[2]), [paint])      # facing down
        return self

    def rock(self, r, seed):
        """a lumpy asteroid: an octahedron-ish ball with its corners pushed in and out"""
        rnd = [0.75, 1.15, 0.9, 1.05, 0.8, 1.2, 0.95, 1.1]
        k = seed
        vs = []
        for (x, y, z) in [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1),
                          (0.6, 0.6, 0.6), (-0.6, 0.6, -0.6), (0.6, -0.6, -0.6), (-0.6, -0.6, 0.6)]:
            s = r * rnd[k % len(rnd)]
            k += 3
            vs.append((x * s, y * s, z * s))
        # one face per octant of the octahedron; four octants get an extra corner
        # (6-9) in the middle, which splits that face into three
        faces = [(0, 2, 6), (2, 4, 6), (4, 0, 6),      # +x +y +z
                 (1, 2, 7), (2, 5, 7), (5, 1, 7),      # -x +y -z
                 (0, 3, 8), (3, 5, 8), (5, 0, 8),      # +x -y -z
                 (1, 3, 9), (3, 4, 9), (4, 1, 9),      # -x -y +z
                 (0, 2, 5), (1, 2, 4), (0, 3, 4), (1, 3, 5)]
        return self._add(vs, faces, (0, 0, 0))

    def scale(self, k):
        """make the whole model k times bigger"""
        self.verts = [(x * k, y * k, z * k) for x, y, z in self.verts]
        return self

    def write(self, path, color, about, glow=False, paint_colors=None, background=False):
        """color: the model's colour. paint_colors: {paint name: (R, G, B)} for a
        model whose faces were given paints; they go in a .mtl file next to the .obj.
        background: drawn behind everything else (the stars)."""
        # parts that touch repeat each other's corners: keep one copy of each,
        # so the CPU doesn't transform the same point twice
        index = {}
        verts = []
        for v in self.verts:
            key = tuple(round(c, 4) + 0.0 for c in v)
            if key not in index:
                index[key] = len(verts)
                verts.append(key)
        faces = [tuple(index[tuple(round(c, 4) + 0.0 for c in self.verts[i])] for i in f) for f in self.faces]

        lines = [f"# color {color[0]} {color[1]} {color[2]}"]
        if glow:
            lines.append("# glow")
        if background:
            lines.append("# background")
        lines += [f"# {about}",
                  f"# {len(verts)} vertices, {len(faces)} triangles (made by make_game_models.py)"]
        lines += [f"v {x:.4f} {y:.4f} {z:.4f}" for x, y, z in verts]
        if paint_colors:
            # faces grouped by paint, and the paints' colours in name.mtl (Kd = red green blue, 0 to 1)
            mtl = Path(path).with_suffix(".mtl")
            lines.insert(1, f"mtllib {mtl.name}")
            mtl_lines = [f"# the colours of {Path(path).name} (made by make_game_models.py)"]
            for name, (r, g, b) in paint_colors.items():
                mtl_lines += ["", f"newmtl {name}", f"Kd {r / 255:.3f} {g / 255:.3f} {b / 255:.3f}"]
                lines.append(f"usemtl {name}")
                lines += [f"f {a + 1} {b + 1} {c + 1}" for (a, b, c), paint in zip(faces, self.paints) if paint == name]
            mtl.write_text("\n".join(mtl_lines) + "\n")
        else:
            lines += [f"f {a + 1} {b + 1} {c + 1}" for a, b, c in faces]
        Path(path).write_text("\n".join(lines) + "\n")
        print(f"  {Path(path).name:18s} {len(verts):4d} verts {len(faces):4d} tris")


def player_ship():
    """Your ship: a red fighter with a dark nose, two engine pods, a tail fin and swept wings.
    It's drawn here with its nose to -z and turned round at the end. x is the wingspan, y is up."""
    RED, SLATE, TEAL, ORANGE = "red", "slate", "teal", "orange"
    colors = {RED: (236, 78, 66), SLATE: (84, 96, 100), TEAL: (126, 205, 180), ORANGE: (245, 160, 60)}
    m = Model()

    # The body is three pieces end to end, nose first. Each end is a six-sided
    # outline: flat bottom, two lower sides, two upper sides leaning in, flat top.
    # Sides, in order: bottom, right lower, right upper, top, left upper, left lower.
    def outline(z, half_width, bottom, shoulder, top, top_half_width):
        return [(-half_width, bottom, z), (half_width, bottom, z), (half_width, shoulder, z),
                (top_half_width, top, z), (-top_half_width, top, z), (-half_width, shoulder, z)]

    tip = outline(-2.6, 0.16, 0.36, 0.44, 0.52, 0.10)
    neck = outline(-1.1, 0.52, 0.28, 0.62, 1.02, 0.34)
    waist = outline(0.2, 0.62, 0.25, 0.62, 1.08, 0.42)
    tail = outline(1.4, 0.55, 0.30, 0.60, 0.95, 0.36)
    # nose: dark on top (the canopy), red underneath
    m.loft(tip, neck, [RED, RED, SLATE, SLATE, SLATE, RED], cap_a=RED)
    m.loft(neck, waist, [RED, RED, RED, RED, RED, RED])
    m.loft(waist, tail, [RED, RED, RED, RED, RED, RED], cap_b=SLATE)

    # tail fin: a thin upright plate in the middle, red with a dark tip
    for side, (low_front, low_back, high_front, high_back, paint) in enumerate([
            ((0.25, 1.00), (1.35, 0.92), (0.95, 1.62), (1.55, 1.62), RED),
            ((0.95, 1.62), (1.55, 1.62), (1.30, 1.95), (1.70, 1.95), SLATE)]):
        profile = [low_front, low_back, high_back, high_front]              # (z, y) corners
        left = [(-0.07, y, z) for z, y in profile]
        right = [(0.07, y, z) for z, y in profile]
        # edges, in order: bottom (hidden), back, top (hidden under the tip, except the tip's own), front
        m.loft(left, right, [None, paint, SLATE if paint == SLATE else None, paint], cap_a=paint, cap_b=paint)

    for sx in (-1, 1):          # everything else comes in pairs: left and right
        # wing: a thin swept plate, red, with a dark strip along its back edge and an orange tip
        root_front, root_back = (sx * 0.50, -0.90), (sx * 0.50, 1.05)      # (x, z) corners
        tip_front, tip_back = (sx * 2.50, 0.75), (sx * 2.50, 1.30)
        strip_root, strip_tip = (sx * 0.50, 1.30), (sx * 2.50, 1.52)
        for corners, edges in [
                # edges, in order: root (hidden), front, tip, back
                ([root_back, root_front, tip_front, tip_back], [None, RED, ORANGE, None], ),
                ([strip_root, root_back, tip_back, strip_tip], [None, None, SLATE, SLATE], )]:
            paint = RED if edges[1] == RED else SLATE
            top = [(x, 0.52, z) for x, z in corners]
            bottom = [(x, 0.40, z) for x, z in corners]
            m.loft(top, bottom, edges, cap_a=paint, cap_b=paint)

        # engine pod, sitting on the wing beside the body: red in front, dark behind, glowing nozzle
        def pod(z, inner, outer, top, bottom=0.52):
            return [(sx * inner, bottom, z), (sx * outer, bottom, z), (sx * outer, top, z), (sx * inner, top, z)]
        # sides, in order: bottom, outer, top, inner. The front half sits on the
        # wing (its bottom is hidden); the back half narrows to a small glowing nozzle.
        m.loft(pod(-0.30, 0.58, 0.96, 0.84), pod(0.60, 0.48, 1.06, 1.34), [None, RED, RED, RED], cap_a=RED)
        m.loft(pod(0.60, 0.48, 1.06, 1.34), pod(1.70, 0.62, 0.92, 1.10, bottom=0.68),
               [SLATE, SLATE, SLATE, SLATE], cap_b=ORANGE)

        # air vent on the side of the body, under the canopy: a small box with a teal grille
        def vent(z):
            return [(sx * 0.50, 0.36, z), (sx * 0.80, 0.36, z), (sx * 0.80, 0.80, z), (sx * 0.50, 0.80, z)]
        # sides, in order: bottom, outer (the grille), top, inner (hidden)
        m.loft(vent(-0.95), vent(-0.25), [RED, TEAL, RED, None], cap_a=RED, cap_b=RED)

        # a thin dark blade sweeping out and back from each engine pod
        blade = [(sx * 1.00, 0.95, 0.45), (sx * 1.00, 0.95, 0.80), (sx * 2.20, 1.25, 1.45)]
        under = [(x, y - 0.07, z) for x, y, z in blade]
        m.loft(blade, under, [None, SLATE, SLATE], cap_a=SLATE, cap_b=SLATE)

    # Everything above was measured up from the ship's belly, with the nose to -z.
    # Move it all down so the model's origin is the middle of the ship, level with
    # its guns, and turn it half way round so it faces +z like every other model.
    m.verts = [(-x, y - 0.9, -z) for x, y, z in m.verts]
    return m, colors


# ---- planets and stars -----------------------------------------------------------------

def planet(radius, rows):
    """A ball made of rings of flat faces. `rows` is a map of it, the right way
    up: one string per ring from the north pole down to the south pole, with one
    letter per face going round the ring. The letter is that face's paint, so
    you can draw continents, bands and ice caps straight into the strings."""
    m = Model()
    sides = len(rows[0])
    for k, row in enumerate(reversed(rows)):                  # built from the south pole up
        low = -math.pi / 2 + math.pi * k / len(rows)          # the ring's two edges, as angles up from the equator
        high = -math.pi / 2 + math.pi * (k + 1) / len(rows)
        vs = []
        for a in (low, high):
            for i in range(sides):
                turn = 2 * math.pi * i / sides
                vs.append((radius * math.cos(a) * math.cos(turn), radius * math.sin(a), radius * math.cos(a) * math.sin(turn)))
        faces = [(i, (i + 1) % sides, sides + (i + 1) % sides, sides + i) for i in range(sides)]
        m._add(vs, faces, (0, radius * math.sin((low + high) / 2), 0), list(row))
    return m


# Gas giant: cloud bands, and one red storm.
GIANT_MAP = [
    "tttttttttt",
    "cccccccccc",
    "bbbbbrrbbb",
    "cccccccccc",
    "bbbbbbbbbb",
    "tttttttttt",
]
GIANT_COLORS = {"t": (200, 150, 100), "c": (236, 206, 160), "b": (172, 112, 72), "r": (206, 80, 52),
                "i": (216, 200, 166), "o": (164, 150, 126)}        # its inner and outer ring

RED_MAP = ["wwwwwwww", "rrdrrrrd", "rddrrrdr", "rrrrddrr", "rrwrrrrw"]
RED_COLORS = {"r": (206, 92, 60), "d": (150, 62, 46), "w": (240, 234, 228)}

ICE_MAP = ["wwwwwwww", "iiwiiiwi", "iwiiiwii", "wwwwwwww"]
ICE_COLORS = {"i": (150, 205, 236), "w": (226, 240, 250)}

VIOLET_MAP = ["ppppppp", "vvmvvvm", "mvvvmvv", "ppppppp"]
VIOLET_COLORS = {"v": (150, 92, 200), "m": (110, 62, 160), "p": (192, 152, 226)}

MOON_MAP = ["gggggg", "gdggdg", "ggdggg", "gggggg"]
MOON_COLORS = {"g": (176, 176, 186), "d": (126, 126, 140)}


def sun():
    """The sun: a glowing ball with a flat, darker disc of glow behind it, which
    shows as a halo round it. The disc faces the middle of the battle: the game
    puts the sun along (-1, 2, -2) from there, so (1, -2, 2) is the way back."""
    m = planet(70.0, ["ssssssss"] * 4)
    toward = (1 / 3, -2 / 3, 2 / 3)                           # from the sun to the battle, 1.0 long
    across = (2 / math.sqrt(5), 0.0, -1 / math.sqrt(5))       # two directions square to that and to each other
    upward = (toward[1] * across[2] - toward[2] * across[1],
              toward[2] * across[0] - toward[0] * across[2],
              toward[0] * across[1] - toward[1] * across[0])
    middle = [-45.0 * t for t in toward]                      # 45 behind the ball's middle
    rim = []
    for i in range(12):
        a = 2 * math.pi * i / 12
        rim.append(tuple(middle[k] + 105.0 * (math.cos(a) * across[k] + math.sin(a) * upward[k]) for k in range(3)))
    m._add(rim, [tuple(range(12))], [middle[k] - toward[k] for k in range(3)], ["h"])
    return m, {"s": (255, 228, 140), "h": (255, 150, 44)}


STAR_DISTANCE = 120.0      # how far from the camera the stars are drawn: one pixel is about half a unit there
STAR_COLORS = {"white": (255, 255, 255), "blue": (170, 200, 255), "warm": (255, 220, 150), "dim": (125, 130, 150)}


def stars(count):
    """The whole sky as one model: `count` stars scattered all round. Each star is
    a tiny triangle STAR_DISTANCE units from the model's own middle, facing it.
    The game sends the model's middle to where the camera is, not turned at all,
    so the stars never move as you fly and the whole sky is one packet."""
    # (half its width, paint), dealt out in turn: 2 in 15 are bright and about
    # 4 pixels wide, the rest about 2 pixels wide
    kinds = [(0.95, "warm"), (0.95, "white")] + [(0.60, "white")] * 4 + [(0.60, "blue")] * 3 + [(0.55, "dim")] * 6
    rnd = random.Random(1)
    m = Model()
    for i in range(count):
        w, paint = kinds[i % len(kinds)]
        # a random direction (any height is as likely as any other, which spreads them evenly)
        height = rnd.uniform(-1.0, 1.0)
        level = math.sqrt(1.0 - height * height)
        turn = rnd.uniform(0.0, 2 * math.pi)
        d = (level * math.cos(turn), height, level * math.sin(turn))
        # right and up for a triangle that faces the middle from there
        right = (math.sin(turn), 0.0, -math.cos(turn))
        up = (d[1] * right[2] - d[2] * right[1], d[2] * right[0] - d[0] * right[2], d[0] * right[1] - d[1] * right[0])
        corners = [(0.0, 1.15 * w), (-w, -0.58 * w), (w, -0.58 * w)]
        vs = [tuple(d[k] * STAR_DISTANCE + x * right[k] + y * up[k] for k in range(3)) for x, y in corners]
        m._add(vs, [(0, 1, 2)], [d[k] * (STAR_DISTANCE + 1.0) for k in range(3)], [paint])
    return m


def main(out):
    out = Path(out)

    # ---- ships and what they shoot (your ship is about 5 wide and 4 long)

    m, colors = player_ship()
    m.write(out / "player.obj", colors["red"], "your ship: a red fighter", paint_colors=colors)

    # the enemy: a dart with a fin on each side
    m = Model().diamond((0, 0, 0), (0.55, 0.45, 2.3))
    for sx in (-1, 1):
        m.diamond((sx * 1.5, 0, -0.7), (1.3, 0.1, 0.9))
    m.write(out / "enemy.obj", (235, 70, 55), "enemy fighter, a dart with side fins")

    Model().spindle(3.0, 0.3).write(out / "bolt.obj", (120, 255, 140), "your laser bolt", glow=True)
    Model().spindle(3.0, 0.3).write(out / "enemy_bolt.obj", (255, 90, 70), "enemy laser bolt", glow=True)

    # ---- the star system

    Model().rock(3.0, 0).write(out / "asteroid.obj", (150, 120, 100), "asteroid")
    Model().rock(8.0, 5).write(out / "big_asteroid.obj", (120, 105, 95), "big asteroid")

    stars(200).write(out / "stars.obj", (255, 255, 255), "the whole sky: 200 stars",
                     glow=True, paint_colors=STAR_COLORS, background=True)
    Model().flat([(0, 0.1), (-0.09, -0.05), (0.09, -0.05)]) \
        .write(out / "spec.obj", (150, 170, 200), "a dot near the ship: shows your speed", glow=True)

    # Planets are far away, so they're big and made of few, large triangles
    m, colors = sun()
    m.write(out / "sun.obj", colors["s"], "the sun, radius 70, with a halo", glow=True, paint_colors=colors)
    planet(85.0, GIANT_MAP).annulus(10, 98.0, 110.0, paint="i").annulus(10, 114.0, 125.0, paint="o") \
        .write(out / "giant.obj", GIANT_COLORS["c"], "gas giant, radius 85, with its rings", paint_colors=GIANT_COLORS)
    planet(60.0, RED_MAP).write(out / "planet_red.obj", RED_COLORS["r"], "desert planet, radius 60", paint_colors=RED_COLORS)
    planet(60.0, ICE_MAP).write(out / "planet_ice.obj", ICE_COLORS["i"], "ice planet, radius 60", paint_colors=ICE_COLORS)
    planet(48.0, VIOLET_MAP).write(out / "planet_violet.obj", VIOLET_COLORS["v"], "violet planet, radius 48",
                                   paint_colors=VIOLET_COLORS)
    planet(36.0, MOON_MAP).write(out / "moon.obj", MOON_COLORS["g"], "moon, radius 36", paint_colors=MOON_COLORS)

    # ---- flat shapes on the screen (5 units in front of the camera: 0.1 is about 5 pixels)

    # Crosshair: four darts pointing at the middle, like a +
    m = Model()
    m.flat([(0, 0.06), (-0.045, 0.2), (0.045, 0.2)])
    m.flat([(0, -0.06), (0.045, -0.2), (-0.045, -0.2)])
    m.flat([(0.06, 0), (0.2, 0.045), (0.2, -0.045)])
    m.flat([(-0.06, 0), (-0.2, -0.045), (-0.2, 0.045)])
    m.write(out / "crosshair.obj", (140, 255, 170), "crosshair", glow=True)

    # Lock: the four corners of a square
    m = Model()
    for sx in (-1, 1):
        for sy in (-1, 1):
            m.flat([(sx * 0.3, sy * 0.3), (sx * 0.16, sy * 0.3), (sx * 0.3, sy * 0.16)])
    m.write(out / "lock.obj", (255, 80, 60), "lock-on marker: square corners", glow=True)

    # Marker: four small darts pointing at the middle, like an x
    m = Model()
    for sx in (-1, 1):
        for sy in (-1, 1):
            m.flat([(sx * 0.1, sy * 0.1), (sx * 0.2, sy * 0.14), (sx * 0.14, sy * 0.2)])
    m.write(out / "marker.obj", (255, 110, 90), "enemy marker", glow=True)

    Model().flat([(0, 0.2), (-0.11, -0.1), (0.11, -0.1)]) \
        .write(out / "arrow.obj", (255, 80, 60), "off-screen enemy arrow (points up)", glow=True)
    Model().flat([(-0.09, -0.045), (0.09, -0.045), (0.09, 0.045), (-0.09, 0.045)]) \
        .write(out / "pip.obj", (90, 220, 255), "one block of the hit point bar", glow=True)
    Model().flat([(-0.085, -0.022), (0.085, -0.022), (0.085, 0.022), (-0.085, 0.022)]) \
        .write(out / "segment.obj", (240, 240, 255), "one bar of a 7-segment digit (lies along x)", glow=True)

    # Turn-around sign: a wide chevron, point up
    m = Model()
    m.flat([(0, 0.2), (-0.3, -0.02), (-0.3, -0.12), (0, 0.1)])
    m.flat([(0, 0.2), (0, 0.1), (0.3, -0.12), (0.3, -0.02)])
    m.write(out / "return.obj", (255, 170, 50), "turn-around sign (points to the battle)", glow=True)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else ".")
