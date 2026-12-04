"""Build the Saab 91D Safir 3D cockpit (Finnish Air Force panel, ref. SF-8 photos) and export it.

Run:  /Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup \
          --python blender/build_cockpit.py -- [--render] [--export]
Frame and origin as the exterior (Blender X right, Y forward, Z up; metres; origin = datum on the thrust line).
Gauge layout / dataref keys come from tools/cockpit_spec.py; textures from tools/make_cockpit_tex.py.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix, Vector

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "tools"))
import build_exterior as EX          # noqa: E402  (fuselage shape + helpers)
import cockpit_spec as S             # noqa: E402

ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
COLL = "Cockpit"          # visible interior -> objects/safir_interior.obj (inside + outside views)
HITS = "CockpitHits"      # invisible click boxes -> "Saab 91D Safir_cockpit.obj" (the 3D cockpit object)
PY = -S.PANEL_STA / 1000.0
EYE = Vector((-0.30, -2.430, 0.40))   # pilot eye (also written to the .acf)
INSIDE = Vector((0.0, -2.6, 0.05))    # reference point inside the cabin
STICK_STA, FLOOR_Z = 2000.0, -0.52


def P(x, z, d=0.0):
    """Panel coordinates -> world. d = metres in front of the panel (towards the pilot)."""
    return Vector((x, PY - d, z))


# =========================================================================== uv / mesh helpers
def pal(name):
    i = S.PALETTE[name][0]
    col, row = S.PALETTE_CELL % 8, S.PALETTE_CELL // 8
    return ((col * 512 + (i % 8) * 64 + 32) / 4096, 1 - (row * 512 + (i // 8) * 64 + 32) / 4096)


def newell(pts):
    n = Vector((0, 0, 0))
    for a, b in zip(pts, pts[1:] + pts[:1]):
        n.x += (a.y - b.y) * (a.z + b.z)
        n.y += (a.z - b.z) * (a.x + b.x)
        n.z += (a.x - b.x) * (a.y + b.y)
    return n


class Mesh:
    def __init__(self, name):
        self.name = name
        self.bm = bmesh.new()
        self.uv = self.bm.loops.layers.uv.new("UVMap")

    def face(self, pts, uvs, toward=None, away=None, mat=0):
        pts, uvs = list(pts), list(uvs)
        if toward is not None or away is not None:
            c = sum(pts, Vector()) / len(pts)
            n = newell(pts)
            ref = (toward - c) if toward is not None else (c - away)
            if n.dot(ref) < 0:
                pts.reverse()
                uvs.reverse()
        f = self.bm.faces.new([self.bm.verts.new(p) for p in pts])
        f.material_index = mat
        for loop, uv in zip(f.loops, uvs):
            loop[self.uv].uv = uv
        return f

    def flat(self, pts, colour, **kw):
        return self.face(pts, [pal(colour)] * len(pts), **kw)

    def box(self, c, size, colour, mat=0):
        cx, cy, cz = c
        sx, sy, sz = (s / 2 for s in size)
        v = [Vector((cx + i * sx, cy + j * sy, cz + k * sz)) for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)]
        idx = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
        for q in idx:
            self.flat([v[i] for i in q], colour, away=Vector(c), mat=mat)

    def tube(self, pts, r, colour, n=10):
        for a, b in zip(pts, pts[1:]):
            ax = (b - a).normalized()
            ref = Vector((1, 0, 0)) if abs(ax.x) < 0.9 else Vector((0, 1, 0))
            u = ax.cross(ref).normalized()
            w = ax.cross(u)
            ring = lambda p: [p + r * (math.cos(2 * math.pi * k / n) * u + math.sin(2 * math.pi * k / n) * w)
                              for k in range(n)]
            ra, rb = ring(a), ring(b)
            for k in range(n):
                self.flat([ra[k], ra[(k + 1) % n], rb[(k + 1) % n], rb[k]], colour, away=a + (b - a) * 0.5)

    def sphere(self, c, r, colour, n=10):
        rings = []
        for i in range(1, n):
            ph = math.pi * i / n
            rings.append([c + Vector((r * math.sin(ph) * math.cos(2 * math.pi * k / n),
                                      r * math.sin(ph) * math.sin(2 * math.pi * k / n), r * math.cos(ph)))
                          for k in range(n)])
        top, bot = c + Vector((0, 0, r)), c - Vector((0, 0, r))
        for k in range(n):
            self.flat([top, rings[0][k], rings[0][(k + 1) % n]], colour, away=c)
            self.flat([bot, rings[-1][(k + 1) % n], rings[-1][k]], colour, away=c)
        for a, b in zip(rings, rings[1:]):
            for k in range(n):
                self.flat([a[k], a[(k + 1) % n], b[(k + 1) % n], b[k]], colour, away=c)

    def finish(self, mats, smooth=False, coll=None):
        me = bpy.data.meshes.new(self.name)
        self.bm.to_mesh(me)
        self.bm.free()
        for m in mats:
            me.materials.append(m)
        if smooth:
            for p in me.polygons:
                p.use_smooth = True
        obj = bpy.data.objects.new(self.name, me)
        EX.collection(coll or COLL).objects.link(obj)
        return obj


def empty(name, loc, parent=None):
    e = bpy.data.objects.new(name, None)
    e.empty_display_size = 0.02
    EX.collection(COLL).objects.link(e)
    e.rotation_mode = "AXIS_ANGLE"
    if parent is not None:
        e.parent = parent
        e.location = loc - parent.matrix_world.translation
    else:
        e.location = loc
    bpy.context.view_layer.update()
    return e


def animate_trans(e, path, keys):
    """keys: [(dataref value, Vector offset)] relative to the empty's rest location."""
    d = e.xplane.datarefs.add()
    d.path = path
    d.anim_type = "transform"
    idx = len(e.xplane.datarefs) - 1
    base = e.location.copy()
    for f, (v, off) in enumerate(keys, start=1):
        e.location = base + Vector(off)
        e.keyframe_insert("location", frame=f)
        d.value = v
        e.keyframe_insert(f"xplane.datarefs[{idx}].value", frame=f)
    e.location = base


def disc_pts(x, z, r, d, n=48):
    return [P(x + r * math.cos(2 * math.pi * i / n), z + r * math.sin(2 * math.pi * i / n), d) for i in range(n)]


def disc(m: Mesh, x, z, r, d, cell, scale=0.49, n=48, mat=0):
    u0, v0, u1, v1 = S.cell_uv(cell)
    uc, vc = (u0 + u1) / 2, (v0 + v1) / 2
    pts, uvs = [], []
    for i in range(n):
        a = 2 * math.pi * i / n
        pts.append(P(x + r * math.cos(a), z + r * math.sin(a), d))
        uvs.append((uc + scale * (u1 - u0) * math.cos(a), vc + scale * (v1 - v0) * math.sin(a)))
    m.face(pts, uvs, toward=EYE, mat=mat)


def rect(m: Mesh, x0, z0, x1, z1, d, uv=None, colour=None, mat=0):
    pts = [P(x0, z0, d), P(x1, z0, d), P(x1, z1, d), P(x0, z1, d)]
    if colour:
        m.flat(pts, colour, toward=EYE, mat=mat)
    else:
        u0, v0, u1, v1 = uv
        m.face(pts, [(u0, v0), (u1, v0), (u1, v1), (u0, v1)], toward=EYE, mat=mat)


def rounded(x0, z0, x1, z1, r_top, r_bot=0.01, n=8):
    pts = []
    for cx, cz, r, a0 in ((x1 - r_bot, z0 + r_bot, r_bot, -90), (x1 - r_top, z1 - r_top, r_top, 0),
                          (x0 + r_top, z1 - r_top, r_top, 90), (x0 + r_bot, z0 + r_bot, r_bot, 180)):
        for i in range(n + 1):
            a = math.radians(a0 + 90 * i / n)
            pts.append((cx + r * math.cos(a), cz + r * math.sin(a)))
    return pts


def panel_with_holes(m: Mesh, x0, z0, x1, z1, r_top, r_bot, holes, colour, d=0.0):
    """Rounded-rectangle panel with round openings, triangulated as one watertight surface
    (no T-junctions -> no hairline cracks)."""
    tmp = bmesh.new()

    def loop(pts):
        vs = [tmp.verts.new((px, 0.0, pz)) for px, pz in pts]
        for a, b in zip(vs, vs[1:] + vs[:1]):
            tmp.edges.new((a, b))

    loop(rounded(x0, z0, x1, z1, r_top, r_bot, n=10))
    for hx, hz, hr in holes:
        loop([(hx + hr * math.cos(2 * math.pi * i / 48), hz + hr * math.sin(2 * math.pi * i / 48))
              for i in range(48)])
    bmesh.ops.triangle_fill(tmp, use_beauty=True, use_dissolve=False, edges=tmp.edges[:])
    for f in tmp.faces:
        pts = [P(v.co.x, v.co.z, d) for v in f.verts]
        c = sum(((v.co.x, v.co.z) for v in f.verts), ())
        cx, cz = sum(c[0::2]) / len(f.verts), sum(c[1::2]) / len(f.verts)
        if any((cx - hx) ** 2 + (cz - hz) ** 2 < hr * hr for hx, hz, hr in holes):
            continue                                              # triangle inside an opening
        m.flat(pts, colour, toward=EYE)
    tmp.free()


def sector(m: Mesh, x, z, r0, r1, a0, a1, d, cell, n=24, scale=0.49):
    """Annular sector (angles clockwise from 12 o'clock) textured with planar UVs from a dial cell."""
    u0, v0, u1, v1 = S.cell_uv(cell)
    uc, vc = (u0 + u1) / 2, (v0 + v1) / 2
    R = r1 if r1 > 0 else 1.0
    def pt(rr, a):
        ax, az = rr * math.sin(math.radians(a)), rr * math.cos(math.radians(a))
        return P(x + ax, z + az, d), (uc + scale * (u1 - u0) * ax / RG, vc + scale * (v1 - v0) * az / RG)
    for i in range(n):
        aa, ab = a0 + (a1 - a0) * i / n, a0 + (a1 - a0) * (i + 1) / n
        quad = [pt(r0, aa), pt(r1, aa), pt(r1, ab), pt(r0, ab)]
        m.face([q[0] for q in quad], [q[1] for q in quad], toward=EYE)


def ring(m: Mesh, x, z, r0, r1, d, colour, n=40):
    for i in range(n):
        a, b = 2 * math.pi * i / n, 2 * math.pi * (i + 1) / n
        pts = [P(x + r0 * math.cos(a), z + r0 * math.sin(a), d), P(x + r1 * math.cos(a), z + r1 * math.sin(a), d),
               P(x + r1 * math.cos(b), z + r1 * math.sin(b), d), P(x + r0 * math.cos(b), z + r0 * math.sin(b), d)]
        m.flat(pts, colour, toward=EYE)


RG = 1.0      # radius used by sector() UV mapping (set per gauge)

# =========================================================================== cabin shell
def shell_inset(z):
    """Interior wall depth inside the outer skin (m). 12 mm at the windows; 45 mm lining below the sills,
    60 mm low down: X-Plane lets exterior geometry just behind an interior wall (the wing root, retracted
    wheels) bleed through, so keep >= ~5 cm between them."""
    return 0.012 + 0.033 * min(1.0, max(0.0, -z / 0.10)) + 0.015 * min(1.0, max(0.0, (-0.10 - z) / 0.10))


def shell(m_op):
    C = EX.CANOPY
    cols = list(zip(*EX.FUSELAGE))
    st = cols[0]
    stations = sorted(set([1530 + 50 * i for i in range(48)] + [C["ws_top"], C["ws_top"] + C["frame"],
                          C["pillar"] - C["pillar_w"] / 2, C["pillar"] + C["pillar_w"] / 2, C["rear"] - C["frame"]]))
    stations = [s for s in stations if s <= 3900]
    rings = []
    for s_ in stations:
        p = [EX.pchip(st, cols[k], s_) for k in range(1, 7)]
        pts = EX.section_points(*p, z_rear=C["sill_rear"], z_front=C["sill_front"])
        cz = (p[0] + p[1]) / 2
        ring_ = []
        for x, z in pts:                          # pull inwards: skin + stringers (+ trim lining below the sills)
            v = Vector((x, 0, z - cz))
            k = max(0.0, 1 - shell_inset(z) / max(v.length, 1e-6))
            ring_.append(Vector((x * k, EX.Y(s_), cz + (z - cz) * k)))
        rings.append(ring_)
    n = EX.NPTS

    def above(j, jl):
        return j < jl or j >= n - jl

    def glass(i, j):
        sm = (stations[i] + stations[i + 1]) / 2
        if not (C["ws_base"] <= sm <= C["rear"] - C["frame"]):
            return False
        if C["ws_top"] <= sm <= C["ws_top"] + C["frame"] or abs(sm - C["pillar"]) <= C["pillar_w"] / 2:
            return False
        if sm < C["ws_top"]:
            return above(j, EX.J_RSILL)
        if sm < C["pillar"]:
            return above(j, EX.J_FSILL)
        return above(j, EX.J_RSILL) and not above(j, EX.J_ROOF)

    m = Mesh("cabin_shell")
    for i in range(len(rings) - 1):
        for j in range(n):
            if glass(i, j):
                continue
            colour = "roof" if above(j, EX.J_ROOF) else ("frame" if above(j, EX.J_FSILL) else "wall")
            q = [rings[i][j], rings[i][(j + 1) % n], rings[i + 1][(j + 1) % n], rings[i + 1][j]]
            m.flat(q, colour, toward=INSIDE)
    m.flat(rings[-1], "wall", toward=INSIDE)                    # rear bulkhead
    # firewall: close the front of the cabin below the glare-shield line (the windshield stays open)
    zcut = 0.29
    front = rings[0]
    low = [j for j in range(n) if front[j].z <= zcut]
    ordered = sorted(low, key=lambda j: (j - n // 4) % n)       # right side top -> bottom -> left side top
    pts = [front[j] for j in ordered]
    m.flat(pts, "wall", toward=INSIDE)
    # floor
    y0, y1 = EX.Y(1760), EX.Y(3850)
    m.flat([Vector((-0.50, y0, FLOOR_Z)), Vector((0.50, y0, FLOOR_Z)), Vector((0.50, y1, FLOOR_Z)),
            Vector((-0.50, y1, FLOOR_Z))], "floor", toward=INSIDE)
    # sloping toe board under the panel
    m.flat([Vector((-0.52, PY, -0.27)), Vector((0.52, PY, -0.27)), Vector((0.50, y0, FLOOR_Z)),
            Vector((-0.50, y0, FLOOR_Z))], "floor", toward=INSIDE)
    wheel_wells(m)
    return m.finish([m_op])


def inner_x(sta, z):
    """Half-width of the cabin's inner skin at station sta (mm), height z (m)."""
    return EX.surface_x(sta, z) - shell_inset(z) - 0.002


def wheel_wells(m):
    """Raised floor over the retracted main wheels (they lie flat under the cabin, AFM three-view:
    Sta ~2700-3200, top z -0.38), clearing them by ~6 cm (see shell_inset)."""
    zt, s0, s1 = -0.32, 2690.0, 3225.0
    sts = [s0 + (s1 - s0) * k / 6 for k in range(7)]
    right = [Vector((inner_x(st, zt), EX.Y(st), zt)) for st in sts]
    left = [Vector((-v.x, v.y, v.z)) for v in reversed(right)]
    m.flat(right + left, "floor", toward=Vector((0, EX.Y(2950), 0.5)))           # deck top
    zs = [FLOOR_Z + (zt - FLOOR_Z) * k / 4 for k in range(5)]
    for st, face in ((s0, EX.Y(2500)), (s1, EX.Y(3440))):                         # front / rear faces
        r = [Vector((inner_x(st, z), EX.Y(st), z)) for z in zs]
        l = [Vector((-v.x, v.y, v.z)) for v in reversed(r)]
        m.flat(r + l, "floor", toward=Vector((0, face, -0.45)))
    nose_housing(m)


def nose_housing(m, hw=0.13, rad=0.05, s0=1728.0, s1=2200.0):
    """Light-grey housing between the pilots' feet (photo cabin_1), below the lower switch column: the nose
    wheel retracts aft into it (wheel Sta 1810-2190, top z -0.26, fork +-0.105). Top >= 5 cm clear of it,
    lowered at the front so it doesn't hide the IGN panel. Carries two placards and a T-bar handle."""
    def z_top(s):
        return -0.225 + 0.02 * min(1.0, max(0.0, (s - s0) / 70.0))

    def profile(s):
        zt = z_top(s)
        pts = [(hw, FLOOR_Z)]
        for k in range(6):                                     # right top corner
            a = math.radians(90 * k / 5)
            pts.append((hw - rad + rad * math.cos(a), zt - rad + rad * math.sin(a)))
        for k in range(6):                                     # left top corner
            a = math.radians(90 + 90 * k / 5)
            pts.append((-hw + rad + rad * math.cos(a), zt - rad + rad * math.sin(a)))
        pts.append((-hw, FLOOR_Z))
        return [Vector((x, EX.Y(s), z)) for x, z in pts]

    sts = [s0, 1765.0, 1800.0, 1900.0, 2050.0, s1]
    rings = [profile(s) for s in sts]
    for a, b, s in zip(rings, rings[1:], sts):
        inside = Vector((0, EX.Y(s + 15), FLOOR_Z + 0.02))
        for j in range(len(a) - 1):
            m.flat([a[j], a[j + 1], b[j + 1], b[j]], "console", away=inside)
    m.flat(rings[0], "console", toward=Vector((0, EX.Y(s0 - 200), -0.3)))
    m.flat(rings[-1], "console", toward=Vector((0, EX.Y(s1 + 200), -0.3)))

    def plate(xc, sc, w, l, colour="placard", lift=0.002):
        zt = z_top(sc) + lift
        y0, y1 = EX.Y(sc) + l / 2, EX.Y(sc) - l / 2                 # sc in mm (station), w / l in metres
        m.flat([Vector((xc - w / 2, y0, zt)), Vector((xc + w / 2, y0, zt)),
                Vector((xc + w / 2, y1, zt)), Vector((xc - w / 2, y1, zt))], colour,
               toward=Vector((xc, EX.Y(sc), 0.5)))

    plate(-0.035, 1860.0, 0.10, 0.065)                         # large placard, front left
    plate(0.065, 2030.0, 0.06, 0.045)                          # small placard, rear right
    plate(-0.02, 2120.0, 0.012, 0.11, colour="black")          # slot of the T-bar handle
    zt = z_top(2120.0)
    m.tube([Vector((-0.02, EX.Y(2120), zt)), Vector((-0.02, EX.Y(2120), zt + 0.035))], 0.006, "metal", n=6)
    m.tube([Vector((-0.08, EX.Y(2120), zt + 0.035)), Vector((0.04, EX.Y(2120), zt + 0.035))], 0.011,
           "panel_dark", n=8)


# =========================================================================== panel + instruments
def panel(m_op, m_cut):
    m = Mesh("panel")
    rect(m, -0.585, -0.27, 0.585, 0.285, -0.012, colour="panel_dark")            # backboard
    m.flat([P(-0.585, -0.27, -0.013), P(0.585, -0.27, -0.013), P(0.585, 0.285, -0.013),
            P(-0.585, 0.285, -0.013)], "panel_dark", away=EYE)                     # its back side
    rect(m, -0.58, -0.27, 0.58, -0.035, -0.004, colour="metal")                  # lower panel
    for xc in (-0.355, 0.355):                                                    # flight panels
        holes = [(g["pos"][0], g["pos"][1], 1.03 * g["r"]) for g in S.GAUGES
                 if g["type"] == "ai" and abs(g["pos"][0] - xc) < 0.2]
        panel_with_holes(m, xc - 0.205, -0.075, xc + 0.205, 0.262, 0.075, 0.012, holes, "panel_grey")
    pts = [P(x, z, 0.0) for x, z in rounded(-0.165, 0.0, 0.165, 0.262, 0.02, 0.02)]   # engine panel
    m.flat(pts, "panel_grey", toward=EYE)
    # glare shield: panel top -> windshield base
    xs = [-0.56 + 1.12 * i / 14 for i in range(15)]
    for xa, xb in zip(xs, xs[1:]):
        za, zb = 0.33 - 0.25 * xa * xa, 0.33 - 0.25 * xb * xb
        m.flat([Vector((xa, PY + 0.004, 0.285)), Vector((xb, PY + 0.004, 0.285)),
                Vector((xb, EX.Y(1530), zb)), Vector((xa, EX.Y(1530), za))], "glareshield",
               toward=Vector((0, PY - 0.5, 0.8)))
    for pid, cell, (x, z), (w, h) in S.PLATES:
        u0, v0, u1, v1 = S.cell_uv(cell)
        cut = pid in S.CUTOUT_PLATES
        rect(m, x - w / 2, z - h / 2, x + w / 2, z + h / 2, 0.0012 if cut else 0.0022,
             uv=(u0, v1 - (v1 - v0) * h / w, u1, v1), mat=1 if cut else 0)
    # oval bezel shared by the twin fuel gauges (BENS. / LITR. text plates sit on it)
    fx, fz, hw, hh = 0.0, 0.185, 0.056, 0.028
    st = [(fx + hw - hh + hh * math.cos(math.radians(a)), fz + hh * math.sin(math.radians(a))) for a in range(-90, 91, 10)]
    st += [(fx - hw + hh + hh * math.cos(math.radians(a)), fz + hh * math.sin(math.radians(a))) for a in range(90, 271, 10)]
    m.flat([P(px, pz, 0.0012) for px, pz in st], "bezel", toward=EYE)
    # warning lamps
    for x, z, col in ((-0.16, 0.235, "lamp_green"), (0.0, 0.132, "lamp_red"), (0.0, 0.232, "lamp_amber")):
        m.sphere(P(x, z, 0.006), 0.007, col, n=8)
    obj = m.finish([m_op, m_cut])
    gauges(m_op, m_cut)
    controls()
    return obj


NEEDLE_SHAPES = {
    # (half-width at the pivot, half-width at the tip, tail fraction, colour) in units of the needle length
    "long": (0.030, 0.010, 0.20, "needle_white"),
    "short": (0.060, 0.030, 0.15, "needle_white"),
    "fat": (0.055, 0.0, 0.20, "needle_yellow"),
    "thin": (0.030, 0.012, 0.15, "needle_white"),
    "turn": None, "adf": None,
}


def needle_geometry(m: Mesh, x, z, L, sprite, d):
    """Needle pointing up (angle 0) from the pivot (x, z); real polygons, no alpha."""
    def poly(pts, colour):
        m.flat([P(x + px * L, z + pz * L, d) for px, pz in pts], colour, toward=EYE)
    if sprite == "turn":                                       # only the pointer tip shows (as on the real one)
        poly([(-0.05, 0.62), (0.05, 0.62), (0.05, 1.0), (-0.05, 1.0)], "needle_yellow")
        return
    if sprite == "adf":
        poly([(-0.035, -0.75), (0.035, -0.75), (0.035, 0.70), (-0.035, 0.70)], "needle_yellow")
        poly([(-0.16, 0.70), (0.16, 0.70), (0.0, 1.0)], "needle_yellow")
        poly([(-0.13, -0.95), (0.13, -0.95), (0.035, -0.75), (-0.035, -0.75)], "needle_yellow")
        return
    w0, w1, tail, colour = NEEDLE_SHAPES[sprite]
    w0 = max(w0, 0.0007 / L)                                   # never thinner than ~1.4 mm at the hub
    w1 = max(w1, 0.00025 / L)
    tip = [(-w1, 1.0), (w1, 1.0)] if w1 > 0 else [(0.0, 1.0)]
    poly([(-w0, 0.0), (w0, 0.0)] + tip[::-1], colour)
    poly([(-w0 * 1.3, -tail), (w0 * 1.3, -tail), (w0, 0.0), (-w0, 0.0)], colour)


def needle(name, g, spec, d, parent_loc, m_cut):
    sprite, frac, path, keys = spec
    x, z = g["pos"]
    m = Mesh(name)
    needle_geometry(m, x, z, frac * g["r"], sprite, d)
    if sprite != "turn":
        m.sphere(P(x, z, d + 0.0012), max(0.0016, 0.07 * g["r"]), "hub", n=8)
    obj = m.finish([MATS["op"]])
    e = empty(f"anim_{name}", P(x, z, d), parent=parent_loc)
    EX.attach(obj, e)
    EX.animate(e, path, S.clamp(keys), (0, 1, 0))
    return e


def segment(m: Mesh, x, z, a, b, w, d, colour):
    """Thick line from a to b (panel-relative points), width w."""
    ax, az = a
    bx, bz = b
    dx, dz = bx - ax, bz - az
    L = math.hypot(dx, dz)
    nx, nz = -dz / L * w / 2, dx / L * w / 2
    m.flat([P(x + ax + nx, z + az + nz, d), P(x + ax - nx, z + az - nz, d),
            P(x + bx - nx, z + bz - nz, d), P(x + bx + nx, z + bz + nz, d)], colour, toward=EYE)


def aircraft_symbol(m: Mesh, x, z, r, d, colour="needle_white", k=1.0, dz=0.0):
    """Top-view aircraft (gyrosyn / radio compass), pointing up; scaled by k, shifted up by dz (x r)."""
    z = z + dz * r
    r = r * k
    pts = [(0, 0.42), (0.05, 0.20), (0.36, 0.0), (0.36, -0.06), (0.05, 0.0), (0.04, -0.28),
           (0.14, -0.36), (0.14, -0.40), (0, -0.36)]
    full = pts + [(-px, pz) for px, pz in reversed(pts[1:-1])]
    # split into convex pieces: fuselage + wings + tail
    def poly(q):
        m.flat([P(x + px * r, z + pz * r, d) for px, pz in q], colour, toward=EYE)
    poly([(0, 0.42), (0.05, 0.20), (0.05, -0.36), (-0.05, -0.36), (-0.05, 0.20)])
    poly([(0.05, 0.16), (0.36, -0.02), (0.36, -0.07), (0.05, -0.02)])
    poly([(-0.05, -0.02), (-0.36, -0.07), (-0.36, -0.02), (-0.05, 0.16)])
    poly([(0.04, -0.28), (0.14, -0.34), (0.14, -0.39), (0.04, -0.36)])
    poly([(-0.04, -0.36), (-0.14, -0.39), (-0.14, -0.34), (-0.04, -0.28)])


def gauges(m_op, m_cut):
    for g in S.GAUGES:
        x, z = g["pos"]
        r = g["r"]
        m = Mesh(f"g_{g['id']}")
        t = g["type"]
        if t == "ai":
            # moving horizon card behind a fixed mask with a round window
            card = Mesh(f"g_{g['id']}_card")
            disc(card, x, z, 1.4 * r, -0.005, g["card_cell"], scale=0.5)
            card_obj = card.finish([m_op])
            roll = empty(f"anim_{g['id']}_roll", P(x, z, -0.005))
            EX.animate(roll, g["roll"], [(-180, 180), (180, -180)], (0, 1, 0))
            pitch = empty(f"anim_{g['id']}_pitch", P(x, z, -0.005), parent=roll)
            animate_trans(pitch, g["pitch"], S.clamp([(-25, (0, 0, 0.40 * r)), (25, (0, 0, -0.40 * r))]))
            EX.attach(card_obj, pitch)
            ring(m, x, z, 0.97 * r, 1.10 * r, 0.004, "bezel")
            ring(m, x, z, 0.99 * r, 1.9 * r, -0.002, "panel_grey")   # backing: hides the card behind panel seams
            for a in (-60, -30, -20, -10, 0, 10, 20, 30, 60):
                ang = math.radians(a)
                r0 = 0.78 if a == 0 else 0.84
                segment(m, x, z, (r0 * r * math.sin(ang), r0 * r * math.cos(ang)),
                        (0.95 * r * math.sin(ang), 0.95 * r * math.cos(ang)), 0.05 * r, 0.003, "needle_white")
            wing = [(-0.55, 0.0), (-0.18, 0.0), (-0.08, -0.10), (0.0, 0.0), (0.08, -0.10), (0.18, 0.0), (0.55, 0.0)]
            for (ax_, az_), (bx_, bz_) in zip(wing, wing[1:]):
                segment(m, x, z, (ax_ * r, az_ * r), (bx_ * r, bz_ * r), 0.07 * r, 0.005, "symbol")
            m.sphere(P(x, z, 0.005), 0.05 * r, "symbol", n=8)
        else:
            if g.get("bezel", True):
                ring(m, x, z, 0.985 * r, 1.10 * r, 0.004, "bezel")
            if t in ("dg", "rmi"):
                card = Mesh(f"g_{g['id']}_card")
                disc(card, x, z, r, 0.002, g["card_cell"])
                card_obj = card.finish([m_op])
                e = empty(f"anim_{g['id']}_card", P(x, z, 0.002))
                EX.attach(card_obj, e)
                EX.animate(e, g["card"][0], g["card"][1], (0, 1, 0))
                if t == "dg":                                         # Gyrosyn: fixed masks + bottom index
                    global RG
                    RG = r
                    sector(m, x, z, 0.0, 0.61 * r, -122, 122, 0.003, 25)
                    sector(m, x, z, 0.61 * r, 0.99 * r, 122, 238, 0.003, 25, n=12)
                    segment(m, x, z, (0, -0.74 * r), (0, -0.60 * r), 0.05 * r, 0.0035, "lubber")
                    segment(m, x, z, (-0.06 * r, -0.70 * r), (0.06 * r, -0.70 * r), 0.035 * r, 0.0035, "lubber")
                    aircraft_symbol(m, x, z, r, 0.0036, k=1.05, dz=0.14)   # sits high: tail clears inner arc
                else:
                    aircraft_symbol(m, x, z, r, 0.0036)
                segment(m, x, z, (0, 0.90 * r), (0, 1.0 * r), 0.06 * r, 0.0036, "lubber")
            else:
                disc(m, x, z, r, 0.002, g["cell"])
        m.finish([m_op, m_cut])
        for i, spec in enumerate(g.get("needles", [])):
            needle(f"n_{g['id']}_{i}", g, spec, 0.006 + 0.0015 * i, None, m_cut)
        if t == "turn":
            path, keys = g["ball"]
            u0, v0, u1, v1 = S.cell_uv(S.NEEDLE_CELL)
            us = u0 + (u1 - u0) * S.NEEDLES["ball"] / 8
            piv = S.NEEDLE_PIVOT
            vb0, vb1 = v1 - (v1 - v0) * (piv + 1 / 16), v1 - (v1 - v0) * (piv - 1 / 16)
            bz, bs = z - 0.43 * r, 0.09 * r
            bm = Mesh(f"g_{g['id']}_ball")
            bm.flat(disc_pts(x, bz, bs, 0.005, n=20), "hub", toward=EYE)
            ball = bm.finish([m_op])
            e = empty(f"anim_{g['id']}_ball", P(x, bz, 0.005))
            EX.attach(ball, e)
            animate_trans(e, path, S.clamp([(v, (off, 0, 0)) for v, off in keys]))


# =========================================================================== clickable controls
def xp_vec(v: Vector):
    """Blender (x right, y fwd, z up) -> X-Plane OBJ axes (x right, y up, z aft)."""
    return (v.x, v.z, -v.y)


def manip(obj, mtype, cursor, tooltip, **kw):
    mp = obj.xplane.manip
    mp.enabled = True
    mp.type = mtype
    mp.cursor = cursor
    mp.tooltip = tooltip
    for k, v in kw.items():
        setattr(mp, k, v)
    return obj


def hit(name, centre, size, mtype, cursor, tooltip, **kw):
    """Invisible click box carrying a manipulator."""
    m = Mesh(name)
    m.box(centre, size, "black")
    return manip(m.finish([MATS["hit"]], coll=HITS), mtype, cursor, tooltip, **kw)


def toggle_lever(name, x, z, path, tooltip, length=0.016, r=0.0026):
    """Bat-handle toggle: down = 0 (EI), up = 1 (ON). path=None -> static decorative switch."""
    base = P(x, z, 0.002)
    m = Mesh(name)
    m.tube([base, base + Vector((0, -length, 0))], r, "metal", n=8)
    m.sphere(base + Vector((0, -length, 0)), r * 1.4, "metal", n=8)
    obj = m.finish([MATS["op"]])
    e = empty(f"anim_{name}", base)
    if path:
        EX.animate(e, path, S.clamp([(0, 28), (1, -28)]), (1, 0, 0))
        hit(f"hit_{name}", base + Vector((0, -0.010, 0)), (0.016, 0.016, 0.032), "toggle", "hand", tooltip,
            v_on=1.0, v_off=0.0, dataref1=path)
    else:
        e.rotation_axis_angle = (math.radians(28), 1, 0, 0)       # parked down
    EX.attach(obj, e)


def pull_knob(name, x, z, path, tooltip, colour="white", travel=0.022):
    base = P(x, z, 0.002)
    m = Mesh(name)
    m.tube([base, base + Vector((0, -0.022, 0))], 0.0035, "metal", n=8)
    m.sphere(base + Vector((0, -0.028, 0)), 0.010, colour, n=10)
    obj = m.finish([MATS["op"]])
    e = empty(f"anim_{name}", base)
    if path:
        animate_trans(e, path, S.clamp([(0, (0, 0, 0)), (1, (0, -travel, 0))]))
        hit(f"hit_{name}", base + Vector((0, -0.030, 0)), (0.026, 0.040, 0.026), "toggle", "hand", tooltip,
            v_on=1.0, v_off=0.0, dataref1=path)
    EX.attach(obj, e)


SWITCH_ROW = [   # (column, dataref or None, tooltip) - matches the plate labels left to right
    (0, "sim/cockpit2/switches/navigation_lights_on", "LENTOVALOT - navigation lights"),
    (1, "sim/cockpit2/switches/beacon_on", "AS.VALO - beacon"),
    (2, "sim/cockpit2/switches/landing_lights_switch[0]", "LASKUVALO VAS - left landing light"),
    (3, "sim/cockpit2/switches/landing_lights_switch[1]", "LASKUVALO OIK - right landing light"),
    (4, "sim/cockpit2/switches/panel_brightness_ratio[0]", "OHJ.VALO - panel lights"),
    (5, "sim/cockpit2/ice/ice_pitot_heat_on_pilot", "PITOT LAMPO VAS - left pitot heat"),
    (6, "sim/cockpit2/ice/ice_pitot_heat_on_copilot", "PITOT LAMPO OIK - right pitot heat"),
    (7, None, "GYROSYN"),
    (8, "sim/cockpit2/electrical/generator_on[0]", "GENERAATTORI - generator"),
    (9, "sim/cockpit2/electrical/battery_on[0]", "AKKU - battery"),
    (10, None, ""), (11, None, ""), (12, None, ""),
]


def controls():
    # switch row
    for col, path, tip in SWITCH_ROW:
        x = -0.15 * 0.92 + 0.30 * 0.92 * (col + 0.5) / 13
        toggle_lever(f"sw_{col:02d}", x, -0.075, path, tip)
    # ignition panel: magnetos 0-M1-M2-M1+M2, TASAVIRTA (DC master), KAYNNISTYS (starter)
    mx, mz = -0.040, -0.172
    m = Mesh("magneto_knob")
    m.tube([P(mx, mz, 0.002), P(mx, mz, 0.016)], 0.012, "black", n=16)
    m.flat(disc_pts(mx, mz, 0.012, 0.016, n=16), "black", toward=EYE)
    segment(m, mx, mz, (0, -0.004), (0, 0.011), 0.004, 0.0165, "needle_white")
    obj = m.finish([MATS["op"]])
    e = empty("anim_magneto", P(mx, mz, 0.016))
    EX.animate(e, "sim/cockpit2/engine/actuators/ignition_key[0]", S.clamp([(0, -60), (3, 60), (4, 80)]), (0, 1, 0))
    EX.attach(obj, e)
    hit("hit_magneto", P(mx, mz, 0.010), (0.034, 0.024, 0.034), "command_knob", "rotate_small",
        "Magnetos 0 - M1 - M2 - M1+M2", positive_command="sim/magnetos/magnetos_up_1",
        negative_command="sim/magnetos/magnetos_down_1")
    toggle_lever("sw_tasavirta", 0.012, -0.172, "sim/cockpit2/switches/avionics_power_on", "TASAVIRTA - DC power")
    sx, sz = 0.058, -0.172
    m = Mesh("starter_button")
    m.tube([P(sx, sz, 0.002), P(sx, sz, 0.010)], 0.009, "black", n=14)
    m.flat(disc_pts(sx, sz, 0.009, 0.010, n=14), "lamp_red", toward=EYE)
    m.finish([MATS["op"]])
    hit("hit_starter", P(sx, sz, 0.008), (0.024, 0.020, 0.024), "command", "button",
        "KAYNNISTYS - starter (hold)", command="sim/starters/engage_starter_1")
    # pull knobs: parking brake, cabin heat (static), windshield heat, carb heat
    pull_knob("park_brake", 0.150, -0.160, "sim/cockpit2/controls/parking_brake_ratio", "PYSAKOINTIJARRU - parking brake")
    pull_knob("cabin_heat", 0.123, -0.195, None, "")
    pull_knob("ws_heat", 0.177, -0.195, "sim/cockpit2/ice/ice_window_heat_on", "TUULILASIN LAMMITYS - windshield heat")
    pull_knob("carb_heat", 0.275, -0.142, "sim/cockpit2/engine/actuators/carb_heat_ratio[0]",
              "SUUTTIMEN IMUILMA - carburettor heat", colour="black")
    # fuel selector POLTTOAINE: face + chicken-head pointer, four click zones
    fx, fz = S.FUEL_SELECTOR["pos"]
    fr = S.FUEL_SELECTOR["r"]
    m = Mesh("fuel_selector_face")
    ring(m, fx, fz, 0.985 * fr, 1.10 * fr, 0.003, "bezel")
    disc(m, fx, fz, fr, 0.002, S.FUEL_SELECTOR["cell"])
    m.finish([MATS["op"]])
    m = Mesh("fuel_selector_knob")
    m.tube([P(fx, fz, 0.002), P(fx, fz, 0.012)], 0.009, "black", n=14)
    m.flat(disc_pts(fx, fz, 0.009, 0.012, n=14), "black", toward=EYE)
    segment(m, fx, fz, (0, -0.010), (0, 0.020), 0.007, 0.0125, "black")
    segment(m, fx, fz, (0, 0.004), (0, 0.019), 0.0025, 0.013, "needle_white")
    obj = m.finish([MATS["op"]])
    e = empty("anim_fuel_selector", P(fx, fz, 0.012))
    EX.animate(e, "sim/cockpit2/fuel/fuel_tank_selector", S.clamp(S.FUEL_SEL_KEYS), (0, 1, 0))
    EX.attach(obj, e)
    for tag, dx, dz, cmd, tip in (("all", 0, 0.6, "sim/fuel/fuel_selector_all", "POLTTOAINE: MOLEMMAT (both tanks)"),
                                  ("lft", -0.6, 0, "sim/fuel/fuel_selector_lft", "POLTTOAINE: VAS. SAIL. (left tank)"),
                                  ("rgt", 0.6, 0, "sim/fuel/fuel_selector_rgt", "POLTTOAINE: OIK. SAIL. (right tank)"),
                                  ("off", 0, -0.6, "sim/fuel/fuel_selector_none", "POLTTOAINE: KIINNI (off)")):
        hit(f"hit_fuel_{tag}", P(fx + dx * fr, fz + dz * fr, 0.008), (0.026, 0.016, 0.026), "command", "hand",
            tip, command=cmd)


# =========================================================================== seats + controls
def seats(m_op):
    m = Mesh("seats")
    for xs in (-0.32, 0.32):                     # 0.40 wide, inner edges at +-0.12 clear of the centre console
        m.box((xs, EX.Y(2365), -0.40), (0.40, 0.40, 0.09), "seat")                 # cushion
        m.box((xs, EX.Y(2600), -0.10), (0.40, 0.08, 0.56), "seat")                 # backrest
        for dx in (-0.10, 0.10):                                                    # shoulder belts
            m.box((xs + dx, EX.Y(2555), -0.05), (0.05, 0.006, 0.50), "belt")
        m.box((xs, EX.Y(2350), -0.35), (0.38, 0.04, 0.006), "belt")                 # lap belt
        m.box((xs, EX.Y(2345), -0.47), (0.36, 0.36, 0.05), "metal")                # seat pan
    # rear bench + backrest, narrowed to fit the tapering fuselage (inner shell ~0.46 m half-width low down)
    m.box((0.0, EX.Y(3440), -0.35), (0.74, 0.42, 0.09), "seat")
    m.box((0.0, EX.Y(3440), -0.46), (0.66, 0.38, 0.13), "metal")                    # bench frame
    m.box((0.0, EX.Y(3680), -0.08), (0.78, 0.08, 0.46), "seat")
    return m.finish([m_op])


def sticks(m_op):
    for xs in (-0.30, 0.30):
        pivot = Vector((xs, EX.Y(STICK_STA), FLOOR_Z))
        m = Mesh(f"stick_{'L' if xs < 0 else 'R'}")
        pts = [pivot, pivot + Vector((0, -0.03, 0.18)), pivot + Vector((0, -0.12, 0.27)),
               pivot + Vector((0, -0.14, 0.42))]
        m.tube(pts, 0.012, "tube")
        m.sphere(pts[-1] + Vector((0, 0, 0.025)), 0.022, "wood")
        obj = m.finish([m_op])
        ep = empty(f"anim_stick_pitch_{xs:+.1f}", pivot)
        EX.animate(ep, "sim/cockpit2/controls/yoke_pitch_ratio", [(-1, -14), (1, 14)], (1, 0, 0))
        er = empty(f"anim_stick_roll_{xs:+.1f}", pivot, parent=ep)
        EX.animate(er, "sim/cockpit2/controls/yoke_roll_ratio", [(-1, -14), (1, 14)], (0, 1, 0))
        EX.attach(obj, er)


def pedals(m_op):
    for xs in (-0.30, 0.30):
        for side, sgn, brake in (("L", -1, "left_brake_ratio"), ("R", 1, "right_brake_ratio")):
            x = xs + sgn * 0.09
            hinge = Vector((x, EX.Y(1840), -0.47))
            m = Mesh(f"pedal_{side}_{xs:+.1f}")
            m.tube([hinge + Vector((0, 0, 0.17)), hinge], 0.008, "metal", n=6)
            m.box(hinge + Vector((0, 0.01, 0.05)), (0.075, 0.012, 0.10), "black")
            obj = m.finish([m_op])
            et = empty(f"anim_pedal_{side}_{xs:+.1f}", hinge)
            animate_trans(et, "sim/cockpit2/controls/yoke_heading_ratio",
                          [(-1, (0, -sgn * 0.04, 0)), (1, (0, sgn * 0.04, 0))])
            eb = empty(f"anim_toe_{side}_{xs:+.1f}", hinge, parent=et)
            EX.animate(eb, f"sim/cockpit2/controls/{brake}", [(0, 0), (1, -14)], (1, 0, 0))
            EX.attach(obj, eb)


def quadrant(m_op):
    """Engine controls and the centre console, after photos SF-8 (throttle quadrant on the lower panel, left
    of the magneto panel) and cabin_1 (behind the nose-wheel housing, a drum quadrant between the seats:
    trim wheel on its side, curved guide plates, flap and gear levers)."""
    # ---- engine quadrant on the lower panel
    m = Mesh("pedestal")
    m.box(P(-0.135, -0.205, 0.025), (0.085, 0.05, 0.075), "panel_dark")
    m.finish([m_op])
    levers = [("throttle", -0.160, "sim/cockpit2/engine/actuators/throttle_ratio_all", "black"),
              ("prop", -0.135, "sim/cockpit2/engine/actuators/prop_ratio_all", "lever_blue"),
              ("mixture", -0.110, "sim/cockpit2/engine/actuators/mixture_ratio_all", "lever_red")]
    off = Vector((0, -0.03, 0.09))
    for name, x, path, knob in levers:
        pivot = P(x, -0.215, 0.03)
        m = Mesh(f"lever_{name}")
        top = pivot + off
        m.tube([pivot, top], 0.005, "metal", n=6)
        m.box(top + Vector((0, 0, 0.004)), (0.018, 0.018, 0.026) if name != "throttle" else (0.03, 0.022, 0.03),
              knob)
        obj = m.finish([m_op])
        e = empty(f"anim_lever_{name}", pivot)
        EX.animate(e, path, [(0, 22), (1, -22)], (1, 0, 0))
        EX.attach(obj, e)
        k0 = pivot + Matrix.Rotation(math.radians(22), 3, "X") @ off        # knob at 0
        k1 = pivot + Matrix.Rotation(math.radians(-22), 3, "X") @ off       # knob at 1
        c, d = (k0 + k1) / 2, k1 - k0
        tips = {"throttle": "KAASU - throttle", "prop": "Propeller rpm", "mixture": "Mixture"}
        hit(f"hit_lever_{name}", c, (0.022, abs(d.y) + 0.030, abs(d.z) + 0.030), "drag_axis", "hand", tips[name],
            dx=xp_vec(d)[0], dy=xp_vec(d)[1], dz=xp_vec(d)[2], v1=0.0, v2=1.0, dataref1=path)

    # ---- drum quadrant between the seats (sits on the floor behind the nose-wheel housing)
    dc, R, n = Vector((0.0, EX.Y(2350), FLOOR_Z + 0.15)), 0.15, 32
    m = Mesh("console_drum")

    def ring(x, r=R):
        return [dc + Vector((x, r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)))
                for k in range(n)]

    a, b = ring(-0.10), ring(0.10)
    for k in range(n):
        m.flat([a[k], a[(k + 1) % n], b[(k + 1) % n], b[k]], "console", away=dc)
    m.flat(a, "console", toward=dc + Vector((-1, 0, 0)))
    m.flat(b, "console", toward=dc + Vector((1, 0, 0)))
    for gx in (-0.06, 0.0, 0.06):                     # curved guide plates over the top
        th = [math.radians(-60 + 120 * k / 12) for k in range(13)]
        for side in (-1, 1):
            xx = gx + side * 0.003
            for t0, t1 in zip(th, th[1:]):
                q = [dc + Vector((xx, -r * math.sin(t), r * math.cos(t))) for t, r in
                     ((t0, R), (t1, R), (t1, R + 0.035), (t0, R + 0.035))]
                m.flat(q, "metal", toward=dc + Vector((side * 1.0, 0, 0)))
    m.finish([m_op])
    # elevator trim wheel: knurled disc on the left of the drum, rotating about the lateral axis
    c = dc + Vector((-0.115, 0, 0))
    m = Mesh("trim_wheel")
    m.tube([c + Vector((-0.011, 0, 0)), c + Vector((0.011, 0, 0))], 0.155, "metal", n=32)
    for k in range(24):                                  # finger grips on the rim
        t = 2 * math.pi * k / 24
        m.box(c + Vector((0, 0.158 * math.cos(t), 0.158 * math.sin(t))), (0.024, 0.008, 0.008), "black")
    obj = m.finish([m_op])
    e = empty("anim_trim_wheel", c)
    EX.animate(e, "sim/cockpit2/controls/elevator_trim", [(-1, -200), (1, 200)], (1, 0, 0))
    EX.attach(obj, e)
    for tag, dy, cmd, tip in (("dn", 0.05, "sim/flight_controls/pitch_trim_down", "Trim: nose down"),
                              ("up", -0.05, "sim/flight_controls/pitch_trim_up", "Trim: nose up")):
        hit(f"hit_trim_{tag}", c + Vector((0, dy, 0.13)), (0.05, 0.09, 0.07), "command",
            "down" if tag == "dn" else "up", tip, command=cmd)
    # flap / gear levers pivot at the drum centre and run in the guide plates
    for name, x, path, keys in (("flap", 0.03, "sim/cockpit2/controls/flap_ratio", [(0, -25), (1, 25)]),
                                ("gear", -0.03, "sim/cockpit2/controls/gear_handle_down", [(0, 25), (1, -15)])):
        pivot = dc + Vector((x, 0, 0))
        off = Vector((0, 0, 0.245))
        m = Mesh(f"lever_{name}")
        m.tube([pivot + off * 0.55, pivot + off], 0.007, "tube", n=6)
        m.sphere(pivot + off, 0.016, "black" if name == "gear" else "wood", n=8)
        obj = m.finish([m_op])
        e = empty(f"anim_lever_{name}", pivot)
        EX.animate(e, path, keys, (1, 0, 0))
        EX.attach(obj, e)
        ks = [pivot + Matrix.Rotation(math.radians(a), 3, "X") @ off for _, a in keys]
        lo, hi = min(k.y for k in ks) - 0.03, max(k.y for k in ks) + 0.03
        zc = sum(k.z for k in ks) / 2
        if name == "flap":                    # lever aft = flaps down
            mid = (lo + hi) / 2
            hit("hit_flap_down", Vector((x, (lo + mid) / 2, zc)), (0.05, mid - lo, 0.08), "command", "down",
                "LASKUSIIVEKKEET: extend flaps", command="sim/flight_controls/flaps_down")
            hit("hit_flap_up", Vector((x, (mid + hi) / 2, zc)), (0.05, hi - mid, 0.08), "command", "up",
                "LASKUSIIVEKKEET: retract flaps", command="sim/flight_controls/flaps_up")
        else:
            hit("hit_gear", Vector((x, (lo + hi) / 2, zc)), (0.05, hi - lo, 0.08), "command", "hand",
                "LASKUTELINE: landing gear up/down", command="sim/flight_controls/landing_gear_toggle")


# =========================================================================== materials / export / preview
MATS = {}


def materials():
    img = bpy.data.images.load(str(EX.AIRCRAFT / "safir_cockpit.png"))
    for key, name, cut in (("op", "ck_opaque", False), ("cut", "ck_cutout", True)):
        m = bpy.data.materials.new(name)
        m.use_nodes = True
        nt = m.node_tree
        tex = nt.nodes.new("ShaderNodeTexImage")
        tex.image = img
        tex.interpolation = "Closest"
        bsdf = nt.nodes["Principled BSDF"]
        nt.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
        if cut:
            nt.links.new(tex.outputs["Alpha"], bsdf.inputs["Alpha"])
            m.xplane.blend_v1000 = "off"
            m.xplane.blendRatio = 0.5
        MATS[key] = m
    hit = bpy.data.materials.new("ck_hit")
    hit.xplane.draw = False                      # ATTR_draw_disable: invisible, still clickable
    MATS["hit"] = hit
    return MATS["op"], MATS["cut"]


def export():
    for name, layer_name, etype in ((COLL, "objects/safir_interior", "aircraft"),
                                    (HITS, "Saab 91D Safir_cockpit", "cockpit")):
        coll = bpy.data.collections[name]
        coll.xplane.is_exportable_collection = True
        layer = coll.xplane.layer
        layer.name = layer_name
        layer.export_type = etype
        layer.texture = "safir_cockpit.png"            # exporter adds "../" for the objects/ subfolder
        layer.texture_normal = layer.texture.replace(".png", "_NML.png")
        layer.normal_metalness = True
    bpy.ops.wm.save_as_mainfile(filepath=str(EX.OUT / "safir_cockpit.blend"))
    bpy.ops.export.xplane_obj(filepath=str(EX.AIRCRAFT / "x.obj"))
    print("exported", EX.AIRCRAFT / "objects/safir_interior.obj", "and", EX.AIRCRAFT / "Saab 91D Safir_cockpit.obj")


def render_pilot_view():
    scn = bpy.context.scene
    scn.render.engine = "BLENDER_WORKBENCH"
    scn.display.shading.light = "FLAT"
    scn.display.shading.color_type = "TEXTURE"
    scn.render.resolution_x, scn.render.resolution_y = 1600, 1000
    cam = bpy.data.objects.new("pilot_cam", bpy.data.cameras.new("pilot_cam"))
    scn.collection.objects.link(cam)
    cam.data.lens = 22
    cam.location = EYE
    target = Vector((-0.12, PY, 0.02))
    cam.rotation_euler = (target - EYE).to_track_quat("-Z", "Z").to_euler()
    scn.camera = cam
    scn.render.filepath = str(EX.OUT / "cockpit_pilot_view.png")
    bpy.ops.render.render(write_still=True)


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    import addon_utils
    addon_utils.enable("io_xplane2blender", default_set=False)
    m_op, m_cut = materials()
    shell(m_op)
    panel(m_op, m_cut)
    seats(m_op)
    sticks(m_op)
    pedals(m_op)
    quadrant(m_op)
    EX.OUT.mkdir(exist_ok=True)
    if "--render" in ARGS:
        render_pilot_view()
    if "--export" in ARGS:
        export()


if __name__ == "__main__":
    main()
