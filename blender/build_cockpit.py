"""Build the Saab 91D Safir 3D cockpit (Finnish Air Force panel, ref. SF-8 photos) and export it.

Run:  /Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup \
          --python blender/build_cockpit.py -- [--render] [--export]
Frame and origin as the exterior (Blender X right, Y forward, Z up; metres; origin = datum on the thrust line).
Gauge layout / dataref keys come from tools/cockpit_spec.py; textures from tools/make_cockpit_tex.py.
"""
from __future__ import annotations

import math
import sys
from contextlib import contextmanager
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
CABIN = "Cabin"           # static flat-coloured surfaces, own UV layout + painted texture -> objects/safir_cabin.obj
# palette colours that get the painted cabin texture (the rest - gauges, needles, lamps, plates - keep the atlas)
CABIN_COLOURS = ["panel_grey", "panel_dark", "glareshield", "wall", "floor", "seat", "belt", "metal", "tube",
                 "roof", "frame", "console", "black", "bezel", "placard", "backboard", "lower_panel", "cover"]
PY = -S.PANEL_STA / 1000.0
EYE = Vector((-0.30, -2.430, 0.40))   # pilot eye (also written to the .acf)
INSIDE = Vector((0.0, -2.6, 0.05))    # reference point inside the cabin
STICK_STA, FLOOR_Z = 2000.0, -0.52


DOFF = 0.0          # depth of the current instrument plane (see depth())


def P(x, z, d=0.0):
    """Panel coordinates -> world. d = metres in front of the panel (towards the pilot), plus DOFF."""
    return Vector((x, PY - d - DOFF, z))


@contextmanager
def depth(d):
    """Build on an instrument plane d metres in front of PANEL_STA (the panel sections sit at different depths)."""
    global DOFF
    old, DOFF = DOFF, d
    try:
        yield
    finally:
        DOFF = old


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

    def face(self, pts, uvs, toward=None, away=None, mat=0, smooth=False):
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
        f.smooth = smooth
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


def rounded4(x0, z0, x1, z1, radii, n=10):
    """CCW outline (x, z) of a rectangle with per-corner radii (bottom-right, top-right, top-left, bottom-left)."""
    rbr, rtr, rtl, rbl = radii
    pts = []
    for cx, cz, r, a0 in ((x1 - rbr, z0 + rbr, rbr, -90), (x1 - rtr, z1 - rtr, rtr, 0),
                          (x0 + rtl, z1 - rtl, rtl, 90), (x0 + rbl, z0 + rbl, rbl, 180)):
        k = max(2, int(round(n * r / 0.05)) + 2)
        for i in range(k + 1):
            a = math.radians(a0 + 90 * i / k)
            pts.append((cx + r * math.cos(a), cz + r * math.sin(a)))
    return pts


def circle(x, z, r, n=48):
    return [(x + r * math.cos(2 * math.pi * i / n), z + r * math.sin(2 * math.pi * i / n)) for i in range(n)]


def stadium(x, z, hw, hh, n=12):
    """CCW oval with straight top / bottom (the twin fuel gauges' bezel)."""
    pts = [(x + hw - hh + hh * math.cos(math.radians(a)), z + hh * math.sin(math.radians(a)))
           for a in [-90 + 180 * i / n for i in range(n + 1)]]
    return pts + [(x - hw + hh + hh * math.cos(math.radians(a)), z + hh * math.sin(math.radians(a)))
                  for a in [90 + 180 * i / n for i in range(n + 1)]]


def offset_loop(pts, dist):
    """Offset a CCW loop inwards by dist (negative: outwards), mitred corners."""
    out, n = [], len(pts)
    for i in range(n):
        (ax, az), (bx, bz), (cx, cz) = pts[i - 1], pts[i], pts[(i + 1) % n]
        l0, l1 = math.hypot(bx - ax, bz - az), math.hypot(cx - bx, cz - bz)
        n0 = (-(bz - az) / l0, (bx - ax) / l0)
        n1 = (-(cz - bz) / l1, (cx - bx) / l1)
        mx, mz = n0[0] + n1[0], n0[1] + n1[1]
        lm = math.hypot(mx, mz)
        mx, mz = mx / lm, mz / lm
        k = dist / max(0.35, mx * n0[0] + mz * n0[1])
        out.append((bx + mx * k, bz + mz * k))
    return out


def inside(x, z, loop):
    c = False
    for (ax, az), (bx, bz) in zip(loop, loop[1:] + loop[:1]):
        if (az > z) != (bz > z) and x < ax + (bx - ax) * (z - az) / (bz - az):
            c = not c
    return c


def fill_with_holes(outer, holes):
    """Triangles [(x, z) x 3] covering outer minus the holes, sharing the loops' vertices (no T-junctions)."""
    tmp = bmesh.new()
    for loop in [outer] + list(holes):
        vs = [tmp.verts.new((px, 0.0, pz)) for px, pz in loop]
        for a, b in zip(vs, vs[1:] + vs[:1]):
            tmp.edges.new((a, b))
    bmesh.ops.triangle_fill(tmp, use_beauty=True, use_dissolve=False, edges=tmp.edges[:])
    tris = []
    for f in tmp.faces:
        pts = [(v.co.x, v.co.z) for v in f.verts]
        cx, cz = sum(q[0] for q in pts) / len(pts), sum(q[1] for q in pts) / len(pts)
        if inside(cx, cz, outer) and not any(inside(cx, cz, h) for h in holes):
            tris.append(pts)
    tmp.free()
    return tris


def flat_loop(m: Mesh, loop, d, colour, toward=None):
    """A flat (possibly concave) polygon in a panel plane, triangulated."""
    for tri in fill_with_holes(loop, []):
        m.flat([P(x, z, d) for x, z in tri], colour, toward=toward or P(tri[0][0], tri[0][1], d + 1.0))


def rounded_band(m: Mesh, rows, colour, away):
    """Quads between successive closed loops of world points (smooth-shaded)."""
    for a, b in zip(rows, rows[1:]):
        n = len(a)
        for i in range(n):
            m.flat([a[i], a[(i + 1) % n], b[(i + 1) % n], b[i]], colour, away=away, smooth=True)


def raised_panel(m: Mesh, spec, holes=(), bosses=()):
    """A panel section standing proud of what is behind it (photo SF-8): flat face at spec d with a rounded front
    edge, side walls back to spec back. holes = [(loop, d_bottom, bottom colour or None, lip radius)]: openings
    with a rounded lip (instruments sit at their bottom); bosses = [(x, z, r)]: soft domes on the face."""
    x0, z0, x1, z1 = spec["box"]
    df, db, re, col = spec["d"], spec["back"], spec["edge"], spec["colour"]
    out = rounded4(x0, z0, x1, z1, spec["radii"])
    centre = P((x0 + x1) / 2, (z0 + z1) / 2, (df + db) / 2)
    nb = 4 if re >= 0.006 else 2
    rows = [[P(x, z, df - re * (1 - math.cos(t))) for x, z in offset_loop(out, re * (1 - math.sin(t)))]
            for t in (math.pi / 2 * k / nb for k in range(nb + 1))]
    rows.append([P(x, z, db) for x, z in out])
    rounded_band(m, rows, col, centre)
    openings = []
    for loop, dbot, bcol, lip in holes:
        hx, hz = sum(q[0] for q in loop) / len(loop), sum(q[1] for q in loop) / len(loop)
        hr = [[P(x, z, df - lip * (1 - math.cos(t))) for x, z in offset_loop(loop, -lip * (1 - math.sin(t)))]
              for t in (math.pi / 4 * k for k in range(3))]
        hr.append([P(x, z, dbot) for x, z in loop])
        axis = P(hx, hz, (df + dbot) / 2)
        for a, b in zip(hr, hr[1:]):
            n = len(a)
            for i in range(n):
                m.flat([a[i], a[(i + 1) % n], b[(i + 1) % n], b[i]], col, toward=axis, smooth=True)
        if bcol:
            flat_loop(m, loop, dbot, bcol)
        openings.append(offset_loop(loop, -lip))
    domes = []
    for bx, bz, br in bosses:
        base = circle(bx, bz, br, 24)
        domes.append(base)
        hb, nr = 0.32 * br, 4
        rings = [[P(x, z, df + hb * (1 - math.cos(math.pi * k / nr)) / 2)
                  for x, z in circle(bx, bz, br * (1 - k / nr), 24)] for k in range(nr)]
        rounded_band(m, rings, col, P(bx, bz, df - br))
        top, apex = rings[-1], P(bx, bz, df + hb)
        for i in range(24):
            m.flat([top[i], top[(i + 1) % 24], apex], col, away=P(bx, bz, df - br), smooth=True)
    face = offset_loop(out, re)
    for tri in fill_with_holes(face, openings + domes):
        m.flat([P(x, z, df) for x, z in tri], col, toward=P(tri[0][0], tri[0][1], df + 1.0))


def wall_x(sta, z):
    """Half-width (m) available at station sta (mm), height z, inside the cabin lining."""
    return inner_x(sta, z) - 0.002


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
    m.flat([P(-0.52, -0.27, S.D_LOWER), P(0.52, -0.27, S.D_LOWER), Vector((0.50, y0, FLOOR_Z)),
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
def walled_outline(sta, z_bot, top, n=24):
    """CCW outline spanning the cabin at station sta (mm): bottom edge z_bot, top edge z = top(x), sides on the lining."""
    X = 0.5
    for _ in range(30):
        X = wall_x(sta, top(X))
    ztop = top(X)
    right = [(wall_x(sta, z_bot + (ztop - z_bot) * i / n), z_bot + (ztop - z_bot) * i / n) for i in range(n)]
    upper = [(X - 2 * X * i / (2 * n), top(X - 2 * X * i / (2 * n))) for i in range(2 * n + 1)]
    left = [(-x, z) for x, z in reversed(right)]
    return right + upper + left, X


def backboard(m: Mesh):
    """Black backboard the panel sections are mounted on, the rolled lip of the coaming along its top and the
    glare shield running forward to the windshield base."""
    sta = S.PANEL_STA + 1000 * S.D_BACK                 # d < 0 is forward of the panel plane
    loop, X = walled_outline(sta, -0.27, S.backboard_top)
    flat_loop(m, loop, S.D_BACK, "backboard")
    rl, na = 0.013, 6
    xs = [-X + 2 * X * i / 40 for i in range(41)]
    prof = [math.radians(-90 + 180 * k / na) for k in range(na + 1)]
    grid = [[P(x, S.backboard_top(x) - rl + rl * math.sin(a), S.D_BACK + rl * math.cos(a)) for a in prof] for x in xs]
    for i in range(len(xs) - 1):
        xm = (xs[i] + xs[i + 1]) / 2
        ax = P(xm, S.backboard_top(xm) - rl, S.D_BACK - 0.01)
        for k in range(na):
            m.flat([grid[i][k], grid[i + 1][k], grid[i + 1][k + 1], grid[i][k + 1]], "glareshield", away=ax, smooth=True)
    y_ws = EX.Y(1530)
    XF = 0.5                                                 # forward edge: inside the skin at the windshield base
    for _ in range(30):
        XF = inner_x(1530, 0.33 - 0.25 * XF * XF) - 0.004
    for xa, xb in zip(xs, xs[1:]):
        fa, fb = xa * XF / X, xb * XF / X
        m.flat([P(xa, S.backboard_top(xa), S.D_BACK), P(xb, S.backboard_top(xb), S.D_BACK),
                Vector((fb, y_ws, 0.33 - 0.25 * fb * fb)), Vector((fa, y_ws, 0.33 - 0.25 * fa * fa))], "glareshield",
               toward=Vector((0, PY - 0.5, 0.8)))
    # light-grey lower panel sheet, its top edge hidden behind the flight panels / switch box
    sta_l = S.PANEL_STA + 1000 * S.D_LOWER
    zt = -0.004
    loop, XL = walled_outline(sta_l, -0.27, lambda x: zt)
    flat_loop(m, loop, S.D_LOWER, "lower_panel")
    m.flat([P(-XL, zt, S.D_LOWER), P(XL, zt, S.D_LOWER), P(XL, zt, S.D_BACK), P(-XL, zt, S.D_BACK)], "lower_panel",
           toward=P(0, 1.0, 0))


def mag_compass(m: Mesh):
    """Magnetic compass on the coaming: black housing, window in its aft face, a drum card behind it turned by the
    magnetic heading (rotating +H about the vertical keeps it fixed in space; the card is lettered for that)."""
    mc = S.MAG_COMPASS
    x, z, r, h = mc["x"], mc["z"], mc["r"], mc["h"]
    da, df = mc["box_d"][1], mc["box_d"][0]               # aft face, front face (panel depths)
    z0, z1 = mc["box_z"]
    hw = mc["box_hw"]
    wx, wz = mc["window"]
    outer = [(x - hw, z0), (x + hw, z0), (x + hw, z1), (x - hw, z1)]
    win = [(x - wx, z - wz), (x + wx, z - wz), (x + wx, z + wz), (x - wx, z + wz)]
    for tri in fill_with_holes(outer, [win]):
        m.flat([P(px, pz, da) for px, pz in tri], "black", toward=P(x, z, da + 1))
    centre = P(x, (z0 + z1) / 2, (da + df) / 2)
    for q in ([(x - hw, z1, da), (x + hw, z1, da), (x + hw, z1, df), (x - hw, z1, df)],          # top
              [(x - hw, z0, da), (x - hw, z1, da), (x - hw, z1, df), (x - hw, z0, df)],          # sides
              [(x + hw, z0, da), (x + hw, z1, da), (x + hw, z1, df), (x + hw, z0, df)],
              [(x - hw, z0, df), (x + hw, z0, df), (x + hw, z1, df), (x - hw, z1, df)]):         # front
        m.flat([P(*v) for v in q], "black", away=centre)
    for (ax, az), (bx, bz) in zip(win, win[1:] + win[:1]):                                     # window reveal
        m.flat([P(ax, az, da), P(bx, bz, da), P(bx, bz, da - 0.005), P(ax, az, da - 0.005)], "black",
               toward=P(x, z, da - 0.0025))
    m.flat([P(x - hw + 0.002, z0 + 0.002, df + 0.002), P(x + hw - 0.002, z0 + 0.002, df + 0.002),
            P(x + hw - 0.002, z1 - 0.002, df + 0.002), P(x - hw + 0.002, z1 - 0.002, df + 0.002)], "black",
           toward=P(x, z, da))                                                                  # dark inside
    segment(m, x, z, (0, -wz), (0, wz), 0.0012, da - 0.0055, "lubber")
    # drum card (cockpit atlas), rotating about the vertical axis
    u0, v0, u1, v1 = S.cell_uv(mc["cell"])
    vh = (v1 - v0) * h / (2 * math.pi * r)
    dm = Mesh("mag_compass_card")
    n = 48
    cy = PY - mc["d"]
    for k in range(n):
        t0, t1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        pa = [Vector((x - r * math.sin(t), cy - r * math.cos(t), zz)) for t, zz in
              ((t0, z - h / 2), (t1, z - h / 2), (t1, z + h / 2), (t0, z + h / 2))]
        ua, ub = u0 + (u1 - u0) * (1 - k / n), u0 + (u1 - u0) * (1 - (k + 1) / n)
        dm.face(pa, [(ua, v1 - vh), (ub, v1 - vh), (ub, v1), (ua, v1)], away=Vector((x, cy, z)))
    card = dm.finish([MATS["op"]])
    e = empty("anim_mag_compass", Vector((x, cy, z)))
    EX.animate(e, "sim/cockpit2/gauges/indicators/compass_heading_deg_mag", [(0, 0), (360, 360)], (0, 0, 1))
    EX.attach(card, e)


def panel_holes(name):
    """Openings in a raised panel: one per instrument inside its box (+ the fuel gauges' oval, knob recesses)."""
    spec = S.PANELS[name]
    holes = []
    for g in S.GAUGES:
        if g.get("bezel", True) and S.panel_of(*g["pos"]) == name:
            gd = g.get("d", 0.0)
            holes.append((circle(*g["pos"], S.hole_radius(g)), gd + 0.0045, None, 0.003))
    if name == "engine":
        fo = S.FUEL_OVAL
        holes.append((stadium(*fo["pos"], fo["hw"] - 0.001, fo["hh"] - 0.001), S.D_ENGINE + 0.0025, None, 0.003))
    for x, z, r in spec.get("recesses", ()):
        holes.append((circle(x, z, r, 24), spec["d"] - 0.009, "black", 0.002))
    return holes


def panel(m_op, m_cut):
    m = Mesh("panel")
    backboard(m)
    for name, spec in S.PANELS.items():
        raised_panel(m, spec, panel_holes(name), spec.get("bosses", ()))
    for pid, cell, (x, z), (w, h), d in S.PLATES:
        u0, v0, u1, v1 = S.cell_uv(cell)
        cut = pid in S.CUTOUT_PLATES
        rect(m, x - w / 2, z - h / 2, x + w / 2, z + h / 2, d, uv=(u0, v1 - (v1 - v0) * h / w, u1, v1),
             mat=1 if cut else 0)
    # ADF box: black radio face standing out of the radio sub-panel (its plate texture sits on it)
    ax, az = next(c for pid, _, c, _, _ in S.PLATES if pid == "adf_box")
    aw, ah = next(wh for pid, _, _, wh, _ in S.PLATES if pid == "adf_box")
    m.box(P(ax, az, (S.PANELS["radio"]["d"] + 0.001) / 2), (aw + 0.006, -S.PANELS["radio"]["d"] + 0.001, ah + 0.006),
          "black")
    # oval bezel shared by the twin fuel gauges (BENS. / LITR. text plates sit on it)
    fo = S.FUEL_OVAL
    with depth(S.D_ENGINE):
        flat_loop(m, stadium(*fo["pos"], fo["hw"], fo["hh"]), 0.0012, "bezel")
    # engine panel: LENTOVALOT selector (chrome ring, black knob), PA-PAINE PIENI warning lamp
    with depth(S.D_ENGINE + S.FACE):
        ring(m, 0.0, 0.251, 0.0075, 0.011, 0.002, "tube", n=20)
        m.tube([P(0.0, 0.251, 0.0), P(0.0, 0.251, 0.009)], 0.0072, "black", n=14)
        m.flat(disc_pts(0.0, 0.251, 0.0072, 0.009, n=14), "black", toward=P(0.0, 0.251, 1.0))
        ring(m, -0.004, 0.170, 0.0045, 0.0065, 0.002, "tube", n=16)
        m.sphere(P(-0.004, 0.170, 0.003), 0.0045, "lamp_red", n=8)
    # landing gear lamp unit ("LASKUTELINE LUKITTU ALAS") on the backboard between the left flight / engine panels
    gx = -0.146
    m.box(P(gx, 0.278, (S.D_BACK + 0.002) / 2), (0.019, 0.002 - S.D_BACK, 0.054), "black")
    for z in (0.264, 0.292):
        ring(m, gx, z, 0.0042, 0.0072, 0.0025, "tube", n=16)
        m.sphere(P(gx, z, 0.0030), 0.0042, "lamp_green", n=8)
    mag_compass(m)
    # big chrome dome screws (photo SF-8) are modelled; the small ones are painted (tools/paint_cabin.py)
    for x, z, d, rad, kind in S.SCREWS:
        if kind != "chrome":
            continue
        rings = [[P(px, pz, d + 0.45 * rad * math.sin(a)) for px, pz in circle(x, z, rad * math.cos(a), 12)]
                 for a in (0.0, 0.6, 1.1)]
        rounded_band(m, rings, "tube", P(x, z, d - rad))
        top = P(x, z, d + 0.45 * rad)
        for i in range(12):
            m.flat([rings[-1][i], rings[-1][(i + 1) % 12], top], "tube", away=P(x, z, d - rad), smooth=True)
    # instrument knobs on the flight panels: altimeter setting (below), gyrosyn set (below left)
    for side in ("L", "R"):
        for gid, dx, dz in (("alt", 0.0, -1.30), ("dg", -1.0, -0.95)):
            g = next(q for q in S.GAUGES if q["id"] == f"{gid}_{side}")
            kx, kz = g["pos"][0] + dx * g["r"], g["pos"][1] + dz * g["r"]
            m.tube([P(kx, kz, S.FACE), P(kx, kz, S.FACE + 0.011)], 0.0055, "black", n=12)
            m.flat(disc_pts(kx, kz, 0.0055, S.FACE + 0.011, n=12), "black", toward=P(kx, kz, 1.0))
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
        with depth(g.get("d", 0.0)):          # engine panel / radio compass instruments sit further back
            gauge(g, m_op, m_cut)


def gauge(g, m_op, m_cut):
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


def pull_knob(name, x, z, path, tooltip, colour="white", travel=0.022, r=0.010):
    base = P(x, z, 0.002)
    m = Mesh(name)
    m.tube([base, base + Vector((0, -0.018 - r * 0.4, 0))], 0.0035 * r / 0.010, "metal", n=8)
    m.sphere(base + Vector((0, -0.018 - r, 0)), r, colour, n=10)
    obj = m.finish([MATS["op"]])
    e = empty(f"anim_{name}", base)
    if path:
        animate_trans(e, path, S.clamp([(0, (0, 0, 0)), (1, (0, -travel, 0))]))
        hit(f"hit_{name}", base + Vector((0, -0.030, 0)), (0.026, 0.040, 0.026), "toggle", "hand", tooltip,
            v_on=1.0, v_off=0.0, dataref1=path)
    EX.attach(obj, e)


def cage_knob(name, x, z, gyro, command, tooltip, travel=0.012):
    """Artificial-horizon caging knob (below right of each horizon, photo SF-8): click to cage / uncage
    the vacuum gyro - re-erects it after aerobatics. Pulled out while caged."""
    base = P(x, z, 0.002)
    m = Mesh(name)
    m.tube([base, base + Vector((0, -0.010, 0))], 0.0030, "metal", n=8)
    m.tube([base + Vector((0, -0.010, 0)), base + Vector((0, -0.022, 0))], 0.0085, "black", n=14)
    m.flat([v + Vector((0, -0.022, 0)) for v in disc_pts(x, z, 0.0085, 0.002, n=14)], "black", toward=EYE)
    obj = m.finish([MATS["op"]])
    e = empty(f"anim_{name}", base)
    animate_trans(e, f"sim/cockpit/gyros/gyr_cage_ratio[{gyro}]", S.clamp([(0, (0, 0, 0)), (1, (0, -travel, 0))]))
    EX.attach(obj, e)
    hit(f"hit_{name}", base + Vector((0, -0.016, 0)), (0.024, 0.030, 0.024), "command", "hand", tooltip,
        command=command)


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
    # caging knobs of the two artificial horizons (gyro enum: vac1 = 4, vac2 = 5)
    for side, gyro, cmd in (("L", 4, "sim/instruments/ah_cage"), ("R", 5, "sim/instruments/ah_cage_copilot")):
        ai = next(g for g in S.GAUGES if g["id"] == f"ai_{side}")
        x, z = ai["pos"]
        cage_knob(f"ai_cage_{side}", x + 0.050, z - 0.068, gyro, cmd,
                  "Horizon caging knob - click to cage / uncage (re-erects the gyro after aerobatics)")
    # switch row: columns of the plate on the switch box (between its ON and EI rows)
    (px, pz), (pw, ph) = next((c, wh) for pid, _, c, wh, _ in S.PLATES if pid == "switch_panel")
    for col, path, tip in SWITCH_ROW:
        x = px - pw / 2 * 0.92 + pw * 0.92 * (col + 0.5) / 13
        toggle_lever(f"sw_{col:02d}", x, pz - 0.30 * ph / 2, path, tip, length=0.014)
    # ignition panel: magnetos 0-M1-M2-M1+M2, TASAVIRTA (DC master), KAYNNISTYS (starter)
    iz = next(c for pid, _, c, _, _ in S.PLATES if pid == "ign_panel")[1] - 0.002
    mx, mz = -0.040, iz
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
    toggle_lever("sw_tasavirta", 0.012, iz, "sim/cockpit2/switches/avionics_power_on", "TASAVIRTA - DC power")
    sx, sz = 0.058, iz
    m = Mesh("starter_button")
    m.tube([P(sx, sz, 0.002), P(sx, sz, 0.010)], 0.009, "black", n=14)
    m.flat(disc_pts(sx, sz, 0.009, 0.010, n=14), "black", toward=EYE)
    ring(m, sx, sz, 0.0092, 0.0125, 0.0025, "tube", n=20)
    m.finish([MATS["op"]])
    hit("hit_starter", P(sx, sz, 0.008), (0.024, 0.020, 0.024), "command", "button",
        "KAYNNISTYS - starter (hold)", command="sim/starters/engage_starter_1")
    # pull knobs on the black brake box: parking brake (small, under its heading), cabin heat (static) and
    # windshield heat (white, along the bottom edge)
    (bx, bz), (bw, bh) = next((c, wh) for pid, _, c, wh, _ in S.PLATES if pid == "brake_placard")
    pull_knob("park_brake", bx, bz + 0.36 * bh / 2, "sim/cockpit2/controls/parking_brake_ratio",
              "PYSAKOINTIJARRU - parking brake", colour="black", r=0.0065, travel=0.018)
    hz = S.PANELS["brake_box"]["box"][1] + 0.014
    pull_knob("cabin_heat", bx - 0.48 * bw / 2, hz, None, "")
    pull_knob("ws_heat", bx + 0.48 * bw / 2, hz, "sim/cockpit2/ice/ice_window_heat_on", "TUULILASIN LAMMITYS - windshield heat")
    with depth(S.D_LOWER):           # carb heat and fuel selector sit on the lower panel, left of the throttle
        pull_knob("carb_heat", *S.CARB_KNOB, "sim/cockpit2/engine/actuators/carb_heat_ratio[0]",
                  "SUUTTIMEN IMUILMA - carburettor heat", colour="black")
        fuel_selector()


def fuel_selector():
    """POLTTOAINE: face + chicken-head pointer, four click zones."""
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
    # ---- engine quadrant on the lower panel (photo SF-8: a tall curved dark housing, KAASU = throttle, black
    # knobs - the throttle's a big crosswise cylinder)
    zp, dp, R, A = -0.270, -0.005, 0.150, 15          # lever pivot (z, d), housing radius, lever travel +-A deg
    x0, x1, zb = -0.192, -0.108, -0.262
    arc = [(dp + R * math.sin(math.radians(a)), zp + R * math.cos(math.radians(a))) for a in range(-12, 37, 4)]
    prof = [(S.D_LOWER, zb), (arc[-1][0], zb)] + arc[::-1] + [(S.D_LOWER, arc[0][1])]
    m = Mesh("pedestal")
    for x, side in ((x0, -1), (x1, 1)):
        m.flat([P(x, z, d) for d, z in prof], "panel_grey", toward=P(x + side, -0.2, 0.03))
    pc = P(0.5 * (x0 + x1), zp, dp)
    for (da, za), (db, zb_) in zip(prof[1:], prof[2:]):
        m.flat([P(x0, za, da), P(x1, za, da), P(x1, zb_, db), P(x0, zb_, db)], "panel_grey", away=pc)
    for lx in (-0.175, -0.150, -0.125):                         # lever slots along the arc
        for (da, za), (db, zb_) in zip(arc[1:-2], arc[2:-1]):
            m.flat([P(lx - 0.003, za, da + 0.0006), P(lx + 0.003, za, da + 0.0006),
                    P(lx + 0.003, zb_, db + 0.0006), P(lx - 0.003, zb_, db + 0.0006)], "black", away=pc)
    m.finish([m_op])
    levers = [("throttle", -0.175, "sim/cockpit2/engine/actuators/throttle_ratio_all", 0.011, 0.034),
              ("prop", -0.150, "sim/cockpit2/engine/actuators/prop_ratio_all", 0.0075, 0.018),
              ("mixture", -0.125, "sim/cockpit2/engine/actuators/mixture_ratio_all", 0.0075, 0.018)]
    off = Matrix.Rotation(math.radians(12), 3, "X") @ Vector((0, 0, 0.170))      # leans 12 deg aft at mid travel
    for name, x, path, kr, kl in levers:
        pivot = P(x, zp, dp)
        m = Mesh(f"lever_{name}")
        top = pivot + off
        m.tube([pivot, top], 0.004, "metal", n=6)
        c = top + off.normalized() * kr * 0.8
        ends = [c + Vector((-kl / 2, 0, 0)), c + Vector((kl / 2, 0, 0))]
        m.tube(ends, kr, "black", n=14)
        for e_, sgn in zip(ends, (-1, 1)):
            ring_ = [e_ + Vector((0, kr * math.cos(2 * math.pi * i / 14), kr * math.sin(2 * math.pi * i / 14)))
                     for i in range(14)]
            m.flat(ring_, "black", toward=e_ + Vector((sgn, 0, 0)))
        obj = m.finish([m_op])
        e = empty(f"anim_lever_{name}", pivot)
        EX.animate(e, path, [(0, A), (1, -A)], (1, 0, 0))
        EX.attach(obj, e)
        k0 = pivot + Matrix.Rotation(math.radians(A), 3, "X") @ off         # knob at 0
        k1 = pivot + Matrix.Rotation(math.radians(-A), 3, "X") @ off        # knob at 1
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


def split_cabin():
    """Move every static face drawn in a CABIN_COLOURS swatch into one object 'cabin' (collection Cabin) with a
    material per colour, so it can get its own UV layout and a painted texture (tools/paint_cabin.py).
    Animated parts (levers, sticks, knobs) stay in the atlas: their faces keep the flat palette colours."""
    key = lambda u, v: (round(u * 4096), round(v * 4096))
    swatch = {key(*pal(c)): c for c in CABIN_COLOURS}
    mats = {}
    for c in CABIN_COLOURS:
        m = bpy.data.materials.new(f"cab_{c}")
        m.use_nodes = True
        m.diffuse_color = (*[(v / 255) ** 2.2 for v in S.PALETTE[c][1]], 1.0)     # preview renders only
        mats[c] = m
    pieces = []
    for obj in list(EX.collection(COLL).objects):
        if obj.type != "MESH" or obj.parent is not None:
            continue
        me = obj.data
        uv = me.uv_layers.active.data
        sel = {}
        for poly in me.polygons:
            ks = {key(*uv[li].uv) for li in poly.loop_indices}
            if len(ks) == 1 and next(iter(ks)) in swatch:
                sel[poly.index] = swatch[next(iter(ks))]
        if not sel:
            continue
        piece = obj.copy()
        piece.data = me.copy()
        piece.name = obj.name + "__cabin"
        EX.collection(CABIN).objects.link(piece)
        used = sorted(set(sel.values()))
        piece.data.materials.clear()
        for c in used:
            piece.data.materials.append(mats[c])
        for target, keep in ((piece, True), (obj, False)):
            bm = bmesh.new()
            bm.from_mesh(target.data)
            bm.faces.ensure_lookup_table()
            for f in bm.faces:
                if keep and f.index in sel:
                    f.material_index = used.index(sel[f.index])
            doomed = [f for f in bm.faces if (f.index in sel) != keep]
            bmesh.ops.delete(bm, geom=doomed, context="FACES")
            bm.to_mesh(target.data)
            bm.free()
        if not obj.data.polygons:
            bpy.data.objects.remove(obj)
        pieces.append(piece)
    bpy.context.view_layer.update()
    for o in bpy.context.scene.objects:
        o.select_set(o in pieces)
    bpy.context.view_layer.objects.active = pieces[0]
    bpy.ops.object.join()
    cabin = bpy.context.view_layer.objects.active
    cabin.name = "cabin"
    return cabin


def unwrap_cabin(cabin):
    # the Mesh helper never shares vertices: weld coincident ones so walls / boxes unwrap as connected surfaces
    bm = bmesh.new()
    bm.from_mesh(cabin.data)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-4)
    bm.to_mesh(cabin.data)
    bm.free()
    bpy.context.view_layer.update()
    for o in bpy.context.scene.objects:
        o.select_set(o == cabin)
    bpy.context.view_layer.objects.active = cabin
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.uv.smart_project(angle_limit=math.radians(50), island_margin=0.002, area_weight=0.0,
                             correct_aspect=True, scale_to_bounds=False)
    bpy.ops.uv.pack_islands(rotate=True, margin=0.002)
    bpy.ops.object.mode_set(mode="OBJECT")


def bake_cabin_ao(cabin, path: Path, size=2048, samples=96, distance=0.35):
    """Ambient occlusion of the cabin surfaces, everything visible in the cockpit as occluders (click boxes off)."""
    scn = bpy.context.scene
    scn.render.engine = "CYCLES"
    try:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = "METAL"
        prefs.get_devices()
        for d in prefs.devices:
            d.use = True
        scn.cycles.device = "GPU"
    except Exception as exc:
        print("AO bake on CPU:", exc)
    scn.cycles.samples = samples
    if scn.world is None:
        scn.world = bpy.data.worlds.new("World")
    scn.world.light_settings.distance = distance
    img = bpy.data.images.new("cabin_ao", size, size, alpha=False)
    for m in cabin.data.materials:
        node = m.node_tree.nodes.new("ShaderNodeTexImage")
        node.image = img
        m.node_tree.nodes.active = node
    for o in EX.collection(HITS).objects:
        o.hide_render = True
    bpy.context.view_layer.update()
    for o in bpy.context.scene.objects:
        o.select_set(o == cabin)
    bpy.context.view_layer.objects.active = cabin
    bpy.ops.object.bake(type="AO", margin=8, use_clear=True)
    img.filepath_raw = str(path)
    img.file_format = "PNG"
    img.save()
    for o in EX.collection(HITS).objects:
        o.hide_render = False
    print("baked cabin AO ->", path)


def dump_cabin(cabin, path: Path):
    """Per triangle: UVs, world position, normal, colour (material) -> tools/paint_cabin.py."""
    import numpy as np
    me = cabin.data
    me.calc_loop_triangles()
    uv = me.uv_layers.active.data
    mw = cabin.matrix_world
    nm = mw.to_3x3().inverted().transposed()
    cn = me.corner_normals
    mats = [m.name[4:] for m in me.materials]               # "cab_seat" -> "seat"
    uv_l, pos_l, nrm_l, mat_l = [], [], [], []
    for lt in me.loop_triangles:
        uv_l.append([tuple(uv[li].uv) for li in lt.loops])
        pos_l.append([tuple(mw @ me.vertices[v].co) for v in lt.vertices])
        nrm_l.append([tuple((nm @ cn[li].vector).normalized()) for li in lt.loops])
        mat_l.append(lt.material_index)
    np.savez_compressed(path, uv=np.array(uv_l, np.float32), pos=np.array(pos_l, np.float32),
                        nrm=np.array(nrm_l, np.float32), obj=np.zeros(len(uv_l), np.int16),
                        mat=np.array(mat_l, np.int16), names=np.array(["cabin"]), mats=np.array(mats))
    print("dumped", len(uv_l), "cabin triangles to", path)


def export():
    for name, layer_name, etype, tex in ((COLL, "objects/safir_interior", "aircraft", "safir_cockpit.png"),
                                         (CABIN, "objects/safir_cabin", "aircraft", "safir_cabin.png"),
                                         (HITS, "Saab 91D Safir_cockpit", "cockpit", "safir_cockpit.png")):
        coll = bpy.data.collections[name]
        coll.xplane.is_exportable_collection = True
        layer = coll.xplane.layer
        layer.name = layer_name
        layer.export_type = etype
        layer.texture = tex                             # exporter adds "../" for the objects/ subfolder
        layer.texture_normal = layer.texture.replace(".png", "_NML.png")
        layer.normal_metalness = True
    bpy.ops.wm.save_as_mainfile(filepath=str(EX.OUT / "safir_cockpit.blend"))
    bpy.ops.export.xplane_obj(filepath=str(EX.AIRCRAFT / "x.obj"))
    print("exported", EX.AIRCRAFT / "objects/safir_interior.obj", "safir_cabin.obj and", EX.AIRCRAFT / "Saab 91D Safir_cockpit.obj")


def arg(name, default):
    return ARGS[ARGS.index(name) + 1] if name in ARGS else default


def render_pilot_view():
    scn = bpy.context.scene
    for o in EX.collection(HITS).objects:          # click boxes are invisible in X-Plane
        o.hide_render = True
    scn.render.engine = "BLENDER_WORKBENCH"
    scn.display.shading.light = "STUDIO"
    scn.display.shading.color_type = "TEXTURE"
    scn.display.shading.show_shadows = True
    scn.display.shading.show_cavity = True
    scn.render.resolution_x, scn.render.resolution_y = 1600, 1000
    cam = bpy.data.objects.new("pilot_cam", bpy.data.cameras.new("pilot_cam"))
    scn.collection.objects.link(cam)
    cam.data.lens = float(arg("--lens", "22"))
    cam.location = Vector(map(float, arg("--cam", ",".join(map(str, EYE))).split(",")))
    target = Vector(map(float, arg("--look", f"-0.12,{PY},0.02").split(",")))
    cam.rotation_euler = (target - cam.location).to_track_quat("-Z", "Y").to_euler()
    scn.camera = cam
    scn.render.filepath = arg("--out", str(EX.OUT / "cockpit_pilot_view.png"))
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
    cabin = split_cabin()
    unwrap_cabin(cabin)
    if "--export" in ARGS:
        bake_cabin_ao(cabin, EX.OUT / "cabin_ao.png")
        dump_cabin(cabin, EX.OUT / "cabin_bake.npz")
    if "--render" in ARGS:
        render_pilot_view()
    if "--export" in ARGS:
        export()


if __name__ == "__main__":
    main()
