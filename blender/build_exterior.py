"""Build the Saab 91D Safir exterior in Blender from the three-view measurements (SPEC.md).

Run headless:
    /Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup \
        --python blender/build_exterior.py -- [--render]

Frame: Blender X = right, Y = forward, Z = up; metres. Origin = TCDS datum (Sta 0) on the thrust
line, i.e. the X-Plane reference point, so the exported OBJ needs no offset in the .acf.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix, Vector

HERE = Path(__file__).resolve().parent
AIRCRAFT = Path("/Users/mrauhala/X-Plane 12/Aircraft/Saab 91D Safir")
OUT = HERE / "out"
AF = json.loads((HERE / "data" / "airfoils.json").read_text())
ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []


def Y(sta_mm: float) -> float:
    """TCDS station (mm, aft positive) -> Blender Y (m, forward positive)."""
    return -sta_mm / 1000.0


# =========================================================================== shape data
# Fuselage: Sta mm, top z, bottom z, half-width, z of max width, exponent top, exponent bottom
FUSELAGE = [
    (250, 0.165, -0.150, 0.165, 0.00, 2.0, 2.0),    # cowl lip around spinner back-plate
    (300, 0.180, -0.300, 0.330, -0.04, 2.2, 2.2),
    (400, 0.195, -0.470, 0.420, -0.08, 2.4, 2.4),
    (550, 0.210, -0.580, 0.462, -0.10, 2.6, 2.4),
    (800, 0.240, -0.635, 0.488, -0.10, 2.7, 2.5),
    (1050, 0.270, -0.680, 0.505, -0.08, 2.7, 2.6),
    (1300, 0.300, -0.710, 0.530, -0.04, 2.7, 2.7),
    (1520, 0.330, -0.720, 0.568, 0.00, 2.7, 2.8),    # windshield base
    (1750, 0.520, -0.715, 0.605, 0.03, 2.2, 2.9),
    (1900, 0.640, -0.710, 0.620, 0.03, 2.1, 3.0),    # windshield top / roof front
    (2300, 0.665, -0.705, 0.625, 0.03, 2.1, 3.0),
    (2800, 0.672, -0.700, 0.622, 0.04, 2.1, 3.0),
    (3300, 0.670, -0.640, 0.610, 0.07, 2.1, 2.9),
    (3760, 0.655, -0.540, 0.540, 0.10, 2.1, 2.8),    # rear of cabin glazing
    (4200, 0.623, -0.460, 0.465, 0.10, 2.2, 2.7),
    (4700, 0.582, -0.375, 0.401, 0.08, 2.3, 2.6),
    (5200, 0.548, -0.290, 0.334, 0.08, 2.3, 2.5),
    (5700, 0.515, -0.205, 0.268, 0.08, 2.3, 2.4),
    (6200, 0.500, -0.120, 0.200, 0.10, 2.3, 2.3),
    (6600, 0.480, -0.050, 0.146, 0.12, 2.2, 2.2),
    (7000, 0.430, 0.020, 0.100, 0.17, 2.1, 2.1),
    (7400, 0.360, 0.090, 0.065, 0.20, 2.0, 2.0),
    (7700, 0.300, 0.150, 0.035, 0.22, 2.0, 2.0),
    (7780, 0.260, 0.190, 0.010, 0.22, 2.0, 2.0),    # tail cone end (rudder continues aft)
]
COWL_END = 1330       # orange cowling ends here (photos of OH-SFJ / SF-24)
CANOPY = dict(ws_base=1520, ws_top=1900, rear=3760, pillar=2840, pillar_w=60, frame=40,
              sill_front=0.06, sill_rear=0.15)   # from OH-SFP photo (AFM drawing: 0.08 / 0.24); rear windows shorter

WING = dict(root_le_sta=1947.0, c_root=1.814, c_tip=0.730, half_span=5.30, le_sweep=0.0806,
            dihedral=5.0, inc_root=4.0, inc_tip=2.0, z_qc_at_side=-0.373, side=0.62,
            ail=(2.76, 5.15, 0.72), flap=(0.62, 2.75, 0.80), tip_round=0.17)
HSTAB = dict(root_le_sta=6567.0, c_root=1.056, tip_le_sta=6740.0, c_tip=0.800, half_span=1.50,
             z=0.10, inc=2.0, hinge=0.55, elev_root=0.13, tip_round=0.12)
VSTAB = dict(root_le_sta=6574.0, c_root=1.42, tip_le_sta=6744.0, c_tip=0.89, z_root=0.28, z_tip=1.54,
             hinge=0.45, top_round=0.06)
SPINNER = dict(tip_sta=-25.0, base_sta=235.0, r=0.158)
PROP = dict(sta=250.0, r=0.94, r_hub=0.16, pitch=1.62)
# z_axle: axle on the ground (static, 3-view). leg: X-Plane's extended leg, attach point to axle -
# must equal the leg in tools/build_acf.py GEAR. The wheel hangs (leg - (z_top - z_axle)) lower when
# extended and is pushed up by the sim's strut deflection, so it always sits where the physics puts it.
GEAR = {
    "nose": dict(x=0.0, sta=1400.0, z_top=-0.45, z_axle=-1.047, leg=0.68, r=0.19, w=0.14, strut_r=0.035),
    "main_L": dict(x=-0.89, sta=2950.0, z_top=-0.35, z_axle=-0.810, leg=0.54, r=0.238, w=0.15, strut_r=0.04),
    "main_R": dict(x=0.89, sta=2950.0, z_top=-0.35, z_axle=-0.810, leg=0.54, r=0.238, w=0.15, strut_r=0.04),
}


def oleo_stroke(g):
    """How far the wheel hangs below its static (3-view) position with the strut fully extended."""
    return g["leg"] - (g["z_top"] - g["z_axle"])


# =========================================================================== helpers
def clear_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)


MATS: dict[str, bpy.types.Material] = {}


def material(name, rgb, alpha=1.0, metallic=0.0, rough=0.5):
    if name in MATS:
        return MATS[name]
    m = bpy.data.materials.new(name)
    m.diffuse_color = (*rgb, alpha)
    m.use_nodes = True
    bsdf = m.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (*rgb, 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = rough
    bsdf.inputs["Alpha"].default_value = alpha
    if alpha < 1:
        m.blend_method = "BLEND" if hasattr(m, "blend_method") else m.blend_method
    MATS[name] = m
    return m


def collection(name):
    c = bpy.data.collections.get(name) or bpy.data.collections.new(name)
    if c.name not in bpy.context.scene.collection.children:
        bpy.context.scene.collection.children.link(c)
    return c


def make_object(name, bm: bmesh.types.BMesh, mats, coll="Exterior", smooth=True, parent=None):
    me = bpy.data.meshes.new(name)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.normal_update()
    bm.to_mesh(me)
    bm.free()
    for m in mats:
        me.materials.append(m)
    obj = bpy.data.objects.new(name, me)
    collection(coll).objects.link(obj)
    if smooth:
        for p in me.polygons:
            p.use_smooth = True
        if hasattr(me, "set_sharp_from_angle"):
            me.set_sharp_from_angle(angle=math.radians(40))
    if parent:
        obj.parent = parent
    return obj


def loft(bm, rings, cap_start=True, cap_end=True, mat_of=None):
    """Quads between consecutive closed rings (equal point counts). A ring may be a single point.
    mat_of(i, j) -> material index for the face between ring i..i+1, segment j..j+1."""
    vs = []
    for ring in rings:
        if len(ring) == 1:
            vs.append([bm.verts.new(ring[0])])
        else:
            vs.append([bm.verts.new(p) for p in ring])
    n = max(len(r) for r in vs)
    for i in range(len(vs) - 1):
        a, b = vs[i], vs[i + 1]
        for j in range(n):
            if len(a) == 1:
                f = bm.faces.new((a[0], b[(j + 1) % n], b[j]))
            elif len(b) == 1:
                f = bm.faces.new((a[j], a[(j + 1) % n], b[0]))
            else:
                f = bm.faces.new((a[j], a[(j + 1) % n], b[(j + 1) % n], b[j]))
            if mat_of:
                f.material_index = mat_of(i, j)
    if cap_start and len(vs[0]) > 2:
        bm.faces.new(list(reversed(vs[0])))
    if cap_end and len(vs[-1]) > 2:
        bm.faces.new(vs[-1])
    return vs


def pchip(xs, ys, x):
    """Monotone cubic interpolation (Fritsch-Carlson), pure python."""
    n = len(xs)
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    h = [xs[i + 1] - xs[i] for i in range(n - 1)]
    d = [(ys[i + 1] - ys[i]) / h[i] for i in range(n - 1)]
    m = [d[0]] + [0.0] * (n - 2) + [d[-1]]
    for i in range(1, n - 1):
        if d[i - 1] * d[i] <= 0:
            m[i] = 0.0
        else:
            w1, w2 = 2 * h[i] + h[i - 1], h[i] + 2 * h[i - 1]
            m[i] = (w1 + w2) / (w1 / d[i - 1] + w2 / d[i])
    k = max(i for i in range(n - 1) if xs[i] <= x)
    t = (x - xs[k]) / h[k]
    h00, h10 = 2 * t ** 3 - 3 * t ** 2 + 1, t ** 3 - 2 * t ** 2 + t
    h01, h11 = -2 * t ** 3 + 3 * t ** 2, t ** 3 - t ** 2
    return h00 * ys[k] + h10 * h[k] * m[k] + h01 * ys[k + 1] + h11 * h[k] * m[k + 1]


RING = (4, 5, 3, 3, 9)       # right-half segments: roof | roof edge..rear sill | ..front sill | ..max width | lower
J_ROOF, J_RSILL, J_FSILL = 4, 9, 12
NPTS = 2 * sum(RING)          # 48


def section_points(top, bot, hw, zw, nt, nb, z_rear=0.25, z_front=0.09, z_roof=None):
    """Closed section, j=0 at the top, right side first. Fixed edge loops at the roof edge (j=4),
    rear window sill (j=9) and front window sill (j=12), mirrored on the left, so all glazing
    boundaries follow mesh edges."""
    def theta_at(z):
        r = min(1.0, max(0.0, (z - zw) / (top - zw)))
        return math.acos(r ** (nt / 2))
    span = top - zw
    zf = min(max(z_front, zw + 0.05 * span), zw + 0.60 * span)
    zs = min(max(z_rear, zf + 0.05 * span), zw + 0.80 * span)
    zr = z_roof if z_roof is not None else top - 0.07
    zr = min(max(zr, zs + 0.05 * span), zw + 0.97 * span)
    th = [0.0, theta_at(zr), theta_at(zs), theta_at(zf), math.pi / 2, math.pi]
    angles = []
    for (a, b), n in zip(zip(th, th[1:]), RING):
        angles += [a + (b - a) * k / n for k in range(n)]
    right = []
    for t in angles + [math.pi]:
        s_, c = math.sin(t), math.cos(t)
        n = nt if c >= 0 else nb
        x = hw * abs(s_) ** (2 / n)
        z = zw + (top - zw) * abs(c) ** (2 / n) if c >= 0 else zw - (zw - bot) * abs(c) ** (2 / n)
        right.append((x, z))
    left = [(-x, z) for (x, z) in reversed(right[1:-1])]
    return right + left


# =========================================================================== fuselage
def build_fuselage(m_skin, m_glass, m_orange, m_black):
    C = CANOPY
    cols = list(zip(*FUSELAGE))
    st = cols[0]
    # ring stations: dense, plus exact canopy/frame boundaries for crisp material edges
    stations = sorted(set(
        [st[0] + i * 25 for i in range(int((1000 - st[0]) / 25))] +
        [1000 + i * 50 for i in range(int((st[-1] - 1000) / 50) + 1)] +
        [C["ws_base"], C["ws_top"], C["ws_top"] + C["frame"], C["rear"], C["rear"] - C["frame"],
         C["pillar"] - C["pillar_w"] / 2, C["pillar"] + C["pillar_w"] / 2, st[-1]]))
    stations = [s for s in stations if st[0] <= s <= st[-1]]
    rings = []
    for s_ in stations:
        p = [pchip(st, cols[k], s_) for k in range(1, 7)]
        rings.append([Vector((x, Y(s_), z)) for (x, z) in
                      section_points(*p, z_rear=C["sill_rear"], z_front=C["sill_front"])])

    def above(j, jlim):          # j on the upper side of edge loop jlim (either side of the body)
        return j < jlim or j >= NPTS - jlim

    def mat_of(i, j):
        sm = (stations[i] + stations[i + 1]) / 2
        if sm < C["ws_base"]:
            if sm > 450 and above(j, J_ROOF - 1):
                return 3                                      # black anti-glare panel on the cowl top
            return 2 if sm < COWL_END else 0                  # orange cowling
        if not (C["ws_base"] <= sm <= C["rear"] - C["frame"]):
            return 0
        if C["ws_top"] <= sm <= C["ws_top"] + C["frame"] or abs(sm - C["pillar"]) <= C["pillar_w"] / 2:
            return 0                                          # windshield arch, centre pillar
        if sm < C["ws_top"]:
            return 1 if above(j, J_RSILL) else 0              # windshield
        if sm < C["pillar"]:
            return 1 if above(j, J_FSILL) else 0              # front (door) windows + roof glazing
        return 1 if (above(j, J_RSILL) and not above(j, J_ROOF)) else 0   # shorter rear side windows

    bm = bmesh.new()
    loft(bm, rings, cap_start=True, cap_end=True, mat_of=mat_of)
    return make_object("fuselage", bm, [m_skin, m_glass, m_orange, m_black])


def build_spinner(m):
    S = SPINNER
    rings = [[Vector((0, Y(S["tip_sta"]), 0))]]
    n = 12
    for k in range(1, n + 1):
        t = k / n
        s = S["tip_sta"] + (S["base_sta"] - S["tip_sta"]) * t
        r = S["r"] * math.sqrt(1 - (1 - t) ** 2.2)          # blunt ogive
        rings.append([Vector((r * math.sin(a), Y(s), r * math.cos(a)))
                      for a in [2 * math.pi * q / 32 for q in range(32)]])
    bm = bmesh.new()
    loft(bm, rings, cap_start=False, cap_end=True)
    return make_object("spinner", bm, [m])


# =========================================================================== lifting surfaces
def airfoil(name_a, name_b=None, t=0.0, thick_scale=1.0):
    a = AF[name_a]
    if name_b is None or t <= 0:
        pts = a
    else:
        b = AF[name_b]
        pts = [((1 - t) * pa[0] + t * pb[0], (1 - t) * pa[1] + t * pb[1]) for pa, pb in zip(a, b)]
    return [(u, v * thick_scale) for u, v in pts]


def clip_chord(pts, u0, u1):
    """Keep the part of a closed airfoil loop between chord fractions u0..u1 (adds the cut faces)."""
    out = []
    n = len(pts)
    for i in range(n):
        p, q = pts[i], pts[(i + 1) % n]
        inside_p = u0 - 1e-9 <= p[0] <= u1 + 1e-9
        if inside_p:
            out.append(p)
        for cut in (u0, u1):
            if (p[0] - cut) * (q[0] - cut) < 0:
                t = (cut - p[0]) / (q[0] - p[0])
                out.append((cut, p[1] + t * (q[1] - p[1])))
    return out


def resample_loop(pts, n):
    """Resample a closed polyline to n points by arc length (keeps lofts consistent)."""
    seg = [(pts[i], pts[(i + 1) % len(pts)]) for i in range(len(pts))]
    lens = [math.dist(a, b) for a, b in seg]
    total = sum(lens)
    out, acc, k = [], 0.0, 0
    for i in range(n):
        target = total * i / n
        while acc + lens[k] < target:
            acc += lens[k]
            k += 1
        t = (target - acc) / lens[k] if lens[k] else 0
        a, b = seg[k]
        out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    return out


def surface(sections, side=1, vertical=False, npts=64, u_range=(0.0, 1.0)):
    """sections: list of dicts(span, le_y, chord, z_qc, inc, foil=(a, b, t), thick=1).
    Returns rings for a loft. vertical=True builds a fin (span along +Z)."""
    rings = []
    for sec in sections:
        pts = airfoil(*sec["foil"], thick_scale=sec.get("thick", 1.0))
        if u_range != (0.0, 1.0):
            pts = clip_chord(pts, *u_range)
        pts = resample_loop(pts, npts)
        c, inc = sec["chord"], math.radians(sec["inc"])
        ring = []
        for u, v in pts:
            a = (u - 0.25) * c                     # aft of quarter chord
            zc = v * c
            a2 = a * math.cos(inc) + zc * math.sin(inc)
            z2 = -a * math.sin(inc) + zc * math.cos(inc)
            y = sec["le_y"] - 0.25 * c - a2        # Blender Y (forward +)
            if vertical:
                ring.append(Vector((z2, y, sec["span"])))
            else:
                ring.append(Vector((side * sec["span"], y, sec["z_qc"] + z2)))
        rings.append(ring)
    return rings


def foil_point(sec, u, v, side=1):
    c, inc = sec["chord"], math.radians(sec["inc"])
    a, zc = (u - 0.25) * c, v * c
    a2 = a * math.cos(inc) + zc * math.sin(inc)
    z2 = -a * math.sin(inc) + zc * math.cos(inc)
    return Vector((side * sec["span"], sec["le_y"] - 0.25 * c - a2, sec["z_qc"] + z2))


def lower_surface(sec, u0, n):
    pts = airfoil(*sec["foil"], thick_scale=sec.get("thick", 1.0))
    low = sorted([p for p in pts if p[1] <= 0 or p[0] > 0.999], key=lambda p: p[0])
    def v_at(u):
        for (ua, va), (ub, vb) in zip(low, low[1:]):
            if ua <= u <= ub:
                return va + (vb - va) * (u - ua) / (ub - ua) if ub > ua else va
        return low[-1][1]
    return [(u0 + (1 - u0) * k / n, v_at(u0 + (1 - u0) * k / n)) for k in range(n + 1)]


def wing_sections(span_from, span_to, n, tip=False):
    W = WING
    secs = []
    tan_d = math.tan(math.radians(W["dihedral"]))
    for k in range(n + 1):
        y = span_from + (span_to - span_from) * k / n
        frac = y / W["half_span"]
        chord = W["c_root"] + (W["c_tip"] - W["c_root"]) * frac
        le_sta = W["root_le_sta"] + W["le_sweep"] * 1000 * y
        sec = dict(span=y, chord=chord, le_y=Y(le_sta),
                   z_qc=W["z_qc_at_side"] + (y - W["side"]) * tan_d,
                   inc=W["inc_root"] + (W["inc_tip"] - W["inc_root"]) * frac,
                   foil=("naca23018", "naca4412", min(1.0, max(0.0, (y - 2.65) / 2.65))))
        if tip:
            # rounded tip: chord and thickness shrink over the last tip_round metres
            t = (y - span_from) / (span_to - span_from)
            q = math.sqrt(max(0.0, 1 - t ** 2))
            sec["chord"] = chord * (0.45 + 0.55 * q)
            sec["le_y"] = Y(le_sta + chord * 0.30 * (1 - q))
            sec["thick"] = max(0.08, q)
        secs.append(sec)
    return secs


def wing_root_ring(ring, side, inset=0.006):
    """Project a wing section ring (at the fuselage side) inwards onto the fuselage skin, so the wing
    ends just inside the skin instead of running through the cabin."""
    out = []
    for p in ring:
        w = surface_x(-p.y * 1000.0, p.z)
        out.append(Vector((side * min(max(0.05, w - inset), WING["side"] - 0.01), p.y, p.z)))
    return out


def build_fillets(m_skin, r_le=0.010, r_te=0.055, n_arc=6):
    """Wing-root fillet along the upper junction: concave quadratic blend from the fuselage side down
    onto the wing, growing from the leading edge to the trailing edge."""
    objs = []
    W = WING
    for side, tag in ((1, "R"), (-1, "L")):
        secs = wing_sections(W["side"], W["side"] + 0.24, 4)
        rings = surface(secs, side)
        root = wing_root_ring(rings[0], side)
        spans = [sec["span"] for sec in secs]
        le = max(range(len(root)), key=lambda j: rings[0][j].y)

        def wing_pt(j, s):
            s0 = abs(root[j].x)
            if s <= spans[0]:
                t = (s - s0) / max(spans[0] - s0, 1e-6)
                return root[j].lerp(rings[0][j], max(0.0, min(1.0, t)))
            for k in range(len(spans) - 1):
                if s <= spans[k + 1]:
                    return rings[k][j].lerp(rings[k + 1][j], (s - spans[k]) / (spans[k + 1] - spans[k]))
            return rings[-1][j]

        loops = []
        for j in range(le, -1, -1):                      # leading edge -> trailing edge, upper surface
            c = root[j]
            u = max(0.0, min(1.0, (rings[0][le].y - rings[0][j].y) / secs[0]["chord"]))
            r = r_le + (r_te - r_le) * u ** 1.5
            sta = -c.y * 1000.0
            a = Vector((side * (surface_x(sta, c.z + r) - 0.003), c.y, c.z + r))
            b = wing_pt(j, abs(c.x) + r) + Vector((0, 0, -0.002))
            arc = [a * (1 - t) ** 2 + c * (2 * t * (1 - t)) + b * t * t
                   for t in [k / (n_arc - 1) for k in range(n_arc)]]
            loops.append(arc + [c + Vector((-side * 0.012, 0, -0.012))])
        bm = bmesh.new()
        loft(bm, loops)
        objs.append(make_object(f"fillet_{tag}", bm, [m_skin]))
    return objs


def build_wing(m_skin):
    W = WING
    objs = []
    a0, a1, hinge = W["ail"]
    f0, f1, fhinge = W["flap"]
    tip0 = W["half_span"] - W["tip_round"]
    for side, tag in ((1, "R"), (-1, "L")):
        bm = bmesh.new()
        inner = surface(wing_sections(W["side"], a0, 16), side)                             # inner, full chord
        loft(bm, [wing_root_ring(inner[0], side)] + inner)        # root cut to the fuselage skin (not into the cabin)
        loft(bm, surface(wing_sections(a0, a1, 16), side, u_range=(0.0, hinge)))             # outer, ahead of aileron
        loft(bm, surface(wing_sections(a1, tip0, 2), side))                                  # outboard of aileron
        loft(bm, surface(wing_sections(tip0, W["half_span"], 6, tip=True), side), cap_end=True)
        objs.append(make_object(f"wing_{tag}", bm, [m_skin]))
        # aileron
        bm = bmesh.new()
        loft(bm, surface(wing_sections(a0 + 0.01, a1 - 0.01, 12), side, u_range=(hinge, 1.0)))
        objs.append(make_object(f"aileron_{tag}", bm, [m_skin]))
        # split flap: thin plate forming the lower surface aft of fhinge (hinged at its LE)
        bm = bmesh.new()
        rings = []
        for sec in wing_sections(f0, f1, 10):
            lower = lower_surface(sec, fhinge, 10)
            ring = [foil_point(sec, u, v - 0.002 / sec["chord"], side) for u, v in lower] + \
                   [foil_point(sec, u, v + 0.010 / sec["chord"], side) for u, v in reversed(lower)]
            rings.append(ring)
        loft(bm, rings)
        objs.append(make_object(f"flap_{tag}", bm, [m_skin]))
    return objs


def build_tail(m_skin, m_rudder):
    H, V = HSTAB, VSTAB
    objs = []
    for side, tag in ((1, "R"), (-1, "L")):
        def secs(a, b, n, tip=False):
            out = []
            for k in range(n + 1):
                y = a + (b - a) * k / n
                f = min(1.0, y / (H["half_span"] - 0.05))
                c = H["c_root"] + (H["c_tip"] - H["c_root"]) * f
                le = H["root_le_sta"] + (H["tip_le_sta"] - H["root_le_sta"]) * f
                sec = dict(span=y, chord=c, le_y=Y(le), z_qc=H["z"], inc=H["inc"], foil=("naca0012",))
                if tip:
                    t = (y - a) / (b - a)
                    q = math.sqrt(max(0.0, 1 - t ** 2))
                    sec["chord"] = c * (0.5 + 0.5 * q)
                    sec["le_y"] = Y(le + c * 0.25 * (1 - q))
                    sec["thick"] = max(0.1, q)
                out.append(sec)
            return out
        tip0 = H["half_span"] - H["tip_round"]
        bm = bmesh.new()
        loft(bm, surface(secs(0.0, tip0, 8), side, u_range=(0.0, H["hinge"])))
        loft(bm, surface(secs(tip0, H["half_span"], 5, tip=True), side, u_range=(0.0, H["hinge"])))
        objs.append(make_object(f"stab_{tag}", bm, [m_skin]))
        bm = bmesh.new()
        loft(bm, surface(secs(H["elev_root"], tip0, 8), side, u_range=(H["hinge"], 1.0)))
        loft(bm, surface(secs(tip0, H["half_span"], 5, tip=True), side, u_range=(H["hinge"], 1.0)))
        objs.append(make_object(f"elevator_{tag}", bm, [m_skin]))

    def fsecs(a, b, n, top=False):
        out = []
        for k in range(n + 1):
            z = a + (b - a) * k / n
            f = (z - V["z_root"]) / (V["z_tip"] - V["z_root"])
            c = V["c_root"] + (V["c_tip"] - V["c_root"]) * f
            le = V["root_le_sta"] + (V["tip_le_sta"] - V["root_le_sta"]) * f
            sec = dict(span=z, chord=c, le_y=Y(le), z_qc=0, inc=0, foil=("naca0012",))
            if top:
                t = (z - a) / (b - a)
                q = math.sqrt(max(0.0, 1 - t ** 2))
                sec["thick"] = max(0.1, q)
                sec["chord"] = c * (0.85 + 0.15 * q)
                sec["le_y"] = Y(le + c * 0.15 * (1 - q))
            out.append(sec)
        return out
    top0 = V["z_tip"] - V["top_round"]
    bm = bmesh.new()
    loft(bm, surface(fsecs(V["z_root"], top0, 8), vertical=True, u_range=(0.0, V["hinge"])))
    loft(bm, surface(fsecs(top0, V["z_tip"], 4, top=True), vertical=True, u_range=(0.0, V["hinge"])))
    objs.append(make_object("fin", bm, [m_skin]))
    bm = bmesh.new()
    loft(bm, surface(fsecs(V["z_root"] - 0.08, top0, 8), vertical=True, u_range=(V["hinge"], 1.0)))
    loft(bm, surface(fsecs(top0, V["z_tip"], 4, top=True), vertical=True, u_range=(V["hinge"], 1.0)))
    objs.append(make_object("rudder", bm, [m_rudder]))
    return objs


# =========================================================================== propeller
def build_prop(m_blade):
    P = PROP
    bm = bmesh.new()
    for blade in (0, 1):
        rings = []
        n = 14
        for k in range(n + 1):
            r = P["r_hub"] + (P["r"] - P["r_hub"]) * k / n
            fr = (r - P["r_hub"]) / (P["r"] - P["r_hub"])
            chord = 0.115 + 0.05 * math.sin(math.pi * min(1, fr * 1.3)) - 0.04 * fr ** 4
            beta = math.atan(P["pitch"] / (2 * math.pi * r))
            pts = resample_loop(airfoil("naca4412", thick_scale=0.7 if fr > 0.3 else 1.4 - 2.3 * fr), 32)
            ring = []
            for u, v in pts:
                a = (u - 0.35) * chord            # along chord (in rotation direction)
                t = v * chord
                # blade in the X-Z plane, rotating about Y; chord tilted by beta toward -Y (aft)
                along = a * math.cos(beta) - t * math.sin(beta)
                axial = -a * math.sin(beta) - t * math.cos(beta)
                vec = Vector((along, axial, r))
                if blade:
                    vec = Matrix.Rotation(math.pi, 3, "Y") @ vec
                ring.append(vec + Vector((0, Y(P["sta"]), 0)))
            rings.append(ring)
        loft(bm, rings)
    return make_object("propeller", bm, [m_blade])


# =========================================================================== landing gear
def cylinder(bm, p0, p1, r, n=16, caps=True):
    axis = (p1 - p0).normalized()
    ref = Vector((1, 0, 0)) if abs(axis.x) < 0.9 else Vector((0, 1, 0))
    u = axis.cross(ref).normalized()
    v = axis.cross(u)
    rings = [[p + r * (math.cos(2 * math.pi * k / n) * u + math.sin(2 * math.pi * k / n) * v)
              for k in range(n)] for p in (p0, p1)]
    loft(bm, rings, cap_start=caps, cap_end=caps)


def wheel(bm, centre, r, w, n=32):
    """Tyre as a lathed rounded profile around the X axis."""
    prof = []
    for k in range(13):
        a = math.pi * k / 12                        # half-round tread profile
        prof.append((w / 2 * math.cos(a), r - (w / 2) * 0.55 * (1 - math.sin(a))))
    rings = []
    for x, rad in prof:
        rings.append([centre + Vector((x, rad * math.cos(2 * math.pi * k / n), rad * math.sin(2 * math.pi * k / n)))
                      for k in range(n)])
    loft(bm, rings, cap_start=True, cap_end=True)


def build_gear(m_metal, m_tyre):
    objs = []
    for name, g in GEAR.items():
        top = Vector((g["x"], Y(g["sta"]), g["z_top"]))
        axle = Vector((g["x"], Y(g["sta"]), g["z_axle"]))
        # upper strut (fixed to the leg) + piston with fork / axle stub (slides with the oleo)
        stroke = oleo_stroke(g)
        bm, bp = bmesh.new(), bmesh.new()
        if name == "nose":
            crown = axle + Vector((0, 0, g["r"] + 0.06))
            cylinder(bm, top, crown - Vector((0, 0, 0.01)), g["strut_r"])
            cylinder(bp, crown, crown + Vector((0, 0, stroke + 0.12)), 0.024, n=12)
            for s in (-1, 1):   # fork legs
                cylinder(bp, axle + Vector((s * (g["w"] / 2 + 0.02), 0, g["r"] + 0.06)),
                         axle + Vector((s * (g["w"] / 2 + 0.02), 0, 0)), 0.015, n=8)
            cylinder(bp, axle + Vector((-g["w"] / 2 - 0.03, 0, g["r"] + 0.06)),
                     axle + Vector((g["w"] / 2 + 0.03, 0, g["r"] + 0.06)), 0.02, n=8)
        else:
            s = 1 if g["x"] > 0 else -1     # wheel outboard of the leg
            cylinder(bm, top, axle + Vector((0, 0, 0.10)), g["strut_r"])
            cylinder(bp, axle, axle + Vector((0, 0, 0.10 + stroke + 0.06)), 0.028, n=12)
            cylinder(bp, axle, axle + Vector((s * (g["w"] / 2 + 0.03), 0, 0)), 0.02, n=8)
        objs.append(make_object(f"gear_strut_{name}", bm, [m_metal], smooth=False))
        objs.append(make_object(f"gear_piston_{name}", bp, [m_metal], smooth=False))
        bm = bmesh.new()
        off = 0.0 if name == "nose" else (g["w"] / 2 + 0.03) * (1 if g["x"] > 0 else -1)
        wheel(bm, axle + Vector((off, 0, 0)), g["r"], g["w"])
        objs.append(make_object(f"gear_wheel_{name}", bm, [m_tyre]))
    return objs


# =========================================================================== animation
# X-Plane conventions measured in the sim: aileron/elevator/flap positive = trailing edge down,
# rudder positive = trailing edge right; gear deploy_ratio 1 = down.
def empty(name, loc: Vector, parent=None):
    e = bpy.data.objects.new(name, None)
    e.empty_display_size = 0.15
    collection("Exterior").objects.link(e)
    e.rotation_mode = "AXIS_ANGLE"
    if parent is not None:
        e.parent = parent
        e.location = loc - parent.matrix_world.translation
    else:
        e.location = loc
    bpy.context.view_layer.update()
    return e


def attach(obj, pivot: bpy.types.Object):
    """Re-express obj's (world-space) mesh relative to the pivot empty and parent it."""
    w = pivot.matrix_world.translation.copy()
    obj.data.transform(Matrix.Translation(-w))
    obj.parent = pivot
    obj.location = (0, 0, 0)


def animate(e, path, keys, axis):
    """keys: [(dataref value, angle deg)], rotation about world-fixed axis through the empty."""
    d = e.xplane.datarefs.add()
    d.path = path
    d.anim_type = "transform"
    idx = len(e.xplane.datarefs) - 1
    ax = Vector(axis).normalized()
    for f, (v, ang) in enumerate(keys, start=1):
        e.rotation_axis_angle = (math.radians(ang), ax.x, ax.y, ax.z)
        e.keyframe_insert("rotation_axis_angle", frame=f)
        d.value = v
        e.keyframe_insert(f"xplane.datarefs[{idx}].value", frame=f)


def animate_trans(e, path, keys):
    """keys: [(dataref value, offset)], translation relative to the empty's rest location (parent axes)."""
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


def hinge(sec_a, sec_b, u, v=0.0, side=1):
    a, b = foil_point(sec_a, u, v, side), foil_point(sec_b, u, v, side)
    return a, (b - a).normalized() if side > 0 else (a - b).normalized()


def rig(objs):
    W, H, V = WING, HSTAB, VSTAB
    a0, a1, ah = W["ail"]
    f0, f1, fh = W["flap"]
    for side, tag, idx in ((1, "R", 1), (-1, "L", 0)):
        # aileron: hinge on the chord line at 72 %; axis left->right so +angle = TE down
        sa, sb = wing_sections(a0, a1, 1)
        p, ax = hinge(sa, sb, ah, 0.0, side)
        e = empty(f"anim_aileron_{tag}", p)
        attach(objs[f"aileron_{tag}"], e)
        animate(e, f"sim/flightmodel2/wing/aileron1_deg[{idx}]", [(-30, -30), (30, 30)], ax)
        # split flap: hinge at its leading edge on the lower surface
        sa, sb = wing_sections(f0, f1, 1)
        v_lo = lower_surface(sa, fh, 1)[0][1]
        p, ax = hinge(sa, sb, fh, v_lo, side)
        e = empty(f"anim_flap_{tag}", p)
        attach(objs[f"flap_{tag}"], e)
        animate(e, f"sim/flightmodel2/wing/flap1_deg[{idx}]", [(0, 0), (60, 60)], ax)
        # elevator
        def hsec(y):
            f = min(1.0, y / (H["half_span"] - 0.05))
            c = H["c_root"] + (H["c_tip"] - H["c_root"]) * f
            le = H["root_le_sta"] + (H["tip_le_sta"] - H["root_le_sta"]) * f
            return dict(span=y, chord=c, le_y=Y(le), z_qc=H["z"], inc=H["inc"], foil=("naca0012",))
        p, ax = hinge(hsec(H["elev_root"]), hsec(H["half_span"] - H["tip_round"]), H["hinge"], 0.0, side)
        e = empty(f"anim_elevator_{tag}", p)
        attach(objs[f"elevator_{tag}"], e)
        animate(e, f"sim/flightmodel2/wing/elevator1_deg[{8 if side < 0 else 9}]", [(-30, -30), (30, 30)], ax)
    # rudder: hinge line along the fin at 45 % chord; axis bottom->top so +angle = TE right
    def vpt(z):
        f = (z - V["z_root"]) / (V["z_tip"] - V["z_root"])
        c = V["c_root"] + (V["c_tip"] - V["c_root"]) * f
        le = V["root_le_sta"] + (V["tip_le_sta"] - V["root_le_sta"]) * f
        return Vector((0.0, Y(le) - V["hinge"] * c, z))
    p0, p1 = vpt(V["z_root"]), vpt(V["z_tip"])
    e = empty("anim_rudder", p0)
    attach(objs["rudder"], e)
    animate(e, "sim/flightmodel2/wing/rudder1_deg[10]", [(-30, -30), (30, 30)], (p1 - p0).normalized())
    # propeller: spins about the thrust line (+Y); right-hand = clockwise seen from the cockpit
    e = empty("anim_prop", Vector((0, Y(PROP["sta"]), 0)))
    attach(objs["propeller"], e)
    animate(e, "sim/flightmodel2/engines/prop_rotation_angle_deg[0]", [(0, 0), (360, 360)], (0, 1, 0))
    # landing gear: retract (deploy_ratio), wheel spin (tire_rotation_angle_deg)
    # nose leg swings aft; the wheel ends up in the centre housing between the pilots' feet (Sta 1810-2190)
    for name, gi, ret_axis, ret_ang in (("nose", 0, (1, 0, 0), -90), ("main_L", 1, (0, 1, 0), -90),
                                        ("main_R", 2, (0, 1, 0), 90)):
        g = GEAR[name]
        top = Vector((g["x"], Y(g["sta"]), g["z_top"]))
        axle = objs[f"gear_wheel_{name}"].data.vertices[0].co * 0 + Vector(
            (g["x"] + (0.0 if name == "nose" else (g["w"] / 2 + 0.03) * (1 if g["x"] > 0 else -1)),
             Y(g["sta"]), g["z_axle"]))
        leg = empty(f"anim_gear_{name}", top)
        animate(leg, f"sim/flightmodel2/gear/deploy_ratio[{gi}]", [(0, ret_ang), (1, 0)], ret_axis)
        attach(objs[f"gear_strut_{name}"], leg)
        # oleo: extends to X-Plane's leg length as the gear comes down (stowed short, so the wheel fits its
        # bay), then the sim's strut deflection pushes it back up - the tyre stays on the runway
        ext = empty(f"anim_oleo_ext_{name}", axle, parent=leg)
        animate_trans(ext, f"sim/flightmodel2/gear/deploy_ratio[{gi}]", [(0, (0, 0, 0)), (1, (0, 0, -oleo_stroke(g)))])
        comp = empty(f"anim_oleo_{name}", axle, parent=ext)
        animate_trans(comp, f"sim/flightmodel2/gear/tire_vertical_deflection_mtr[{gi}]",
                      [(0, (0, 0, 0)), (1, (0, 0, 1))])
        attach(objs[f"gear_piston_{name}"], comp)
        spin = empty(f"anim_wheel_{name}", axle, parent=comp)
        animate(spin, f"sim/flightmodel2/gear/tire_rotation_angle_deg[{gi}]", [(0, 0), (360, 360)], (-1, 0, 0))
        attach(objs[f"gear_wheel_{name}"], spin)


# =========================================================================== texture + export
# Palette texture: each material maps to one flat-colour swatch (placeholder until a real UV
# layout / livery is made). (name, sRGB 0-255, alpha 0-255)
PALETTE = [("aluminium", (150, 153, 157), 255), ("glass", (38, 52, 62), 95),
           ("prop_black", (22, 22, 22), 255), ("tyre", (28, 28, 28), 255),
           ("gear_metal", (125, 127, 131), 255), ("orange", (236, 92, 32), 255),
           ("antiglare", (25, 25, 28), 255), ("spinner", (170, 173, 177), 255)]


def palette_texture(path: Path):
    size, cell, cols = 64, 16, 4
    img = bpy.data.images.new("safir_palette", size, size, alpha=True)
    px = [0.0] * (size * size * 4)
    uv = {}
    for idx, (name, rgb, a) in enumerate(PALETTE):
        col, row = idx % cols, idx // cols
        uv[name] = ((col + 0.5) / cols, 1 - (row + 0.5) / cols)
        for y in range(row * cell, (row + 1) * cell):
            for x in range(col * cell, (col + 1) * cell):
                o = ((size - 1 - y) * size + x) * 4
                px[o:o + 4] = [c / 255 for c in rgb] + [a / 255]
    img.pixels = px
    img.filepath_raw = str(path)
    img.file_format = "PNG"
    img.save()
    return uv


def apply_palette_uvs(uv):
    for obj in bpy.data.objects:
        if obj.type != "MESH":
            continue
        me = obj.data
        layer = me.uv_layers.new(name="UVMap")
        for poly in me.polygons:
            name = me.materials[poly.material_index].name if me.materials else "aluminium"
            u, v = uv.get(name, uv["aluminium"])
            for li in poly.loop_indices:
                layer.data[li].uv = (u, v)


def unwrap_and_dump(npz_path: Path):
    """Real UV layout (one shared atlas for all exterior meshes) + dump every triangle's UVs, rest
    position, normal, object and material, so tools/paint_livery.py can paint by 3D rules."""
    import numpy as np
    meshes = [o for o in bpy.data.objects if o.type == "MESH"]
    for o in bpy.data.objects:
        o.select_set(o in meshes)
    bpy.context.view_layer.objects.active = meshes[0]
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.uv.smart_project(angle_limit=math.radians(60), island_margin=0.002, area_weight=0.0,
                             correct_aspect=True, scale_to_bounds=False)
    bpy.ops.uv.pack_islands(rotate=True, margin=0.002)
    bpy.ops.object.mode_set(mode="OBJECT")
    mats = sorted({m.name for o in meshes for m in o.data.materials})
    uv_l, pos_l, nrm_l, obj_l, mat_l = [], [], [], [], []
    for oi, o in enumerate(meshes):
        me = o.data
        me.calc_loop_triangles()
        uv = me.uv_layers.active.data
        mw = o.matrix_world
        nm = mw.to_3x3().inverted().transposed()
        cn = me.corner_normals
        for lt in me.loop_triangles:
            uv_l.append([tuple(uv[l].uv) for l in lt.loops])
            pos_l.append([tuple(mw @ me.vertices[v].co) for v in lt.vertices])
            nrm_l.append([tuple((nm @ cn[l].vector).normalized()) for l in lt.loops])
            obj_l.append(oi)
            mat_l.append(mats.index(me.materials[lt.material_index].name))
    np.savez_compressed(npz_path, uv=np.array(uv_l, np.float32), pos=np.array(pos_l, np.float32),
                        nrm=np.array(nrm_l, np.float32), obj=np.array(obj_l, np.int16),
                        mat=np.array(mat_l, np.int16), names=np.array([o.name for o in meshes]),
                        mats=np.array(mats))
    print("dumped", len(uv_l), "triangles to", npz_path)


def export_xplane(objects_dir: Path):
    import addon_utils
    addon_utils.enable("io_xplane2blender", default_set=False)
    objects_dir.mkdir(parents=True, exist_ok=True)
    for cname, lname in (("Exterior", "safir_exterior"), ("Glass", "safir_glass"),
                         ("GlassInner", "safir_glass_inner")):
        coll = bpy.data.collections[cname]
        coll.xplane.is_exportable_collection = True
        layer = coll.xplane.layer
        layer.name = lname
        layer.export_type = "aircraft"
        layer.texture = "safir_exterior.png"
        layer.texture_normal = "safir_exterior_NML.png"
        layer.normal_metalness = True
        # BLEND_GLASS outside (reflections at full strength); the cabin-side glass uses plain blending, because
        # BLEND_GLASS fades glass out when seen head-on and the windshield then looked like an open hole
        layer.blend_glass = cname == "Glass"
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT / "safir_exterior.blend"))
    bpy.ops.export.xplane_obj(filepath=str(objects_dir / "safir_exterior.obj"))
    print("exported", objects_dir / "safir_exterior.obj")


def split_glass(obj, depth=0.015, glass_inset=0.004):
    """Give every window opening a frame reveal (skin thickness) and move the glazing into its own
    object (collection 'Glass' -> objects/safir_glass.obj), slightly set in. X-Plane draws the glass
    last, so nothing behind it is lost to its depth writes."""
    me = obj.data
    gi = [i for i, m in enumerate(me.materials) if m.name == "glass"][0]
    bm = bmesh.new()
    bm.from_mesh(me)
    bm.normal_update()
    bm.verts.ensure_lookup_table()
    edges, vnorm = [], {}
    for e in bm.edges:
        fs = list(e.link_faces)
        g = [f for f in fs if f.material_index == gi]
        k = [f for f in fs if f.material_index != gi]
        if len(g) == 1 and len(k) == 1:
            edges.append((e.verts[0], e.verts[1], g[0].calc_center_median()))
            for v in e.verts:
                vnorm[v.index] = vnorm.get(v.index, Vector()) + k[0].normal
    inner = {}

    def inset(v):
        if v.index not in inner:
            inner[v.index] = bm.verts.new(v.co - vnorm[v.index].normalized() * depth)
        return inner[v.index]

    for a, b, gc in edges:
        f = bm.faces.new((a, b, inset(b), inset(a)))
        f.material_index = 0
        f.normal_update()
        if f.normal.dot(gc - (a.co + b.co) / 2) < 0:
            f.normal_flip()
    bm.to_mesh(me)
    bm.free()
    glass = obj.copy()
    glass.data = me.copy()
    glass.name = "canopy_glass"
    collection("Glass").objects.link(glass)
    for o, keep_glass in ((obj, False), (glass, True)):
        bm = bmesh.new()
        bm.from_mesh(o.data)
        doomed = [f for f in bm.faces if (f.material_index == gi) != keep_glass]
        bmesh.ops.delete(bm, geom=doomed, context="FACES")
        if keep_glass:
            bm.normal_update()
            for v in bm.verts:
                v.co -= v.normal * glass_inset
        bm.to_mesh(o.data)
        bm.free()
    # inner glass: the same panes facing into the cabin (the outer glass is back-face culled from inside, so
    # without this the windows look like open holes from the cockpit) -> objects/safir_glass_inner.obj
    inner = glass.copy()
    inner.data = glass.data.copy()
    inner.name = "canopy_glass_inner"
    collection("GlassInner").objects.link(inner)
    bm = bmesh.new()
    bm.from_mesh(inner.data)
    bm.normal_update()
    for v in bm.verts:
        v.co -= v.normal * 0.002
    for f in bm.faces:
        f.normal_flip()
    bm.to_mesh(inner.data)
    bm.free()
    return glass


def bake_ao(path: Path, size=2048, samples=48, distance=0.6):
    """Bake ambient occlusion of the whole exterior (glass and propeller excluded as occluders)
    into the shared UV atlas."""
    scn = bpy.context.scene
    scn.render.engine = "CYCLES"
    try:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = "METAL"
        prefs.get_devices()
        for d in prefs.devices:
            d.use = True
        scn.cycles.device = "GPU"
    except Exception as exc:                       # CPU fallback
        print("AO bake on CPU:", exc)
    scn.cycles.samples = samples
    if scn.world is None:
        scn.world = bpy.data.worlds.new("World")
    scn.world.light_settings.distance = distance
    img = bpy.data.images.new("ao_bake", size, size, alpha=False)
    skip = {"canopy_glass", "canopy_glass_inner", "propeller"}
    meshes = [o for o in bpy.data.objects if o.type == "MESH"]
    for o in meshes:
        o.hide_render = o.name in skip
        o.select_set(o.name not in skip)
        for m in o.data.materials:
            m.use_nodes = True
            node = m.node_tree.nodes.get("ao_target") or m.node_tree.nodes.new("ShaderNodeTexImage")
            node.name = "ao_target"
            node.image = img
            m.node_tree.nodes.active = node
    bpy.context.view_layer.objects.active = next(o for o in meshes if o.name not in skip)
    bpy.ops.object.bake(type="AO", margin=8, use_clear=True)
    img.filepath_raw = str(path)
    img.file_format = "PNG"
    img.save()
    for o in meshes:
        o.hide_render = False
    print("baked AO ->", path)


# =========================================================================== windshield frames
# side-view polylines (Sta mm, z m) of the windshield framing (photos OH-SFP side + museum front):
# A-pillar from the cowling's rear corner back up to the canopy bow, and the quarter-window bar.
WS_FRAMES = [
    [(1530, 0.24), (1890, 0.60)],                 # A-pillar
    [(1692, 0.40), (1895, 0.30)],                 # quarter-window bar
]


def surface_x(sta, z):
    """Right-side half-width of the fuselage at station sta (mm) and height z (m)."""
    cols = list(zip(*FUSELAGE))
    p = [pchip(cols[0], cols[k], sta) for k in range(1, 7)]
    pts = section_points(*p, z_rear=CANOPY["sill_rear"], z_front=CANOPY["sill_front"])
    right = [q for q in pts if q[0] >= 0]
    best = 0.0
    for (x0, z0), (x1, z1) in zip(right, right[1:]):
        if min(z0, z1) <= z <= max(z0, z1) and z0 != z1:
            best = max(best, x0 + (x1 - x0) * (z - z0) / (z1 - z0))
    return best


def build_ws_frames(m_skin, width=0.022, proud=0.003, inner=0.012, n=14):
    bm = bmesh.new()
    for poly in WS_FRAMES:
        for side in (1, -1):
            pts = []
            for (s0, z0), (s1, z1) in zip(poly, poly[1:]):
                for k in range(n + 1):
                    t = k / n
                    st, z = s0 + (s1 - s0) * t, z0 + (z1 - z0) * t
                    pts.append(Vector((side * surface_x(st, z), Y(st), z)))
            rings = []
            for i, p in enumerate(pts):
                tng = (pts[min(i + 1, len(pts) - 1)] - pts[max(i - 1, 0)]).normalized()
                dz = 0.01
                nrm = Vector((side * (surface_x(-p.y * 1000, p.z + dz) - surface_x(-p.y * 1000, p.z - dz)) / (2 * dz) * -1,
                              0, 0))
                nrm = Vector((side, 0, -nrm.x * side)).normalized()      # outward, tilted with the section
                w = nrm.cross(tng).normalized() * (width / 2)
                rings.append([p + w + nrm * proud, p - w + nrm * proud, p - w - nrm * inner, p + w - nrm * inner])
            loft(bm, rings, cap_start=True, cap_end=True)
    return make_object("canopy_frames", bm, [m_skin], smooth=False)


# =========================================================================== small details
def build_details(m_metal, m_dark, m_skin):
    """Antenna masts + wire (OH-SFP photo), landing-light pods (LASKUVALO VAS/OIK), nav lights, exhausts."""
    objs = []
    # antenna wire: mast on the canopy roof -> fin top; whip on the windshield frame; whip aft of canopy
    bm = bmesh.new()
    mast_base = Vector((0, Y(2860), 0.668))
    mast_top = mast_base + Vector((0, -0.05, 0.10))
    cylinder(bm, mast_base, mast_top, 0.006, n=8)
    fin_top = Vector((0, Y(7280), 1.50))
    cylinder(bm, mast_top, fin_top, 0.0016, n=6)
    cylinder(bm, Vector((0, Y(1920), 0.64)), Vector((0, Y(2010), 0.92)), 0.003, n=6)
    cylinder(bm, Vector((0, Y(4650), 0.586)), Vector((0, Y(4760), 0.86)), 0.0035, n=6)
    objs.append(make_object("antennas", bm, [m_dark], smooth=False))
    # landing-light pods under each wing (bullet with a lens at the front)
    for side, tag in ((-1, "L"), (1, "R")):
        x = side * 3.55
        z = WING["z_qc_at_side"] + (3.55 - WING["side"]) * math.tan(math.radians(WING["dihedral"])) - 0.10
        bm = bmesh.new()
        rings = [[Vector((x, Y(2045), z))]]
        for k, (st, r) in enumerate(((2050, 0.020), (2065, 0.030), (2090, 0.034), (2240, 0.034), (2300, 0.026))):
            rings.append([Vector((x + r * math.cos(a), Y(st), z + r * math.sin(a)))
                          for a in [2 * math.pi * q / 16 for q in range(16)]])
        loft(bm, rings, cap_start=False, cap_end=True)
        # pylon up to the wing skin
        cylinder(bm, Vector((x, Y(2200), z + 0.02)), Vector((x, Y(2200), z + 0.10)), 0.012, n=8)
        objs.append(make_object(f"landing_light_{tag}", bm, [m_skin]))
    # navigation lights: wing tips (red left, green right) and tail (white, rudder trailing edge)
    tip_z = WING["z_qc_at_side"] + (WING["half_span"] - WING["side"]) * math.tan(math.radians(WING["dihedral"]))
    for name, c in (("navlight_L", Vector((-5.31, Y(2420), tip_z))), ("navlight_R", Vector((5.31, Y(2420), tip_z))),
                    ("navlight_tail", Vector((0, Y(7990), 0.36)))):
        bm = bmesh.new()
        bmesh.ops.create_uvsphere(bm, u_segments=10, v_segments=6, radius=0.022,
                                  matrix=Matrix.Translation(c))
        objs.append(make_object(name, bm, [m_skin]))
    # exhaust stacks under the cowling, angled down and aft
    bm = bmesh.new()
    for x in (-0.14, 0.14):
        cylinder(bm, Vector((x, Y(1180), -0.58)), Vector((x, Y(1330), -0.70)), 0.026, n=12)
    objs.append(make_object("exhaust", bm, [m_dark]))
    return objs


# =========================================================================== render previews
def render_views(res_per_m=200):
    OUT.mkdir(exist_ok=True)
    scn = bpy.context.scene
    scn.render.engine = "BLENDER_WORKBENCH"
    scn.display.shading.light = "STUDIO"
    scn.display.shading.color_type = "MATERIAL"
    scn.display.shading.show_object_outline = True
    scn.render.film_transparent = True
    scn.render.image_settings.file_format = "PNG"
    scn.render.image_settings.color_mode = "RGBA"
    views = {
        # name: (location, rotation euler, ortho width m, image w, image h, look target)
        "side": (Vector((-20, -3.9, 0.3)), (math.radians(90), 0, math.radians(-90)), 9.0, 9.0, 3.0),
        "top": (Vector((0, -3.9, 20)), (0, 0, math.radians(180)), 11.6, 11.6, 9.0),
        "front": (Vector((0, 20, 0.2)), (math.radians(90), 0, math.radians(180)), 11.6, 11.6, 3.6),
        "persp": None,
    }
    cam_data = bpy.data.cameras.new("cam")
    cam = bpy.data.objects.new("cam", cam_data)
    scn.collection.objects.link(cam)
    scn.camera = cam
    for name, v in views.items():
        if v is None:
            cam_data.type = "PERSP"
            cam_data.lens = 50
            cam.location = Vector((-9.5, 6.5, 3.2))
            direction = Vector((0, -3.2, -0.2)) - cam.location
            cam.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
            scn.render.resolution_x, scn.render.resolution_y = 1600, 1000
        else:
            loc, rot, ortho, w, h = v
            cam_data.type = "ORTHO"
            cam_data.ortho_scale = ortho
            cam.location = loc
            cam.rotation_euler = rot
            scn.render.resolution_x = int(w * res_per_m)
            scn.render.resolution_y = int(h * res_per_m)
        cam_data.clip_end = 100
        scn.render.filepath = str(OUT / f"view_{name}.png")
        bpy.ops.render.render(write_still=True)


# =========================================================================== main
def main():
    clear_scene()
    skin = material("aluminium", (0.72, 0.74, 0.76), metallic=0.8, rough=0.35)
    glass = material("glass", (0.15, 0.2, 0.25), alpha=0.35, rough=0.05)
    blade = material("prop_black", (0.05, 0.05, 0.05), rough=0.6)
    tyre = material("tyre", (0.03, 0.03, 0.03), rough=0.9)
    metal = material("gear_metal", (0.45, 0.46, 0.48), metallic=0.7, rough=0.4)
    orange = material("orange", (0.92, 0.36, 0.12), rough=0.5)
    black = material("antiglare", (0.03, 0.03, 0.035), rough=0.8)
    spin_m = material("spinner", (0.67, 0.68, 0.70), metallic=0.8, rough=0.3)
    split_glass(build_fuselage(skin, glass, orange, black))
    build_spinner(spin_m)
    build_wing(skin)
    build_fillets(skin)
    build_tail(skin, orange)
    build_prop(blade)
    build_gear(metal, tyre)
    build_details(metal, material("dark", (0.08, 0.08, 0.08), rough=0.6), skin)
    build_ws_frames(skin)
    if "--export" in ARGS:
        unwrap_and_dump(OUT / "livery_bake.npz")       # before rigging: rest-pose world positions
        bake_ao(OUT / "exterior_ao.png")
        import addon_utils
        addon_utils.enable("io_xplane2blender", default_set=False)
        rig({o.name: o for o in bpy.data.objects})
    OUT.mkdir(exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT / "safir_exterior.blend"))
    print("objects:", sorted(o.name for o in bpy.data.objects))
    if "--render" in ARGS:
        render_views()
    if "--export" in ARGS:
        export_xplane(AIRCRAFT / "objects")


if __name__ == "__main__":
    main()
