"""Paint the Safir exterior texture from 3D rules (no hand-painting, independent of UV layout).

Input : blender/out/livery_bake.npz  (per triangle: UVs, rest-pose world position, normal, object, material)
Output: <aircraft>/objects/safir_exterior.png      albedo (+ alpha for glass)
        <aircraft>/objects/safir_exterior_NML.png  flat normal, B = metalness, A = gloss (NORMAL_METALNESS)

Positions are Blender frame: X right, Y forward (Sta = -1000*Y mm), Z up (0 = thrust line).
Livery: Finnish Air Force trainer scheme as on SF-24 / OH-SFJ (photo reference/photos/Saab_Safir_91D_OH-SFJ_5.JPG).
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
AIRCRAFT = Path("/Users/mrauhala/X-Plane 12/Aircraft/Saab 91D Safir")
N = 4096
FONT = "/System/Library/Fonts/Supplemental/DIN Alternate Bold.ttf"

# ------------------------------------------------------------------ livery definition (SF-24)
C = dict(
    metal=(188, 191, 196), spinner=(208, 211, 215), orange=(240, 92, 30), black=(20, 20, 22),
    letter=(18, 18, 20), white=(238, 238, 236), blue=(46, 128, 206), outline=(70, 72, 76),
    glass=(38, 50, 58), tyre=(28, 28, 28), gear=(120, 122, 126), prop=(24, 24, 24), tip=(236, 190, 30),
)
COWL_END = 1440          # orange cowling ends (Sta mm) - OH-SFP side view
ANTIGLARE = dict(sta=(280, 1520), half_width=0.28, nz=0.35)   # black panel runs to the windshield
WING_ORANGE = 3.15       # outer wing panels orange from |X| = 3.15 m (ahead of the aileron hinge + tip cap)
STAB_ORANGE = 0.12       # tailplane + elevators orange outboard of the fuselage
FUS_ROUNDEL = dict(sta=4200, z=0.08, d=0.55)
WING_ROUNDEL = dict(x=2.75, sta=2732, d=0.60)     # just inboard of the orange panel
CODE = dict(text="SF-24", sta=5410, z=0.13, h=0.30, track=0.30)          # fuselage code
FIN_DIGITS = dict(fin=6950, rudder=7470, z=1.05, h=0.74)                 # "2" on fin, "4" on rudder (left side)
REG = dict(fin="OH-", rudder="SFJ", z=0.56, h=0.12)


# ------------------------------------------------------------------ rasteriser
def rasterise(d):
    uv, pos, nrm = d["uv"], d["pos"], d["nrm"]
    P = np.zeros((N, N, 3), np.float32)
    Nn = np.zeros((N, N, 3), np.float32)
    O = np.full((N, N), -1, np.int16)
    M = np.full((N, N), -1, np.int16)
    px = uv[:, :, 0] * N - 0.5
    py = (1.0 - uv[:, :, 1]) * N - 0.5
    for t in range(len(uv)):
        x, y = px[t], py[t]
        x0, x1 = int(np.floor(x.min())), int(np.ceil(x.max()))
        y0, y1 = int(np.floor(y.min())), int(np.ceil(y.max()))
        x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, N - 1), min(y1, N - 1)
        if x1 < x0 or y1 < y0:
            continue
        gx, gy = np.meshgrid(np.arange(x0, x1 + 1), np.arange(y0, y1 + 1))
        det = (y[1] - y[2]) * (x[0] - x[2]) + (x[2] - x[1]) * (y[0] - y[2])
        if abs(det) < 1e-12:
            continue
        l0 = ((y[1] - y[2]) * (gx - x[2]) + (x[2] - x[1]) * (gy - y[2])) / det
        l1 = ((y[2] - y[0]) * (gx - x[2]) + (x[0] - x[2]) * (gy - y[2])) / det
        l2 = 1 - l0 - l1
        inside = (l0 >= -0.02) & (l1 >= -0.02) & (l2 >= -0.02)
        if not inside.any():
            continue
        w = np.stack([l0[inside], l1[inside], l2[inside]], -1)
        yy, xx = gy[inside], gx[inside]
        P[yy, xx] = w @ pos[t]
        n = w @ nrm[t]
        Nn[yy, xx] = n / np.maximum(np.linalg.norm(n, axis=-1, keepdims=True), 1e-6)
        O[yy, xx] = d["obj"][t]
        M[yy, xx] = d["mat"][t]
    return P, Nn, O, M


# ------------------------------------------------------------------ decals (text)
PPM = 400.0   # decal pixels per metre


class SideDecal:
    """Side-view decal sheet in (Sta, z) for one side; text drawn so it reads correctly from that side."""
    STA0, STA1, Z0, Z1 = -500.0, 8600.0, -1.3, 1.9

    def __init__(self, side):
        self.side = side                       # -1 left, +1 right
        w = int((self.STA1 - self.STA0) / 1000 * PPM)
        h = int((self.Z1 - self.Z0) * PPM)
        self.img = Image.new("RGBA", (w, h), (0, 0, 0, 0))
        self.draw = ImageDraw.Draw(self.img)

    def to_px(self, sta, z):
        # left side: nose to the left (x grows aft); right side: nose to the right (x grows forward)
        u = (sta - self.STA0) if self.side < 0 else (self.STA1 - sta)
        return u / 1000 * PPM, (self.Z1 - z) * PPM

    def text(self, s, sta_c, z_c, h, rgb, track=0.12):
        cap = ImageFont.truetype(FONT, 1000).getbbox("H")
        size = int(h * PPM * 1000 / (cap[3] - cap[1]))
        font = ImageFont.truetype(FONT, size)
        widths = [font.getlength(ch) for ch in s]
        gap = track * h * PPM
        total = sum(widths) + gap * (len(s) - 1)
        cx, cy = self.to_px(sta_c, z_c)
        x = cx - total / 2
        top_off = font.getbbox("H")[1]
        for ch, wd in zip(s, widths):
            self.draw.text((x, cy - h * PPM / 2 - top_off), ch, font=font, fill=(*rgb, 255))
            x += wd + gap

    def sample(self, sta, z):
        u, v = self.to_px(sta, z)
        a = np.asarray(self.img)
        ui = np.clip(u.astype(int), 0, a.shape[1] - 1)
        vi = np.clip(v.astype(int), 0, a.shape[0] - 1)
        out = a[vi, ui]
        valid = (u >= 0) & (u < a.shape[1]) & (v >= 0) & (v < a.shape[0])
        out[~valid] = 0
        return out


def build_decals():
    sheets = {}
    for side in (-1, 1):
        fus = SideDecal(side)
        fus.text(CODE["text"], CODE["sta"], CODE["z"], CODE["h"], C["letter"], CODE["track"])
        sd = SideDecal(side)
        # big fin number: left side "2" on fin, "4" on rudder; right side mirrored so it reads "24"
        first, second = ("2", "4") if side < 0 else ("4", "2")
        sd.text(first, FIN_DIGITS["fin"], FIN_DIGITS["z"], FIN_DIGITS["h"], C["letter"])
        sd.text(second, FIN_DIGITS["rudder"], FIN_DIGITS["z"], FIN_DIGITS["h"], C["letter"])
        r1, r2 = (REG["fin"], REG["rudder"]) if side < 0 else (REG["rudder"], REG["fin"])
        sd.text(r1, FIN_DIGITS["fin"], REG["z"], REG["h"], C["letter"], 0.15)
        sd.text(r2, FIN_DIGITS["rudder"], REG["z"], REG["h"], C["letter"], 0.15)
        sheets[side] = {"fuselage": fus, "tail": sd}
    return sheets


def roundel(r, d):
    """Finnish Air Force roundel (white / light blue / white, thin outline). r, d in metres.
    Returns (mask, rgb array)."""
    R = d / 2
    rgb = np.zeros(r.shape + (3,), np.uint8)
    inside = r <= R
    rgb[inside] = C["white"]
    rgb[(r <= 0.69 * R) & (r > 0.31 * R)] = C["blue"]
    rgb[(r > 0.975 * R) & inside] = C["outline"]
    return inside, rgb


# ------------------------------------------------------------------ paint
def paint(P, Nn, O, M, names, mats):
    names = [str(n) for n in names]
    mats = [str(m) for m in mats]
    filled = O >= 0
    X, Yb, Z = P[..., 0], P[..., 1], P[..., 2]
    sta = -1000 * Yb
    nx, nz = Nn[..., 0], Nn[..., 2]
    rgb = np.zeros((N, N, 3), np.uint8)
    alpha = np.full((N, N), 255, np.uint8)
    metal = np.zeros((N, N), np.uint8)
    gloss = np.zeros((N, N), np.uint8)

    def obj(*prefixes):
        ids = [i for i, n in enumerate(names) if n.startswith(prefixes)]
        return np.isin(O, ids)

    def mat(name):
        return M == (mats.index(name) if name in mats else -99)

    def put(mask, colour, m, g, a=255):
        rgb[mask] = colour
        metal[mask] = m
        gloss[mask] = g
        alpha[mask] = a

    # base: bare metal everywhere, then special materials
    put(filled, C["metal"], 255, 150)
    put(obj("spinner"), C["spinner"], 255, 215)
    put(mat("gear_metal"), C["gear"], 200, 120)
    put(mat("tyre"), C["tyre"], 0, 25)
    prop = obj("propeller")
    put(prop, C["prop"], 0, 70)
    put(prop & (np.hypot(X, Z) > 0.84), C["tip"], 0, 110)
    put(mat("glass"), C["glass"], 0, 250, a=85)
    # seen from the cabin: a light haze veil (dust, wiping marks) is what makes a real windshield visible
    gin = obj("canopy_glass_inner")
    put(gin, (172, 178, 182), 0, 240, a=56)
    g = mat("glass")
    smudge = value_noise(P[g].astype(np.float64), 0.10, 21) * 0.7 + value_noise(P[g].astype(np.float64), 0.03, 22) * 0.3
    amp = np.where(gin[g], 70.0, 36.0)
    alpha[g] = np.clip(alpha[g] + (smudge - 0.5) * amp, 0, 255).astype(np.uint8)
    gloss[g] = np.clip(gloss[g] - np.clip(smudge - 0.55, 0, 1) * 160, 0, 255).astype(np.uint8)
    # dust settles along the bottom of the windshield
    ws = gin & (-1000 * P[..., 1] < 1950) & (P[..., 2] < 0.45)
    alpha[ws] = np.clip(alpha[ws] + np.clip((0.45 - P[..., 2][ws]) / 0.15, 0, 1) * 40, 0, 255).astype(np.uint8)
    # wheel hubs on the tyre sidewalls (axle positions as in blender/build_exterior.py GEAR)
    for gname, axle, r in (("gear_wheel_nose", (0.0, -1.400, -1.047), 0.19),
                           ("gear_wheel_main_L", (-0.995, -2.950, -0.810), 0.238),
                           ("gear_wheel_main_R", (0.995, -2.950, -0.810), 0.238)):
        w = obj(gname)
        rr = np.hypot(Yb - axle[1], Z - axle[2])
        put(w & (np.abs(nx) > 0.6) & (rr < 0.55 * r), (172, 174, 178), 200, 120)
        put(w & (np.abs(nx) > 0.6) & (rr < 0.16 * r), (90, 92, 96), 200, 90)
    put(obj("antennas", "exhaust"), (34, 33, 32), 0, 40)
    put(obj("exhaust") & (Yb < -1.30), (70, 52, 40), 60, 30)
    put(obj("navlight_L"), (200, 20, 20), 0, 230)
    put(obj("navlight_R"), (20, 170, 60), 0, 230)
    put(obj("navlight_tail"), (235, 235, 235), 0, 230)
    put(obj("landing_light_") & (Yb > -2.07), (240, 240, 225), 0, 250)
    # windshield frame strips: painted satin grey, not polished (they read as a chrome cage otherwise)
    put(obj("canopy_frames"), (112, 115, 119), 90, 70)

    # fabric-covered control surfaces: silver dope (non-metal, satin) - before livery and decals
    put(obj("aileron_", "elevator_", "rudder"), (176, 178, 180), 30, 70)

    # orange areas (painter rules, not mesh materials)
    fus = obj("fuselage") & ~mat("glass")
    put(fus & (sta < COWL_END), C["orange"], 0, 120)
    # black anti-glare (museum front photo): whole cowl top, wrapping down the sides; boundary at the
    # door-top line at the rear (z 0.13) curving down to the cooling opening at the front (z 0.0)
    zb = 0.13 * (1.0 - np.clip((1440.0 - sta) / 1100.0, 0.0, 1.0) ** 1.6)
    put(fus & (sta > 250) & (sta < 1525) & (Z > zb), C["black"], 0, 35)
    put(obj("fin"), C["orange"], 0, 120)                              # fin orange, rudder bare metal
    put(obj("wing_") & (np.abs(X) > WING_ORANGE), C["orange"], 0, 120)   # ailerons stay bare metal
    put(obj("stab_", "elevator_") & (np.abs(X) > STAB_ORANGE), C["orange"], 0, 120)

    # fuselage roundels (side projection)
    side_parts = obj("fuselage", "fin", "rudder") & ~mat("glass")
    rr = np.hypot((sta - FUS_ROUNDEL["sta"]) / 1000, Z - FUS_ROUNDEL["z"])
    m_in, col = roundel(rr, FUS_ROUNDEL["d"])
    sel = side_parts & m_in & (np.abs(nx) > 0.3)
    put(sel, 0, 0, 120)
    rgb[sel] = col[sel]

    # wing roundels (plan projection, upper and lower surfaces)
    wing_parts = obj("wing_", "aileron_")
    rw = np.hypot(np.abs(X) - WING_ROUNDEL["x"], (sta - WING_ROUNDEL["sta"]) / 1000)
    m_in, col = roundel(rw, WING_ROUNDEL["d"])
    sel = wing_parts & m_in & (np.abs(nz) > 0.3)
    put(sel, 0, 0, 120)
    rgb[sel] = col[sel]

    # text decals
    sheets = build_decals()
    groups = {"fuselage": obj("fuselage") & ~mat("glass"), "tail": obj("fin", "rudder")}
    for side, pair in sheets.items():
      for key, sd in pair.items():
        sel = groups[key] & ((nx * side) > 0.3) & ((X * side) > 0)
        ys, xs = np.nonzero(sel)
        smp = sd.sample(sta[ys, xs], Z[ys, xs]).astype(np.float32)
        a = smp[:, 3:4] / 255.0
        base = rgb[ys, xs].astype(np.float32)
        rgb[ys, xs] = (base * (1 - a) + smp[:, :3] * a).astype(np.uint8)
        hit = a[:, 0] > 0.5
        metal[ys[hit], xs[hit]] = 0
        gloss[ys[hit], xs[hit]] = 110
    return rgb, alpha, metal, gloss, filled


# ------------------------------------------------------------------ surface detail (realism pass)
def value_noise(Pm, scale, seed=0):
    """Smooth 3D value noise in [0, 1]; Pm (n, 3) metres, scale = feature size (m) per axis or scalar."""
    q = Pm / np.asarray(scale, np.float64)
    i = np.floor(q).astype(np.int64)
    f = q - i
    u = f * f * (3 - 2 * f)

    def h(a, b, c):
        n = (a * 73856093) ^ (b * 19349663) ^ (c * 83492791) ^ (seed * 2654435761)
        n = (n ^ (n >> 13)) * 1274126177
        return ((n ^ (n >> 16)) & 0xFFFF) / 65535.0

    acc = np.zeros(len(Pm))
    for dx in (0, 1):
        for dy in (0, 1):
            for dz in (0, 1):
                w = ((u[:, 0] if dx else 1 - u[:, 0]) * (u[:, 1] if dy else 1 - u[:, 1]) *
                     (u[:, 2] if dz else 1 - u[:, 2]))
                acc += w * h(i[:, 0] + dx, i[:, 1] + dy, i[:, 2] + dz)
    return acc


def hash01(*keys):
    n = np.zeros_like(keys[0], dtype=np.int64)
    for k, mul in zip(keys, (73856093, 19349663, 83492791, 2654435761)):
        n ^= (np.asarray(k, np.int64) + 1000) * mul
    n = (n ^ (n >> 13)) * 1274126177
    return ((n ^ (n >> 16)) & 0xFFFF) / 65535.0


WING_LE = lambda x: 1947.0 + 80.6 * x                    # mm, x = |X| m
WING_C = lambda x: 1814.0 + (730.0 - 1814.0) * x / 5.30
STAB_LE = lambda x: 6567.0 + (6740.0 - 6567.0) * np.minimum(x, 1.45) / 1.5
STAB_C = lambda x: 1056.0 + (800.0 - 1056.0) * np.minimum(x, 1.45) / 1.5
FUS_FRAMES = [1440, 1980, 2620, 3760, 4300, 4900, 5500, 6100, 6650, 7200]
FUS_LONGERONS = [0.30, -0.22]
COWL_FRAMES = [700, 1050]
WING_RIBS = [0.70 + 0.36 * i for i in range(13)]
STAB_RIBS = [0.25 + 0.30 * i for i in range(5)]
FIN_RIBS = [0.55 + 0.25 * i for i in range(4)]


def detail(P, Nn, O, names, rgb, metal, gloss, filled, mpt):
    """Panel lines, rivets, fabric tapes, walkways, grime, AO. Returns a height field for the normal map."""
    names = [str(n) for n in names]
    idx = np.nonzero(filled)
    X, Yb, Z = (P[..., k][idx].astype(np.float64) for k in range(3))
    nx, nz = Nn[..., 0][idx], Nn[..., 2][idx]
    sta = -1000.0 * Yb
    ob = O[idx]
    ax = np.abs(X)
    n = len(X)
    H = np.zeros(n)
    dirt = np.zeros(n)                       # 0..1 darkening
    tint = np.zeros(n)                       # per-panel brightness offset
    gl = np.zeros(n)                         # gloss offset

    def is_obj(*prefixes):
        ids = [i for i, nm in enumerate(names) if nm.startswith(prefixes)]
        return np.isin(ob, ids)

    def line(d, half_w=0.0013):
        """Anti-aliased line coverage from a distance (m)."""
        return np.clip(1.0 - (d - half_w) / mpt, 0.0, 1.0)

    def rivets(d_perp, t, pitch=0.028, r=0.0024):
        ph = (t / pitch) % 1.0 - 0.5
        rr = np.hypot(d_perp, ph * pitch)
        return np.clip(1.0 - (rr - r) / mpt, 0.0, 1.0) * np.clip(1 - rr / (r + mpt), 0, 1) ** 0.5

    def mindist(v, cuts):
        return np.min(np.abs(v[:, None] - np.asarray(cuts)[None, :]), axis=1)

    def seam(mask, d, t, rivet=True, depth=1.0, offset=0.010):
        L = line(d) * mask
        H[:] -= depth * L
        dirt[:] = np.maximum(dirt, 0.55 * L)
        if rivet:
            for o in (offset, -offset):
                R = rivets(np.abs(d - o) if o > 0 else np.abs(d + o), t) * mask
                H[:] += 0.8 * R
                dirt[:] = np.maximum(dirt, 0.12 * R)

    fus = is_obj("fuselage")
    side = np.abs(nx) >= np.abs(nz)
    cowl = fus & (sta < 1440)
    body = fus & (sta >= 1440)
    # fuselage frames (station seams) + longerons + top/bottom centre seams
    seam(body, mindist(sta, FUS_FRAMES) / 1000.0, np.where(side, Z, X))
    seam(body & side, mindist(Z, FUS_LONGERONS), sta / 1000.0)
    seam(body & ~side & (sta > 3760), ax, sta / 1000.0)
    fb = np.searchsorted(FUS_FRAMES, sta) * 7 + np.searchsorted(sorted(FUS_LONGERONS), Z) * 2 + (X > 0)
    tint += np.where(body, (hash01(fb) - 0.5) * 0.10, 0)
    gl += np.where(body, (hash01(fb, 3) - 0.5) * 50, 0)
    # cowling: split line, frames, quick-release fasteners (no rivet rows)
    # cowling (photo): double rivet rows along the cowl frames and the door's bottom split line only
    seam(cowl & (sta > 250), mindist(sta, COWL_FRAMES) / 1000.0, Z, offset=0.008)
    seam(cowl & side & (sta > 380), np.abs(Z + 0.05), sta / 1000.0, offset=0.008)
    # upper cowl access door (photo: hinged panel with two latches) + louvres low on the front sides
    door = cowl & side & (sta > 520) & (sta < 1150) & (Z > -0.05) & (Z < 0.16)
    near = cowl & side & (sta > 500) & (sta < 1170) & (Z > -0.07) & (Z < 0.18)
    seam(near, np.minimum(np.minimum(np.abs(sta - 520), np.abs(sta - 1150)) / 1000.0, np.abs(Z - 0.16)) +
         np.where(door, 0, 1), np.where(side, Z, X), rivet=False)
    latches = np.zeros(n, bool)
    for sl in (720.0, 1060.0):
        latches |= door & (np.abs(sta - sl) < 7) & (Z > 0.02) & (Z < 0.10)
    louvre = np.zeros(n, bool)
    for k in range(7):
        sk = 345 + 26 * k + 260 * (Z + 0.41)
        louvre |= cowl & side & (np.abs(sta - sk) < 4.5) & (np.abs(Z + 0.41) < 0.045)
    H[louvre] -= 1.2
    H[latches] += 0.8
    # cooling-air opening round the spinner: dark annulus with engine fins visible
    ny = Nn[..., 1][idx]
    intake = fus & (sta < 330) & (ny > 0.45)
    H[intake] += 0.6 * line(np.abs(((Z[intake] + 1.0) % 0.012) - 0.006), half_w=0.0015)

    # wings: ribs (chordwise), front / main (straight, Sta 2670) / rear spars, skin tint per rib bay
    wing = is_obj("wing_")
    le, c = WING_LE(ax), WING_C(ax)
    seam(wing & (ax > 0.62), mindist(ax, WING_RIBS), sta / 1000.0)
    for spar in (le + 0.15 * c, np.full(n, 2670.0), le + 0.68 * c):
        seam(wing, np.abs(sta - spar) / 1000.0, ax)
    wb = np.searchsorted(WING_RIBS, ax) * 3 + (sta > 2670) + 2 * (X > 0)
    tint += np.where(wing, (hash01(wb, 7) - 0.5) * 0.08, 0)
    gl += np.where(wing, (hash01(wb, 11) - 0.5) * 40, 0)
    # tailplane + fin structure
    stab = is_obj("stab_")
    seam(stab, mindist(ax, STAB_RIBS), sta / 1000.0)
    seam(stab, np.abs(sta - (STAB_LE(ax) + 0.15 * STAB_C(ax))) / 1000.0, ax)
    fin = is_obj("fin")
    seam(fin, mindist(Z, FIN_RIBS), sta / 1000.0)
    # fabric-covered control surfaces: rib tapes, no rivets; silver dope = non-metal, satin
    fabric = is_obj("aileron_", "elevator_", "rudder")
    span = np.where(is_obj("rudder"), Z, ax)
    tape = line(np.abs(((span + 0.05) % 0.10) - 0.05), half_w=0.006) * fabric
    H += 0.5 * tape
    flap = is_obj("flap_")
    seam(flap, mindist(ax, [0.62 + 0.30 * i for i in range(8)]), sta / 1000.0)
    # wing-root walkways (black anti-slip) and fuel filler caps
    upper = nz > 0.35
    # photos SF-2 / OH-SFJ / formation: black ribbed anti-slip strip right beside the fuselage, orange edging
    walk_zone = wing & upper & (ax < 0.98) & (sta > le + 0.04 * c) & (sta < le + 0.72 * c)
    walk = walk_zone & (ax < 0.94) & (sta > le + 0.07 * c) & (sta < le + 0.69 * c)
    walk_edge = walk_zone & ~walk
    # gear bays (no doors on the real aircraft): dark openings in the lower skin. Mains swing inward to lie
    # flat under the cabin (wheel centre x 0.43, Sta 2950, r 0.24) with a slot for the leg; nose leg swings
    # aft under the cockpit floor.
    lower = nz < -0.25
    bay = (fus | wing) & lower & ((np.hypot(ax - 0.43, (sta - 2950.0) / 1000.0) < 0.255) |
                                  ((ax > 0.43) & (ax < 0.93) & (np.abs(sta - 2950.0) < 60)))
    bay |= fus & (nz < -0.5) & (ax < 0.11) & (sta > 1340) & (sta < 2210)
    cap_d = np.hypot(ax - 1.20, (sta - 2450.0) / 1000.0)
    cap = wing & upper & (cap_d < 0.045)
    # grime: large-scale blotches + streaks aft along the belly from the exhaust / breather
    Pm = np.stack([X, Yb, Z], 1)
    blot = value_noise(Pm, 0.35, 1) * 0.6 + value_noise(Pm, 0.09, 2) * 0.4
    streak = value_noise(np.stack([X, Yb, Z], 1), (0.035, 0.9, 0.035), 3)
    belly = fus & (Z < -0.30) & (sta > 1150) & (sta < 5200)
    exhaust = belly * np.clip(1 - (sta - 1150) / 4000.0, 0, 1) * (0.35 + 0.65 * streak) * np.clip((-0.30 - Z) / 0.25, 0, 1)
    grime = 0.05 * blot + 0.35 * exhaust + 0.20 * dirt
    # ---- apply to colour / material
    c3 = rgb[idx].astype(np.float64)
    is_metal = metal[idx] > 128
    c3 *= (1.0 + tint * is_metal)[:, None]
    painted_orange = (rgb[idx][:, 0] > 200) & (rgb[idx][:, 2] < 80)
    c3[walk] = [40, 40, 42]
    c3[walk_edge] = C["orange"]
    c3[bay] = [26, 26, 28]
    c3[intake] = [30, 30, 32]
    c3[louvre] = [25, 22, 20]
    c3[latches] = [118, 120, 124]
    c3[cap] = np.where((cap_d[cap] > 0.032)[:, None], [60, 60, 62], [150, 152, 156])
    c3 *= (1.0 - grime)[:, None]
    c3 = np.clip(c3 + (np.array([-6, -9, -12]) * exhaust[:, None]), 0, 255)
    g2 = gloss[idx].astype(np.float64)
    g2 = np.where(is_metal, 100 + gl, g2)                     # weathered aluminium: less mirror-like
    g2 = np.where(walk, 15, g2)
    g2 = np.where(walk_edge, 120, g2)
    g2 = np.where(bay, 25, g2)
    g2 *= (1.0 - 0.6 * grime)
    m2 = metal[idx].copy()
    m2[walk] = 0
    m2[walk_edge] = 0
    m2[bay] = 0
    m2[intake] = 0
    m2[latches] = 220
    g2 = np.where(intake, 30, g2)
    H[walk] += 0.15 * (value_noise(Pm[walk], 0.004, 9) - 0.5)
    H[walk] += 0.6 * line(np.abs(((ax[walk] * 1000.0) % 22.0) - 11.0) / 1000.0, half_w=0.004)   # fore-aft ribs
    H[bay] -= 2.0                                             # recess: the normal map shades the opening's lip
    rgb[idx] = np.clip(c3, 0, 255).astype(np.uint8)
    gloss[idx] = np.clip(g2, 0, 255).astype(np.uint8)
    metal[idx] = m2
    Hf = np.zeros(filled.shape, np.float32)
    Hf[idx] = H
    return Hf


def apply_ao(rgb, gloss, filled):
    ao = Image.open(ROOT / "blender" / "out" / "exterior_ao.png").convert("L").resize((N, N), Image.BILINEAR)
    a = np.asarray(ao, np.float32) / 255.0
    shade = 0.30 + 0.70 * a
    rgb[filled] = np.clip(rgb[filled] * shade[filled][:, None], 0, 255).astype(np.uint8)
    gloss[filled] = np.clip(gloss[filled] * (0.5 + 0.5 * a[filled]), 0, 255).astype(np.uint8)


def normal_from_height(H, strength=0.7):
    gy, gx = np.gradient(H)                    # per texel; rows grow downwards (= -v)
    nxv, nyv = -strength * gx, strength * gy
    inv = 1.0 / np.sqrt(nxv * nxv + nyv * nyv + 1.0)
    r = np.clip((nxv * inv * 0.5 + 0.5) * 255, 0, 255).astype(np.uint8)
    g = np.clip((nyv * inv * 0.5 + 0.5) * 255, 0, 255).astype(np.uint8)
    return r, g


def texel_size(d):
    uv, pos = d["uv"].astype(np.float64), d["pos"].astype(np.float64)
    a3 = 0.5 * np.linalg.norm(np.cross(pos[:, 1] - pos[:, 0], pos[:, 2] - pos[:, 0]), axis=1)
    e1, e2 = uv[:, 1] - uv[:, 0], uv[:, 2] - uv[:, 0]
    a2 = 0.5 * np.abs(e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0])
    return float(np.sqrt(a3.sum() / (a2.sum() * N * N)))


def dilate(arrs, filled, iters=12):
    """Edge padding: grow islands into empty texels so mip-maps don't bleed background."""
    filled = filled.copy()
    for _ in range(iters):
        grow = np.zeros_like(filled)
        acc = [np.zeros(a.shape, np.float32) for a in arrs]
        cnt = np.zeros(filled.shape, np.float32)
        for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            sf = np.roll(filled, (dy, dx), (0, 1))
            for k, a in enumerate(arrs):
                acc[k] += np.roll(a, (dy, dx), (0, 1)).astype(np.float32) * (sf[..., None] if a.ndim == 3 else sf)
            cnt += sf
        grow = (~filled) & (cnt > 0)
        for k, a in enumerate(arrs):
            c = cnt[..., None] if a.ndim == 3 else cnt
            v = (acc[k] / np.maximum(c, 1)).astype(a.dtype)
            a[grow] = v[grow]
        filled |= grow


def main():
    d = np.load(ROOT / "blender" / "out" / "livery_bake.npz")
    P, Nn, O, M = rasterise(d)
    rgb, alpha, metal, gloss, filled = paint(P, Nn, O, M, d["names"], d["mats"])
    mpt = texel_size(d)
    print(f"texel size {mpt * 1000:.2f} mm")
    H = detail(P, Nn, O, d["names"], rgb, metal, gloss, filled, mpt)
    names = [str(n) for n in d["names"]]
    inner_glass = O == names.index("canopy_glass_inner")
    apply_ao(rgb, gloss, filled & ~inner_glass)          # the cabin-side haze must stay light
    nr, ng = normal_from_height(H)
    dilate([rgb, alpha, metal, gloss, nr, ng], filled)
    out = AIRCRAFT / "objects"
    Image.fromarray(np.dstack([rgb, alpha])).save(out / "safir_exterior.png", optimize=True)
    nml = np.dstack([nr, ng, metal, gloss])
    Image.fromarray(nml).save(out / "safir_exterior_NML.png", optimize=True)
    prev = Image.fromarray(np.dstack([rgb, alpha])).resize((1024, 1024))
    prev.save(ROOT / "blender" / "out" / "texture_preview.png")
    print("coverage %.1f%%" % (100 * filled.mean()), "->", out / "safir_exterior.png")


if __name__ == "__main__":
    main()
