"""Paint the cabin texture by 3D rules: instrument panels, coaming, walls, floor, seats, consoles.

After the museum photos (reference/photos/cabin_1.jpg, cockpit_SF-8_K-SIM_*.jpg): crinkle-finish grey panels with
dome-head screws, a black coaming gone dusty and scuffed, felt-lined walls, ribbed rubber floor mats, light-blue
vinyl seats with white piping, worn light-grey consoles, black placards.

Input : blender/out/cabin_bake.npz  (per triangle: UVs, world position, normal, palette colour)
        blender/out/cabin_ao.png    (ambient occlusion baked on the same UVs)
Output: <aircraft>/safir_cabin.png      albedo
        <aircraft>/safir_cabin_NML.png  normal, B = metalness, A = gloss (NORMAL_METALNESS)
World axes (Blender): x right, y forward (= -Sta / 1000), z up.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage

import cockpit_spec as S
import paint_livery as PL

ROOT = Path(__file__).resolve().parent.parent
N = 4096
PY = -S.PANEL_STA / 1000.0          # instrument panel plane (y)


def fbm(Pm, scale, octaves=3, seed=0):
    acc, amp, tot = np.zeros(len(Pm)), 1.0, 0.0
    for o in range(octaves):
        acc += amp * PL.value_noise(Pm, np.asarray(scale) / 2 ** o, seed + 17 * o)
        tot += amp
        amp *= 0.5
    return acc / tot


def smooth(e0, e1, x):
    t = np.clip((x - e0) / (e1 - e0), 0.0, 1.0)
    return t * t * (3 - 2 * t)


def ridge(Pm, scale, seed):
    return 1.0 - np.abs(2.0 * PL.value_noise(Pm, scale, seed) - 1.0)


def rot_z(Pm, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.stack([c * Pm[:, 0] - s * Pm[:, 1], s * Pm[:, 0] + c * Pm[:, 1], Pm[:, 2]], -1)


def scratches(Pm, seed, density=0.5):
    """Thin straight-ish scratches in a few directions; 0..1."""
    out = np.zeros(len(Pm))
    for k, ang in enumerate((15, 70, 125)):
        q = rot_z(Pm, ang + 11 * seed)
        line = PL.value_noise(q, (0.0007, 0.04, 0.04), seed * 7 + k)
        patch = PL.value_noise(Pm, 0.05, seed * 7 + k + 3) < density
        out = np.maximum(out, smooth(0.86, 0.95, line) * patch)
    return out


class Paint:
    def __init__(self, Pm, Nm, E, mat, mats):
        self.P, self.N, self.E, self.mat, self.mats = Pm, Nm, E, mat, mats
        n = len(mat)
        self.rgb = np.zeros((n, 3))
        self.gloss = np.full(n, 60.0)
        self.metal = np.zeros(n)
        self.H = np.zeros(n)

    def sel(self, *names):
        ids = [self.mats.index(c) for c in names if c in self.mats]
        return np.isin(self.mat, ids)

    @staticmethod
    def base(name):
        return np.array(S.PALETTE[name][1], np.float64)


def paint_panels(p: Paint):
    """Blue-grey crinkle (wrinkle) finish of the raised panel sections; their rounded front edges, hole lips and
    bosses are rubbed smoother and a little lighter by hands (photo SF-8)."""
    m = p.sel("panel_grey")
    if not m.any():
        return
    P, ny = p.P[m], -p.N[m][:, 1]
    wr = 0.6 * ridge(P, 0.0026, 1) + 0.4 * PL.value_noise(P, 0.0014, 2)
    tone = fbm(P, 0.06, 2, 3)
    rub = smooth(0.985, 0.85, ny) * smooth(0.15, 0.45, ny) * (0.55 + 0.45 * fbm(P, 0.02, 2, 4))
    col = p.base("panel_grey") * (0.95 + 0.07 * wr + 0.08 * (tone - 0.5) + 0.22 * rub)[:, None]
    dust = smooth(0.5, 0.85, fbm(P, 0.05, 3, 6)) * np.clip(p.N[m][:, 2], 0, 1)       # tops of the panels
    col = col * (1 - 0.25 * dust[:, None]) + np.array([92, 90, 86]) * 0.25 * dust[:, None]
    p.rgb[m], p.H[m] = col, 0.9 * wr * (1 - 0.6 * rub)
    p.gloss[m] = 50 + 30 * wr + 60 * rub - 30 * dust


def quantile_mask(v, frac):
    return v > np.quantile(v, 1 - frac) if len(v) else v > 0


def paint_backboard(p: Paint):
    """Black backboard: satin black, wiped streaks, paint chipped to light primer here and there (photo SF-8:
    around the screws and the panel corners)."""
    m = p.sel("backboard")
    if not m.any():
        return
    P = p.P[m]
    tone = fbm(P, 0.05, 3, 71)
    sc = scratches(P, 3, 0.5)
    col = p.base("backboard")[None, :] * (0.85 + 0.35 * tone)[:, None] + (34 * sc)[:, None]
    chips = quantile_mask(fbm(P, 0.016, 3, 72) + 0.6 * fbm(P, 0.08, 2, 73), 0.007)
    col[chips] = np.array([200, 199, 190]) * (0.82 + 0.18 * PL.value_noise(P[chips], 0.002, 74))[:, None]
    p.rgb[m] = col
    p.gloss[m] = np.where(chips, 60, 100 + 40 * tone - 40 * sc)
    p.H[m] = 0.2 * PL.value_noise(P, 0.0015, 75) + 0.35 * chips - 0.25 * sc


def paint_cover(p: Paint):
    """Off-white cover on the lower right (map case), piano hinge along its bottom edge."""
    m = p.sel("cover")
    if not m.any():
        return
    chipped_paint(p, "cover", grime_k=0.16, chip_k=0.86, gl=105)
    x0, z0, x1, z1 = S.PANELS["cover"]["box"]
    hinge = m & (p.P[:, 2] < z0 + 0.009) & (p.N[:, 1] < -0.3)
    if hinge.any():
        P = p.P[hinge]
        t = np.clip((P[:, 2] - z0) / 0.009, 0, 1)
        prof = np.sin(math.pi * t)                                      # round knuckles
        gap = (np.mod(P[:, 0], 0.016) < 0.0007)
        col = np.array([150, 152, 150]) * (0.6 + 0.45 * prof)[:, None]
        col[gap] = (40, 40, 40)
        p.rgb[hinge], p.metal[hinge] = col, 200
        p.gloss[hinge], p.H[hinge] = 140, 1.2 * prof - 0.8 * gap


def paint_black(p: Paint):
    """Coaming / dark panels / black parts: semi-gloss black, dust on top, fine scratches."""
    for name, dust_k, gl in (("glareshield", 0.35, 150), ("panel_dark", 0.5, 120), ("black", 0.6, 130)):
        m = p.sel(name)
        if not m.any():
            continue
        P, up = p.P[m], np.clip(p.N[m][:, 2], 0, 1)
        dust = smooth(0.42, 0.78, fbm(P, 0.07, 4, 5)) * (0.12 + 0.38 * up) * dust_k
        sc = scratches(P, 1, 0.45)
        col = p.base(name)[None, :] * (1 - dust[:, None]) + np.array([82, 81, 80]) * dust[:, None]
        col = col + (22 if name == "glareshield" else 38) * sc[:, None]
        p.rgb[m] = col
        p.gloss[m] = gl - 110 * dust - 40 * sc
        p.H[m] = 0.25 * PL.value_noise(P, 0.0016, 7) - 0.3 * sc


def paint_bezels(p: Paint):
    m = p.sel("bezel")
    if not m.any():
        return
    P = p.P[m]
    rim = smooth(0.0015, 0.0, p.E[m]) * (PL.value_noise(P, 0.004, 9) > 0.4)
    p.rgb[m] = p.base("bezel")[None, :] + (30 * rim)[:, None]
    p.gloss[m] = 125 - 40 * rim
    p.H[m] = 0.2 * PL.value_noise(P, 0.0012, 10)


def paint_walls(p: Paint):
    """Felt / cloth lining: mottled, fibrous, matt."""
    m = p.sel("wall")
    if not m.any():
        return
    P = p.P[m]
    mot = fbm(P, 0.04, 3, 11)
    fib = PL.value_noise(P, 0.0011, 12)
    col = p.base("wall") * (0.86 + 0.18 * mot + 0.10 * (fib - 0.5))[:, None]
    p.rgb[m], p.gloss[m], p.H[m] = col, 10 + 8 * fib, 0.45 * fib + 0.25 * mot


def paint_floor(p: Paint):
    """Black rubber mats, ribs running fore and aft (photo cabin_1), dust in the grooves, scuffed rib tops."""
    m = p.sel("floor")
    if not m.any():
        return
    P = p.P[m]
    rib = 0.5 + 0.5 * np.cos(2 * math.pi * P[:, 0] / 0.0055)
    rib = smooth(0.25, 0.75, rib)
    dust = smooth(0.35, 0.8, fbm(P, 0.06, 4, 21))
    scuff = smooth(0.55, 0.85, fbm(P * np.array([1, 0.3, 1]), 0.03, 3, 22)) * rib
    col = p.base("floor") * (0.85 + 0.30 * fbm(P, 0.02, 2, 23))[:, None]
    col = col + (np.array([62, 58, 52]) * ((1 - rib) * dust * 0.8)[:, None]) + (28 * scuff)[:, None]
    p.rgb[m], p.H[m] = col, 1.1 * rib
    p.gloss[m] = 35 + 45 * rib * (1 - dust) - 25 * scuff


def paint_seats(p: Paint):
    """Light-blue vinyl: soft undulating padding, worn on the cushions, white piping along every edge."""
    m = p.sel("seat")
    if not m.any():
        return
    P, E = p.P[m], p.E[m]
    wr = fbm(P, 0.06, 3, 31)                                  # broad, soft undulation of the padding
    wear = smooth(0.55, 0.85, fbm(P, 0.08, 3, 33)) * np.clip(p.N[m][:, 2], 0, 1)
    col = p.base("seat") * (0.96 + 0.07 * (wr - 0.5))[:, None]
    col = col * (1 - 0.3 * wear[:, None]) + np.array([180, 192, 198]) * 0.3 * wear[:, None]
    piping = 0.0045
    pip = E < piping
    h = 0.6 * wr + 0.08 * PL.value_noise(P, 0.0015, 35)        # padding + vinyl grain
    h = np.where(pip, 1.0 * np.sqrt(np.clip(1 - (E / piping) ** 2, 0, 1)) + 0.2, h)
    col[pip] = np.array([226, 230, 230]) * (0.92 + 0.08 * wr[pip])[:, None]
    p.rgb[m], p.H[m] = col, h
    p.gloss[m] = np.where(pip, 140, 115 + 25 * wr - 55 * wear)


def paint_belts(p: Paint):
    m = p.sel("belt")
    if not m.any():
        return
    P = p.P[m]
    weave = PL.value_noise(P, 0.0009, 41)
    col = p.base("belt") * (0.93 + 0.10 * weave)[:, None]
    col = col * np.where(p.E[m] < 0.0016, 0.80, 1.0)[:, None]        # stitched edges
    p.rgb[m], p.gloss[m], p.H[m] = col, 25.0, 0.4 * weave


def chipped_paint(p: Paint, name, colour=None, grime_k=0.22, chip_k=0.68, gl=80):
    """Painted metal: grime smudges, scuffs, paint chipped to bare aluminium along the edges."""
    m = p.sel(name)
    if not m.any():
        return
    P, E = p.P[m], p.E[m]
    base = np.array(colour, np.float64) if colour is not None else p.base(name)
    grime = smooth(0.45, 0.95, fbm(P, 0.09, 4, 51))            # broad, soft smudges
    sc = scratches(P, 2, 0.5)
    col = base[None, :] * (0.98 + 0.04 * (fbm(P, 0.02, 2, 52) - 0.5) - grime_k * grime - 0.08 * sc)[:, None]
    chip = (E < 0.0035) & (fbm(P, 0.015, 2, 53) > chip_k)      # occasional chipped patches, not dotted lines
    col[chip] = np.array([168, 171, 175]) * (0.9 + 0.2 * PL.value_noise(P[chip], 0.002, 54))[:, None]
    p.rgb[m] = col
    p.gloss[m] = np.where(chip, 150, gl - 30 * grime)
    p.metal[m] = np.where(chip, 255, 0)
    p.H[m] = 0.2 * PL.value_noise(P, 0.0015, 55) - 0.5 * chip - 0.2 * sc


def paint_metal(p: Paint):
    chipped_paint(p, "metal", grime_k=0.10, gl=90, chip_k=0.74)
    chipped_paint(p, "lower_panel", grime_k=0.12, gl=95, chip_k=0.80)
    m = p.sel("tube")
    if m.any():
        P = p.P[m]
        br = PL.value_noise(P, (0.02, 0.0006, 0.02), 61)
        p.rgb[m] = p.base("tube") * (0.92 + 0.12 * br)[:, None]
        p.gloss[m], p.metal[m], p.H[m] = 165 + 30 * br, 255, 0.15 * br


def paint_placards(p: Paint):
    """Black plates: thin white border and rows of small white 'text'."""
    m = p.sel("placard")
    if not m.any():
        return
    P, E, Nz = p.P[m], p.E[m], np.abs(p.N[m][:, 2])
    row = np.where(Nz > 0.7, P[:, 1], P[:, 2])
    ch = P[:, 0]
    r = np.floor(row / 0.0055)
    line = (row / 0.0055 - r) < 0.42
    char = PL.hash01(r, np.floor(ch / 0.0016)) > 0.28
    word = PL.hash01(r + 500, np.floor(ch / 0.009)) > 0.18
    text = line & char & word & (E > 0.0045)
    border = (E > 0.0011) & (E < 0.0019)
    white = text | border
    col = np.where(white[:, None], np.array([222, 222, 212]), p.base("placard")[None, :] + 8)
    p.rgb[m], p.gloss[m], p.H[m] = col, np.where(white, 90, 130), 0.25 * white


def paint_screws(p: Paint):
    """Screws from cockpit_spec.SCREWS on the face they sit on: big chrome domes (flight / engine panels), small
    cadmium-plated ones on the boxes, sub-panels and the lower panel."""
    facing = p.N[:, 1] < -0.7
    for k, (x, z, d, rad, kind) in enumerate(S.SCREWS):
        cand = facing & (np.abs(p.P[:, 1] - (PY - d)) < 0.0015)
        ii = np.nonzero(cand & (np.abs(p.P[:, 0] - x) < 1.4 * rad) & (np.abs(p.P[:, 2] - z) < 1.4 * rad))[0]
        if not len(ii):
            print("screw not on any face:", (x, z, d))
            continue
        dx, dz = p.P[ii, 0] - x, p.P[ii, 2] - z
        r = np.hypot(dx, dz)
        head = r < rad
        ring = (r >= rad) & (r < 1.25 * rad)
        h = np.sqrt(np.clip(1 - (r / rad) ** 2, 0, 1))
        hi = ii[head]
        if kind == "chrome":                                     # modelled dome: paint only its contact shadow
            p.rgb[ii[r < 1.35 * rad]] *= 0.62
            continue
        else:
            th = math.pi * PL.hash01(np.array([k]), np.array([7]))[0]
            slot = head & (np.abs(-dx * math.sin(th) + dz * math.cos(th)) < 0.14 * rad) & (r < 0.8 * rad)
            col = np.array([126, 128, 128]) * (0.70 + 0.45 * h)[:, None]
            col[slot] = (30, 30, 31)
            p.rgb[hi], p.metal[hi], p.gloss[hi] = col[head], 190, 125
            p.H[hi] = 1.4 * h[head] - 0.9 * slot[head]
        p.rgb[ii[ring]] *= 0.72                                   # paint pooled / shadow around the head


def apply_ao(p: Paint, idx):
    ao = Image.open(ROOT / "blender" / "out" / "cabin_ao.png").convert("L").resize((N, N), Image.BILINEAR)
    a = np.asarray(ao, np.float32)[idx] / 255.0
    shade = 0.38 + 0.62 * a ** 1.15
    p.rgb *= shade[:, None]
    p.rgb += (np.array([14, 12, 9]) * (1 - a)[:, None]) * 0.5          # a little warm dirt in the corners
    p.gloss *= 0.55 + 0.45 * a


def main():
    d = np.load(ROOT / "blender" / "out" / "cabin_bake.npz")
    PL.N = N
    P, Nn, O, M = PL.rasterise(d)
    mats = [str(m) for m in d["mats"]]
    filled = M >= 0
    mpt = PL.texel_size(d)
    print(f"texel size {mpt * 1000:.2f} mm, colours: {', '.join(mats)}")
    E = ndimage.distance_transform_edt(filled).astype(np.float32) * mpt        # distance to the island border
    idx = np.nonzero(filled)
    p = Paint(P[idx].astype(np.float64), Nn[idx], E[idx], M[idx], mats)
    del P, Nn, O
    for name in mats:                                   # anything not painted below: flat palette colour
        p.rgb[p.sel(name)] = p.base(name)
    paint_panels(p)
    paint_backboard(p)
    paint_black(p)
    paint_bezels(p)
    paint_walls(p)
    paint_floor(p)
    paint_seats(p)
    paint_belts(p)
    chipped_paint(p, "console")
    chipped_paint(p, "roof", grime_k=0.08, chip_k=0.9, gl=70)
    chipped_paint(p, "frame", grime_k=0.10, chip_k=0.9, gl=75)
    paint_metal(p)
    paint_cover(p)
    paint_placards(p)
    paint_screws(p)
    apply_ao(p, idx)

    rgb = np.zeros((N, N, 3), np.uint8)
    rgb[idx] = np.clip(p.rgb, 0, 255).astype(np.uint8)
    metal = np.zeros((N, N), np.uint8)
    metal[idx] = np.clip(p.metal, 0, 255).astype(np.uint8)
    gloss = np.zeros((N, N), np.uint8)
    gloss[idx] = np.clip(p.gloss, 0, 255).astype(np.uint8)
    H = np.zeros((N, N), np.float32)
    H[idx] = p.H
    H = ndimage.gaussian_filter(H, 0.6)                 # soften texel-sized steps before taking normals
    nr, ng = PL.normal_from_height(H, strength=0.9)
    PL.dilate([rgb, metal, gloss, nr, ng], filled)
    Image.fromarray(rgb).save(PL.AIRCRAFT / "safir_cabin.png", optimize=True)
    Image.fromarray(np.dstack([nr, ng, metal, gloss])).save(PL.AIRCRAFT / "safir_cabin_NML.png", optimize=True)
    Image.fromarray(rgb).resize((1024, 1024)).save(ROOT / "blender" / "out" / "cabin_preview.png")
    print("coverage %.1f%%" % (100 * filled.mean()), "->", PL.AIRCRAFT / "safir_cabin.png")


if __name__ == "__main__":
    main()
