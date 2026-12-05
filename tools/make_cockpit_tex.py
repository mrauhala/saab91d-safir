"""Draw the cockpit texture atlas (dial faces, cards, needles, placards, palette) from cockpit_spec.

Output: <aircraft>/safir_cockpit.png (next to the cockpit OBJ) and blender/out/cockpit_atlas_preview.png
"""
from __future__ import annotations

import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

import cockpit_spec as S

ROOT = Path(__file__).resolve().parent.parent
AIRCRAFT = Path("/Users/mrauhala/X-Plane 12/Aircraft/Saab 91D Safir")
SS = 2                         # supersampling
C = S.CELL * SS                # working cell size
F_NUM = "/System/Library/Fonts/Supplemental/DIN Alternate Bold.ttf"
F_TXT = "/System/Library/Fonts/Supplemental/DIN Condensed Bold.ttf"
WHITE, GREEN, YELLOW, RED = (235, 235, 228), (40, 170, 70), (225, 190, 40), (215, 40, 30)
FACE = (14, 14, 15)


def font(path, px):
    return ImageFont.truetype(path, int(px))


TEXT_SCALE = 0.88       # photo-measured sizes looked slightly large next to the ticks
_CAP = {}


def cap_ratio(path):
    if path not in _CAP:
        bb = ImageFont.truetype(path, 1000).getbbox("H")
        _CAP[path] = (bb[3] - bb[1]) / 1000
    return _CAP[path]


def interp(keys, v):
    if v <= keys[0][0]:
        return keys[0][1]
    for (a, x), (b, y) in zip(keys, keys[1:]):
        if a <= v <= b:
            return x + (y - x) * (v - a) / (b - a)
    return keys[-1][1]


class Dial:
    """Drawing helper for one round face in a C x C working image. Units: r = 1 at the face edge."""

    def __init__(self, transparent=False):
        self.im = Image.new("RGBA", (C, C), (0, 0, 0, 0))
        self.d = ImageDraw.Draw(self.im)
        self.R = C * 0.49
        if not transparent:
            self.d.ellipse(self._box(1.0), fill=(*FACE, 255))

    def _box(self, r):
        c = C / 2
        return (c - r * self.R, c - r * self.R, c + r * self.R, c + r * self.R)

    def pt(self, ang, r):
        a = math.radians(ang)
        return C / 2 + r * self.R * math.sin(a), C / 2 - r * self.R * math.cos(a)

    def tick(self, ang, r0, r1, w, col=WHITE):
        self.d.line([self.pt(ang, r0), self.pt(ang, r1)], fill=(*col, 255), width=int(w * SS))

    def arc(self, a0, a1, r, w, col):
        n = max(2, int(abs(a1 - a0)))
        pts = [self.pt(a0 + (a1 - a0) * i / n, r) for i in range(n + 1)]
        self.d.line(pts, fill=(*col, 255), width=int(w * SS), joint="curve")

    def text(self, s, x, y, size, col=WHITE, path=F_NUM):
        if size < 1:                                  # cap height as a fraction of the dial diameter
            size = TEXT_SCALE * size * 2 * self.R / cap_ratio(path) / SS
        f = font(path, size * SS)
        bb = self.d.textbbox((0, 0), s, font=f)
        self.d.text((C / 2 + x * self.R - (bb[2] + bb[0]) / 2, C / 2 - y * self.R - (bb[3] + bb[1]) / 2),
                    s, font=f, fill=(*col, 255))

    def label_at(self, s, ang, r, size, col=WHITE, path=F_NUM):
        x, y = self.pt(ang, r)
        self.text(s, (x - C / 2) / self.R, -(y - C / 2) / self.R, size, col, path)

    def label_rot(self, s, ang, r, size, col=WHITE, path=F_NUM, inward=False):
        """Label whose top points away from the centre (or towards it if inward) at angle ang."""
        if size < 1:
            size = TEXT_SCALE * size * 2 * self.R / cap_ratio(path) / SS
        f = font(path, size * SS)
        bb = self.d.textbbox((0, 0), s, font=f)
        w, h = bb[2] - bb[0] + 8, bb[3] - bb[1] + 8
        tmp = Image.new("RGBA", (w, h), (0, 0, 0, 0))
        ImageDraw.Draw(tmp).text((4 - bb[0], 4 - bb[1]), s, font=f, fill=(*col, 255))
        tmp = tmp.rotate(-(ang + (180 if inward else 0)), resample=Image.BICUBIC, expand=True)
        cx, cy = self.pt(ang, r)
        self.im.alpha_composite(tmp, (int(cx - tmp.width / 2), int(cy - tmp.height / 2)))

    def scale(self, keys, v0, v1, minor, major, labels=None, r_out=0.95, fmt=lambda v: f"{v:g}", lsize=40,
              lr=0.70):
        v = v0
        while v <= v1 + 1e-9:
            ang = interp(keys, v)
            is_major = abs((v - v0) / major - round((v - v0) / major)) < 1e-6
            self.tick(ang, r_out - (0.16 if is_major else 0.08), r_out, 5 if is_major else 3)
            if is_major and (labels is None or v in labels):
                self.label_at(fmt(v), ang, lr, lsize)
            v = round(v + minor, 6)

    def arrow_arc(self, a0, a1, r, w, col=WHITE, head=0.07):
        """Arc from a0 to a1 (deg) with an arrowhead at a1."""
        self.arc(a0, a1, r, w, col)
        sgn = 1 if a1 > a0 else -1
        tip = self.pt(a1 + sgn * 4, r)
        base = a1 - sgn * 2
        self.d.polygon([tip, self.pt(base, r - head), self.pt(base, r + head)], fill=(*col, 255))

    def band(self, keys, v0, v1, col, r=0.97, w=10):
        self.arc(interp(keys, v0), interp(keys, v1), r, w, col)

    def done(self):
        return self.im.resize((S.CELL, S.CELL), Image.LANCZOS)


def gauge(gid):
    return next(g for g in S.GAUGES if g["id"] == gid)


# --------------------------------------------------------------------------- faces
def face_asi():
    D = Dial()
    keys = S.ASI_KMH                                                  # km/h
    D.band(keys, 103, 153, WHITE, r=0.86, w=9)
    D.band(keys, 118, 260, GREEN)
    D.band(keys, 260, 342, YELLOW)
    D.tick(interp(keys, 342), 0.78, 0.99, 9, RED)
    D.scale(keys, 50, 400, 10, 50, labels=[100, 150, 200, 250, 300, 350, 400],
            fmt=lambda v: f"{int(v / 10)}", lsize=0.13, lr=0.64)
    D.text("ILMANOPEUS", 0, 0.15, 0.075, path=F_TXT)
    D.text("KMT", 0, -0.18, 0.08, path=F_TXT)
    return D.done()


def ai_card():
    """Horizon card: disc of radius 1.4 r (drawn so the whole cell = 2 * 1.4 r)."""
    im = Image.new("RGBA", (C, C), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    d.ellipse((0, 0, C - 1, C - 1), fill=(18, 20, 24, 255))
    d.pieslice((0, 0, C - 1, C - 1), 0, 180, fill=(10, 10, 11, 255))        # lower half darker
    per_r = C / 2 / 1.4                                                      # px per gauge radius
    d.rectangle((C * 0.02, C / 2 - 5 * SS, C * 0.98, C / 2 + 5 * SS), fill=(*WHITE, 255))
    for deg in (-20, -10, 10, 20):                                           # pitch ladder
        y = C / 2 - deg * 0.016 * per_r
        w = 0.30 if abs(deg) == 10 else 0.45
        d.line((C / 2 - w * per_r, y, C / 2 + w * per_r, y), fill=(*WHITE, 200), width=3 * SS)
    return im.resize((S.CELL, S.CELL), Image.LANCZOS)


def ai_mask():
    """Front layer (transparent outside the bezel): bezel ring, bank scale, miniature aircraft.
    Cell spans 2 x 1.12 r."""
    im = Image.new("RGBA", (C, C), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    c = C / 2
    R = C / 2 / 1.12
    d.ellipse((c - 1.10 * R, c - 1.10 * R, c + 1.10 * R, c + 1.10 * R), fill=(8, 8, 9, 255))   # bezel
    d.ellipse((c - 0.97 * R, c - 0.97 * R, c + 0.97 * R, c + 0.97 * R), fill=(0, 0, 0, 0))     # window
    for a in (-60, -30, -20, -10, 0, 10, 20, 30, 60):
        ang = math.radians(a)
        r0, r1 = (0.80 if a == 0 else 0.84), 0.95
        d.line((c + r0 * R * math.sin(ang), c - r0 * R * math.cos(ang),
                c + r1 * R * math.sin(ang), c - r1 * R * math.cos(ang)), fill=(*WHITE, 255), width=5 * SS)
    pts = [(-0.55, 0.0), (-0.18, 0.0), (-0.08, -0.10), (0.0, 0.0), (0.08, -0.10), (0.18, 0.0), (0.55, 0.0)]
    d.line([(c + x * R, c - y * R) for x, y in pts], fill=(240, 220, 160, 255), width=7 * SS, joint="curve")
    d.ellipse((c - 0.04 * R, c - 0.04 * R, c + 0.04 * R, c + 0.04 * R), fill=(240, 220, 160, 255))
    return im.resize((S.CELL, S.CELL), Image.LANCZOS)


def face_turn():
    D = Dial()
    for a in (-18, 0, 18):
        D.tick(a, 0.78, 0.97, 10 if a == 0 else 7)
    D.label_at("V", -44, 0.74, 0.11)
    D.label_at("O", 44, 0.74, 0.11)
    D.text("KAARTAA", 0, 0.42, 0.075, path=F_TXT)
    # slip tube
    D.d.rounded_rectangle((C * 0.20, C * 0.66, C * 0.80, C * 0.76), radius=18 * SS, fill=(225, 220, 170, 255))
    D.d.line((C * 0.46, C * 0.66, C * 0.46, C * 0.76), fill=(20, 20, 20, 255), width=3 * SS)
    D.d.line((C * 0.54, C * 0.66, C * 0.54, C * 0.76), fill=(20, 20, 20, 255), width=3 * SS)
    D.text("KALLISTUU", 0, -0.18, 0.065, path=F_TXT)
    return D.done()


def face_alt():
    D = Dial()
    for i in range(50):
        ang = i * 7.2
        D.tick(ang, 0.80 if i % 5 == 0 else 0.87, 0.95, 5 if i % 5 == 0 else 3)
    for n in range(10):
        D.label_at(str(n), n * 36, 0.62, 0.14)
    D.text("KM", 0, 0.28, 0.065, path=F_TXT)
    D.text("KORKEUS", 0, -0.06, 0.08, path=F_TXT)
    D.d.rectangle((C * 0.40, C * 0.61, C * 0.60, C * 0.68), fill=(30, 30, 30, 255))
    D.text("1013", 0, -0.30, 0.05)
    return D.done()


def compass_card(text_r=0.70, letters=True):
    """Rotating compass card with radial labels (upright when they reach the top index)."""
    D = Dial()
    for deg in range(0, 360, 5):
        D.tick(deg, 0.86 if deg % 10 else 0.80, 0.97, 5 if deg % 10 == 0 else 3)
    names = {0: "N", 90: "E", 180: "S", 270: "W"} if letters else {}
    for deg in range(0, 360, 30):
        D.label_rot(names.get(deg, str(deg // 10)), deg, text_r, 0.12 if deg in names else 0.10)
    return D.done()


def gyrosyn_card():
    """Sperry Gyrosyn card (SF-8 photo). Two separate bands so nothing overlaps at the mask edge (r 0.61):
    outer ring (ticks 0.84-0.97, labels 0.65-0.81) read at the top index; inner ring (ticks 0.33-0.41,
    labels 0.44-0.56, facing the centre) read upright at the bottom index (reciprocal heading)."""
    D = Dial()
    names = {0: "N", 90: "E", 180: "S", 270: "W"}
    for deg in range(0, 360, 5):
        D.tick(deg, 0.89 if deg % 10 else 0.84, 0.97, 5 if deg % 10 == 0 else 3)
        D.tick(deg, 0.33, 0.41 if deg % 10 == 0 else 0.37, 4 if deg % 10 == 0 else 3)
    for deg in range(0, 360, 30):
        lab = names.get(deg, str(deg // 10))
        D.label_rot(lab, deg, 0.73, 0.090)
        D.label_rot(lab, deg, 0.50, 0.066, inward=True)
    return D.done()


def dg_mask():
    """Fixed dark masks of the Gyrosyn (geometry supplies the shape): 'GYROSYN COMPASS' at the bottom."""
    D = Dial()
    D.text("GYROSYN COMPASS", 0, -0.80, 0.045, col=(230, 200, 110), path=F_TXT)
    return D.done()


def overlay_dg(label="GYROSYN COMPASS"):
    D = Dial(transparent=True)
    D.d.ellipse(D._box(1.0), outline=(8, 8, 9, 255), width=10 * SS)
    D.tick(0, 0.95, 1.0, 8, (240, 160, 40))                              # lubber line
    c = C / 2
    R = D.R
    plane = [(0, 0.42), (0.05, 0.20), (0.36, 0.0), (0.36, -0.06), (0.05, 0.0), (0.04, -0.28),
             (0.14, -0.36), (0.14, -0.40), (0, -0.36)]
    full = plane + [(-x, y) for x, y in reversed(plane[1:-1])]
    D.d.polygon([(c + x * R, c - y * R) for x, y in full], fill=(*WHITE, 255))
    D.text(label, 0, -0.62, 0.05, path=F_TXT)
    return D.done()


def face_vsi():
    """VARIOMETRI as on SF-8: no '0' numeral, NOUSEE/LASKEE left of centre, arrowed arcs from zero."""
    D = Dial()
    kk = S.VSI_MS                                                          # m/s keys
    for v in range(-20, 21):
        if abs(v) <= 10 or v % 2 == 0:
            major = v % 10 == 0
            D.tick(interp(kk, v), 0.78 if major else 0.87, 0.95, 6 if major else 3)
    for v in (-20, -10, 10, 20):
        D.label_at(f"{abs(v)}", interp(kk, v), 0.64, 0.11)
    D.text("NOUSEE", -0.22, 0.44, 0.075, path=F_TXT)
    D.text("LASKEE", -0.22, -0.40, 0.075, path=F_TXT)
    D.text("VARIOMETRI", 0.16, 0.22, 0.048, path=F_TXT)
    D.text("m/sek", 0.16, -0.13, 0.048, path=F_TXT)
    D.label_at("0", 270, 0.64, 0.11)                                      # zero, same size as the others
    D.arrow_arc(283, 306, 0.64, 5, head=0.06)                              # climb: up from the 0
    D.arrow_arc(257, 234, 0.64, 5, head=0.06)                              # descent: down from the 0
    return D.done()


def face_rpm():
    D = Dial()
    keys = gauge("rpm")["needles"][0][3]
    D.band(keys, 1900, 2700, GREEN)
    D.tick(interp(keys, 2700), 0.80, 0.99, 8, RED)
    D.scale(keys, 0, 3500, 100, 500, fmt=lambda v: f"{int(v / 100)}", lsize=0.13, lr=0.64)
    D.text("RPM", 0, 0.28, 0.075, path=F_TXT)
    D.text("HUNDREDS", 0, 0.15, 0.035, path=F_TXT)
    D.d.rectangle((C * 0.38, C * 0.60, C * 0.62, C * 0.69), fill=(30, 30, 30, 255))
    D.text("5793", 0, -0.30, 0.055)
    return D.done()


def face_fuel(label):
    D = Dial()
    keys = S.FUEL_LITRES
    D.arc(keys[0][1], keys[-1][1], 0.93, 4, WHITE)                          # white scale arc
    for litres, ang in keys:
        D.tick(ang, 0.76 if litres in (0, 10, 30, 60, 80) else 0.82, 0.93, 6 if litres % 10 == 0 else 4)
        if litres in (0, 10, 30, 60, 80):
            D.label_at(str(litres), ang, 0.55, 0.15)
    D.text(label, 0, 0.20, 0.19)
    return D.done()


def fuel_bezel():
    """Oval (stadium) bezel holding both fuel dials; text between them. Plate aspect 2:1."""
    W, H = C, C // 2
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    d.rounded_rectangle((2, 2, W - 3, H - 3), radius=H // 2 - 2, fill=(10, 10, 11, 255))
    for text, y in (("BENS.", 0.16), ("LITR.", 0.86)):
        f = font(F_TXT, H * 0.13)
        bb = d.textbbox((0, 0), text, font=f)
        d.text((W / 2 - (bb[2] + bb[0]) / 2, H * y - (bb[3] + bb[1]) / 2), text, font=f, fill=(*WHITE, 255))
    cell = Image.new("RGBA", (C, C), (0, 0, 0, 0))
    cell.paste(im, (0, 0))
    return cell.resize((S.CELL, S.CELL), Image.LANCZOS)


def face_fuel_selector():
    D = Dial()
    for a in (90, 180, 270):
        D.tick(a, 0.82, 0.97, 8)
    D.text("POLTTOAINE", 0, 0.80, 0.055, path=F_TXT)
    D.text("MOL.", 0, 0.52, 0.075, path=F_TXT)
    D.text("VAS.", -0.60, 0.10, 0.075, path=F_TXT)
    D.text("80 L", -0.60, -0.10, 0.06, path=F_TXT)
    D.text("OIK.", 0.60, 0.10, 0.075, path=F_TXT)
    D.text("80 L", 0.60, -0.10, 0.06, path=F_TXT)
    D.text("KIINNI", 0, -0.55, 0.075, path=F_TXT)
    return D.done()


def face_oil():
    D = Dial()
    kt = gauge("oil")["needles"][0][3]
    kp = [(psi / S.PSI_PER_KP, a) for psi, a in gauge("oil")["needles"][1][3]]
    D.band(kt, 60, 118, GREEN)
    D.tick(interp(kt, 118), 0.80, 0.99, 8, RED)
    D.scale(kt, 40, 120, 5, 20, fmt=lambda v: f"{int(v)}", lsize=0.09, lr=0.67)
    D.band(kp, 4.2, 6.0, GREEN)
    D.tick(interp(kp, 4.2), 0.80, 0.99, 8, RED)
    D.tick(interp(kp, 6.0), 0.80, 0.99, 8, RED)
    D.scale(kp, 1, 7, 0.5, 1, fmt=lambda v: f"{int(v)}", lsize=0.09, lr=0.69)
    D.text("ÖLJY", 0, 0.40, 0.11, path=F_TXT)
    D.text("°C", -0.36, -0.05, 0.06, path=F_TXT)
    D.text("kp/cm²", 0.36, -0.05, 0.05, path=F_TXT)
    return D.done()


def face_mp():
    D = Dial()
    keys = [(v / S.INHG_PER_ATA, a) for v, a in gauge("mp")["needles"][0][3]]
    D.scale(keys, 0.0, 1.9, 0.1, 0.5, labels=[0.5, 1.0, 1.5], fmt=lambda v: f"{v:g}".replace(".", ","),
            lsize=0.12, lr=0.62)
    D.label_at("2", 180, 0.62, 0.12)
    D.text("AHTOPAINE", 0, 0.28, 0.085, path=F_TXT)
    D.text("ata", 0, -0.30, 0.065, path=F_TXT)
    return D.done()


def face_carb():
    D = Dial()
    keys = gauge("carb")["needles"][0][3]
    D.band(keys, -10, 5, YELLOW)
    D.scale(keys, -40, 60, 5, 20, fmt=lambda v: f"{int(v):+d}" if v > 0 else f"{int(v)}", lsize=0.095,
            lr=0.66)
    D.text("°C", 0, 0.14, 0.065, path=F_TXT)
    D.text("IMUILMAN", 0, -0.22, 0.10, path=F_TXT)
    D.text("LÄMPÖ", 0, -0.45, 0.10, path=F_TXT)
    return D.done()


def face_cht():
    D = Dial()
    keys = gauge("cht")["needles"][0][3]
    D.band(keys, 100, 232, GREEN)
    D.tick(interp(keys, 260), 0.80, 0.99, 8, RED)
    D.scale(keys, 0, 300, 20, 100, fmt=lambda v: f"{int(v)}", lsize=0.10, lr=0.66)
    D.text("°C", 0, 0.14, 0.065, path=F_TXT)
    D.text("SYL. LÄMPÖ", 0, -0.30, 0.10, path=F_TXT)
    return D.done()


# --------------------------------------------------------------------------- needles, plates, palette
def needles():
    im = Image.new("RGBA", (C, C), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    w = C // 8
    piv = S.NEEDLE_PIVOT * C

    def poly(slot, pts, col=WHITE):
        x0 = slot * w
        d.polygon([(x0 + w / 2 + x * w / 2, piv - y * piv) for x, y in pts], fill=(*col, 255))

    poly(S.NEEDLES["long"], [(-0.10, 1.0), (0.10, 1.0), (0.22, 0.0), (0.22, -0.18), (-0.22, -0.18), (-0.22, 0.0)])
    poly(S.NEEDLES["short"], [(-0.25, 1.0), (0.25, 1.0), (0.35, 0.0), (0.30, -0.12), (-0.30, -0.12), (-0.35, 0.0)])
    poly(S.NEEDLES["fat"], [(0, 1.0), (0.30, 0.80), (0.24, 0.0), (0.24, -0.15), (-0.24, -0.15), (-0.24, 0.0),
                            (-0.30, 0.80)], (235, 200, 70))
    poly(S.NEEDLES["turn"], [(-0.18, 1.0), (0.18, 1.0), (0.18, 0.55), (-0.18, 0.55)], (240, 220, 140))
    poly(S.NEEDLES["thin"], [(-0.06, 1.0), (0.06, 1.0), (0.12, 0.0), (-0.12, 0.0)])
    poly(S.NEEDLES["adf"], [(0, 1.0), (0.45, 0.70), (0.12, 0.70), (0.12, -0.70), (0.35, -0.95), (-0.35, -0.95),
                            (-0.12, -0.70), (-0.12, 0.70), (-0.45, 0.70)], (230, 200, 60))
    x0 = S.NEEDLES["ball"] * w                                             # black slip ball
    d.ellipse((x0 + 4, piv - w / 2 + 4, x0 + w - 4, piv + w / 2 - 4), fill=(15, 15, 15, 255))
    return im.resize((S.CELL, S.CELL), Image.LANCZOS)


def compass_strip():
    """Card of the magnetic compass drum, unrolled: 360 deg across the cell width, label L at x = (1 - L/360) W
    (the drum is read from behind its centre, so headings increase to the left, as on a real whiskey compass)."""
    mc = S.MAG_COMPASS
    W = C
    H = int(round(C * mc["h"] / (2 * math.pi * mc["r"])))
    im = Image.new("RGBA", (W, H), (22, 22, 22, 255))
    d = ImageDraw.Draw(im)
    names = {0: "N", 90: "E", 180: "S", 270: "W"}
    for deg in range(0, 360, 5):
        x = (1 - deg / 360) * W % W
        ln = 0.30 if deg % 10 == 0 else 0.18
        d.line((x, H * (1 - ln), x, H), fill=(*WHITE, 255), width=2 * SS if deg % 10 == 0 else SS)
    for deg in range(0, 360, 30):
        x = (1 - deg / 360) * W % W
        t = names.get(deg, str(deg // 10))
        f = font(F_TXT, H * (0.52 if deg in names else 0.42))
        bb = d.textbbox((0, 0), t, font=f)
        for dx in (0, W, -W):                       # labels that straddle the seam
            d.text((x + dx - (bb[2] + bb[0]) / 2, H * 0.36 - (bb[3] + bb[1]) / 2), t, font=f, fill=(*WHITE, 255))
    cell = Image.new("RGBA", (C, C), (0, 0, 0, 0))
    cell.paste(im, (0, 0))
    return cell.resize((S.CELL, S.CELL), Image.LANCZOS)


def psize(pid):
    """(w, h) of a plate in metres, from cockpit_spec.PLATES (the model uses the same numbers)."""
    return next(wh for p, _, _, wh, _ in S.PLATES if p == pid)


def plate(lines, w_m, h_m, bg=(14, 14, 15), border=True, rules=()):
    """Black placard drawn with its true aspect ratio into the top of the cell.
    lines = [(text, x_rel, y_rel, size_rel)]: x/y in -1..1 of the plate, size relative to plate height.
    rules = [((x0, y0), (x1, y1))]: thin white lines in the same relative coordinates."""
    W, H = C, int(round(C * h_m / w_m))
    im = Image.new("RGBA", (W, H), (*bg, 255))
    d = ImageDraw.Draw(im)
    if border:
        d.rectangle((4, 4, W - 5, H - 5), outline=(*WHITE, 255), width=2 * SS)
    for (x0, y0), (x1, y1) in rules:
        d.line((W / 2 + x0 * W / 2, H / 2 - y0 * H / 2, W / 2 + x1 * W / 2, H / 2 - y1 * H / 2),
               fill=(*WHITE, 255), width=SS)
    for text, x, y, s in lines:
        f = font(F_TXT, s * H)
        bb = d.textbbox((0, 0), text, font=f)
        d.text((W / 2 + x * W / 2 - (bb[2] + bb[0]) / 2, H / 2 - y * H / 2 - (bb[3] + bb[1]) / 2),
               text, font=f, fill=(*WHITE, 255))
    cell = Image.new("RGBA", (C, C), (0, 0, 0, 0))
    cell.paste(im, (0, 0))
    return cell.resize((S.CELL, S.CELL), Image.LANCZOS)


def switch_panel():
    """Switch row plate (photo SF-8): group headings over the columns, ON above / EI below each toggle;
    LASKUVALO and PITOT LAMPO head two columns each (VAS / OIK). Columns match build_cockpit.SWITCH_ROW."""
    n = 13
    xs = [-0.92 + 1.84 * (i + 0.5) / n for i in range(n)]
    half = 0.92 / n
    groups = [(("LENTO", "VALOT"), 0, 0), (("AS.", "VALO"), 1, 1), (("LASKUVALO",), 2, 3), (("OHJ.", "VALO"), 4, 4),
              (("PITOT LÄMPÖ",), 5, 6), (("GYRO-", "SYN-", "KOMP."), 7, 7), (("GENE-", "RAATT."), 8, 8), (("AKKU",), 9, 9),
              (("AS.VALO", "LENTOV."), 10, 10), (("TAULUN", "PA-M."), 11, 11), (("LAS.TEL.", "VAROIT."), 12, 12)]
    lines, rules = [], []
    for heads, a, b in groups:
        xc = (xs[a] + xs[b]) / 2
        for k, t in enumerate(heads):
            lines.append((t, xc, 0.80 - 0.17 * k - (0.08 if len(heads) == 1 else 0), 0.068))
        if a != b:
            lines += [("VAS", xs[a], 0.45, 0.066), ("OIK", xs[b], 0.45, 0.066)]
        if a > 0:
            rules.append(((xs[a] - half, 0.93), (xs[a] - half, -0.93)))
    for i, x in enumerate(xs):
        top, bot = ("JATK", "VILKKU") if i == 0 else ("JATK", "SIGN.") if i == 1 else ("ON", "EI")
        lines += [(top, x, 0.20, 0.066), (bot, x, -0.80, 0.066)]
    rules.append(((-0.95, 0.30), (0.95, 0.30)))
    return plate(lines, *psize("switch_panel"), rules=rules)


def palette():
    im = Image.new("RGBA", (S.CELL, S.CELL), (255, 0, 255, 255))
    d = ImageDraw.Draw(im)
    for name, (i, rgb) in S.PALETTE.items():
        x, y = (i % 8) * 64, (i // 8) * 64
        d.rectangle((x, y, x + 63, y + 63), fill=(*rgb, 255))
    return im


def build():
    atlas = Image.new("RGBA", (S.ATLAS, S.ATLAS), (0, 0, 0, 0))

    def put(cell, img):
        atlas.paste(img, ((cell % 8) * S.CELL, (cell // 8) * S.CELL))

    put(0, face_asi())
    put(1, ai_mask())
    put(2, ai_card())
    put(3, face_turn())
    put(4, face_alt())
    put(5, gyrosyn_card())
    put(25, dg_mask())
    put(6, overlay_dg())
    put(7, face_vsi())
    put(8, face_rpm())
    put(9, face_fuel("V"))
    put(10, face_fuel("O"))
    put(23, plate([("BENS.", 0, 0, 0.9)], *psize("fuel_bens"), border=False))
    put(24, plate([("LITR.", 0, 0, 0.9)], *psize("fuel_litr"), border=False))
    put(11, face_oil())
    put(12, face_mp())
    put(13, face_carb())
    put(14, face_cht())
    put(15, compass_card(0.66, letters=False))           # radio compass: numbers only
    put(16, overlay_dg("RADIO COMPASS"))
    put(17, switch_panel())
    put(18, plate([("LEAR  ADF", -0.55, 0.75, 0.13), ("200  300  350", 0.0, 0.35, 0.15), ("ADF", -0.80, -0.10, 0.10),
                   ("ANT", -0.80, -0.35, 0.10), ("BFO", -0.80, -0.60, 0.10), ("TEST", 0.75, 0.60, 0.10)], *psize("adf_box")))
    put(19, plate([("0-M1-M2-M1+M2", -0.45, 0.70, 0.12), ("TASAVIRTA", 0.15, 0.75, 0.10), ("ON", 0.15, 0.45, 0.10),
                   ("EI", 0.15, -0.70, 0.10), ("KÄYNNISTYS", 0.68, 0.75, 0.11)], *psize("ign_panel")))
    brake = [("PYSÄKÖINTIJARRU", 0, 0.82, 0.10), ("VEDÄ", 0, 0.63, 0.085)]
    for x, head in ((-0.5, "OHJAAMON"), (0.5, "TUULILASIN")):
        brake += [(head, x, 0.0, 0.085), ("LÄMMITYS", x, -0.20, 0.085), ("VEDÄ-ON", x, -0.43, 0.075),
                  ("PAINA-EI", x, -0.62, 0.075)]
    put(20, plate(brake, *psize("brake_placard"), rules=[((0, 0.12), (0, -0.92))]))
    put(21, plate([("TÄTÄ LENTOKONETTA ON", 0, 0.55, 0.13), ("KÄSITELTÄVÄ KONEEN OHJE-", 0, 0.25, 0.13),
                   ("KIRJAN MUKAISESTI", 0, -0.05, 0.13), ("TUPAKOINTI KIELLETTY", 0, -0.55, 0.15)], *psize("no_smoking")))
    put(22, plate([("JOS AHTOPAINE", 0, 0.66, 0.15), ("ON ALLE 0,5 ATA,", 0, 0.33, 0.15),
                   ("VÄLTÄ KIERROS-", 0, 0.0, 0.15), ("LUKUALUETTA 2250-", 0, -0.33, 0.15),
                   ("2550 r/min", 0, -0.66, 0.15)], *psize("ahto_placard"), border=False))
    put(26, face_fuel_selector())
    put(27, plate([("SUUTTIMEN IMUILMA", 0, 0.32, 0.36), ("VEDÄ = LÄMMIN", 0, -0.42, 0.30)], *psize("carb_plate")))
    put(28, plate([("PA-", 0, 0.52, 0.27), ("PAINE", 0, 0.0, 0.27), ("PIENI", 0, -0.52, 0.27)], *psize("pa_paine")))
    put(S.MAG_COMPASS["cell"], compass_strip())
    put(S.NEEDLE_CELL, needles())
    put(S.PALETTE_CELL, palette())
    out = AIRCRAFT / "safir_cockpit.png"
    atlas.save(out, optimize=True)
    # matte material map (NORMAL_METALNESS): flat normal, no metal, low gloss (crinkle paint, dial faces)
    nml = Image.new("RGBA", (S.ATLAS, S.ATLAS), (128, 128, 0, 40))
    nml.save(AIRCRAFT / "safir_cockpit_NML.png", optimize=True)
    atlas.resize((1024, 1024)).save(ROOT / "blender" / "out" / "cockpit_atlas_preview.png")
    print("wrote", out)


if __name__ == "__main__":
    build()
