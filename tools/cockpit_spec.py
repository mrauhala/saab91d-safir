"""Shared cockpit definition (pure Python: used by tools/make_cockpit_tex.py and blender/build_cockpit.py).

Instrument panel = vertical plane at Sta PANEL_STA facing aft (towards the pilot). Panel coords
(x right, z up) are aircraft metres: x from the centreline, z from the thrust line.
Needle angles: degrees clockwise from 12 o'clock as seen by the pilot. Animation keys map
dataref values (sim units) to angles / offsets, so dial markings and needles use the same numbers.

Reference: Finnish Air Force 91D panel, SF-8 (reference/photos/cockpit_SF-8_K-SIM_0*.jpg).
"""
from __future__ import annotations

PANEL_STA = 1720.0          # eye at Sta 2430 -> 0.71 m to the panel
ATLAS = 4096
CELL = 512                    # atlas = 8 x 8 cells of 512 px
FT_PER_M = 3.28084
INHG_PER_ATA = 28.959
PSI_PER_KP = 14.2233
KG_PER_L = 0.72


def cell_uv(cell: int):
    """(u0, v0, u1, v1) of an atlas cell in Blender UV space (v up)."""
    col, row = cell % 8, cell // 8
    u0, u1 = col / 8, (col + 1) / 8
    v1, v0 = 1 - row / 8, 1 - (row + 1) / 8
    return u0, v0, u1, v1


# --------------------------------------------------------------------------- needle sprites
# Cell NEEDLE_CELL holds 8 vertical sprites, 64 x 512 px each; the pivot is at 80 % height.
NEEDLE_CELL = 56
NEEDLES = {"long": 0, "short": 1, "fat": 2, "turn": 3, "ball": 4, "adf": 5, "thin": 6, "aircraft": 7}
NEEDLE_PIVOT = 0.80           # pivot position along the sprite (from the top)

# palette (cell 63): 8 x 8 swatches of 64 px. name -> (index, sRGB)
PALETTE_CELL = 63
PALETTE = {
    "panel_grey": (0, (88, 94, 98)), "panel_dark": (1, (34, 36, 38)), "glareshield": (2, (20, 20, 21)),
    "wall": (3, (104, 120, 134)), "floor": (4, (22, 22, 23)), "seat": (5, (150, 182, 204)),
    "belt": (6, (196, 140, 130)), "metal": (7, (160, 162, 166)), "tube": (8, (182, 184, 188)),
    "wood": (9, (176, 120, 60)), "black": (10, (14, 14, 15)), "lever_red": (11, (160, 24, 20)),
    "lever_blue": (12, (24, 60, 150)), "bezel": (13, (12, 12, 13)), "roof": (14, (176, 178, 176)),
    "frame": (15, (150, 152, 156)), "placard": (16, (10, 10, 10)), "white": (17, (230, 230, 226)),
    "lamp_green": (18, (40, 150, 60)), "lamp_red": (19, (170, 30, 25)), "lamp_amber": (20, (190, 140, 20)),
    "needle_white": (21, (238, 238, 232)), "needle_yellow": (22, (236, 196, 72)), "symbol": (23, (240, 218, 150)),
    "hub": (24, (20, 20, 21)), "lubber": (25, (240, 150, 40)), "console": (26, (196, 198, 194)),
}


def k(*pairs):
    return [tuple(p) for p in pairs]


def clamp(keys, big=1e6):
    """X-Plane extrapolates past the last key; repeat the end values far out to clamp needles."""
    (v0, a0), (v1, a1) = keys[0], keys[-1]
    return [(v0 - big, a0)] + list(keys) + [(v1 + big, a1)]


# --------------------------------------------------------------------------- gauges
# ILMANOPEUS is in km/h x10 ("KMT" = km/t): dial angles read from photo SF-8, dataref is knots
KMH_PER_KT = 1.852
ASI_KMH = [(0, 180), (100, 220), (150, 265), (200, 316), (250, 360), (300, 408), (350, 462), (400, 500)]
ASI_KEYS = [(kmh / KMH_PER_KT, a) for kmh, a in ASI_KMH]
# VARIOMETRI m/s, non-linear (photo SF-8): 0 at 9 o'clock, 10 at 12 / 6, 20 at ~2:30 / ~3:30
VSI_MS = [(-20, -250), (-10, -180), (0, -90), (10, 0), (20, 70)]
VSI_KEYS = [(ms / 0.00508, a) for ms, a in VSI_MS]              # dataref is ft/min
FUEL_LITRES = [(0, 207), (10, 250), (20, 308), (30, 351), (40, 394), (50, 440), (60, 477), (70, 498), (80, 518)]
FUEL_KEYS = [(l * KG_PER_L, a) for l, a in FUEL_LITRES]      # dataref is kg
# Each gauge: type (face drawing), pos (x, z), r (face radius m), cell (face texture),
# needles: (sprite, length as fraction of r, dataref, keys[(value, angle)])
def flight_panel(xc: float, side: str):
    p = "pilot" if side == "L" else "copilot"
    cx = [xc - 0.125, xc, xc + 0.125]
    return [
        dict(id=f"asi_{side}", type="asi", pos=(cx[0], 0.160), r=0.041, cell=0,
             needles=[("long", 0.92, f"sim/cockpit2/gauges/indicators/airspeed_kts_{p}", ASI_KEYS)]),
        dict(id=f"ai_{side}", type="ai", pos=(cx[1], 0.172), r=0.043, cell=1, card_cell=2,
             roll=f"sim/cockpit2/gauges/indicators/roll_vacuum_deg_{p}",
             pitch=f"sim/cockpit2/gauges/indicators/pitch_vacuum_deg_{p}"),
        dict(id=f"turn_{side}", type="turn", pos=(cx[2], 0.150), r=0.041, cell=3,
             # dataref is X-Plane's needle deflection: ~35 for a standard-rate (3 deg/s) turn,
             # mapped onto the dial's +-18 deg standard-rate marks
             needles=[("turn", 0.90, f"sim/cockpit2/gauges/indicators/turn_rate_heading_deg_{p}",
                       k((-117, -60), (117, 60)))],
             ball=("sim/cockpit2/gauges/indicators/slip_deg", k((-10, -0.022), (10, 0.022)))),
        dict(id=f"alt_{side}", type="alt", pos=(cx[0], 0.040), r=0.041, cell=4,
             needles=[("short", 0.62, f"sim/cockpit2/gauges/indicators/altitude_ft_{p}",
                       k((0, 0), (10000 * FT_PER_M, 360))),
                      ("long", 0.92, f"sim/cockpit2/gauges/indicators/altitude_ft_{p}",
                       k((0, 0), (10000 * FT_PER_M, 3600)))]),
        dict(id=f"dg_{side}", type="dg", pos=(cx[1], 0.030), r=0.041, cell=6, card_cell=5,
             card=(f"sim/cockpit2/gauges/indicators/heading_electric_deg_mag_{p}", k((0, 0), (360, -360)))),
        dict(id=f"vsi_{side}", type="vsi", pos=(cx[2], 0.030), r=0.041, cell=7,
             needles=[("long", 0.92, f"sim/cockpit2/gauges/indicators/vvi_fpm_{p}", VSI_KEYS)]),
    ]


GAUGES = flight_panel(-0.355, "L") + flight_panel(0.355, "R") + [
    dict(id="rpm", type="rpm", pos=(-0.100, 0.165), r=0.045, cell=8,
         needles=[("fat", 0.90, "sim/cockpit2/engine/indicators/engine_speed_rpm[0]",
                   k((0, 197), (3500, 510)))]),
    # twin fuel gauges in one oval bezel ("BENS." / "LITR."): V = vasen (left tank), O = oikea (right)
    # non-linear scale read from photo SF-8: 0, 10, (20), 30, (40), (50), 60, (70), 80 litres
    dict(id="fuel_L", type="fuel", label="V", pos=(-0.026, 0.185), r=0.021, cell=9, bezel=False,
         needles=[("long", 0.80, "sim/cockpit2/fuel/fuel_quantity[0]", FUEL_KEYS)]),
    dict(id="fuel_R", type="fuel", label="O", pos=(0.026, 0.185), r=0.021, cell=10, bezel=False,
         needles=[("long", 0.80, "sim/cockpit2/fuel/fuel_quantity[1]", FUEL_KEYS)]),
    dict(id="oil", type="oil", pos=(0.100, 0.165), r=0.045, cell=11,
         needles=[("long", 0.80, "sim/cockpit2/engine/indicators/oil_temperature_deg_C[0]",
                   k((40, 200), (120, 340))),
                  ("long", 0.80, "sim/cockpit2/engine/indicators/oil_pressure_psi[0]",
                   k((1 * PSI_PER_KP, 160), (7 * PSI_PER_KP, 20)))]),
    dict(id="mp", type="mp", pos=(-0.100, 0.055), r=0.035, cell=12,
         needles=[("long", 0.88, "sim/cockpit2/engine/indicators/MPR_in_hg[0]",
                   k((0, -180), (2 * INHG_PER_ATA, 180)))]),
    dict(id="carb", type="carb", pos=(0.000, 0.055), r=0.035, cell=13,
         needles=[("long", 0.88, "sim/cockpit2/engine/indicators/carburetor_temperature_C[0]",
                   k((-40, -70), (60, 80)))]),
    dict(id="cht", type="cht", pos=(0.100, 0.055), r=0.035, cell=14,
         needles=[("long", 0.88, "sim/cockpit2/engine/indicators/CHT_deg_C[0]",
                   k((0, -75), (300, 75)))]),
    dict(id="rmi", type="rmi", pos=(-0.305, -0.105), r=0.040, cell=16, card_cell=15,
         card=("sim/cockpit2/gauges/indicators/heading_electric_deg_mag_pilot", k((0, 0), (360, -360))),
         needles=[("adf", 0.92, "sim/cockpit2/radios/indicators/adf1_relative_bearing_deg",
                   k((-180, -180), (180, 180)))]),
]

# --------------------------------------------------------------------------- panel plates / placards
# (id, cell, (x, z) centre, (w, h) m) — textures drawn by make_cockpit_tex.py
# plates: drawn into the top part of their cell with the plate's aspect ratio (w >= h)
PLATES = [
    ("switch_panel", 17, (0.0, -0.065), (0.30, 0.085)),
    ("adf_box", 18, (-0.470, -0.105), (0.15, 0.075)),
    ("ign_panel", 19, (0.0, -0.170), (0.17, 0.085)),
    ("brake_placard", 20, (0.150, -0.170), (0.11, 0.085)),
    ("no_smoking", 21, (0.400, -0.165), (0.12, 0.060)),
    ("ahto_placard", 22, (-0.065, 0.240), (0.075, 0.035)),
    ("fuel_bens", 23, (0.0, 0.205), (0.022, 0.008)),           # text between the twin fuel dials
    ("fuel_litr", 24, (0.0, 0.165), (0.022, 0.008)),
]
CUTOUT_PLATES = set()
PLATES.append(("carb_plate", 27, (0.275, -0.116), (0.080, 0.022)))
FUEL_SELECTOR = dict(pos=(0.275, -0.205), r=0.034, cell=26)
# fuel_tank_selector: 0 none, 1 left, 2 centre (unused), 3 right, 4 all -> pointer angle (clockwise from 12)
FUEL_SEL_KEYS = [(0, 180), (1, 270), (2, 315), (3, 450), (4, 360)]
