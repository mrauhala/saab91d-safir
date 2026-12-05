"""Shared cockpit definition (pure Python: used by tools/make_cockpit_tex.py and blender/build_cockpit.py).

Instrument panel reference plane = Sta PANEL_STA facing aft (towards the pilot). Panel coords (x right, z up) are
aircraft metres: x from the centreline, z from the thrust line; depth d is metres in front of the plane (towards the
pilot, Sta = PANEL_STA + 1000 d). The panel sections (PANELS) stand at different depths on a black backboard.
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
    "panel_grey": (0, (56, 60, 70)), "panel_dark": (1, (34, 36, 38)), "glareshield": (2, (19, 19, 20)),
    "wall": (3, (104, 120, 134)), "floor": (4, (22, 22, 23)), "seat": (5, (150, 182, 204)),
    "belt": (6, (196, 140, 130)), "metal": (7, (160, 162, 166)), "tube": (8, (182, 184, 188)),
    "wood": (9, (176, 120, 60)), "black": (10, (14, 14, 15)), "lever_red": (11, (160, 24, 20)),
    "lever_blue": (12, (24, 60, 150)), "bezel": (13, (12, 12, 13)), "roof": (14, (176, 178, 176)),
    "frame": (15, (150, 152, 156)), "placard": (16, (10, 10, 10)), "white": (17, (230, 230, 226)),
    "lamp_green": (18, (34, 96, 50)), "lamp_red": (19, (170, 30, 25)), "lamp_amber": (20, (190, 140, 20)),
    "needle_white": (21, (238, 238, 232)), "needle_yellow": (22, (236, 196, 72)), "symbol": (23, (240, 218, 150)),
    "hub": (24, (20, 20, 21)), "lubber": (25, (240, 150, 40)), "console": (26, (196, 198, 194)),
    # photo SF-8: black backboard behind the raised panels, light-grey lower panel, off-white cover (lower right)
    "backboard": (27, (21, 21, 22)), "lower_panel": (28, (146, 149, 148)), "cover": (29, (190, 192, 191)),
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
# --------------------------------------------------------------------------- panel sections (photo SF-8)
# The panel is not one flat sheet: separate raised panels sit on a black backboard at different depths.
# d = metres in front of the panel plane PANEL_STA (towards the pilot). Gauges sit FACE behind the face of their
# panel, in round holes with a rounded lip; a gauge's "d" moves its whole instrument plane.
FACE = 0.010                   # panel face in front of its instrument plane
D_BACK = -0.035                # black backboard (and the coaming lip at its top)
D_LOWER = -0.028               # light-grey lower panel sheet
D_ENGINE = -0.022              # instrument plane of the engine panel (it stands back from the flight panels)
D_RADIO = -0.022               # instrument plane of the radio sub-panel (radio compass)
FLIGHT_XC = 0.345              # flight panel centres (x = -+FLIGHT_XC)


def backboard_top(x):
    """Top edge of the backboard (z) - follows the coaming; its rolled lip hangs ~26 mm below it."""
    return 0.31 - 0.04 * x * x


# raised panels: box (x0, z0, x1, z1), corner radii (bottom-right, top-right, top-left, bottom-left), face depth d,
# back depth (what it stands on), rounded front-edge radius, colour; bosses (x, z, r) = soft domes on the face
def _flight_box(xc):
    big, small = 0.13, 0.05                       # the outboard top corner follows the coaming curve
    tr, tl = (small, big) if xc < 0 else (big, small)
    return dict(box=(xc - 0.20, -0.030, xc + 0.20, 0.275), radii=(0.025, tr, tl, 0.025), d=FACE, back=D_BACK,
                edge=0.010, colour="panel_grey",
                bosses=[(xc - 0.071, 0.193, 0.012), (xc + 0.071, 0.193, 0.012),
                        (xc - 0.070, 0.040, 0.012), (xc + 0.070, 0.040, 0.012)],
                recesses=[(xc + 0.055, 0.103, 0.012), (xc, 0.113, 0.007)])   # caging knob cup, AI pitch knob


PANELS = {
    "flight_L": _flight_box(-FLIGHT_XC),
    "flight_R": _flight_box(FLIGHT_XC),
    "engine": dict(box=(-0.137, 0.078, 0.137, 0.275), radii=(0.025,) * 4, d=D_ENGINE + FACE, back=D_BACK,
                   edge=0.008, colour="panel_grey", bosses=[(-0.045, 0.158, 0.011), (0.040, 0.158, 0.011)]),
    "switch_box": dict(box=(-0.122, -0.020, 0.122, 0.070), radii=(0.008,) * 4, d=0.0, back=D_BACK, edge=0.004,
                       colour="panel_grey"),
    "ign_box": dict(box=(-0.090, -0.135, 0.090, -0.032), radii=(0.008,) * 4, d=0.0, back=D_LOWER, edge=0.004,
                    colour="panel_grey"),
    "lower_centre": dict(box=(-0.085, -0.270, 0.085, -0.145), radii=(0.006,) * 4, d=D_LOWER + 0.005,
                         back=D_LOWER, edge=0.002, colour="panel_grey"),
    "radio": dict(box=(-0.530, -0.165, -0.310, -0.004), radii=(0.010,) * 4, d=D_RADIO + FACE, back=D_LOWER,
                  edge=0.003, colour="panel_grey"),
    "brake_box": dict(box=(0.105, -0.170, 0.225, -0.049), radii=(0.006,) * 4, d=0.0, back=D_LOWER, edge=0.003,
                      colour="black"),
    "cover": dict(box=(0.240, -0.205, 0.515, -0.045), radii=(0.012,) * 4, d=D_LOWER + 0.006, back=D_LOWER,
                  edge=0.004, colour="cover"),
}


def panel_of(x, z):
    """Name of the raised panel whose box contains (x, z), or None."""
    for name, p in PANELS.items():
        x0, z0, x1, z1 = p["box"]
        if x0 < x < x1 and z0 < z < z1:
            return name
    return None


# --------------------------------------------------------------------------- gauges
# Each gauge: type (face drawing), pos (x, z), r (face radius m), cell (face texture), d (instrument plane),
# needles: (sprite, length as fraction of r, dataref, keys[(value, angle)])
# Sizes / spacing measured on photo SF-8 against the 3 1/8" instruments: the horizon is the big one.
def flight_panel(xc: float, side: str):
    p = "pilot" if side == "L" else "copilot"
    cx = [xc - 0.126, xc, xc + 0.126]
    return [
        dict(id=f"asi_{side}", type="asi", pos=(cx[0], 0.160), r=0.037, cell=0,
             needles=[("long", 0.92, f"sim/cockpit2/gauges/indicators/airspeed_kts_{p}", ASI_KEYS)]),
        dict(id=f"ai_{side}", type="ai", pos=(cx[1], 0.175), r=0.046, cell=1, card_cell=2,
             roll=f"sim/cockpit2/gauges/indicators/roll_vacuum_deg_{p}",
             pitch=f"sim/cockpit2/gauges/indicators/pitch_vacuum_deg_{p}"),
        dict(id=f"turn_{side}", type="turn", pos=(cx[2], 0.155), r=0.037, cell=3,
             # dataref is X-Plane's needle deflection: ~35 for a standard-rate (3 deg/s) turn,
             # mapped onto the dial's +-18 deg standard-rate marks
             needles=[("turn", 0.90, f"sim/cockpit2/gauges/indicators/turn_rate_heading_deg_{p}",
                       k((-117, -60), (117, 60)))],
             ball=("sim/cockpit2/gauges/indicators/slip_deg", k((-10, -0.020), (10, 0.020)))),
        dict(id=f"alt_{side}", type="alt", pos=(cx[0], 0.052), r=0.037, cell=4,
             needles=[("short", 0.62, f"sim/cockpit2/gauges/indicators/altitude_ft_{p}",
                       k((0, 0), (10000 * FT_PER_M, 360))),
                      ("long", 0.92, f"sim/cockpit2/gauges/indicators/altitude_ft_{p}",
                       k((0, 0), (10000 * FT_PER_M, 3600)))]),
        dict(id=f"dg_{side}", type="dg", pos=(cx[1], 0.044), r=0.038, cell=6, card_cell=5,
             card=(f"sim/cockpit2/gauges/indicators/heading_electric_deg_mag_{p}", k((0, 0), (360, -360)))),
        dict(id=f"vsi_{side}", type="vsi", pos=(cx[2], 0.050), r=0.037, cell=7,
             needles=[("long", 0.92, f"sim/cockpit2/gauges/indicators/vvi_fpm_{p}", VSI_KEYS)]),
    ]


GAUGES = flight_panel(-FLIGHT_XC, "L") + flight_panel(FLIGHT_XC, "R") + [
    dict(id="rpm", type="rpm", pos=(-0.082, 0.210), r=0.034, cell=8, d=D_ENGINE,
         needles=[("fat", 0.90, "sim/cockpit2/engine/indicators/engine_speed_rpm[0]",
                   k((0, 197), (3500, 510)))]),
    # twin fuel gauges in one oval bezel ("BENS." / "LITR."): V = vasen (left tank), O = oikea (right)
    # non-linear scale read from photo SF-8: 0, 10, (20), 30, (40), (50), 60, (70), 80 litres
    dict(id="fuel_L", type="fuel", label="V", pos=(-0.017, 0.214), r=0.0135, cell=9, bezel=False, d=D_ENGINE,
         needles=[("long", 0.80, "sim/cockpit2/fuel/fuel_quantity[0]", FUEL_KEYS)]),
    dict(id="fuel_R", type="fuel", label="O", pos=(0.017, 0.214), r=0.0135, cell=10, bezel=False, d=D_ENGINE,
         needles=[("long", 0.80, "sim/cockpit2/fuel/fuel_quantity[1]", FUEL_KEYS)]),
    dict(id="oil", type="oil", pos=(0.082, 0.210), r=0.034, cell=11, d=D_ENGINE,
         needles=[("long", 0.80, "sim/cockpit2/engine/indicators/oil_temperature_deg_C[0]",
                   k((40, 200), (120, 340))),
                  ("long", 0.80, "sim/cockpit2/engine/indicators/oil_pressure_psi[0]",
                   k((1 * PSI_PER_KP, 160), (7 * PSI_PER_KP, 20)))]),
    dict(id="mp", type="mp", pos=(-0.082, 0.122), r=0.026, cell=12, d=D_ENGINE,
         needles=[("long", 0.88, "sim/cockpit2/engine/indicators/MPR_in_hg[0]",
                   k((0, -180), (2 * INHG_PER_ATA, 180)))]),
    dict(id="carb", type="carb", pos=(0.000, 0.122), r=0.026, cell=13, d=D_ENGINE,
         needles=[("long", 0.88, "sim/cockpit2/engine/indicators/carburetor_temperature_C[0]",
                   k((-40, -70), (60, 80)))]),
    dict(id="cht", type="cht", pos=(0.082, 0.122), r=0.026, cell=14, d=D_ENGINE,
         needles=[("long", 0.88, "sim/cockpit2/engine/indicators/CHT_deg_C[0]",
                   k((0, -75), (300, 75)))]),
    dict(id="rmi", type="rmi", pos=(-0.360, -0.085), r=0.032, cell=16, card_cell=15, d=D_RADIO,
         card=("sim/cockpit2/gauges/indicators/heading_electric_deg_mag_pilot", k((0, 0), (360, -360))),
         needles=[("adf", 0.92, "sim/cockpit2/radios/indicators/adf1_relative_bearing_deg",
                   k((-180, -180), (180, 180)))]),
]
FUEL_OVAL = dict(pos=(0.0, 0.214), hw=0.0335, hh=0.0165)     # stadium bezel of the twin fuel gauges


def hole_radius(g):
    """Opening in the panel face for a gauge: the bezel shows as a thin ring inside it."""
    return (1.04 if g["type"] == "ai" else 1.06) * g["r"]


# --------------------------------------------------------------------------- screws (painted, tools/paint_cabin.py)
# (x, z, d, radius, kind): d = depth of the face they sit on. Photo SF-8: four big chrome dome screws on each
# flight panel (two over the horizon, two at the bottom corners) and the engine panel corners; small cadmium
# screws on the boxes, sub-panels and the lower panel.
def _flight_panel_screws(xc):
    return [(xc - 0.080, 0.240), (xc + 0.080, 0.240), (xc - 0.172, -0.010), (xc + 0.172, -0.010)]


def _corners(name, inset=0.008, r=0.0028, kind="small"):
    x0, z0, x1, z1 = PANELS[name]["box"]
    d = PANELS[name]["d"]
    return [(x, z, d, r, kind) for x in (x0 + inset, x1 - inset) for z in (z0 + inset, z1 - inset)]


SCREWS = ([(x, z, FACE, 0.0055, "chrome") for xc in (-FLIGHT_XC, FLIGHT_XC) for x, z in _flight_panel_screws(xc)]
          + [(x, z, D_ENGINE + FACE, 0.005, "chrome") for x in (-0.115, 0.115) for z in (0.097, 0.256)]
          + _corners("switch_box") + _corners("ign_box") + _corners("lower_centre", 0.007)
          + _corners("brake_box", 0.006) + _corners("cover", 0.010, 0.003)
          + [(x, z, PANELS["radio"]["d"], 0.003, "small") for x in (-0.522, -0.318) for z in (-0.040, -0.157)]
          + [(x, -0.258, D_LOWER, 0.003, "small") for x in (-0.50, -0.43, -0.36, -0.29, -0.22, 0.15, 0.22, 0.29,
                                                              0.36, 0.43, 0.50)]
          + [(x, z, D_LOWER, 0.003, "small") for x in (-0.290, -0.105, 0.098, 0.232) for z in (-0.030,)])


# --------------------------------------------------------------------------- panel plates / placards
# (id, cell, (x, z) centre, (w, h) m, d) - textures drawn by make_cockpit_tex.py with the same sizes
# plates: drawn into the top part of their cell with the plate's aspect ratio (w >= h)
PLATES = [
    ("switch_panel", 17, (0.0, 0.025), (0.212, 0.076), 0.0012),
    ("adf_box", 18, (-0.462, -0.085), (0.120, 0.064), 0.0012),
    ("ign_panel", 19, (0.0, -0.0835), (0.165, 0.082), 0.0012),
    ("brake_placard", 20, (0.165, -0.097), (0.110, 0.088), 0.0012),
    ("no_smoking", 21, (0.335, -0.118), (0.120, 0.060), PANELS["cover"]["d"] + 0.0012),
    ("ahto_placard", 22, (-0.040, 0.256), (0.040, 0.022), D_ENGINE + FACE + 0.0012),
    ("pa_paine", 28, (-0.028, 0.184), (0.020, 0.015), D_ENGINE + FACE + 0.0012),
    ("fuel_bens", 23, (0.0, 0.2245), (0.014, 0.005), D_ENGINE + 0.0022),   # text between the twin fuel dials
    ("fuel_litr", 24, (0.0, 0.2035), (0.014, 0.005), D_ENGINE + 0.0022),
    ("carb_plate", 27, (-0.252, -0.076), (0.070, 0.019), D_LOWER + 0.0012),
]
CUTOUT_PLATES = set()
FUEL_SELECTOR = dict(pos=(-0.252, -0.128), r=0.027, cell=26, d=D_LOWER)
CARB_KNOB = (-0.252, -0.053)
# fuel_tank_selector: 0 none, 1 left, 2 centre (unused), 3 right, 4 all -> pointer angle (clockwise from 12)
FUEL_SEL_KEYS = [(0, 180), (1, 270), (2, 315), (3, 450), (4, 360)]

# magnetic compass on the coaming (photo SF-8: black box, the card read through a window facing the pilot):
# a drum turned by the magnetic heading, its aft face at d = MAG_COMPASS["d"] + r
MAG_COMPASS = dict(x=0.050, z=0.344, d=-0.086, r=0.022, h=0.026, cell=29, box_d=(-0.115, -0.055),
                   box_z=(0.308, 0.372), box_hw=0.034, window=(0.021, 0.011))
