"""Build 'Saab 91D Safir.acf' from Laminar's RV-10 template + the Safir data in SPEC.md.

Coordinates (see SPEC.md): z = TCDS station (mm) / 304.8, aft positive; y = 0 at thrust line;
x right positive. All .acf lengths are feet, weights pounds.

Usage:  .venv/bin/python tools/build_acf.py [output.acf]
"""
from __future__ import annotations

import math
import re
import sys
from pathlib import Path

from acf import Acf

XP = Path("/Users/mrauhala/X-Plane 12")
TEMPLATE = XP / "Aircraft/Laminar Research/Van's Aircraft RV-10/RV-10.acf"
OUT = XP / "Aircraft/Saab 91D Safir/Saab 91D Safir.acf"

M = 1 / 0.3048          # metres -> feet
KG = 2.20462            # kg -> lb


def sta(mm: float) -> float:
    """TCDS station in mm -> acf z (ft)."""
    return mm / 304.8


# --------------------------------------------------------------------------- geometry (metres)
WING = dict(
    root_le_sta=1947.0,      # LE at centreline (extrapolated), Sta mm
    c_root=1.814, c_tip=0.730, half_span=5.30,
    le_sweep_mm_per_m=80.6,  # LE moves aft 80.6 mm per metre of span
    dihedral=5.0, inc_root=4.0, inc_tip=2.0,
    y_root=-0.427,           # chord line at centreline, m below thrust line
    flap_span=(0.62, 2.75), ail_span=(2.76, 5.15),
)
HSTAB = dict(root_le_sta=6567.0, c_root=1.056, c_tip=0.800, half_span=1.50,
             tip_le_sta=6740.0, y=0.10, inc=2.0)
# Fin root taken down to the tail cone (rudder reaches the bottom of the tail); the front of the
# root is buried in the fuselage. Tip unchanged (y = 1.54 m, LE Sta 6744, chord 0.89 m).
VSTAB = dict(root_le_sta=6574.0, c_root=1.42, c_tip=0.89, height=1.26,
             tip_le_sta=6744.0, y_root=0.28)

# Fuselage sections: (Sta mm, top m, bottom m, half-width m), relative to thrust line.
FUSELAGE = [
    (-25, 0.00, 0.00, 0.00),     # spinner tip
    (60, 0.09, -0.09, 0.09),
    (200, 0.15, -0.15, 0.15),    # spinner back / prop plane
    (260, 0.17, -0.40, 0.39),    # cowl face
    (500, 0.205, -0.58, 0.45),
    (1000, 0.27, -0.68, 0.50),
    (1500, 0.33, -0.72, 0.56),   # windshield base
    (2000, 0.65, -0.70, 0.62),
    (2500, 0.665, -0.705, 0.625),
    (3000, 0.67, -0.68, 0.62),
    (3500, 0.665, -0.56, 0.60),
    (4000, 0.645, -0.47, 0.51),
    (4700, 0.585, -0.37, 0.40),
    (5400, 0.53, -0.26, 0.30),
    (6100, 0.50, -0.15, 0.21),
    (6800, 0.47, -0.05, 0.13),
    (7500, 0.40, 0.05, 0.07),
    (7980, 0.25, 0.18, 0.00),    # tail end
]

ENGINE = dict(type="RCP_CRB", hp=180.0, cyl=4, rpm_red=2700, rpm_green_lo=1900,
              rpm_idle=600, rpm_gov_min=1800, prop_sta=250.0)
PROP = dict(radius=0.94, blades=2, min_pitch=10.0, max_pitch=25.0, des_rpm=2450, des_kts=120)

# Gear: attach point (x, y, Sta) in m / mm, extended leg length m, tyre radius m
GEAR = {
    0: dict(x=0.0, y=-0.45, sta=1400, leg=0.68, tyre_r=0.19, tyre_hw=0.075, brakes=0, steer=True,
            lonR=-90.0),                # retracts aft (user) into the centre housing between the pilots' feet
    1: dict(x=-0.89, y=-0.35, sta=2950, leg=0.54, tyre_r=0.238, tyre_hw=0.08, brakes=1, steer=False,
            lonR=0.0, latR=90.0),       # retracts inward (three-view: wheels stowed at +-0.29 m)
    2: dict(x=0.89, y=-0.35, sta=2950, leg=0.54, tyre_r=0.238, tyre_hw=0.08, brakes=1, steer=False,
            lonR=0.0, latR=-90.0),
}

# Fuselage drag coefficient: lumps cooling, interference, rivets, gaps (tuned to Vmax ~143 kt)
BODY_CD = 0.183

WEIGHTS = dict(empty_kg=750.0, max_kg=1205.0, fuel_kg=160 * 0.72,
               cg_sta=2250.0, cg_fwd=2208.0, cg_aft=2510.0, cg_y=-0.15)

SPEEDS_KT = dict(Vso=54, Vs=59, Vfe1=86, Vfem=83, Vle=120, Vno=140, Vne=185, Vx=60, Vy=83, Vbg=81)

PAYLOAD = [  # name, Sta mm, y m, max kg
    ("Front Seats", 2445, -0.20, 200),
    ("Rear Seats", 3500, -0.20, 200),
    ("Baggage", 3950, -0.30, 20),
]


# Misc objects (paths relative to <aircraft>/objects). flags 24 = exterior object (as Laminar's).
EXTERIOR_OBJS = ["safir_exterior.obj"]
# (file relative to objects/, flags): 24 = exterior, 6157 = 3D cockpit (as Laminar's L-5 / C172)
# interior first so the exterior's blended canopy glass draws over it; 9 = inside + outside (as Laminar's
# inn_*.obj), 24 = exterior, 6157 = the 3D cockpit object (click targets only, as Laminar's)
# glass last with Laminar's exterior-glass flags (8194, as their glass_out.obj)
# flags as Laminar's C172: 1033 cockpit interior, 1080 fuselage/exterior, 64 lights-only, 8194 outside glass.
# (Without the 1024 bit the exterior wing bled through the cabin walls in the cockpit view.)
# safir_cabin.obj: the painted cabin surfaces (walls, floor, panels, seats), same flags as the interior
MISC_OBJS = [("../Saab 91D Safir_cockpit.obj", 6157), ("safir_interior.obj", 1033), ("safir_cabin.obj", 1033),
             ("safir_exterior.obj", 1080),
             ("safir_lights.obj", 64), ("safir_glass.obj", 8194), ("safir_glass_inner.obj", 3)]


def write_lights_obj(path: Path) -> None:
    """Light-only OBJ (X-Plane lights.txt parameters). OBJ frame: x right, y up, z aft = Sta/1000.
    Positions match the light housings in blender/build_exterior.py (build_details)."""
    tan_d = math.tan(math.radians(5.0))                               # wing dihedral
    tip_y = -0.373 + (5.30 - 0.62) * tan_d                            # wing-tip nav lights, Sta 2420
    pod_y = -0.373 + (3.55 - 0.62) * tan_d - 0.10                     # landing-light pods, lens Sta 2045
    L = []

    def light(name, x, y, z, *params):
        L.append(f"LIGHT_PARAM {name} {x:.3f} {y:.3f} {z:.3f} " + " ".join(f"{v:g}" for v in params))

    # navigation lights: SIZE DIR_MAG (directional), plus coloured spill (R G B INDEX SIZE DX DY DZ WIDTH)
    light("airplane_nav_left_size", -5.335, tip_y, 2.42, 0.30, 1)
    light("airplane_nav_sp", -5.335, tip_y, 2.42, 0.90, 0.10, 0.00, 0, 5, -1, 0, 0, 0.5)
    light("airplane_nav_right_size", 5.335, tip_y, 2.42, 0.30, 1)
    light("airplane_nav_sp", 5.335, tip_y, 2.42, 0.02, 0.74, 0.36, 0, 5, 1, 0, 0, 0.5)
    light("airplane_nav_tail_size", 0.0, 0.36, 8.01, 0.25, 1)
    light("airplane_nav_sp", 0.0, 0.36, 8.01, 0.95, 0.82, 0.72, 0, 3, 0, 0, 1, 0.14)
    # landing lights (LASKUVALO VAS / OIK = landing_lights_switch[0] / [1]): DX DY DZ INDEX SIZE; spill R G B INDEX SIZE WIDTH
    for x, idx in ((-3.55, 0), (3.55, 1)):
        light("airplane_landing_core", x, pod_y, 2.04, 0, 0, -1, idx, 0.35)
        light("airplane_landing_glow", x, pod_y, 2.04, 0, 0, -1, idx, 0.45)
        light("airplane_landing_flare", x, pod_y, 2.04, 0, 0, -1, idx, 0.9)
        light("airplane_landing_sp", x, pod_y, 2.04, 1, 1, 1, idx, 180, 0.9)
    path.write_text("I\n800\nOBJ\n\nPOINT_COUNTS 0 0 0 0\n\n" + "\n".join(L) + "\n")

# --------------------------------------------------------------------------- helpers
def attach_objects(a: Acf, objs):
    for i, (f, flags) in enumerate(objs):
        p = f"_obja/{i}/"
        for k, v in {"_obj_flags": flags, "_v10_att_body": -1, "_v10_att_file_stl": f, "_v10_att_gear": -1,
                     "_v10_att_phi_ref": 0.0, "_v10_att_psi_ref": 0.0, "_v10_att_the_ref": 0.0,
                     "_v10_att_wing": -1, "_v10_att_x_acf_prt_ref": 0.0, "_v10_att_y_acf_prt_ref": 0.0,
                     "_v10_att_z_acf_prt_ref": 0.0, "_v10_is_internal": 0, "_v10_steers_with_gear": 0}.items():
            a.set(p + k, v, must_exist=False)
    a.set("_obja/count", len(objs), must_exist=False)



def quarter_chord_panel(le_root_sta, c_root, le_tip_sta, c_tip, span):
    """Return (root QC Sta mm, QC sweep deg) for a trapezoid panel."""
    qc_root = le_root_sta + 250 * c_root
    qc_tip = le_tip_sta + 250 * c_tip
    return qc_root, math.degrees(math.atan2((qc_tip - qc_root) / 1000, span))


def set_wing(a: Acf, w: int, *, x, y, z, semilen_ft, c_root_ft, c_tip_ft, sweep, dihed, inc,
             els, afl, surfaces, right_mult, visible=True):
    p = f"_wing/{w}/"
    a.set(p + "_part_x", x)
    a.set(p + "_part_y", y)
    a.set(p + "_part_z", z)
    a.set(p + "_semilen_SEG", semilen_ft)
    a.set(p + "_Croot", c_root_ft)
    a.set(p + "_Ctip", c_tip_ft)
    a.set(p + "_sweep_design", sweep)
    a.set(p + "_dihed_design", dihed)
    a.set(p + "_is_right_mult", right_mult)
    a.set(p + "_els", els)
    a.set(p + "_part_specs_invis", 0 if (visible and not EXTERIOR_OBJS) else 1)
    for i, f in enumerate(afl, start=1):
        a.set(p + f"_afl_file_{i}", f)
    # per-element incidence (10 slots; only the first `els` are used)
    for e in range(10):
        t = (e + 0.5) / els if e < els else 1.0
        a.set(p + f"_incidence/{e}", inc[0] + (inc[1] - inc[0]) * t)
    # per-element control-surface flags
    for surf in ("ailn1", "ailn2", "flap1", "flap2", "elev1", "elev2", "rudd1", "rudd2",
                 "spoi1", "spoi2", "yawbr", "sbrk1", "sbrk2"):
        for e in range(10):
            key = p + f"_{surf}/{e}"
            if key in a:
                a.set(key, 1 if e in surfaces.get(surf, ()) else 0)
    # rib chord distribution (11 ribs at element boundaries), linear taper
    for r in range(11):
        t = r / 10
        if p + f"_chord_for_RIB/{r}" in a:
            a.set(p + f"_chord_for_RIB/{r}", c_root_ft + (c_tip_ft - c_root_ft) * t)
            a.set(p + f"_c_rat_for_RIB/{r}", 1.0)
            a.set(p + f"_c_off_for_RIB/{r}", 0.0)


def elements_in(span_range, half_span, els):
    """Element indices whose centres fall inside a spanwise range (m from centreline)."""
    w = half_span / els
    return {e for e in range(els) if span_range[0] <= (e + 0.5) * w <= span_range[1]}


def superellipse_section(top, bot, hw, n=2.6, npts=9):
    """9 points on the right half, top-centre to bottom-centre: list of (x, y) in m."""
    mid, hh = (top + bot) / 2, (top - bot) / 2
    pts = []
    for k in range(npts):
        th = math.pi * k / (npts - 1)
        s, c = math.sin(th), math.cos(th)
        x = hw * (abs(s) ** (2 / n))
        y = mid + hh * math.copysign(abs(c) ** (2 / n), c)
        pts.append((x, y))
    return pts


# --------------------------------------------------------------------------- build
def build(out: Path) -> None:
    a = Acf.load(TEMPLATE)

    # ---- identity
    for k, v in {
        "acf/_name": "Saab 91D Safir", "acf/_ICAO": "SB91", "acf/_manufacturer": "Saab",
        "acf/_studio": "", "acf/_author": "", "acf/_tailnum": "SAFIR", "acf/_callsign": "Safir",
        "acf/_is_experimental": 0, "acf/_is_general_aviation": 1, "acf/_has_TCAS": 0,
        "acf/_g1000_keyboard_EQ": 0, "acf/_EFIS2_on_avio": 0,
    }.items():
        a.set(k, v)

    # ---- drop the RV-10's attached OBJs, wingtip panels and wheel-pant bodies
    a.delete_prefix("_obja/")
    attach_objects(a, MISC_OBJS)
    for w in (2, 3):
        a.delete_prefix(f"_wing/{w}/")
    for b in (29, 30, 31):
        a.delete_prefix(f"_body/{b}/")

    # ---- main wing (parts 0 = left, 1 = right)
    W = WING
    tip_le = W["root_le_sta"] + W["le_sweep_mm_per_m"] * W["half_span"]
    qc_root, qc_sweep = quarter_chord_panel(W["root_le_sta"], W["c_root"], tip_le, W["c_tip"],
                                            W["half_span"])
    semilen = W["half_span"] / (math.cos(math.radians(W["dihedral"])) * math.cos(math.radians(qc_sweep)))
    els = 10
    surfaces = {"flap1": elements_in(W["flap_span"], W["half_span"], els),
                "ailn1": elements_in(W["ail_span"], W["half_span"], els)}
    for w, mult in ((0, -1.0), (1, 1.0)):
        set_wing(a, w, x=0.0, y=W["y_root"] * M, z=sta(qc_root), semilen_ft=semilen * M,
                 c_root_ft=W["c_root"] * M, c_tip_ft=W["c_tip"] * M, sweep=qc_sweep,
                 dihed=W["dihedral"], inc=(W["inc_root"], W["inc_tip"]), els=els,
                 afl=("Safir NACA 23018.afl", "Safir NACA 23018.afl", "Safir NACA 4412.afl"),
                 surfaces=surfaces, right_mult=mult)
        # airfoil spanwise blend: 23018 inboard half, blending to 4412 at the tip
        for k, v in (("_foil_rat_rot", 0.0), ("_foil_rat_mid_inner", 0.0),
                     ("_foil_rat_mid_outer", 0.5), ("_foil_rat_tip", 1.0)):
            a.set(f"_wing/{w}/{k}", v)

    # ---- horizontal stabiliser (part 8, X-Plane mirrors it)
    H = HSTAB
    qc_h, sw_h = quarter_chord_panel(H["root_le_sta"], H["c_root"], H["tip_le_sta"], H["c_tip"],
                                     H["half_span"])
    for w, mult in ((8, -1.0), (9, 1.0)):      # 8 = left half, 9 = right half
        set_wing(a, w, x=0.0, y=H["y"] * M, z=sta(qc_h),
                 semilen_ft=H["half_span"] / math.cos(math.radians(sw_h)) * M,
                 c_root_ft=H["c_root"] * M, c_tip_ft=H["c_tip"] * M, sweep=sw_h, dihed=0.0,
                 inc=(H["inc"], H["inc"]), els=4, afl=("NACA 0012 (symmetrical).afl",) * 3,
                 surfaces={"elev1": {0, 1, 2, 3}}, right_mult=mult)

    # ---- vertical stabiliser (part 10)
    V = VSTAB
    qc_v, sw_v = quarter_chord_panel(V["root_le_sta"], V["c_root"], V["tip_le_sta"], V["c_tip"],
                                     V["height"])
    set_wing(a, 10, x=0.0, y=V["y_root"] * M, z=sta(qc_v), semilen_ft=V["height"] / math.cos(math.radians(sw_v)) * M,
             c_root_ft=V["c_root"] * M, c_tip_ft=V["c_tip"] * M, sweep=sw_v, dihed=90.0,
             inc=(0.0, 0.0), els=4, afl=("NACA 0012 (symmetrical).afl",) * 3,
             surfaces={"rudd1": {0, 1, 2, 3}}, right_mult=1.0)

    # ---- control surfaces (chord ratios, deflections)
    for k, v in {
        "acf/_ailn1_cratR": 0.28, "acf/_ailn1_cratT": 0.28, "acf/_ailn1_up": 20.0, "acf/_ailn1_dn": 15.0,
        "acf/_flap1_cratR": 0.20, "acf/_flap1_cratT": 0.20,
        "acf/_elev1_cratR": 0.45, "acf/_elev1_cratT": 0.45, "acf/_elev1_up": 25.0, "acf/_elev1_dn": 15.0,
        "acf/_rudd1_cratR": 0.55, "acf/_rudd1_cratT": 0.55, "acf/_rudd1_lf": 25.0, "acf/_rudd1_rt": 25.0,
        # split flaps: more drag and nose-down moment than the RV-10's plain flaps
        "acf/_flap1_cl": 0.85, "acf/_flap1_cd": 0.11, "acf/_flap1_cm": -0.25,
        "acf/_flap_detents": 2, "acf/_flap_ext_time": 6.0, "acf/_flap_ret_time": 6.0,
    }.items():
        a.set(k, v)
    a.set_array("acf/_flap1_dn", [0.0, 17.0, 43.0] + [0.0] * 9)

    # ---- fuselage (body 0)
    a.set("_body/0/_part_x", 0.0)
    a.set("_body/0/_part_y", 0.0)
    a.set("_body/0/_part_z", 0.0)
    a.set("_body/0/_part_specs_invis", 0 if not EXTERIOR_OBJS else 1)
    a.set("_body/0/_part_rad", 0.625 * M)
    a.set("_body/0/_part_cd", BODY_CD)
    n_st = len(FUSELAGE)
    a.set("_body/0/_s_dim", n_st)
    a.set("_body/0/_r_dim", 18)
    geo = {}
    for i, (s, top, bot, hw) in enumerate(FUSELAGE):
        right = superellipse_section(top, bot, hw)
        ring = right + [(-x, y) for (x, y) in reversed(right)]   # j 0..8 right, 9..17 left
        for j, (x, y) in enumerate(ring):
            geo[(i, j)] = (x * M, y * M, sta(s))
    for k in a.keys(r"^_body/0/_geo_xyz/\d+,\d+,\d$"):
        i, j, c = map(int, re.search(r"(\d+),(\d+),(\d)$", k).groups())
        a.set(k, geo[(i, j)][c] if (i, j) in geo else 0.0)

    # ---- engine and propeller
    E, P = ENGINE, PROP
    for k, v in {
        "_engn/0/_type": E["type"], "_engn/0/_power_max_limit": E["hp"], "acf/_power_max_limit": E["hp"],
        "acf/_num_cylinders": E["cyl"],
        "_engn/0/_RSC_redline_ENGN": E["rpm_red"], "_engn/0/_RSC_max_pwr_ENGN": E["rpm_red"],
        "acf/_RSC_redline_ENGN": E["rpm_red"], "acf/_RSC_maxgreen_ENGN": E["rpm_red"],
        "acf/_RSC_mingreen_ENGN": E["rpm_green_lo"], "acf/_RSC_idlespeed_ENGN": E["rpm_idle"],
        "acf/_RSC_mingov_ENGN": E["rpm_gov_min"],
        "_engn/0/_part_x": 0.0, "_engn/0/_part_y": 0.0, "_engn/0/_part_z": sta(E["prop_sta"]),
        "_blad/0/_part_x": 0.0, "_blad/0/_part_y": 0.0, "_blad/0/_part_z": sta(E["prop_sta"]),
        "_blad/0/_semilen_SEG": P["radius"] * M - 0.13,
        "_prop/0/_num_blades": float(P["blades"]), "_prop/0/_prop_type": 1,
        "_prop/0/_min_pitch": P["min_pitch"], "_prop/0/_max_pitch": P["max_pitch"],
        "_prop/0/_des_rpm_prp": float(P["des_rpm"]), "_prop/0/_des_kts_acf": float(P["des_kts"]),
        "acf/_snd_rpm_eng": 2450.0, "acf/_snd_rpm_prp": 2450.0,
    }.items():
        a.set(k, v)
    a.set_array("_engn/0/_exhaust_os_xyz", [0.0, -1.7, 3.0])

    # ---- landing gear (retractable tricycle)
    for g, d in GEAR.items():
        p = f"_gear/{g}/"
        for k, v in {
            "_gear_x": d["x"] * M, "_gear_y": d["y"] * M, "_gear_z": sta(d["sta"]),
            "_leg_len": d["leg"] * M, "_tire_radius": d["tyre_r"] * M, "_tire_swidth": d["tyre_hw"] * M,
            "_latE": 0.0, "_lonE": 0.0, "_latR": d.get("latR", 0.0), "_lonR": d["lonR"],
            "_gear_can_retract": 1, "_cyc_time": 8.0, "_gear_brakes": d["brakes"],
            "_gear_castors": 0, "_steerdeg_lospeed": 20.0 if d["steer"] else 0.0,
            "_steerdeg_hispeed": 8.0 if d["steer"] else 0.0, "_gear_renders_geo": 0,
        }.items():
            a.set(p + k, v)
    a.set("acf/_gear_warn_below_kias", 80.0)

    # ---- weights, CG, fuel, payload
    Wt = WEIGHTS
    a.set("acf/_m_empty", Wt["empty_kg"] * KG)
    a.set("acf/_m_max", Wt["max_kg"] * KG)
    a.set("acf/_m_fuel_max_tot", Wt["fuel_kg"] * KG)
    a.set("acf/_cgZ", sta(Wt["cg_sta"]))
    a.set("acf/_cgZ_fwd", sta(Wt["cg_fwd"]))
    a.set("acf/_cgZ_aft", sta(Wt["cg_aft"]))
    a.set("acf/_cgY", Wt["cg_y"] * M)
    for t, x in ((0, -1.2), (1, 1.2)):
        for base in ("acf/_tank_xyz", "acf/_tank_xyz_full"):
            a.set(f"{base}/{t},0", x * M)
            a.set(f"{base}/{t},1", -0.40 * M)
            a.set(f"{base}/{t},2", sta(2450))
    for i, (name, s, y, kg) in enumerate(PAYLOAD):
        a.set(f"acf/_fixed_name/{i}", name)
        a.set(f"acf/_fixed_ref/{i},0", 0.0)
        a.set(f"acf/_fixed_ref/{i},1", y * M)
        a.set(f"acf/_fixed_ref/{i},2", sta(s))
        a.set(f"acf/_fixed_max/{i}", kg * KG)

    # ---- V-speeds and limits
    for k, v in SPEEDS_KT.items():
        a.set(f"acf/_{k}_kts", float(v))
    a.set("acf/_Gpos", 6.0)
    a.set("acf/_Gneg", 3.0)

    # ---- pilot eye point (left front seat)
    a.set_array("acf/_pe_xyz", [-0.30 * M, 0.40 * M, sta(2430)])     # matches blender/build_cockpit.py EYE

    # ---- panels: start empty (no 2D/3D panel yet)
    a.trailer = ["PROPERTIES_END", "PANEL_2D_BEGIN", "PANEL_2D_END", "PANEL_3D_BEGIN", "PANEL_3D_END", ""]

    out.parent.mkdir(parents=True, exist_ok=True)
    a.save(out)
    write_lights_obj(out.parent / "objects" / "safir_lights.obj")

    # ---- report
    print(f"wrote {out}")
    print(f"wing: QC root Sta {qc_root:.0f} mm, QC sweep {qc_sweep:.2f} deg, semilen {semilen:.3f} m, "
          f"flap els {sorted(surfaces['flap1'])}, aileron els {sorted(surfaces['ailn1'])}")
    print(f"hstab: QC Sta {qc_h:.0f}, sweep {sw_h:.2f}; vstab: QC Sta {qc_v:.0f}, sweep {sw_v:.2f}")
    area = (W["c_root"] + W["c_tip"]) * W["half_span"]
    print(f"wing area (trapezoid, incl. fuselage) {area:.2f} m2, AR {(2 * W['half_span']) ** 2 / area:.2f}")


if __name__ == "__main__":
    build(Path(sys.argv[1]) if len(sys.argv) > 1 else OUT)
