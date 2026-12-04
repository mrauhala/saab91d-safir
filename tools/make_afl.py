"""Generate X-Plane .afl airfoil files for the Safir (NACA 23018 root, NACA 4412 tip).

Pre-stall polars come from NeuralFoil (fast XFoil-trained model) with forced early transition
to represent a riveted 1940s production wing. Outside +-20 deg we blend into the post-stall
table of a similar stock X-Plane airfoil, so deep-stall / reverse-flow behaviour stays sane.

Output goes to <aircraft>/airfoils/, which X-Plane searches before the global Airfoils folder.
"""
from __future__ import annotations

import sys
from pathlib import Path

import aerosandbox as asb
import neuralfoil as nf
import numpy as np

XP = Path("/Users/mrauhala/X-Plane 12")
OUTDIR = XP / "Aircraft/Saab 91D Safir/airfoils"

FOILS = {
    # name: (coordinates source, stock base .afl for header/post-stall, thickness)
    "Safir NACA 23018": ("naca23018", "NACA 23016.afl", 0.18),
    "Safir NACA 4412": ("naca4412", "NACA 4418 (hi-lift).afl", 0.12),
}
RE_LIST = [2.0e6, 6.0e6]          # stall-speed and cruise Reynolds numbers for ~1.3 m chord
XTR = 0.20                        # forced transition at 20% chord (rivets, paint, bugs)
BLEND = (16.0, 24.0)              # |alpha| range over which NeuralFoil fades into the base table


def read_afl(path: Path):
    lines = path.read_text().splitlines()
    head = lines[:19]                       # I / version / code / t/c / ? / 14 outline rows
    n_re = int(lines[19].strip())
    tables, i = [], 20
    for _ in range(n_re):
        params = lines[i]
        rows = [tuple(map(float, l.split())) for l in lines[i + 2:i + 2 + 721]]
        tables.append((params, np.array(rows)))
        i += 2 + 721
    return head, tables


def polar(coords: str, re: float, alpha: np.ndarray):
    af = asb.Airfoil(coords)
    r = nf.get_aero_from_airfoil(af, alpha=alpha, Re=re, n_crit=9.0,
                                 xtr_upper=XTR, xtr_lower=XTR, model_size="xlarge")
    return np.asarray(r["CL"]), np.asarray(r["CD"]), np.asarray(r["CM"]), np.asarray(r["analysis_confidence"])


def build(name: str):
    coords, base_name, tc = FOILS[name]
    head, base_tables = read_afl(XP / "Airfoils" / base_name)
    base = base_tables[0][1]                      # use the base's first-Re table for post-stall
    alpha = base[:, 0]
    out = list(head)
    out[3] = f"{tc:.6f}"
    out.append(str(len(RE_LIST)))
    summary = []
    for re in RE_LIST:
        inner = np.abs(alpha) <= BLEND[1]
        cl, cd, cm, conf = polar(coords, re, alpha[inner])
        nf_tab = np.column_stack([alpha[inner], cl, cd, cm])
        tab = base.copy()
        # shift base post-stall Cl so it meets NeuralFoil at the blend edges (avoid steps)
        for sign in (+1, -1):
            edge = sign * BLEND[1]
            k_nf = np.argmin(np.abs(nf_tab[:, 0] - edge))
            k_b = np.argmin(np.abs(alpha - edge))
            d = nf_tab[k_nf, 1:] - base[k_b, 1:]
            side = (alpha * sign) >= BLEND[1]
            # fade the offset out over the next 30 degrees
            fade = np.clip(1 - (np.abs(alpha[side]) - BLEND[1]) / 30.0, 0, 1)[:, None]
            tab[side, 1:] = base[side, 1:] + d * fade
        # blend region: linear weight from NeuralFoil (|a|<=16) to base (|a|>=24)
        w = np.clip((BLEND[1] - np.abs(alpha[inner])) / (BLEND[1] - BLEND[0]), 0, 1)[:, None]
        tab[inner, 1:] = w * nf_tab[:, 1:] + (1 - w) * tab[inner, 1:]
        tab[:, 2] = np.maximum(tab[:, 2], 0.004)
        # parameter line: copy base, set Re (millions), Cl slope, Cl0, stall alphas, Clmax, Cd min, Cm
        p = base_tables[0][0].split()
        a_lin = (np.abs(nf_tab[:, 0]) <= 4)
        slope = np.polyfit(nf_tab[a_lin, 0], nf_tab[a_lin, 1], 1)
        clmax_i = np.argmax(nf_tab[:, 1] * (nf_tab[:, 0] < 20))
        p[0] = f"{re / 1e6:.5f}"
        p[1] = f"{slope[0]:.5f}"
        p[2] = f"{slope[1]:.5f}"
        p[7] = f"{nf_tab[clmax_i, 1]:.5f}"
        p[11] = f"{nf_tab[:, 2].min():.5f}"
        out.append(" ".join(p))
        out.append("alpha cl cd cm:")
        out += [f"{a:6.1f} {c_l:8.5f} {c_d:8.5f} {c_m:8.5f}" for a, c_l, c_d, c_m in tab]
        summary.append((re, slope, nf_tab[clmax_i], nf_tab[:, 2].min(),
                        float(np.interp(0.0, nf_tab[:, 0], nf_tab[:, 3])),
                        float(conf[np.abs(nf_tab[:, 0]) <= 14].min())))
    OUTDIR.mkdir(parents=True, exist_ok=True)
    (OUTDIR / f"{name}.afl").write_text("\n".join(out) + "\n")
    for re, slope, cmax, cdmin, cm0, conf in summary:
        print(f"{name} Re {re/1e6:.0f}M: Cl0 {slope[1]:.3f}, a0 {-slope[1]/slope[0]:.2f} deg, "
              f"dCl/da {slope[0]:.4f}/deg, Clmax {cmax[1]:.2f} @ {cmax[0]:.1f} deg, "
              f"Cd min {cdmin:.4f}, Cm0 {cm0:.3f}, min confidence {conf:.2f}")


if __name__ == "__main__":
    for n in (sys.argv[1:] or FOILS):
        build(n)
