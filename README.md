# Saab 91D Safir for X-Plane 12

A Saab 91D Safir for X-Plane 12, built from scripts: flight model, 3D exterior, Finnish Air Force livery
(SF-24 / OH-SFJ) and a 3D cockpit modelled on the Finnish Air Force 91D panel (SF-8).
Work in progress.

Ready-to-fly builds are attached to the [releases](../../releases): unzip into `X-Plane 12/Aircraft/`.

## Repository layout

| Path | What |
|---|---|
| `SPEC.md` | Aircraft data (dimensions, weights, performance) and coordinate conventions |
| `COCKPIT_NOTES.md` | Cockpit layout notes |
| `TESTLOG.md`, `tests/logs/` | Automated flight-test results against the flight manual |
| `blender/build_exterior.py` | Exterior model, gear/control animation rig, AO bake, OBJ export |
| `blender/build_cockpit.py` | 3D cockpit, interior and click targets |
| `tools/build_acf.py` | Writes the `.acf` (from Laminar's RV-10 as a template) and the lights OBJ |
| `tools/paint_livery.py` | Livery, normal map and detail painting |
| `tools/make_cockpit_tex.py`, `tools/cockpit_spec.py` | Instrument panel texture atlas |
| `tools/paint_cabin.py` | Cabin surface texture (panels, coaming, walls, floor, seats) on its own UV layout, with baked AO |
| `tools/make_afl.py` | Airfoils (NACA 23018 root, NACA 4412 tip) |
| `tools/flighttest.py`, `tools/xpapi.py` | Flight tests driven through X-Plane's web API |
| `make.sh` | Build script |

## Building

Requirements:

- X-Plane 12 with Laminar's Van's RV-10 installed (used as the `.acf` template)
- Blender 4.5 with the XPlane2Blender 4.4 add-on (Blender 5.x is not supported by the add-on)
- Python 3.14: `python3 -m venv .venv && .venv/bin/pip install -r requirements.txt`

The X-Plane folder is set at the top of `tools/build_acf.py`, `tools/make_afl.py`, `tools/paint_livery.py`,
`tools/make_cockpit_tex.py`, `tools/shoot.py` and `blender/build_exterior.py`; adjust it for your machine.

```sh
./make.sh           # full rebuild: model, AO bake, livery, cockpit, acf (~5 min)
./make.sh paint     # livery only
./make.sh cockpit   # cockpit only
```

Then reload the aircraft in X-Plane (`sim/operation/reload_aircraft`).

The reference documents and photos used during development (flight manual and type certificate scans,
photographs) are not included in this repository.
