#!/bin/zsh
# Rebuild the aircraft.  ./make.sh          full rebuild (model, AO bake, livery, cockpit, acf) ~5 min
#                        ./make.sh paint    livery only (after editing tools/paint_livery.py)   ~1.5 min
#                        ./make.sh cockpit  cockpit only (textures, interior/cabin/click OBJs)  ~3 min
# Then in X-Plane run the command sim/operation/reload_aircraft.
set -e
cd "${0:A:h}"
B=/Applications/Blender.app/Contents/MacOS/Blender
step() { echo "[$(date +%T)] $*"; }
case "${1:-all}" in
  paint)
    step "livery"; .venv/bin/python tools/paint_livery.py ;;
  cockpit)
    step "cockpit textures"; (cd tools && ../.venv/bin/python make_cockpit_tex.py)
    step "cockpit model + cabin AO bake"; $B -b --factory-startup --python blender/build_cockpit.py -- --export 2>&1 | grep -E "baked|dumped|exported|Error|Traceback" || true
    step "cabin texture"; .venv/bin/python tools/paint_cabin.py ;;
  all)
    step "exterior model + AO bake"; $B -b --factory-startup --python blender/build_exterior.py -- --export 2>&1 | grep -E "dumped|baked|exported|Error|Traceback" || true
    step "livery"; .venv/bin/python tools/paint_livery.py
    step "cockpit textures"; (cd tools && ../.venv/bin/python make_cockpit_tex.py)
    step "cockpit model + cabin AO bake"; $B -b --factory-startup --python blender/build_cockpit.py -- --export 2>&1 | grep -E "baked|dumped|exported|Error|Traceback" || true
    step "cabin texture"; .venv/bin/python tools/paint_cabin.py
    step "acf"; .venv/bin/python tools/build_acf.py | head -1 ;;
esac
step "done - reload the aircraft in X-Plane (sim/operation/reload_aircraft)"
