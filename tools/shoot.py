"""Take X-Plane screenshots via the web API: python shoot.py <label> [cmd[:secs] ...]."""
import glob, os, sys, time, shutil, subprocess
from xpapi import XP
SHOTS = "/Users/mrauhala/X-Plane 12/Output/screenshots"
OUT = os.environ.get("SHOOT_OUT", os.path.join(os.path.dirname(SHOTS), "safir_shots"))   # resized copies
os.makedirs(OUT, exist_ok=True)
xp = XP()
label = sys.argv[1]
for c in sys.argv[2:]:
    name, _, secs = c.partition(":")
    xp.cmd(name, float(secs) if secs else 0.0)
    time.sleep((float(secs) if secs else 0.0) + 0.5)
before = set(glob.glob(SHOTS + "/*"))
xp.cmd("sim/operation/screenshot")
for _ in range(20):
    time.sleep(0.5)
    new = set(glob.glob(SHOTS + "/*")) - before
    if new:
        break
f = max(new, key=os.path.getmtime)
last = -1
for _ in range(40):                      # wait until X-Plane has finished writing the PNG
    time.sleep(0.5)
    size = os.path.getsize(f)
    if size == last and size > 0:
        break
    last = size
dst = f"{OUT}/{label}.png"
subprocess.run(["sips", "-Z", "1400", f, "--out", dst], capture_output=True)
print(dst)
