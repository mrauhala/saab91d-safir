"""Overlay Blender orthographic renders (blender/out/view_*.png, 200 px/m) on the AFM three-view.

The scan is resampled into the render's frame using the calibrations measured in SPEC.md, then
the model silhouette is drawn in translucent blue over the drawing's black lines.
Output: blender/out/overlay_<view>.png
"""
from pathlib import Path

from PIL import Image, ImageChops, ImageDraw, ImageOps

ROOT = Path(__file__).resolve().parent.parent
SCAN = ROOT / "reference" / "threeview-04.png"
OUT = ROOT / "blender" / "out"
PPM = 200.0                     # render pixels per metre
MPP = 1000.0 / PPM              # mm per render pixel

# view: (affine output->scan coefficients (a, b, c, d, e, f))
#   side: scan_x = 910 + (Sta + 25)/4.589, scan_y = 3797 - z/4.55   (Sta = 5x - 600, z = 1800 - 5y mm)
#   top : scan_x = 1788.5 - X/4.497,       scan_y = 3272 - (Sta + 25)/4.534  (X = 5800 - 5x, Sta = 8400 - 5y)
CAL = {
    "side": (MPP / 4.589, 0, 910 + (-600 + 25) / 4.589, 0, MPP / 4.55, 3797 - 1800 / 4.55),
    "top": (MPP / 4.497, 0, 1788.5 - 5800 / 4.497, 0, MPP / 4.534, 3272 - (8400 + 25) / 4.534),
}


def overlay(view: str):
    render = Image.open(OUT / f"view_{view}.png").convert("RGBA")
    scan = Image.open(SCAN).convert("L")
    warped = scan.transform(render.size, Image.AFFINE, CAL[view], resample=Image.BILINEAR, fillcolor=255)
    base = ImageOps.colorize(warped, black=(0, 0, 0), white=(255, 255, 255)).convert("RGBA")
    alpha = render.split()[3].point(lambda a: 110 if a > 20 else 0)
    blue = Image.new("RGBA", render.size, (30, 110, 255, 0))
    blue.putalpha(alpha)
    out = Image.alpha_composite(base, blue)
    # model outline (edge of silhouette) in red for precise comparison
    mask = render.split()[3].point(lambda a: 255 if a > 20 else 0)
    edge = ImageChops.difference(mask, mask.transform(mask.size, Image.AFFINE, (1, 0, 1, 0, 1, 1)))
    red = Image.new("RGBA", render.size, (230, 20, 20, 0))
    red.putalpha(edge)
    out = Image.alpha_composite(out, red)
    # 1 m grid ticks along the bottom for reference
    d = ImageDraw.Draw(out)
    for m in range(0, int(render.size[0] / PPM) + 1):
        d.line([(m * PPM, render.size[1] - 12), (m * PPM, render.size[1])], fill=(0, 150, 0, 255), width=2)
    out.convert("RGB").save(OUT / f"overlay_{view}.png")
    print("wrote", OUT / f"overlay_{view}.png")


if __name__ == "__main__":
    import sys
    for v in sys.argv[1:] or ["side", "top"]:
        overlay(v)
