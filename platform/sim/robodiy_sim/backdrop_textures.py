#!/usr/bin/env python3
"""Procedural backdrop textures (visual only; seeded, so every run produces the same images): pegboard.png,
wall_paint.png, work_order_t12.png -> $ROBODIY_GENERATED (scene modules reach it as S.GENERATED). The platform image
runs this once at build time. Needs Pillow + numpy and the DejaVu fonts."""
import os, sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

out = Path(sys.argv[1] if len(sys.argv) > 1 else os.environ.get("ROBODIY_GENERATED", "/opt/robodiy/assets/generated"))
out.mkdir(parents=True, exist_ok=True)
FONTS = Path(os.environ.get("ROBODIY_FONT_DIR", "/usr/share/fonts/truetype/dejavu"))
# pegboard: brown hardboard with a 25.4 mm hole grid (texture covers 0.508 m = 20 holes)
W = 1024; im = Image.new("RGB", (W, W), (132, 98, 64))
rng = np.random.default_rng(0)
arr = np.asarray(im).astype(float) + rng.normal(0, 6, (W, W, 3)); im = Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8)); d = ImageDraw.Draw(im)
step = W / 20
for i in range(20):
    for j in range(20):
        cx, cy = (i + .5) * step, (j + .5) * step; r = step * 0.14
        d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=(28, 20, 14))
im.save(out / "pegboard.png")
# painted wall (off-white with subtle roller texture)
arr = np.full((1024, 1024, 3), (196, 198, 190), float) + rng.normal(0, 3.5, (1024, 1024, 3))
Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8)).filter(ImageFilter.GaussianBlur(1.2)).save(out / "wall_paint.png")
# work order sheet for T12
im = Image.new("RGB", (900, 1200), (245, 244, 238)); d = ImageDraw.Draw(im)
F, FB = str(FONTS / "DejaVuSans.ttf"), str(FONTS / "DejaVuSans-Bold.ttf")
d.rectangle((0, 0, 900, 120), fill=(30, 60, 110)); d.text((30, 30), "WORK ORDER  WO-4471", font=ImageFont.truetype(FB, 52), fill=(255, 255, 255))
rows = ["Asset: gearbox GB-220, cover side", "Task: loosen recessed bolt B3", "Spec: 1 full turn CCW, do not remove",
        "Access: Ø28 counterbore, no hand access", "Tooling: per technician", "Torque: n/a (breakaway only)"]
for k, t in enumerate(rows):
    d.text((40, 180 + k * 90), t, font=ImageFont.truetype(F, 38), fill=(20, 20, 20))
d.rectangle((40, 760, 860, 1100), outline=(120, 120, 120), width=3)
d.text((60, 780), "Sign-off: ______________", font=ImageFont.truetype(F, 34), fill=(90, 90, 90))
im.save(out / "work_order_t12.png")
print("backdrop textures in", out)
