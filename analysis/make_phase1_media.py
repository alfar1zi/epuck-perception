"""Build the Phase 1 demo GIF and representative stills from rendered frames."""

import glob
import os
import sys

from PIL import Image

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SRC = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "docs", "media", "frames")
OUT = os.path.join(ROOT, "docs", "media")
os.makedirs(OUT, exist_ok=True)

frames = sorted(glob.glob(os.path.join(SRC, "p1_*.png")))
if not frames:
    raise SystemExit(f"no frames found in {SRC}")

images = [Image.open(p).convert("RGB").resize((360, 372)) for p in frames]
images[0].save(os.path.join(OUT, "phase1_demo.gif"), save_all=True,
               append_images=images[1:], duration=100, loop=0, optimize=True)

# Three representative stills from the rendered sequence
for idx, pos in enumerate([0, len(frames) // 2, len(frames) - 1]):
    Image.open(frames[pos]).convert("RGB").save(os.path.join(OUT, f"phase1_still_{idx+1}.png"))
print("gif frames", len(images))
