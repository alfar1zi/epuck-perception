"""Build the Phase 1 demo GIF and representative stills from rendered frames."""

import glob
import os

from PIL import Image

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SRC = "/tmp/p1_gif"
OUT = os.path.join(ROOT, "docs", "media")
os.makedirs(OUT, exist_ok=True)

frames = sorted(glob.glob(os.path.join(SRC, "p1_*.png")))
if not frames:
    raise SystemExit("no frames found in /tmp/p1_gif")

images = [Image.open(p).convert("RGB").resize((360, 372)) for p in frames]
images[0].save(os.path.join(OUT, "phase1_demo.gif"), save_all=True,
               append_images=images[1:], duration=100, loop=0, optimize=True)

# Three stills matching the trajectory
for idx, step in enumerate([60, 150, 300]):
    path = os.path.join(SRC, f"p1_{step:05d}.png")
    if os.path.exists(path):
        Image.open(path).convert("RGB").save(os.path.join(OUT, f"phase1_still_{idx+1}.png"))
print("gif frames", len(images))
