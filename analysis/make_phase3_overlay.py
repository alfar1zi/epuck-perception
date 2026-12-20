"""Draw the detector bounding box on the saved Phase 2 camera frame."""

import os
import sys

import numpy as np
from PIL import Image, ImageDraw

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "controllers"))
from rover_vision import detect_green  # noqa: E402

src = os.path.join(ROOT, "docs", "data", "phase2_frame_dt16.png")
out = os.path.join(ROOT, "docs", "figures", "phase3_overlay_example.png")
bgr = np.array(Image.open(src))[:, :, ::-1].copy()
det = detect_green(bgr)
if det is None:
    raise SystemExit("green target not detected in Phase 2 frame")
im = Image.open(src).convert("RGB")
draw = ImageDraw.Draw(im)
x, y, w, h = det["bbox"]
draw.rectangle([x, y, x + w, y + h], outline=(255, 0, 0), width=2)
draw.ellipse([det["cx"] - 2, det["cy"] - 2, det["cx"] + 2, det["cy"] + 2], fill=(255, 255, 0))
im.save(out)
print("wrote", out, det)
