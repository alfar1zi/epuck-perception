"""Build the Phase 1 demo GIF and representative stills from rendered frames."""

import glob
import os
import shutil
import subprocess
import sys

from PIL import Image

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SRC = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "docs", "media", "frames")
OUT = os.path.join(ROOT, "docs", "media")
TARGET_WIDTH = int(sys.argv[2]) if len(sys.argv) > 2 else 800
FPS = float(sys.argv[3]) if len(sys.argv) > 3 else 20.833
os.makedirs(OUT, exist_ok=True)

frames = sorted(glob.glob(os.path.join(SRC, "p1_*.png")))
if not frames:
    raise SystemExit(f"no frames found in {SRC}")

with Image.open(frames[0]) as sample:
    src_w, src_h = sample.size
target_h = int(round(TARGET_WIDTH * src_h / src_w))
target_h += target_h % 2  # keep even height for codecs

gif_path = os.path.join(OUT, "phase1_demo.gif")
if shutil.which("ffmpeg"):
    palette = os.path.join(OUT, ".p1_palette.png")
    pattern = os.path.join(SRC, "p1_*.png")
    try:
        subprocess.run(
            [
                "ffmpeg", "-y", "-framerate", str(FPS), "-pattern_type", "glob",
                "-i", pattern, "-vf",
                f"scale={TARGET_WIDTH}:{target_h}:flags=lanczos,palettegen=stats_mode=diff:max_colors=192",
                "-frames:v", "1", "-update", "1", palette, "-loglevel", "error",
            ],
            check=True,
        )
        subprocess.run(
            [
                "ffmpeg", "-y", "-framerate", str(FPS), "-pattern_type", "glob",
                "-i", pattern, "-i", palette, "-lavfi",
                f"scale={TARGET_WIDTH}:{target_h}:flags=lanczos[x];"
                "[x][1:v]paletteuse=dither=bayer:bayer_scale=3:diff_mode=rectangle",
                gif_path, "-loglevel", "error",
            ],
            check=True,
        )
    finally:
        if os.path.exists(palette):
            os.remove(palette)
else:
    images = [
        Image.open(p).convert("RGB").resize((TARGET_WIDTH, target_h), Image.Resampling.LANCZOS)
        for p in frames
    ]
    images[0].save(
        gif_path, save_all=True, append_images=images[1:],
        duration=int(round(1000.0 / FPS)), loop=0, optimize=True,
    )

# Three representative stills (approach, mid-turn, wall cleared)
positions = [0, min(28, len(frames) - 1), min(90, len(frames) - 1)]
for idx, pos in enumerate(positions):
    Image.open(frames[pos]).convert("RGB").save(
        os.path.join(OUT, f"phase1_still_{idx + 1}.png"), optimize=True
    )
print(f"gif frames={len(frames)} size={TARGET_WIDTH}x{target_h}")
