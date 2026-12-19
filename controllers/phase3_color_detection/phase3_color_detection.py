"""Phase 3 HSV color detection controller.

Reads camera frames, detects the green target, and logs per-frame detection
geometry. Controller arguments:
  sys.argv[1]  output tag
"""

import csv
import os
import sys
import time

from controller import Robot

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "controllers"))
from rover_vision import bearing_from_cx, detect_green, frame_from_bgra  # noqa: E402

tag = sys.argv[1] if len(sys.argv) > 1 else "default"
DATA_DIR = os.path.join(ROOT, "docs", "data")
os.makedirs(DATA_DIR, exist_ok=True)
OUT_PATH = os.path.join(DATA_DIR, f"phase3_detection_{tag}.csv")

robot = Robot()
timestep = int(robot.getBasicTimeStep())
camera = robot.getDevice("camera")
camera.enable(timestep)
width, height, fov = camera.getWidth(), camera.getHeight(), camera.getFov()

rows = []
step = 0
while robot.step(timestep) != -1:
    image = camera.getImage()
    if image is not None and step >= 5:
        t0 = time.perf_counter()
        bgr = frame_from_bgra(image, width, height)
        det = detect_green(bgr)
        proc_ms = (time.perf_counter() - t0) * 1000.0
        if det is not None:
            bearing = bearing_from_cx(det["cx"], width, fov)
            rows.append((step, robot.getTime(), 1, det["cx"], det["cy"], det["area"],
                         det["bbox"][0], det["bbox"][1], det["bbox"][2], det["bbox"][3],
                         bearing, proc_ms))
        else:
            rows.append((step, robot.getTime(), 0, "", "", "", "", "", "", "", "", proc_ms))
    step += 1
    if step >= 25:
        break

with open(OUT_PATH, "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["step", "time_s", "detected", "cx", "cy", "area",
                     "bbox_x", "bbox_y", "bbox_w", "bbox_h", "bearing_rad", "proc_ms"])
    writer.writerows(rows)
print(f"WROTE {OUT_PATH} rows={len(rows)}", flush=True)
