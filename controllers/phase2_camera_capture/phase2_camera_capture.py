"""Phase 2 camera capture: verify frame format, FOV, resolution, and timing.

Arguments:
  sys.argv[1]  output directory for the frame image and CSV
  sys.argv[2]  output tag
"""

import csv
import json
import os
import sys
import time

import numpy as np
from PIL import Image
from controller import Robot
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from rover_vision import frame_from_bgra

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
out_dir = os.path.join(ROOT, "docs", "data")
tag = sys.argv[1] if len(sys.argv) > 1 else "dt16"
os.makedirs(out_dir, exist_ok=True)

robot = Robot()
timestep = int(robot.getBasicTimeStep())
camera = robot.getDevice("camera")
camera.enable(timestep)
gyro = robot.getDevice("gyro")
gyro.enable(timestep)

meta = {
    "world_basic_time_step_ms": timestep,
    "camera_width": camera.getWidth(),
    "camera_height": camera.getHeight(),
    "camera_fov_rad": camera.getFov(),
    "camera_fov_deg": camera.getFov() * 180.0 / 3.141592653589793,
}

rows = []
frames = []
step = 0
while robot.step(timestep) != -1:
    t0 = time.perf_counter()
    image = camera.getImage()
    if image is not None:
        bgr = frame_from_bgra(image, camera.getWidth(), camera.getHeight())
        dt_proc = (time.perf_counter() - t0) * 1000.0
        mean_bgr = bgr.reshape(-1, 3).mean(axis=0)
        rows.append((step, robot.getTime(), dt_proc,
                     round(float(mean_bgr[0]), 3), round(float(mean_bgr[1]), 3), round(float(mean_bgr[2]), 3)))
        if step in (10, 20):
            frames.append((step, bgr.copy()))
    step += 1
    if step >= 30:
        break

if frames:
    step_idx, bgr = frames[0]
    Image.fromarray(bgr[:, :, ::-1]).save(os.path.join(out_dir, f"phase2_frame_{tag}.png"))
    meta["saved_frame_step"] = step_idx


csv_path = os.path.join(out_dir, f"phase2_capture_{tag}.csv")
with open(csv_path, "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["step", "time_s", "capture_ms", "mean_b", "mean_g", "mean_r"])
    writer.writerows(rows)

meta["mean_capture_ms"] = round(sum(r[2] for r in rows) / len(rows), 4)
meta["max_capture_ms"] = round(max(r[2] for r in rows), 4)
meta["frames"] = len(rows)
with open(os.path.join(out_dir, f"phase2_meta_{tag}.json"), "w") as f:
    json.dump(meta, f, indent=2)
print("WROTE", csv_path, flush=True)
