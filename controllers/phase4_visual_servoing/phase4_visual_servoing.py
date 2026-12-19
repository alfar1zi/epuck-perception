"""Phase 4 visual servoing controller: P, PD, or PID on camera bearing.

Arguments:
  sys.argv[1]  mode: p | pd | pid
  sys.argv[2]  kp
  sys.argv[3]  kd
  sys.argv[4]  ki
  sys.argv[5]  output tag
  sys.argv[6]  max steps (default 250 = 4 s at 16 ms)

The controller reads only the camera (green-target bearing) and commands the
wheels. Ground-truth bearing is recorded separately by phase4_observer.
"""

import csv
import os
import sys

from controller import Robot

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "controllers"))
from rover_vision import bearing_from_cx, detect_green, frame_from_bgra  # noqa: E402

mode = sys.argv[1].lower() if len(sys.argv) > 1 else "p"
kp = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0
kd = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
ki = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
tag = sys.argv[5] if len(sys.argv) > 5 else "pilot"
max_steps = int(sys.argv[6]) if len(sys.argv) > 6 else 250

DATA_DIR = os.path.join(ROOT, "docs", "data")
os.makedirs(DATA_DIR, exist_ok=True)
OUT_PATH = os.path.join(DATA_DIR, f"phase4_controller_{tag}.csv")

WHEEL_LIMIT = 5.0
robot = Robot()
timestep = int(robot.getBasicTimeStep())
dt = timestep / 1000.0

left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

camera = robot.getDevice("camera")
camera.enable(timestep)
width, height, fov = camera.getWidth(), camera.getHeight(), camera.getFov()

integral = 0.0
prev_error = None
last_seen_error = 0.0
rows = []
step = 0
while robot.step(timestep) != -1:
    image = camera.getImage()
    bgr = frame_from_bgra(image, width, height) if image is not None else None
    det = detect_green(bgr) if bgr is not None else None
    if det is not None:
        error = bearing_from_cx(det["cx"], width, fov)
        last_seen_error = error
    else:
        error = last_seen_error

    integral += error * dt
    derivative = 0.0 if prev_error is None else (error - prev_error) / dt
    prev_error = error

    if mode == "p":
        u = kp * error
    elif mode == "pd":
        u = kp * error + kd * derivative
    else:  # pid
        u = kp * error + kd * derivative + ki * integral

    u = max(-WHEEL_LIMIT, min(WHEEL_LIMIT, u))
    if step < 3:
        u = 0.0
    left_motor.setVelocity(u)
    right_motor.setVelocity(-u)

    rows.append((step, robot.getTime(), int(det is not None), error, u,
                 left_motor.getVelocity(), right_motor.getVelocity()))
    step += 1
    if step >= max_steps:
        break

with open(OUT_PATH, "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["step", "time_s", "detected", "error_rad", "u_rad_s",
                     "cmd_left", "cmd_right"])
    writer.writerows(rows)
print(f"WROTE {OUT_PATH} rows={len(rows)}", flush=True)
