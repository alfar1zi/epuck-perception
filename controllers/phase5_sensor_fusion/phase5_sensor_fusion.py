"""Phase 5 sensor-fusion controller: camera bearing + gyro prediction.

Two observation strategies are selected by controllerArgs:
  sys.argv[1]  mode: "hold" (camera-only zero-order hold), "kf" (1-D Kalman
               filter with gyro yaw-rate propagation) or "kf_matched" (same
               filter, but the pre-dropout estimate is the measurement so the
               dropout starts from the same bearing as hold)
  sys.argv[2]  dropout_start_step (camera frames ignored from here)
  sys.argv[3]  dropout_steps (number of steps with camera dropped)
  sys.argv[4]  output tag
  sys.argv[5]  max steps (default 600)
  sys.argv[6]  Kp (default 4.0)

The controller only uses camera detections and the gyroscope. Ground truth is
recorded separately by the Supervisor observer and is never fed back.
"""

import csv
import os
import sys

from controller import Robot

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "controllers"))
from rover_vision import bearing_from_cx, detect_green, frame_from_bgra  # noqa: E402

mode = sys.argv[1].lower() if len(sys.argv) > 1 else "hold"
drop_start = int(sys.argv[2]) if len(sys.argv) > 2 else 250
drop_steps = int(sys.argv[3]) if len(sys.argv) > 3 else 31
tag = sys.argv[4] if len(sys.argv) > 4 else "pilot"
max_steps = int(sys.argv[5]) if len(sys.argv) > 5 else 600
kp = float(sys.argv[6]) if len(sys.argv) > 6 else 4.0

DATA_DIR = os.path.join(ROOT, "docs", "data")
os.makedirs(DATA_DIR, exist_ok=True)
OUT_PATH = os.path.join(DATA_DIR, f"phase5_controller_{tag}.csv")

# Fixed filter tuning constants chosen from an earlier residual scale:
# R = (0.00497 rad)^2 (~0.285 deg static residual),
# Q = (0.0014 rad/step)^2 (~0.08 deg/step). They were not re-estimated after
# the off-by-one calibration fix. During a dropout only the prediction runs,
# so R/Q affect the pre-dropout estimate and the first post-dropout update.
R = 2.47e-5
Q = 1.96e-6
GYRO_LOOKUP_SCALE = 13.315805 / 100000.0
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
gyro = robot.getDevice("gyro")
gyro.enable(timestep)
width, height, fov = camera.getWidth(), camera.getHeight(), camera.getFov()

estimate = 0.0
P = 1.0
has_estimate = False
last_measurement = 0.0
rows = []
step = 0
while robot.step(timestep) != -1:
    image = camera.getImage()
    bgr = frame_from_bgra(image, width, height) if image is not None else None
    det = detect_green(bgr) if bgr is not None else None
    in_dropout = drop_start <= step < drop_start + drop_steps
    measurement_used = 1 if (det is not None and not in_dropout) else 0
    z = bearing_from_cx(det["cx"], width, fov) if det is not None else None

    gx, gy, gz = gyro.getValues()
    omega = gz * GYRO_LOOKUP_SCALE  # yaw rate, CCW positive

    if mode == "hold":
        if measurement_used:
            estimate = z
            has_estimate = True
    elif mode == "kf_matched":
        if in_dropout:
            if has_estimate:
                estimate = estimate + omega * dt
                P = P + Q
        elif measurement_used:
            estimate = z
            has_estimate = True
            P = R
    else:  # kf
        if has_estimate:
            # Bearing is right-positive and the robot yaws CCW for positive
            # gyro z; turning left (positive omega) moves the target image
            # right, so the predicted bearing increases (verified in pilot).
            estimate = estimate + omega * dt
            P = P + Q
        if measurement_used:
            if not has_estimate:
                estimate = z
                has_estimate = True
                P = R
            else:
                K = P / (P + R)
                estimate = estimate + K * (z - estimate)
                P = (1.0 - K) * P

    if not has_estimate:
        estimate = 0.0

    u = max(-WHEEL_LIMIT, min(WHEEL_LIMIT, kp * estimate))
    if step < 3:
        u = 0.0
    left_motor.setVelocity(u)
    right_motor.setVelocity(-u)

    rows.append((step, robot.getTime(), int(det is not None), measurement_used,
                 in_dropout, estimate, omega, u, P, z if z is not None else ""))
    step += 1
    if step >= max_steps:
        break

with open(OUT_PATH, "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["step", "time_s", "detected", "measurement_used", "in_dropout",
                     "estimate_rad", "gyro_z_rad_s", "u_rad_s", "P", "measurement_rad"])
    writer.writerows(rows)
print(f"WROTE {OUT_PATH} rows={len(rows)}", flush=True)
