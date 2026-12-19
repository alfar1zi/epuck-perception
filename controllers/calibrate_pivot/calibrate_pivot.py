"""Pivot calibration controller for the e-puck in Webots.

Controller arguments (all optional):
  sys.argv[1]  wheel speed in rad/s for the pivot (default 5.0)
  sys.argv[2]  number of simulation steps to hold the pivot (default 45)
  sys.argv[3]  run tag used in the output CSV filename (default dt32_s5)

The controller logs the raw gyroscope axes and wheel position sensor angles.
Ground-truth pose is logged separately by calibrate_observer, so the
controller itself never sees absolute pose or yaw.
"""

import csv
import os
import sys

from controller import Robot

speed = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
pivot_steps = int(sys.argv[2]) if len(sys.argv) > 2 else 45
tag = sys.argv[3] if len(sys.argv) > 3 else "dt32_s5"

SETTLE_STEPS = 5
TAIL_STEPS = 15

DATA_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "docs", "data"))
os.makedirs(DATA_DIR, exist_ok=True)
OUT_PATH = os.path.join(DATA_DIR, f"phase1_pivot_gyro_{tag}.csv")

robot = Robot()
timestep = int(robot.getBasicTimeStep())

left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

left_pos = robot.getDevice("left wheel sensor")
right_pos = robot.getDevice("right wheel sensor")
left_pos.enable(timestep)
right_pos.enable(timestep)

gyro = robot.getDevice("gyro")
gyro.enable(timestep)

rows = []
step = 0
while robot.step(timestep) != -1:
    if step == SETTLE_STEPS:
        left_motor.setVelocity(speed)
        right_motor.setVelocity(-speed)
    if step == SETTLE_STEPS + pivot_steps:
        left_motor.setVelocity(0.0)
        right_motor.setVelocity(0.0)

    gx, gy, gz = gyro.getValues()
    rows.append((
        step,
        robot.getTime(),
        gx, gy, gz,
        left_pos.getValue(),
        right_pos.getValue(),
        left_motor.getVelocity(),
        right_motor.getVelocity(),
    ))
    step += 1
    if step >= SETTLE_STEPS + pivot_steps + TAIL_STEPS:
        break

with open(OUT_PATH, "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow([
        "step", "time_s", "gyro_x", "gyro_y", "gyro_z",
        "left_pos_rad", "right_pos_rad", "cmd_left", "cmd_right",
    ])
    writer.writerows(rows)
print(f"WROTE {OUT_PATH} rows={len(rows)}", flush=True)
