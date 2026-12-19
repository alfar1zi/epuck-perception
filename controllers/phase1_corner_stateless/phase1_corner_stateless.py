"""Stateless reactive baseline for Phase 1 comparison.

At every step the controller chooses forward or pivot from the current
proximity reading alone, with no memory of previous decisions.
Arguments: speed, threshold, output tag.
"""

import csv
import os
import sys

from controller import Robot

speed = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
threshold = float(sys.argv[2]) if len(sys.argv) > 2 else 150.0
tag = sys.argv[3] if len(sys.argv) > 3 else "stateless"

DATA_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "docs", "data"))
os.makedirs(DATA_DIR, exist_ok=True)
OUT_PATH = os.path.join(DATA_DIR, f"phase1_corner_controller_{tag}.csv")

robot = Robot()
timestep = int(robot.getBasicTimeStep())

left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))

front_left = robot.getDevice("ps7")
front_right = robot.getDevice("ps0")
front_left.enable(timestep)
front_right.enable(timestep)

rows = []
step = 0
while robot.step(timestep) != -1:
    left_value = front_left.getValue()
    right_value = front_right.getValue()
    turning = left_value > threshold or right_value > threshold
    if turning:
        if left_value > right_value:
            left_motor.setVelocity(speed)
            right_motor.setVelocity(-speed)
        else:
            left_motor.setVelocity(-speed)
            right_motor.setVelocity(speed)
    else:
        left_motor.setVelocity(speed)
        right_motor.setVelocity(speed)
    rows.append((step, robot.getTime(), left_value, right_value,
                 int(turning), left_motor.getVelocity(), right_motor.getVelocity()))
    step += 1
    if step >= 3750:
        break

with open(OUT_PATH, "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["step", "time_s", "ps7", "ps0", "turning", "cmd_left", "cmd_right"])
    writer.writerows(rows)
print(f"WROTE {OUT_PATH} rows={len(rows)}", flush=True)
