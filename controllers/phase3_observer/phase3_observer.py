"""Supervisor ground-truth observer for Phase 3 detection episodes."""

import csv
import json
import math
import os
import sys

from controller import Supervisor

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
tag = sys.argv[1] if len(sys.argv) > 1 else "default"
max_steps = int(sys.argv[2]) if len(sys.argv) > 2 else 25
OUT_PATH = os.path.join(ROOT, "docs", "data", f"phase3_observer_{tag}.csv")

robot = Supervisor()
timestep = int(robot.getBasicTimeStep())
epuck = robot.getFromDef("EPUCK")
target = robot.getFromDef("TARGET")

rows = []
step = 0
while robot.step(timestep) != -1:
    rp = epuck.getPosition()
    ro = epuck.getOrientation()
    tp = target.getPosition()
    yaw = math.atan2(ro[3], ro[0])
    # Camera is mounted 0.03 m forward of the robot origin in E-puck.proto.
    cam_x = rp[0] + 0.03 * math.cos(yaw)
    cam_y = rp[1] + 0.03 * math.sin(yaw)
    dx, dy = tp[0] - cam_x, tp[1] - cam_y
    bearing_right_positive = -math.atan2(dy, dx)  # +y is robot left
    rows.append((step, robot.getTime(), rp[0], rp[1], yaw, tp[0], tp[1], tp[2],
                 math.hypot(dx, dy), bearing_right_positive))
    step += 1
    if step >= max_steps:
        break

with open(OUT_PATH, "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["step", "time_s", "robot_x", "robot_y", "robot_yaw", "target_x", "target_y",
                     "target_z", "range_m", "true_bearing_right_positive_rad"])
    writer.writerows(rows)
robot.simulationQuit(0)
