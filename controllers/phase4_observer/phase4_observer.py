"""Supervisor observer for Phase 4 visual servoing: ground-truth bearing."""

import csv
import math
import os
import sys

from controller import Supervisor

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
tag = sys.argv[1] if len(sys.argv) > 1 else "pilot"
max_steps = int(sys.argv[2]) if len(sys.argv) > 2 else 250
OUT_PATH = os.path.join(ROOT, "docs", "data", f"phase4_observer_{tag}.csv")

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
    cam_x = rp[0] + 0.03 * math.cos(yaw)
    cam_y = rp[1] + 0.03 * math.sin(yaw)
    dx, dy = tp[0] - cam_x, tp[1] - cam_y
    alpha = math.atan2(dy, dx)
    rel = math.atan2(math.sin(alpha - yaw), math.cos(alpha - yaw))
    true_bearing = -rel  # bearing relative to robot heading, right-positive
    rows.append((step, robot.getTime(), rp[0], rp[1], yaw, true_bearing, math.hypot(dx, dy)))
    step += 1
    if step >= max_steps:
        break

with open(OUT_PATH, "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["step", "time_s", "robot_x", "robot_y", "robot_yaw",
                     "true_bearing_right_positive_rad", "range_m"])
    writer.writerows(rows)
robot.simulationQuit(0)
