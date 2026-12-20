"""Supervisor observer and target motion for Phase 5.

Target moves along y = A*sin(2*pi*f*t) at x = 0.5 m. Logs true robot-relative
bearing and range; never sends them to the controller.

Arguments: tag, max_steps, amplitude_m, frequency_hz, optional phase_rad.
"""

import csv
import math
import os
import sys

from controller import Supervisor

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
tag = sys.argv[1] if len(sys.argv) > 1 else "pilot"
max_steps = int(sys.argv[2]) if len(sys.argv) > 2 else 600
amp = float(sys.argv[3]) if len(sys.argv) > 3 else 0.15
freq = float(sys.argv[4]) if len(sys.argv) > 4 else 0.25
phase = float(sys.argv[5]) if len(sys.argv) > 5 else 0.0
OUT_PATH = os.path.join(ROOT, "docs", "data", f"phase5_observer_{tag}.csv")

robot = Supervisor()
timestep = int(robot.getBasicTimeStep())
epuck = robot.getFromDef("EPUCK")
target = robot.getFromDef("TARGET")
t_field = target.getField("translation")

rows = []
step = 0
while robot.step(timestep) != -1:
    t = robot.getTime()
    y = amp * math.sin(2 * math.pi * freq * t + phase)
    t_field.setSFVec3f([0.5, y, 0.04])
    rp = epuck.getPosition()
    ro = epuck.getOrientation()
    yaw = math.atan2(ro[3], ro[0])
    cam_x = rp[0] + 0.03 * math.cos(yaw)
    cam_y = rp[1] + 0.03 * math.sin(yaw)
    dx, dy = 0.5 - cam_x, y - cam_y
    alpha = math.atan2(dy, dx)
    rel = math.atan2(math.sin(alpha - yaw), math.cos(alpha - yaw))
    rows.append((step, t, rp[0], rp[1], yaw, -rel, math.hypot(dx, dy), y))
    step += 1
    if step >= max_steps:
        break

with open(OUT_PATH, "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["step", "time_s", "robot_x", "robot_y", "robot_yaw",
                     "true_bearing_right_positive_rad", "range_m", "target_y"])
    writer.writerows(rows)
robot.simulationQuit(0)
