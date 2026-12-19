"""Supervisor observer for the pivot calibration run.

The observer records ground-truth robot pose and exits the simulation after a
fixed number of steps. It never feeds data back to the robot controller.
"""

import csv
import math
import os
import sys

from controller import Supervisor

tag = sys.argv[1] if len(sys.argv) > 1 else "dt32_s5"
pivot_steps = int(sys.argv[2]) if len(sys.argv) > 2 else 45
total_steps = 5 + pivot_steps + 15

DATA_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "docs", "data"))
os.makedirs(DATA_DIR, exist_ok=True)
OUT_PATH = os.path.join(DATA_DIR, f"phase1_pivot_groundtruth_{tag}.csv")

robot = Supervisor()
timestep = int(robot.getBasicTimeStep())
epuck = robot.getFromDef("EPUCK")

rows = []
step = 0
while robot.step(timestep) != -1:
    orientation = epuck.getOrientation()
    position = epuck.getPosition()
    yaw = math.atan2(orientation[3], orientation[0])
    rows.append((step, robot.getTime(), orientation[0], orientation[3], yaw, position[0], position[1], position[2]))
    step += 1
    if step >= total_steps:
        break

with open(OUT_PATH, "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["step", "time_s", "r00", "r10", "yaw_rad", "x_m", "y_m", "z_m"])
    writer.writerows(rows)
print(f"WROTE {OUT_PATH} rows={len(rows)}", flush=True)
robot.simulationQuit(0)
