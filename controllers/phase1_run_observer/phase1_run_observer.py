"""Supervisor observer for Phase 1 approach and corner-grid runs.

The observer records the robot's pose (position and yaw) and counts wheel/wall
contact points. It never sends data to the robot controller.

Arguments:
  sys.argv[1]  output tag
  sys.argv[2]  mode: "approach" or "corner"
  sys.argv[3]  max simulation steps (default 1875 = 60 s at 16 ms)
  corner mode optional:
    sys.argv[4]  initial x (m)
    sys.argv[5]  initial y (m)
    sys.argv[6]  initial yaw (rad)
"""

import csv
import math
import os
import sys

from controller import Supervisor

tag = sys.argv[1] if len(sys.argv) > 1 else "default"
mode = sys.argv[2] if len(sys.argv) > 2 else "approach"
max_steps = int(sys.argv[3]) if len(sys.argv) > 3 else 1875

DATA_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "docs", "data"))
os.makedirs(DATA_DIR, exist_ok=True)
OUT_PATH = os.path.join(DATA_DIR, f"phase1_{mode}_observer_{tag}.csv")

robot = Supervisor()
timestep = int(robot.getBasicTimeStep())
epuck = robot.getFromDef("EPUCK")

if mode == "corner":
    x0 = float(sys.argv[4])
    y0 = float(sys.argv[5])
    yaw0 = float(sys.argv[6])
    robot.step(timestep)
    epuck.getField("translation").setSFVec3f([x0, y0, 0.0])
    epuck.getField("rotation").setSFRotation([0.0, 0.0, 1.0, yaw0])
    epuck.resetPhysics()
    robot.step(timestep)

rows = []
step = 0
while robot.step(timestep) != -1:
    orientation = epuck.getOrientation()
    position = epuck.getPosition()
    yaw = math.atan2(orientation[3], orientation[0])
    wall_contacts = 0
    for cp in epuck.getContactPoints(True):
        if cp.getPoint()[2] > 0.01:
            wall_contacts += 1
    rows.append((step, robot.getTime(), position[0], position[1], yaw, wall_contacts))
    step += 1
    if step >= max_steps:
        break

with open(OUT_PATH, "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["step", "time_s", "x_m", "y_m", "yaw_rad", "wall_contacts"])
    writer.writerows(rows)
print(f"WROTE {OUT_PATH} rows={len(rows)}", flush=True)
robot.simulationQuit(0)
