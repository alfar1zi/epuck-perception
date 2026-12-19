"""Supervisor observer for the Phase 2 camera capture run."""

import json
import os
import sys

from controller import Supervisor

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
out_dir = os.path.join(ROOT, "docs", "data")
tag = sys.argv[1] if len(sys.argv) > 1 else "dt16"
os.makedirs(out_dir, exist_ok=True)

robot = Supervisor()
timestep = int(robot.getBasicTimeStep())
epuck = robot.getFromDef("EPUCK")
target = robot.getFromDef("TARGET")
rows = []
step = 0
while robot.step(timestep) != -1:
    rows.append({"step": step, "time_s": robot.getTime(),
                 "robot_position": epuck.getPosition(),
                 "robot_orientation": epuck.getOrientation(),
                 "target_position": target.getPosition()})
    step += 1
    if step >= 30:
        break
with open(os.path.join(out_dir, f"phase2_observer_{tag}.json"), "w") as f:
    json.dump(rows, f, indent=2)
robot.simulationQuit(0)
