"""Export rendered Webots frames at fixed steps and exit.

Arguments:
  sys.argv[1]  output directory
  sys.argv[2]  comma-separated step list
  sys.argv[3]  filename prefix (default frame)
"""

import os
import sys

from controller import Supervisor

out_dir = sys.argv[1] if len(sys.argv) > 1 else "/tmp"
steps = [int(x) for x in sys.argv[2].split(",")] if len(sys.argv) > 2 else [120]
prefix = sys.argv[3] if len(sys.argv) > 3 else "frame"
os.makedirs(out_dir, exist_ok=True)

robot = Supervisor()
timestep = int(robot.getBasicTimeStep())
max_step = max(steps)
want = set(steps)
for i in range(max_step + 1):
    if robot.step(timestep) == -1:
        break
    if i in want:
        path = os.path.join(out_dir, f"{prefix}_{i:05d}.png")
        robot.exportImage(path, 90)
        print("EXPORTED", path, flush=True)
robot.simulationQuit(0)
