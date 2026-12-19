"""Drive straight at fixed wheel speed and log proximity sensors.

Used for the Phase 1 threshold calibration experiment. Controller arguments:
  sys.argv[1]  wheel speed in rad/s (default 5.0)
  sys.argv[2]  output tag (default dt16_s5)
  sys.argv[3]  number of simulation steps to record (default 1200)
"""

import csv
import os
import sys

from controller import Robot

speed = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
tag = sys.argv[2] if len(sys.argv) > 2 else "dt16_s5"
max_steps = int(sys.argv[3]) if len(sys.argv) > 3 else 1200

DATA_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "docs", "data"))
os.makedirs(DATA_DIR, exist_ok=True)
OUT_PATH = os.path.join(DATA_DIR, f"phase1_approach_sensor_{tag}.csv")

robot = Robot()
timestep = int(robot.getBasicTimeStep())

left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))

ps0 = robot.getDevice("ps0")
ps7 = robot.getDevice("ps7")
ps0.enable(timestep)
ps7.enable(timestep)
left_pos = robot.getDevice("left wheel sensor")
right_pos = robot.getDevice("right wheel sensor")
left_pos.enable(timestep)
right_pos.enable(timestep)

left_motor.setVelocity(speed)
right_motor.setVelocity(speed)

rows = []
while robot.step(timestep) != -1:
    rows.append((
        len(rows), robot.getTime(),
        ps0.getValue(), ps7.getValue(),
        left_pos.getValue(), right_pos.getValue(),
        left_motor.getVelocity(), right_motor.getVelocity(),
    ))
    if len(rows) >= max_steps:
        break

with open(OUT_PATH, "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["step", "time_s", "ps0", "ps7", "left_pos_rad", "right_pos_rad", "cmd_left", "cmd_right"])
    writer.writerows(rows)
print(f"WROTE {OUT_PATH} rows={len(rows)}", flush=True)
