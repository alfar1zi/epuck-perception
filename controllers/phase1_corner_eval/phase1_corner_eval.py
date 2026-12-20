"""Phase 1 reactive obstacle avoidance with calibrated parameters.

Two-state finite state machine: CRUISE drives straight; TURN pivots for a
fixed number of simulation steps. Parameters are passed as controllerArgs:
  sys.argv[1]  forward/pivot wheel speed (rad/s)
  sys.argv[2]  proximity threshold
  sys.argv[3]  turn duration in simulation steps
  sys.argv[4]  output tag
The controller sees only the two front proximity sensors (ps7, ps0).
"""

import csv
import os
import sys

from controller import Robot

speed = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
threshold = float(sys.argv[2]) if len(sys.argv) > 2 else 150.0
turn_duration = int(sys.argv[3]) if len(sys.argv) > 3 else 50
tag = sys.argv[4] if len(sys.argv) > 4 else "default"

DATA_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "docs", "data"))
os.makedirs(DATA_DIR, exist_ok=True)
OUT_PATH = os.path.join(DATA_DIR, f"phase1_corner_controller_{tag}.csv")

max_steps = 3750  # 60 s at 16 ms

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

turning = False
turn_counter = 0
turn_left_speed = 0.0
turn_right_speed = 0.0

rows = []
step = 0
while robot.step(timestep) != -1:
    left_value = front_left.getValue()
    right_value = front_right.getValue()

    if turning:
        turn_counter -= 1
        if turn_counter <= 0:
            turning = False
    elif left_value > threshold or right_value > threshold:
        turning = True
        turn_counter = turn_duration
        if left_value > right_value:
            turn_left_speed = speed
            turn_right_speed = -speed
        else:
            turn_left_speed = -speed
            turn_right_speed = speed

    if turning:
        left_motor.setVelocity(turn_left_speed)
        right_motor.setVelocity(turn_right_speed)
    else:
        left_motor.setVelocity(speed)
        right_motor.setVelocity(speed)

    rows.append((step, robot.getTime(), left_value, right_value,
                 int(turning), turn_counter,
                 left_motor.getVelocity(), right_motor.getVelocity()))
    step += 1
    if step >= max_steps:
        break

with open(OUT_PATH, "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["step", "time_s", "ps7", "ps0", "turning", "turn_counter", "cmd_left", "cmd_right"])
    writer.writerows(rows)
print(f"WROTE {OUT_PATH} rows={len(rows)}", flush=True)
