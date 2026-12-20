"""Demo controller for worlds/main.wbt: cruise forward, pivot on obstacle.

The calibrated stateful controller used for the measured Phase 1 grid is
controllers/phase1_corner_eval. This file keeps the original interactive demo
behaviour with the same calibrated parameters (threshold 150, 50-step turn,
5.0 rad/s).
"""

from controller import Robot

robot = Robot()
timestep = int(robot.getBasicTimeStep())

left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))

front_left_sensor = robot.getDevice("ps7")
front_right_sensor = robot.getDevice("ps0")
front_left_sensor.enable(timestep)
front_right_sensor.enable(timestep)

SPEED = 5.0
THRESHOLD = 150.0
TURN_DURATION = 50

turning = False
turn_counter = 0
turn_left_speed = SPEED
turn_right_speed = -SPEED

while robot.step(timestep) != -1:
    left_value = front_left_sensor.getValue()
    right_value = front_right_sensor.getValue()

    if turning:
        turn_counter -= 1
        if turn_counter <= 0:
            turning = False
    elif left_value > THRESHOLD or right_value > THRESHOLD:
        turning = True
        turn_counter = TURN_DURATION
        if left_value > right_value:
            turn_left_speed = SPEED
            turn_right_speed = -SPEED
        else:
            turn_left_speed = -SPEED
            turn_right_speed = SPEED

    if turning:
        left_motor.setVelocity(turn_left_speed)
        right_motor.setVelocity(turn_right_speed)
    else:
        left_motor.setVelocity(SPEED)
        right_motor.setVelocity(SPEED)
