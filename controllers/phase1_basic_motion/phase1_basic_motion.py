"""phase1_basic_motion controller."""

# You may need to import some classes of the controller module. Ex:
#  from controller import Robot, Motor, DistanceSensor
from controller import Robot

# create the Robot instance.
robot = Robot()

# get the time step of the current world.
timestep = int(robot.getBasicTimeStep())

# You should insert a getDevice-like function in order to get the
# instance of a device of the robot. Something like:
#  motor = robot.getDevice('motorname')
#  ds = robot.getDevice('dsname')
#  ds.enable(timestep)

left_motor = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')

left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))

front_left_sensor = robot.getDevice('ps7')
front_right_sensor = robot.getDevice('ps0')

front_left_sensor.enable(timestep)
front_right_sensor.enable(timestep)

turning = False
turn_counter = 0
TURN_DURATION = 150

# Main loop:
# - perform simulation steps until Webots is stopping the controller
while robot.step(timestep) != -1:
    # Read the sensors:
    # Enter here functions to read sensor data, like:
    #  val = ds.getValue()

    # Process sensor data here.
    left_value = front_left_sensor.getValue()
    right_value = front_right_sensor.getValue()
    
    if turning:
        turn_counter -= 1
        if turn_counter <= 0:
            turning = False
    elif left_value > 150 or right_value > 150:
        turning = True
        turn_counter = TURN_DURATION
        if left_value > right_value:
            turn_left_speed = 5.0
            turn_right_speed = -5.0
        else:
            turn_left_speed = -5.0
            turn_right_speed = 5.0
            
    if turning:
        left_motor.setVelocity(turn_left_speed)
        right_motor.setVelocity(turn_right_speed)        
    else:
        left_motor.setVelocity(5.0)
        right_motor.setVelocity(5.0)
    # Enter here functions to send actuator commands, like:
    #  motor.setPosition(10.0)
    pass

# Enter here exit cleanup code.
