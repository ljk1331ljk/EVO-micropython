# Line tracing test for the EvoX1EV2. Put evo_line.py on the board beside this.
# Colour sensors: left on I2C1, right on I2C2, about as far apart as the line is wide
# plus 10 mm. M2 is the left motor, M1 the right.
from evo import *
from evo_line import EvoLineTrace

hub = EvoHub()
left = EvoMotor(Port.M2, Direction.COUNTERCLOCKWISE, type=EVOMotor200)
right = EvoMotor(Port.M1, type=EVOMotor200)
robot = EvoMotorPair(left, right, wheel_diameter=64, axle_track=124)
line = EvoLineTrace(robot, EvoColorSensor(Port.I2C1), EvoColorSensor(Port.I2C2))


def press(message):
    hub.screen.clear()
    hub.screen.print(message, "press middle")
    while Button.CENTER not in hub.buttons.pressed():
        wait(10)
    while Button.CENTER in hub.buttons.pressed():
        wait(10)
    readings = line.readCalibratedReadings()  # raw until calibrated
    print(message, readings)
    return readings


white = press("Both on white,")
black = press("Both on black,")
line.calibrateColorSensor(black[0], white[0], black[1], white[1])
line.setPIDParameters(2, 0, 0.02)
press("Line between them,")
wait(500)

watch = StopWatch()
line.doubleLineFollowDegrees(1500, 1440, True)  # about 80 cm
print("done in", watch.time(), "ms")
