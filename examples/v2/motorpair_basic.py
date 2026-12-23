from evo import *

left = EvoMotor(Port.M2, Direction.COUNTERCLOCKWISE)
right = EvoMotor(Port.M1)
robot = EvoMotorPair(left, right, 64, 124)  # wheel diameter and axle track in mm

robot.straight(250)
robot.turn(90)
robot.stop()

print("Distance:", robot.distance(), "Angle:", robot.angle())
