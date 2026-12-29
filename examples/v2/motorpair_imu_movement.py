"""Gyro-steered movement with EvoMotorPair.

Motors on M2 (left) and M1 (right), a BNO055 on I2C port 4. Put the robot on the
floor with space around it and keep it still while the gyro starts.
"""

from evo import *

left = EvoMotor(Port.M2, Direction.COUNTERCLOCKWISE)
right = EvoMotor(Port.M1)
robot = EvoMotorPair(left, right, 64, 124)

imu = EvoIMU(Port.I2C4)
robot.use_gyro(imu)

robot.straight(300)
robot.turn(90)
robot.turn(-90)
robot.straight(-300)
robot.use_gyro(False)
