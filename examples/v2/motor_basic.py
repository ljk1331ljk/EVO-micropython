from evo import *

motor = EvoMotor(Port.M1)

motor.run_angle(360, 360)    # one turn at 360 deg/s
motor.run_speed(360)         # keeps turning
wait(1000)
motor.brake()

motor.run(1500)              # power mode, -4095..4095
wait(500)
motor.stop()

print("Angle:", motor.angle())
