from evo import *


sensor = EvoTOF(Port.I2C1)

print("Distance mm:", sensor.distance())
