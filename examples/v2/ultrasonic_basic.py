from evo import *


sensor = EvoUltrasonicSensor(Port.I2C1)

print("Distance mm:", sensor.distance())
