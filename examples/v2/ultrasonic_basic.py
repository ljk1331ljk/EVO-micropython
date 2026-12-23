from evo import *


sensor = UltrasonicSensor(Port.I2C1)

print("Distance mm:", sensor.distance())
