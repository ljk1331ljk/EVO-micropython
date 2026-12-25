# Mecanum test for the EvoX1EV2. Put evo_mecanum.py on the board beside this.
# Do the first run with the wheels off the ground.
from evo import *
from evo_mecanum import EvoMecanum

# Change the ports and type to match your robot. The left side turns the other way.
front_left = EvoMotor(Port.M1, Direction.COUNTERCLOCKWISE, type=EVOMotor200)
front_right = EvoMotor(Port.M2, type=EVOMotor200)
rear_left = EvoMotor(Port.M3, Direction.COUNTERCLOCKWISE, type=EVOMotor200)
rear_right = EvoMotor(Port.M4, type=EVOMotor200)
drive = EvoMecanum(front_left, front_right, rear_left, rear_right)
hub = EvoHub()


def test(name, x, y, turn, degrees=720):
    hub.screen.clear()
    hub.screen.print(name)
    print(name)
    drive.moveDegrees(x, y, turn, degrees)
    wait(1000)


wait(1000)
test("forward", 0, 400, 0)
test("back", 0, -400, 0)
test("right", 400, 0, 0)
test("left", -400, 0, 0)
test("turn right", 0, 0, 300)
test("front-right", 400, 400, 0)
drive.coast()
