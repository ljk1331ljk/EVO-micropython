"""EVO firmware API with Pybricks-style names.

``from evo import *`` gives EvoMotor, EvoMotorPair, EvoHub, the sensors, Port,
Direction, Stop, Color, wait() and StopWatch, plus the system functions and
constants of the native module.

Pybricks differences: EvoMotorPair is its DriveBase, run() is power mode
(-4095..4095) and run_speed() is its speed-controlled run().
"""

import _evo
from _evo import *

from ._async import maybe_async, multitask, run_task
from .devices import (
    IMU,
    ColorSensor,
    EvoColorSensor,
    EvoIMU,
    EvoLineSensor,
    EvoServo,
    EvoTOF,
    LineSensor,
    Servo,
    UltrasonicSensor,
)
from .hubs import EvoHub, getRGBCount, setRGB
from .parameters import Axis, Button, Color, Direction, Port, Stop
from .tools import StopWatch, wait

try:
    import _evo_v4
except ImportError:
    _evo_v4 = None

M5 = 5
M6 = 6

if _evo_v4 is None:
    from ._motor_classic import EvoMotor, EvoMotorPair

    def EvoMecanum(front_left, front_right, rear_left, rear_right):
        return _evo.EvoMecanum(
            front_left.native(), front_right.native(), rear_left.native(), rear_right.native()
        )

    def EvoLineTrace(robot, left_sensor, right_sensor):
        return _evo.EvoLineTrace(
            robot.native(),
            getattr(left_sensor, "_sensor", left_sensor),
            getattr(right_sensor, "_sensor", right_sensor),
        )
else:
    from ._motor_v4 import EvoMotor, EvoMotorPair

    def EvoMecanum(*motors):
        raise NotImplementedError("EvoMecanum is not available on this board yet")

    def EvoLineTrace(*args):
        raise NotImplementedError("EvoLineTrace is not available on this board yet")


__all__ = tuple(name for name in dir(_evo) if not name.startswith("_")) + (
    "M5",
    "M6",
    "EvoMotor",
    "EvoMotorPair",
    "EvoMecanum",
    "EvoLineTrace",
    "EvoHub",
    "setRGB",
    "getRGBCount",
    "EvoServo",
    "EvoColorSensor",
    "EvoTOF",
    "EvoLineSensor",
    "EvoIMU",
    # The older names.
    "ColorSensor",
    "UltrasonicSensor",
    "LineSensor",
    "IMU",
    "Servo",
    "Axis",
    "Button",
    "Color",
    "Direction",
    "Port",
    "Stop",
    "StopWatch",
    "wait",
    "multitask",
    "run_task",
    "maybe_async",
)
