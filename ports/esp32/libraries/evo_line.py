"""Line tracing with two colour sensors for the EvoX1EV2, as a library you import
when you need it. It has the calls of the EvoLineTrace built into the X1E and X1P.

    from evo import *
    from evo_line import EvoLineTrace       # after "from evo import *"

    line = EvoLineTrace(robot, left_sensor, right_sensor)
    line.setPIDParameters(2, 0, 0.02)
    line.doubleLineFollowDegrees(1500, 720, True)

``speed`` is motor power, -4095..4095, as on the X1E and X1P, and so is the
correction, kp * error + ki * sum + kd * change per second.
"""

from time import ticks_diff, ticks_us

import _evo

try:
    import _evo_v4
except ImportError:
    raise ImportError("evo_line is for the EvoX1EV2. On the X1E and X1P, EvoLineTrace is built in")

from evo import _async

__version__ = "0.1.0"


def _check_firmware():
    version = _evo.get_firmware_version()
    major = version.split()[0].lstrip("v").split(".")[0]
    if not (major.isdigit() and int(major) >= 2 and hasattr(_async, "Claim")):
        raise RuntimeError(
            "evo_line needs EVO MicroPython 2.0.0 or newer, this board has " + version
        )


_check_firmware()

LEFT, RIGHT, BOTH = 0, 1, 2

_CLEAR = 0x80 | 0x14  # command bit, clear channel of the TCS34725
_PERIOD_US = 10000  # the motor controller writes the motors at 100 Hz


class _Sensor:
    """Reads only the clear channel, which is much quicker than all four."""

    def __init__(self, sensor):
        sensor = getattr(sensor, "_sensor", sensor)  # ColorSensor or EvoColorSensor
        self.bus = sensor.i2c
        self.channel = sensor.channel
        self.address = sensor.address
        self.data = bytearray(2)

    def read(self):
        bus = self.bus
        bus.busy = True  # keeps a gyro timer off the bus
        try:
            bus.switch_channel(self.channel)
            bus.i2c.readfrom_mem_into(self.address, _CLEAR, self.data)
        finally:
            bus.busy = False
        return self.data[0] | self.data[1] << 8


class EvoLineTrace:
    LEFT, RIGHT, BOTH = LEFT, RIGHT, BOTH

    def __init__(self, robot, left_sensor, right_sensor):
        self._motors = (robot.left_motor, robot.right_motor)
        self._left = _Sensor(left_sensor)
        self._right = _Sensor(right_sensor)
        self._pid = (1.0, 0.0, 0.0)
        self._range = ((-1, -1), (-1, -1))

    def setPIDParameters(self, kp, ki, kd):
        self._pid = (float(kp), float(ki), float(kd))

    def getPIDParameters(self):
        return self._pid

    def calibrateColorSensor(self, left_min, left_max, right_min, right_max):
        """Raw readings on black and white, which are then read as 0 and 500.
        -1, -1 leaves a sensor's readings as they are."""
        for low, high in ((left_min, left_max), (right_min, right_max)):
            if not (low == high == -1) and (low == -1 or high == -1 or low >= high):
                raise ValueError("use -1, -1 or a minimum less than maximum")
        self._range = ((left_min, left_max), (right_min, right_max))

    def readCalibratedReadings(self):
        values = []
        for sensor, (low, high) in zip((self._left, self._right), self._range):
            value = sensor.read()
            if low != -1:
                value = max(0, min(500, (value - low) * 500 // (high - low)))
            values.append(value)
        return tuple(values)

    # ---- following

    def doubleLineFollowDegrees(self, speed, degrees, stop):
        """The line runs between the two sensors."""
        return self._follow(speed, lambda left, right: left - right, stop, degrees=degrees)

    def singleLineFollowDegrees(self, side, speed, threshold, degrees, stop):
        """Follows one edge of the line with one sensor."""
        return self._follow(speed, self._edge(side, threshold), stop, degrees=degrees)

    def doubleLineFollowJunction(self, speed, junction_type, junction_threshold, stop):
        return self._follow(
            speed,
            lambda left, right: left - right,
            stop,
            junction=self._junction(junction_type, junction_threshold),
        )

    def singleLineFollowJunction(
        self, side, speed, threshold, junction_type, junction_threshold, stop
    ):
        return self._follow(
            speed,
            self._edge(side, threshold),
            stop,
            junction=self._junction(junction_type, junction_threshold),
        )

    def _edge(self, side, threshold):
        if side == LEFT:
            return lambda left, right: left - threshold
        if side == RIGHT:
            return lambda left, right: threshold - right
        raise ValueError("side must be LEFT or RIGHT")

    def _junction(self, kind, threshold):
        if kind == LEFT:
            return lambda left, right: left <= threshold
        if kind == RIGHT:
            return lambda left, right: right <= threshold
        if kind == BOTH:
            return lambda left, right: left <= threshold and right <= threshold
        raise ValueError("junction type must be LEFT, RIGHT or BOTH")

    def _follow(self, speed, error_of, stop, degrees=None, junction=None):
        if degrees is not None and degrees < 0:
            raise ValueError("degrees must be >= 0")
        left, right = self._motors
        claim = _async.Claim((left.port, right.port))

        def coast():
            if claim.current():
                left.coast()
                right.coast()

        def steps():
            start = (left.angle(), right.angle()) if degrees is not None else None
            kp, ki, kd = self._pid
            total, previous, last = 0.0, None, 0
            direction = -1 if speed < 0 else 1
            while claim.current():
                if degrees is not None:
                    turned = (abs(left.angle() - start[0]) + abs(right.angle() - start[1])) // 2
                    if turned >= degrees:
                        break
                readings = self.readCalibratedReadings()
                if junction is not None and junction(*readings):
                    break
                now = ticks_us()
                if previous is None or ticks_diff(now, last) >= _PERIOD_US:
                    error = error_of(*readings)
                    change = 0.0
                    if previous is not None:
                        seconds = ticks_diff(now, last) / 1000000
                        total += error * seconds
                        change = (error - previous) / seconds
                    previous, last = error, now
                    correction = direction * round(kp * error + ki * total + kd * change)
                    # Not motor.run(), which would be a new command for the motor
                    # and end this one.
                    left._group.power(max(-4095, min(4095, int(speed) + correction)))
                    right._group.power(max(-4095, min(4095, int(speed) - correction)))
                yield
            if claim.current():
                if stop:
                    left.brake()
                    right.brake()
                else:
                    coast()

        return _async.perform(steps(), coast)
