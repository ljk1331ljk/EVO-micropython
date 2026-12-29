"""Sensors and servos with Pybricks-style names."""

from ._async import reading
from .parameters import Color


class Servo:
    """A servo on SERVO1.. (or a free GPIO)."""

    def __init__(self, port, *args, **kwargs):
        from EvoServo import EvoServo

        self._servo = EvoServo(port, *args, **kwargs)

    def angle(self, angle=None):
        """Moves to an angle, or returns the last one."""
        if angle is None:
            return self._servo.getPosition()
        self._servo.write(angle)

    def __getattr__(self, name):
        return getattr(self._servo, name)


class EvoColorSensor:
    """EVO RGB color sensor on an I2C port."""

    def __init__(self, port, *args, **kwargs):
        from EvoColorSensor import EvoColorSensor

        self._sensor = EvoColorSensor(port, *args, **kwargs)
        self._black, self._white = 0, 255
        self._colors = (
            Color.RED,
            Color.YELLOW,
            Color.GREEN,
            Color.BLUE,
            Color.WHITE,
            Color.BLACK,
            Color.NONE,
        )

    # As in Pybricks, the readings are awaited inside run_task().

    def hsv(self):
        return reading(self._hsv)

    def _hsv(self):
        h, s, v = self._sensor.getHSV()
        return Color(int(h), int(s * 100), int(v * 100))

    def rgb(self):
        return reading(self._sensor.getRGB)

    def color(self):
        """The detectable color closest to what the sensor sees."""
        return reading(self._color)

    def _color(self):
        seen = self._hsv()
        r1, g1, b1 = seen.rgb()

        def distance(color):
            r2, g2, b2 = color.rgb()
            return (r1 - r2) ** 2 + (g1 - g2) ** 2 + (b1 - b2) ** 2

        return min(self._colors, key=distance)

    def detectable_colors(self, colors=None):
        if colors is None:
            return self._colors
        self._colors = tuple(colors)

    def light(self):
        """Brightness of the surface, 0..255."""
        return reading(self._light)

    def _light(self):
        # The clear channel. rgb() is divided by it, so only tells the color.
        cycles = round(self._sensor.getIntegrationTime() / 2.4)
        full = min(65535, 1024 * cycles)
        return min(255, self._sensor.getRawClear() * 255 // full)

    def reflection_range(self, black, white):
        """The light() readings that reflection() reports as 0 and 100."""
        if white <= black:
            raise ValueError("white must be brighter than black")
        self._black, self._white = black, white

    def reflection(self):
        return reading(self._reflection)

    def _reflection(self):
        value = (self._light() - self._black) * 100 // (self._white - self._black)
        return max(0, min(100, value))

    def __getattr__(self, name):
        return getattr(self._sensor, name)


class EvoUltrasonicSensor:
    """EVO distance sensor (time of flight) on an I2C port."""

    def __init__(self, port, *args, **kwargs):
        from EvoTOF import EvoTOF

        self._sensor = EvoTOF(port, *args, **kwargs)

    def distance(self):
        """mm."""
        return reading(self._sensor.getDistance)

    def __getattr__(self, name):
        return getattr(self._sensor, name)


class EvoLineSensor:
    """Line sensor array on an I2C port."""

    def __init__(self, port, *args, **kwargs):
        from EvoLineLeader import EvoLineLeader

        self._sensor = EvoLineLeader(port, *args, **kwargs)

    def read(self, index):
        return reading(lambda: self._sensor.readPosition(index))

    def read_all(self):
        return reading(self._sensor.readAll)


class EvoIMU:
    """BNO055 orientation sensor on an I2C port. Heading is clockwise positive and
    does not wrap at 360. Read it at least once per half turn."""

    def __init__(self, port, address=None):
        from EvoIMU import EvoIMU
        from I2CDevice import I2CA

        self.device = None
        # The address that answers first, or waiting for the other one is wasted.
        I2CA.switch_channel(port)
        found = I2CA.i2c.scan()
        addresses = (address,) if address else sorted((0x28, 0x29), key=lambda a: a not in found)
        for address in addresses:
            try:
                self.device = EvoIMU(port, address=address)
                break
            except OSError:
                pass
        if self.device is None:
            raise OSError("BNO055 not detected")
        self.device._setMode(0x08)  # without the compass, which motors disturb
        self._last = self.device.getEulerX()
        self._turned = 0.0
        self._offset = 0.0
        self._busy = False

    def __getattr__(self, name):
        return getattr(self.device, name)

    def busy(self):
        """True while the main program uses the bus, so a timer must not."""
        return self._busy or self.device.i2c.busy

    def heading(self):
        self._busy = True
        try:
            now = self.device.getEulerX()
            self._turned += (now - self._last + 180) % 360 - 180
            self._last = now
        finally:
            self._busy = False
        return self._turned + self._offset

    def reset_heading(self, angle=0):
        self._offset += angle - self.heading()

    def ready(self):
        """True once the gyro is calibrated. Keep the robot still for a few seconds."""
        return (self.device._reg8(0x35) >> 4) & 3 == 3

    def _vector(self, register, scale):
        import ustruct

        self.device._select()
        data = self.device.i2c.readfrom_mem(self.device.channel, self.device.address, register, 6)
        return tuple(v / scale for v in ustruct.unpack("<hhh", data))

    def angular_velocity(self):
        """(x, y, z) in deg/s."""
        return self._vector(0x14, 16)

    def acceleration(self):
        """(x, y, z) in mm/s^2, including gravity."""
        return self._vector(0x08, 0.1)

    def stationary(self):
        return all(abs(rate) < 2 for rate in self.angular_velocity())

    def tilt(self):
        """(pitch, roll) in degrees."""
        euler = self.device.getEuler()
        return euler[2], euler[1]


# The names before every sensor had Evo in front. Older programs still use them.
IMU = EvoIMU
ColorSensor = EvoColorSensor
UltrasonicSensor = EvoUltrasonicSensor
LineSensor = EvoLineSensor
