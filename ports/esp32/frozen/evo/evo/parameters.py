"""Pybricks-style parameters for EVO programs: Port, Direction, Stop, Color, Button, Axis."""

from micropython import const

try:
    import pins
except ImportError:
    pins = None

import _evo


def _pin(name, default):
    return getattr(pins, name, default)


class Port:
    """Motor, sensor, servo and I2C port names."""

    M1 = const(1)
    M2 = const(2)
    M3 = const(3)
    M4 = const(4)
    M5 = const(5)  # EvolutionX1E V4.0 only
    M6 = const(6)  # EvolutionX1E V4.0 only

    A = M1
    B = M2
    C = M3
    D = M4
    E = M5
    F = M6

    S1 = _pin("S1", _pin("GPIO1", 10))
    S2 = _pin("S2", _pin("GPIO2", 9))
    S3 = _pin("S3", _pin("GPIO3", 8))
    S4 = _pin("S4", _pin("GPIO4", 3))

    I2C1 = _pin("I2C1", 0)
    I2C2 = _pin("I2C2", 1)
    I2C3 = _pin("I2C3", 2)
    I2C4 = _pin("I2C4", 3)
    I2C5 = _pin("I2C5", 4)
    I2C6 = _pin("I2C6", 5)
    I2C7 = _pin("I2C7", 6)
    I2C8 = _pin("I2C8", 7)

    SERVO1 = _pin("SERVO1", 101)
    SERVO2 = _pin("SERVO2", 102)
    SERVO3 = _pin("SERVO3", 103)
    SERVO4 = _pin("SERVO4", 104)


class _Name:
    def __init__(self, name):
        self.name = name

    def __repr__(self):
        return self.name


class Direction:
    """Which way a motor turns for a positive speed."""

    CLOCKWISE = _Name("Direction.CLOCKWISE")
    COUNTERCLOCKWISE = _Name("Direction.COUNTERCLOCKWISE")


class Stop:
    """What a motor does after a move. Same values as COAST, BRAKE and HOLD."""

    COAST = _evo.COAST
    BRAKE = _evo.BRAKE
    HOLD = _evo.HOLD


class Axis:
    X = const(0)
    Y = const(1)
    Z = const(2)


class Button:
    """Hub buttons."""

    LEFT = _Name("Button.LEFT")
    CENTER = _Name("Button.CENTER")
    RIGHT = _Name("Button.RIGHT")


class Color:
    """A light or surface color: hue 0..359, saturation and brightness 0..100."""

    def __init__(self, h, s=100, v=100):
        self.h = h
        self.s = s
        self.v = v

    def __eq__(self, other):
        return isinstance(other, Color) and (self.h, self.s, self.v) == (other.h, other.s, other.v)

    def __hash__(self):
        return hash((self.h, self.s, self.v))

    def __mul__(self, scale):
        return Color(self.h, self.s, max(0, min(100, self.v * scale)))

    def __repr__(self):
        for name in _COLOR_NAMES:
            if getattr(Color, name) == self:
                return "Color." + name
        return "Color(h={}, s={}, v={})".format(self.h, self.s, self.v)

    def rgb(self):
        """The color as (red, green, blue), 0..255 each."""
        h = (self.h % 360) / 60
        v = self.v * 255 / 100
        c = v * self.s / 100
        x = c * (1 - abs(h % 2 - 1))
        m = v - c
        r, g, b = ((c, x, 0), (x, c, 0), (0, c, x), (0, x, c), (x, 0, c), (c, 0, x))[int(h) % 6]
        return int(r + m + 0.5), int(g + m + 0.5), int(b + m + 0.5)


_COLOR_NAMES = (
    "RED",
    "ORANGE",
    "YELLOW",
    "GREEN",
    "CYAN",
    "BLUE",
    "VIOLET",
    "MAGENTA",
    "WHITE",
    "GRAY",
    "BLACK",
    "BROWN",
    "NONE",
)

Color.RED = Color(0)
Color.ORANGE = Color(30)
Color.YELLOW = Color(60)
Color.GREEN = Color(120)
Color.CYAN = Color(180)
Color.BLUE = Color(240)
Color.VIOLET = Color(270)
Color.MAGENTA = Color(300)
Color.WHITE = Color(0, 0, 100)
Color.GRAY = Color(0, 0, 50)
Color.BLACK = Color(0, 0, 10)
Color.BROWN = Color(30, 100, 50)
Color.NONE = Color(0, 0, 0)
