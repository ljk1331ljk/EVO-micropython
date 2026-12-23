"""Argument handling shared by both motor back ends."""

import _evo

from .parameters import Direction

# Encoder counts per turn of each motor type.
COUNTS = {
    _evo.GENERICWITHENCODER: 360,
    _evo.GENERICWITHOUTENCODER: 0,
    _evo.EV3LargeMotor: 720,
    _evo.EV3MediumMotor: 720,
    _evo.GeekServoDCMotor: 360,
    _evo.ITERMK495: 1204,
    _evo.ITERMK330: 1807,
    _evo.ITERMK195: 2988,
    _evo.EVOMotor300: 2800,
    _evo.EVOMotor100: 8400,
    _evo.EVOMotor200: 4213,
    _evo.EVOMotor250: 1764,
}


def motor_args(positive_direction, gears, type, flip, default_type):
    """Also accepts the older EvoMotor(port, type, flip)."""
    if isinstance(positive_direction, int):
        if gears is not None:
            flip = bool(gears)
        type, positive_direction, gears = positive_direction, Direction.CLOCKWISE, None
    if type is None:
        type = default_type
    if positive_direction is Direction.COUNTERCLOCKWISE:
        flip = not flip
    return gear_ratio(gears), type, bool(flip)


def gear_ratio(gears):
    """Motor turns per output turn, from a number or Pybricks gear trains."""
    if gears is None:
        return 1.0
    if isinstance(gears, (int, float)):
        ratio = float(gears)
    else:
        trains = gears if isinstance(gears[0], (list, tuple)) else (gears,)
        ratio = 1.0
        for train in trains:
            ratio *= train[-1] / train[0]
    if not ratio > 0:
        raise ValueError("gears must be positive")
    return ratio


def clamp(value, low, high):
    return low if value < low else high if value > high else value


def acceleration(value):
    """One value for both, or (acceleration, deceleration)."""
    if isinstance(value, (tuple, list)):
        return float(value[0]), float(value[1])
    return float(value), float(value)
