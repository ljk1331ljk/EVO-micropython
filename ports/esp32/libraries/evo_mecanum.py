"""Mecanum drive for the EvoX1EV2, as a library you import when you need it.

    from evo import *
    from evo_mecanum import EvoMecanum      # after "from evo import *"

    drive = EvoMecanum(front_left, front_right, rear_left, rear_right)
    drive.moveDegrees(0, 500, 0, 720)       # 720 deg of wheel travel forward

x is sideways (right is positive), y is forward, turn is clockwise. Speeds are
in deg/s of the wheels, accelerations in deg/s^2, and movePower() takes power,
-4095..4095. On the X1E and X1P, EvoMecanum is built in and takes power
everywhere, so check the speeds of a program you bring over.

The motor controller runs the wheels as two pairs, front and rear. Each pair is
held in step, and the two pairs are given the same timing.
"""

import math
from time import sleep_ms

import _evo

try:
    import _evo_v4
except ImportError:
    raise ImportError(
        "evo_mecanum is for the EvoX1EV2. On the X1E and X1P, EvoMecanum is built in"
    )

from evo import _async
from evo.parameters import Stop

__version__ = "0.1.0"


def _check_firmware():
    version = _evo.get_firmware_version()
    major = version.split()[0].lstrip("v").split(".")[0]
    if not (major.isdigit() and int(major) >= 2 and hasattr(_async, "Claim")):
        raise RuntimeError(
            "evo_mecanum needs EVO MicroPython 2.0.0 or newer, this board has " + version
        )


_check_firmware()

_WHEEL = 64  # the controller is tuned on a 64 mm wheel; only degrees are used here
_SPACING = 130  # mm, only scales the controller's correction inside a pair
_MAX_POWER = 4000
# (offset, per_rpm) of the motor profiles the controller has.
_PROFILES = {_evo.EVOMotor300: (220.0, 15.8), _evo.EVOMotor200: (100.0, 24.0)}

ACCEL_NONE, ACCEL_TRAPEZOID, ACCEL_SCURVE = 0, 1, 2


def wheel_targets(x, y, turn):
    """(front left, front right, rear left, rear right), none faster than the
    largest of x, y and turn."""
    wheels = [y + x + turn, y - x - turn, y - x + turn, y + x - turn]
    most = max(abs(w) for w in wheels)
    limit = max(abs(x), abs(y), abs(turn))
    if most > limit > 0:
        wheels = [w * limit / most for w in wheels]
    return wheels


def _pairs(wheels):
    """[(c, h)] of the front and the rear pair: left = c + h, right = c - h."""
    fl, fr, rl, rr = wheels
    return [((fl + fr) / 2, (fl - fr) / 2), ((rl + rr) / 2, (rl - rr) / 2)]


class EvoMecanum:
    def __init__(self, front_left, front_right, rear_left, rear_right):
        motors = (front_left, front_right, rear_left, rear_right)
        if len({m.port for m in motors}) != 4:
            raise ValueError("the four motors need different ports")
        first = motors[0]
        if any(m._type != first._type or m._gear != first._gear for m in motors):
            raise ValueError("all four motors need the same type and gears")
        if first._profile is None and first._type not in _PROFILES:
            raise ValueError("use EVOMotor300 or EVOMotor200, or set_profile() each motor")
        self._motors = motors
        self._ports = tuple(m.port for m in motors)
        self._k = first._mm_per_deg  # mm at the wheel per degree of output
        self._groups = []
        for left, right in ((front_left, front_right), (rear_left, rear_right)):
            group = _evo_v4.Group((left._config, right._config))
            if first._profile is not None:
                group.set_profile(*first._profile)
            group.set_robot(_WHEEL, _SPACING, 0)
            group.begin()
            self._groups.append(group)
        self._accel, self._decel = 700, 550
        self._profile = ACCEL_SCURVE
        self._then = Stop.BRAKE
        self._start_speed = self._end_speed = 0
        self._sync = (4.0, 0.0, 0.15)
        self._running = None  # the claim of a move that takes time
        self._last = [(0, 0), (0, 0)]  # speeds last given to drive(), mm/s

    # ---- settings

    def setAcceleration(self, acceleration):
        self._accel = abs(acceleration)

    def getAcceleration(self):
        return self._accel

    def setDeceleration(self, deceleration):
        self._decel = abs(deceleration)

    def getDeceleration(self):
        return self._decel

    def setAccelerationProfile(self, profile):
        """ACCEL_NONE starts and stops as fast as the motors can. The controller's
        ramps are always S-curves, so TRAPEZOID and SCURVE are the same."""
        if profile not in (ACCEL_NONE, ACCEL_TRAPEZOID, ACCEL_SCURVE):
            raise ValueError("invalid acceleration profile")
        self._profile = profile

    def getAccelerationProfile(self):
        return self._profile

    def setStopBehavior(self, behaviour):
        if behaviour not in (Stop.COAST, Stop.BRAKE, Stop.HOLD):
            raise ValueError("invalid stop behavior")
        self._then = behaviour

    setStopBehaviour = setStopBehavior

    # Kept so that X1E programs run. The controller has no use for them.
    def setStartSpeed(self, speed):
        self._start_speed = abs(speed)

    def setEndSpeed(self, speed):
        self._end_speed = abs(speed)

    def setSyncPID(self, kp, ki, kd):
        self._sync = (kp, ki, kd)

    def getSyncPID(self):
        return self._sync

    # ---- helpers

    def _fastest(self):
        """The fastest wheel speed, deg/s, that the motors can hold."""
        first = self._motors[0]
        offset, per_rpm = (first._profile or _PROFILES.get(first._type))[:2]
        rpm = 0.85 * (_MAX_POWER - offset) / per_rpm
        limit = rpm * 6 / first._gear
        return min([limit] + [m._max_speed for m in self._motors])

    def _ramps(self):
        if self._profile == ACCEL_NONE:
            return 50000.0, 50000.0
        k = self._k
        return (
            max(10.0, min(50000.0, self._accel * k)),
            max(10.0, min(50000.0, self._decel * k)),
        )

    def _claim(self):
        def lost(ports):
            # One of the motors was taken: its partner stops by itself, the other pair here.
            for i, group in enumerate(self._groups):
                if not any(p in ports for p in self._ports[2 * i : 2 * i + 2]):
                    group.halt(Stop.COAST)

        self._running = None
        return _async.Claim(self._ports, lost)

    def _halt(self, then):
        for group in self._groups:
            group.halt(then)
        self._last = [(0, 0), (0, 0)]

    def _wheel_speeds(self, x, y, turn):
        """wheel_targets() in deg/s, slowed down if the motors cannot do them."""
        wheels = wheel_targets(x, y, turn)
        most = max(abs(w) for w in wheels)
        fastest = self._fastest()
        if most > fastest:
            wheels = [w * fastest / most for w in wheels]
        return wheels

    def _drive(self, speeds):
        """Ramps to the (c, h) speeds of both pairs, mm/s, all arriving together."""
        deltas = []
        for new, old in zip(speeds, self._last):
            deltas.append((abs(new[0] - old[0]), abs(new[1] - old[1])))
        most = max(max(d) for d in deltas) or 1
        accel, decel = self._ramps()
        for i, group in enumerate(self._groups):
            c, h = speeds[i]
            dc, dh = deltas[i]
            share_c, share_h = dc / most or 1, dh / most or 1
            group.drive(
                c,
                h,
                max(1.0, abs(c)),
                max(1.0, accel * share_c),
                max(1.0, decel * share_c),
                max(1.0, abs(h)),
                max(1.0, accel * share_h),
                max(1.0, decel * share_h),
            )
        self._last = speeds

    def _finish(self, claim, steps, cancel=None):
        def stop():
            if claim.current():
                self._halt(Stop.COAST)

        self._running = claim
        return _async.perform(steps, cancel or stop)

    # ---- moving until the next command

    def moveSpeed(self, x, y, turn):
        """Keeps moving, speed controlled, until the next command."""
        speeds = _pairs([w * self._k for w in self._wheel_speeds(x, y, turn)])
        self._claim()
        self._drive(speeds)

    move = moveSpeed

    def movePower(self, x, y, turn):
        """Power mode, -4095..4095, without speed control."""
        wheels = wheel_targets(round(x), round(y), round(turn))
        self._running = None
        _async.Claim(self._ports)  # no partner to stop: each motor gets its own power
        self._last = [(0, 0), (0, 0)]
        for motor, power in zip(self._motors, wheels):
            motor.run(int(power))

    # ---- moves with an end

    def moveDegrees(self, x, y, turn, degrees, stopBehavior=None):
        """Moves until the fastest wheel has turned ``degrees``; the others turn in
        proportion."""
        then = self._then if stopBehavior is None else stopBehavior
        wheels = self._wheel_speeds(x, y, turn)
        most = max(abs(w) for w in wheels)
        claim = self._claim()
        self._last = [(0, 0), (0, 0)]
        if not most or not degrees:
            self._halt(then)
            return _async.done()
        k = self._k
        distance = abs(degrees) * k  # of the fastest wheel, mm
        speed = max(1.0, most * k)
        accel, decel = self._ramps()
        for group, (c, h) in zip(self._groups, _pairs([w / most * distance for w in wheels])):
            # Scaling the limits by the pair's share gives both pairs the same timing.
            share = max(abs(c), abs(h)) / distance or 1
            group.move(
                c,
                h,
                max(1.0, speed * share),
                max(10.0, accel * share),
                max(10.0, decel * share),
                then,
            )

        def steps():
            while claim.current():
                done = [group.done() for group in self._groups]
                for group, over in zip(self._groups, done):
                    if over:
                        group.check()  # raises if a wheel stalled, and stops both pairs
                if all(done):
                    break
                yield

        return self._finish(claim, steps())

    runDegrees = moveDegrees

    def moveTime(self, x, y, turn, timems, slowdowntime=200, stopBehavior=None):
        """Moves for ``timems`` ms, slowing down over the last ``slowdowntime``."""
        if timems < 0:
            raise ValueError("time must be >= 0")
        then = self._then if stopBehavior is None else stopBehavior
        slow = max(0, min(slowdowntime, timems))
        speeds = _pairs([w * self._k for w in self._wheel_speeds(x, y, turn)])
        claim = self._claim()
        self._last = [(0, 0), (0, 0)]
        self._drive(speeds)

        def slow_down():
            if not claim.current() or not slow:
                return
            seconds = slow / 1000
            for group, (c, h) in zip(self._groups, speeds):
                group.drive(
                    0,
                    0,
                    max(1.0, abs(c)),
                    max(1.0, abs(c) / seconds),
                    max(1.0, abs(c) / seconds),
                    max(1.0, abs(h)),
                    max(1.0, abs(h) / seconds),
                    max(1.0, abs(h) / seconds),
                )

        over = []

        def end():
            if claim.current():
                self._halt(then)
            over.append(True)

        if not _async.run_task():
            self._running = claim
            try:
                sleep_ms(int(timems - slow))
                slow_down()
                sleep_ms(int(slow))
            except BaseException:
                self._halt(Stop.COAST)
                raise
            end()
            return None

        # On timers, so that it ends even if nothing awaits it.
        _async.later(timems - slow, slow_down)
        _async.later(timems, end)

        def steps():
            while claim.current() and not over:
                yield

        return self._finish(claim, steps())

    runTime = moveTime

    # ---- stopping and measuring

    def stop(self, stopBehavior=Stop.BRAKE):
        self._claim()
        self._halt(stopBehavior)

    def hold(self):
        self.stop(Stop.HOLD)

    def brake(self):
        self.stop(Stop.BRAKE)

    def coast(self):
        self.stop(Stop.COAST)

    def resetAngle(self):
        for motor in self._motors:
            motor.reset_angle(0)

    def isBusy(self):
        """True while a moveDegrees() or moveTime() is running."""
        claim = self._running
        if claim is None or not claim.current():
            return False
        return not all(group.done() for group in self._groups)

    def deinit(self):
        self.stop()
        for group in self._groups:
            group.close()
