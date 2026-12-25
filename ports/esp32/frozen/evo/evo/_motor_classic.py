"""EvoMotor and EvoMotorPair for the EVOX1E and EVOX1P.

The Pybricks-style functions use the native motor code underneath. Older
camelCase functions are passed on to it unchanged.
"""

import math
import time

import _evo

from . import _async
from ._common import acceleration as _both, clamp, motor_args
from .parameters import Stop
from .tools import StopWatch, wait as _wait

_TICK = 10  # ms

# Motors with a command that goes on while the program does other things.
_active = []
_timer = None

# Pairs that have started a move in the background.
_pairs = []


def stop_all():
    """Stops what is still moving on its own, when a program ends."""
    for pair in _pairs:
        if pair._pair.running():
            pair.stop()
    del _pairs[:]
    for motor in _active[:]:
        motor.stop()


def _tick(_=None):
    global _timer
    for motor in list(_active):
        motor._step()
    if not _active and _timer is not None:
        _timer.deinit()
        _timer = None


def _start_timer():
    global _timer
    if _timer is None:
        from machine import Timer

        _timer = Timer(3)
        _timer.init(period=_TICK, mode=Timer.PERIODIC, callback=_tick)


class EvoMotor:
    """A motor on M1 to M4. Angles in degrees, speeds in deg/s."""

    def __init__(self, port, positive_direction=None, gears=None, type=None, flip=False):
        self._gear, self._type, flip = motor_args(
            positive_direction, gears, type, flip, _evo.GENERICWITHENCODER
        )
        self.port = port
        self._motor = _evo.EvoMotor(port=port, type=self._type, flip=flip)
        self._offset = 0
        self._max_speed = 5000.0
        self._job = None
        self._restore = None  # settings to put back when the job ends

    def native(self):
        self._cancel()
        return self._motor

    def __getattr__(self, name):
        # Older functions: runPower, runSpeed, runAngle, setSpeedPID, ...
        method = getattr(self._motor, name)

        def call(*args):
            # Reading or setting something does not take the motor from a move.
            if not name.startswith(("get", "set")):
                self._cancel()
            return method(*args)

        return call

    def limits(self, speed=None, acceleration=None):
        """Sets the top speed in deg/s. These boards have no motor acceleration limit."""
        if speed is None and acceleration is None:
            return self._max_speed, None
        if speed is not None:
            self._max_speed = abs(float(speed))

    def _cancel(self):
        """A command for this motor: whatever had it before is over."""
        _async.Claim((self.port,))
        self._job = None
        if self in _active:
            _active.remove(self)
        if self._restore is not None:
            restore, self._restore = self._restore, None
            restore()

    # ---- measuring

    def angle(self):
        return int(round(self._motor.getAngle() / self._gear + self._offset))

    def reset_angle(self, angle=0):
        self._cancel()
        self._motor.resetAngle()
        self._offset = angle

    def speed(self, window=50):
        start = self._motor.getAngle()
        time.sleep_ms(int(window))
        return (self._motor.getAngle() - start) * 1000 / window / self._gear

    def stalled(self):
        return self._motor.getStalled()

    def done(self):
        return self._job is None

    # ---- moving

    def stop(self):
        self._cancel()
        self._motor.coast()

    def coast(self):
        self.stop()

    def brake(self):
        self._cancel()
        self._motor.brake()

    def hold(self):
        self._cancel()
        self._motor.hold()

    def run(self, power):
        """Power mode, -4095..4095, without speed control."""
        self._cancel()
        self._motor.runPower(clamp(int(power), -4095, 4095))

    def dc(self, duty):
        """Power mode in percent, -100..100."""
        self.run(clamp(duty, -100, 100) * 40.95)

    def _speed_dps(self, speed):
        """Speed of the motor shaft, limited."""
        return clamp(speed, -self._max_speed, self._max_speed) * self._gear

    def _start(self, job, wait, result=None, restore=None):
        """Runs ``job``. With ``wait``, waits for it or returns it to be awaited."""
        self._cancel()
        self._motor.clearStall()
        self._motor.resetSpeedControl()
        self._job = job
        self._restore = restore
        if wait and not _async.run_task():
            try:
                while self._job is not None:
                    self._step()
                    _wait(_TICK)
            except BaseException:
                self.stop()
                raise
            return result() if result else None
        _active.append(self)
        _start_timer()
        self._step()
        if not wait:
            return None

        def steps():
            while self._job is job:
                yield
            return result() if result else None

        def cancel():
            if self._job is job:
                self.stop()

        return _async.Awaitable(steps(), cancel)

    def _end(self, then):
        self._cancel()
        if then == Stop.HOLD:
            self._motor.hold()
        elif then == Stop.BRAKE:
            self._motor.brake()
        else:
            self._motor.coast()

    def _step(self):
        if self._job is not None and self._job():
            self._job = None
            if self in _active:
                _active.remove(self)

    def run_speed(self, speed):
        """Keeps turning at this speed until the next command (Pybricks run())."""
        dps = self._speed_dps(speed)
        if not dps:
            return self.stop()

        def job():
            self._motor.runSpeed(dps)

        self._start(job, False)

    def run_time(self, speed, time, then=Stop.HOLD, wait=True):
        dps = self._speed_dps(speed)
        watch = StopWatch()

        def job():
            if watch.time() >= time or not dps:
                self._end(then)
                return True
            self._motor.runSpeed(dps)

        return self._start(job, wait)

    def _to(self, speed, target, then, wait):
        """target is the angle of the motor shaft."""
        direction = 1 if target >= self._motor.getAngle() else -1
        dps = abs(self._speed_dps(speed)) * direction

        def job():
            if (target - self._motor.getAngle()) * direction <= 0 or not dps:
                self._end(then)
                return True
            if self._motor.getStalled():
                self._end(Stop.BRAKE)
                return True
            self._motor.runSpeed(dps)

        return self._start(job, wait)

    def run_angle(self, speed, rotation_angle, then=Stop.HOLD, wait=True):
        if speed < 0:
            rotation_angle = -rotation_angle
        target = self._motor.getAngle() + rotation_angle * self._gear
        return self._to(speed, target, then, wait)

    def run_target(self, speed, target_angle, then=Stop.HOLD, wait=True):
        return self._to(speed, (target_angle - self._offset) * self._gear, then, wait)

    def run_until_stalled(self, speed, then=Stop.COAST, duty_limit=100):
        dps = self._speed_dps(speed)
        if not dps:
            raise ValueError("speed cannot be zero")
        most = max(1, int(clamp(duty_limit, 0, 100) * 40.95))
        timeout = self._motor.getStallTimeout()

        def job():
            if self._motor.getStalled():
                self._end(then)
                return True
            self._motor.runSpeed(dps)

        def restore():
            self._motor.setSpeedLimits(120, 4095)
            self._motor.setStallTimeout(timeout)

        self._cancel()  # first, so that an earlier restore does not undo these
        self._motor.setSpeedLimits(min(120, most), most)
        self._motor.setStallTimeout(200)
        return self._start(job, True, self.angle, restore)

    def track_target(self, target_angle):
        target = (target_angle - self._offset) * self._gear
        most = self._speed_dps(self._max_speed)

        def job():
            self._motor.runSpeed(clamp((target - self._motor.getAngle()) * 8, -most, most))

        self._start(job, False)


class EvoMotorPair:
    """Two motors that drive a robot.

    straight(), turn() and arc() take mm and degrees and keep the wheels in step
    with the encoders. Their speed is a motor power, set with settings().
    """

    def __init__(
        self, left_motor, right_motor, wheel_diameter=None, axle_track=None, trim=0, imu=None
    ):
        if wheel_diameter is not None and not isinstance(wheel_diameter, (int, float)):
            wheel_diameter, imu = None, wheel_diameter  # older EvoMotorPair(m1, m2, imu)
        self.left_motor = left_motor
        self.right_motor = right_motor
        self._imu = imu
        self._straight_power = 2000
        self._turn_power = 1500
        self._gyro = False
        self._distance = 0.0
        self._angle = 0.0
        self._wheel = None
        self._make()
        if wheel_diameter is not None:
            self.set_robot(wheel_diameter, axle_track, trim)

    def _lost(self, taken):
        """Another command took one of the motors: the other may not run on alone."""
        if self._pair.running():
            self._pair.cancel()
            for motor in (self.left_motor, self.right_motor):
                if motor.port not in taken:
                    motor._motor.coast()

    def _launch(self, start, args, wait):
        """Starts a move that is stepped in the background, not by this program."""
        claim = _async.Claim((self.left_motor.port, self.right_motor.port), self._lost)
        pair = self._pair
        getattr(pair, start)(*args)
        if self not in _pairs:
            _pairs.append(self)
        if not wait:
            return None

        def steps():
            while claim.current() and pair.running():
                yield
            pair.check()

        def cancel():
            if claim.current():
                pair.stop(Stop.COAST)

        return _async.Awaitable(steps(), cancel)

    def _move(self, blocking, start, args, wait=True):
        if wait and not _async.run_task():
            getattr(self._pair, blocking)(*args)
            return None
        return self._launch(start, args, wait)

    def moveDegrees(self, *args):
        self.left_motor._cancel()
        self.right_motor._cancel()
        return self._move("moveDegrees", "startDegrees", args)

    runDegrees = moveDegrees

    def moveTime(self, *args):
        self.left_motor._cancel()
        self.right_motor._cancel()
        return self._move("moveTime", "startTime", args)

    def _make(self):
        imu = getattr(self._imu, "device", self._imu)
        self._pair = _evo.EvoMotorPair(self.left_motor.native(), self.right_motor.native(), imu)

    def native(self):
        return self._pair

    def __getattr__(self, name):
        # Older functions: moveDegrees, moveTime, setIMUPID, ...
        return getattr(self._pair, name)

    def set_robot(self, wheel_diameter, axle_track, trim=0):
        if wheel_diameter <= 0 or not axle_track or axle_track <= 0:
            raise ValueError("wheel diameter and axle track must be positive")
        if trim:
            raise ValueError("trim is not supported on this board")
        self._wheel = float(wheel_diameter)
        self._track = float(axle_track)
        # distance() and angle() count from here.
        travel = self._travel()
        self._distance, self._angle = -travel[0], -travel[1]

    def _need_robot(self):
        if self._wheel is None:
            raise RuntimeError("set the wheel diameter and axle track first: set_robot()")

    def settings(self, straight_power=None, turn_power=None):
        """Motor power of straight() and turns, 1..4095. These boards have no speed profile."""
        if straight_power is None and turn_power is None:
            return self._straight_power, self._turn_power
        if straight_power is not None:
            self._straight_power = clamp(abs(int(straight_power)), 1, 4095)
        if turn_power is not None:
            self._turn_power = clamp(abs(int(turn_power)), 1, 4095)

    def _degrees(self, mm):
        """Encoder degrees of the motor for this wheel travel."""
        return mm / (math.pi * self._wheel) * 360 * self.left_motor._gear

    def _travel(self):
        k = math.pi * self._wheel / 360 / self.left_motor._gear
        left = self.left_motor._motor.getAngle() * k
        right = self.right_motor._motor.getAngle() * k
        return (left + right) / 2, math.degrees((left - right) / self._track)

    def _begin_move(self):
        self._need_robot()
        self.left_motor._cancel()
        self.right_motor._cancel()
        # The native moves restart the encoders: keep what was travelled so far.
        distance, angle = self._travel()
        self._distance += distance
        self._angle += angle
        self.left_motor.reset_angle(self.left_motor.angle())
        self.right_motor.reset_angle(self.right_motor.angle())

    def _wheels(self, left_mm, right_mm, power, then, wait):
        length = max(abs(left_mm), abs(right_mm))
        degrees = int(round(self._degrees(length)))
        if not degrees:
            return _async.done() if wait else None
        self._begin_move()
        args = (power * left_mm / length, power * right_mm / length, degrees, then)
        return self._move("moveDegrees", "startDegrees", args, wait)

    def straight(self, distance, then=Stop.HOLD, wait=True):
        self._need_robot()
        if not self._gyro:
            return self._wheels(distance, distance, self._straight_power, then, wait)
        degrees = int(round(self._degrees(abs(distance))))
        if not degrees:
            return _async.done() if wait else None
        self._begin_move()
        power = self._straight_power if distance > 0 else -self._straight_power
        return self._move("straight", "startStraight", (power, degrees, then), wait)

    def turn(self, angle, then=Stop.HOLD, wait=True, absolute=False):
        self._need_robot()
        if absolute:
            angle -= self.angle()
        if not self._gyro:
            arc = math.radians(angle) * self._track / 2
            return self._wheels(arc, -arc, self._turn_power, then, wait)
        if not angle:
            return _async.done() if wait else None
        self._begin_move()
        return self._move("turn", "startTurn", (self._turn_power, angle, then), wait)

    def arc(self, radius, angle=None, distance=None, then=Stop.HOLD, wait=True):
        self._need_robot()
        if not radius:
            raise ValueError("the radius cannot be zero: use turn()")
        if (angle is None) == (distance is None):
            raise ValueError("give either angle or distance")
        if angle is None:
            angle = math.degrees(distance / abs(radius))
        centre = math.radians(abs(radius) * angle)
        side = math.radians(-angle if radius < 0 else angle) * self._track / 2
        return self._wheels(centre + side, centre - side, self._straight_power, then, wait)

    def arc_distance(self, radius, distance, then=Stop.HOLD, wait=True):
        return self.arc(radius, distance=distance, then=then, wait=wait)

    def drive(self, speed, turn_rate):
        """Keeps driving until the next command. mm/s and deg/s."""
        self._need_robot()
        side = math.radians(turn_rate) * self._track / 2
        k = 360 / (math.pi * self._wheel)
        self.left_motor.run_speed((speed + side) * k)
        self.right_motor.run_speed((speed - side) * k)

    def moveSpeed(self, left_speed, right_speed):
        self.left_motor._cancel()
        self.right_motor._cancel()
        self._pair.moveSpeed(left_speed, right_speed)

    move = moveSpeed

    def movePower(self, left_power, right_power):
        self.left_motor._cancel()
        self.right_motor._cancel()
        self._pair.movePower(left_power, right_power)

    def stop(self, then=Stop.COAST):
        self.left_motor._cancel()
        self.right_motor._cancel()
        self._pair.stop(then)

    def coast(self):
        self.stop(Stop.COAST)

    def brake(self):
        self.stop(Stop.BRAKE)

    def hold(self):
        self.stop(Stop.HOLD)

    def done(self):
        return self.left_motor.done() and self.right_motor.done() and not self._pair.running()

    def stalled(self):
        return self._pair.getStalled()

    def state(self):
        """(distance, speed, angle, turn_rate)."""
        self._need_robot()
        first = self._travel()
        time.sleep_ms(50)
        distance, angle = self._travel()
        return (
            self._distance + distance,
            (distance - first[0]) * 20,
            self._angle + angle,
            (angle - first[1]) * 20,
        )

    def distance(self):
        self._need_robot()
        return self._distance + self._travel()[0]

    def angle(self):
        self._need_robot()
        return self._angle + self._travel()[1]

    def reset(self, distance=0, angle=0):
        self._need_robot()
        self.stop()
        travel = self._travel()
        self._distance = distance - travel[0]
        self._angle = angle - travel[1]

    def use_gyro(self, gyro):
        """use_gyro(imu) sets the gyro and turns it on; use_gyro(False) and (True) switch it."""
        if gyro is not True and gyro is not False:
            self.stop()  # before the native pair is replaced
            self._imu = gyro
            self._make()
            gyro = True
        if gyro and self._imu is None:
            raise RuntimeError("set the gyro first: use_gyro(imu)")
        self._gyro = gyro
        self._pair.useIMU(gyro)
