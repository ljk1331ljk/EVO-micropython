"""EvoMotor and EvoMotorPair for the EvoX1EV2.

The motion controller is native and runs at 100 Hz in its own task, so it
keeps running while the program does other things. Needs RP2354B firmware 1.3.
"""

import math
import time

import _evo
import _evo_v4

from . import _async
from ._common import COUNTS, acceleration as _both, clamp, motor_args
from .parameters import Stop
from .tools import wait as _wait

# A single motor is controlled as if it drove a 64 mm wheel, which is what the gains were tuned on.
_WHEEL = 64

# EvoMotorPair's PID that keeps the wheels in step (kp, ki, kd).
_SYNC_PID = (28.0, 200.0, 2.24)


def _finish(group, claim, wait, result=None):
    """Waits for a move, or returns it to be awaited. Ctrl-C stops the motors."""
    if not wait:
        return None
    if not _async.run_task():
        try:
            while not group.done():
                _wait(5)
        except BaseException:
            group.halt(Stop.COAST)
            raise
        group.check()
        return result() if result else None

    def steps():
        # A later command for these motors ends this move without an error.
        while claim.current():
            if group.done():
                group.check()
                break
            yield
        return result() if result else None

    def cancel():
        if claim.current():
            group.halt(Stop.COAST)

    return _async.Awaitable(steps(), cancel)


class EvoMotor:
    """A motor on M1 to M6. Angles in degrees, speeds in deg/s."""

    def __init__(
        self, port, positive_direction=None, gears=None, type=None, flip=False, profile=None
    ):
        self._gear, self._type, flip = motor_args(
            positive_direction, gears, type, flip, _evo.EVOMotor300
        )
        if not 1 <= port <= 6:
            raise ValueError("motor port must be M1 to M6")
        # The motor controller's idea of forward. EVOMotor200 is wired the other way round,
        # as are the EV3 medium motor and the GeekServo motor.
        if self._type not in (_evo.EVOMotor200, _evo.EV3MediumMotor, _evo.GeekServoDCMotor):
            flip = not flip
        self.port = port
        counts = COUNTS.get(self._type, 360)
        self._encoder = counts > 0
        self._config = (port, self._type, flip, counts or 360)
        self._group = _evo_v4.Group((self._config,))
        self._mm_per_deg = math.pi * _WHEEL / 360 * self._gear
        self._profile = profile
        if profile is not None:
            self._group.set_profile(*profile)
        self._group.set_robot(_WHEEL, _WHEEL, 0)
        self._group.begin()
        self._offset = 0.0
        self._max_speed = 5000.0
        self._accel = (2000.0, 2000.0)
        self._then = Stop.COAST  # what run(0) does

    def _claim(self):
        """A command for this motor: whatever had it before is over."""
        return _async.Claim((self.port,))

    def close(self):
        self._claim()
        self._group.halt(Stop.COAST)
        self._group.close()

    def deinit(self):
        self.close()

    def set_profile(self, offset, per_rpm, per_accel):
        """power = offset + per_rpm * rpm + per_accel * rpm/s, for unprofiled motor types."""
        angle = self.angle()
        self._claim()
        self._profile = (offset, per_rpm, per_accel)
        self._group.halt(Stop.COAST)
        self._group.close()
        self._group = _evo_v4.Group((self._config,))
        self._group.set_profile(offset, per_rpm, per_accel)
        self._group.set_robot(_WHEEL, _WHEEL, 0)
        self._group.begin()
        self._offset = 0.0
        self.reset_angle(angle)

    def limits(self, speed=None, acceleration=None):
        """Top speed in deg/s, and acceleration in deg/s^2 or (acceleration, deceleration)."""
        if speed is None and acceleration is None:
            return self._max_speed, self._accel
        if speed is not None:
            self._max_speed = abs(float(speed))
        if acceleration is not None:
            self._accel = _both(acceleration)

    def _limits(self, speed):
        k = self._mm_per_deg
        return min(abs(speed), self._max_speed) * k, self._accel[0] * k, self._accel[1] * k

    # ---- measuring

    def angle(self):
        if not self._encoder:
            return 0
        return int(round(self._group.position()[0] / self._mm_per_deg + self._offset))

    def reset_angle(self, angle=0):
        self._offset += angle - (self._group.position()[0] / self._mm_per_deg + self._offset)

    def speed(self, window=50):
        """deg/s. While no command runs it is measured over ``window`` ms."""
        if not self._encoder:
            return 0
        if self._group.active():
            speed = self._group.velocity()[0]
        else:
            start = self._group.position()[0]
            time.sleep_ms(int(window))
            speed = (self._group.position()[0] - start) * 1000 / window
        return speed / self._mm_per_deg

    def stalled(self):
        return self._group.stalled()

    def done(self):
        return self._group.done()

    # ---- moving

    def _halt(self, then):
        self._claim()
        self._group.halt(then)

    def stop(self):
        self._halt(Stop.COAST)

    def coast(self):
        self.stop()

    def brake(self):
        self._halt(Stop.BRAKE)

    def hold(self):
        self._halt(Stop.HOLD)

    def run(self, power):
        """Power mode, -4095..4095, without speed control."""
        power = clamp(int(power), -4095, 4095)
        if power == 0:
            self._halt(self._then)
        else:
            self._claim()
            self._group.power(power)

    def dc(self, duty):
        """Power mode in percent, -100..100."""
        self.run(clamp(duty, -100, 100) * 40.95)

    def run_speed(self, speed):
        """Keeps turning at this speed until the next command (Pybricks run())."""
        limits = self._limits(speed)
        most = clamp(speed, -self._max_speed, self._max_speed) * self._mm_per_deg
        self._claim()
        self._group.drive(
            most, 0, limits[0], limits[1], limits[2], limits[0], limits[1], limits[2]
        )

    def run_time(self, speed, time, then=Stop.HOLD, wait=True):
        """Runs for ``time`` ms. Keeps pushing if the motor is blocked."""
        s, a, d = self._limits(speed)
        claim = self._claim()
        self._group.move_for(time / 1000, speed, s, a, d, then)
        return _finish(self._group, claim, wait)

    def run_angle(self, speed, rotation_angle, then=Stop.HOLD, wait=True):
        if speed < 0:
            rotation_angle = -rotation_angle
        s, a, d = self._limits(speed)
        claim = self._claim()
        self._group.move(rotation_angle * self._mm_per_deg, 0, s, a, d, then)
        return _finish(self._group, claim, wait)

    def run_target(self, speed, target_angle, then=Stop.HOLD, wait=True):
        s, a, d = self._limits(speed)
        claim = self._claim()
        self._group.move_to((target_angle - self._offset) * self._mm_per_deg, s, a, d, then)
        return _finish(self._group, claim, wait)

    def run_until_stalled(self, speed, then=Stop.COAST, duty_limit=100):
        """Runs until blocked and returns the angle there."""
        limits = self._limits(speed)
        most = clamp(speed, -self._max_speed, self._max_speed) * self._mm_per_deg
        claim = self._claim()
        self._group.drive_until_stalled(
            most, limits[0], limits[1], limits[2], then, int(clamp(duty_limit, 0, 100) * 40)
        )
        return _finish(self._group, claim, True, self.angle)

    def track_target(self, target_angle):
        """Follows an angle that you keep changing, without smooth acceleration."""
        self._claim()
        self._group.track(
            (target_angle - self._offset) * self._mm_per_deg, self._max_speed * self._mm_per_deg
        )

    # ---- names of the older EvoMotor

    def runPower(self, power):
        self.run(power)

    def runSpeed(self, speed):
        if speed == 0:
            self._halt(self._then)
        else:
            self.run_speed(speed)

    def runTime(self, speed, seconds):
        if speed and seconds > 0:
            return self.run_time(speed, int(seconds * 1000), self._then)
        return _async.done()

    def runAngle(self, speed, angle):
        if speed and angle:
            return self.run_angle(abs(speed), angle, self._then)
        return _async.done()

    def setStopBehaviour(self, behaviour):
        if behaviour not in (Stop.COAST, Stop.BRAKE, Stop.HOLD):
            raise ValueError("invalid stop behaviour")
        self._then = behaviour

    setStopBehavior = setStopBehaviour

    def getAngle(self):
        return self.angle()

    def resetAngle(self):
        self.reset_angle(0)

    def getPosition(self):
        return int(round(self.angle() * self._config[3] / 360))

    def resetPosition(self):
        self.reset_angle(0)

    def getSpeed(self):
        return self.speed()

    getSpeedDPS = getSpeed

    def getStalled(self):
        return self.stalled()


class EvoMotorPair:
    """Two motors that drive a robot. mm, mm/s and degrees; forward and clockwise are positive."""

    def __init__(
        self, left_motor, right_motor, wheel_diameter=None, axle_track=None, trim=0, imu=None
    ):
        if wheel_diameter is not None and not isinstance(wheel_diameter, (int, float)):
            wheel_diameter, imu = None, wheel_diameter  # older EvoMotorPair(m1, m2, imu)
        if left_motor.port == right_motor.port:
            raise ValueError("the motors need different ports")
        if left_motor._type != right_motor._type or left_motor._gear != right_motor._gear:
            raise ValueError("both motors need the same type and gears")
        self.left_motor = left_motor
        self.right_motor = right_motor
        self._imu = imu
        self._gyro_timer = None
        self._group = None
        self._plain = None  # used by moveDegrees() and moveTime() without set_robot()
        self._wheel = _WHEEL
        self._pid = _SYNC_PID
        self._distance = 0.0
        self._angle = 0.0
        self._then = Stop.BRAKE  # what moveDegrees() and moveTime() do at the end
        self._speed = 330.0
        self._accel = (400.0, 300.0)
        self._turn_speed = None
        self._turn_accel = None
        if wheel_diameter is not None:
            self.set_robot(wheel_diameter, axle_track, trim)

    def set_robot(self, wheel_diameter, axle_track, trim=0):
        """Wheel diameter and distance between the wheels in mm. Raise trim if the robot
        drifts right going forward."""
        if not (
            10 <= wheel_diameter <= 500
            and axle_track is not None
            and 20 <= axle_track <= 2000
            and -0.2 <= trim <= 0.2
        ):
            raise ValueError("wheel diameter, axle track or trim out of range")
        for group in (self._group, self._plain):
            if group is not None:
                group.close()
        self._plain = None
        left, right = self.left_motor, self.right_motor
        self._group = _evo_v4.Group((left._config, right._config))
        if left._profile is not None:
            self._group.set_profile(*left._profile)
        self._group.set_robot(wheel_diameter / left._gear, axle_track, trim)
        self._group.set_pid(*self._pid)
        self._group.begin()
        self._wheel = wheel_diameter / left._gear
        self._track = float(axle_track)
        self._mm_per_deg = math.radians(axle_track / 2)
        if self._turn_speed is None:
            self.settings(self._speed, self._accel)

    def setSyncPID(self, kp, ki, kd):
        """Overwrites the PID gains that keep the wheels in step, also during a move."""
        pid = (float(kp), float(ki), float(kd))
        if not all(0 <= gain <= 10000 for gain in pid):
            raise ValueError("PID gains must be 0 to 10000")
        self._pid = pid
        for group in (self._group, self._plain):
            if group is not None:
                group.set_pid(*pid)

    def getSyncPID(self):
        """(kp, ki, kd)."""
        return self._pid

    def _claim(self):
        return _async.Claim((self.left_motor.port, self.right_motor.port))

    def _ready(self):
        if self._group is None:
            raise RuntimeError("set the wheel diameter and axle track first: set_robot()")
        return self._group

    def settings(
        self,
        straight_speed=None,
        straight_acceleration=None,
        turn_rate=None,
        turn_acceleration=None,
    ):
        """Speeds in mm/s and deg/s. With no turn values, turns follow at 60 % of the wheel speed."""
        if (
            straight_speed is None
            and straight_acceleration is None
            and turn_rate is None
            and turn_acceleration is None
        ):
            return self._speed, self._accel, self._turn_speed, self._turn_accel
        self._ready()
        share = 0.6 / self._mm_per_deg
        if straight_speed is not None:
            self._speed = abs(float(straight_speed))
            if turn_rate is None:
                self._turn_speed = self._speed * share
        if straight_acceleration is not None:
            self._accel = _both(straight_acceleration)
            if turn_acceleration is None:
                self._turn_accel = (self._accel[0] * share, self._accel[1] * share)
        if turn_rate is not None:
            self._turn_speed = abs(float(turn_rate))
        if turn_acceleration is not None:
            self._turn_accel = _both(turn_acceleration)

    def _straight_limits(self):
        return self._speed, self._accel[0], self._accel[1]

    def _turn_limits(self):
        k = self._mm_per_deg
        return self._turn_speed * k, self._turn_accel[0] * k, self._turn_accel[1] * k

    def _path(self, c, h, then, wait):
        """c: travel of the centre, h: travel of the left wheel around the centre, in mm."""
        group = self._ready()
        # The longer of the two sets the pace. Neither may exceed its own limits.
        length = max(abs(c), abs(h))
        straight, turn = self._straight_limits(), self._turn_limits()
        limits = straight
        if length > 0:
            limits = [
                min(
                    straight[i] * length / abs(c) if c else 1e30,
                    turn[i] * length / abs(h) if h else 1e30,
                )
                for i in range(3)
            ]
        claim = self._claim()
        group.move(c, h, limits[0], limits[1], limits[2], then)
        return _finish(group, claim, wait)

    def _reset_gyro(self):
        """The heading measured now becomes 0, for angle() and the moves. Gyro only."""
        if self._gyro_timer is not None:
            group = self._ready()
            self._angle = -group.position()[1] / self._mm_per_deg
            group.forget_heading()

    def straight(self, distance, then=Stop.HOLD, wait=True, reset_gyro=False):
        if reset_gyro:
            self._reset_gyro()
        return self._path(distance, 0, then, wait)

    def turn(self, angle, then=Stop.HOLD, wait=True, absolute=False, reset_gyro=False):
        """Turns in place by an angle, or to a heading if ``absolute``."""
        if reset_gyro:
            self._reset_gyro()
        if not absolute:
            return self._path(0, math.radians(angle) * self._track / 2, then, wait)
        group = self._ready()
        s, a, d = self._turn_limits()
        claim = self._claim()
        group.turn_to((angle - self._angle) * self._mm_per_deg, s, a, d, then)
        return _finish(group, claim, wait)

    def arc(self, radius, angle=None, distance=None, then=Stop.HOLD, wait=True, reset_gyro=False):
        """Drives along a circle, to the right for a positive radius."""
        if not radius:
            raise ValueError("the radius cannot be zero: use turn()")
        if (angle is None) == (distance is None):
            raise ValueError("give either angle or distance")
        if angle is None:
            angle = math.degrees(distance / abs(radius))
        side = -angle if radius < 0 else angle
        if reset_gyro:
            self._reset_gyro()
        return self._path(
            math.radians(abs(radius) * angle), math.radians(side) * self._track / 2, then, wait
        )

    def arc_distance(self, radius, distance, then=Stop.HOLD, wait=True, reset_gyro=False):
        return self.arc(radius, distance=distance, then=then, wait=wait, reset_gyro=reset_gyro)

    def drive(self, speed, turn_rate, reset_gyro=False):
        """Keeps driving until the next command. mm/s and deg/s."""
        group = self._ready()
        s, t = self._straight_limits(), self._turn_limits()
        self._claim()
        if reset_gyro:
            self._reset_gyro()
        group.drive(speed, turn_rate * self._mm_per_deg, s[0], s[1], s[2], t[0], t[1], t[2])

    def stop(self, then=Stop.COAST):
        """These also work without set_robot()."""
        self._claim()
        if self._group is None:
            self.left_motor._group.halt(then)
            self.right_motor._group.halt(then)
        else:
            self._group.halt(then)

    def coast(self):
        self.stop()

    def brake(self):
        self.stop(Stop.BRAKE)

    def hold(self):
        self.stop(Stop.HOLD)

    def done(self):
        if self._group is None:
            return self.left_motor.done() and self.right_motor.done()
        return self._group.done()

    def stalled(self):
        if self._group is None:
            return self.left_motor.stalled() or self.right_motor.stalled()
        return self._group.stalled()

    def resetAngle(self):
        """Sets both motor angles to 0, as on the older EvoMotorPair."""
        self.left_motor.reset_angle(0)
        self.right_motor.reset_angle(0)

    def state(self):
        """(distance, speed, angle, turn_rate)."""
        group = self._ready()
        c, h = group.position()
        speed, turn = group.velocity()
        return (
            c + self._distance,
            speed,
            h / self._mm_per_deg + self._angle,
            turn / self._mm_per_deg,
        )

    def distance(self):
        return self.state()[0]

    def angle(self):
        return self.state()[2]

    def reset(self, distance=0, angle=0):
        self.stop()
        c, h = self._ready().position()
        self._distance = distance - c
        self._angle = angle - h / self._mm_per_deg
        self._group.forget_heading()

    def use_gyro(self, gyro):
        """use_gyro(imu) sets the gyro and turns it on; use_gyro(False) and (True) switch it.
        Stops the robot. Keep it still, with the gyro flat and its top up."""
        group = self._ready()
        self._claim()
        if gyro is False:
            group.use_gyro(False)
            self._stop_gyro_timer()
            return
        if gyro is not True and gyro is not self._imu:
            self._imu = gyro
            group.forget_heading()
        if self._imu is None:
            raise RuntimeError("set the gyro first: use_gyro(imu)")
        from machine import Timer

        self._stop_gyro_timer()
        imu = self._imu

        def feed(_=None):
            if not imu.busy():
                try:
                    # Without the offset: reset_heading() is for the IMU's own reading.
                    _evo_v4.feed_heading(imu.heading() - getattr(imu, "_offset", 0))
                except OSError:
                    pass  # the controller stops the move if this goes on

        feed()
        self._gyro_timer = Timer(2)
        self._gyro_timer.init(period=10, mode=Timer.PERIODIC, callback=feed)
        group.use_gyro(True)

    def _stop_gyro_timer(self):
        if self._gyro_timer is not None:
            self._gyro_timer.deinit()
            self._gyro_timer = None

    # ---- as on the older EvoMotorPair: move() takes speeds in deg/s

    def moveSpeed(self, left_speed, right_speed):
        self.left_motor.runSpeed(left_speed)
        self.right_motor.runSpeed(right_speed)

    move = moveSpeed

    def movePower(self, left_power, right_power):
        self.left_motor.run(left_power)
        self.right_motor.run(right_power)

    def _pace(self, left_speed, right_speed):
        """For moveDegrees() and moveTime(), which do not need the robot's size.
        Returns the group, mm per motor degree and the two motor speeds, limited."""
        left, right = self.left_motor, self.right_motor
        group = self._group
        if group is None:
            if self._plain is None:
                plain = _evo_v4.Group((left._config, right._config))
                if left._profile is not None:
                    plain.set_profile(*left._profile)
                plain.set_robot(_WHEEL, _WHEEL, 0)
                plain.set_pid(*self._pid)
                plain.begin()
                self._plain = plain
            group = self._plain
        speeds = []
        for motor, speed in ((left, left_speed), (right, right_speed)):
            most = motor._max_speed * motor._gear
            speeds.append(clamp(speed, -most, most))
        return group, math.pi * self._wheel / 360, speeds[0], speeds[1]

    def setStopBehaviour(self, behaviour):
        """What moveDegrees() and moveTime() do at the end, when not said."""
        if behaviour not in (Stop.COAST, Stop.BRAKE, Stop.HOLD):
            raise ValueError("invalid stop behaviour")
        self._then = behaviour

    setStopBehavior = setStopBehaviour

    def moveDegrees(self, left_speed, right_speed, degrees, stopBehavior=None):
        """Turns the motors by ``degrees``, the average of the two, at speeds in deg/s.
        The signs of the speeds give the directions."""
        if stopBehavior is None:
            stopBehavior = self._then
        group, k, left, right = self._pace(left_speed, right_speed)
        moving = (left != 0) + (right != 0)
        claim = self._claim()
        if not moving or not degrees:
            group.halt(stopBehavior)
            return _async.done()
        scale = abs(degrees) * moving / (abs(left) + abs(right)) * k
        c, h = (left + right) / 2 * scale, (left - right) / 2 * scale
        # The group paces the longer of c and h. The faster wheel runs at its own speed.
        longest, fastest = max(abs(c), abs(h)), max(abs(left), abs(right))
        rate = longest / (fastest * scale) * k
        accel = self.left_motor._accel
        gear = self.left_motor._gear
        group.move(
            c,
            h,
            fastest * rate,
            accel[0] * gear * rate,
            accel[1] * gear * rate,
            stopBehavior,
        )
        return _finish(group, claim, True)

    runDegrees = moveDegrees

    def moveTime(self, left_speed, right_speed, time_ms, slowdown_ms=200, stopBehavior=None):
        """Runs the motors at speeds in deg/s for ``time_ms``, slowing down at the end."""
        if time_ms < 0:
            raise ValueError("time must be >= 0")
        if stopBehavior is None:
            stopBehavior = self._then
        group, k, left, right = self._pace(left_speed, right_speed)
        c, h = (left + right) / 2 * k, (left - right) / 2 * k
        slowdown_ms = clamp(slowdown_ms, 0, time_ms)
        accel = self.left_motor._accel[0] * self.left_motor._gear * k

        def drive(c, h, accel_c, accel_h):
            group.drive(c, h, abs(c), accel, accel_c, abs(h), accel, accel_h)

        def slow_down():
            if slowdown_ms and (c or h):
                seconds = slowdown_ms / 1000
                group.drive(
                    0,
                    0,
                    abs(c),
                    accel,
                    abs(c) / seconds or accel,
                    abs(h),
                    accel,
                    abs(h) / seconds or accel,
                )

        claim = self._claim()
        if not _async.run_task():
            try:
                if c or h:
                    drive(c, h, accel, accel)
                _wait(time_ms - slowdown_ms)
                slow_down()
                _wait(slowdown_ms)
            except BaseException:
                group.halt(Stop.COAST)
                raise
            group.halt(stopBehavior)
            return None

        if c or h:
            drive(c, h, accel, accel)
        over = []

        def slow():
            if claim.current():
                slow_down()

        def end():
            if claim.current():
                group.halt(stopBehavior)
            over.append(True)

        # On timers, so that it ends even if nothing awaits it.
        _async.later(time_ms - slowdown_ms, slow)
        _async.later(time_ms, end)

        def steps():
            while claim.current() and not over:
                yield

        def cancel():
            if claim.current():
                group.halt(Stop.COAST)

        return _async.Awaitable(steps(), cancel)
