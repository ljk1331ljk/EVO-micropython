"""Live sensor readings for a computer, and servo control from it, while the
program menu is idle.

The menu calls tick() from its idle loop, so while a program runs nothing here
runs: no I2C, no messages, no time taken from the program. What a command asks
for is only noted down, and tick() does all the work on the hardware.

See boards/EVOX1EV2/board.md for the messages.
"""

import ujson
import utime
from machine import PWM, Pin

import EvoButtons
import EvoPrograms
import pins

I2C_PORTS = ("I2C1", "I2C2", "I2C3", "I2C4", "I2C5", "I2C6", "I2C7")  # I2C8 is the screen
PIN_PORTS = ("GPIO1", "GPIO2", "GPIO3", "GPIO4")
I2C_TYPES = ("distance", "color", "gyro", "line", "huskylens")
PIN_TYPES = ("tributton", "touch")

MIN_INTERVAL_MS = 100
EXPIRY_MS = 5000  # without another WATCH the computer is taken to be gone
SCAN_MS = 300  # between looks at one port for a sensor that was plugged in
BATTERY_MS = 1000
# type -> lowest and highest position, and their pulses in us, as EvoServo has them
SERVO_TYPES = {
    "standard": (0, 180, 500, 2500),
    "360": (0, 360, 500, 2516),  # GeekServo Grey, measured
    "360orange": (0, 360, 500, 2700),
    "continuous": (-100, 100, 500, 2500),
}

_manager = None  # whoever sends the messages, while a computer watches
_link = None
_interval = MIN_INTERVAL_MS
_deadline = 0
_paused = False
_send_next = 0
_scan_next = 0
_scan_index = 0
_scan_wanted = False
_chosen = {}  # port -> type picked by the user, or "off"
_dirty = []  # ports whose choice changed
_sensors = {}  # port -> _Sensor
_servo_wanted = {}  # port -> pulse in us, or None to let go
_servos = {}  # port -> PWM
_battery = None
_battery_mv = None
_battery_next = 0


def watch(manager, interval_ms=MIN_INTERVAL_MS):
    """Starts, or keeps up, the readings on the link of the last command."""
    global _manager, _link, _interval, _deadline, _scan_wanted, _paused
    if EvoPrograms.running():
        _paused = True
    if _manager is None or _link != manager._link:
        _scan_wanted = True
    _manager, _link = manager, manager._link
    _interval = max(MIN_INTERVAL_MS, int(interval_ms))
    _deadline = utime.ticks_add(utime.ticks_ms(), EXPIRY_MS)
    return _interval


def stop():
    global _manager
    _manager = None


def scan():
    global _scan_wanted
    _scan_wanted = True


def set_port(port, kind):
    """``kind`` is a sensor type, "off", or "auto" to detect it again."""
    types = I2C_TYPES if port in I2C_PORTS else PIN_TYPES if port in PIN_PORTS else None
    if types is None or kind not in types + ("auto", "off"):
        raise ValueError("cannot set {} to {}".format(port, kind))
    if kind == "auto":
        _chosen.pop(port, None)
    else:
        _chosen[port] = kind
    _dirty.append(port)


def servo(port, angle, kind="standard"):
    """Moves a servo to ``angle``, or stops driving it if ``angle`` is None.
    Only while a computer watches, so that a lost connection lets go of it.
    Returns the position, limited to the range of the servo."""
    if port not in _servo_gpios() or kind not in SERVO_TYPES:
        raise ValueError("no such servo")
    if _manager is None:
        raise OSError("send WATCH first")
    if EvoPrograms.running():
        raise OSError("a program is running")
    if angle is None:
        _servo_wanted[port] = None
        return None
    low, high, shortest, longest = SERVO_TYPES[kind]
    angle = max(low, min(high, int(angle)))
    _servo_wanted[port] = shortest + (angle - low) * (longest - shortest) // (high - low)
    return angle


def pause():
    """Called before a program starts: hands sensors and servos over to it."""
    global _paused
    if _paused:
        return
    _paused = True
    _release()
    if _manager is not None:
        _manager._notify_json({"op": "LIVE_PAUSED"})


def tick():
    """One turn of the menu's idle loop."""
    global _paused, _deadline, _send_next, _scan_next, _scan_wanted
    if _manager is None:
        _release()
        _paused = False
        return
    now = utime.ticks_ms()
    if _paused:
        # The program has ended. The computer was quiet for it, so wait again.
        _paused = False
        _deadline = utime.ticks_add(now, EXPIRY_MS)
        _scan_wanted = True
        _manager._notify_json({"op": "LIVE_RESUMED"})
    if utime.ticks_diff(now, _deadline) > 0:
        stop()
        return
    if _manager._link != _link or (_link == "ble" and _manager._conn_handle is None):
        stop()
        return
    if _manager._put_active:
        return  # a download gets the whole link

    for port in list(_servo_wanted):
        try:
            _drive(port, _servo_wanted.pop(port))
        except Exception as e:  # must not end the readings
            _manager._notify_json({"op": "ERROR", "code": "SERVO_FAIL", "msg": str(e)})

    while _dirty:
        _drop(_dirty.pop())
        _scan_wanted = True

    if _scan_wanted:
        _scan_wanted = False
        _forget_mux()
        for port in I2C_PORTS + PIN_PORTS:
            _look(port)
        _manager._notify_json(
            {"op": "SCAN_RESULT", "ports": {p: s.kind for p, s in _sensors.items()}}
        )
    elif utime.ticks_diff(now, _scan_next) >= 0:
        _scan_next = utime.ticks_add(now, SCAN_MS)
        _look_at_next_port()

    if utime.ticks_diff(now, _send_next) >= 0:
        _send_next = utime.ticks_add(now, _interval)
        _send()


# ----------------------------------------------------------------------------
# Finding sensors
# ----------------------------------------------------------------------------


def _bus():
    from I2CDevice import I2CA

    return I2CA


def _forget_mux():
    # A program may have switched the multiplexer itself.
    _bus().current_channel = None


def _registers(channel, address, register, count):
    try:
        return bytes(_bus().readfrom_mem(channel, address, register, count))
    except OSError:
        return b""


def identify(channel):
    """The type of the sensor on an I2C port, or None. Three kinds of sensor
    answer at the same address, so their ID registers have to match exactly."""
    bus = _bus()
    bus.switch_channel(channel)
    found = bus.i2c.scan()
    for address in (0x29, 0x28):
        if address not in found:
            continue
        if _registers(channel, address, 0x00, 2) == b"\xa0\xfb":
            return "gyro"
        if address == 0x29:
            if _registers(channel, address, 0xC0, 2) == b"\xee\xaa":
                return "distance"
            if _registers(channel, address, 0x92, 1) in (b"\x44", b"\x4d"):
                return "color"
    if 0x10 in found:
        return "line"
    if 0x32 in found:
        return "huskylens"
    return None


def _look_at_next_port():
    global _scan_index
    ports = [p for p in I2C_PORTS if p not in _sensors and p not in _chosen]
    if ports:
        _scan_index = (_scan_index + 1) % len(ports)
        _look(ports[_scan_index])


def _look(port):
    """Opens the sensor on ``port``, if there is one and it is not open yet."""
    if port in _sensors:
        return
    kind = _chosen.get(port)
    if kind == "off":
        return
    try:
        if kind is None:
            if port in PIN_PORTS:
                return  # these cannot be detected
            kind = identify(I2C_PORTS.index(port))
            if kind is None:
                return
        _sensors[port] = _Sensor(port, kind)
    except Exception:
        pass  # unplugged, or not what was chosen: tried again later


def _drop(port):
    sensor = _sensors.pop(port, None)
    if sensor is not None:
        sensor.close()


def _release():
    for port in list(_sensors):
        _drop(port)
    _servo_wanted.clear()
    for port in list(_servos):
        _drive(port, None)


# ----------------------------------------------------------------------------
# Servos
# ----------------------------------------------------------------------------


def _servo_gpios():
    numbers = getattr(pins, "SERVO_GPIOS", {})
    return {"SERVO{}".format(n - 100): gpio for n, gpio in numbers.items()}


def _drive(port, pulse_us):
    pwm = _servos.get(port)
    if pulse_us is None:
        if pwm is not None:
            del _servos[port]
            pwm.deinit()
            Pin(_servo_gpios()[port], Pin.OUT, value=0)  # no pulses: the servo goes limp
        return
    duty = pulse_us * 65535 // 20000  # of the 20 ms at 50 Hz
    if pwm is not None:
        pwm.duty_u16(duty)
    else:
        Pin(pins.SERVO_ENABLE_PIN, Pin.OUT, value=1)
        # With the pulse from the start, or the servo would twitch.
        # Not duty_ns: the ESP32 port cannot take it here ("PWM is inactive").
        _servos[port] = PWM(Pin(_servo_gpios()[port]), freq=50, duty_u16=duty)


class _Sensor:
    def __init__(self, port, kind):
        self.kind = kind
        self.value = {}
        self.device = None
        if port in PIN_PORTS:
            number = getattr(pins, port)
            if kind == "tributton":
                from EvoTriButton import EvoTriButton

                self.device = EvoTriButton(number)
            else:
                self.device = Pin(number, Pin.IN, Pin.PULL_DOWN)
            return
        self.channel = I2C_PORTS.index(port)
        if kind == "distance":
            from EvoTOF import EvoTOF

            self.device = EvoTOF(self.channel)
            if not self.device.isInitialized():
                raise OSError("no distance sensor")
            # Measures on its own, so reading it never waits.
            self.device.stopContinuous()
            self.device.startContinuous()
        elif kind == "color":
            from EvoColorSensor import EvoColorSensor

            self.device = EvoColorSensor(self.channel)
        elif kind == "gyro":
            self._start_gyro()
        elif kind == "line":
            from EvoLineLeader import EvoLineLeader

            self.device = EvoLineLeader(self.channel)
            self.device.readPosition(0)
        elif kind == "huskylens":
            from EvoHuskyLens import EvoHuskyLens

            self.device = EvoHuskyLens(self.channel, auto_reconnect=False, keep_last_on_fail=False)
            if not self.device.knock():
                raise OSError("no HuskyLens")

    def _start_gyro(self):
        # Not through EvoIMU, which resets the sensor and takes seconds.
        bus = _bus()
        self.address = 0x28
        if _registers(self.channel, 0x28, 0x00, 1) != b"\xa0":
            self.address = 0x29
        if _registers(self.channel, self.address, 0x3D, 1) != b"\x08":
            bus.writeto_mem(self.channel, self.address, 0x3D, b"\x00")
            utime.sleep_ms(20)
            bus.writeto_mem(self.channel, self.address, 0x3D, b"\x08")  # as evo.IMU uses
            utime.sleep_ms(20)

    def read(self):
        """The latest reading. Raises OSError once the sensor stops answering."""
        kind = self.kind
        if kind == "distance":
            device = self.device
            if device._read8(0x13) & 0x07:  # a new measurement is ready
                mm = device._read16(0x1E)
                device._write8(0x0B, 0x01)
                self.value = {"mm": mm if 0 < mm < 8190 else None}
        elif kind == "color":
            r, g, b = self.device.getRGB()
            # rgb is relative to the brightness; raw is the counts, clear last.
            self.value = {"rgb": [r, g, b], "raw": list(self.device._raw)}
        elif kind == "gyro":
            heading, roll, pitch = (v / 16 for v in self._vector(0x1A))
            self.value = {
                "heading": heading,
                "pitch": pitch,
                "roll": roll,
                "rate": [round(v / 16, 1) for v in self._vector(0x14)],  # deg/s
                "accel": [v * 10 for v in self._vector(0x08)],  # mm/s^2, with gravity
            }
        elif kind == "line":
            self.value = {"values": list(self.device.readAll())}
        elif kind == "huskylens":
            if not self.device.request():
                raise OSError("HuskyLens does not answer")
            self.value = {
                "results": [
                    [
                        r["ID"],
                        r.get("xCenter", r.get("xTarget")),
                        r.get("yCenter", r.get("yTarget")),
                    ]
                    for r in self.device.results()[:4]
                ]
            }
        elif kind == "tributton":
            self.value = {"button": max(0, self.device.getButtonPressed())}
        elif kind == "touch":
            self.value = {"pressed": bool(self.device.value())}
        return self.value

    def _vector(self, register):
        data = _bus().readfrom_mem(self.channel, self.address, register, 6)
        return [_signed(data, i) for i in (0, 2, 4)]

    def close(self):
        if self.kind == "distance" and self.device is not None:
            try:
                self.device.stopContinuous()
            except OSError:
                pass


def _signed(data, i):
    value = data[i] | (data[i + 1] << 8)
    return value - 65536 if value & 0x8000 else value


# ----------------------------------------------------------------------------
# The board itself, and sending
# ----------------------------------------------------------------------------


def _hub():
    global _battery, _battery_mv, _battery_next
    hub = {}
    try:
        import _evo_v4

        counts = _evo_v4.counts()
        if counts is not None:
            hub["counts"] = list(counts)
    except (ImportError, AttributeError, OSError):
        pass
    buttons = []
    for name, button in (
        ("BUTTON_L_PIN", "LEFT"),
        ("BUTTON_C_PIN", "CENTER"),
        ("BUTTON_R_PIN", "RIGHT"),
    ):
        if not EvoButtons.button(getattr(pins, name)).value():
            buttons.append(button)
    hub["buttons"] = buttons
    now = utime.ticks_ms()
    if _battery is None or utime.ticks_diff(now, _battery_next) >= 0:
        _battery_next = utime.ticks_add(now, BATTERY_MS)
        try:
            if _battery is None:
                from EvoBattery import EvoBattery

                _battery = EvoBattery()
            _battery_mv = int(_battery.getBatteryVoltage() * 1000)
        except OSError:
            _battery_mv = None
    hub["battery_mv"] = _battery_mv
    return hub


def _send():
    """One LIVE message, split into several if it would not fit one packet."""
    limit = max(120, _manager._mtu_payload())
    message = {"op": "LIVE", "t": utime.ticks_ms(), "hub": _hub()}
    for port in list(_sensors):
        sensor = _sensors[port]
        try:
            entry = {"type": sensor.kind}
            entry.update(sensor.read())
        except Exception:
            _drop(port)
            _manager._notify_json({"op": "SENSOR_GONE", "port": port})
            continue
        ports = message.get("ports", {})
        ports[port] = entry
        message["ports"] = ports
        if len(ujson.dumps(message)) >= limit and ("hub" in message or len(ports) > 1):
            del ports[port]
            if not ports:
                del message["ports"]
            _manager._notify_json(message)
            message = {"op": "LIVE", "t": message["t"], "ports": {port: entry}}
    _manager._notify_json(message)
