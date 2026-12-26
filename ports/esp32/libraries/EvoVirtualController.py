"""The on-screen controller of EvoStudio: buttons, joysticks, sliders and text.

    from EvoVirtualController import *

    pad = EvoVirtualController()
    while True:
        pad.update()
        if pad.pressed("btn_a"):
            pad.show("status", "A")
        print(pad.value("speed"), pad.x("stick"), pad.y("stick"))
        wait(20)

The computer sends "name=value" lines, where the value is a number or "x,y".
This file is not part of the firmware: upload it beside the program. Through the
program menu the values need firmware with the INPUT message; on older firmware
the import works and no values arrive.
"""

import sys
import time

try:
    import EvoPrograms
except ImportError:  # firmware without the program menu
    EvoPrograms = None

__all__ = ["EvoVirtualController"]

_READ_MAX = 300  # bytes handled by one update()
_LINE_MAX = 64
_SHOW_MS = 100
_QUIET_MS = 2000


class EvoVirtualController:
    def __init__(self):
        self._values = {}  # name -> int or (x, y)
        self._pressed = set()
        self._released = set()
        self._shown = {}  # name -> (text, when it was printed)
        self._waiting = {}  # name -> text that came too soon to print
        self._poll = None
        self._line = bytearray()  # a line from stdin that is not complete yet
        self._stdin_ms = None

    def update(self):
        """Takes in what has arrived. Never waits."""
        take = getattr(EvoPrograms, "take_input", None)
        data = take and take(_READ_MAX)
        if data:
            for line in data.split(b"\n"):
                self._apply(line)
        self._read_stdin()
        for name in list(self._waiting):
            self.show(name, self._waiting[name])

    def down(self, name):
        return self._values.get(name, 0) not in (0, (0, 0))

    def pressed(self, name):
        """True once each time ``name`` goes down."""
        if name in self._pressed:
            self._pressed.remove(name)
            return True
        return False

    def released(self, name):
        """True once each time ``name`` goes back to 0."""
        if name in self._released:
            self._released.remove(name)
            return True
        return False

    def value(self, name):
        value = self._values.get(name, 0)
        return value if isinstance(value, int) else 0

    def x(self, name):
        value = self._values.get(name, 0)
        return value[0] if isinstance(value, tuple) else 0

    def y(self, name):
        value = self._values.get(name, 0)
        return value[1] if isinstance(value, tuple) else 0

    def connected(self):
        """True if the computer has sent something in the last 2 seconds."""
        now = time.ticks_ms()
        for when in (getattr(EvoPrograms, "input_ms", None), self._stdin_ms):
            if when is not None and time.ticks_diff(now, when) < _QUIET_MS:
                return True
        return False

    def show(self, name, text):
        """Shows ``text`` in the controller's text display ``name``."""
        text = str(text).replace("\r", " ").replace("\n", " ")
        last = self._shown.get(name)
        now = time.ticks_ms()
        if last is not None and last[0] == text:
            self._waiting.pop(name, None)
        elif last is not None and time.ticks_diff(now, last[1]) < _SHOW_MS:
            self._waiting[name] = text  # the next update() prints it
        else:
            self._waiting.pop(name, None)
            self._shown[name] = (text, now)
            print("@ctl:%s=%s" % (name, text))

    def _apply(self, line):
        try:
            name, value = line.decode().split("=")
            name = name.strip()
            parts = [int(part) for part in value.split(",")]
        except (ValueError, UnicodeError):
            return
        if not name or len(parts) > 2:
            return
        value = parts[0] if len(parts) == 1 else tuple(parts)
        was = self.down(name)
        self._values[name] = value
        if self.down(name) != was:
            (self._released if was else self._pressed).add(name)

    def _read_stdin(self):
        # Without a program menu, such as under the raw REPL, the computer
        # writes the lines to the serial port.
        if self._poll is None:
            try:
                import select

                self._poll = select.poll()
                self._poll.register(sys.stdin, select.POLLIN)
            except (ImportError, OSError, ValueError, TypeError):
                self._poll = False
        if not self._poll:
            return
        stream = getattr(sys.stdin, "buffer", sys.stdin)
        for _ in range(_READ_MAX):
            if not any(self._poll.ipoll(0)):
                return
            byte = stream.read(1)
            if not byte:
                return
            self._stdin_ms = time.ticks_ms()
            if byte in (b"\n", b"\r"):
                self._apply(bytes(self._line))
                self._line = bytearray()
            elif len(self._line) <= _LINE_MAX:
                self._line.extend(byte)
