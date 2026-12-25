"""The controller board: light, speaker, buttons, battery and screen."""

import sys

import time

from machine import Pin, PWM

import _evo
import pins

from . import _async
from .parameters import Button, Color
from .tools import wait


class _Light:
    """The NeoPixels on the board, numbered from 1 along the chain.

    blink() and animate() run in the background on Timer(1). On the EvoX1EV2,
    1 is bottom left, 2 top left, 3 top right and 4 bottom right.
    """

    def __init__(self):
        self._pin = self._pixels = self._timer = None
        self._run = 0  # changes whenever the background pattern must end

    def _strip(self):
        if self._pixels is None:
            from neopixel import NeoPixel

            if not hasattr(pins, "NEOPIXEL_PIN"):
                raise NotImplementedError("this board has no NeoPixels")
            self._pin = Pin(pins.NEOPIXEL_PIN, Pin.OUT)
            self._pixels = NeoPixel(self._pin, getattr(pins, "NEOPIXEL_COUNT", 1))
        return self._pixels

    def _write(self, color, number=None):
        pixels = self._strip()
        if number is None:
            pixels.fill(color.rgb())
        elif 1 <= number <= len(pixels):
            pixels[number - 1] = color.rgb()
        else:
            raise ValueError("the pixels are numbered 1 to {}".format(len(pixels)))
        # On the X1E the button shares the pin, and reading it makes it an input.
        self._pin.init(Pin.OUT)
        pixels.write()

    def _stop(self):
        self._run += 1
        if self._timer is not None:
            self._timer.deinit()

    def on(self, color, number=None):
        """Lights all pixels, or only pixel ``number``, leaving the others."""
        self._stop()
        self._write(color, number)

    def off(self, number=None):
        self.on(Color.NONE, number)

    def blink(self, color, durations):
        """Turns on and off for the given times in ms, over and over."""
        self._play([(color if i % 2 == 0 else Color.NONE, ms) for i, ms in enumerate(durations)])

    def animate(self, colors, interval):
        """Shows the colors in turn, each for ``interval`` ms, over and over."""
        self._play([(color, interval) for color in colors])

    def _play(self, steps):
        if not steps:
            raise ValueError("nothing to show")
        from machine import Timer

        self._stop()
        if self._timer is None:
            self._timer = Timer(1)
        run, index = self._run, 0

        def step(_=None):
            nonlocal index
            if run != self._run:
                return  # already scheduled when the pattern was replaced
            color, ms = steps[index]
            index = (index + 1) % len(steps)
            self._write(color)
            self._timer.init(period=max(1, int(ms)), mode=Timer.ONE_SHOT, callback=step)

        step()


def setRGB(*args):
    """setRGB(red, green, blue) lights all pixels, setRGB(number, red, green,
    blue) only that one, numbered from 1. Each color is 0 to 255.

    The same as the Arduino library's evo.setRGB().
    """
    if len(args) not in (3, 4):
        raise TypeError("setRGB takes (red, green, blue) or (number, red, green, blue)")
    number = args[0] if len(args) == 4 else None
    rgb = tuple(max(0, min(255, int(value))) for value in args[-3:])
    _light._stop()
    _light._write(_RGB(rgb), number)


def getRGBCount():
    """How many pixels the board has."""
    return getattr(pins, "NEOPIXEL_COUNT", 1) if hasattr(pins, "NEOPIXEL_PIN") else 0


class _RGB:
    def __init__(self, rgb):
        self._rgb = rgb

    def rgb(self):
        return self._rgb


class _Speaker:
    _tone = None  # the PWM of the beep that is sounding
    _claim = None  # of the newest beep

    def beep(self, frequency=500, duration=100):
        """Inside run_task(), ``await`` it. A new beep ends the one before."""
        claim = _Speaker._claim = _async.Claim(("speaker",))
        self._quiet()
        _Speaker._tone = PWM(Pin(pins.BUZZER_PIN), freq=int(frequency), duty_u16=32768)

        def quiet():
            if claim.current():
                self._quiet()

        if not _async.run_task():
            try:
                wait(duration)
            finally:
                quiet()
            return
        _async.later(duration, quiet)  # also when it is not awaited
        end = time.ticks_add(time.ticks_ms(), int(duration))

        def steps():
            while claim.current() and time.ticks_diff(end, time.ticks_ms()) > 0:
                yield
            quiet()

        return _async.Awaitable(steps(), quiet)

    def _quiet(self):
        tone, _Speaker._tone = _Speaker._tone, None
        if tone is not None:
            tone.deinit()


class _Buttons:
    def __init__(self):
        names = (
            ("BUTTON_L_PIN", Button.LEFT),
            ("BUTTON_C_PIN", Button.CENTER),
            ("BUTTON_R_PIN", Button.RIGHT),
            ("BUTTON_PIN", Button.CENTER),
        )
        self._pins = [
            (Pin(getattr(pins, name), Pin.IN, Pin.PULL_UP), button)
            for name, button in names
            if hasattr(pins, name)
        ]

    def pressed(self):
        """The buttons held down now, as a set."""
        pressed = set()
        for pin, button in self._pins:
            # On the X1E the light drives this pin between reads.
            pin.init(Pin.IN, Pin.PULL_UP)
            if not pin.value():
                pressed.add(button)
        return pressed


class _Battery:
    def voltage(self):
        """mV."""
        from EvoBattery import EvoBattery

        return int(EvoBattery().getBatteryVoltage() * 1000)


class _Screen:
    def __init__(self):
        self._oled = None
        self._line = 0

    def _display(self):
        if self._oled is None:
            from EvoOLED import EvoOLED
            from I2CDevice import I2CA

            self._oled = EvoOLED(I2CA, pins.I2C8)
            self._oled.begin()
            self._oled.clearDisplay()
        return self._oled

    def clear(self):
        self._line = 0
        self._display().clearDisplay()

    def print(self, *values, sep=" "):
        """Writes the next line, scrolling when the screen is full."""
        oled = self._display()
        if self._line >= 7:
            oled.scroll(0, -9)
            oled.fill_rect(0, 54, 128, 10, 0)
            self._line = 6
        oled.writeToDisplay(sep.join(str(v) for v in values), 0, self._line * 9, False, True)
        self._line += 1

    def draw_text(self, x, y, text):
        self._display().writeToDisplay(text, x, y, False, True)

    # The screen is 128 by 64 pixels, with (0, 0) at the top left.

    def draw_pixel(self, x, y):
        self._display().drawPixel(x, y, False, True)

    def draw_line(self, x1, y1, x2, y2):
        self._display().drawLine(x1, y1, x2, y2, False, True)

    def draw_box(self, x1, y1, x2, y2, fill=False):
        """The rectangle with these two opposite corners."""
        self._display().drawRect(
            min(x1, x2), min(y1, y2), abs(x2 - x1) + 1, abs(y2 - y1) + 1, fill, False, True
        )

    def draw_circle(self, x, y, r, fill=False):
        self._display().drawCircle(x, y, r, fill, False, True)


# One for every EvoHub, so that a new one can end a running pattern.
_light = _Light()


class EvoHub:
    """Central access point for board-level features."""

    def __init__(self):
        self.light = _light
        self.speaker = _Speaker()
        self.buttons = _Buttons()
        self.battery = _Battery()
        self.screen = _Screen()

    def name(self):
        return _evo.get_name()

    def firmware_version(self):
        return _evo.get_firmware_version()
