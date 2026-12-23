"""The controller board: light, speaker, buttons, battery and screen."""

from machine import Pin, PWM

import _evo
import pins

from .parameters import Button, Color
from .tools import wait


class _Light:
    def __init__(self):
        self._pixels = None

    def on(self, color):
        if self._pixels is None:
            from neopixel import NeoPixel

            self._pixels = NeoPixel(Pin(pins.NEOPIXEL_PIN), getattr(pins, "NEOPIXEL_COUNT", 1))
        self._pixels.fill(color.rgb())
        self._pixels.write()

    def off(self):
        self.on(Color.NONE)

    def blink(self, color, durations):
        """Turns on and off for the given times in ms, once through."""
        for i, duration in enumerate(durations):
            self.on(color if i % 2 == 0 else Color.NONE)
            wait(duration)


class _Speaker:
    def beep(self, frequency=500, duration=100):
        tone = PWM(Pin(pins.BUZZER_PIN), freq=int(frequency), duty_u16=32768)
        try:
            wait(duration)
        finally:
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
        return {button for pin, button in self._pins if not pin.value()}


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


class EvoHub:
    """Central access point for board-level features."""

    def __init__(self):
        self.light = _Light()
        self.speaker = _Speaker()
        self.buttons = _Buttons()
        self.battery = _Battery()
        self.screen = _Screen()

    def name(self):
        return _evo.get_name()

    def firmware_version(self):
        return _evo.get_firmware_version()
