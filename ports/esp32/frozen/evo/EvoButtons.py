"""The buttons on the controller board. Each reads 0 while pressed."""

from machine import Pin

import pins

# Pins that have read high since the board started. One held low from the start
# (the EvoX1EV2's GPIO46 next to a board that pulls it down) does not count.
_released = set()


class _TwoPins:
    """One button that can be wired to either of two pins."""

    def __init__(self, numbers):
        self._pins = [(number, Pin(number, Pin.IN, Pin.PULL_UP)) for number in numbers]

    def init(self, *args):
        for _, pin in self._pins:
            pin.init(*args)

    def value(self):
        down = False
        for number, pin in self._pins:
            if pin.value():
                _released.add(number)
            elif number in _released:
                down = True
        return 0 if down else 1


def button(number):
    """The button whose pin is ``number`` in pins, with the pull-up on."""
    other = getattr(pins, "BUTTON_L_ALT_PIN", None)
    if other is not None and number == pins.BUTTON_L_PIN:
        return _TwoPins((number, other))
    return Pin(number, Pin.IN, Pin.PULL_UP)
