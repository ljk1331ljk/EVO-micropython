EvoX1EV2: ESP32-S3 with an RP2354B motor controller for six motors.

Build the Octal-SPIRAM variant, as for the EVO-X1E:

    make BOARD=EVOX1EV2 BOARD_VARIANT=SPIRAM_OCT USER_C_MODULES=$PWD/usermod \
        FROZEN_MANIFEST=$PWD/boards/EVOX1EV2/manifest.py

Motors need RP2354B firmware 1.3 or newer. Check and install it from
MicroPython, with the wheels off the ground for the update:

```python
from evo import firmware
firmware.check()
firmware.update(wheels_off_ground=True)
```

The board also does this by itself when the menu starts, if the controller
answers with an older version than the bundled one and the battery is at 7.0 V
or more. It shows the progress on the screen. A newer version is left alone, and
a failed update is not tried again until the bundled version changes (remove
`/evo_rp_update_tried` to force it). The ESP32 cannot program a blank RP2354B:
only its reset line and the SPI link reach it.

The image is in `rp2354_firmware.py`, made by `tools/evo_rp2354_image.py` from a
build of `firmware/evox1ev2` in the EVO-arduino library. `firmware.py` describes
what happens when an update is interrupted. A controller that was never
programmed, or cannot start either of its two copies, needs an SWD probe.

With an OLED connected, it starts with the same program menu as the EVOX1P: the
left and right buttons choose a program in `/programs` and the centre button
runs it. Ctrl-C leaves the menu. A `main.py` in the root folder does not run.

Programs are stored as `/programs/<name>/main.py`, with any modules they import
beside it. A Bluetooth download does not restart the board: the connection stays
up, a running program is stopped (`KeyboardInterrupt`), the motors are stopped
and the new program starts by itself, as soon as its `main.py` has arrived. When
it ends, the menu has it selected. A sender can put `"run": false` in `PUT_END`
to only save it. Timers or pins that a program set up
itself can linger until the reset button is pressed, and a program that uses a
Bluetooth gamepad cannot receive downloads while it runs.
