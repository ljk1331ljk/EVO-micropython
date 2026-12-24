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

## Downloads over USB

The menu stays up with a USB cable connected. A computer sends what it would
send over Bluetooth, in frames on the USB serial port, without any Ctrl-C:

    1E 45 56  <channel>  <length, 2 bytes, low first>  <data>

`<channel>` is `C` (43) for what goes to the control characteristic (JSON
lines ending in a newline) or `D` (44) for a data frame of the data
characteristic. `<length>` is at most 600. A reply is one line, `1E 45 56`
followed by the JSON and a newline, mixed with what programs print. `HELLO`
reports the `data_payload_size` for USB (512, not counting the 8-byte header).
Send the next data frames only after the `PUT_ACK`, every `ack_every` frames.
`{"op": "STOP_PROGRAM"}` stops the running program and leaves the menu up.
Frames are dropped unless the menu has started.

`HELLO_ACK` and `INFO_RESULT`, over USB or Bluetooth, carry `firmware_version`
(MicroPython) and `motor_controller_version` (such as `"1.3"`, or null when the
controller has not answered). The controller's version is read when the menu
starts and kept in memory, so asking does not disturb a running program. In a
program, `firmware.version()` gives the same.

Ctrl-C still stops the menu, for the REPL and tools such as mpremote. The menu
comes back when they close the port, or restart the board from the friendly
REPL (Ctrl-B, Ctrl-D), or when reset is pressed.

## NeoPixels

Four pixels on GPIO3: 1 bottom left, 2 top left, 3 top right, 4 bottom right.

```python
from evo import *
setRGB(1, 255, 0, 0)    # pixel 1 red, the others unchanged
setRGB(0, 0, 40)        # all dim blue
EvoHub().light.on(Color.GREEN, 3)
```
