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
itself can linger until the reset button is pressed. A program that uses a
Bluetooth gamepad still takes downloads and stops.

## Deleting programs

On the board: select a program, hold the centre button for 1.5 s, choose
"Yes, delete" with the left or right button and press the centre button. "No" is
selected to begin with. A short press still runs the program, when the button is
let go.

From a computer, over Bluetooth or USB, when `HELLO_ACK` has
`"program_delete": true`:

- `{"op": "PROGRAMS"}` is answered with `{"op": "PROGRAMS_RESULT",
  "programs": [{"name": "line", "size": 1234}], "free": 1000000,
  "running": null}`. The programs are newest first, as in the menu. Sizes and
  `free` are in bytes. `running` is the name of the running program.
- `{"op": "DELETE_PROGRAM", "name": "line"}` deletes the program's folder and is
  answered with `{"op": "PROGRAM_DELETED", "name": "line"}`, or `ERROR` with
  code `DELETE_NOT_FOUND`, `DELETE_RUNNING` (send `STOP_PROGRAM` first),
  `DELETE_BUSY` (a file of it is arriving) or `DELETE_FAIL`. Deleting cannot be
  undone.
- The board sends `{"op": "PROGRAMS_CHANGED"}` when a program is deleted with its
  buttons.

The X1P has the same menu and messages. The X1E has no menu, only the messages.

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
`{"op": "STOP_PROGRAM"}` stops the running program, as described below.
Frames are dropped unless the menu has started.

`HELLO_ACK` and `INFO_RESULT`, over USB or Bluetooth, carry `firmware_version`
(MicroPython) and `motor_controller_version` (such as `"1.3"`, or null when the
controller has not answered). The controller's version is read when the menu
starts and kept in memory, so asking does not disturb a running program. In a
program, `firmware.version()` gives the same.

Ctrl-C still stops the menu, for the REPL and tools such as mpremote. The menu
comes back when they close the port, or restart the board from the friendly
REPL (Ctrl-B, Ctrl-D), or when reset is pressed.

## Stopping a program, and knowing what runs

The same messages over Bluetooth and USB:

- `{"op": "STOP_PROGRAM"}`. While a program runs the board answers
  `PROGRAM_STOPPING`, and `PROGRAM_STOPPED` once it has ended. With nothing
  running it answers `{"op": "PROGRAM_STOPPED", "was_running": false}` at once.
  The motors stop, servos are let go, the menu returns and the connection stays.
- The program gets a `KeyboardInterrupt`. One that catches it (a bare
  `except:`) is interrupted again, and after 2.4 s the board restarts, which
  drops the connection: `PROGRAM_STOPPED` then has `"restarting": true`.
- `{"op": "PROGRAM_STARTED", "program": "name"}` and
  `{"op": "PROGRAM_ENDED", "program": "name", "reason": ...}` are sent for every
  program, with `reason` `finished`, `stopped` or `error` (with `"error"`).
- `HELLO_ACK` has `"program_events": true` and `"running_program"` (a name or
  null).

The X1E and X1P answer `ERROR` with code `STOP_UNSUPPORTED`.

## print() over Bluetooth

While a computer is connected over Bluetooth, everything printed, tracebacks
included, is also sent to it as
`{"op": "CONSOLE", "stream": "stdout", "text": ...}`. USB output is unchanged.
This is on all Evo boards. Printing never waits for Bluetooth: the board sends
one message every 30 ms from a 2 KB buffer, about 6 KB/s. A program that prints
faster loses the oldest text, and the next message has `"dropped"`, the number
of bytes skipped before its `text`. `HELLO_ACK` has `"print_output": true`.

## Virtual Controller

A program reads EvoStudio's on-screen controller with `EvoVirtualController`, a
library in `ports/esp32/libraries` that is uploaded beside the program:

```python
from evo import *
from EvoVirtualController import *

pad = EvoVirtualController()
while True:
    pad.update()
    if pad.pressed("btn_a"):
        pad.show("status", "A")
    wait(20)
```

`down`, `pressed`, `released`, `value`, `x`, `y` and `connected` take the
control's name. `show(name, text)` prints `@ctl:name=text`.

The computer sends, over Bluetooth or USB:

    {"op": "INPUT", "text": "btn_a=1\nstick=-40,85\n"}

`text` holds `name=value` lines, the value a number or `x,y`, at most 300 bytes
(`ERROR` `INPUT_TOO_LONG` otherwise). There is no reply. 512 bytes can wait for
the program; after that the oldest messages are merged down to the last value of
each name. What waits is dropped when a program starts or ends. Sending
`ping=1` every second keeps `connected()` true. `HELLO_ACK` has
`"program_input": true`. A control write over Bluetooth may be as long as the
MTU allows.

Without the menu, such as under the raw REPL, the same lines are read from the
serial port as they are, not as JSON.

## NeoPixels

Four pixels on GPIO3: 1 bottom left, 2 top left, 3 top right, 4 bottom right.

```python
from evo import *
setRGB(1, 255, 0, 0)    # pixel 1 red, the others unchanged
setRGB(0, 0, 40)        # all dim blue
EvoHub().light.on(Color.GREEN, 3)
```

## Live readings

While the program menu is idle, a computer can watch the sensors, over USB or
Bluetooth with the same messages. `HELLO_ACK` has `"live_readings": true`.
While a program runs the board reads no sensor and sends nothing.

Commands:

- `{"op": "WATCH", "interval_ms": 100}`: start. Send it again every 2 s; the
  readings stop 5 s after the last one. 100 is the shortest interval. The reply
  is `{"op": "WATCHING", "interval_ms": 100, "running": false}`.
- `{"op": "WATCH_STOP"}`: stop.
- `{"op": "SCAN"}`: look at every port again.
- `{"op": "SET_PORT", "port": "GPIO1", "type": "tributton"}`: choose what is on
  a port. `I2C1`..`I2C7` take `distance`, `color`, `gyro`, `line` or
  `huskylens`; `GPIO1`..`GPIO4` take `tributton` or `touch`. All take `off`,
  and `auto` to undo a choice. Choices last until the board restarts.

Messages from the board:

- `{"op": "LIVE", "t": ms, "hub": {...}, "ports": {...}}`. A long reading comes
  as several messages with the same `t`; only the first has `hub`.
  - `hub`: `counts` (raw encoder counts of M1..M6), `buttons` (`"LEFT"`,
    `"CENTER"`, `"RIGHT"`), `battery_mv`.
  - `ports`: port to `{"type": ...}` and its values: `mm` (null if out of
    range), `rgb` (the colour, whatever the brightness) and `raw`
    (`[red, green, blue, clear]` counts, 0..1024; clear is the brightness), `heading`/`pitch`/`roll` in degrees, `rate` in deg/s
    and `accel` in mm/s^2 (both `[x, y, z]`), `values` (line, 8),
    `results` (HuskyLens, `[ID, x, y]`), `button` (0 none, 1..3), `pressed`.
- `{"op": "SCAN_RESULT", "ports": {"I2C1": "distance"}}`: what was found.
- `{"op": "SENSOR_GONE", "port": "I2C1"}`: a sensor stopped answering.
- `{"op": "LIVE_PAUSED"}` as a program starts and `{"op": "LIVE_RESUMED"}` when
  it has ended. A computer need not send `WATCH` in between.

I2C sensors are found by themselves. Distance, color and gyro sensors can share
an address and are told apart by their ID registers. The tri-button and touch
sensors are not I2C, so they have to be chosen with `SET_PORT`.

While watching, the computer can also set servos:
`{"op": "SERVO", "port": "SERVO1", "angle": 90, "type": "standard"}`, with
ports `SERVO1`..`SERVO4` and types `standard` (0..180), `360` (0..360, GeekServo Grey), `360orange` (0..360) and
`continuous` (-100..100 speed). The reply is `SERVO_SET` with the angle used.
`"angle": null` lets go. A servo does not move until it is set. The board lets
go of all of them, so that they stop holding, when a program starts, on
`WATCH_STOP`, and when the computer goes quiet or disconnects. `HELLO_ACK` has
`"live_servo": true`.
