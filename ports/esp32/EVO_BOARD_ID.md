# Evo board identity

Every Evo board shows the same USB ID (the ESP32-S3's own), so software cannot
tell the boards apart from outside. The identity is therefore saved on the board,
in NVS, and read by the MicroPython firmware and the C++ library alike. eFuses
are not used.

## Format

| | |
| --- | --- |
| NVS namespace | `evo_id` |
| Key | `board` |
| Type | blob (`putBytes` in Arduino, `set_blob` in MicroPython; not a string) |
| Value | ASCII `model,revision,source`, no terminator, at most 64 bytes |

- `model`: `EvoX1E`, `EvoX1P` or `EvoX1EV2`. Later boards add their own name.
- `revision`: such as `4.0`, or empty when not recorded. It is only set by hand.
- `source`: how the value got there.

Readers ignore fields after the third. A missing or unreadable value means
"unknown", and must never stop a program or change a pin.

## Who may write

| `source` | Written by | May be replaced by |
| --- | --- | --- |
| `build` | firmware for a board that cannot be checked (EvoX1E, EvoX1P) | `build`, `hw`, `user` |
| `hw` | firmware that confirmed the hardware (EvoX1EV2: the RP2354B answers) | `hw`, `user` |
| `user` | `board.set()` | `user` only |

A source that a reader does not know counts as `user`.

The MicroPython firmware writes at every start, only when it has something better
to save. The C++ library writes only `hw`: there the board is chosen by the
person, which is what the saved value is meant to check.

## Flashing and erasing

`nvs` is at 0x9000, size 0x5000, in every Evo build, so the value is kept when
changing between C++ and MicroPython. A full erase removes it, and so does
writing a merged `firmware.bin` at 0x0. The firmware then saves the model again
at its next start. A revision or a model set by hand is lost and has to be set
again. Writing `bootloader.bin` (0x0), `partition-table.bin` (0x8000) and
`micropython.bin` (0x10000) separately keeps it.

## Over USB and Bluetooth

`HELLO_ACK` and `INFO_RESULT` carry `board_model`, `board_revision` and
`board_source`, all `null` when nothing is saved.
