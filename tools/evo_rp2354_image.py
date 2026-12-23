#!/usr/bin/env python3
"""Puts an RP2354B update image into the EvolutionX1E V4.0 build.

Usage: evo_rp2354_image.py UPDATE.bin

UPDATE.bin is the padded try-before-you-buy image made by pack-image.mjs in
firmware/evox1ev2 of the EVO-arduino library.
"""

import struct
import sys
import zlib
from pathlib import Path

OUTPUT = Path(__file__).parent.parent / "ports/esp32/boards/EVOX1EV2/rp2354_firmware.py"


def version(image):
    """Checks the image the way the controller does, and returns its version."""
    if len(image) % 256 or not 4096 <= len(image) <= 1020 * 1024:
        raise SystemExit("not a padded update image")
    for i in range(0, 4096 - 28, 4):
        words = struct.unpack_from("<7I", image, i)
        if words[0] == 0xFFFFDED3 and words[1] == 0x90210142 and words[6] == 0xAB123579:
            return words[3] >> 16, words[3] & 0xFFFF
    raise SystemExit("not a try-before-you-buy RP2350 image: factory images cannot be used")


def main(path):
    image = Path(path).read_bytes()
    major, minor = version(image)
    lines = [
        '    b"' + "".join("\\x%02x" % b for b in image[i : i + 16]) + '"\n'
        for i in range(0, len(image), 16)
    ]
    OUTPUT.write_text(
        "# Made by tools/evo_rp2354_image.py. Do not edit.\n"
        "# Firmware for the RP2354B motor controller of the EvolutionX1E V4.0.\n"
        "VERSION = ({}, {})\n"
        "CRC = 0x{:08X}\n"
        "IMAGE = (\n{})\n".format(major, minor, zlib.crc32(image), "".join(lines))
    )
    print("{}.{}, {} bytes".format(major, minor, len(image)))


if __name__ == "__main__":
    main(sys.argv[1])
