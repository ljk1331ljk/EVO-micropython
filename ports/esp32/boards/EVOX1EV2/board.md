EvolutionX1E V4.0: ESP32-S3 with an RP2354B motor controller for six motors.

Build the Octal-SPIRAM variant, as for the EVO-X1E:

    make BOARD=EVOX1EV2 BOARD_VARIANT=SPIRAM_OCT USER_C_MODULES=$PWD/usermod \
        FROZEN_MANIFEST=$PWD/boards/EVOX1EV2/manifest.py

Motors need RP2354B firmware 1.3 or newer. Install it once with the
`EmbeddedSpiFirmwareUpdate` example of the EVO-arduino library.
