from machine import Pin
from pins import BUZZER_PIN

# Hold the buzzer off. Left floating, its transistor can pick up servo noise.
Pin(BUZZER_PIN, Pin.OUT, value=0)

from evo import *

evo_init(start_download=False)

from evo import board as evo_board


def check_motor_controller():
    import _evo_v4

    _evo_v4.firmware_version()  # raises when the RP2354B does not answer


evo_board.startup("EvoX1EV2", check_motor_controller)

try:
    if get_bluetooth_enabled():
        cfg = get_download_config()
        if cfg.get("start_on_boot", False):
            import EvoDownloadManager

            EvoDownloadManager.start()
except Exception as e:
    print("EvoDownloadManager failed:", e)
