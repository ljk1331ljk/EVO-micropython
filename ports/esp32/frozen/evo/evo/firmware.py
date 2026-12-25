"""Checks and updates the firmware of the EvoX1EV2's RP2354B motor controller.

    from evo import firmware
    firmware.version()
    firmware.check()
    firmware.update(wheels_off_ground=True)

The EvoX1EV2 also updates an older controller by itself when the board starts,
see auto_update().

The controller keeps two copies of its firmware. An update is written to the
copy that is not in use, and its header is written last, so an interrupted
transfer leaves the old firmware in charge. The new firmware then starts on
trial and is kept only once it has answered; otherwise the controller goes back
to the old one within about 17 seconds. An SWD probe is needed only if neither
copy starts. This has not been tried with power cuts on a real board.
"""

import json
import os
from time import sleep_ms as wait  # these steps must not be interleaved

try:
    import _evo_v4
    import rp2354_firmware as _image
except ImportError:
    _evo_v4 = None

REQUIRED = (1, 3)

# Holds the version an automatic update is trying to install. It stays if that
# fails, so that the board does not try again at every start.
_TRIED = "/evo_rp_update_tried"
# Volts, of the 2S battery. Below this an automatic update waits.
MIN_BATTERY = 7.0

_MESSAGES = {
    "not_supported": "This board has no separate motor controller.",
    "no_answer": "The motor controller does not answer.",
    "confirm_failed": "The installed firmware could not be confirmed. Restart the board.",
    "rejected": "The controller refused the update. Restart the board and try again.",
    "transfer_failed": "The transfer failed. The old firmware is still installed; try again.",
    "commit_failed": "The new firmware was not accepted. The old firmware is still installed.",
    "trial_failed": "The new firmware did not start. Restart the board and check the version.",
}


def _text(version):
    return "{}.{}".format(*version) if version else None


# The last version read from the controller, kept for version().
_version = None


def _info():
    """(major, minor, confirmed, slot), or None when there is no answer."""
    global _version
    try:
        info = _evo_v4.rp_info()
    except OSError:
        return None
    if info:
        _version = _text(info[:2])
    return info


def version():
    """The installed version, such as "1.3", or None.

    The program menu reads it when the board starts, so this does not talk to
    the controller again while a program runs.
    """
    if _version is None and _evo_v4 is not None:
        _info()
    return _version


def check():
    """Reads the installed version. Changes nothing."""
    supported = _evo_v4 is not None
    info = _info() if supported else None
    installed = info[:2] if info else None
    bundled = _image.VERSION if supported else None
    error = None if info else "no_answer" if supported else "not_supported"
    return {
        "supported": supported,
        "installed": _text(installed),
        "bundled": _text(bundled),
        "required": _text(REQUIRED) if supported else None,
        "update_available": bool(info) and installed < bundled,
        "update_required": bool(info) and installed < REQUIRED,
        "confirmed": info[2] if info else None,
        "error": error,
        "message": _MESSAGES.get(error),
    }


def _abort():
    for _ in range(2):
        try:
            if _evo_v4.rp_update_abort():
                return
        except OSError:
            pass
        # The controller drops a half received message after 2 s.
        wait(2500)


def _wait_for(version, tries):
    for i in range(tries):
        info = _info()
        if info and info[:2] == version:
            return True
        if i + 1 < tries:
            wait(2500)
    return False


def _install(progress):
    """Returns an error name, or None."""
    image, size = memoryview(_image.IMAGE), len(_image.IMAGE)
    old = _evo_v4.rp_info()[:2]
    # Ends an update that was cut off by a restart of this program.
    _evo_v4.rp_update_abort()
    if not _evo_v4.rp_update_begin(size, _image.CRC):
        return "rejected"
    try:
        shown = -1
        for offset in range(0, size, 256):
            if not _evo_v4.rp_update_page(offset, image[offset : offset + 256]):
                _abort()
                return "transfer_failed"
            percent = (offset + 256) * 100 // size
            if progress and percent // 10 != shown:
                shown = percent // 10
                progress("write", percent)
        committed = _evo_v4.rp_update_commit()
    except BaseException:
        _abort()
        raise
    if progress:
        progress("restart", 100)
    wait(600)
    # A lost reply to the commit does not mean that it failed, so look anyway.
    if _wait_for(_image.VERSION, 3 if committed else 1):
        return None if _evo_v4.rp_confirm() else "trial_failed"
    info = _info()
    if not committed and info and info[:2] == old:
        return "commit_failed"
    # Let the controller go back to the old firmware.
    _wait_for(old, 7)
    return "trial_failed"


def update(wheels_off_ground=False, progress=None):
    """Installs the bundled firmware if it is newer. Stops all motors.

    Motor objects made earlier must be made again afterwards. Do not remove
    power while it runs. ``progress(stage, percent)`` is optional.
    """
    if not wheels_off_ground:
        raise ValueError("lift the wheels, then call update(wheels_off_ground=True)")
    before = check()
    error, updated = before["error"], False
    if not error and before["update_available"]:
        _evo_v4.stop_all()
        if not before["confirmed"] and not _evo_v4.rp_confirm():
            error = "confirm_failed"
        else:
            error = _install(progress)
            updated = error is None
    after = check()
    return {
        "ok": error is None,
        "updated": updated,
        "previous": before["installed"],
        "installed": after["installed"],
        "error": error,
        "message": _MESSAGES.get(error),
    }


def _tried():
    try:
        with open(_TRIED) as f:
            return f.read()
    except OSError:
        return None


def auto_update(show, battery):
    """Brings an older controller up to the bundled firmware, without asking.

    ``show(line1, line2)`` puts text on the screen and ``battery()`` returns
    volts. A newer controller is left alone. After a failure it is not tried
    again until the bundled version changes; update() still works by hand.
    """
    status = check()
    if not status["supported"]:
        return
    installed, bundled = status["installed"], status["bundled"]
    if status["error"]:
        show("Motor controller", "does not answer")
    elif not status["update_available"]:
        if _text(_image.VERSION) != installed:
            show("Motor controller", "newer: " + installed)
        return
    elif _tried() == bundled:
        show("Motor ctrl " + installed, "update failed before")
    else:
        try:
            volts = battery()
        except Exception:
            volts = 0
        if volts < MIN_BATTERY:
            show("Motor ctrl " + installed, "charge to update")
        else:
            with open(_TRIED, "w") as f:
                f.write(bundled)
            show("Updating motors", "Keep power on")
            result = update(
                wheels_off_ground=True,  # they are not driven during the update
                progress=lambda stage, percent: show("Updating motors", "{}%".format(percent)),
            )
            if result["ok"]:
                os.remove(_TRIED)
                show("Motor controller", "updated: " + result["installed"])
            else:
                print("motor controller update:", result["message"])
                show("Motor update", "failed")
    wait(2000)


def _emit(event, data):
    data["event"] = event
    print("EVOFW " + json.dumps(data))


def tool(action="check", wheels_off_ground=False):
    """For programs that drive the board over USB: every answer is one line,
    "EVOFW " followed by JSON. ``action`` is "check" or "update"."""
    if action == "check":
        _emit("status", check())
    elif action == "update":
        result = update(
            wheels_off_ground,
            lambda stage, percent: _emit("progress", {"stage": stage, "percent": percent}),
        )
        _emit("result", result)
    else:
        raise ValueError("action is check or update")
