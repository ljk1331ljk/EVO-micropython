"""Which Evo board this is, saved in NVS. See ports/esp32/EVO_BOARD_ID.md.

    from evo import board
    board.info()                      # {"model": ..., "revision": ..., "source": ...}
    board.set("EvoX1EV2", "4.1")      # correct it by hand
    board.clear()                     # the firmware saves it again at the next start

The firmware saves it when the board starts, so a full erase only loses a
revision that was set by hand. Nothing here ever stops a program.
"""

MODELS = ("EvoX1E", "EvoX1P", "EvoX1EV2")

_NAMESPACE = "evo_id"
_KEY = "board"

# A saved value is only replaced by one that is at least as trustworthy.
# A value from a newer library, with a source not listed here, is kept.
_BUILD, _HARDWARE, _USER = 1, 2, 3
_RANK = {"build": _BUILD, "hw": _HARDWARE, "user": _USER}


def info():
    """The saved identity as a dict, or None."""
    try:
        from esp32 import NVS

        buf = bytearray(64)
        size = NVS(_NAMESPACE).get_blob(_KEY, buf)
        # Later fields may be added after these three.
        fields = bytes(buf[:size]).decode().split(",")
        model, revision, source = fields[:3]
    except Exception:
        return None
    if not model:
        return None
    return {"model": model, "revision": revision, "source": source}


def _save(model, revision, source):
    from esp32 import NVS

    nvs = NVS(_NAMESPACE)
    nvs.set_blob(_KEY, ",".join((model, revision, source)).encode())
    nvs.commit()


def set(model, revision=""):
    """Saves the identity by hand. The firmware never replaces it."""
    if model not in MODELS:
        raise ValueError("model is one of " + ", ".join(MODELS))
    revision = str(revision)
    if len(revision) > 8 or "," in revision:
        raise ValueError("revision is like 4.1")
    _save(model, revision, "user")


def clear():
    """Forgets the saved identity."""
    from esp32 import NVS

    nvs = NVS(_NAMESPACE)
    try:
        nvs.erase_key(_KEY)
    except OSError:
        return  # nothing was saved
    nvs.commit()


def startup(model, check=None):
    """Called by each board's boot.py with the model the firmware was built for.

    ``check()`` is for a board that can prove what it is: it returns normally on
    the right hardware and raises otherwise, and then nothing is saved.
    """
    try:
        saved = info()
        rank = _RANK.get(saved["source"], _USER) if saved else 0
        same = saved is not None and saved["model"] == model
        proof = _BUILD if check is None else _HARDWARE
        # Nothing left to learn.
        if same and rank >= proof:
            return
        if check is not None:
            try:
                check()
            except Exception:
                print("board identity: could not confirm that this is an " + model)
                return
        if saved is None or (rank <= proof and rank < _USER):
            # A revision is never guessed: boards that differ only in revision
            # run the same firmware.
            _save(model, saved["revision"] if same else "", "build" if check is None else "hw")
        if saved and not same:
            print(
                "board identity: saved as {}, but this firmware is for {}".format(
                    saved["model"], model
                )
            )
    except Exception as e:
        print("board identity:", e)
