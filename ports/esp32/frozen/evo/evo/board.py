"""Which Evo board this is and what it is called. See ports/esp32/EVO_BOARD_ID.md.

    from evo import board
    board.info()                      # {"model": ..., "revision": ..., "source": ...}
    board.set("EvoX1EV2", "4.1")      # correct it by hand
    board.clear()                     # the firmware saves it again at the next start

The model is saved in NVS by the firmware when the board starts, so a full
erase only loses a revision that was set by hand. The name is the "name" of
/evo_config.json: the one sent with a firmware upload, or one made from the
chip's address. Nothing here ever stops a program.
"""

MODELS = ("EvoX1E", "EvoX1P", "EvoX1EV2")

_NAMESPACE = "evo_id"
_KEY = "board"

# A saved value is only replaced by one that is at least as trustworthy.
# A value from a newer library, with a source not listed here, is kept.
_BUILD, _HARDWARE, _USER = 1, 2, 3
_RANK = {"build": _BUILD, "hw": _HARDWARE, "user": _USER}

# Bluetooth advertises at most 12 bytes of the name.
MAX_NAME = 12
_MAGIC = b"EVONAME1"
_NAME_CHARS = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_"
_OLD_DEFAULTS = ("Evo", "Evo_X1E", "Evo_X1P", "Evo_X1EV2")
# 64 words of up to four letters, so that a name and the battery voltage share
# a line of the screen.
_WORDS = (
    "Ant Ape Bat Bear Bee Boar Buck Bull Calf Cat Clam Colt Crab Crow Cub Deer "
    "Dodo Doe Dog Dove Duck Eel Elk Emu Fawn Wren Fish Fly Fox Frog Gnu Goat "
    "Gull Hare Hawk Hen Ibex Ibis Jay Kite Kiwi Koi Lamb Lark Lion Lynx Mink Mole "
    "Moth Mule Newt Orca Owl Ox Puma Ram Ray Seal Stag Swan Toad Wasp Wolf Yak"
).split()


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


def startup(model):
    """Called by each board's boot.py with the model the firmware was built for."""
    try:
        _save_model(model)
    except Exception as e:
        print("board identity:", e)
    try:
        _set_up_name()
    except Exception as e:
        print("board name:", e)


def _save_model(model):
    saved = info()
    if saved and saved["model"] == model:
        return
    # A value that hardware or a person vouched for stays.
    if saved is None or _RANK.get(saved["source"], _USER) <= _BUILD:
        # A revision is never guessed: boards that differ only in revision run
        # the same firmware.
        _save(model, "", "build")
    if saved:
        print(
            "board identity: saved as {}, but this firmware is for {}".format(
                saved["model"], model
            )
        )


def _uploaded_name(slot):
    """The name in the upload slot, or None. See EVO_BOARD_ID.md for the layout."""
    from binascii import crc32

    head = bytearray(32)
    slot.readblocks(0, head)
    length = head[8]
    end = 9 + length
    if head[:8] != _MAGIC or not 1 <= length <= MAX_NAME:
        return None
    if crc32(head[:end]) != int.from_bytes(head[end : end + 4], "little"):
        return None
    name = bytes(head[9:end])
    if not all(c in _NAME_CHARS for c in name):
        return None
    return name.decode()


def default_name():
    """A name such as "Evo-Lion-42". The same board always gets the same one."""
    from hashlib import sha256
    from machine import unique_id

    digest = sha256(unique_id()).digest()
    number = ((digest[1] << 8) | digest[2]) % 100
    return "Evo-{}-{:02d}".format(_WORDS[digest[0] % len(_WORDS)], number)


def _set_up_name():
    from esp32 import Partition

    import _evo

    slots = Partition.find(Partition.TYPE_DATA, label="evo_name")
    if slots:
        name = _uploaded_name(slots[0])
        if name and _evo.set_name(name, False):
            # Used once, so that a later change of name is not undone.
            slots[0].ioctl(6, 0)  # erase the sector
            return
    # The fixed names of earlier firmware were never chosen by anyone.
    if _evo.get_name() in _OLD_DEFAULTS:
        _evo.set_name(default_name(), False)
