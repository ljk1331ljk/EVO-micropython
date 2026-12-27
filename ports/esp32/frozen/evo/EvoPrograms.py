"""What the program menu and Bluetooth downloads share, so that a downloaded
program can be run without restarting the board."""

import os
import sys
import time

_RUN_NEXT = "/.evo_run_next"

# A program that is asked to stop gets this long to end, this many times over,
# with another interrupt each time, before the board restarts to stop it.
STOP_INTERVAL_MS = 800
STOP_TRIES = 3

pending = None  # the downloaded program that the menu has to run next
menu_active = False  # a menu that stays running is up
downloads = 0  # goes up with every finished download; the menu watches it
deletions = 0  # and this with every deleted program
_running = False  # a program started by the menu is running
_name = None  # and this is its name
_interrupted = False
_stopping = False  # it has been told to stop
_stop_asked = False  # and a computer waits to hear that it has
_watchdog = None
_tries = 0

# What a computer's on-screen controller sends to the running program, kept
# until EvoVirtualController reads it.
INPUT_SIZE = 512  # bytes of messages that can wait
input_ms = None  # when the last one arrived
_inputs = []  # whole messages, oldest first
_dropped = {}  # name -> its last line among the messages that did not fit


def push_input(data):
    global input_ms
    input_ms = time.ticks_ms()
    _inputs.append(data)
    while sum(map(len, _inputs)) > INPUT_SIZE:
        # The oldest goes, but the last value of each name is kept, so that a
        # button released long ago does not stay down.
        for line in _inputs.pop(0).split(b"\n"):
            if b"=" in line:
                _dropped[line.split(b"=")[0].strip()] = line


def take_input(limit=300):
    """The oldest waiting messages, at least one and about ``limit`` bytes."""
    global _dropped
    data = b""
    if _dropped:
        data, _dropped = b"\n".join(_dropped.values()) + b"\n", {}
    while _inputs and (not data or len(data) + len(_inputs[0]) <= limit):
        data += _inputs.pop(0) + b"\n"
    return data


def clear_input():
    global input_ms
    input_ms = None
    _inputs.clear()
    _dropped.clear()


def downloaded(name):
    """Called when program ``name`` has arrived complete. Stops the running
    program, if any, and leaves the new one for the menu to run."""
    global downloads, pending
    pending = name
    downloads += 1
    if _running:
        _interrupt()


def stop_program():
    """Stops the running program, if any, and a download that has not started
    yet. The menu stays. Returns True if a program was running: a computer is
    then told PROGRAM_STOPPED once it has ended."""
    global pending, _stop_asked
    pending = None
    if not _running:
        return False
    _stop_asked = True
    _interrupt()
    return True


def _interrupt():
    global _interrupted, _stopping
    import _evo

    _interrupted = True
    _evo.interrupt_program()
    if not _stopping:
        _stopping = True
        _watch()


def _watch():
    """Sees to it that a program that catches the interrupt still stops."""
    global _watchdog, _tries
    from machine import Timer

    _tries = 0
    _watchdog = Timer(3)
    _watchdog.init(period=STOP_INTERVAL_MS, mode=Timer.PERIODIC, callback=_insist)


def _unwatch():
    global _watchdog
    if _watchdog is not None:
        _watchdog.deinit()
        _watchdog = None


def _insist(_):
    global _tries
    if not _running:
        _unwatch()
        return
    _tries += 1
    if _tries < STOP_TRIES:
        import _evo

        _evo.interrupt_program()
    else:
        _restart()


def _restart():
    """The last resort: a restart stops any program."""
    import machine
    import utime

    _unwatch()
    for step in (_stop_motors, _release_servos):
        try:
            step()
        except Exception as e:
            print("stopping the program:", e)
    _tell({"op": "PROGRAM_ENDED", "program": _name, "reason": "stopped", "restarting": True}, True)
    if _stop_asked:
        _tell({"op": "PROGRAM_STOPPED", "restarting": True}, True)
    utime.sleep_ms(100)  # let the messages leave
    machine.reset()


def _tell(message, now=False):
    """Sends ``message`` to the computer that is connected, if any."""
    manager = sys.modules.get("EvoDownloadManager")
    if manager is None:
        return
    try:
        manager.notify(message, now)
    except Exception as e:
        print("telling the computer:", e)


def _remove_tree(path):
    if os.stat(path)[0] & 0x4000:
        for name in os.listdir(path):
            _remove_tree(path + "/" + name)
        os.rmdir(path)
    else:
        os.remove(path)


def delete(root, name):
    """Deletes the program ``name`` and everything in its folder. Raises
    ValueError with NOT_FOUND or RUNNING."""
    global deletions, pending
    # Only a folder directly in ``root``: nothing else can be reached.
    if name in ("", ".", "..") or name not in os.listdir(root):
        raise ValueError("NOT_FOUND")
    path = root + "/" + name
    if not os.stat(path)[0] & 0x4000:
        raise ValueError("NOT_FOUND")
    if _running and name == _name:
        raise ValueError("RUNNING")
    if pending == name:
        pending = None
    # main.py first: if the rest is cut short, it is no longer in the menu.
    try:
        os.remove(path + "/main.py")
    except OSError:
        pass
    _remove_tree(path)
    deletions += 1


def running():
    return _running


def running_program():
    """The name of the running program, or None."""
    return _name if _running else None


def take_pending():
    global pending
    name, pending = pending, None
    return name


def run_after_restart(root, name):
    """For a download while the menu is stopped: the restarted menu runs it."""
    with open(root + _RUN_NEXT, "w") as f:
        f.write(name)


def take_run_after_restart(root):
    try:
        with open(root + _RUN_NEXT) as f:
            name = f.read()
        os.remove(root + _RUN_NEXT)  # first, so a crashing program cannot loop
    except OSError:
        return None
    return name


def take_interrupt():
    """True if the last KeyboardInterrupt came from a download, not from the user."""
    global _interrupted
    interrupted, _interrupted = _interrupted, False
    return interrupted


def run(path, root):
    """Runs the program at ``path``, then puts the board back in order.
    Returns False if a download or a computer stopped it."""
    global _running, _name, _interrupted, _stopping, _stop_asked
    project = path.rsplit("/", 1)[0]
    _interrupted = _stopping = _stop_asked = False
    # The sensors are the program's now, and live readings wait for the menu.
    if "EvoLive" in sys.modules:
        sys.modules["EvoLive"].pause()
    started = False
    reason, error = "finished", None
    try:
        if project not in sys.path:
            sys.path.insert(0, project)
        with open(path) as f:
            code = f.read()
        _name = project.rsplit("/", 1)[-1]
        _running = True
        try:
            if pending is not None:
                return False  # a newer download arrived just before the start
            started = True
            clear_input()
            _tell({"op": "PROGRAM_STARTED", "program": _name})
            exec(code, {"__name__": "__main__", "__file__": path})
        finally:
            _running = False
    except KeyboardInterrupt:
        reason = "stopped"
        if not take_interrupt():
            raise  # Ctrl-C over USB
    except SystemExit:
        pass
    except Exception as e:
        reason, error = "error", repr(e)
        sys.print_exception(e)  # the traceback, before PROGRAM_ENDED
        if not _stopping:
            raise  # while stopping there is no error screen
    finally:
        stopped, asked = _stopping, _stop_asked
        _stopping = _stop_asked = False
        _unwatch()
        clear_input()
        _clean_up(project, root, stopped)
        if started:
            ended = {"op": "PROGRAM_ENDED", "program": _name, "reason": reason}
            if stopped:
                ended["reason"] = "stopped"
            elif error is not None:
                ended["error"] = error[:200]
            _tell(ended)
            if asked:
                _tell({"op": "PROGRAM_STOPPED"})
    return not (stopped or reason == "stopped")


def _clean_up(project, root, stopped=False):
    """A program used to be followed by a restart. Undo what would be left over."""
    # Its own modules, so that a new download of them is the one imported.
    for name in list(sys.modules):
        if getattr(sys.modules[name], "__file__", "").startswith(root + "/"):
            del sys.modules[name]
    if project in sys.path:
        sys.path.remove(project)
    # Motors, then the background timers of the gyro and the lights. Servos
    # keep holding after a program that ends by itself, but not after a stop.
    steps = [_stop_motors, _stop_background, _reclaim_bluetooth]
    steps.insert(1, _release_servos if stopped else _forget_servos)
    for step in steps:
        try:
            try:
                step()
            except KeyboardInterrupt:  # an interrupt that came late
                step()
        except Exception as e:
            print("cleaning up after the program:", e)


def _release_servos():
    if "EvoServo" in sys.modules:
        sys.modules["EvoServo"].release_all()


def _forget_servos():
    if "EvoServo" in sys.modules:
        sys.modules["EvoServo"].forget_all()


def _stop_motors():
    if "evo._async" in sys.modules:
        sys.modules["evo._async"].reset()
    try:
        import _evo_v4
    except ImportError:
        return
    _evo_v4.stop_all()


def _stop_background():
    from machine import Timer

    Timer(2).deinit()
    if "evo.hubs" in sys.modules:
        sys.modules["evo.hubs"]._light.off()


def _reclaim_bluetooth():
    if "EvoGameController" in sys.modules and "EvoDownloadManager" in sys.modules:
        sys.modules["EvoDownloadManager"].reclaim()
