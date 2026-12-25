"""What the program menu and Bluetooth downloads share, so that a downloaded
program can be run without restarting the board."""

import os
import sys
import time

_RUN_NEXT = "/.evo_run_next"

pending = None  # the downloaded program that the menu has to run next
menu_active = False  # a menu that stays running is up
downloads = 0  # goes up with every finished download; the menu watches it
_running = False  # a program started by the menu is running
_interrupted = False


# How long the last start from the menu took, to track down a slow start.
pressed_at = 0
marks = []


def start_timing(poll_gap):
    global pressed_at
    pressed_at = time.ticks_ms()
    marks[:] = [("wait", poll_gap)]


def mark(step):
    if marks and step not in dict(marks):
        marks.append((step, time.ticks_diff(time.ticks_ms(), pressed_at)))


def downloaded(name):
    """Called when program ``name`` has arrived complete. Stops the running
    program, if any, and leaves the new one for the menu to run."""
    global downloads, pending, _interrupted
    pending = name
    downloads += 1
    stop_program()


def stop_program():
    """Stops the running program, if any. The menu stays."""
    global _interrupted
    if _running:
        import _evo

        _interrupted = True
        _evo.interrupt_program()


def running():
    return _running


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
    Returns False if a download stopped it."""
    global _running, _interrupted
    project = path.rsplit("/", 1)[0]
    _interrupted = False
    # The sensors are the program's now, and live readings wait for the menu.
    if "EvoLive" in sys.modules:
        sys.modules["EvoLive"].pause()
        mark("live readings paused")
    try:
        if project not in sys.path:
            sys.path.insert(0, project)
        with open(path) as f:
            code = f.read()
        mark("read")
        code = compile(code, path, "exec")
        mark("compiled")
        if marks:
            print("start ms:", ", ".join("{} {}".format(*m) for m in marks))
        _running = True
        try:
            if pending is not None:
                return False  # a newer download arrived just before the start
            exec(code, {"__name__": "__main__", "__file__": path})
        finally:
            _running = False
    except KeyboardInterrupt:
        if not take_interrupt():
            raise  # Ctrl-C over USB
        return False
    except SystemExit:
        pass
    finally:
        _clean_up(project, root)
    return True


def _clean_up(project, root):
    """A program used to be followed by a restart. Undo what would be left over."""
    # Its own modules, so that a new download of them is the one imported.
    for name in list(sys.modules):
        if getattr(sys.modules[name], "__file__", "").startswith(root + "/"):
            del sys.modules[name]
    if project in sys.path:
        sys.path.remove(project)
    # Motors, then the background timers of the gyro and the lights.
    steps = (_stop_motors, _stop_background, _reclaim_bluetooth)
    for step in steps:
        try:
            step()
        except Exception as e:
            print("cleaning up after the program:", e)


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
