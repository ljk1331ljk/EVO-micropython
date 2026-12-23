"""What the program menu and Bluetooth downloads share, so that a download can
show up in the menu without restarting the board."""

import sys

menu_active = False  # a menu that stays running is up
downloads = 0  # goes up with every finished download; the menu watches it
_running = False  # a program started by the menu is running
_interrupted = False


def downloaded():
    """Called after a download. Stops the running program, if any."""
    global downloads, _interrupted
    downloads += 1
    if _running:
        import _evo

        _interrupted = True
        _evo.interrupt_program()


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
    try:
        if project not in sys.path:
            sys.path.insert(0, project)
        with open(path) as f:
            code = f.read()
        _running = True
        try:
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
