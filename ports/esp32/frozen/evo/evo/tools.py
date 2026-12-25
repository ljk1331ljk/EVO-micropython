"""Small timing helpers for EVO programs."""

import time

from . import _async


def wait(ms):
    """Wait for ``ms`` milliseconds. Inside run_task(), ``await`` it."""
    ms = int(ms)
    if not _async.run_task():
        time.sleep_ms(ms)
        return None
    return _async.Awaitable(_until(time.ticks_add(time.ticks_ms(), ms), ms))


def _until(end, ms):
    if ms <= 0:
        yield  # once, so that a loop with wait(0) lets the other tasks run
        return
    while time.ticks_diff(end, time.ticks_ms()) > 0:
        yield


class StopWatch:
    """Measures time in milliseconds."""

    def __init__(self):
        self._start = time.ticks_ms()
        self._stopped = None

    def time(self):
        if self._stopped is not None:
            return self._stopped
        return time.ticks_diff(time.ticks_ms(), self._start)

    def pause(self):
        self._stopped = self.time()

    def resume(self):
        if self._stopped is not None:
            self._start = time.ticks_add(time.ticks_ms(), -self._stopped)
            self._stopped = None

    def reset(self):
        """Back to 0. Keeps running or stays paused."""
        self._start = time.ticks_ms()
        if self._stopped is not None:
            self._stopped = 0
