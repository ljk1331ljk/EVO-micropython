"""Small timing helpers for EVO programs."""

import time


def wait(ms):
    """Wait for ``ms`` milliseconds."""
    time.sleep_ms(int(ms))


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
