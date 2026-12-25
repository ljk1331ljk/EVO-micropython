"""Multitasking, as in Pybricks: run_task(), multitask() and awaitable calls.

Outside run_task() every call blocks, as it always has. Inside it, the calls
that take time start at once and return something to ``await``. A new command
for a motor always wins: the move that had the motor is over for whoever was
awaiting it, and the motor is left to the new command.

This is its own small run loop, not asyncio: each round steps every task once.
"""

from time import sleep_ms, ticks_add, ticks_diff, ticks_ms

_running = False


def run_task(task=None):
    """Runs a task to the end and returns its result.
    Without a task, tells whether one is running."""
    global _running
    if task is None:
        return _running
    if _running:
        raise RuntimeError("Run loop already active.")
    _running = True
    try:
        try:
            while True:
                next(task)
                sleep_ms(1)
        except StopIteration as e:
            return e.value
        except BaseException:
            _close(task)
            raise
    finally:
        _running = False


def _close(task):
    close = getattr(task, "close", None)
    if close is not None:
        close()


class Awaitable:
    """Something to ``await``: a generator, and what to do if it is given up."""

    def __init__(self, steps, cancel=None):
        self._steps = steps
        self._cancel = cancel

    def __iter__(self):
        return self

    def __next__(self):
        if self._steps is None:
            raise StopIteration
        try:
            return next(self._steps)
        except StopIteration:
            self._steps = None
            raise
        except BaseException:
            self.close()
            raise

    def close(self):
        """Stops what was started. Does nothing once it has finished."""
        if self._steps is not None:
            self._steps = None
            if self._cancel is not None:
                self._cancel()


def perform(steps, cancel=None):
    """Returns ``steps`` to be awaited, or, outside run_task(), runs them now."""
    task = Awaitable(steps, cancel)
    if _running:
        return task
    try:
        while True:
            next(task)
            sleep_ms(1)
    except StopIteration as e:
        return e.value
    except BaseException:
        task.close()
        raise


def _finished(value):
    return value
    yield


def done(value=None):
    """For a call that has nothing left to do."""
    return Awaitable(_finished(value)) if _running else value


def _once(read):
    yield
    return read()


def reading(read):
    """A sensor reading, to be awaited inside run_task()."""
    return Awaitable(_once(read)) if _running else read()


class Multitask:
    def __init__(self, tasks, race):
        self._tasks = list(tasks)  # None once over
        self._results = [None] * len(tasks)
        self._needed = 1 if race and tasks else len(tasks)
        self._over = False

    def __iter__(self):
        return self

    def __next__(self):
        if self._over:
            raise StopIteration
        finished = 0
        try:
            for index, task in enumerate(self._tasks):
                if task is None:
                    finished += 1
                    continue
                try:
                    next(task)
                    continue
                except StopIteration as e:
                    self._results[index] = e.value
                    self._tasks[index] = None
                    finished += 1
                if finished >= self._needed:
                    break  # so that a race has one winner
        except BaseException:
            self.close()
            raise
        if finished < self._needed:
            return
        self.close()
        raise StopIteration(tuple(self._results))

    def close(self):
        """Cancels the tasks that have not finished."""
        self._over = True
        tasks, self._tasks = self._tasks, []
        for task in tasks:
            if task is not None:
                _close(task)


def multitask(*tasks, race=False):
    """Runs tasks together. Returns their results, in order. With ``race``, the
    first to finish wins and the others are cancelled: their result is None."""
    return Multitask(tasks, race)


def maybe_async(function):
    """Makes an ``async def`` work with and without run_task()."""

    def call(*args, **kwargs):
        task = function(*args, **kwargs)
        return task if _running else run_task(task)

    return call


# ---- ending things that nobody has to await

_later = []  # [when, function]
_timer = None


def later(ms, function):
    """Calls ``function`` in ``ms`` milliseconds, whatever the program is doing."""
    global _timer
    _later.append([ticks_add(ticks_ms(), int(ms)), function])
    if _timer is None:
        from machine import Timer

        _timer = Timer(0)
        _timer.init(period=10, mode=Timer.PERIODIC, callback=_tick)


def _tick(_=None):
    now = ticks_ms()
    for item in [i for i in _later if ticks_diff(i[0], now) <= 0]:
        _later.remove(item)
        item[1]()
    if not _later:
        _stop_timer()


def _stop_timer():
    global _timer
    if _timer is not None:
        _timer.deinit()
        _timer = None


def reset():
    """Forgets what a program that has ended left behind."""
    del _later[:]
    _stop_timer()


# ---- who has each motor

_owners = {}  # port -> Claim


class Claim:
    """The newest command for some motor ports. ``on_lost`` is called, once, when
    a later command takes one of them."""

    def __init__(self, ports, on_lost=None):
        self.ports = ports
        self._on_lost = on_lost
        lost = []
        for port in ports:
            old = _owners.get(port)
            _owners[port] = self
            if old is not None and old not in lost:
                lost.append(old)
        for old in lost:
            on_lost, old._on_lost = old._on_lost, None
            if on_lost is not None:
                on_lost(ports)

    def current(self):
        """False once another command has had any of the motors."""
        for port in self.ports:
            if _owners.get(port) is not self:
                return False
        return True
