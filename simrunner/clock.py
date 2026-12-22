"""A clock and event loop that jump to the next timer when nothing is left to do.

Everything reads the same clock: asyncio timers, `time.time`, `datetime.now` and
`time.monotonic`. Integrations therefore need no patches of their own.

`SimClock.install` must run before Home Assistant is imported, because modules
that use `from time import monotonic` keep whichever function they first saw.
"""

from __future__ import annotations

import asyncio
import random
import selectors
import threading
import time
from datetime import datetime
from typing import Any

import time_machine

_MONOTONIC_START = 1000.0  # fixed, so rounding is the same in every run
_READING_TIME = 1e-6  # s
_MAX_WORKER_WAIT = 10.0  # real seconds
_MAX_LATENESS = 0.002  # s, how late a timer can fire


class SimClock:
    """Simulated wall and monotonic time, or real time from a chosen start."""

    def __init__(self, start: datetime, real_time: bool = False, timing_seed: int = 0) -> None:
        self.real_time = real_time
        self._wall_start = start.timestamp()
        self._elapsed = 0.0
        self._lateness = random.Random(timing_seed)
        self._travel = time_machine.travel(start, tick=real_time)
        self._coordinates: Any = None

    def install(self) -> None:
        self._coordinates = self._travel.start()
        if not self.real_time:
            time.monotonic = self.monotonic
            time.monotonic_ns = lambda: int(self.monotonic() * 1e9)

    def monotonic(self) -> float:
        # Two readings are never equal in reality, and some controllers treat a
        # zero time step as a fault. Worker threads are left out because the
        # timing of their readings varies between runs.
        if threading.current_thread() is threading.main_thread():
            self.advance(_READING_TIME)
        return self.loop_time()

    def loop_time(self) -> float:
        """Return the monotonic time without moving it."""
        return _MONOTONIC_START + self._elapsed

    def wait(self, seconds: float) -> None:
        """Move to a timer, slightly late as in reality.

        Timers that always fire exactly on time meet in ways that real ones do not.
        """
        self.advance(seconds + self._lateness.uniform(0, _MAX_LATENESS))

    def advance(self, seconds: float) -> None:
        self._elapsed += seconds
        self._coordinates.move_to(self._wall_start + self._elapsed)


class _JumpingSelector(selectors.DefaultSelector):
    """Advance the clock instead of waiting, unless a worker thread is busy."""

    def __init__(self, clock: SimClock) -> None:
        super().__init__()
        self._clock = clock
        self.busy_workers = 0

    def select(self, timeout: float | None = None) -> list:
        ready = super().select(0)
        if ready or (timeout is not None and timeout <= 0):
            return ready
        if self.busy_workers or timeout is None:
            # Threads run in real time, so hold simulated time until they finish.
            return super().select(1.0)
        self._clock.wait(timeout)
        return []


class SimEventLoop(asyncio.SelectorEventLoop):
    """Event loop driven by a SimClock."""

    def __init__(self, clock: SimClock) -> None:
        self._jumping = _JumpingSelector(clock)
        self._worker_reported = threading.Event()
        super().__init__(self._jumping)

    def run_in_executor(self, executor, func, *args):
        """Run a worker job to completion before anything else happens.

        Otherwise the order in which threads finish would vary between runs, and
        with it the order of entities and listeners. A job that calls back into
        the loop ends the wait early, so it cannot deadlock.
        """
        self._worker_reported.clear()
        job = (executor or self._default_executor).submit(func, *args)
        job.add_done_callback(lambda _job: self._worker_reported.set())
        self._worker_reported.wait(_MAX_WORKER_WAIT)
        future = asyncio.wrap_future(job, loop=self)
        self._jumping.busy_workers += 1
        future.add_done_callback(self._worker_done)
        return future

    def call_soon_threadsafe(self, callback, *args, context=None):
        handle = super().call_soon_threadsafe(callback, *args, context=context)
        self._worker_reported.set()
        return handle

    def _worker_done(self, _future) -> None:
        self._jumping.busy_workers -= 1


def create_loop(clock: SimClock) -> asyncio.AbstractEventLoop:
    """Return a loop configured for Home Assistant."""
    from homeassistant.runner import configure_event_loop  # noqa: PLC0415 - must follow the clock

    loop = asyncio.SelectorEventLoop() if clock.real_time else SimEventLoop(clock)
    configure_event_loop(loop)
    if not clock.real_time:
        loop.time = clock.loop_time
    return loop
