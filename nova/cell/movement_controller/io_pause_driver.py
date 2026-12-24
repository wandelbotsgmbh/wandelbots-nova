"""Drive a movement to its end through controller-side IO pauses.

Shared by the one-shot movement controller (:func:`move_forward`, one motion group) and
:meth:`TrajectoryExecutor.execute` (several groups through the start barrier). Both own a
cursor-like object whose ``forward()`` starts or resumes the movement and whose ``pause()``
stops it on path; the driver only needs those as callables, plus the IO waits from
:class:`nova.cell.io_condition.IOConditionWatcher`.

What the driver does, per stop of the movement:

- **finished** (the operation resolved without an IO pause): return.
- **IO pause** (the controller paused on ``pause_on_io``): wait for the release, start
  again. Without a release waiter (``resume_on_io_release=False``) the pause is a stop
  condition: stop and return.
- **signal source lost** (the bus-IO service went away, so the controller stopped
  evaluating the condition and keeps moving): pause the robot from the SDK, then handle
  it like an IO pause; without a release waiter raise
  :class:`~nova.cell.io_condition.IOConditionUnavailable`, since a stop condition can no
  longer be watched.
- **condition holds again after a resume**: the controller accepts a start received while
  the condition holds but leaves the robot paused at the same location, which looks
  exactly like the pause before it, so the operation may never resolve. Waiting for the
  release and starting again covers that and the ordinary second pause alike.
- **resume not taken up** (the cursor saw nothing but the old IO pause for
  :attr:`ExecutionPolicy.resume_detect_s` after a resume start although the condition
  no longer holds): start once more, but never later than
  :attr:`ExecutionPolicy.resume_window_s` after the release edge — a robot that sets
  off long after the operator released the signal would surprise them. After that,
  pause the robot from the SDK (so the controller cannot take the given-up start up
  late, untracked) and wait for a new edge (the signal pausing and releasing again).
  In strict mode, raise :class:`~nova.exceptions.ResumeNotTakenUp`.
- **a watcher failed** (e.g. the NATS subscription for the bus-loss guard): pause the
  robot and raise the error at once, instead of moving on unguarded.
- **the SDK's own pause failed** (it raised, or the robot did not settle within
  ``_PAUSE_SETTLE_TIMEOUT_SECS``): log an error and raise
  :class:`~nova.cell.io_condition.IOConditionUnavailable` at once. Nothing guards
  the robot then, so the execution must not go on waiting for the signal.
"""

import asyncio
import logging
import time
from collections.abc import Awaitable, Callable
from enum import Enum
from typing import Generic, TypeVar

from nova.cell.io_condition import IOConditionUnavailable
from nova.cell.movement_controller.policy import ExecutionPolicy, default_execution_policy
from nova.exceptions import ResumeNotTakenUp

logger = logging.getLogger(__name__)

R = TypeVar("R")

# Upper bound for the pause the driver sends itself to settle. The controller starts
# the on-path ramp as soon as it receives the request; measured on a virtual KUKA at
# 250 mm/s: standstill 0.15 s after the request. A real arm braking from full speed
# takes longer, but a robot still moving after this bound did not take the pause up.
_PAUSE_SETTLE_TIMEOUT_SECS = 2.0


class _Stop(Enum):
    FINISHED = "finished"
    IO_PAUSE = "IO condition"
    SIGNAL_LOST = "signal source lost"
    NOT_TAKEN_UP = "resume not taken up"


class IOPauseDriver(Generic[R]):
    """Run one movement to its end through IO pauses; see the module docstring.

    Args:
        operation: The movement already started (the first ``forward()``).
        start: Starts the movement again from where it stands; returns its operation.
        pause: Pauses the movement on path; returns the pause's operation, or None when
            nothing is moving.
        paused_on_io: Whether a resolved operation stopped on the IO condition.
        location: The current trajectory location, for logging.
        wait_for_release: Returns once the condition no longer holds; None makes the
            condition a stop condition.
        wait_for_hold: Returns once the condition holds; watched after every resume.
        wait_for_signal_loss: Returns once the condition's source is gone; watched while
            the robot moves.
        resume_not_taken_up: Whether a resolved operation was a resume the controller
            did not take up.
        policy: Supplies ``strict`` and ``resume_window_s``; the process-wide default
            when None.
        clock: The monotonic clock the resume window is measured with.
    """

    def __init__(
        self,
        operation: Awaitable[R],
        *,
        start: Callable[[], Awaitable[R]],
        pause: Callable[[], Awaitable[object] | None],
        paused_on_io: Callable[[R], bool],
        location: Callable[[], float],
        wait_for_release: Callable[[], Awaitable[None]] | None,
        wait_for_hold: Callable[[], Awaitable[None]] | None = None,
        wait_for_signal_loss: Callable[[], Awaitable[None]] | None = None,
        resume_not_taken_up: Callable[[R], bool] = lambda _: False,
        policy: ExecutionPolicy | None = None,
        clock: Callable[[], float] = time.monotonic,
    ):
        self._operation = asyncio.ensure_future(operation)
        self._start = start
        self._pause = pause
        self._paused_on_io = paused_on_io
        self._location = location
        self._wait_for_release = wait_for_release
        self._wait_for_hold = wait_for_hold
        self._wait_for_signal_loss = wait_for_signal_loss
        self._resume_not_taken_up = resume_not_taken_up
        self._policy = policy if policy is not None else default_execution_policy()
        self._clock = clock

    async def run(self) -> bool:
        """Drive until the movement finished or stopped for good.

        Returns:
            False when it stopped on the IO condition without resuming (a stop
            condition), True otherwise — including an operation that ended with an
            error or was cancelled, which its owner reports.

        Raises:
            IOConditionUnavailable: The signal source went away under a stop condition,
                or a watcher could not observe it; the robot was paused first. Also
                when the SDK's own pause failed, so the robot may still be moving.
            ResumeNotTakenUp: The controller ignored a resume and the policy is strict,
                or no new signal edge can be observed.
        """
        operation = self._operation
        resumed = False
        # The release edge the current resume answers, and whether it was retried.
        edge_at: float | None = None
        retried = False
        while True:
            stop = await self._next_stop(operation, watch_hold=resumed)
            if stop is _Stop.FINISHED:
                return True
            if stop is _Stop.NOT_TAKEN_UP:
                if self._retry_resume(edge_at, retried):
                    retried = True
                    operation = asyncio.ensure_future(self._start())
                    continue
                assert self._wait_for_hold is not None  # else _retry_resume raised
                # Pause before waiting for the new edge: the controller may still take
                # the given-up start up late, and nothing would track that movement.
                # A pause clears the start on the controller in every state, so the
                # robot stands until the operator's new edge starts it again.
                await self._pause_and_settle(
                    because="the controller did not take up the resume and its start must "
                    "not be taken up late"
                )
                await self._wait_for_hold()
                stop = _Stop.IO_PAUSE
            if self._wait_for_release is None:
                if stop is _Stop.SIGNAL_LOST:
                    raise IOConditionUnavailable(
                        f"The pause signal's source went away; the robot was paused at "
                        f"location {self._location()} because the stop condition can no "
                        f"longer be watched"
                    )
                logger.info("Movement stopped on the IO condition at location %s", self._location())
                return False
            logger.info(
                "Movement paused (%s) at location %s — waiting for the signal to allow motion",
                stop.value,
                self._location(),
            )
            await self._wait_for_release()
            edge_at = self._clock()
            retried = False
            logger.info("Pause signal cleared — resuming movement")
            # The start re-carries pause_on_io and the IO overlay, so the pause is
            # re-armed and remaining path outputs stay attached.
            operation = asyncio.ensure_future(self._start())
            resumed = True

    async def _next_stop(self, operation: asyncio.Future[R], *, watch_hold: bool) -> _Stop:
        watchers: dict[_Stop, asyncio.Task[None]] = {}
        if self._wait_for_signal_loss is not None:
            watchers[_Stop.SIGNAL_LOST] = asyncio.create_task(
                _call(self._wait_for_signal_loss), name="io-pause-signal-guard"
            )
        if watch_hold and self._wait_for_hold is not None:
            watchers[_Stop.IO_PAUSE] = asyncio.create_task(
                _call(self._wait_for_hold), name="io-pause-hold-watch"
            )
        try:
            done, _ = await asyncio.wait(
                [operation, *watchers.values()], return_when=asyncio.FIRST_COMPLETED
            )
        finally:
            for task in watchers.values():
                task.cancel()
            # return_exceptions: a watcher's own error is read below; only the
            # cancellation of this task itself propagates from here.
            await asyncio.gather(*watchers.values(), return_exceptions=True)

        if operation in done:
            if operation.cancelled():
                return _Stop.FINISHED  # detached or torn down by its owner
            error = operation.exception()
            if error is not None:
                logger.debug(f"Movement operation ended with an error: {error!r}")
                return _Stop.FINISHED  # the owner surfaces it
            result = operation.result()
            if self._resume_not_taken_up(result):
                hold = watchers.get(_Stop.IO_PAUSE)
                if hold is not None and hold in done and hold.exception() is None:
                    # Not ignored: the condition came back before the robot moved.
                    return _Stop.IO_PAUSE
                return _Stop.NOT_TAKEN_UP
            return _Stop.IO_PAUSE if self._paused_on_io(result) else _Stop.FINISHED

        # A watcher fired while the operation is still open. The next start or pause
        # supersedes it; nobody awaits it any more.
        _retire(operation)
        for stop, task in watchers.items():
            if task not in done:
                continue
            error = task.exception()
            if error is not None:
                logger.error(f"Cannot watch the pause signal, pausing the movement: {error!r}")
                await self._pause_and_settle()
                raise error
            if stop is _Stop.SIGNAL_LOST:
                logger.warning("Pause signal source lost — pausing the movement from the SDK")
                await self._pause_and_settle()
            return stop
        raise AssertionError("asyncio.wait returned without a completed awaitable")

    def _retry_resume(self, edge_at: float | None, retried: bool) -> bool:
        """Decide on a resume the controller did not take up.

        Returns:
            True to send one more start; False to wait for a new edge.

        Raises:
            ResumeNotTakenUp: In strict mode, or when no new edge can be observed.
        """
        location = self._location()
        if self._policy.strict:
            raise ResumeNotTakenUp(
                f"the controller did not take up the resume at location {location} although "
                "the pause signal allows motion"
            )
        elapsed = self._clock() - edge_at if edge_at is not None else float("inf")
        if not retried and elapsed < self._policy.resume_window_s:
            logger.warning(
                "Resume at location %s not taken up although the signal allows motion — "
                "sending the start once more (%.0f ms after the signal was released)",
                location,
                elapsed * 1000,
            )
            return True
        if self._wait_for_hold is None:
            raise ResumeNotTakenUp(
                f"the controller did not take up the resume at location {location} within "
                f"{self._policy.resume_window_s:.1f} s of the signal release, and a new signal "
                "edge cannot be observed"
            )
        logger.warning(
            "Resume at location %s not taken up within %.1f s of the signal release — "
            "set the signal to pause and release it again to continue",
            location,
            self._policy.resume_window_s,
        )
        return False

    async def _pause_and_settle(
        self, because: str = "the pause signal can no longer be watched"
    ) -> None:
        """Pause the robot from the SDK and wait until it stands.

        Args:
            because: Why the SDK pauses, for the error when the pause fails.

        Raises:
            IOConditionUnavailable: The pause failed or did not settle in time. The
                controller is not evaluating the condition (or the SDK cannot watch
                it, or must keep a given-up start from being taken up), so nothing
                guards the robot; the execution must end now.
        """
        try:
            pause = self._pause()
            if pause is None:
                return  # nothing is moving
            await asyncio.wait_for(pause, _PAUSE_SETTLE_TIMEOUT_SECS)
        except Exception as error:
            if isinstance(error, TimeoutError):
                reason = f"the robot did not stop within {_PAUSE_SETTLE_TIMEOUT_SECS:.0f} s"
            else:
                reason = f"the pause failed: {error!r}"
            logger.error(
                "Could not pause the movement from the SDK at location %s (%s); the robot "
                "may still be moving and nothing watches the pause signal — ending the "
                "execution",
                self._location(),
                reason,
            )
            raise IOConditionUnavailable(
                f"The SDK had to pause the robot because {because}, but {reason}; the "
                f"robot may still be moving at location {self._location()}"
            ) from error


async def _call(wait: Callable[[], Awaitable[None]]) -> None:
    await wait()


def _retire(operation: asyncio.Future) -> None:
    """Retrieve a superseded operation's outcome so asyncio does not log it as lost."""

    def consume(future: asyncio.Future) -> None:
        if not future.cancelled():
            future.exception()

    operation.add_done_callback(consume)
