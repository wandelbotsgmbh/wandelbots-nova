"""Executing a planned command routine on the controller (ADR 004).

A :class:`CommandRoutineCursor` holds one planned routine on one motion group. It speaks
NOVA's ``executeTrajectory`` protocol through :meth:`CommandRoutineCursor.cntrl` and reads the
robot's progress from the motion group's state stream, with the same state machine as
:class:`~nova.cell.movement_controller.trajectory_cursor.TrajectoryCursor`.

It moves the robot forward from stop to stop. At a stop the robot stands and the cursor runs
that stop's commands in the routine's order. Every other output travels with a start, and the
controller writes it as the robot passes. A ``pause_on_io`` holds the robot from its location
on while its condition is true: the cursor watches the condition, pauses the robot on its path
and starts it again.
"""

from __future__ import annotations

import asyncio
import contextlib
import logging
import math
import time
from bisect import bisect_left
from collections.abc import AsyncIterator, Awaitable, Callable, Coroutine, Iterable, Sequence
from dataclasses import dataclass
from enum import Enum, auto
from typing import TYPE_CHECKING, Protocol

from nova import api
from nova.cell.movement_controller.policy import ExecutionPolicy, default_execution_policy
from nova.cell.movement_controller.trajectory_cursor import (
    Intent,
    MotionGroupStateSource,
    OperationHandler,
    OperationType,
    _rejection,
    _resolve_state_stream,
    init_movement_gen,
)
from nova.cell.movement_controller.trajectory_state_machine import TrajectoryExecutionMachine
from nova.command_routines.planned import (
    PlannedCommand,
    PlannedCommandRoutine,
    PlannedPauseOnIO,
    Stop,
)
from nova.exceptions import ErrorDuringMovement, UnexpectedTrajectoryState
from nova.types import ExecuteTrajectoryRequestStream, ExecuteTrajectoryResponseStream

if TYPE_CHECKING:
    from nova.cell.motion_group import MotionGroup

logger = logging.getLogger(__name__)

AT_LOCATION = 1e-3
"""The robot is at a location when the controller reports it this close."""
ARRIVAL_JOINT_TOLERANCE = 2e-3
"""How close the robot must stand to the target's joints when the controller does not report
the trajectory at standstill [rad, or mm for a linear axis]."""
MIN_RUN_MARGIN = 1.0
"""Without a report of the motion running, a robot standing at the target's joints counts as
arrived once the motion's planned duration and this margin [s] have passed (a motion that ends
where it started)."""
ARRIVAL_DEADLINE_FACTOR = 8.0
ARRIVAL_DEADLINE_MARGIN = 60.0
"""A motion not seen to arrive within the factor times its planned duration plus the margin [s]
fails, so a travel never waits forever on a report that does not come."""
PAUSE_TIMEOUT = 2.0
"""How long the robot may take to stand after a pause of the cursor's own [s]: for a
``pause_on_io``, and before a stop closes the connection. An accepted pause stops it in well
under a second, and closing the connection brakes on the same ramp."""
_STREAM_STARTUP_TIMEOUT = 5.0
_CLOSE_TIMEOUT = 10.0


class MotionInterrupted(ErrorDuringMovement):
    """The robot stopped before it reached the target, and nobody paused it."""


class ArrivalNotSeen(ErrorDuringMovement):
    """The controller's state did not show the robot at its target within the motion's deadline."""


class PauseFailed(ErrorDuringMovement):
    """The robot did not stop for a ``pause_on_io`` in time. The session is over."""


class CommandFailed(Exception):
    """A command at a stop failed. The session goes on: the next ``forward`` runs it again.

    Attributes:
        index: The command's index in the routine's ``commands``.
    """

    def __init__(self, index: int, message: str):
        super().__init__(message)
        self.index = index


class CommandRoutineIO(Protocol):
    """The inputs and outputs a cursor reads and writes."""

    async def write(self, command: api.models.SetIOCommand) -> None:
        """Write the output of ``command``."""
        ...

    async def wait_until(self, condition: api.models.IOExpression, timeout: float | None) -> None:
        """Return once ``condition`` is true; raise when ``timeout`` [s] passes first."""
        ...

    async def holds(self, condition: api.models.IOExpression) -> bool:
        """Whether ``condition`` is true now."""
        ...


class TravelOutcome(Enum):
    ARRIVED = auto()
    """The robot stands at the target, and the commands there have run."""
    PAUSED = auto()
    """A pause stopped the travel; the robot stands at ``location``."""
    AT_IO = auto()
    """A backward travel brought the robot to the location of a ``set_io`` or ``wait_for_io``
    and ended there, at its target or before it. ``pending`` names the commands."""


@dataclass(frozen=True)
class Travel:
    """How a travel ended."""

    outcome: TravelOutcome
    location: float
    pending: tuple[PlannedCommand, ...] = ()
    """With ``AT_IO``: the ``set_io`` and ``wait_for_io`` commands at ``location``, in the
    routine's order. Nothing was done about them; the next ``forward`` runs them again."""


@dataclass(frozen=True)
class CommandStarted:
    """The cursor begins to run a command at a stop."""

    index: int
    location: float


@dataclass(frozen=True)
class CommandPassed:
    """The robot passed a command it does not stop for; ``location`` is where it was reported."""

    index: int
    location: float


@dataclass(frozen=True)
class HeldOnIO:
    """The robot stands at ``location`` because the condition of a ``pause_on_io`` is true."""

    index: int
    location: float


@dataclass(frozen=True)
class ReleasedFromIO:
    """The condition that held the robot is no longer true."""

    index: int
    location: float


@dataclass(frozen=True)
class MarkerReached:
    """The robot reached the marker ``name`` going forward: it passed it, or stands at it.

    It follows the :class:`CommandPassed` or :class:`CommandStarted` of the same command.
    """

    index: int
    location: float
    name: str


CommandRoutineEvent = CommandStarted | CommandPassed | MarkerReached | HeldOnIO | ReleasedFromIO


class OutputMode(Enum):
    """Where the ``set_io`` and ``marker`` commands are carried out that the robot could pass."""

    IN_PASSING = auto()
    """The robot does not stop for them: the controller writes an output with the movement."""
    AT_STANDSTILL = auto()
    """The robot stops at the location of each, and the cursor carries the command out there."""


@dataclass
class _Arrival:
    """What the motion in progress is judged by when the controller does not report it."""

    target: float
    target_joints: list[float]
    leaves_target: bool
    has_run_by: float
    running: bool = False
    by_joints: bool = False


class CommandRoutineCursor:
    """One planned command routine on one motion group, driven forward from stop to stop.

    Nothing moves until :meth:`forward`. :meth:`pause` stops the robot on its path,
    :meth:`stop` ends the session. ``events`` holds every :class:`CommandStarted`,
    :class:`CommandPassed`, :class:`HeldOnIO` and :class:`ReleasedFromIO`, in order and without
    loss.
    """

    def __init__(
        self,
        planned: PlannedCommandRoutine,
        *,
        trajectory_id: str,
        motion_group_state_stream: MotionGroupStateSource,
        io: CommandRoutineIO,
        policy: ExecutionPolicy | None = None,
        prismatic_joints: Sequence[bool] | None = None,
        clock: Callable[[], float] = time.monotonic,
        output_mode: OutputMode = OutputMode.IN_PASSING,
    ) -> None:
        """
        Args:
            planned: The routine to execute.
            trajectory_id: The id under which the controller holds the trajectory of the
                routine's leg.
            motion_group_state_stream: The motion group's states, or a factory of them.
            io: Where the commands at a stop read and write.
            policy: How strictly the state stream is read.
            prismatic_joints: Per joint, whether it is prismatic; see
                :class:`~nova.cell.movement_controller.trajectory_cursor.TrajectoryCursor`.
            clock: A monotonic clock.
            output_mode: Where the outputs and markers of ``planned.passing`` are carried out.
        """
        if len(planned.legs) != 1:
            raise NotImplementedError(
                f"A CommandRoutineCursor executes one leg; the routine has {len(planned.legs)}"
            )
        self._planned = planned
        self._stops = planned.stops
        self._set_outputs = planned.set_outputs
        self._passing = planned.passing
        if output_mode is OutputMode.AT_STANDSTILL:
            self._stops = _stops_with(planned.stops, planned.passing)
            self._set_outputs = []
            self._passing = []
        self._trajectory = planned.legs[0].joint_trajectory
        self._trajectory_id = trajectory_id
        self._states: AsyncIterator[api.models.MotionGroupState] = _resolve_state_stream(
            motion_group_state_stream
        )
        self._io = io
        self._clock = clock
        policy = policy if policy is not None else default_execution_policy()
        self._machine = TrajectoryExecutionMachine(
            policy.standstill,
            strict=policy.strict,
            trajectory=trajectory_id,
            prismatic_joints=prismatic_joints,
        )
        self._operations = OperationHandler()

        loop = asyncio.get_running_loop()
        self._initialized: asyncio.Future[None] = loop.create_future()
        self._observing = asyncio.Event()
        self._intent: Intent | None = None
        self._intent_event = asyncio.Event()
        self._closing = asyncio.Event()
        self._failure: Exception | None = None

        self._location = self._trajectory.locations[0]
        self._change: asyncio.Future[None] = loop.create_future()
        self._passed = self._location + AT_LOCATION
        self._last_frame: api.models.MotionGroupState | None = None
        self._arrival: _Arrival | None = None

        self._travel: asyncio.Future[None] | None = None
        self._pausing = False
        self._holding = False
        """The cursor pauses the motion in progress for a ``pause_on_io``."""
        self._interrupted = asyncio.Event()
        self._start_sent = False
        self._backward_motion = False
        """The motion in progress, or the last one, went backward."""
        self._speed: int | None = None
        self._speed_changed = False
        self._outputs_done_to: float | None = None
        """Up to where the controller has written the outputs on the path; ``None`` before any."""
        self._commands_done = 0
        """How many of the commands due where the robot stands have run."""
        self._came_backward = False
        """The robot came to where it stands going backward: what it passes there is due."""
        self._io_points = sorted(
            (
                command
                for command in [
                    *(command for stop in planned.stops for command in stop.commands),
                    *planned.passing,
                ]
                if isinstance(
                    command.command, api.models.SetIOCommand | api.models.WaitForIOCommand
                )
            ),
            key=lambda command: (command.location, command.index),
        )

        self.events: asyncio.Queue[CommandRoutineEvent] = asyncio.Queue()

    # -- What a caller sees ------------------------------------------------------------------

    @property
    def location(self) -> float:
        """Where the robot is on the trajectory, as the controller last reported it."""
        return self._location

    @property
    def start_location(self) -> float:
        return self._trajectory.locations[0]

    @property
    def end_location(self) -> float:
        return self._trajectory.locations[-1]

    @property
    def speed(self) -> int | None:
        """The speed set with :meth:`set_speed` in percent; ``None`` for the planned speed."""
        return self._speed

    async def initialized(self) -> None:
        """Return once the controller holds the trajectory at its start and reports its state.

        Raises:
            InitMovementFailed: The controller refused, e.g. the robot is not at the start.
        """
        await asyncio.shield(self._initialized)

    async def progressed(self) -> float:
        """Return the robot's location once it has changed; any number of callers may wait."""
        await asyncio.shield(self._change)
        return self._location

    async def reached(self, location: float) -> None:
        """Return once the robot has reached ``location``."""
        while self._location < location - AT_LOCATION:
            await self.progressed()

    # -- Operations --------------------------------------------------------------------------

    async def forward(self, to: float | None = None) -> Travel:
        """Move the robot forward to ``to`` (the end without it) and run every command on the way.

        The robot stops at each stop on the way and at ``to``; the commands there run before
        the travel goes on or returns.

        Raises:
            CommandFailed: A command at a stop failed. The robot stands there.
            MotionInterrupted: The robot stopped before its target without a pause.
            ArrivalNotSeen: The robot was not seen at its target within the motion's deadline.
            PauseFailed: The robot did not stop for a ``pause_on_io``. The session is over.
            ErrorDuringMovement: The controller reported an error, or the session is closed.
        """
        target = self.end_location if to is None else to
        if not self._location - AT_LOCATION <= target <= self.end_location + AT_LOCATION:
            raise ValueError(
                f"Location {target} is not ahead of the robot at {self._location:.3f} "
                f"on a trajectory that ends at {self.end_location}"
            )
        return await self._travelling(lambda: self._forward(target))

    async def backward(self, to: float | None = None) -> Travel:
        """Move the robot backward to ``to`` (the start without it). Only the robot moves.

        No output is set, no wait is honoured and no command is reported. A ``pause_on_io``
        still holds the robot while it is behind the command's location. The next ``forward``
        carries the outputs ahead of the robot again and runs the commands again, also those
        at the location the robot came back to.

        The travel ends at the first location of a ``set_io`` or ``wait_for_io`` behind the
        robot, and names the commands there: outcome ``AT_IO``, also when that location is the
        target or a pause stopped the robot there. What is done about them is the caller's
        decision. A backward travel that starts at such a location passes it.

        Raises:
            MotionInterrupted: The robot stopped before its target without a pause.
            ArrivalNotSeen: The robot was not seen at its target within the motion's deadline.
            PauseFailed: The robot did not stop for a ``pause_on_io``. The session is over.
            ErrorDuringMovement: The controller reported an error, or the session is closed.
        """
        target = self.start_location if to is None else to
        if not self.start_location - AT_LOCATION <= target <= self._location + AT_LOCATION:
            raise ValueError(
                f"Location {target} is not behind the robot at {self._location:.3f} "
                f"on a trajectory that starts at {self.start_location}"
            )
        return await self._travelling(lambda: self._backward(target))

    async def step(self, backward: bool = False) -> Travel:
        """Move the robot to the next whole location: the end of the motion it is in or at the
        start of, or backward to the start of that motion.

        A step forward is a :meth:`forward` to there, a step backward a :meth:`backward`.

        Raises:
            ValueError: The robot stands at the end (the start, going backward).
        """
        if backward:
            target = max(float(math.ceil(self._location - AT_LOCATION) - 1), self.start_location)
            if self._location <= self.start_location + AT_LOCATION:
                raise ValueError("The robot stands at the start of the trajectory")
            return await self.backward(to=target)
        target = min(float(math.floor(self._location + AT_LOCATION) + 1), self.end_location)
        if self._location >= self.end_location - AT_LOCATION:
            raise ValueError("The robot stands at the end of the trajectory")
        return await self.forward(to=target)

    async def run_to(self, location: float) -> Travel:
        """Move the robot along the trajectory to ``location``; nothing is skipped.

        Ahead of the robot this is a :meth:`forward` to there, behind it a :meth:`backward`.
        Where the robot stands, nothing moves and no command runs.

        Raises:
            ValueError: ``location`` is not on the trajectory.
        """
        if not self.start_location - AT_LOCATION <= location <= self.end_location + AT_LOCATION:
            raise ValueError(
                f"Location {location} is not on a trajectory from {self.start_location} "
                f"to {self.end_location}"
            )
        if abs(location - self._location) <= AT_LOCATION:
            self._raise_if_failed()
            await self.initialized()
            return Travel(TravelOutcome.ARRIVED, self._location)
        if location > self._location:
            return await self.forward(to=location)
        return await self.backward(to=location)

    async def _travelling(self, travel: Callable[[], Awaitable[Travel]]) -> Travel:
        if self._travel is not None:
            raise RuntimeError("The cursor is already travelling")
        self._raise_if_failed()
        await self.initialized()
        self._travel = asyncio.get_running_loop().create_future()
        self._pausing = False
        self._interrupted.clear()
        try:
            return await travel()
        finally:
            self._travel.set_result(None)
            self._travel = None

    async def pause(self) -> None:
        """Bring the robot to a controlled stop on its path; the travel in progress returns paused.

        Returns once the robot stands. A wait the travel was in ends and is repeated by the next
        ``forward``. Without a travel in progress nothing happens.
        """
        travel = self._travel
        if travel is None:
            return
        self._pausing = True
        self._interrupted.set()
        self._pause_motion()
        await asyncio.shield(travel)

    def _pause_motion(self) -> None:
        if not self._operations.in_progress():
            return
        if self._start_sent:
            self._machine.request_pause()
            self._set_intent(Intent(operation_type=OperationType.PAUSE))
        else:
            # The start has not gone out: take it back, nothing has moved.
            self._intent = None
            self._intent_event.clear()
            self._operations.complete(final_location=self._location)

    def set_speed(self, percent: int) -> None:
        """Move at ``percent`` of the planned speed from now on, also in a motion in progress.

        Only motion is scaled, not the waits at a stop.
        """
        if not 1 <= percent <= 100:
            raise ValueError(f"A speed is between 1 and 100 percent, not {percent}")
        self._speed = percent
        self._speed_changed = True
        self._intent_event.set()

    async def stop(self, standstill_timeout: float = PAUSE_TIMEOUT) -> None:
        """End the session: pause the robot, wait until it stands, then end the request stream.

        The stream also ends when the robot is not seen standing within ``standstill_timeout``;
        closing the connection then stops the robot at once.
        """
        with contextlib.suppress(TimeoutError):
            await asyncio.wait_for(self.pause(), standstill_timeout)
        self._closing.set()
        self._intent_event.set()

    # -- Travel ------------------------------------------------------------------------------

    async def _forward(self, target: float) -> Travel:
        while True:
            if not await self._run_commands(self._due_here()):
                return Travel(TravelOutcome.PAUSED, self._location)
            if self._location >= target - AT_LOCATION:
                return Travel(TravelOutcome.ARRIVED, self._location)
            ahead = [
                stop.location
                for stop in self._stops
                if self._location + AT_LOCATION < stop.location < target
            ]
            if not await self._move_to(min(ahead, default=target)):
                return Travel(TravelOutcome.PAUSED, self._location)

    async def _backward(self, target: float) -> Travel:
        start = self._location
        if start <= target + AT_LOCATION:
            return Travel(TravelOutcome.ARRIVED, start)
        behind = [
            point.location
            for point in self._io_points
            if target + AT_LOCATION < point.location < start - AT_LOCATION
        ]
        arrived = await self._move_to(max(behind, default=target), backward=True)
        pending = tuple(
            point
            for point in self._io_points
            if self._location < start - AT_LOCATION
            and abs(point.location - self._location) <= AT_LOCATION
        )
        if pending:
            return Travel(TravelOutcome.AT_IO, self._location, pending)
        outcome = TravelOutcome.ARRIVED if arrived else TravelOutcome.PAUSED
        return Travel(outcome, self._location)

    def _due_here(self) -> list[PlannedCommand]:
        """The commands that run where the robot stands, in the routine's order.

        Those of a stop here, and for a robot that came backward also what it otherwise
        passes here: the controller does not write an output at the location a start begins.
        """
        due = [
            command
            for stop in self._stops
            if abs(stop.location - self._location) <= AT_LOCATION
            for command in stop.commands
        ]
        if self._came_backward:
            due += [
                command
                for command in self._passing
                if abs(command.location - self._location) <= AT_LOCATION
            ]
        return sorted(due, key=lambda command: command.index)

    async def _run_commands(self, due: list[PlannedCommand]) -> bool:
        """Run the commands of ``due`` that have not run; ``False`` when a pause ended a wait."""
        for planned in due[self._commands_done :]:
            if self._pausing:
                return False
            self.events.put_nowait(CommandStarted(planned.index, self._location))
            self._report_marker(planned)
            try:
                finished = await self._run_command(planned.command)
            except Exception as error:
                raise CommandFailed(
                    planned.index, f"Command {planned.index} ({planned.command.type}): {error}"
                ) from error
            if not finished:
                return False
            self._commands_done += 1
        return True

    def _report_marker(self, planned: PlannedCommand) -> None:
        if isinstance(planned.command, api.models.MarkerCommand):
            self.events.put_nowait(
                MarkerReached(planned.index, self._location, planned.command.name)
            )

    async def _run_command(self, command: object) -> bool:
        """Run one command at a stop; ``False`` when a pause ended its wait."""
        if isinstance(command, api.models.SetIOCommand):
            await self._io.write(command)
            return True
        if isinstance(command, api.models.WaitForTimeCommand):
            waiting = asyncio.ensure_future(asyncio.sleep(command.duration_ms / 1000))
        elif isinstance(command, api.models.WaitForIOCommand):
            timeout = None if command.timeout_ms is None else command.timeout_ms / 1000
            waiting = asyncio.ensure_future(self._io.wait_until(command.condition, timeout))
        else:
            # A marker has no effect, and a pause_on_io applies to motion only.
            return True
        interrupted = asyncio.ensure_future(self._interrupted.wait())
        try:
            await asyncio.wait({waiting, interrupted}, return_when=asyncio.FIRST_COMPLETED)
            if waiting.done():
                waiting.result()
                return True
            return False
        finally:
            for task in (waiting, interrupted):
                task.cancel()
            await asyncio.gather(waiting, interrupted, return_exceptions=True)

    async def _move_to(self, target: float, backward: bool = False) -> bool:
        """Move the robot to ``target``; ``False`` when a pause stopped it before.

        A ``pause_on_io`` applies while the robot is at or behind its location. While its
        condition is true the robot stands: it is paused on its path, or not started.
        """
        while True:
            held = await self._held_here()
            if held is None:
                moving = asyncio.ensure_future(self._move_once(target, backward))
                watching = asyncio.ensure_future(
                    self._first_to_hold_backward() if backward else self._first_to_hold(target)
                )
                try:
                    await asyncio.wait({moving, watching}, return_when=asyncio.FIRST_COMPLETED)
                    if not watching.done():
                        return moving.result()
                    self._holding = True
                    self._pause_motion()
                    await asyncio.wait({moving}, timeout=PAUSE_TIMEOUT)
                    if not moving.done():
                        # A robot that does not stop must not wait for the signal: ending the
                        # session closes the connection, which stops it.
                        self._fail(
                            PauseFailed(
                                f"The robot did not stop for a pause_on_io within "
                                f"{PAUSE_TIMEOUT:.0f} s (last seen at "
                                f"{self._location:.3f})"
                            )
                        )
                    if await moving:
                        return True  # it arrived while the pause was on its way
                    held = watching.result()
                finally:
                    self._holding = False
                    for task in (moving, watching):
                        task.cancel()
                    await asyncio.gather(moving, watching, return_exceptions=True)
            if self._pausing or not await self._hold(held):
                return False

    async def _held_here(self) -> PlannedPauseOnIO | None:
        """A ``pause_on_io`` that applies where the robot stands and whose condition is true."""
        for pause in self._planned.pauses_on_io:
            if pause.location <= self._location + AT_LOCATION:
                if await self._watched(pause, self._io.holds(pause.command.condition)):
                    return pause
        return None

    async def _first_to_hold(self, target: float) -> PlannedPauseOnIO:
        """The first ``pause_on_io`` before ``target`` that applies and whose condition is true."""

        async def applies_and_holds(pause: PlannedPauseOnIO) -> PlannedPauseOnIO:
            await self.reached(pause.location)
            await self._watched(pause, self._io.wait_until(pause.command.condition, None))
            return pause

        return await self._first_of(
            applies_and_holds(pause)
            for pause in self._planned.pauses_on_io
            if pause.location < target - AT_LOCATION
        )

    @staticmethod
    async def _first_of(
        conditions: Iterable[Coroutine[None, None, PlannedPauseOnIO]],
    ) -> PlannedPauseOnIO:
        watching = [asyncio.ensure_future(condition) for condition in conditions]
        if not watching:
            await asyncio.Future()  # nothing can hold this motion
        try:
            done, _ = await asyncio.wait(watching, return_when=asyncio.FIRST_COMPLETED)
            return next(iter(done)).result()
        finally:
            for task in watching:
                task.cancel()
            await asyncio.gather(*watching, return_exceptions=True)

    async def _first_to_hold_backward(self) -> PlannedPauseOnIO:
        """The first ``pause_on_io`` whose condition is true while the robot is still behind it."""

        async def holds_while_it_applies(pause: PlannedPauseOnIO) -> PlannedPauseOnIO:
            await self._watched(pause, self._io.wait_until(pause.command.condition, None))
            if pause.location > self._location + AT_LOCATION:
                await asyncio.Future()  # the robot has left the part the condition guards
            return pause

        return await self._first_of(
            holds_while_it_applies(pause)
            for pause in self._planned.pauses_on_io
            if pause.location <= self._location + AT_LOCATION
        )

    async def _hold(self, pause: PlannedPauseOnIO) -> bool:
        """Stand until the condition of ``pause`` is no longer true; ``False`` when paused first."""
        self.events.put_nowait(HeldOnIO(pause.index, self._location))
        released = asyncio.ensure_future(
            self._watched(
                pause,
                self._io.wait_until(
                    api.models.IONotExpression(type="not", operand=pause.command.condition), None
                ),
            )
        )
        interrupted = asyncio.ensure_future(self._interrupted.wait())
        try:
            await asyncio.wait({released, interrupted}, return_when=asyncio.FIRST_COMPLETED)
            if not released.done():
                return False
            released.result()
            self.events.put_nowait(ReleasedFromIO(pause.index, self._location))
            return True
        finally:
            for task in (released, interrupted):
                task.cancel()
            await asyncio.gather(released, interrupted, return_exceptions=True)

    async def _watched[T](self, pause: PlannedPauseOnIO, reading: Awaitable[T]) -> T:
        try:
            return await reading
        except Exception as error:
            raise CommandFailed(
                pause.index, f"Command {pause.index} (pause_on_io): {error}"
            ) from error

    async def _move_once(self, target: float, backward: bool = False) -> bool:
        """Start the robot towards ``target``; ``False`` when it was paused before it arrived."""
        self._raise_if_failed()
        start = self._location
        planned = self._planned_time(start, target)
        now = self._clock()
        target_joints = self._joints_at(target)
        self._arrival = _Arrival(
            target=target,
            target_joints=target_joints,
            leaves_target=_distance(self._joints_at(start), target_joints)
            > ARRIVAL_JOINT_TOLERANCE,
            has_run_by=now + planned + MIN_RUN_MARGIN,
        )
        deadline = now + ARRIVAL_DEADLINE_FACTOR * planned + ARRIVAL_DEADLINE_MARGIN
        done_to = self._outputs_done_to
        # The controller takes every start's outputs as all there are, and would also write
        # them going backward: a backward start carries none.
        outputs = [
            output
            for output in self._set_outputs
            if not backward and (done_to is None or output.location > done_to)
        ]
        operation_type = OperationType.BACKWARD_TO if backward else OperationType.FORWARD_TO
        self._start_sent = False
        self._backward_motion = backward
        operation = self._operations.start(
            operation_type,
            start_location=start,
            expected_response_type=api.models.StartMovementResponse,
            target_location=target,
        )
        self._set_intent(
            Intent(
                operation_type=operation_type, target_location=target, set_outputs=outputs or None
            )
        )
        try:
            while not operation.done():
                now = self._clock()
                if now >= deadline:
                    raise ArrivalNotSeen(
                        f"The robot was not seen at location {target:.3f} in time "
                        f"(last seen at {self._location:.3f})"
                    )
                run_by = self._arrival.has_run_by
                until = min(deadline, run_by if run_by > now else deadline) - now
                await asyncio.wait({operation}, timeout=until)
                # Once the planned time has passed, the last frame is judged again.
                self._judge_by_joints(self._last_frame)
            operation.result()
        except ArrivalNotSeen as error:
            self._operations.complete(final_location=self._location, error=error)
            with contextlib.suppress(ArrivalNotSeen):
                operation.result()
            raise
        finally:
            arrival, self._arrival = self._arrival, None
            if self._start_sent:
                self._commands_done = 0
                self._came_backward = backward
                self._outputs_done_to = self._location

        arrived = (
            self._location <= target + AT_LOCATION
            if backward
            else self._location >= target - AT_LOCATION
        )
        if arrival.by_joints or arrived:
            return True
        if self._pausing or self._holding:
            return False
        raise MotionInterrupted(f"The robot stopped at location {self._location:.3f}")

    def _planned_time(self, start: float, target: float) -> float:
        times, locations = self._trajectory.times, self._trajectory.locations
        return abs(
            _interpolated([[t] for t in times], locations, target)[0]
            - _interpolated([[t] for t in times], locations, start)[0]
        )

    def _joints_at(self, location: float) -> list[float]:
        return _interpolated(self._trajectory.joint_positions, self._trajectory.locations, location)

    def _set_intent(self, intent: Intent) -> None:
        self._intent = intent
        self._intent_event.set()

    def _raise_if_failed(self) -> None:
        if self._failure is not None:
            raise self._failure
        if self._closing.is_set():
            raise ErrorDuringMovement("The session is closed")

    # -- Protocol ----------------------------------------------------------------------------

    async def cntrl(
        self, response_stream: ExecuteTrajectoryResponseStream
    ) -> ExecuteTrajectoryRequestStream:
        """The requests of this session, for ``execute_trajectory``'s ``client_request_generator``.

        The stream ends after :meth:`stop`; ending it lets the controller close the connection.
        """
        try:
            async for request in init_movement_gen(
                self._trajectory_id, response_stream, self._location
            ):
                yield request
        except BaseException as error:
            self._fail(error)
            raise
        try:
            async with asyncio.TaskGroup() as tasks:
                monitor = tasks.create_task(self._monitor_states(), name="command-routine-states")
                consumer = tasks.create_task(
                    self._consume_responses(response_stream), name="command-routine-responses"
                )
                # Arrival is read from the state stream: it must be live before anything moves.
                await asyncio.wait_for(self._observing.wait(), _STREAM_STARTUP_TIMEOUT)
                if not self._initialized.done():
                    self._initialized.set_result(None)
                async for request in self._request_loop():
                    yield request
                monitor.cancel()
                consumer.cancel()
        except BaseExceptionGroup as group:
            error = group.exceptions[0] if len(group.exceptions) == 1 else group
            self._fail(error)
            if error is group:
                raise
            raise error from group
        except BaseException as error:
            self._fail(error)
            raise
        finally:
            self._fail(ErrorDuringMovement("The session is closed"))

    def _fail(self, error: BaseException) -> None:
        """The session is over: whoever waits on it, now or later, gets ``error``."""
        if self._failure is None:
            self._failure = (
                error
                if isinstance(error, Exception)
                else ErrorDuringMovement("The session was cancelled")
            )
        if not self._initialized.done():
            self._initialized.set_exception(self._failure)
            self._initialized.exception()  # retrieved: nobody may be waiting
        self._operations.complete(final_location=self._location, error=self._failure)
        self._closing.set()
        self._intent_event.set()

    async def _request_loop(self) -> ExecuteTrajectoryRequestStream:
        while True:
            await self._intent_event.wait()
            if self._closing.is_set():
                return
            intent, self._intent = self._intent, None
            self._intent_event.clear()
            commands = [] if intent is None else intent.to_commands()
            starts = any(isinstance(c, api.models.StartMovementRequest) for c in commands)
            # A changed speed goes out at once; every start is preceded by the speed that
            # applies, so that it does not depend on what the controller keeps between starts.
            if self._speed is not None and (self._speed_changed or starts):
                self._speed_changed = False
                yield api.models.PlaybackSpeedRequest(playback_speed_in_percent=self._speed)
            for command in commands:
                if self._closing.is_set():
                    return
                if isinstance(command, api.models.StartMovementRequest):
                    # Recorded before it is handed over: completion is gated on the start being
                    # commanded, and a fast state stream must not win against the hand-over.
                    self._operations.set_commanded()
                    self._start_sent = True
                yield command

    async def _consume_responses(self, response_stream: ExecuteTrajectoryResponseStream) -> None:
        async for response in response_stream:
            if isinstance(response, api.models.MovementErrorResponse):
                raise ErrorDuringMovement(response.message)
            rejection = _rejection(response)
            if rejection is not None:
                raise rejection
        raise ErrorDuringMovement("The controller closed the trajectory execution")

    async def _monitor_states(self) -> None:
        try:
            async for state in self._states:
                self._observing.set()
                self._last_frame = state
                self._process(state)
        finally:
            aclose = getattr(self._states, "aclose", None)
            if aclose is not None:
                with contextlib.suppress(RuntimeError):
                    await aclose()
        raise ErrorDuringMovement("The motion group state stream ended")

    def _process(self, state: api.models.MotionGroupState) -> None:
        machine = self._machine
        moving = self._operations.in_progress()
        if moving:
            # The machine is told about a start before the frame that follows it is read: its
            # rules for a robot at rest rely on it (see TrajectoryExecutionMachine).
            at_rest = not (
                machine.is_pending
                or machine.is_armed
                or machine.is_executing
                or machine.is_ending
                or machine.is_pausing
            )
            if at_rest:
                machine.expect_start(pause_requested=self._pausing or self._holding)
            if machine.is_pending and self._operations.is_commanded():
                machine.arm()

        result = machine.process_motion_state(state)
        if result.other_trajectory:
            return
        if result.location is not None:
            self._moved_to(result.location)
        if machine.is_error:
            raise UnexpectedTrajectoryState(
                machine.failure_reason or "trajectory state machine failed",
                machine_state=result.previous_state_id,
                frame=machine.failed_frame,
            )
        if not moving:
            return
        if machine.is_executing and self._arrival is not None:
            self._arrival.running = True
        if machine.is_ended or machine.is_paused:
            # Only a start that went out can be concluded by a robot that stands.
            if self._operations.is_commanded():
                self._operations.complete(final_location=self._location)
        else:
            self._judge_by_joints(state)

    def _judge_by_joints(self, state: api.models.MotionGroupState | None) -> None:
        """Conclude the motion from where the robot stands when the controller does not report it.

        A controller that does not report the trajectory (at standstill, or at all) gives the
        state machine nothing to conclude from. The robot has then arrived when it stands at the
        target's joints and has run: it was seen running, the target's joints differ from the
        start's (it cannot stand at them before it moved), or the motion's planned duration has
        passed (a motion that ends where it started).
        """
        arrival = self._arrival
        if arrival is None or state is None or not self._operations.is_commanded():
            return
        if not self._operations.in_progress():
            return
        details = state.execute.details if state.execute is not None else None
        if isinstance(details, api.models.TrajectoryDetails) or not state.standstill:
            return
        at_target = (
            _distance(list(state.joint_position), arrival.target_joints) <= ARRIVAL_JOINT_TOLERANCE
        )
        has_run = arrival.running or arrival.leaves_target or self._clock() >= arrival.has_run_by
        paused = self._pausing or self._holding
        if at_target and (has_run or paused):
            arrival.by_joints = True
            self._moved_to(arrival.target)
            self._operations.complete(final_location=self._location)
        elif paused:
            self._operations.complete(final_location=self._location)
        elif arrival.running:
            self._operations.complete(
                final_location=self._location,
                error=MotionInterrupted("The robot stopped before the target"),
            )
        # Otherwise it was not seen moving and is not at the target: it has not started yet.

    def _moved_to(self, location: float) -> None:
        if location == self._location:
            return
        self._location = location
        if self._backward_motion:
            # Nothing is reported going backward, and what is ahead again is passed again.
            self._passed = location + AT_LOCATION
        else:
            for passing in self._passing:
                if self._passed < passing.location <= location + AT_LOCATION:
                    self.events.put_nowait(CommandPassed(passing.index, location))
                    self._report_marker(passing)
            self._passed = max(self._passed, location + AT_LOCATION)
        change, self._change = self._change, asyncio.get_running_loop().create_future()
        change.set_result(None)


def _stops_with(stops: Sequence[Stop], passing: Sequence[PlannedCommand]) -> list[Stop]:
    """``stops`` and a stop for each command of ``passing``; commands at one location share a
    stop and are in the routine's order."""
    commands = sorted(
        [*(command for stop in stops for command in stop.commands), *passing],
        key=lambda command: command.location,
    )
    merged: list[list[PlannedCommand]] = []
    for command in commands:
        if merged and command.location - merged[-1][0].location <= AT_LOCATION:
            merged[-1].append(command)
        else:
            merged.append([command])
    return [
        Stop(location=here[0].location, commands=sorted(here, key=lambda command: command.index))
        for here in merged
    ]


def _interpolated(
    values: Sequence[Sequence[float]], locations: Sequence[float], location: float
) -> list[float]:
    """The values of the trajectory at ``location``, interpolated between its samples."""
    index = bisect_left(locations, location)
    if index <= 0:
        return list(values[0])
    if index >= len(locations):
        return list(values[-1])
    before, after = locations[index - 1], locations[index]
    share = 0.0 if after == before else (location - before) / (after - before)
    return [a + share * (b - a) for a, b in zip(values[index - 1], values[index], strict=True)]


def _distance(a: Sequence[float], b: Sequence[float]) -> float:
    """The largest difference of any joint; ``inf`` for different numbers of joints."""
    if len(a) != len(b):
        return float("inf")
    return max((abs(x - y) for x, y in zip(a, b, strict=True)), default=0.0)


@contextlib.asynccontextmanager
async def attach_command_routine(
    motion_group: MotionGroup,
    planned: PlannedCommandRoutine,
    io: CommandRoutineIO,
    *,
    policy: ExecutionPolicy | None = None,
) -> AsyncIterator[CommandRoutineCursor]:
    """Hold ``planned`` on the controller of ``motion_group`` from its start; nothing moves yet.

    Loads the trajectory, opens the execution and initializes it. Leaving the context stops the
    robot in a controlled way (:meth:`CommandRoutineCursor.stop`), closes the execution and
    removes the trajectory from the controller again.

    Raises:
        LoadPlanFailed: The controller does not take the trajectory.
        InitMovementFailed: The controller refused to start, e.g. the robot is not at the start.
    """
    leg = planned.legs[0]
    client = motion_group._api_client
    trajectory_id = await motion_group._load_planned_motion(leg.joint_trajectory, leg.tcp)
    try:
        cursor = CommandRoutineCursor(
            planned,
            trajectory_id=trajectory_id,
            motion_group_state_stream=motion_group.stream_state,
            io=io,
            policy=policy,
            prismatic_joints=await motion_group._prismatic_joints(),
        )
        execution = asyncio.create_task(
            client.trajectory_execution_api.execute_trajectory(
                cell=motion_group._cell,
                controller=motion_group._controller_id,
                client_request_generator=cursor.cntrl,  # ty: ignore[invalid-argument-type]
            ),
            name=f"execute-command-routine-{trajectory_id}",
        )
        try:
            await cursor.initialized()
            yield cursor
        finally:
            await cursor.stop()
            # The controller closes the connection once the request stream has ended.
            await asyncio.wait({execution}, timeout=_CLOSE_TIMEOUT)
            execution.cancel()
            await asyncio.gather(execution, return_exceptions=True)
    finally:
        try:
            async with asyncio.timeout(_CLOSE_TIMEOUT):
                await client.trajectory_caching_api.delete_trajectory(
                    cell=motion_group._cell,
                    controller=motion_group._controller_id,
                    trajectory=trajectory_id,
                )
        except Exception:  # the session's own outcome is what counts
            logger.warning(
                "Removing trajectory '%s' from the controller failed", trajectory_id, exc_info=True
            )
