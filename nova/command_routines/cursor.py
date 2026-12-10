"""Executing a planned command routine on the controller (ADR 004).

A :class:`CommandRoutineCursor` holds one planned routine on one motion group. It speaks
NOVA's ``executeTrajectory`` protocol, one connection per leg of the routine, and reads the
robot's progress from the motion group's state stream, with the same state machine as
:class:`~nova.cell.movement_controller.trajectory_cursor.TrajectoryCursor`.

Forward it moves the robot from stop to stop. At a stop the robot stands and the cursor runs
that stop's commands in the routine's order. Every other output travels with a start, and the
controller writes it as the robot passes. A ``pause_on_io`` holds the robot from its location
on while its condition is true: the cursor watches the condition, pauses the robot on its path
and starts it again. Backward only the robot moves, up to the next input or output behind it.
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
from functools import partial
from typing import TYPE_CHECKING, Any, Protocol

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
    Leg,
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
SAME_LOCATION = 1e-6
"""Two legs meet where the robot stands when it is this close: the next leg's trajectory is
initialized at its own first location, where the robot has to be."""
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


@dataclass(frozen=True)
class ChangingLeg:
    """The robot stands at ``location``, where two legs meet, and the cursor enters ``leg``: it
    closes the execution of the leg the robot came on and opens the one of ``leg``."""

    leg: int
    location: float


@dataclass(frozen=True)
class LegChanged:
    """The controller holds the trajectory of ``leg``; the robot moves with its TCP from now."""

    leg: int
    location: float


CommandRoutineEvent = (
    CommandStarted
    | CommandPassed
    | MarkerReached
    | HeldOnIO
    | ReleasedFromIO
    | ChangingLeg
    | LegChanged
)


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


ExecuteTrajectory = Callable[[Callable[..., Any]], Awaitable[object]]
"""Runs one ``executeTrajectory`` connection with the requests of the given generator and returns
when the connection has closed, as ``TrajectoryExecutionApi.execute_trajectory`` with its cell
and controller bound. It is handed a function from the stream of the controller's responses to
the stream of requests."""


class _Connection:
    """One execution of the trajectory of one leg.

    It speaks the ``executeTrajectory`` protocol through :meth:`cntrl`, reads the robot's
    progress from the motion group's states and judges when a motion has ended. Towards the
    cursor every location is one of the routine; ``offset`` is what the leg's trajectory lacks.
    """

    def __init__(
        self,
        *,
        trajectory: api.models.JointTrajectory,
        trajectory_id: str,
        offset: float,
        location: float,
        states: MotionGroupStateSource,
        policy: ExecutionPolicy,
        prismatic_joints: Sequence[bool] | None,
        clock: Callable[[], float],
        speed: int | None,
        moved: Callable[[float], None],
        pausing: Callable[[], bool],
        failed: Callable[[], None],
    ) -> None:
        """
        Args:
            trajectory: The leg's trajectory.
            trajectory_id: The id under which the controller holds it.
            offset: The routine's location of a place minus the trajectory's.
            location: Where the robot stands, the place the execution is initialized at.
            states: The motion group's states, or a factory of them.
            policy: How strictly the state stream is read.
            prismatic_joints: Per joint, whether it is prismatic.
            clock: A monotonic clock.
            speed: The speed in percent that precedes every start; ``None`` for the planned one.
            moved: Called with every new location of the robot.
            pausing: Whether the cursor wants the motion in progress to stop.
            failed: Called once the execution is over.
        """
        self._trajectory = trajectory
        self._trajectory_id = trajectory_id
        self._offset = offset
        self._states: AsyncIterator[api.models.MotionGroupState] = _resolve_state_stream(states)
        self._clock = clock
        self._moved = moved
        self._pausing = pausing
        self._failed = failed
        self._machine = TrajectoryExecutionMachine(
            policy.standstill,
            strict=policy.strict,
            trajectory=trajectory_id,
            prismatic_joints=prismatic_joints,
        )
        self._operations = OperationHandler()

        self._initialized: asyncio.Future[None] = asyncio.get_running_loop().create_future()
        self._observing = asyncio.Event()
        self._intent: Intent | None = None
        self._intent_event = asyncio.Event()
        self._closing = asyncio.Event()
        self.failure: Exception | None = None
        """Why this execution is over; ``None`` while it goes on."""

        self.location = location
        self._last_frame: api.models.MotionGroupState | None = None
        self._arrival: _Arrival | None = None
        self.start_sent = False
        """The start of the motion in progress, or of the last one, went out."""
        self._speed = speed
        self._speed_changed = False
        self._slowest = 100
        """The lowest speed of the motion in progress in percent."""
        self._start = 0
        """Counts the starts asked for and taken back, to tell a start that is out of date."""

    async def initialized(self) -> None:
        await asyncio.shield(self._initialized)

    def set_speed(self, percent: int) -> None:
        self._speed = percent
        self._slowest = min(self._slowest, percent)
        self._speed_changed = True
        self._intent_event.set()

    def close(self) -> None:
        """End the request stream; the controller then closes the connection."""
        self._closing.set()
        self._intent_event.set()

    def pause_motion(self) -> None:
        if not self._operations.in_progress():
            return
        if self.start_sent:
            self._machine.request_pause()
            self._set_intent(Intent(operation_type=OperationType.PAUSE))
        else:
            # The start has not gone out: take it back, nothing has moved. The request loop
            # may hold it already, behind the speed it is sending.
            self._intent = None
            self._start += 1
            self._operations.complete(final_location=self.location)

    async def move(
        self, target: float, backward: bool, outputs: Sequence[api.models.SetIO]
    ) -> bool:
        """Start the robot towards ``target``; ``False`` when it was paused before it arrived.

        ``outputs`` are the outputs the controller writes on the way.
        """
        if self.failure is not None:
            raise self.failure
        start = self.location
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
        began = now
        self._slowest = self._speed if self._speed is not None else 100
        operation_type = OperationType.BACKWARD_TO if backward else OperationType.FORWARD_TO
        self.start_sent = False
        self._start += 1
        operation = self._operations.start(
            operation_type,
            start_location=start,
            expected_response_type=api.models.StartMovementResponse,
            target_location=target,
        )
        self._set_intent(
            Intent(
                operation_type=operation_type,
                target_location=target - self._offset,
                # The controller takes every start's outputs as all there are.
                set_outputs=[
                    output.model_copy(update={"location": output.location - self._offset})
                    for output in outputs
                ]
                or None,
            )
        )
        try:
            while not operation.done():
                now = self._clock()
                # A slower robot gets more time, by the slowest speed of this motion.
                deadline = (
                    began
                    + ARRIVAL_DEADLINE_FACTOR * planned * 100 / self._slowest
                    + ARRIVAL_DEADLINE_MARGIN
                )
                if now >= deadline:
                    raise ArrivalNotSeen(
                        f"The robot was not seen at location {target:.3f} in time "
                        f"(last seen at {self.location:.3f})"
                    )
                run_by = self._arrival.has_run_by
                until = min(deadline, run_by if run_by > now else deadline) - now
                await asyncio.wait({operation}, timeout=until)
                # Once the planned time has passed, the last frame is judged again.
                self._judge_by_joints(self._last_frame)
            operation.result()
        except ArrivalNotSeen as error:
            # Nobody follows the robot any more: the execution ends, which stops it.
            self.fail(error)
            with contextlib.suppress(ArrivalNotSeen):
                operation.result()
            raise
        except asyncio.CancelledError:
            # Whoever asked for the travel has given up: the robot must not go on alone.
            if not operation.done():
                self.pause_motion()
                await asyncio.wait({operation}, timeout=PAUSE_TIMEOUT)
            if operation.done() and not operation.cancelled():
                operation.exception()
            raise
        finally:
            arrival, self._arrival = self._arrival, None

        arrived = (
            self.location <= target + AT_LOCATION
            if backward
            else self.location >= target - AT_LOCATION
        )
        if arrival.by_joints or arrived:
            return True
        if self._pausing():
            return False
        raise MotionInterrupted(f"The robot stopped at location {self.location:.3f}")

    def _planned_time(self, start: float, target: float) -> float:
        times, locations = self._trajectory.times, self._trajectory.locations
        return abs(
            _interpolated([[t] for t in times], locations, target - self._offset)[0]
            - _interpolated([[t] for t in times], locations, start - self._offset)[0]
        )

    def _joints_at(self, location: float) -> list[float]:
        return _interpolated(
            self._trajectory.joint_positions, self._trajectory.locations, location - self._offset
        )

    def _set_intent(self, intent: Intent) -> None:
        self._intent = intent
        self._intent_event.set()

    # -- Protocol ----------------------------------------------------------------------------

    async def cntrl(
        self, response_stream: ExecuteTrajectoryResponseStream
    ) -> ExecuteTrajectoryRequestStream:
        """The requests of this execution, for ``execute_trajectory``'s
        ``client_request_generator``.

        The stream ends after :meth:`close`; ending it lets the controller close the connection.
        """
        try:
            async for request in init_movement_gen(
                self._trajectory_id, response_stream, self.location - self._offset
            ):
                yield request
        except BaseException as error:
            self.fail(error)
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
            self.fail(error)
            if error is group:
                raise
            raise error from group
        except BaseException as error:
            self.fail(error)
            raise
        finally:
            self.fail(ErrorDuringMovement("The session is closed"))

    def fail(self, error: BaseException) -> None:
        """The execution is over: whoever waits on it, now or later, gets ``error``."""
        if self.failure is None:
            self.failure = (
                error
                if isinstance(error, Exception)
                else ErrorDuringMovement("The session was cancelled")
            )
        if not self._initialized.done():
            self._initialized.set_exception(self.failure)
            self._initialized.exception()  # retrieved: nobody may be waiting
        self._operations.complete(final_location=self.location, error=self.failure)
        self.close()
        self._failed()

    async def _request_loop(self) -> ExecuteTrajectoryRequestStream:
        while True:
            await self._intent_event.wait()
            if self._closing.is_set():
                return
            intent, self._intent = self._intent, None
            asked_for = self._start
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
                    if asked_for != self._start or not self._operations.in_progress():
                        continue  # taken back while the speed before it was sent
                    # Recorded before it is handed over: completion is gated on the start being
                    # commanded, and a fast state stream must not win against the hand-over.
                    self._operations.set_commanded()
                    self.start_sent = True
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
                machine.expect_start(pause_requested=self._pausing())
            if machine.is_pending and self._operations.is_commanded():
                machine.arm()

        result = machine.process_motion_state(state)
        if result.other_trajectory:
            return
        if result.location is not None:
            self._moved_to(result.location + self._offset)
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
                self._operations.complete(final_location=self.location)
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
        paused = self._pausing()
        if at_target and (has_run or paused):
            arrival.by_joints = True
            self._moved_to(arrival.target)
            self._conclude_at_rest()
            self._operations.complete(final_location=self.location)
        elif paused:
            self._conclude_at_rest()
            self._operations.complete(final_location=self.location)
        elif arrival.running:
            self._operations.complete(
                final_location=self.location,
                error=MotionInterrupted("The robot stopped before the target"),
            )
        # Otherwise it was not seen moving and is not at the target: it has not started yet.

    def _conclude_at_rest(self) -> None:
        """Tell the state machine that the robot stands, as no report of the controller did."""
        locations = self._trajectory.locations
        local = self.location - self._offset
        at_an_end = min(abs(local - locations[0]), abs(local - locations[-1])) <= AT_LOCATION
        self._machine.conclude_at_rest(local, ended=at_an_end)

    def _moved_to(self, location: float) -> None:
        if location != self.location:
            self.location = location
            self._moved(location)


class CommandRoutineCursor:
    """One planned command routine on one motion group.

    Nothing moves until a travel: :meth:`forward`, :meth:`backward`, :meth:`step` or
    :meth:`run_to`. :meth:`pause` stops the robot on its path, :meth:`stop` ends the session.
    ``events`` holds every :class:`CommandRoutineEvent`, in order and without loss.

    Every leg of the routine has its own trajectory on the controller and is executed on a
    connection of its own. The robot stands where one leg ends and the next begins; a travel
    across that place closes the one connection and opens the other.
    """

    def __init__(
        self,
        planned: PlannedCommandRoutine,
        *,
        trajectory_ids: Sequence[str],
        execute: ExecuteTrajectory,
        motion_group_state_stream: MotionGroupStateSource,
        io: CommandRoutineIO,
        policy: ExecutionPolicy | None = None,
        prismatic_joints: Sequence[bool] | None = None,
        clock: Callable[[], float] = time.monotonic,
        output_mode: OutputMode = OutputMode.IN_PASSING,
        start_location: float | None = None,
    ) -> None:
        """
        Args:
            planned: The routine to execute.
            trajectory_ids: Per leg, the id under which the controller holds its trajectory.
            execute: Runs one ``executeTrajectory`` connection; called once per leg the robot
                enters.
            motion_group_state_stream: The motion group's states, or a factory of them. A
                routine with several legs needs a factory: every connection reads its own.
            io: Where the commands at a stop read and write.
            policy: How strictly the state stream is read.
            prismatic_joints: Per joint, whether it is prismatic; see
                :class:`~nova.cell.movement_controller.trajectory_cursor.TrajectoryCursor`.
            clock: A monotonic clock.
            output_mode: Where the outputs and markers of ``planned.passing`` are carried out.
            start_location: Where on the routine the robot stands; without it, at the start.
                The session begins there, on the leg the location lies on (where two legs
                meet, on the one that ends). What lies behind counts as done: no output
                behind or at the location is written. The commands of a stop at the
                location run with the first travel forward, as at the start.
        """
        if not planned.legs:
            raise ValueError("The routine has no leg")
        if len(trajectory_ids) != len(planned.legs):
            raise ValueError(
                f"The routine has {len(planned.legs)} legs, but {len(trajectory_ids)} "
                "trajectory ids are given"
            )
        if len(planned.legs) > 1 and not callable(motion_group_state_stream):
            raise ValueError("A routine with several legs needs a factory of state streams")
        self._planned = planned
        self._stops = planned.stops
        self._set_outputs = planned.set_outputs
        self._passing = planned.passing
        if output_mode is OutputMode.AT_STANDSTILL:
            self._stops = _stops_with(planned.stops, planned.passing)
            self._set_outputs = []
            self._passing = []
        self._spans = _spans(planned.legs)
        self._trajectory_ids = list(trajectory_ids)
        self._execute = execute
        self._state_stream = motion_group_state_stream
        self._io = io
        self._clock = clock
        self._policy = policy if policy is not None else default_execution_policy()
        self._prismatic_joints = prismatic_joints

        first, last = self._spans[0][0], self._spans[-1][1]
        begin = first if start_location is None else start_location
        if not first - AT_LOCATION <= begin <= last + AT_LOCATION:
            raise ValueError(f"Location {begin} is not on a trajectory from {first} to {last}")
        begin = min(max(begin, first), last)
        self._leg = next(
            number for number, (_, end) in enumerate(self._spans) if begin <= end + SAME_LOCATION
        )
        self._connection: _Connection | None = None
        self._released: _Connection | None = None
        """The connection the cursor has closed itself, to enter another leg or to end."""
        self._execution: asyncio.Task[object] | None = None
        self._closed = False

        self._location = begin
        self._change: asyncio.Future[None] = asyncio.get_running_loop().create_future()
        self._passed = self._location + AT_LOCATION

        self._travel: asyncio.Future[None] | None = None
        self._pausing = False
        self._holding = False
        """The cursor pauses the motion in progress for a ``pause_on_io``."""
        self._interrupted = asyncio.Event()
        self._backward_motion = False
        """The motion in progress, or the last one, went backward."""
        self._speed: int | None = None
        self._outputs_done_to: float | None = None if begin - first <= AT_LOCATION else begin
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
        """Where the robot is on the routine, as the controller last reported it."""
        return self._location

    @property
    def start_location(self) -> float:
        return self._spans[0][0]

    @property
    def end_location(self) -> float:
        return self._spans[-1][1]

    @property
    def leg(self) -> int:
        """The index of the leg whose trajectory the controller executes."""
        return self._leg

    @property
    def speed(self) -> int | None:
        """The speed set with :meth:`set_speed` in percent; ``None`` for the planned speed."""
        return self._speed

    def open(self) -> None:
        """Open the execution of the first leg. :meth:`initialized` tells when it is ready."""
        if self._connection is not None:
            raise RuntimeError("The cursor is open already")
        self._connect()

    async def initialized(self) -> None:
        """Return once the controller holds the trajectory at its start and reports its state.

        Raises:
            InitMovementFailed: The controller refused, e.g. the robot is not at the start.
        """
        await self._current().initialized()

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
        the travel goes on or returns. Where a leg ends, the commands there run first, then the
        next leg is entered.

        Raises:
            CommandFailed: A command at a stop failed. The robot stands there.
            MotionInterrupted: The robot stopped before its target without a pause.
            ArrivalNotSeen: The robot was not seen at its target within the motion's deadline.
            PauseFailed: The robot did not stop for a ``pause_on_io``. The session is over.
            InitMovementFailed: The controller refused the trajectory of the next leg.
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
            InitMovementFailed: The controller refused the trajectory of the leg before.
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
        self._travel = asyncio.get_running_loop().create_future()
        self._pausing = False
        self._interrupted.clear()
        try:
            await self.initialized()
            self._raise_if_failed()
            return await travel()
        finally:
            self._travel.set_result(None)
            self._travel = None

    async def pause(self) -> None:
        """Bring the robot to a controlled stop on its path; the travel in progress returns paused.

        Returns once the robot stands. A wait the travel was in ends and is repeated by the next
        ``forward``. A travel that is entering another leg ends once it has entered it. Without
        a travel in progress nothing happens.
        """
        travel = self._travel
        if travel is None:
            return
        self._pausing = True
        self._interrupted.set()
        self._current().pause_motion()
        await asyncio.shield(travel)

    def set_speed(self, percent: int) -> None:
        """Move at ``percent`` of the planned speed from now on, also in a motion in progress.

        Only motion is scaled, not the waits at a stop.
        """
        if not 1 <= percent <= 100:
            raise ValueError(f"A speed is between 1 and 100 percent, not {percent}")
        self._speed = percent
        if self._connection is not None:
            self._connection.set_speed(percent)

    async def stop(self, standstill_timeout: float = PAUSE_TIMEOUT) -> None:
        """End the session: pause the robot, wait until it stands, then end the request stream.

        The stream also ends when the robot is not seen standing within ``standstill_timeout``;
        closing the connection then stops the robot at once.
        """
        with contextlib.suppress(TimeoutError):
            await asyncio.wait_for(self.pause(), standstill_timeout)
        self._closed = True
        if self._connection is not None:
            self._connection.close()

    async def aclose(self) -> None:
        """:meth:`stop`, and return once the controller has closed the connection."""
        await self.stop()
        await self._disconnect()

    # -- Legs --------------------------------------------------------------------------------

    def _current(self) -> _Connection:
        if self._connection is None:
            raise RuntimeError("The cursor is not open")
        return self._connection

    def _connect(self) -> None:
        """Open the execution of the current leg where the robot stands."""
        leg = self._planned.legs[self._leg]
        connection = _Connection(
            trajectory=leg.joint_trajectory,
            trajectory_id=self._trajectory_ids[self._leg],
            offset=self._spans[self._leg][0] - leg.joint_trajectory.locations[0],
            # Where two legs meet, the robot is at the place the trajectory has there.
            location=min(max(self._location, self._spans[self._leg][0]), self._spans[self._leg][1]),
            states=self._state_stream,
            policy=self._policy,
            prismatic_joints=self._prismatic_joints,
            clock=self._clock,
            speed=self._speed,
            moved=self._moved_to,
            pausing=lambda: self._pausing or self._holding,
            failed=lambda: self._connection_failed(connection),
        )

        async def execute() -> None:
            try:
                await self._execute(connection.cntrl)
            except BaseException as error:
                connection.fail(error)
                raise
            finally:
                # Also an execution that ends without having asked for a request.
                connection.fail(ErrorDuringMovement("The session is closed"))

        self._connection = connection
        self._execution = asyncio.create_task(
            execute(), name=f"execute-command-routine-{self._trajectory_ids[self._leg]}"
        )
        self._execution.add_done_callback(_retrieve)

    async def _disconnect(self) -> None:
        """Close the execution of the current leg; the robot stands."""
        connection, execution = self._connection, self._execution
        if connection is None or execution is None:
            return
        self._released = connection
        connection.close()
        # The controller closes the connection once the request stream has ended.
        await asyncio.wait({execution}, timeout=_CLOSE_TIMEOUT)
        execution.cancel()
        await asyncio.gather(execution, return_exceptions=True)

    def _connection_failed(self, connection: _Connection) -> None:
        """A wait must not outlast the execution it belongs to, unless the cursor closed it."""
        if connection is self._connection and connection is not self._released:
            self._interrupted.set()

    async def _enter(self, leg: int) -> None:
        """Leave the current leg for ``leg``; the robot stands where the two meet."""
        self._raise_if_failed()
        self.events.put_nowait(ChangingLeg(leg, self._location))
        await self._disconnect()
        if self._closed:
            raise ErrorDuringMovement("The session is closed")
        self._leg = leg
        self._connect()
        await self.initialized()
        self.events.put_nowait(LegChanged(leg, self._location))

    # -- Travel ------------------------------------------------------------------------------

    async def _forward(self, target: float) -> Travel:
        while True:
            if not await self._run_commands(self._due_here()):
                return self._paused()
            if self._location >= target - AT_LOCATION:
                return Travel(TravelOutcome.ARRIVED, self._location)
            if self._pausing:
                return self._paused()
            leg_end = self._spans[self._leg][1]
            if self._location >= leg_end - SAME_LOCATION:
                await self._enter(self._leg + 1)
                continue
            limit = min(target, leg_end)
            ahead = [
                stop.location
                for stop in self._stops
                if self._location < stop.location < limit and not self._here(stop.location)
            ]
            if not await self._move_to(min(ahead, default=limit)):
                return self._paused()

    async def _backward(self, target: float) -> Travel:
        start = self._location
        arrived = True
        while True:
            # Not what the travel started at: the caller has decided about that.
            pending = tuple(
                point
                for point in self._io_points
                if self._here(point.location) and abs(point.location - start) > AT_LOCATION
            )
            if pending:
                self._connection_failure()
                return Travel(TravelOutcome.AT_IO, self._location, pending)
            if self._location <= target + AT_LOCATION:
                return Travel(TravelOutcome.ARRIVED, self._location)
            if not arrived or self._pausing:
                return self._paused()
            leg_start = self._spans[self._leg][0]
            if self._location <= leg_start + SAME_LOCATION:
                await self._enter(self._leg - 1)
                continue
            limit = max(target, leg_start)
            behind = [
                point.location
                for point in self._io_points
                if limit < point.location < self._location
                and abs(point.location - start) > AT_LOCATION
            ]
            arrived = await self._move_to(max(behind, default=limit), backward=True)

    def _here(self, location: float) -> bool:
        """Whether the robot stands at ``location``."""
        return abs(location - self._location) <= AT_LOCATION

    def _paused(self) -> Travel:
        """The travel ended before its target; an execution that failed is why, and is raised."""
        self._connection_failure()
        return Travel(TravelOutcome.PAUSED, self._location)

    def _connection_failure(self) -> None:
        failure = self._current().failure
        if failure is not None and not self._closed:
            raise failure

    def _due_here(self) -> list[PlannedCommand]:
        """The commands that run where the robot stands, in the routine's order.

        Those of a stop here, and for a robot that came backward also what it otherwise
        passes here: the controller does not write an output at the location a start begins.
        """
        due = [
            command
            for stop in self._stops
            if self._here(stop.location)
            for command in stop.commands
        ]
        if self._came_backward:
            # What is ahead by less than the tolerance goes with the start, as all ahead.
            due += [
                command
                for command in self._passing
                if self._here(command.location) and command.location <= self._location
            ]
        return sorted(due, key=lambda command: command.index)

    async def _run_commands(self, due: list[PlannedCommand]) -> bool:
        """Run the commands of ``due`` that have not run; ``False`` when a pause ended a wait."""
        for planned in due[self._commands_done :]:
            if self._pausing or self._interrupted.is_set():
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
        connection = self._current()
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
                    connection.pause_motion()
                    await asyncio.wait({moving}, timeout=PAUSE_TIMEOUT)
                    if not moving.done():
                        # A robot that does not stop must not wait for the signal: ending the
                        # session closes the connection, which stops it.
                        connection.fail(
                            PauseFailed(
                                f"The robot did not stop for a pause_on_io within "
                                f"{PAUSE_TIMEOUT:.0f} s (last seen at "
                                f"{self._location:.3f})"
                            )
                        )
                    if await moving:
                        # It arrived while the pause was on its way. A watch that failed
                        # is still raised: the condition was not watched to the end.
                        watching.result()
                        return True
                    held = watching.result()
                finally:
                    self._holding = False
                    for task in (moving, watching):
                        task.cancel()
                    await asyncio.gather(moving, watching, return_exceptions=True)
            if self._pausing or not await self._hold(held):
                return False

    async def _move_once(self, target: float, backward: bool) -> bool:
        """Start the robot towards ``target``; ``False`` when it was paused before it arrived."""
        self._raise_if_failed()
        if self._pausing:
            return False  # a pause came while the travel prepared this motion
        connection = self._current()
        leg_start, leg_end = self._spans[self._leg]
        done_to = self._outputs_done_to
        # The controller would also write the outputs going backward: a backward start
        # carries none. Going forward it gets those of this leg that are still ahead.
        outputs = [
            output
            for output in self._set_outputs
            if not backward
            and leg_start - AT_LOCATION <= output.location <= leg_end + AT_LOCATION
            and (done_to is None or output.location > done_to)
        ]
        self._backward_motion = backward
        try:
            return await connection.move(target, backward, outputs)
        finally:
            if connection.start_sent:
                self._commands_done = 0
                self._came_backward = backward
                self._outputs_done_to = self._location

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

    def _raise_if_failed(self) -> None:
        failure = self._current().failure
        if failure is not None:
            raise failure
        if self._closed:
            raise ErrorDuringMovement("The session is closed")

    def _moved_to(self, location: float) -> None:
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


def _retrieve(execution: asyncio.Task[object]) -> None:
    """The outcome of an execution reaches its callers through the connection."""
    if not execution.cancelled():
        execution.exception()


def _spans(legs: Sequence[Leg]) -> list[tuple[float, float]]:
    """Per leg, where it starts and ends on the routine.

    The first leg starts at the first location of its trajectory; every other leg starts where
    the one before ends, whatever its own trajectory counts from.
    """
    spans: list[tuple[float, float]] = []
    start = legs[0].joint_trajectory.locations[0]
    for leg in legs:
        locations = leg.joint_trajectory.locations
        end = start + locations[-1] - locations[0]
        spans.append((start, end))
        start = end
    return spans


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
    for here in merged:
        here.sort(key=lambda command: command.index)
    return [Stop(location=here[0].location, commands=here) for here in merged]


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
    output_mode: OutputMode = OutputMode.IN_PASSING,
    start_location: float | None = None,
) -> AsyncIterator[CommandRoutineCursor]:
    """Hold ``planned`` on the controller of ``motion_group``; nothing moves yet.

    The robot has to stand at the start of the routine, or at ``start_location`` on it.

    Loads the trajectory of every leg with the leg's TCP, opens the execution of the first and
    initializes it. Leaving the context stops the robot in a controlled way
    (:meth:`CommandRoutineCursor.stop`), closes the execution and removes the trajectories
    from the controller again.

    Raises:
        LoadPlanFailed: The controller does not take a trajectory.
        InitMovementFailed: The controller refused to start, e.g. the robot is not at the start.
    """
    client = motion_group._api_client
    trajectory_ids: list[str] = []
    try:
        for leg in planned.legs:
            trajectory_ids.append(
                await motion_group._load_planned_motion(leg.joint_trajectory, leg.tcp)
            )
        cursor = CommandRoutineCursor(
            planned,
            trajectory_ids=trajectory_ids,
            execute=partial(
                client.trajectory_execution_api.execute_trajectory,
                motion_group._cell,
                motion_group._controller_id,
            ),
            motion_group_state_stream=motion_group.stream_state,
            io=io,
            policy=policy,
            prismatic_joints=await motion_group._prismatic_joints(),
            output_mode=output_mode,
            start_location=start_location,
        )
        cursor.open()
        try:
            await cursor.initialized()
            yield cursor
        finally:
            await cursor.aclose()
    finally:
        for trajectory_id in trajectory_ids:
            try:
                async with asyncio.timeout(_CLOSE_TIMEOUT):
                    await client.trajectory_caching_api.delete_trajectory(
                        cell=motion_group._cell,
                        controller=motion_group._controller_id,
                        trajectory=trajectory_id,
                    )
            except Exception:  # the session's own outcome is what counts
                logger.warning(
                    "Removing trajectory '%s' from the controller failed",
                    trajectory_id,
                    exc_info=True,
                )
