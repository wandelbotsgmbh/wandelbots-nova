"""The ``CommandRoutineCursor`` against a faked controller: the test feeds every state frame."""

from __future__ import annotations

import asyncio
from collections.abc import AsyncIterator
from datetime import datetime, timezone

import pytest

from nova import api
from nova.command_routines import cursor as cursor_module
from nova.command_routines.cursor import (
    ArrivalNotSeen,
    ChangingLeg,
    CommandFailed,
    CommandPassed,
    CommandRoutineCursor,
    CommandStarted,
    HeldOnIO,
    LegChanged,
    MarkerReached,
    MotionInterrupted,
    OutputMode,
    PauseFailed,
    ReleasedFromIO,
    TravelOutcome,
    attach_command_routine,
)
from nova.command_routines.planned import (
    Leg,
    PlannedCommand,
    PlannedCommandRoutine,
    PlannedPauseOnIO,
    Stop,
)
from nova.exceptions import ErrorDuringMovement, InitMovementFailed, MovementRequestRejected

TRAJECTORY = "traj-1"
START = [0.0] * 6
MIDDLE = [0.5] * 6
END = [1.0] * 6


def trajectory(joints: list[list[float]] | None = None) -> api.models.JointTrajectory:
    joints = joints or [START, MIDDLE, END]
    return api.models.JointTrajectory(
        joint_positions=joints,
        times=[float(i) for i in range(len(joints))],
        locations=[float(i) for i in range(len(joints))],
    )


def output(io: str, location: float) -> api.models.SetIO:
    return api.models.SetIO(
        io=api.models.IOBooleanValue(io=io, value=True),
        location=location,
        io_origin=api.models.IOOrigin.CONTROLLER,
    )


def set_io(io: str) -> api.models.SetIOCommand:
    return api.models.SetIOCommand(
        io_value=api.models.IOBooleanValue(io=io, value=True),
        io_origin=api.models.IOOrigin.CONTROLLER,
    )


def wait_for_io(timeout_ms: int | None = None) -> api.models.WaitForIOCommand:
    comparison = api.models.IOConditionExpression(
        type="condition",
        io_origin=api.models.IOOrigin.CONTROLLER,
        io=api.models.IOBooleanValue(io="IN#1", value=True),
        comparator=api.models.Comparator.COMPARATOR_EQUALS,
    )
    return api.models.WaitForIOCommand(condition=comparison, timeout_ms=timeout_ms)


def pause_on_io(index: int, location: float, io: str = "GUARD") -> PlannedPauseOnIO:
    """A pause while the input ``io`` is set, applying from ``location``."""
    comparison = api.models.IOConditionExpression(
        type="condition",
        io_origin=api.models.IOOrigin.CONTROLLER,
        io=api.models.IOBooleanValue(io=io, value=True),
        comparator=api.models.Comparator.COMPARATOR_EQUALS,
    )
    return PlannedPauseOnIO(
        index=index, location=location, command=api.models.PauseOnIOCommand(condition=comparison)
    )


def planned(
    stops: list[Stop] | None = None,
    outputs: list[api.models.SetIO] | None = None,
    passing: list[PlannedCommand] | None = None,
    joints: list[list[float]] | None = None,
    pauses_on_io: list[PlannedPauseOnIO] | None = None,
) -> PlannedCommandRoutine:
    return PlannedCommandRoutine(
        legs=[Leg(joint_trajectory=trajectory(joints), tcp="Flange")],
        stops=stops or [],
        set_outputs=outputs or [],
        passing=passing or [],
        pauses_on_io=pauses_on_io or [],
    )


def frame(
    standstill: bool, execute: api.models.Execute | None = None, joints: list[float] | None = None
) -> api.models.MotionGroupState:
    return api.models.MotionGroupState(
        timestamp=datetime.now(timezone.utc),
        sequence_number=1,
        motion_group="0@controller",
        controller="controller",
        joint_position=joints or START,
        joint_limit_reached=api.models.MotionGroupStateJointLimitReached(limit_reached=[False] * 6),
        standstill=standstill,
        execute=execute,
        description_revision=1,
    )


def _execute(state, location: float, trajectory_id: str = TRAJECTORY) -> api.models.Execute:
    return api.models.Execute(
        joint_position=START,
        details=api.models.TrajectoryDetails(
            trajectory=trajectory_id, location=location, state=state
        ),
    )


def running(location: float, trajectory_id: str = TRAJECTORY) -> api.models.MotionGroupState:
    return frame(
        False, _execute(api.models.TrajectoryRunning(time_to_end=1000), location, trajectory_id)
    )


def ended(location: float, trajectory_id: str = TRAJECTORY) -> api.models.MotionGroupState:
    return frame(True, _execute(api.models.TrajectoryEnded(), location, trajectory_id))


def paused(location: float, trajectory_id: str = TRAJECTORY) -> api.models.MotionGroupState:
    return frame(True, _execute(api.models.TrajectoryPausedByUser(), location, trajectory_id))


def standing(joints: list[float]) -> api.models.MotionGroupState:
    """A controller that drops the execution report when the robot stands."""
    return frame(True, joints=joints)


class FakeController:
    """Acknowledges every request, records it, and reports only the frames the test feeds."""

    def __init__(self, initialize: api.models.InitializeMovementResponse | None = None):
        self.requests: list[object] = []
        self.closed = asyncio.Event()
        self._initialize = initialize or api.models.InitializeMovementResponse()
        self.start_message: str | None = None
        self._frames: asyncio.Queue[api.models.MotionGroupState] = asyncio.Queue()
        self._responses: asyncio.Queue[object] = asyncio.Queue()
        self._seen = asyncio.Condition()
        self._last: api.models.MotionGroupState | None = None
        self.refused: dict[str, str] = {}
        """Per trajectory id, the message its initialization is refused with."""
        self.initialize_gate: asyncio.Event | None = None
        self.speed_gate: asyncio.Event | None = None
        """While set to an event that is not set, the cursor's send of a speed does not return."""
        """While set to an event that is not set, an initialization is not answered."""
        self.feed(standing(START))

    def feed(self, *frames: api.models.MotionGroupState) -> None:
        """Report ``frames``. A robot that stands is reported twice, as a controller repeats it:
        the default policy takes a standstill only once it is confirmed."""
        for state in frames:
            self._last = state
            self._frames.put_nowait(state)
            if state.standstill:
                self._frames.put_nowait(state)

    def report(self, response: object) -> None:
        self._responses.put_nowait(response)

    async def states(self) -> AsyncIterator[api.models.MotionGroupState]:
        while True:
            yield await self._frames.get()

    async def responses(self) -> AsyncIterator[object]:
        while True:
            yield await self._responses.get()

    async def serve_generator(self, client_request_generator) -> None:
        try:
            async for request in client_request_generator(self.responses()):
                self.requests.append(request)
                async with self._seen:
                    self._seen.notify_all()
                if isinstance(request, api.models.InitializeMovementRequest):
                    if self.initialize_gate is not None:
                        await self.initialize_gate.wait()
                    message = self.refused.get(request.trajectory.id)
                    self.report(
                        self._initialize
                        if message is None
                        else api.models.InitializeMovementResponse(message=message)
                    )
                    # A motion group reports its state all the time, also to a new reader.
                    if self._frames.empty() and self._last is not None:
                        self.feed(self._last)
                elif isinstance(request, api.models.PlaybackSpeedRequest):
                    if self.speed_gate is not None:
                        await self.speed_gate.wait()
                elif isinstance(request, api.models.StartMovementRequest):
                    self.report(api.models.StartMovementResponse(message=self.start_message))
                elif isinstance(request, api.models.PauseMovementRequest):
                    self.report(api.models.PauseMovementResponse())
        finally:
            self.closed.set()

    async def received(self, kind: type, count: int = 1) -> list:
        """The requests of ``kind`` once there are ``count`` of them."""
        async with asyncio.timeout(2), self._seen:
            await self._seen.wait_for(lambda: len(self.of(kind)) >= count)
        return self.of(kind)

    def of(self, kind: type) -> list:
        return [request for request in self.requests if isinstance(request, kind)]

    @property
    def starts(self) -> list[api.models.StartMovementRequest]:
        return self.of(api.models.StartMovementRequest)


class FakeIO:
    """Outputs are recorded. An input the test has set is evaluated; a wait on any other input
    ends when the test sets ``released``."""

    def __init__(self) -> None:
        self.done: list[str] = []
        self.released = asyncio.Event()
        self.fail_wait: Exception | None = None
        self.inputs: dict[str, bool] = {}
        self.fail_input: Exception | None = None
        self._changed = asyncio.Event()

    def set_input(self, io: str, value: bool) -> None:
        self.inputs[io] = value
        self._changed.set()
        self._changed = asyncio.Event()

    def fail_inputs(self, error: Exception) -> None:
        self.fail_input = error
        self._changed.set()
        self._changed = asyncio.Event()

    async def write(self, command: api.models.SetIOCommand) -> None:
        self.done.append(f"write {command.io_value.io}")

    async def holds(self, condition: api.models.IOExpression) -> bool:
        if self.fail_input is not None:
            raise self.fail_input
        if isinstance(condition, api.models.IONotExpression):
            return not await self.holds(condition.operand)
        assert isinstance(condition, api.models.IOConditionExpression)
        return self.inputs[condition.io.io] == condition.io.value

    async def wait_until(self, condition: api.models.IOExpression, timeout: float | None) -> None:
        if _input_of(condition) not in self.inputs:
            self.done.append("wait")
            if self.fail_wait is not None:
                raise self.fail_wait
            await self.released.wait()
            return
        while not await self.holds(condition):
            await self._changed.wait()


def _input_of(condition: api.models.IOExpression) -> str:
    if isinstance(condition, api.models.IONotExpression):
        return _input_of(condition.operand)
    assert isinstance(condition, api.models.IOConditionExpression)
    return condition.io.io


class Session:
    def __init__(
        self,
        routine: PlannedCommandRoutine,
        controller: FakeController | None = None,
        output_mode: OutputMode = OutputMode.IN_PASSING,
        start_location: float | None = None,
    ):
        self.controller = controller or FakeController()
        self.io = FakeIO()
        self.cursor = CommandRoutineCursor(
            routine,
            trajectory_ids=[f"traj-{number}" for number in range(1, len(routine.legs) + 1)],
            execute=self.controller.serve_generator,
            motion_group_state_stream=self.controller.states,
            io=self.io,
            output_mode=output_mode,
            start_location=start_location,
        )

    def events(self) -> list:
        """The events so far; they are taken from the cursor."""
        return [self.cursor.events.get_nowait() for _ in range(self.cursor.events.qsize())]

    async def __aenter__(self) -> Session:
        self.cursor.open()
        return self

    async def __aexit__(self, *_: object) -> None:
        execution = self.cursor._execution
        assert execution is not None
        execution.cancel()
        await asyncio.gather(execution, return_exceptions=True)

    async def moving_to(
        self, target: float, starts: int = 1, backward: bool = False
    ) -> api.models.StartMovementRequest:
        """The start to ``target`` once the controller has it."""
        start = (await self.controller.received(api.models.StartMovementRequest, starts))[-1]
        assert start.target_location == target
        assert start.direction == (
            api.models.Direction.DIRECTION_BACKWARD
            if backward
            else api.models.Direction.DIRECTION_FORWARD
        )
        return start

    async def gone_forward_to(self, target: float) -> None:
        """Let the robot travel forward to ``target`` and stand there."""
        travel = asyncio.create_task(self.cursor.forward(to=target))
        await self.moving_to(target, starts=len(self.controller.starts) + 1)
        at_end = target == self.cursor.end_location
        self.controller.feed(
            running((self.cursor.location + target) / 2),
            ended(target) if at_end else paused(target),
        )
        await result_of(travel)


# No test may hang on a completion that never comes.
pytestmark = pytest.mark.timeout(10)


async def result_of(awaitable):
    async with asyncio.timeout(5):
        return await awaitable


# -- Initialize ----------------------------------------------------------------------------------


async def test_initializes_the_trajectory_at_its_start_and_moves_nothing():
    async with Session(planned()) as session:
        await result_of(session.cursor.initialized())

        (request,) = session.controller.requests
        assert isinstance(request, api.models.InitializeMovementRequest)
        assert request.trajectory.id == TRAJECTORY
        assert request.initial_location == 0.0
        assert session.cursor.location == 0.0


async def test_a_refused_initialization_is_raised_to_who_waits_for_it():
    refusal = api.models.InitializeMovementResponse(message="Robot is not at the start")
    async with Session(planned(), FakeController(initialize=refusal)) as session:
        with pytest.raises(InitMovementFailed):
            await result_of(session.cursor.initialized())


# -- Travel --------------------------------------------------------------------------------------


async def test_forward_moves_to_the_end_with_one_start_that_carries_the_outputs():
    outputs = [output("OUT#1", 0.5), output("OUT#2", 1.5)]
    async with Session(planned(outputs=outputs)) as session:
        travel = asyncio.create_task(session.cursor.forward())
        start = await session.moving_to(2.0)
        session.controller.feed(running(0.4), running(1.7), ended(2.0))

        result = await result_of(travel)

        assert result.outcome is TravelOutcome.ARRIVED
        assert result.location == 2.0
        assert start.set_outputs == outputs
        assert len(session.controller.starts) == 1


async def test_forward_to_a_location_stops_there():
    async with Session(planned()) as session:
        travel = asyncio.create_task(session.cursor.forward(to=1.5))
        await session.moving_to(1.5)
        session.controller.feed(running(0.4), paused(1.5))

        result = await result_of(travel)

        assert result.outcome is TravelOutcome.ARRIVED
        assert session.cursor.location == 1.5


async def test_forward_outside_the_trajectory_or_behind_the_robot_is_refused():
    async with Session(planned()) as session:
        await result_of(session.cursor.initialized())
        with pytest.raises(ValueError):
            await session.cursor.forward(to=2.5)
        with pytest.raises(ValueError):
            await session.cursor.forward(to=-0.5)


# -- Backward ------------------------------------------------------------------------------------


async def test_backward_moves_to_the_start_with_one_start_that_carries_no_outputs():
    outputs = [output("OUT#1", 0.5), output("OUT#2", 1.5)]
    async with Session(planned(outputs=outputs)) as session:
        await session.gone_forward_to(2.0)

        travel = asyncio.create_task(session.cursor.backward())
        start = await session.moving_to(0.0, starts=2, backward=True)
        session.controller.feed(running(1.2), running(0.3), paused(0.0))
        result = await result_of(travel)

        assert result.outcome is TravelOutcome.ARRIVED
        assert result.location == 0.0
        assert start.set_outputs is None
        assert len(session.controller.starts) == 2


async def test_backward_to_a_location_stops_there():
    async with Session(planned()) as session:
        await session.gone_forward_to(2.0)

        travel = asyncio.create_task(session.cursor.backward(to=0.5))
        await session.moving_to(0.5, starts=2, backward=True)
        session.controller.feed(running(1.2), paused(0.5))

        assert (await result_of(travel)).outcome is TravelOutcome.ARRIVED
        assert session.cursor.location == 0.5


async def test_backward_outside_the_trajectory_or_ahead_of_the_robot_is_refused():
    async with Session(planned()) as session:
        await session.gone_forward_to(1.0)
        with pytest.raises(ValueError):
            await session.cursor.backward(to=1.5)
        with pytest.raises(ValueError):
            await session.cursor.backward(to=-0.5)


async def test_backward_where_the_robot_stands_arrives_without_a_start():
    async with Session(planned()) as session:
        await result_of(session.cursor.initialized())

        result = await result_of(session.cursor.backward())

        assert result.outcome is TravelOutcome.ARRIVED
        assert session.controller.starts == []


async def test_backward_is_motion_only_no_command_runs_and_none_is_reported():
    stops = [
        Stop(location=0.0, commands=[PlannedCommand(index=0, location=0.0, command=set_io("A"))]),
        Stop(location=1.0, commands=[PlannedCommand(index=2, location=1.0, command=wait_for_io())]),
    ]
    passing = [PlannedCommand(index=3, location=1.5, command=api.models.MarkerCommand(name="M"))]
    async with Session(planned(stops=stops, passing=passing)) as session:
        session.io.released.set()
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(1.0)
        session.controller.feed(running(0.5), paused(1.0))
        await session.moving_to(2.0, starts=2)
        session.controller.feed(running(1.7), ended(2.0))
        await result_of(travel)
        done = list(session.io.done)
        while not session.cursor.events.empty():
            session.cursor.events.get_nowait()

        travel = asyncio.create_task(session.cursor.backward())
        await session.moving_to(1.0, starts=3, backward=True)
        session.controller.feed(running(1.2), paused(1.0))
        await result_of(travel)
        travel = asyncio.create_task(session.cursor.backward())
        await session.moving_to(0.0, starts=4, backward=True)
        session.controller.feed(running(0.4), paused(0.0))
        await result_of(travel)

        assert len(session.controller.starts) == 4
        assert session.io.done == done
        assert session.cursor.events.empty()


async def test_forward_after_backward_carries_the_outputs_ahead_and_reports_them_again():
    outputs = [output("OUT#1", 0.5), output("OUT#2", 1.5)]
    passing = [
        PlannedCommand(index=1, location=0.5, command=set_io("OUT#1")),
        PlannedCommand(index=3, location=1.5, command=set_io("OUT#2")),
    ]
    async with Session(planned(outputs=outputs, passing=passing)) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(1.7), ended(2.0))
        await result_of(travel)
        for target, starts in ((1.5, 2), (1.0, 3)):
            travel = asyncio.create_task(session.cursor.backward(to=1.0))
            await session.moving_to(target, starts=starts, backward=True)
            session.controller.feed(running(target + 0.2), paused(target))
            await result_of(travel)
        while not session.cursor.events.empty():
            session.cursor.events.get_nowait()

        travel = asyncio.create_task(session.cursor.forward())
        start = await session.moving_to(2.0, starts=4)
        session.controller.feed(running(1.7), ended(2.0))
        await result_of(travel)

        assert start.set_outputs == [outputs[1]]
        assert session.cursor.events.get_nowait() == CommandPassed(index=3, location=1.7)
        assert session.cursor.events.empty()


async def test_a_pause_stops_a_backward_travel_and_the_next_backward_goes_on():
    async with Session(planned()) as session:
        await session.gone_forward_to(2.0)
        travel = asyncio.create_task(session.cursor.backward())
        await session.moving_to(0.0, starts=2, backward=True)
        session.controller.feed(running(1.4))
        await result_of(session.cursor.progressed())

        pausing = asyncio.create_task(session.cursor.pause())
        await session.controller.received(api.models.PauseMovementRequest)
        session.controller.feed(paused(1.2))
        await result_of(pausing)
        result = await result_of(travel)

        assert result.outcome is TravelOutcome.PAUSED
        assert result.location == 1.2
        travel = asyncio.create_task(session.cursor.backward())
        await session.moving_to(0.0, starts=3, backward=True)
        session.controller.feed(running(0.6), paused(0.0))
        assert (await result_of(travel)).outcome is TravelOutcome.ARRIVED


async def test_a_robot_that_stops_before_its_target_going_backward_interrupts_the_travel():
    async with Session(planned()) as session:
        await session.gone_forward_to(2.0)
        travel = asyncio.create_task(session.cursor.backward())
        await session.moving_to(0.0, starts=2, backward=True)
        session.controller.feed(running(1.4), paused(1.1))

        with pytest.raises(MotionInterrupted):
            await result_of(travel)


async def test_a_condition_holds_a_backward_travel_only_behind_its_location():
    async with Session(planned(pauses_on_io=[pause_on_io(3, 1.0)])) as session:
        session.io.set_input("GUARD", False)
        await session.gone_forward_to(2.0)
        travel = asyncio.create_task(session.cursor.backward())
        await session.moving_to(0.0, starts=2, backward=True)
        session.controller.feed(running(1.5))
        await result_of(session.cursor.progressed())

        session.io.set_input("GUARD", True)
        await session.controller.received(api.models.PauseMovementRequest)
        session.controller.feed(paused(1.4))
        assert await result_of(session.cursor.events.get()) == HeldOnIO(3, 1.4)

        session.io.set_input("GUARD", False)
        await session.moving_to(0.0, starts=3, backward=True)
        assert await result_of(session.cursor.events.get()) == ReleasedFromIO(3, 1.4)
        session.controller.feed(running(0.8))
        await result_of(session.cursor.progressed())
        session.io.set_input("GUARD", True)  # the robot has left the part the condition guards
        await asyncio.sleep(0.05)
        assert len(session.controller.of(api.models.PauseMovementRequest)) == 1
        session.controller.feed(paused(0.0))

        assert (await result_of(travel)).outcome is TravelOutcome.ARRIVED


# -- Backward: inputs and outputs on the way -----------------------------------------------------


def io_points() -> PlannedCommandRoutine:
    """An output in passing at 0.5, a wait at 1.0, a marker in passing at 1.5."""
    return planned(
        stops=[
            Stop(
                location=1.0,
                commands=[PlannedCommand(index=2, location=1.0, command=wait_for_io())],
            )
        ],
        outputs=[output("OUT#1", 0.5)],
        passing=[
            PlannedCommand(index=1, location=0.5, command=set_io("OUT#1")),
            PlannedCommand(index=3, location=1.5, command=api.models.MarkerCommand(name="M")),
        ],
    )


async def at_the_end_of_io_points(session: Session) -> None:
    session.io.released.set()
    travel = asyncio.create_task(session.cursor.forward())
    await session.moving_to(1.0)
    session.controller.feed(running(0.7), paused(1.0))
    await session.moving_to(2.0, starts=2)
    session.controller.feed(running(1.7), ended(2.0))
    await result_of(travel)
    session.io.done.clear()
    while not session.cursor.events.empty():
        session.cursor.events.get_nowait()


async def test_backward_stops_at_the_nearest_input_or_output_behind_and_names_it():
    routine = io_points()
    async with Session(routine) as session:
        await at_the_end_of_io_points(session)

        travel = asyncio.create_task(session.cursor.backward())
        # The marker at 1.5 does not stop it.
        await session.moving_to(1.0, starts=3, backward=True)
        session.controller.feed(running(1.4), paused(1.0))
        result = await result_of(travel)

        assert result.outcome is TravelOutcome.AT_IO
        assert result.location == 1.0
        assert result.pending == (routine.stops[0].commands[0],)
        assert session.io.done == []


async def test_backward_from_an_input_or_output_passes_it_and_stops_at_the_next():
    routine = io_points()
    async with Session(routine) as session:
        await at_the_end_of_io_points(session)
        travel = asyncio.create_task(session.cursor.backward())
        await session.moving_to(1.0, starts=3, backward=True)
        session.controller.feed(running(1.4), paused(1.0))
        await result_of(travel)

        travel = asyncio.create_task(session.cursor.backward())
        await session.moving_to(0.5, starts=4, backward=True)
        session.controller.feed(running(0.8), paused(0.5))
        result = await result_of(travel)

        assert result.outcome is TravelOutcome.AT_IO
        assert result.pending == (routine.passing[0],)
        travel = asyncio.create_task(session.cursor.backward())
        await session.moving_to(0.0, starts=5, backward=True)
        session.controller.feed(running(0.2), paused(0.0))
        result = await result_of(travel)
        assert result.outcome is TravelOutcome.ARRIVED
        assert result.pending == ()


async def test_backward_to_an_input_or_output_names_it_on_arrival():
    routine = io_points()
    async with Session(routine) as session:
        await at_the_end_of_io_points(session)

        travel = asyncio.create_task(session.cursor.backward(to=1.0))
        await session.moving_to(1.0, starts=3, backward=True)
        session.controller.feed(running(1.4), paused(1.0))
        result = await result_of(travel)

        assert result.outcome is TravelOutcome.AT_IO
        assert result.pending == (routine.stops[0].commands[0],)


async def test_backward_where_the_robot_stands_names_nothing():
    async with Session(io_points()) as session:
        session.io.released.set()
        travel = asyncio.create_task(session.cursor.forward(to=1.0))
        await session.moving_to(1.0)
        session.controller.feed(running(0.7), paused(1.0))
        await result_of(travel)

        result = await result_of(session.cursor.backward(to=1.0))

        assert result.outcome is TravelOutcome.ARRIVED
        assert result.pending == ()
        assert len(session.controller.starts) == 1


async def test_a_pause_that_stops_a_backward_travel_at_an_input_or_output_names_it():
    routine = io_points()
    async with Session(routine) as session:
        await at_the_end_of_io_points(session)
        travel = asyncio.create_task(session.cursor.backward())
        await session.moving_to(1.0, starts=3, backward=True)
        session.controller.feed(running(1.4))
        await result_of(session.cursor.progressed())

        pausing = asyncio.create_task(session.cursor.pause())
        await session.controller.received(api.models.PauseMovementRequest)
        session.controller.feed(paused(1.0))
        await result_of(pausing)
        result = await result_of(travel)

        assert result.outcome is TravelOutcome.AT_IO
        assert result.pending == (routine.stops[0].commands[0],)


async def test_forward_from_where_a_backward_travel_stopped_runs_the_commands_there_again():
    routine = io_points()
    async with Session(routine) as session:
        await at_the_end_of_io_points(session)
        for target, starts in ((1.0, 3), (0.5, 4)):
            travel = asyncio.create_task(session.cursor.backward())
            await session.moving_to(target, starts=starts, backward=True)
            session.controller.feed(running(target + 0.2), paused(target))
            await result_of(travel)

        travel = asyncio.create_task(session.cursor.forward(to=1.0))
        start = await session.moving_to(1.0, starts=5)
        # The robot stands on the output: the controller does not write it, the cursor does.
        assert session.io.done == ["write OUT#1"]
        assert not start.set_outputs
        session.controller.feed(running(0.8), paused(1.0))
        await result_of(travel)

        assert session.io.done == ["write OUT#1", "wait"]
        events = [session.cursor.events.get_nowait() for _ in range(session.cursor.events.qsize())]
        assert events == [CommandStarted(1, 0.5), CommandStarted(2, 1.0)]


# -- Step and run to a location ------------------------------------------------------------------


async def test_a_step_forward_goes_to_the_next_whole_location_and_runs_the_commands_there():
    stops = [
        Stop(location=1.0, commands=[PlannedCommand(index=1, location=1.0, command=set_io("A"))])
    ]
    async with Session(planned(stops=stops)) as session:
        travel = asyncio.create_task(session.cursor.step())
        await session.moving_to(1.0)
        session.controller.feed(running(0.5), paused(1.0))
        result = await result_of(travel)

        assert (result.outcome, result.location) == (TravelOutcome.ARRIVED, 1.0)
        assert session.io.done == ["write A"]
        travel = asyncio.create_task(session.cursor.step())
        await session.moving_to(2.0, starts=2)
        session.controller.feed(running(1.5), ended(2.0))
        assert (await result_of(travel)).location == 2.0
        assert session.io.done == ["write A"]


async def test_a_step_from_between_two_whole_locations_ends_at_the_next_one():
    async with Session(planned()) as session:
        await session.gone_forward_to(0.4)

        travel = asyncio.create_task(session.cursor.step())
        await session.moving_to(1.0, starts=2)
        session.controller.feed(running(0.7), paused(1.0))
        await result_of(travel)
        await session.gone_forward_to(1.6)

        travel = asyncio.create_task(session.cursor.step(backward=True))
        await session.moving_to(1.0, starts=4, backward=True)
        session.controller.feed(running(1.3), paused(1.0))
        assert (await result_of(travel)).location == 1.0


async def test_a_step_backward_from_a_whole_location_goes_to_the_one_before():
    async with Session(planned()) as session:
        await session.gone_forward_to(2.0)

        travel = asyncio.create_task(session.cursor.step(backward=True))
        await session.moving_to(1.0, starts=2, backward=True)
        session.controller.feed(running(1.5), paused(1.0))

        assert (await result_of(travel)).location == 1.0


async def test_a_step_stops_at_a_wait_on_its_way_and_goes_on_after_it():
    stops = [
        Stop(location=0.5, commands=[PlannedCommand(index=1, location=0.5, command=wait_for_io())])
    ]
    async with Session(planned(stops=stops)) as session:
        travel = asyncio.create_task(session.cursor.step())
        await session.moving_to(0.5)
        session.controller.feed(running(0.3), paused(0.5))
        async with asyncio.timeout(2):
            while session.io.done != ["wait"]:
                await asyncio.sleep(0)

        session.io.released.set()
        await session.moving_to(1.0, starts=2)
        session.controller.feed(running(0.8), paused(1.0))
        assert (await result_of(travel)).location == 1.0


async def test_a_step_beyond_the_end_or_the_start_is_refused():
    async with Session(planned()) as session:
        await result_of(session.cursor.initialized())
        with pytest.raises(ValueError, match="start"):
            await session.cursor.step(backward=True)
        await session.gone_forward_to(2.0)
        with pytest.raises(ValueError, match="end"):
            await session.cursor.step()
        assert len(session.controller.starts) == 1


async def test_run_to_a_location_ahead_is_a_forward_travel_with_every_command_on_the_way():
    stops = [
        Stop(location=1.0, commands=[PlannedCommand(index=1, location=1.0, command=set_io("A"))])
    ]
    async with Session(planned(stops=stops)) as session:
        travel = asyncio.create_task(session.cursor.run_to(1.5))
        await session.moving_to(1.0)
        session.controller.feed(running(0.5), paused(1.0))
        await session.moving_to(1.5, starts=2)
        session.controller.feed(running(1.2), paused(1.5))

        assert (await result_of(travel)).location == 1.5
        assert session.io.done == ["write A"]


async def test_run_to_a_location_behind_is_a_backward_travel():
    routine = io_points()
    async with Session(routine) as session:
        await at_the_end_of_io_points(session)

        travel = asyncio.create_task(session.cursor.run_to(0.0))
        await session.moving_to(1.0, starts=3, backward=True)
        session.controller.feed(running(1.4), paused(1.0))
        result = await result_of(travel)

        assert result.outcome is TravelOutcome.AT_IO
        assert session.io.done == []


async def test_run_to_where_the_robot_stands_moves_nothing_and_runs_nothing():
    stops = [
        Stop(location=0.0, commands=[PlannedCommand(index=0, location=0.0, command=set_io("A"))])
    ]
    async with Session(planned(stops=stops)) as session:
        result = await result_of(session.cursor.run_to(0.0))

        assert (result.outcome, result.location) == (TravelOutcome.ARRIVED, 0.0)
        assert session.controller.starts == []
        assert session.io.done == []


async def test_run_to_a_location_outside_the_trajectory_is_refused():
    async with Session(planned()) as session:
        await result_of(session.cursor.initialized())
        for location in (-0.5, 2.5):
            with pytest.raises(ValueError):
                await session.cursor.run_to(location)
        assert session.controller.starts == []


# -- Stops ---------------------------------------------------------------------------------------


async def test_the_commands_of_the_start_run_before_anything_moves():
    stops = [
        Stop(
            location=0.0, commands=[PlannedCommand(index=0, location=0.0, command=set_io("OUT#1"))]
        )
    ]
    async with Session(planned(stops=stops)) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)

        assert session.io.done == ["write OUT#1"]
        session.controller.feed(running(1.0), ended(2.0))
        await result_of(travel)


async def test_the_robot_stops_where_commands_run_and_goes_on_after_them():
    stops = [
        Stop(
            location=1.0,
            commands=[
                PlannedCommand(index=1, location=1.0, command=set_io("OUT#1")),
                PlannedCommand(index=2, location=1.0, command=wait_for_io()),
                PlannedCommand(index=3, location=1.0, command=set_io("OUT#2")),
            ],
        )
    ]
    async with Session(planned(stops=stops)) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(1.0)
        assert session.io.done == []

        session.controller.feed(running(0.5), paused(1.0))
        async with asyncio.timeout(2):
            while session.io.done != ["write OUT#1", "wait"]:
                await asyncio.sleep(0)
        assert len(session.controller.starts) == 1

        session.io.released.set()
        await session.moving_to(2.0, starts=2)
        assert session.io.done == ["write OUT#1", "wait", "write OUT#2"]
        session.controller.feed(running(1.5), ended(2.0))

        assert (await result_of(travel)).outcome is TravelOutcome.ARRIVED


async def test_the_commands_at_the_end_run_before_the_travel_has_arrived():
    stops = [
        Stop(
            location=2.0, commands=[PlannedCommand(index=2, location=2.0, command=set_io("OUT#9"))]
        )
    ]
    async with Session(planned(stops=stops)) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(1.0), ended(2.0))

        await result_of(travel)

        assert session.io.done == ["write OUT#9"]


async def test_a_start_carries_only_the_outputs_ahead_of_the_robot():
    outputs = [output("OUT#1", 0.5), output("OUT#2", 1.5)]
    stops = [
        Stop(location=1.0, commands=[PlannedCommand(index=1, location=1.0, command=set_io("X"))])
    ]
    async with Session(planned(stops=stops, outputs=outputs)) as session:
        travel = asyncio.create_task(session.cursor.forward())
        first = await session.moving_to(1.0)
        session.controller.feed(running(0.6), paused(1.0))
        second = await session.moving_to(2.0, starts=2)
        session.controller.feed(running(1.6), ended(2.0))
        await result_of(travel)

        assert first.set_outputs == outputs
        assert second.set_outputs == [outputs[1]]


async def test_a_command_that_fails_is_raised_with_its_index_and_repeated_by_the_next_forward():
    stops = [
        Stop(
            location=0.0,
            commands=[
                PlannedCommand(index=0, location=0.0, command=set_io("OUT#1")),
                PlannedCommand(index=1, location=0.0, command=wait_for_io(timeout_ms=10)),
            ],
        )
    ]
    async with Session(planned(stops=stops)) as session:
        session.io.fail_wait = TimeoutError("IN#1 did not become true")
        with pytest.raises(CommandFailed, match="IN#1 did not become true") as failure:
            await result_of(session.cursor.forward())
        assert failure.value.index == 1
        assert session.controller.starts == []

        session.io.fail_wait = None
        session.io.released.set()
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)

        assert session.io.done == ["write OUT#1", "wait", "wait"]
        session.controller.feed(running(1.0), ended(2.0))
        await result_of(travel)


# -- Pause ---------------------------------------------------------------------------------------


async def test_a_pause_stops_the_robot_on_its_path_and_the_next_forward_goes_on():
    outputs = [output("OUT#1", 0.5), output("OUT#2", 1.5)]
    async with Session(planned(outputs=outputs)) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(0.4), running(0.8))
        async with asyncio.timeout(2):
            await session.cursor.reached(0.8)

        pausing = asyncio.create_task(session.cursor.pause())
        await session.controller.received(api.models.PauseMovementRequest)
        session.controller.feed(paused(0.9))
        await result_of(pausing)
        result = await result_of(travel)

        assert result.outcome is TravelOutcome.PAUSED
        assert result.location == 0.9

        travel = asyncio.create_task(session.cursor.forward())
        resumed = await session.moving_to(2.0, starts=2)
        assert resumed.set_outputs == [outputs[1]]
        session.controller.feed(running(1.2), ended(2.0))
        assert (await result_of(travel)).outcome is TravelOutcome.ARRIVED


async def test_a_pause_before_the_start_went_out_sends_nothing():
    async with Session(planned()) as session:
        await result_of(session.cursor.initialized())
        travel = asyncio.create_task(session.cursor.forward())
        await asyncio.sleep(0)  # the travel has asked for its start, the controller has not got it

        await result_of(session.cursor.pause())
        result = await result_of(travel)

        assert result.outcome is TravelOutcome.PAUSED
        assert result.location == 0.0
        assert session.controller.of(api.models.PauseMovementRequest) == []


async def test_a_pause_while_nothing_travels_does_nothing():
    async with Session(planned()) as session:
        await result_of(session.cursor.initialized())

        await result_of(session.cursor.pause())

        assert len(session.controller.requests) == 1  # the initialization


async def test_a_pause_ends_a_wait_and_the_next_forward_repeats_only_the_wait():
    stops = [
        Stop(
            location=0.0,
            commands=[
                PlannedCommand(index=0, location=0.0, command=set_io("OUT#1")),
                PlannedCommand(index=1, location=0.0, command=wait_for_io()),
            ],
        )
    ]
    async with Session(planned(stops=stops)) as session:
        travel = asyncio.create_task(session.cursor.forward())
        async with asyncio.timeout(2):
            while session.io.done != ["write OUT#1", "wait"]:
                await asyncio.sleep(0)

        await result_of(session.cursor.pause())
        assert (await result_of(travel)).outcome is TravelOutcome.PAUSED

        session.io.released.set()
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        assert session.io.done == ["write OUT#1", "wait", "wait"]
        session.controller.feed(running(1.0), ended(2.0))
        await result_of(travel)


# -- Progress and events -------------------------------------------------------------------------


async def test_progress_is_reported_as_the_robot_moves():
    async with Session(planned()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)

        session.controller.feed(running(0.7))
        assert await result_of(session.cursor.progressed()) == 0.7
        session.controller.feed(running(1.2), ended(2.0))
        await result_of(travel)


async def test_events_name_every_command_started_and_passed_once_and_in_order():
    stops = [
        Stop(location=0.0, commands=[PlannedCommand(index=0, location=0.0, command=set_io("A"))]),
        Stop(location=2.0, commands=[PlannedCommand(index=5, location=2.0, command=set_io("B"))]),
    ]
    passing = [
        PlannedCommand(index=2, location=0.5, command=set_io("C")),
        PlannedCommand(index=3, location=0.6, command=api.models.MarkerCommand(name="M")),
        PlannedCommand(index=4, location=1.5, command=set_io("D")),
    ]
    async with Session(planned(stops=stops, passing=passing)) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        # One frame jumps over two commands; the robot then reports the same place twice.
        session.controller.feed(running(0.3), running(0.9), running(0.9), running(1.7), ended(2.0))
        await result_of(travel)

        events = [session.cursor.events.get_nowait() for _ in range(session.cursor.events.qsize())]
        assert events == [
            CommandStarted(index=0, location=0.0),
            CommandPassed(index=2, location=0.9),
            CommandPassed(index=3, location=0.9),
            MarkerReached(index=3, location=0.9, name="M"),
            CommandPassed(index=4, location=1.7),
            CommandStarted(index=5, location=2.0),
        ]


# -- Markers -------------------------------------------------------------------------------------


def markers() -> PlannedCommandRoutine:
    """A marker at the start, one the robot passes at 0.5, and one at the end."""
    return planned(
        stops=[
            Stop(
                location=0.0,
                commands=[
                    PlannedCommand(
                        index=0, location=0.0, command=api.models.MarkerCommand(name="begin")
                    )
                ],
            ),
            Stop(
                location=2.0,
                commands=[
                    PlannedCommand(
                        index=4, location=2.0, command=api.models.MarkerCommand(name="done")
                    )
                ],
            ),
        ],
        passing=[
            PlannedCommand(index=2, location=0.5, command=api.models.MarkerCommand(name="seam"))
        ],
    )


async def test_a_marker_is_reached_where_the_robot_stands_and_where_it_passes():
    async with Session(markers()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(0.7), ended(2.0))
        await result_of(travel)

        reached = [event for event in session.events() if isinstance(event, MarkerReached)]
        assert reached == [
            MarkerReached(index=0, location=0.0, name="begin"),
            MarkerReached(index=2, location=0.7, name="seam"),
            MarkerReached(index=4, location=2.0, name="done"),
        ]


async def test_a_marker_is_not_reached_going_backward_and_again_going_forward_after_it():
    async with Session(markers()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(0.7), ended(2.0))
        await result_of(travel)
        session.events()

        travel = asyncio.create_task(session.cursor.backward())
        await session.moving_to(0.0, starts=2, backward=True)
        session.controller.feed(running(0.3), paused(0.0))
        await result_of(travel)
        assert session.events() == []

        travel = asyncio.create_task(session.cursor.forward(to=1.0))
        await session.moving_to(1.0, starts=3)
        session.controller.feed(running(0.7), paused(1.0))
        await result_of(travel)
        reached = [event for event in session.events() if isinstance(event, MarkerReached)]
        assert reached == [
            MarkerReached(index=0, location=0.0, name="begin"),
            MarkerReached(index=2, location=0.7, name="seam"),
        ]


# -- Outputs at standstill -----------------------------------------------------------------------


def outputs_in_passing() -> PlannedCommandRoutine:
    """An output and a marker at 0.5, an output at 1.5, and a wait at 1.0."""
    return planned(
        stops=[
            Stop(
                location=1.0,
                commands=[PlannedCommand(index=3, location=1.0, command=wait_for_io())],
            )
        ],
        outputs=[output("OUT#1", 0.5), output("OUT#2", 1.5)],
        passing=[
            PlannedCommand(index=1, location=0.5, command=set_io("OUT#1")),
            PlannedCommand(index=2, location=0.5, command=api.models.MarkerCommand(name="M")),
            PlannedCommand(index=4, location=1.5, command=set_io("OUT#2")),
        ],
    )


async def test_at_standstill_the_robot_stops_at_every_output_and_marker_and_the_cursor_runs_it():
    async with Session(outputs_in_passing(), output_mode=OutputMode.AT_STANDSTILL) as session:
        session.io.released.set()
        travel = asyncio.create_task(session.cursor.forward())
        for number, target in enumerate((0.5, 1.0, 1.5, 2.0), start=1):
            start = await session.moving_to(target, starts=number)
            assert start.set_outputs is None
            session.controller.feed(
                running(target - 0.2), ended(target) if target == 2.0 else paused(target)
            )
        await result_of(travel)

        assert session.io.done == ["write OUT#1", "wait", "write OUT#2"]
        assert session.events() == [
            CommandStarted(index=1, location=0.5),
            CommandStarted(index=2, location=0.5),
            MarkerReached(index=2, location=0.5, name="M"),
            CommandStarted(index=3, location=1.0),
            CommandStarted(index=4, location=1.5),
        ]


async def test_at_standstill_a_backward_travel_stops_at_an_output_as_in_passing():
    routine = outputs_in_passing()
    async with Session(routine, output_mode=OutputMode.AT_STANDSTILL) as session:
        session.io.released.set()
        travel = asyncio.create_task(session.cursor.forward())
        for number, target in enumerate((0.5, 1.0, 1.5, 2.0), start=1):
            await session.moving_to(target, starts=number)
            session.controller.feed(
                running(target - 0.2), ended(target) if target == 2.0 else paused(target)
            )
        await result_of(travel)

        travel = asyncio.create_task(session.cursor.backward())
        await session.moving_to(1.5, starts=5, backward=True)
        session.controller.feed(running(1.7), paused(1.5))
        result = await result_of(travel)

        assert result.outcome is TravelOutcome.AT_IO
        assert result.pending == (routine.passing[2],)


# -- Errors --------------------------------------------------------------------------------------


async def test_an_error_of_the_controller_fails_the_travel_and_the_session():
    async with Session(planned()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(0.4))
        async with asyncio.timeout(2):
            await session.cursor.reached(0.4)

        session.controller.report(api.models.MovementErrorResponse(message="Joint limit exceeded"))

        with pytest.raises(ErrorDuringMovement, match="Joint limit exceeded"):
            await result_of(travel)
        with pytest.raises(ErrorDuringMovement, match="Joint limit exceeded"):
            await result_of(session.cursor.forward())


async def test_a_start_the_controller_rejects_fails_the_travel_and_the_session():
    async with Session(planned()) as session:
        session.controller.start_message = "no trajectory is initialized"

        with pytest.raises(MovementRequestRejected, match="no trajectory is initialized"):
            await result_of(session.cursor.forward())
        await result_of(session.controller.closed.wait())


async def test_a_robot_that_stops_before_its_target_without_a_pause_interrupts_the_travel():
    async with Session(planned()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)

        session.controller.feed(running(0.4), paused(0.6))

        with pytest.raises(MotionInterrupted, match="0.600"):
            await result_of(travel)


# -- Arrival, robustly ---------------------------------------------------------------------------


async def test_reports_of_another_trajectory_are_ignored():
    async with Session(planned()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)

        session.controller.feed(running(1.9, "previous"), running(0.2))
        assert await result_of(session.cursor.progressed()) == 0.2
        session.controller.feed(ended(2.0))
        assert (await result_of(travel)).outcome is TravelOutcome.ARRIVED


async def test_a_robot_seen_running_that_stands_at_the_targets_joints_without_a_report_has_arrived():
    async with Session(planned()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)

        session.controller.feed(running(1.2), standing(END))

        result = await result_of(travel)
        assert result.outcome is TravelOutcome.ARRIVED
        assert result.location == 2.0


async def test_a_robot_never_reported_running_has_arrived_at_joints_it_could_not_stand_at_before():
    async with Session(planned()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)

        session.controller.feed(standing(START), standing(END))

        assert (await result_of(travel)).outcome is TravelOutcome.ARRIVED


async def test_a_round_trip_never_reported_running_has_arrived_once_its_planned_time_has_passed(
    monkeypatch,
):
    monkeypatch.setattr(cursor_module, "MIN_RUN_MARGIN", 0.05)
    round_trip = [START, MIDDLE, START]
    async with Session(planned(joints=round_trip)) as session:
        # Instead of the trajectory's 2 s.
        monkeypatch.setattr(session.cursor._current(), "_planned_time", lambda start, target: 0.05)
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)

        session.controller.feed(standing(START))
        await asyncio.sleep(0.02)
        assert not travel.done()  # it stands at the target's joints, but it may not have left yet

        assert (await result_of(travel)).outcome is TravelOutcome.ARRIVED


async def test_a_robot_seen_running_that_stands_elsewhere_without_a_report_interrupts_the_travel():
    async with Session(planned()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)

        session.controller.feed(running(1.2), standing(MIDDLE))

        with pytest.raises(MotionInterrupted):
            await result_of(travel)


async def test_an_arrival_that_is_not_seen_in_time_fails_the_travel(monkeypatch):
    monkeypatch.setattr(cursor_module, "ARRIVAL_DEADLINE_FACTOR", 0.0)
    monkeypatch.setattr(cursor_module, "ARRIVAL_DEADLINE_MARGIN", 0.05)
    async with Session(planned()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(0.4))

        with pytest.raises(ArrivalNotSeen, match="2.000"):
            await result_of(travel)
        # Nobody follows the robot any more: closing the connection stops it.
        await result_of(session.controller.closed.wait())


async def test_a_slower_speed_gives_the_arrival_more_time(monkeypatch):
    monkeypatch.setattr(cursor_module, "ARRIVAL_DEADLINE_FACTOR", 1.0)
    monkeypatch.setattr(cursor_module, "ARRIVAL_DEADLINE_MARGIN", 0.05)
    async with Session(planned()) as session:
        await result_of(session.cursor.initialized())
        monkeypatch.setattr(session.cursor._current(), "_planned_time", lambda start, target: 0.05)
        session.cursor.set_speed(10)
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(0.4))

        await asyncio.sleep(0.2)  # the planned time and the margin have passed
        assert not travel.done()
        session.controller.feed(ended(2.0))
        assert (await result_of(travel)).outcome is TravelOutcome.ARRIVED


# -- Stop ----------------------------------------------------------------------------------------


async def test_a_stop_pauses_a_moving_robot_and_closes_only_once_it_stands():
    async with Session(planned()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(0.4))
        async with asyncio.timeout(2):
            await session.cursor.reached(0.4)

        stopping = asyncio.create_task(session.cursor.stop())
        await session.controller.received(api.models.PauseMovementRequest)
        assert not session.controller.closed.is_set()

        session.controller.feed(paused(0.5))
        await result_of(stopping)
        await result_of(session.controller.closed.wait())

        assert (await result_of(travel)).outcome is TravelOutcome.PAUSED


async def test_a_stop_of_a_standing_robot_closes_without_a_pause():
    async with Session(planned()) as session:
        await result_of(session.cursor.initialized())

        await result_of(session.cursor.stop())
        await result_of(session.controller.closed.wait())

        assert session.controller.of(api.models.PauseMovementRequest) == []


async def test_a_stop_closes_also_when_the_robot_is_not_seen_standing_in_time():
    async with Session(planned()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(0.4))

        await result_of(session.cursor.stop(standstill_timeout=0.05))
        await result_of(session.controller.closed.wait())

        with pytest.raises(ErrorDuringMovement):
            await result_of(travel)


# -- A session on a motion group -----------------------------------------------------------------


class FakeMotionGroup:
    """What a session needs of a motion group: loading, the execution and the states."""

    _cell = "cell"
    _controller_id = "controller"

    def __init__(self, controller: FakeController):
        self.controller = controller
        self.loaded: list[tuple[api.models.JointTrajectory, str | None]] = []
        self.unloaded: list[str] = []
        self._api_client = self
        self.trajectory_execution_api = self
        self.trajectory_caching_api = self

    async def _load_planned_motion(self, joint_trajectory, tcp) -> str:
        self.loaded.append((joint_trajectory, tcp))
        return f"traj-{len(self.loaded)}"

    async def _prismatic_joints(self):
        return None

    def stream_state(self):
        return self.controller.states()

    async def execute_trajectory(self, cell, controller, client_request_generator) -> None:
        self.controller.closed.clear()
        await self.controller.serve_generator(client_request_generator)

    async def delete_trajectory(self, cell, controller, trajectory) -> None:
        self.unloaded.append(trajectory)


async def test_a_session_loads_the_trajectory_holds_it_and_removes_it_again():
    controller = FakeController()
    motion_group = FakeMotionGroup(controller)
    routine = planned()

    async with attach_command_routine(motion_group, routine, FakeIO()) as cursor:
        assert motion_group.loaded == [(routine.legs[0].joint_trajectory, "Flange")]
        assert isinstance(controller.requests[0], api.models.InitializeMovementRequest)
        travel = asyncio.create_task(cursor.forward())
        await controller.received(api.models.StartMovementRequest)
        controller.feed(running(1.0), ended(2.0))
        await result_of(travel)
        assert motion_group.unloaded == []

    assert controller.closed.is_set()
    assert motion_group.unloaded == [TRAJECTORY]


async def test_a_session_left_while_the_robot_moves_pauses_it_first():
    controller = FakeController()
    motion_group = FakeMotionGroup(controller)

    async def answer_the_pause() -> None:
        await controller.received(api.models.PauseMovementRequest)
        controller.feed(paused(0.5))

    with pytest.raises(RuntimeError, match="caller gives up"):
        async with attach_command_routine(motion_group, planned(), FakeIO()) as cursor:
            travel = asyncio.create_task(cursor.forward())
            await controller.received(api.models.StartMovementRequest)
            controller.feed(running(0.4))
            await cursor.reached(0.4)
            answering = asyncio.create_task(answer_the_pause())
            raise RuntimeError("caller gives up")

    await result_of(answering)
    assert (await result_of(travel)).outcome is TravelOutcome.PAUSED
    assert controller.closed.is_set()
    assert motion_group.unloaded == [TRAJECTORY]


async def test_a_session_whose_start_is_refused_removes_the_trajectory_again():
    refusal = api.models.InitializeMovementResponse(message="Robot is not at the start")
    motion_group = FakeMotionGroup(FakeController(initialize=refusal))

    with pytest.raises(InitMovementFailed):
        async with attach_command_routine(motion_group, planned(), FakeIO()):
            pytest.fail("the session must not open")

    assert motion_group.unloaded == [TRAJECTORY]


# -- Speed ---------------------------------------------------------------------------------------


def _kinds(controller: FakeController) -> list[str]:
    return [type(request).__name__ for request in controller.requests[1:]]


async def test_a_speed_change_reaches_a_moving_robot_without_a_new_start():
    async with Session(planned()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(0.4))

        session.cursor.set_speed(30)
        (speed,) = await session.controller.received(api.models.PlaybackSpeedRequest)

        assert speed.playback_speed_in_percent == 30
        assert session.cursor.speed == 30
        assert _kinds(session.controller) == ["StartMovementRequest", "PlaybackSpeedRequest"]
        session.controller.feed(running(1.0), ended(2.0))
        assert (await result_of(travel)).outcome is TravelOutcome.ARRIVED


async def test_every_start_after_a_speed_change_is_preceded_by_the_speed():
    stops = [
        Stop(location=1.0, commands=[PlannedCommand(index=1, location=1.0, command=set_io("X"))])
    ]
    async with Session(planned(stops=stops)) as session:
        await result_of(session.cursor.initialized())
        session.cursor.set_speed(50)
        await session.controller.received(api.models.PlaybackSpeedRequest)
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(1.0)
        session.controller.feed(running(0.5), paused(1.0))
        await session.moving_to(2.0, starts=2)
        session.controller.feed(running(1.5), ended(2.0))
        await result_of(travel)

        requests = session.controller.requests
        for position, request in enumerate(requests):
            if isinstance(request, api.models.StartMovementRequest):
                before = requests[position - 1]
                assert isinstance(before, api.models.PlaybackSpeedRequest)
                assert before.playback_speed_in_percent == 50
        assert len(session.controller.starts) == 2


async def test_a_speed_change_does_not_take_the_place_of_a_start_that_has_not_gone_out():
    async with Session(planned()) as session:
        await result_of(session.cursor.initialized())
        travel = asyncio.create_task(session.cursor.forward())
        await asyncio.sleep(0)  # the travel has asked for its start, the controller has not got it
        session.cursor.set_speed(20)

        await session.moving_to(2.0)
        speeds = session.controller.of(api.models.PlaybackSpeedRequest)
        assert [speed.playback_speed_in_percent for speed in speeds][-1] == 20
        session.controller.feed(running(1.0), ended(2.0))
        await result_of(travel)


@pytest.mark.parametrize("percent", [0, 101, -5])
async def test_a_speed_outside_one_to_a_hundred_percent_is_refused(percent):
    async with Session(planned()) as session:
        await result_of(session.cursor.initialized())
        with pytest.raises(ValueError):
            session.cursor.set_speed(percent)
        assert session.cursor.speed is None


# -- Pause on IO ---------------------------------------------------------------------------------


async def test_a_condition_that_becomes_true_holds_the_robot_until_it_clears():
    async with Session(planned(pauses_on_io=[pause_on_io(3, 0.5)])) as session:
        session.io.set_input("GUARD", False)
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(0.7))
        await result_of(session.cursor.reached(0.7))

        session.io.set_input("GUARD", True)
        await session.controller.received(api.models.PauseMovementRequest)
        session.controller.feed(paused(0.9))
        assert await result_of(session.cursor.events.get()) == HeldOnIO(3, 0.9)
        assert not travel.done()

        session.io.set_input("GUARD", False)
        await session.moving_to(2.0, starts=2)
        assert await result_of(session.cursor.events.get()) == ReleasedFromIO(3, 0.9)
        session.controller.feed(running(1.5), ended(2.0))

        assert (await result_of(travel)).outcome is TravelOutcome.ARRIVED


async def test_a_condition_does_not_apply_before_the_robot_reached_its_location():
    async with Session(planned(pauses_on_io=[pause_on_io(3, 1.5)])) as session:
        session.io.set_input("GUARD", True)
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(1.0))
        await result_of(session.cursor.reached(1.0))
        await asyncio.sleep(0.05)
        assert not session.controller.of(api.models.PauseMovementRequest)

        session.controller.feed(running(1.6))
        await session.controller.received(api.models.PauseMovementRequest)
        session.controller.feed(paused(1.7))
        assert await result_of(session.cursor.events.get()) == HeldOnIO(3, 1.7)

        session.io.set_input("GUARD", False)
        await session.moving_to(2.0, starts=2)
        session.controller.feed(running(1.9), ended(2.0))
        assert (await result_of(travel)).outcome is TravelOutcome.ARRIVED


async def test_a_condition_that_is_true_where_the_robot_stands_keeps_it_standing():
    async with Session(planned(pauses_on_io=[pause_on_io(0, 0.0)])) as session:
        session.io.set_input("GUARD", True)
        travel = asyncio.create_task(session.cursor.forward())

        assert await result_of(session.cursor.events.get()) == HeldOnIO(0, 0.0)
        assert not session.controller.starts

        session.io.set_input("GUARD", False)
        await session.moving_to(2.0)
        session.controller.feed(running(1.0), ended(2.0))
        assert (await result_of(travel)).outcome is TravelOutcome.ARRIVED


async def test_a_robot_that_arrives_while_the_pause_is_on_its_way_is_not_held():
    async with Session(planned(pauses_on_io=[pause_on_io(3, 0.5)])) as session:
        session.io.set_input("GUARD", False)
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(1.9))
        await result_of(session.cursor.reached(1.9))

        session.io.set_input("GUARD", True)
        await session.controller.received(api.models.PauseMovementRequest)
        session.controller.feed(ended(2.0))

        assert (await result_of(travel)).outcome is TravelOutcome.ARRIVED
        assert session.cursor.events.empty()


async def test_a_pause_while_the_robot_is_held_ends_the_travel_and_the_next_forward_holds_again():
    async with Session(planned(pauses_on_io=[pause_on_io(0, 0.0)])) as session:
        session.io.set_input("GUARD", True)
        travel = asyncio.create_task(session.cursor.forward())
        assert await result_of(session.cursor.events.get()) == HeldOnIO(0, 0.0)

        await result_of(session.cursor.pause())

        assert (await result_of(travel)).outcome is TravelOutcome.PAUSED
        assert not session.controller.starts
        again = asyncio.create_task(session.cursor.forward())
        assert await result_of(session.cursor.events.get()) == HeldOnIO(0, 0.0)
        session.io.set_input("GUARD", False)
        await session.moving_to(2.0)
        session.controller.feed(running(1.0), ended(2.0))
        assert (await result_of(again)).outcome is TravelOutcome.ARRIVED


async def test_a_condition_that_cannot_be_watched_pauses_the_robot_and_fails_its_command():
    async with Session(planned(pauses_on_io=[pause_on_io(3, 0.5)])) as session:
        session.io.set_input("GUARD", False)
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(0.7))
        await result_of(session.cursor.reached(0.7))

        session.io.fail_inputs(RuntimeError("the input stream is gone"))
        await session.controller.received(api.models.PauseMovementRequest)
        session.controller.feed(paused(0.9))

        with pytest.raises(CommandFailed, match="input stream is gone") as failure:
            await result_of(travel)
        assert failure.value.index == 3
        assert session.cursor.location == 0.9


async def test_a_robot_that_does_not_stop_for_a_pause_on_io_ends_the_session(monkeypatch):
    monkeypatch.setattr(cursor_module, "PAUSE_TIMEOUT", 0.05)
    async with Session(planned(pauses_on_io=[pause_on_io(3, 0.5)])) as session:
        session.io.set_input("GUARD", False)
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(0.7))
        await result_of(session.cursor.reached(0.7))

        session.io.set_input("GUARD", True)
        await session.controller.received(api.models.PauseMovementRequest)

        with pytest.raises(PauseFailed):
            await result_of(travel)
        await result_of(session.controller.closed.wait())
        with pytest.raises(PauseFailed):
            await session.cursor.forward()


# -- Several legs --------------------------------------------------------------------------------

SECOND = "traj-2"


def two_legs(**schedule) -> PlannedCommandRoutine:
    """Two motions, each a leg with its own TCP; the second trajectory counts from 0 again."""
    return PlannedCommandRoutine(
        legs=[
            Leg(joint_trajectory=trajectory([START, MIDDLE]), tcp="Flange"),
            Leg(joint_trajectory=trajectory([MIDDLE, END]), tcp="Gripper"),
        ],
        stops=schedule.get("stops", []),
        set_outputs=schedule.get("outputs", []),
        passing=schedule.get("passing", []),
    )


def initializations(session: Session) -> list[tuple[str, float]]:
    return [
        (request.trajectory.id, request.initial_location)
        for request in session.controller.of(api.models.InitializeMovementRequest)
    ]


async def at_the_end_of_two_legs(session: Session) -> None:
    travel = asyncio.create_task(session.cursor.forward())
    await session.moving_to(1.0)
    session.controller.feed(running(0.5), ended(1.0))
    await session.moving_to(1.0, starts=2)
    session.controller.feed(running(0.5, SECOND), ended(1.0, SECOND))
    await result_of(travel)
    session.events()


async def test_forward_enters_the_next_leg_where_the_robot_stands_and_goes_on_with_its_trajectory():
    async with Session(two_legs()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(1.0)
        session.controller.feed(running(0.5), ended(1.0))

        await session.moving_to(1.0, starts=2)
        assert session.cursor.leg == 1
        session.controller.feed(running(0.5, SECOND))
        assert await result_of(session.cursor.progressed()) == 1.5
        session.controller.feed(ended(1.0, SECOND))
        result = await result_of(travel)

        assert (result.outcome, result.location) == (TravelOutcome.ARRIVED, 2.0)
        assert initializations(session) == [(TRAJECTORY, 0.0), (SECOND, 0.0)]
        kinds = [type(request).__name__ for request in session.controller.requests]
        assert kinds == [
            "InitializeMovementRequest",
            "StartMovementRequest",
            "InitializeMovementRequest",
            "StartMovementRequest",
        ]
        assert session.events() == [ChangingLeg(1, 1.0), LegChanged(1, 1.0)]


async def test_the_commands_where_two_legs_meet_run_once_before_the_next_leg_is_entered():
    stops = [
        Stop(location=1.0, commands=[PlannedCommand(index=1, location=1.0, command=set_io("A"))])
    ]
    async with Session(two_legs(stops=stops)) as session:
        await at_the_end_of_two_legs(session)

        assert session.io.done == ["write A"]


async def test_the_events_where_two_legs_meet_are_the_command_then_the_change():
    stops = [
        Stop(location=1.0, commands=[PlannedCommand(index=1, location=1.0, command=set_io("A"))])
    ]
    async with Session(two_legs(stops=stops)) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(1.0)
        session.controller.feed(running(0.5), ended(1.0))
        await session.moving_to(1.0, starts=2)

        assert session.events() == [CommandStarted(1, 1.0), ChangingLeg(1, 1.0), LegChanged(1, 1.0)]
        session.controller.feed(running(0.5, SECOND), ended(1.0, SECOND))
        await result_of(travel)


async def test_a_start_carries_the_outputs_of_its_leg_at_the_locations_of_its_trajectory():
    outputs = [output("OUT#1", 0.5), output("OUT#2", 1.5)]
    async with Session(two_legs(outputs=outputs)) as session:
        travel = asyncio.create_task(session.cursor.forward())
        first = await session.moving_to(1.0)
        session.controller.feed(running(0.5), ended(1.0))
        second = await session.moving_to(1.0, starts=2)
        session.controller.feed(running(0.5, SECOND), ended(1.0, SECOND))
        await result_of(travel)

        assert first.set_outputs == [outputs[0]]
        assert second.set_outputs == [output("OUT#2", 0.5)]


async def test_a_speed_precedes_the_start_on_the_connection_of_every_leg():
    async with Session(two_legs()) as session:
        session.cursor.set_speed(40)
        await at_the_end_of_two_legs(session)

        requests = session.controller.requests
        before_a_start = [
            requests[position - 1]
            for position, request in enumerate(requests)
            if isinstance(request, api.models.StartMovementRequest)
        ]
        assert before_a_start == [api.models.PlaybackSpeedRequest(playback_speed_in_percent=40)] * 2


async def test_a_late_report_of_the_leg_before_is_no_arrival_on_the_next():
    async with Session(two_legs()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(1.0)
        session.controller.feed(running(0.5), ended(1.0))
        await session.moving_to(1.0, starts=2)

        session.controller.feed(ended(1.0), ended(1.0))
        await asyncio.sleep(0.05)
        assert not travel.done()
        assert session.cursor.location == 1.0

        session.controller.feed(running(0.5, SECOND), ended(1.0, SECOND))
        assert (await result_of(travel)).location == 2.0


async def test_forward_to_where_two_legs_meet_stays_on_the_leg_and_a_step_enters_the_next():
    async with Session(two_legs()) as session:
        travel = asyncio.create_task(session.cursor.forward(to=1.0))
        await session.moving_to(1.0)
        session.controller.feed(running(0.5), ended(1.0))
        await result_of(travel)
        assert session.cursor.leg == 0
        assert initializations(session) == [(TRAJECTORY, 0.0)]

        travel = asyncio.create_task(session.cursor.step())
        await session.moving_to(1.0, starts=2)
        session.controller.feed(running(0.5, SECOND), ended(1.0, SECOND))
        assert (await result_of(travel)).location == 2.0


async def test_backward_enters_the_leg_before_at_its_end():
    async with Session(two_legs()) as session:
        await at_the_end_of_two_legs(session)

        travel = asyncio.create_task(session.cursor.backward())
        await session.moving_to(0.0, starts=3, backward=True)
        session.controller.feed(running(0.5, SECOND), paused(0.0, SECOND))
        await session.moving_to(0.0, starts=4, backward=True)
        assert session.cursor.leg == 0
        session.controller.feed(running(0.5), paused(0.0))
        result = await result_of(travel)

        assert (result.outcome, result.location) == (TravelOutcome.ARRIVED, 0.0)
        assert initializations(session)[2:] == [(TRAJECTORY, 1.0)]
        assert session.events() == [ChangingLeg(0, 1.0), LegChanged(0, 1.0)]


async def test_backward_stops_at_an_output_where_two_legs_meet_before_it_changes_the_leg():
    stops = [
        Stop(location=1.0, commands=[PlannedCommand(index=1, location=1.0, command=set_io("A"))])
    ]
    routine = two_legs(stops=stops)
    async with Session(routine) as session:
        await at_the_end_of_two_legs(session)

        travel = asyncio.create_task(session.cursor.backward())
        await session.moving_to(0.0, starts=3, backward=True)
        session.controller.feed(running(0.5, SECOND), paused(0.0, SECOND))
        result = await result_of(travel)

        assert result.outcome is TravelOutcome.AT_IO
        assert result.pending == (stops[0].commands[0],)
        assert session.cursor.leg == 1
        travel = asyncio.create_task(session.cursor.backward())
        await session.moving_to(0.0, starts=4, backward=True)
        session.controller.feed(running(0.5), paused(0.0))
        assert (await result_of(travel)).outcome is TravelOutcome.ARRIVED


async def test_a_pause_while_the_next_leg_is_entered_ends_the_travel_before_it_moves_on():
    async with Session(two_legs()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(1.0)
        session.controller.initialize_gate = asyncio.Event()
        session.controller.feed(running(0.5), ended(1.0))
        await session.controller.received(api.models.InitializeMovementRequest, 2)

        pausing = asyncio.create_task(session.cursor.pause())
        await asyncio.sleep(0.02)
        assert not pausing.done()
        session.controller.initialize_gate.set()
        await result_of(pausing)
        result = await result_of(travel)

        assert (result.outcome, result.location) == (TravelOutcome.PAUSED, 1.0)
        assert len(session.controller.starts) == 1
        assert session.cursor.leg == 1
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(1.0, starts=2)
        session.controller.feed(running(0.5, SECOND), ended(1.0, SECOND))
        assert (await result_of(travel)).location == 2.0


async def test_a_leg_the_controller_refuses_fails_the_travel_and_the_session():
    controller = FakeController()
    controller.refused[SECOND] = "Robot is not at the start"
    async with Session(two_legs(), controller) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(1.0)
        session.controller.feed(running(0.5), ended(1.0))

        with pytest.raises(InitMovementFailed):
            await result_of(travel)
        with pytest.raises(InitMovementFailed):
            await result_of(session.cursor.forward())


async def test_a_second_trajectory_that_counts_on_from_the_first_lies_at_the_same_locations():
    legs = [
        Leg(joint_trajectory=trajectory([START, MIDDLE]), tcp="Flange"),
        Leg(
            joint_trajectory=api.models.JointTrajectory(
                joint_positions=[MIDDLE, END], times=[0.0, 1.0], locations=[1.0, 2.0]
            ),
            tcp="Gripper",
        ),
    ]
    routine = PlannedCommandRoutine(legs=legs, stops=[], set_outputs=[], passing=[])
    async with Session(routine) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(1.0)
        session.controller.feed(running(0.5), ended(1.0))
        await session.moving_to(2.0, starts=2)
        session.controller.feed(running(1.5, SECOND), ended(2.0, SECOND))

        assert (await result_of(travel)).location == 2.0
        assert initializations(session) == [(TRAJECTORY, 0.0), (SECOND, 1.0)]


async def test_a_session_loads_every_leg_with_its_tcp_and_removes_them_all_again():
    controller = FakeController()
    motion_group = FakeMotionGroup(controller)
    routine = two_legs()

    async with attach_command_routine(motion_group, routine, FakeIO()) as cursor:
        assert [tcp for _, tcp in motion_group.loaded] == ["Flange", "Gripper"]
        travel = asyncio.create_task(cursor.forward())
        await controller.received(api.models.StartMovementRequest)
        controller.feed(running(0.5), ended(1.0))
        await controller.received(api.models.StartMovementRequest, 2)
        controller.feed(running(0.5, SECOND), ended(1.0, SECOND))
        await result_of(travel)

    assert controller.closed.is_set()
    assert motion_group.unloaded == [TRAJECTORY, SECOND]


def test_a_routine_needs_a_trajectory_id_for_every_leg():
    async def construct() -> None:
        controller = FakeController()
        CommandRoutineCursor(
            two_legs(),
            trajectory_ids=[TRAJECTORY],
            execute=controller.serve_generator,
            motion_group_state_stream=controller.states,
            io=FakeIO(),
        )

    with pytest.raises(ValueError, match="2 legs"):
        asyncio.run(construct())


# -- Pause and stop at the wrong moment ----------------------------------------------------------


async def test_a_pause_right_after_a_travel_was_asked_for_lets_nothing_move():
    async with Session(planned()) as session:
        await result_of(session.cursor.initialized())
        travel = asyncio.create_task(session.cursor.forward())
        pausing = asyncio.create_task(session.cursor.pause())

        await result_of(pausing)
        assert (await result_of(travel)).outcome is TravelOutcome.PAUSED
        await asyncio.sleep(0.05)
        assert session.controller.starts == []


async def test_a_pause_while_a_pause_on_io_is_read_lets_nothing_move(monkeypatch):
    async with Session(planned(pauses_on_io=[pause_on_io(0, 0.0)])) as session:
        reading = asyncio.Event()
        read = asyncio.Event()

        async def holds(condition) -> bool:
            reading.set()
            await read.wait()
            return False

        monkeypatch.setattr(session.io, "holds", holds)
        travel = asyncio.create_task(session.cursor.forward())
        await result_of(reading.wait())

        pausing = asyncio.create_task(session.cursor.pause())
        await asyncio.sleep(0)
        read.set()
        await result_of(pausing)

        assert (await result_of(travel)).outcome is TravelOutcome.PAUSED
        await asyncio.sleep(0.05)
        assert session.controller.starts == []


async def test_a_start_taken_back_while_its_speed_is_sent_does_not_go_out():
    async with Session(planned()) as session:
        await result_of(session.cursor.initialized())
        session.cursor.set_speed(50)
        await session.controller.received(api.models.PlaybackSpeedRequest)
        session.controller.speed_gate = asyncio.Event()
        travel = asyncio.create_task(session.cursor.forward())
        await session.controller.received(api.models.PlaybackSpeedRequest, 2)

        await result_of(session.cursor.pause())
        assert (await result_of(travel)).outcome is TravelOutcome.PAUSED
        session.controller.speed_gate.set()
        await asyncio.sleep(0.05)

        assert session.controller.starts == []


async def test_a_travel_that_is_cancelled_pauses_the_robot():
    async with Session(planned()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(0.4))
        await result_of(session.cursor.reached(0.4))

        travel.cancel()
        await session.controller.received(api.models.PauseMovementRequest)
        session.controller.feed(paused(0.5))
        with pytest.raises(asyncio.CancelledError):
            await result_of(travel)

        again = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0, starts=2)
        session.controller.feed(running(1.0), ended(2.0))
        assert (await result_of(again)).outcome is TravelOutcome.ARRIVED


async def test_a_stop_before_the_initialization_is_answered_lets_no_command_run():
    stops = [
        Stop(location=0.0, commands=[PlannedCommand(index=0, location=0.0, command=set_io("A"))])
    ]
    controller = FakeController()
    controller.initialize_gate = asyncio.Event()
    async with Session(planned(stops=stops), controller) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await controller.received(api.models.InitializeMovementRequest)

        await result_of(session.cursor.stop(standstill_timeout=0.05))
        controller.initialize_gate.set()

        with pytest.raises(ErrorDuringMovement):
            await result_of(travel)
        assert session.io.done == []


async def test_a_second_travel_before_the_initialization_is_answered_is_refused():
    controller = FakeController()
    controller.initialize_gate = asyncio.Event()
    async with Session(planned(), controller) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await controller.received(api.models.InitializeMovementRequest)

        with pytest.raises(RuntimeError, match="already travelling"):
            await session.cursor.forward()

        controller.initialize_gate.set()
        await session.moving_to(2.0)
        session.controller.feed(running(1.0), ended(2.0))
        assert (await result_of(travel)).outcome is TravelOutcome.ARRIVED


async def test_an_error_of_the_controller_during_a_wait_ends_the_wait_and_runs_nothing_more():
    stops = [
        Stop(
            location=0.0,
            commands=[
                PlannedCommand(index=0, location=0.0, command=wait_for_io()),
                PlannedCommand(index=1, location=0.0, command=set_io("A")),
            ],
        )
    ]
    async with Session(planned(stops=stops)) as session:
        travel = asyncio.create_task(session.cursor.forward())
        async with asyncio.timeout(2):
            while session.io.done != ["wait"]:
                await asyncio.sleep(0)

        session.controller.report(api.models.MovementErrorResponse(message="Emergency stop"))

        with pytest.raises(ErrorDuringMovement, match="Emergency stop"):
            await result_of(travel)
        assert session.io.done == ["wait"]


async def test_an_error_of_the_controller_where_two_legs_meet_keeps_the_next_leg_closed():
    stops = [
        Stop(location=1.0, commands=[PlannedCommand(index=1, location=1.0, command=wait_for_io())])
    ]
    async with Session(two_legs(stops=stops)) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(1.0)
        session.controller.feed(running(0.5), ended(1.0))
        async with asyncio.timeout(2):
            while session.io.done != ["wait"]:
                await asyncio.sleep(0)

        session.controller.report(api.models.MovementErrorResponse(message="Emergency stop"))

        with pytest.raises(ErrorDuringMovement, match="Emergency stop"):
            await result_of(travel)
        assert len(initializations(session)) == 1


# -- Just before a location ----------------------------------------------------------------------


async def test_a_stop_just_ahead_of_where_the_robot_was_paused_is_not_skipped():
    stops = [
        Stop(location=1.0, commands=[PlannedCommand(index=1, location=1.0, command=set_io("A"))])
    ]
    async with Session(planned(stops=stops)) as session:
        await session.gone_forward_to(0.999)

        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(1.0, starts=2)
        session.controller.feed(running(0.9995), paused(1.0))
        await session.moving_to(2.0, starts=3)
        assert session.io.done == ["write A"]
        session.controller.feed(running(1.5), ended(2.0))
        await result_of(travel)


async def test_a_robot_paused_just_before_two_legs_meet_goes_there_before_the_next_leg():
    async with Session(two_legs()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(1.0)
        session.controller.feed(running(0.9))
        await result_of(session.cursor.reached(0.9))
        pausing = asyncio.create_task(session.cursor.pause())
        await session.controller.received(api.models.PauseMovementRequest)
        session.controller.feed(paused(0.9995))
        await result_of(pausing)
        await result_of(travel)

        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(1.0, starts=2)
        session.controller.feed(running(0.9997), ended(1.0))
        await session.moving_to(1.0, starts=3)
        session.controller.feed(running(0.5, SECOND), ended(1.0, SECOND))

        assert (await result_of(travel)).location == 2.0
        assert initializations(session) == [(TRAJECTORY, 0.0), (SECOND, 0.0)]


# -- A controller that reports no trajectory at standstill ---------------------------------------


async def test_after_an_arrival_by_joints_a_late_report_of_that_stop_does_not_end_the_next_motion():
    """The controller drops the execution at standstill, and after the next start it first
    reports the stop the robot left once more."""
    async with Session(planned()) as session:
        travel = asyncio.create_task(session.cursor.forward(to=1.0))
        await session.moving_to(1.0)
        session.controller.feed(running(0.5), standing(MIDDLE))
        assert (await result_of(travel)).location == 1.0

        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0, starts=2)
        session.controller.feed(paused(1.0), running(1.5), standing(END))

        result = await result_of(travel)
        assert (result.outcome, result.location) == (TravelOutcome.ARRIVED, 2.0)


async def test_after_an_arrival_never_reported_a_late_report_of_the_stop_does_not_end_the_next():
    async with Session(planned()) as session:
        travel = asyncio.create_task(session.cursor.forward(to=1.0))
        await session.moving_to(1.0)
        session.controller.feed(standing(START), standing(MIDDLE))
        assert (await result_of(travel)).location == 1.0

        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0, starts=2)
        session.controller.feed(paused(1.0), running(1.5), ended(2.0))

        assert (await result_of(travel)).location == 2.0


async def test_after_an_arrival_by_joints_at_the_end_a_late_report_of_it_does_not_end_the_way_back():
    async with Session(planned()) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(1.5), standing(END))
        await result_of(travel)

        travel = asyncio.create_task(session.cursor.backward(to=1.0))
        await session.moving_to(1.0, starts=2, backward=True)
        session.controller.feed(ended(2.0), running(1.5), paused(1.0))

        assert (await result_of(travel)).location == 1.0


async def test_a_pause_on_io_that_fails_just_as_the_robot_arrives_is_not_lost():
    async with Session(planned(pauses_on_io=[pause_on_io(3, 0.5)])) as session:
        session.io.set_input("GUARD", False)
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(1.9))
        await result_of(session.cursor.reached(1.9))

        session.io.fail_inputs(RuntimeError("the input stream is gone"))
        session.controller.feed(ended(2.0))

        with pytest.raises(CommandFailed, match="input stream is gone") as failure:
            await result_of(travel)
        assert failure.value.index == 3
        assert session.cursor.location == 2.0


# -- A session that begins on the way ------------------------------------------------------------


async def test_a_session_begins_where_the_robot_stands_and_what_lies_behind_counts_as_done():
    stops = [
        Stop(location=0.0, commands=[PlannedCommand(index=0, location=0.0, command=set_io("A"))])
    ]
    outputs = [output("OUT#1", 0.5), output("OUT#2", 1.0), output("OUT#3", 1.5)]
    passing = [
        PlannedCommand(index=1, location=0.5, command=set_io("OUT#1")),
        PlannedCommand(index=2, location=1.0, command=set_io("OUT#2")),
        PlannedCommand(index=3, location=1.5, command=set_io("OUT#3")),
    ]
    routine = planned(stops=stops, outputs=outputs, passing=passing)
    async with Session(routine, start_location=1.0) as session:
        await result_of(session.cursor.initialized())
        assert session.cursor.location == 1.0
        assert initializations(session) == [(TRAJECTORY, 1.0)]

        travel = asyncio.create_task(session.cursor.forward())
        start = await session.moving_to(2.0)
        session.controller.feed(running(1.7), ended(2.0))
        await result_of(travel)

        assert start.set_outputs == [outputs[2]]
        assert session.io.done == []
        assert session.events() == [CommandPassed(index=3, location=1.7)]


async def test_a_session_that_begins_at_a_stop_runs_the_commands_there():
    stops = [
        Stop(location=1.0, commands=[PlannedCommand(index=1, location=1.0, command=set_io("A"))])
    ]
    async with Session(planned(stops=stops), start_location=1.0) as session:
        travel = asyncio.create_task(session.cursor.forward())
        await session.moving_to(2.0)
        session.controller.feed(running(1.7), ended(2.0))
        await result_of(travel)

        assert session.io.done == ["write A"]


async def test_a_session_can_go_backward_from_where_it_began():
    async with Session(planned(), start_location=1.5) as session:
        travel = asyncio.create_task(session.cursor.backward())
        await session.moving_to(0.0, backward=True)
        session.controller.feed(running(0.7), paused(0.0))

        assert (await result_of(travel)).location == 0.0


async def test_a_session_begins_on_the_leg_the_location_lies_on():
    async with Session(two_legs(), start_location=1.5) as session:
        await result_of(session.cursor.initialized())
        assert session.cursor.leg == 1
        assert initializations(session) == [(SECOND, 0.5)]

    async with Session(two_legs(), start_location=1.0) as session:
        await result_of(session.cursor.initialized())
        # Where two legs meet, the commands there are still due on the leg that ends.
        assert session.cursor.leg == 0
        assert initializations(session) == [(TRAJECTORY, 1.0)]


def test_a_session_cannot_begin_off_the_trajectory():
    async def construct() -> None:
        Session(planned(), start_location=2.5)

    with pytest.raises(ValueError, match="2.5"):
        asyncio.run(construct())
