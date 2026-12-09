import asyncio
import inspect
import math
import warnings
from datetime import datetime, timezone
from unittest.mock import AsyncMock, MagicMock, Mock

import pytest

from nova import api
from nova.cell.motion_group import MotionGroup
from nova.command_routines import (
    CommandRoutine,
    CommandRoutineError,
    CommandRoutineRun,
    UnsupportedRoutineCommand,
    command_routine,
    move_joint_ptp,
    set_io,
)
from nova.core.nats_state import ReconnectSignal
from nova.core.nova import Nova
from nova.datasets import DatasetError, DatasetNotFoundError

pytestmark = pytest.mark.asyncio


def _plan(command_routine: str = "routine", **kwargs) -> api.models.PlanCommandRoutineResponse:
    return api.models.PlanCommandRoutineResponse(
        command_routine=command_routine,
        joint_trajectory=api.models.JointTrajectory(
            joint_positions=[[0.0] * 6, [0.1] * 6], times=[0.0, 1.0], locations=[0.0, 1.0]
        ),
        commands=[
            api.models.CommandRoutinePlanCommand(location=0.0, command=move_joint_ptp([0.0] * 6))
        ],
        **kwargs,
    )


def _run(
    state=api.models.CommandRoutineRunState.RUNNING, run: str = "run-1", **kwargs
) -> api.models.CommandRoutineRun:
    return api.models.CommandRoutineRun(
        run=run,
        controller="test-controller",
        command_routine="routine",
        state=state,
        created_at=datetime(2026, 1, 1, tzinfo=timezone.utc),
        **kwargs,
    )


_RUN_SUBJECT = "nova.v2.cells.test_cell.controllers.test-controller.command-routines.runs.run-1"


class _FakeNats:
    """A connected NATS client whose messages the test publishes."""

    def __init__(self):
        self.is_connected = True
        self.reconnected = ReconnectSignal()
        self.subscriptions: dict[str, list] = {}
        self.subscribed = asyncio.Event()

    async def subscribe(self, subject, cb):
        callbacks = self.subscriptions.setdefault(subject, [])
        callbacks.append(cb)
        self.subscribed.set()
        subscription = MagicMock()

        async def unsubscribe():
            callbacks.remove(cb)

        subscription.unsubscribe = unsubscribe
        return subscription

    async def publish(self, subject, run: api.models.CommandRoutineRun):
        for cb in list(self.subscriptions.get(subject, [])):
            await cb(Mock(data=run.model_dump_json().encode()))


async def _following(nats: _FakeNats, awaitable) -> asyncio.Task:
    """Start awaiting a run and return once it follows the run on NATS."""
    task = asyncio.ensure_future(awaitable)
    await nats.subscribed.wait()
    await asyncio.sleep(0)  # let it read the run after subscribing
    return task


@pytest.fixture
def routines_api():
    routines_api = MagicMock()
    routines_api.plan_command_routine = AsyncMock(
        side_effect=lambda cell, plan_command_routine_request: _plan(
            motion_group=plan_command_routine_request.command_routine.motion_group
        )
    )
    routines_api.start_command_routine_run = AsyncMock(return_value=_run())
    routines_api.get_command_routine_run = AsyncMock()
    routines_api.stop_command_routine_run = AsyncMock(
        return_value=_run(api.models.CommandRoutineRunState.STOPPED)
    )
    return routines_api


@pytest.fixture
def nats() -> _FakeNats:
    return _FakeNats()


@pytest.fixture
def nova(routines_api, nats) -> Nova:
    nova = Mock(spec=Nova)
    nova.api = Mock(command_routines_api=routines_api)
    nova.nats = nats
    return nova


@pytest.fixture
def motion_group():
    # The routine reaches NOVA through `nova`, not through the motion group's own gateway.
    return MotionGroup(
        api_client=MagicMock(),
        cell="test_cell",
        controller_id="test-controller",
        motion_group_id="0@test-controller",
    )


def _routine(**kwargs) -> CommandRoutine:
    return command_routine(
        "routine",
        motion_group_setup=api.models.MotionGroupSetup(
            motion_group_model="UniversalRobots_UR10e", cycle_time=8
        ),
        commands=[move_joint_ptp([0.0] * 6)],
        **kwargs,
    )


def _plan_request(routines_api) -> api.models.PlanCommandRoutineRequest:
    return routines_api.plan_command_routine.await_args.kwargs["plan_command_routine_request"]


def _start_request(routines_api) -> api.models.StartCommandRoutineRunRequest:
    return routines_api.start_command_routine_run.await_args.kwargs[
        "start_command_routine_run_request"
    ]


class TestPlan:
    async def test_routine_of_another_motion_group_is_planned_on_this_one(
        self, nova, motion_group, routines_api
    ):
        # A routine written for another motion group
        routine = _routine(motion_group="0@other")

        with pytest.warns(UserWarning, match="'0@other'.*'0@test-controller'.*motion_group_setup"):
            plan = await routine.plan(nova, motion_group)

        # NOVA plans it for this controller and motion group, the routine itself stays as
        # authored, and the caller is warned that the routine's own setup is used
        request = routines_api.plan_command_routine.await_args.kwargs[
            "plan_command_routine_request"
        ]
        assert routines_api.plan_command_routine.await_args.kwargs["cell"] == "test_cell"
        assert request.controller == "test-controller"
        assert request.command_routine == routine.model_copy(
            update={"motion_group": api.models.MotionGroupReference(id="0@test-controller")}
        )
        assert routine.motion_group == api.models.MotionGroupReference(id="0@other")
        assert plan.joint_trajectory.times == [0.0, 1.0]
        routines_api.start_command_routine_run.assert_not_awaited()

    @pytest.mark.parametrize("named", ["0@test-controller", None])
    async def test_routine_of_this_or_no_motion_group_is_planned_without_a_warning(
        self, nova, motion_group, routines_api, named
    ):
        # A routine that names this motion group, or none
        routine = _routine(motion_group=named)

        with warnings.catch_warnings():
            warnings.simplefilter("error")
            await routine.plan(nova, motion_group)

        routines_api.plan_command_routine.assert_awaited_once()

    async def test_io_only_routine_is_not_supported_yet(self, nova, motion_group, routines_api):
        # A routine without a motion group setup
        routine = command_routine("io", commands=[set_io("OUT#1", True)])

        # The client cannot send `motion_group_setup: None`, so NOVA is not asked
        with pytest.raises(UnsupportedRoutineCommand, match="I/O-only") as raised:
            await routine.plan(nova, motion_group)
        assert raised.value.status is None
        routines_api.plan_command_routine.assert_not_awaited()


class TestStartRun:
    async def test_plans_the_routine_and_runs_that_plan(self, nova, motion_group, routines_api):
        routine = _routine(motion_group="0@test-controller")

        await routine.start_run(nova, motion_group)

        # The plan NOVA returned is sent as it is, to this controller and motion group
        planned = _plan(motion_group=api.models.MotionGroupReference(id="0@test-controller"))
        request = _start_request(routines_api)
        assert request.model_dump() == planned.model_dump()
        assert routines_api.start_command_routine_run.await_args.kwargs["controller"] == (
            "test-controller"
        )
        assert request.motion_group == api.models.MotionGroupReference(id="0@test-controller")

    async def test_routine_of_this_motion_group_is_planned_as_it_is(
        self, nova, motion_group, routines_api
    ):
        # A routine that names this motion group
        routine = _routine(motion_group="0@test-controller")

        await routine.start_run(nova, motion_group)

        request = routines_api.plan_command_routine.await_args.kwargs[
            "plan_command_routine_request"
        ]
        assert request.controller == "test-controller"
        assert request.command_routine is routine

    async def test_routine_of_another_motion_group_is_planned_and_run_on_this_one(
        self, nova, motion_group, routines_api
    ):
        routine = _routine(motion_group="0@other")

        with pytest.warns(UserWarning, match="'0@other'"):
            await routine.start_run(nova, motion_group)

        plan_request = routines_api.plan_command_routine.await_args.kwargs[
            "plan_command_routine_request"
        ]
        assert plan_request.command_routine.motion_group == api.models.MotionGroupReference(
            id="0@test-controller"
        )
        assert _start_request(routines_api).motion_group.id == "0@test-controller"

    async def test_runs_a_given_plan_without_planning_again(self, nova, motion_group, routines_api):
        # A plan that was drawn before
        plan = _plan(motion_group=api.models.MotionGroupReference(id="0@test-controller"))

        await _routine().start_run(nova, motion_group, plan)

        # What was drawn is what runs
        routines_api.plan_command_routine.assert_not_awaited()
        assert _start_request(routines_api).joint_trajectory == plan.joint_trajectory

    @pytest.mark.parametrize(
        "plan",
        [
            _plan(command_routine="other-routine"),
            _plan(motion_group=api.models.MotionGroupReference(id="0@other")),
        ],
        ids=["of another routine", "for another motion group"],
    )
    async def test_a_plan_that_does_not_fit_is_not_run(
        self, nova, motion_group, routines_api, plan
    ):
        # A plan of another routine or for another robot
        routine = _routine()

        # NOVA would run it without comparing it with the routine or the robot
        with pytest.raises(CommandRoutineError, match="plan"):
            await routine.start_run(nova, motion_group, plan)
        routines_api.start_command_routine_run.assert_not_awaited()

    @pytest.mark.parametrize("given_plan", [False, True])
    async def test_io_only_routine_is_not_run(self, nova, motion_group, routines_api, given_plan):
        routine = command_routine("io", commands=[set_io("OUT#1", True)])
        plan = api.models.PlanCommandRoutineResponse(
            command_routine="io",
            commands=[
                api.models.CommandRoutinePlanCommand(location=0.0, command=set_io("OUT#1", True))
            ],
        )

        with pytest.raises(UnsupportedRoutineCommand, match="I/O-only"):
            await routine.start_run(nova, motion_group, plan if given_plan else None)
        routines_api.plan_command_routine.assert_not_awaited()
        routines_api.start_command_routine_run.assert_not_awaited()

    async def test_returns_the_started_run_without_waiting(self, nova, motion_group, routines_api):
        run = await _routine().start_run(nova, motion_group)

        # The run NOVA accepted is returned, to await later; nothing is read or stopped
        assert isinstance(run, CommandRoutineRun)
        assert run.run == "run-1"
        assert run.state == api.models.CommandRoutineRunState.RUNNING
        assert "timeout" not in routines_api.start_command_routine_run.await_args.kwargs
        routines_api.get_command_routine_run.assert_not_awaited()
        routines_api.stop_command_routine_run.assert_not_awaited()

    @pytest.mark.parametrize(
        "status, error", [(501, UnsupportedRoutineCommand), (422, CommandRoutineError)]
    )
    async def test_nova_rejection_names_the_command(
        self, nova, motion_group, routines_api, status, error
    ):
        failure = api.models.CommandRoutineFailure(
            code=api.models.CommandRoutineErrorCode.NOT_IMPLEMENTED,
            message="command 0 'spline' is rejected",
            command_index=0,
        )
        routines_api.start_command_routine_run.side_effect = api.ApiException(
            status=status, data=failure
        )

        # The status and NOVA's failure are kept, e.g. to retry a 409
        with pytest.raises(error, match="command 0") as raised:
            await _routine().start_run(nova, motion_group)
        assert raised.value.status == status
        assert raised.value.failure == failure

    async def test_a_planning_failure_keeps_where_planning_stopped(
        self, nova, motion_group, routines_api
    ):
        # NOVA could plan the routine only up to a singularity in its second motion
        failure = api.models.CommandRoutineFailure(
            code=api.models.CommandRoutineErrorCode.PLANNING_FAILED,
            message="Command 1 (motion_command) cannot be planned: FeedbackSingularity",
            command_index=1,
            error_location_on_trajectory=1.12,
            joint_trajectory=api.models.JointTrajectory(
                joint_positions=[[0.0] * 6, [0.1] * 6], times=[0.0, 1.0], locations=[0.0, 1.12]
            ),
        )
        routines_api.plan_command_routine.side_effect = api.ApiException(status=422, data=failure)

        # E.g. to draw the part that could be planned and mark where it stopped
        with pytest.raises(CommandRoutineError, match="Command 1") as raised:
            await _routine().plan(nova, motion_group)
        assert raised.value.status == 422
        assert raised.value.failure is not None
        assert raised.value.failure.code == api.models.CommandRoutineErrorCode.PLANNING_FAILED
        assert raised.value.failure.command_index == 1
        assert raised.value.failure.error_location_on_trajectory == 1.12
        assert raised.value.failure.joint_trajectory == failure.joint_trajectory

    async def test_an_error_without_a_routine_failure_keeps_the_status(
        self, nova, motion_group, routines_api
    ):
        # The API gateway answers before the routines service, e.g. for an unknown controller
        routines_api.start_command_routine_run.side_effect = api.ApiException(
            status=404,
            data=api.models.Error(code="NotFound", message="controller 'missing' not found"),
        )

        with pytest.raises(CommandRoutineError, match="controller 'missing'") as raised:
            await _routine().start_run(nova, motion_group)
        assert raised.value.status == 404
        assert raised.value.failure is None


class TestAwaitRun:
    async def test_returns_the_run_once_nats_reports_it_completed(
        self, nova, nats, motion_group, routines_api
    ):
        # A started run that is still running
        routines_api.get_command_routine_run.return_value = _run()
        run = await _routine().start_run(nova, motion_group)

        waiting = await _following(nats, run)
        await nats.publish(_RUN_SUBJECT, _run(current_command_index=0))
        assert not waiting.done()
        await nats.publish(_RUN_SUBJECT, _run(api.models.CommandRoutineRunState.COMPLETED))

        # The run is read once after subscribing, then followed on NATS
        final = await waiting
        assert final.state == api.models.CommandRoutineRunState.COMPLETED
        routines_api.get_command_routine_run.assert_awaited_once_with(
            cell="test_cell", controller="test-controller", run="run-1"
        )
        assert nats.subscriptions[_RUN_SUBJECT] == []  # unsubscribed

    async def test_a_run_that_ended_before_subscribing_is_not_waited_for(
        self, nova, motion_group, routines_api
    ):
        # A run that completed before its messages were subscribed to
        routines_api.get_command_routine_run.return_value = _run(
            api.models.CommandRoutineRunState.COMPLETED
        )
        run = await _routine().start_run(nova, motion_group)

        final = await run

        assert final.state == api.models.CommandRoutineRunState.COMPLETED

    async def test_reads_the_run_again_after_a_nats_reconnect(
        self, nova, nats, motion_group, routines_api
    ):
        # A run that completes while the NATS connection is down
        routines_api.get_command_routine_run.side_effect = [
            _run(),
            _run(api.models.CommandRoutineRunState.COMPLETED),
        ]
        run = await _routine().start_run(nova, motion_group)
        waiting = await _following(nats, run)

        await nats.reconnected.fire()

        # The missed end is read and the run's messages are subscribed to again
        final = await asyncio.wait_for(waiting, 1)
        assert final.state == api.models.CommandRoutineRunState.COMPLETED
        assert routines_api.get_command_routine_run.await_count == 2

    async def test_reads_the_run_again_when_its_end_message_is_lost(
        self, nova, nats, motion_group, routines_api, monkeypatch
    ):
        # NATS stays connected, but the message that the run completed never arrives
        monkeypatch.setattr("nova.command_routines.run.REREAD_SECONDS", 0.01)
        routines_api.get_command_routine_run.side_effect = [
            _run(),
            _run(),
            _run(api.models.CommandRoutineRunState.COMPLETED),
        ]
        run = await _routine().start_run(nova, motion_group)

        final = await asyncio.wait_for(run, 1)

        assert final.state == api.models.CommandRoutineRunState.COMPLETED
        assert routines_api.get_command_routine_run.await_count == 3

    async def test_a_nats_client_closed_for_good_does_not_hang_the_wait(
        self, nova, nats, motion_group, routines_api, monkeypatch
    ):
        # Nova is closed while the run is awaited: no message and no reconnect follow
        monkeypatch.setattr("nova.command_routines.run.REREAD_SECONDS", 0.01)
        routines_api.get_command_routine_run.side_effect = [
            _run(),
            _run(api.models.CommandRoutineRunState.COMPLETED),
        ]
        run = await _routine().start_run(nova, motion_group)
        waiting = await _following(nats, run)

        nats.is_connected = False

        final = await asyncio.wait_for(waiting, 1)
        assert final.state == api.models.CommandRoutineRunState.COMPLETED

    @pytest.mark.parametrize(
        "state",
        [api.models.CommandRoutineRunState.FAILED, api.models.CommandRoutineRunState.STOPPED],
    )
    async def test_a_run_that_did_not_complete_raises(
        self, nova, nats, motion_group, routines_api, state
    ):
        # A run that fails at its second command or is stopped
        failure = api.models.CommandRoutineFailure(
            code=api.models.CommandRoutineErrorCode.EXECUTION_FAILED,
            message="Command 1 (wait_for_io) timed out",
            command_index=1,
        )
        routines_api.get_command_routine_run.return_value = _run()
        run = await _routine().start_run(nova, motion_group)
        waiting = await _following(nats, run)

        await nats.publish(
            _RUN_SUBJECT,
            _run(
                state, error=failure if state == api.models.CommandRoutineRunState.FAILED else None
            ),
        )

        # Sequential code does not go on as if the routine had run
        with pytest.raises(CommandRoutineError, match=f"run-1.*{state.value}") as raised:
            await waiting
        assert type(raised.value) is CommandRoutineError
        assert raised.value.status is None
        if state == api.models.CommandRoutineRunState.FAILED:
            assert raised.value.failure == failure
            assert "Command 1 (wait_for_io) timed out" in str(raised.value)
        else:
            assert raised.value.failure is None

    async def test_cancelling_the_wait_does_not_stop_the_run(
        self, nova, nats, motion_group, routines_api
    ):
        routines_api.get_command_routine_run.return_value = _run()
        run = await _routine().start_run(nova, motion_group)
        waiting = await _following(nats, run)

        waiting.cancel()

        with pytest.raises(asyncio.CancelledError):
            await waiting
        routines_api.stop_command_routine_run.assert_not_awaited()
        assert nats.subscriptions[_RUN_SUBJECT] == []

    async def test_needs_a_connected_nats_client(self, nova, nats, motion_group, routines_api):
        run = await _routine().start_run(nova, motion_group)
        nats.is_connected = False

        with pytest.raises(CommandRoutineError, match="NATS"):
            await run

    async def test_runs_can_be_awaited_together_with_asyncio_gather(
        self, nova, nats, motion_group, routines_api
    ):
        routines_api.start_command_routine_run.side_effect = [_run(run="run-1"), _run(run="run-2")]
        routines_api.get_command_routine_run.side_effect = [
            _run(api.models.CommandRoutineRunState.COMPLETED, run="run-1"),
            _run(api.models.CommandRoutineRunState.COMPLETED, run="run-2"),
        ]
        run1 = await _routine().start_run(nova, motion_group)
        run2 = await _routine().start_run(nova, motion_group)

        final1, final2 = await asyncio.gather(run1, run2)

        assert [final1.run, final2.run] == ["run-1", "run-2"]

    async def test_subscribe_failure_cancels_reconnect_relay(
        self, nova, nats, motion_group, routines_api
    ):
        run = await _routine().start_run(nova, motion_group)
        tasks_before = set(asyncio.all_tasks())
        nats.subscribe = AsyncMock(side_effect=RuntimeError("subscribe failed"))

        with pytest.raises(RuntimeError, match="subscribe failed"):
            await run
        await asyncio.sleep(0)
        leaked = [t for t in asyncio.all_tasks() - tasks_before if not t.done()]
        assert leaked == []


class TestExecute:
    async def test_starts_the_run_and_returns_it_once_completed(
        self, nova, nats, motion_group, routines_api
    ):
        routines_api.get_command_routine_run.return_value = _run()

        waiting = await _following(nats, _routine().execute(nova, motion_group))
        await nats.publish(_RUN_SUBJECT, _run(api.models.CommandRoutineRunState.COMPLETED))

        # Execute is start_run and an await of the run
        run = await waiting
        assert run.state == api.models.CommandRoutineRunState.COMPLETED
        assert "timeout" not in routines_api.start_command_routine_run.await_args.kwargs
        routines_api.stop_command_routine_run.assert_not_awaited()

    async def test_checks_the_plan_like_start_run(self, nova, motion_group, routines_api):
        plan = _plan(command_routine="other-routine")

        with pytest.raises(CommandRoutineError, match="plan"):
            await _routine().execute(nova, motion_group, plan)
        routines_api.start_command_routine_run.assert_not_awaited()

    async def test_a_run_that_did_not_complete_raises(self, nova, motion_group, routines_api):
        routines_api.get_command_routine_run.return_value = _run(
            api.models.CommandRoutineRunState.STOPPED
        )

        with pytest.raises(CommandRoutineError, match="run-1.*STOPPED"):
            await _routine().execute(nova, motion_group)

    async def test_a_run_longer_than_the_timeout_is_stopped(self, nova, motion_group, routines_api):
        # A run that does not end
        routines_api.get_command_routine_run.return_value = _run()

        with pytest.raises(CommandRoutineError, match="run-1.*within the timeout of 0.05 s"):
            await _routine().execute(nova, motion_group, timeout=0.05)
        routines_api.stop_command_routine_run.assert_awaited_once_with(
            cell="test_cell", controller="test-controller", run="run-1"
        )

    async def test_cancelling_execute_stops_the_run(self, nova, nats, motion_group, routines_api):
        routines_api.get_command_routine_run.return_value = _run()
        waiting = await _following(nats, _routine().execute(nova, motion_group))

        waiting.cancel()

        with pytest.raises(asyncio.CancelledError):
            await waiting
        routines_api.stop_command_routine_run.assert_awaited_once_with(
            cell="test_cell", controller="test-controller", run="run-1"
        )

    async def test_cancelling_execute_with_a_failing_stop_still_cancels(
        self, nova, nats, motion_group, routines_api
    ):
        routines_api.get_command_routine_run.return_value = _run()
        routines_api.stop_command_routine_run.side_effect = api.ApiException(
            status=503, reason="Service Unavailable"
        )
        waiting = await _following(nats, _routine().execute(nova, motion_group))

        waiting.cancel()

        # A TaskGroup or an outer asyncio.timeout must see the cancellation, not the stop's error
        with pytest.raises(asyncio.CancelledError):
            await waiting
        routines_api.stop_command_routine_run.assert_awaited_once()

    @pytest.mark.parametrize("call", ["execute", "start_run"])
    async def test_cancelling_while_nova_starts_the_run_stops_it(
        self, nova, motion_group, routines_api, call
    ):
        # NOVA has started the run, but its answer with the run id is still on its way
        requested, answer = asyncio.Event(), asyncio.Event()

        async def slow_start(**_kwargs):
            requested.set()
            await answer.wait()
            return _run()

        routines_api.start_command_routine_run.side_effect = slow_start
        calling = asyncio.ensure_future(getattr(_routine(), call)(nova, motion_group))
        await requested.wait()

        calling.cancel()
        await asyncio.sleep(0)
        calling.cancel()  # a second cancel does not end the wait for the run id either
        await asyncio.sleep(0)
        assert not calling.done()
        answer.set()

        with pytest.raises(asyncio.CancelledError):
            await calling
        routines_api.stop_command_routine_run.assert_awaited_once_with(
            cell="test_cell", controller="test-controller", run="run-1"
        )

    async def test_cancelling_a_start_that_nova_refuses_stops_nothing(
        self, nova, motion_group, routines_api
    ):
        requested, answer = asyncio.Event(), asyncio.Event()

        async def refused_start(**_kwargs):
            requested.set()
            await answer.wait()
            raise api.ApiException(status=409, reason="Conflict")

        routines_api.start_command_routine_run.side_effect = refused_start
        calling = asyncio.ensure_future(_routine().execute(nova, motion_group))
        await requested.wait()

        calling.cancel()
        answer.set()

        with pytest.raises(asyncio.CancelledError):
            await calling
        routines_api.stop_command_routine_run.assert_not_awaited()

    async def test_starts_nothing_without_a_connected_nats_client(
        self, nova, nats, motion_group, routines_api
    ):
        nats.is_connected = False

        # The robot would move without anyone waiting for it
        with pytest.raises(CommandRoutineError, match="NATS"):
            await _routine().execute(nova, motion_group)
        routines_api.plan_command_routine.assert_not_awaited()
        routines_api.start_command_routine_run.assert_not_awaited()

    async def test_a_read_that_times_out_is_not_reported_as_execute_timeout(
        self, nova, motion_group, routines_api
    ):
        routines_api.get_command_routine_run.side_effect = TimeoutError("http read timed out")

        with pytest.raises(TimeoutError, match="http read timed out"):
            await _routine().execute(nova, motion_group)
        # The run could not be followed, so it is not left running
        routines_api.stop_command_routine_run.assert_awaited_once_with(
            cell="test_cell", controller="test-controller", run="run-1"
        )

    async def test_a_run_that_cannot_be_read_is_stopped(self, nova, motion_group, routines_api):
        routines_api.get_command_routine_run.side_effect = api.ApiException(
            status=503, reason="Service Unavailable"
        )

        with pytest.raises(CommandRoutineError) as raised:
            await _routine().execute(nova, motion_group)
        assert raised.value.status == 503
        routines_api.stop_command_routine_run.assert_awaited_once_with(
            cell="test_cell", controller="test-controller", run="run-1"
        )

    async def test_a_failing_stop_does_not_hide_why_the_run_was_stopped(
        self, nova, motion_group, routines_api
    ):
        routines_api.get_command_routine_run.side_effect = api.ApiException(
            status=503, reason="Service Unavailable"
        )
        routines_api.stop_command_routine_run.side_effect = api.ApiException(
            status=502, reason="Bad Gateway"
        )

        with pytest.raises(CommandRoutineError) as raised:
            await _routine().execute(nova, motion_group)
        assert raised.value.status == 503

    @pytest.mark.parametrize("timeout", [None, 0, -1, math.inf, math.nan])
    async def test_starts_nothing_without_a_finite_positive_timeout(
        self, nova, motion_group, routines_api, timeout
    ):
        with pytest.raises(ValueError, match="timeout"):
            await _routine().execute(nova, motion_group, timeout=timeout)
        routines_api.plan_command_routine.assert_not_awaited()
        routines_api.start_command_routine_run.assert_not_awaited()

    async def test_waits_one_hour_by_default(self):
        default = inspect.signature(CommandRoutine.execute).parameters["timeout"].default

        assert default == 3600.0

    async def test_nats_disconnect_during_start_stops_the_run(
        self, nova, nats, motion_group, routines_api
    ):
        async def start_then_disconnect(**_kwargs):
            nats.is_connected = False
            return _run()

        routines_api.start_command_routine_run.side_effect = start_then_disconnect

        with pytest.raises(CommandRoutineError, match="NATS"):
            await _routine().execute(nova, motion_group)
        routines_api.stop_command_routine_run.assert_awaited_once_with(
            cell="test_cell", controller="test-controller", run="run-1"
        )


class TestStop:
    @pytest.mark.parametrize("by_id", [False, True])
    async def test_stops_the_run_given_or_its_id(self, nova, motion_group, routines_api, by_id):
        run = _run()

        stopped = await CommandRoutine.stop(nova, motion_group, run.run if by_id else run)

        routines_api.stop_command_routine_run.assert_awaited_once_with(
            cell="test_cell", controller="test-controller", run="run-1"
        )
        assert stopped.state == api.models.CommandRoutineRunState.STOPPED


def _nova_mock(**api_returns) -> Nova:
    nova = Mock(spec=Nova)
    datasets_api = Mock()
    for name, value in api_returns.items():
        mock = (
            AsyncMock(side_effect=value)
            if isinstance(value, Exception)
            else AsyncMock(return_value=value)
        )
        setattr(datasets_api, name, mock)
    nova.api = Mock(datasets_api=datasets_api)
    return nova


class TestResolve:
    async def test_returns_the_routine_resolved_by_the_instance(self):
        resolved = command_routine("pick-and-place", commands=[move_joint_ptp([0.0] * 6)])
        nova = _nova_mock(resolve_dataset_command_routine=resolved)

        routine = await CommandRoutine.resolve(
            nova, "default", "pick-and-place", cell="cell", revision=2
        )

        assert routine == resolved
        nova.api.datasets_api.resolve_dataset_command_routine.assert_awaited_once_with(
            cell="cell", dataset="default", command_routine="pick-and-place", revision=2
        )

    async def test_missing_routine_raises_not_found(self):
        nova = _nova_mock(
            resolve_dataset_command_routine=api.exceptions.NotFoundException(
                status=404, reason="not found"
            )
        )

        with pytest.raises(DatasetNotFoundError):
            await CommandRoutine.resolve(nova, "default", "missing")

    async def test_unresolvable_pose_raises_dataset_error_naming_it(self):
        nova = _nova_mock(
            resolve_dataset_command_routine=api.exceptions.UnprocessableEntityException(
                status=422, body='{"message": "pose \'slot\' cannot be resolved"}'
            )
        )

        with pytest.raises(DatasetError, match="slot"):
            await CommandRoutine.resolve(nova, "default", "pick-and-place")
