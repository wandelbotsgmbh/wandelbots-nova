import asyncio
import inspect
import math
import warnings
from datetime import datetime, timezone
from unittest.mock import AsyncMock, MagicMock, Mock

import pytest

from nova import api
from nova import datasets as ds
from nova.cell.controller import Controller
from nova.command_routines import (
    CommandRoutine,
    CommandRoutineError,
    CommandRoutineRun,
    UnsupportedRoutineCommand,
    command_routine,
    move_joint_ptp,
    set_io,
)
from nova.config import NovaConfig
from nova.core.nats_state import ReconnectSignal
from nova.core.nova import Nova
from nova.datasets import DatasetError, DatasetNotFoundError
from nova.types import Pose
from nova.viewers import PlannedMotion, Viewer, get_viewer_manager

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
def controller(routines_api, nats) -> Controller:
    return Controller(
        configuration=Controller.Configuration(
            cell_id="test_cell",
            controller_id="test-controller",
            id="test-controller",
            config=NovaConfig(host="http://localhost"),
        ),
        api_gateway=Mock(command_routines_api=routines_api),
        nats_client=nats,
    )


_MG = "0@test-controller"
_OTHER_MG = "1@test-controller"
"""Another motion group of the same controller."""


def _routine(motion_group: str | None = _MG, **kwargs) -> CommandRoutine:
    return command_routine(
        "routine",
        motion_group_setup=api.models.MotionGroupSetup(
            motion_group_model="UniversalRobots_UR10e", cycle_time=8
        ),
        commands=[move_joint_ptp([0.0] * 6)],
        motion_group=motion_group,
        **kwargs,
    )


def _io_routine() -> CommandRoutine:
    return command_routine("io", commands=[set_io("OUT#1", True)])


def _plan_request(routines_api) -> api.models.PlanCommandRoutineRequest:
    return routines_api.plan_command_routine.await_args.kwargs["plan_command_routine_request"]


def _start_request(routines_api) -> api.models.StartCommandRoutineRunRequest:
    return routines_api.start_command_routine_run.await_args.kwargs[
        "start_command_routine_run_request"
    ]


class TestPlanRoutine:
    async def test_runs_on_the_motion_group_the_routine_names(self, controller, routines_api):
        routine = _routine()

        with warnings.catch_warnings():
            warnings.simplefilter("error")
            plan = await controller.plan_routine(routine)

        # NOVA plans the routine as it is, for this controller
        request = _plan_request(routines_api)
        assert routines_api.plan_command_routine.await_args.kwargs["cell"] == "test_cell"
        assert request.controller == "test-controller"
        assert request.command_routine is routine
        assert plan.joint_trajectory.times == [0.0, 1.0]
        routines_api.start_command_routine_run.assert_not_awaited()

    @pytest.mark.parametrize("as_object", [False, True], ids=["id", "MotionGroup"])
    async def test_a_given_motion_group_overrides_the_routines(
        self, controller, routines_api, as_object
    ):
        # A routine written for another motion group of this controller
        routine = _routine(motion_group=_MG)
        motion_group = controller.motion_group(_OTHER_MG) if as_object else _OTHER_MG

        with pytest.warns(UserWarning, match=f"'{_MG}'.*'{_OTHER_MG}'.*motion_group_setup"):
            await controller.plan_routine(routine, motion_group=motion_group)

        # NOVA plans a copy naming the given motion group; the routine stays as authored
        assert _plan_request(routines_api).command_routine == routine.model_copy(
            update={"motion_group": api.models.MotionGroupReference(id=_OTHER_MG)}
        )
        assert routine.motion_group == api.models.MotionGroupReference(id=_MG)

    async def test_a_given_motion_group_for_a_routine_that_names_none_is_used_silently(
        self, controller, routines_api
    ):
        with warnings.catch_warnings():
            warnings.simplefilter("error")
            await controller.plan_routine(_routine(motion_group=None), motion_group=_MG)

        assert _plan_request(routines_api).command_routine.motion_group.id == _MG

    @pytest.mark.parametrize(
        "routine_names, given, match",
        [
            (None, None, "names no motion group"),
            ("0@other", None, "'0@other', which is not a motion group of controller"),
            (_MG, "0@other", "'0@other' is not a motion group of controller"),
        ],
        ids=["none at all", "routine's on another controller", "given on another controller"],
    )
    async def test_a_motion_group_not_on_this_controller_is_refused(
        self, controller, routines_api, routine_names, given, match
    ):
        with pytest.raises(ValueError, match=match):
            await controller.plan_routine(_routine(motion_group=routine_names), motion_group=given)
        routines_api.plan_command_routine.assert_not_awaited()

    async def test_io_only_routine_is_not_supported_yet(self, controller, routines_api):
        # The client cannot send `motion_group_setup: None`, so NOVA is not asked
        with pytest.raises(UnsupportedRoutineCommand, match="I/O-only") as raised:
            await controller.plan_routine(_io_routine())
        assert raised.value.status is None
        routines_api.plan_command_routine.assert_not_awaited()

    async def test_io_only_routine_takes_no_motion_group(self, controller, routines_api):
        with pytest.raises(ValueError, match="I/O-only.*runs on no motion group"):
            await controller.plan_routine(_io_routine(), motion_group=_MG)
        routines_api.plan_command_routine.assert_not_awaited()

    async def test_a_planning_failure_keeps_where_planning_stopped(self, controller, routines_api):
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
            await controller.plan_routine(_routine())
        assert raised.value.status == 422
        assert raised.value.failure is not None
        assert raised.value.failure.code == api.models.CommandRoutineErrorCode.PLANNING_FAILED
        assert raised.value.failure.command_index == 1
        assert raised.value.failure.error_location_on_trajectory == 1.12
        assert raised.value.failure.joint_trajectory == failure.joint_trajectory


class _RecordingViewer(Viewer):
    def __init__(self):
        self.plans: list[PlannedMotion] = []

    def configure(self, nova):
        pass

    def cleanup(self):
        pass

    async def log_plan(self, plan: PlannedMotion) -> None:
        self.plans.append(plan)


@pytest.fixture
def viewer():
    """A viewer active for this test only."""
    viewer = _RecordingViewer()
    manager = get_viewer_manager()
    manager.activate_viewer(viewer)
    yield viewer
    manager.cleanup_viewer(viewer)


class TestViewers:
    async def test_without_a_viewer_nothing_is_built_for_one(self, controller, monkeypatch):
        built = Mock()
        monkeypatch.setattr("nova.cell.motion_group.MotionGroup", built)

        await controller.plan_routine(_routine())

        built.assert_not_called()

    async def test_a_plan_that_cannot_be_shown_is_still_returned(
        self, controller, routines_api, viewer, monkeypatch
    ):
        monkeypatch.setattr("nova.viewers.plan.from_routine", Mock(side_effect=RuntimeError("no")))

        plan = await controller.plan_routine(_routine())
        await get_viewer_manager().flush()

        assert plan.command_routine == "routine"
        assert viewer.plans == []

    async def test_a_planning_failure_that_cannot_be_shown_raises_novas_error(
        self, controller, routines_api, viewer, monkeypatch
    ):
        monkeypatch.setattr("nova.viewers.plan.from_routine", Mock(side_effect=RuntimeError("no")))
        failure = api.models.CommandRoutineFailure(
            code=api.models.CommandRoutineErrorCode.PLANNING_FAILED,
            message="Command 0 (motion_command) cannot be planned",
        )
        routines_api.plan_command_routine.side_effect = api.ApiException(status=422, data=failure)

        with pytest.raises(CommandRoutineError, match="cannot be planned"):
            await controller.plan_routine(_routine())

    async def test_the_plan_is_shown_on_the_motion_group_it_runs_on(
        self, controller, routines_api, viewer
    ):
        routine = _routine(tcp="Flange")

        plan = await controller.plan_routine(routine, motion_group=_OTHER_MG)
        await get_viewer_manager().flush()

        [shown] = viewer.plans
        assert shown.motion_group.id == _OTHER_MG
        assert shown.tcp == "Flange"
        assert shown.trajectory == plan.joint_trajectory
        assert shown.error is None

    async def test_a_routine_planned_to_run_is_shown(self, controller, routines_api, viewer):
        await controller.start_routine(_routine())
        await get_viewer_manager().flush()

        assert len(viewer.plans) == 1

    async def test_a_given_plan_is_not_shown_again(self, controller, routines_api, viewer):
        plan = await controller.plan_routine(_routine())

        await controller.start_routine(_routine(), plan)
        await get_viewer_manager().flush()

        assert len(viewer.plans) == 1

    async def test_a_planning_failure_is_shown(self, controller, routines_api, viewer):
        failure = api.models.CommandRoutineFailure(
            code=api.models.CommandRoutineErrorCode.PLANNING_FAILED,
            message="Command 0 (motion_command) cannot be planned",
            command_index=0,
        )
        routines_api.plan_command_routine.side_effect = api.ApiException(status=422, data=failure)

        with pytest.raises(CommandRoutineError) as raised:
            await controller.plan_routine(_routine())
        await get_viewer_manager().flush()

        [shown] = viewer.plans
        assert shown.error is raised.value
        assert shown.failure == failure

    async def test_planning_does_not_wait_for_a_slow_viewer(self, controller, routines_api):
        drawing = asyncio.Event()
        drawn = asyncio.Event()
        release = asyncio.Event()

        class _SlowViewer(_RecordingViewer):
            async def log_plan(self, plan: PlannedMotion) -> None:
                drawing.set()
                await release.wait()
                await super().log_plan(plan)
                drawn.set()

        slow = _SlowViewer()
        manager = get_viewer_manager()
        manager.activate_viewer(slow)
        try:
            plan = await asyncio.wait_for(controller.plan_routine(_routine()), timeout=1)

            assert plan.command_routine == "routine"
            await asyncio.wait_for(drawing.wait(), timeout=1)
            assert slow.plans == []

            # Cleaning up waits for the plans still being drawn
            flushing = asyncio.ensure_future(manager.flush())
            await asyncio.sleep(0)
            assert not flushing.done()
            release.set()
            await asyncio.wait_for(flushing, timeout=1)
            assert drawn.is_set()
            assert len(slow.plans) == 1
        finally:
            release.set()
            await manager.flush()
            manager.cleanup_viewer(slow)


class TestStartRoutine:
    async def test_plans_the_routine_and_runs_that_plan(self, controller, routines_api):
        await controller.start_routine(_routine())

        # The plan NOVA returned is sent as it is, to this controller
        planned = _plan(motion_group=api.models.MotionGroupReference(id=_MG))
        assert _start_request(routines_api).model_dump() == planned.model_dump()
        kwargs = routines_api.start_command_routine_run.await_args.kwargs
        assert (kwargs["cell"], kwargs["controller"]) == ("test_cell", "test-controller")

    async def test_a_given_motion_group_is_planned_and_run(self, controller, routines_api):
        with pytest.warns(UserWarning, match=f"'{_MG}'"):
            await controller.start_routine(_routine(), motion_group=_OTHER_MG)

        assert _plan_request(routines_api).command_routine.motion_group.id == _OTHER_MG
        assert _start_request(routines_api).motion_group.id == _OTHER_MG

    async def test_runs_a_given_plan_without_planning_again(self, controller, routines_api):
        # A plan drawn before, made for a motion group the routine does not name
        plan = _plan(motion_group=api.models.MotionGroupReference(id=_OTHER_MG))

        await controller.start_routine(_routine(motion_group=None), plan)

        # What was drawn is what runs, on the motion group of the plan
        routines_api.plan_command_routine.assert_not_awaited()
        assert _start_request(routines_api).joint_trajectory == plan.joint_trajectory
        assert _start_request(routines_api).motion_group.id == _OTHER_MG

    @pytest.mark.parametrize(
        "plan, motion_group",
        [
            (_plan(command_routine="other-routine"), None),
            (_plan(motion_group=api.models.MotionGroupReference(id="0@other")), None),
            (_plan(motion_group=api.models.MotionGroupReference(id=_MG)), _OTHER_MG),
        ],
        ids=["of another routine", "of another controller", "for another motion group"],
    )
    async def test_a_plan_that_does_not_fit_is_not_run(
        self, controller, routines_api, plan, motion_group
    ):
        # NOVA would run it without comparing it with the routine or the robot
        with pytest.raises(CommandRoutineError, match="plan"):
            await controller.start_routine(_routine(), plan, motion_group=motion_group)
        routines_api.start_command_routine_run.assert_not_awaited()

    @pytest.mark.parametrize("given_plan", [False, True])
    async def test_io_only_routine_is_not_run(self, controller, routines_api, given_plan):
        plan = api.models.PlanCommandRoutineResponse(
            command_routine="io",
            commands=[
                api.models.CommandRoutinePlanCommand(location=0.0, command=set_io("OUT#1", True))
            ],
        )

        with pytest.raises(UnsupportedRoutineCommand, match="I/O-only"):
            await controller.start_routine(_io_routine(), plan if given_plan else None)
        routines_api.plan_command_routine.assert_not_awaited()
        routines_api.start_command_routine_run.assert_not_awaited()

    async def test_returns_the_started_run_without_waiting(self, controller, routines_api):
        run = await controller.start_routine(_routine())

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
    async def test_nova_rejection_names_the_command(self, controller, routines_api, status, error):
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
            await controller.start_routine(_routine())
        assert raised.value.status == status
        assert raised.value.failure == failure

    async def test_an_error_without_a_routine_failure_keeps_the_status(
        self, controller, routines_api
    ):
        # The API gateway answers before the routines service, e.g. for an unknown controller
        routines_api.start_command_routine_run.side_effect = api.ApiException(
            status=404,
            data=api.models.Error(code="NotFound", message="controller 'missing' not found"),
        )

        with pytest.raises(CommandRoutineError, match="controller 'missing'") as raised:
            await controller.start_routine(_routine())
        assert raised.value.status == 404
        assert raised.value.failure is None


class TestAwaitRun:
    async def test_returns_the_run_once_nats_reports_it_completed(
        self, controller, nats, routines_api
    ):
        # A started run that is still running
        routines_api.get_command_routine_run.return_value = _run()
        run = await controller.start_routine(_routine())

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
        self, controller, routines_api
    ):
        # A run that completed before its messages were subscribed to
        routines_api.get_command_routine_run.return_value = _run(
            api.models.CommandRoutineRunState.COMPLETED
        )
        run = await controller.start_routine(_routine())

        final = await run

        assert final.state == api.models.CommandRoutineRunState.COMPLETED

    async def test_reads_the_run_again_after_a_nats_reconnect(self, controller, nats, routines_api):
        # A run that completes while the NATS connection is down
        routines_api.get_command_routine_run.side_effect = [
            _run(),
            _run(api.models.CommandRoutineRunState.COMPLETED),
        ]
        run = await controller.start_routine(_routine())
        waiting = await _following(nats, run)

        await nats.reconnected.fire()

        # The missed end is read and the run's messages are subscribed to again
        final = await asyncio.wait_for(waiting, 1)
        assert final.state == api.models.CommandRoutineRunState.COMPLETED
        assert routines_api.get_command_routine_run.await_count == 2

    async def test_reads_the_run_again_when_its_end_message_is_lost(
        self, controller, routines_api, monkeypatch
    ):
        # NATS stays connected, but the message that the run completed never arrives
        monkeypatch.setattr("nova.command_routines.run.REREAD_SECONDS", 0.01)
        routines_api.get_command_routine_run.side_effect = [
            _run(),
            _run(),
            _run(api.models.CommandRoutineRunState.COMPLETED),
        ]
        run = await controller.start_routine(_routine())

        final = await asyncio.wait_for(run, 1)

        assert final.state == api.models.CommandRoutineRunState.COMPLETED
        assert routines_api.get_command_routine_run.await_count == 3

    async def test_a_nats_client_closed_for_good_does_not_hang_the_wait(
        self, controller, nats, routines_api, monkeypatch
    ):
        # Nova is closed while the run is awaited: no message and no reconnect follow
        monkeypatch.setattr("nova.command_routines.run.REREAD_SECONDS", 0.01)
        routines_api.get_command_routine_run.side_effect = [
            _run(),
            _run(api.models.CommandRoutineRunState.COMPLETED),
        ]
        run = await controller.start_routine(_routine())
        waiting = await _following(nats, run)

        nats.is_connected = False

        final = await asyncio.wait_for(waiting, 1)
        assert final.state == api.models.CommandRoutineRunState.COMPLETED

    @pytest.mark.parametrize(
        "state",
        [api.models.CommandRoutineRunState.FAILED, api.models.CommandRoutineRunState.STOPPED],
    )
    async def test_a_run_that_did_not_complete_raises(self, controller, nats, routines_api, state):
        # A run that fails at its second command or is stopped
        failure = api.models.CommandRoutineFailure(
            code=api.models.CommandRoutineErrorCode.EXECUTION_FAILED,
            message="Command 1 (wait_for_io) timed out",
            command_index=1,
        )
        routines_api.get_command_routine_run.return_value = _run()
        run = await controller.start_routine(_routine())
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

    async def test_cancelling_the_wait_does_not_stop_the_run(self, controller, nats, routines_api):
        routines_api.get_command_routine_run.return_value = _run()
        run = await controller.start_routine(_routine())
        waiting = await _following(nats, run)

        waiting.cancel()

        with pytest.raises(asyncio.CancelledError):
            await waiting
        routines_api.stop_command_routine_run.assert_not_awaited()
        assert nats.subscriptions[_RUN_SUBJECT] == []

    async def test_needs_a_connected_nats_client(self, controller, nats, routines_api):
        run = await controller.start_routine(_routine())
        nats.is_connected = False

        with pytest.raises(CommandRoutineError, match="NATS"):
            await run

    async def test_runs_can_be_awaited_together_with_asyncio_gather(self, controller, routines_api):
        routines_api.start_command_routine_run.side_effect = [_run(run="run-1"), _run(run="run-2")]
        routines_api.get_command_routine_run.side_effect = [
            _run(api.models.CommandRoutineRunState.COMPLETED, run="run-1"),
            _run(api.models.CommandRoutineRunState.COMPLETED, run="run-2"),
        ]
        run1 = await controller.start_routine(_routine())
        run2 = await controller.start_routine(_routine())

        final1, final2 = await asyncio.gather(run1, run2)

        assert [final1.run, final2.run] == ["run-1", "run-2"]

    async def test_subscribe_failure_cancels_reconnect_relay(self, controller, nats, routines_api):
        run = await controller.start_routine(_routine())
        tasks_before = set(asyncio.all_tasks())
        nats.subscribe = AsyncMock(side_effect=RuntimeError("subscribe failed"))

        with pytest.raises(RuntimeError, match="subscribe failed"):
            await run
        await asyncio.sleep(0)
        leaked = [t for t in asyncio.all_tasks() - tasks_before if not t.done()]
        assert leaked == []


class TestExecuteRoutine:
    async def test_starts_the_run_and_returns_it_once_completed(
        self, controller, nats, routines_api
    ):
        routines_api.get_command_routine_run.return_value = _run()

        waiting = await _following(nats, controller.execute_routine(_routine()))
        await nats.publish(_RUN_SUBJECT, _run(api.models.CommandRoutineRunState.COMPLETED))

        # execute_routine is start_routine and an await of the run
        run = await waiting
        assert run.state == api.models.CommandRoutineRunState.COMPLETED
        assert "timeout" not in routines_api.start_command_routine_run.await_args.kwargs
        routines_api.stop_command_routine_run.assert_not_awaited()

    async def test_checks_the_plan_like_start_routine(self, controller, routines_api):
        plan = _plan(command_routine="other-routine")

        with pytest.raises(CommandRoutineError, match="plan"):
            await controller.execute_routine(_routine(), plan)
        routines_api.start_command_routine_run.assert_not_awaited()

    async def test_runs_on_a_given_motion_group(self, controller, routines_api):
        routines_api.get_command_routine_run.return_value = _run(
            api.models.CommandRoutineRunState.COMPLETED
        )

        await controller.execute_routine(_routine(motion_group=None), motion_group=_OTHER_MG)

        assert _start_request(routines_api).motion_group.id == _OTHER_MG

    async def test_a_run_that_did_not_complete_raises(self, controller, routines_api):
        routines_api.get_command_routine_run.return_value = _run(
            api.models.CommandRoutineRunState.STOPPED
        )

        with pytest.raises(CommandRoutineError, match="run-1.*STOPPED"):
            await controller.execute_routine(_routine())

    async def test_a_run_longer_than_the_timeout_is_stopped(self, controller, routines_api):
        # A run that does not end
        routines_api.get_command_routine_run.return_value = _run()

        with pytest.raises(CommandRoutineError, match="run-1.*within the timeout of 0.05 s"):
            await controller.execute_routine(_routine(), timeout=0.05)
        routines_api.stop_command_routine_run.assert_awaited_once_with(
            cell="test_cell", controller="test-controller", run="run-1"
        )

    async def test_cancelling_execute_stops_the_run(self, controller, nats, routines_api):
        routines_api.get_command_routine_run.return_value = _run()
        waiting = await _following(nats, controller.execute_routine(_routine()))

        waiting.cancel()

        with pytest.raises(asyncio.CancelledError):
            await waiting
        routines_api.stop_command_routine_run.assert_awaited_once_with(
            cell="test_cell", controller="test-controller", run="run-1"
        )

    async def test_cancelling_execute_with_a_failing_stop_still_cancels(
        self, controller, nats, routines_api
    ):
        routines_api.get_command_routine_run.return_value = _run()
        routines_api.stop_command_routine_run.side_effect = api.ApiException(
            status=503, reason="Service Unavailable"
        )
        waiting = await _following(nats, controller.execute_routine(_routine()))

        waiting.cancel()

        # A TaskGroup or an outer asyncio.timeout must see the cancellation, not the stop's error
        with pytest.raises(asyncio.CancelledError):
            await waiting
        routines_api.stop_command_routine_run.assert_awaited_once()

    @pytest.mark.parametrize("call", ["execute_routine", "start_routine"])
    async def test_cancelling_while_nova_starts_the_run_stops_it(
        self, controller, routines_api, call
    ):
        # NOVA has started the run, but its answer with the run id is still on its way
        requested, answer = asyncio.Event(), asyncio.Event()

        async def slow_start(**_kwargs):
            requested.set()
            await answer.wait()
            return _run()

        routines_api.start_command_routine_run.side_effect = slow_start
        calling = asyncio.ensure_future(getattr(controller, call)(_routine()))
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
        self, controller, routines_api
    ):
        requested, answer = asyncio.Event(), asyncio.Event()

        async def refused_start(**_kwargs):
            requested.set()
            await answer.wait()
            raise api.ApiException(status=409, reason="Conflict")

        routines_api.start_command_routine_run.side_effect = refused_start
        calling = asyncio.ensure_future(controller.execute_routine(_routine()))
        await requested.wait()

        calling.cancel()
        answer.set()

        with pytest.raises(asyncio.CancelledError):
            await calling
        routines_api.stop_command_routine_run.assert_not_awaited()

    async def test_starts_nothing_without_a_connected_nats_client(
        self, controller, nats, routines_api
    ):
        nats.is_connected = False

        # The robot would move without anyone waiting for it
        with pytest.raises(CommandRoutineError, match="NATS"):
            await controller.execute_routine(_routine())
        routines_api.plan_command_routine.assert_not_awaited()
        routines_api.start_command_routine_run.assert_not_awaited()

    async def test_a_read_that_times_out_is_not_reported_as_execute_timeout(
        self, controller, routines_api
    ):
        routines_api.get_command_routine_run.side_effect = TimeoutError("http read timed out")

        with pytest.raises(TimeoutError, match="http read timed out"):
            await controller.execute_routine(_routine())
        # The run could not be followed, so it is not left running
        routines_api.stop_command_routine_run.assert_awaited_once_with(
            cell="test_cell", controller="test-controller", run="run-1"
        )

    async def test_a_run_that_cannot_be_read_is_stopped(self, controller, routines_api):
        routines_api.get_command_routine_run.side_effect = api.ApiException(
            status=503, reason="Service Unavailable"
        )

        with pytest.raises(CommandRoutineError) as raised:
            await controller.execute_routine(_routine())
        assert raised.value.status == 503
        routines_api.stop_command_routine_run.assert_awaited_once_with(
            cell="test_cell", controller="test-controller", run="run-1"
        )

    async def test_a_failing_stop_does_not_hide_why_the_run_was_stopped(
        self, controller, routines_api
    ):
        routines_api.get_command_routine_run.side_effect = api.ApiException(
            status=503, reason="Service Unavailable"
        )
        routines_api.stop_command_routine_run.side_effect = api.ApiException(
            status=502, reason="Bad Gateway"
        )

        with pytest.raises(CommandRoutineError) as raised:
            await controller.execute_routine(_routine())
        assert raised.value.status == 503

    @pytest.mark.parametrize("timeout", [None, 0, -1, math.inf, math.nan])
    async def test_starts_nothing_without_a_finite_positive_timeout(
        self, controller, routines_api, timeout
    ):
        with pytest.raises(ValueError, match="timeout"):
            await controller.execute_routine(_routine(), timeout=timeout)
        routines_api.plan_command_routine.assert_not_awaited()
        routines_api.start_command_routine_run.assert_not_awaited()

    async def test_waits_one_hour_by_default(self):
        default = inspect.signature(Controller.execute_routine).parameters["timeout"].default

        assert default == 3600.0

    async def test_nats_disconnect_during_start_stops_the_run(self, controller, nats, routines_api):
        async def start_then_disconnect(**_kwargs):
            nats.is_connected = False
            return _run()

        routines_api.start_command_routine_run.side_effect = start_then_disconnect

        with pytest.raises(CommandRoutineError, match="NATS"):
            await controller.execute_routine(_routine())
        routines_api.stop_command_routine_run.assert_awaited_once_with(
            cell="test_cell", controller="test-controller", run="run-1"
        )


class TestStop:
    async def test_a_started_run_stops_itself(self, controller, routines_api):
        run = await controller.start_routine(_routine())

        stopped = await run.stop()

        routines_api.stop_command_routine_run.assert_awaited_once_with(
            cell="test_cell", controller="test-controller", run="run-1"
        )
        assert stopped.state == api.models.CommandRoutineRunState.STOPPED

    @pytest.mark.parametrize("by_id", [False, True])
    async def test_the_controller_stops_a_run_or_its_id(self, controller, routines_api, by_id):
        run = _run()

        stopped = await controller.stop_routine_run(run.run if by_id else run)

        routines_api.stop_command_routine_run.assert_awaited_once_with(
            cell="test_cell", controller="test-controller", run="run-1"
        )
        assert stopped.state == api.models.CommandRoutineRunState.STOPPED


def _stored_dataset() -> api.models.GetDatasetResponse:
    now = datetime(2026, 1, 1, tzinfo=timezone.utc)
    return api.models.GetDatasetResponse(
        dataset="default",
        revision=7,
        created_at=now,
        updated_at=now,
        poses=[],
        frames=[],
        command_routines=[command_routine("pick-and-place", commands=[move_joint_ptp([0.0] * 6)])],
    )


@pytest.fixture
def datasets_api():
    datasets_api = Mock()
    datasets_api.get_dataset = AsyncMock(return_value=_stored_dataset())
    datasets_api.resolve_dataset_command_routine = AsyncMock(
        return_value=command_routine("pick-and-place", commands=[move_joint_ptp([0.1] * 6)])
    )
    return datasets_api


@pytest.fixture
async def fetched(datasets_api) -> ds.Dataset:
    nova = Mock(spec=Nova)
    nova.api = Mock(datasets_api=datasets_api)
    return await ds.fetch(nova, "default", cell="cell")


class TestResolve:
    async def test_nova_resolves_the_routine_from_the_revision_fetched(self, fetched, datasets_api):
        routine = await fetched.command_routines["pick-and-place"].resolve()

        # Even if the dataset changed on NOVA since, what was inspected is what runs
        datasets_api.resolve_dataset_command_routine.assert_awaited_once_with(
            cell="cell", dataset="default", command_routine="pick-and-place", revision=7
        )
        assert isinstance(routine, CommandRoutine)
        assert routine.commands == [move_joint_ptp([0.1] * 6)]

    async def test_a_resolved_routine_is_not_resolved_again(self, fetched):
        routine = await fetched.command_routines["pick-and-place"].resolve()

        with pytest.raises(DatasetError, match="not a routine of a Dataset fetched from NOVA"):
            await routine.resolve()

    async def test_a_routine_built_in_code_has_nothing_to_resolve(self):
        with pytest.raises(DatasetError, match="not a routine of a Dataset fetched from NOVA"):
            await _routine().resolve()

    async def test_a_routine_of_a_dataset_read_from_a_file_is_not_resolved(self, tmp_path):
        path = tmp_path / "dataset.json"
        path.write_text(_stored_dataset().model_dump_json())
        dataset = await ds.read(path, base_dir=None)

        with pytest.raises(DatasetError, match="not a routine of a Dataset fetched from NOVA"):
            await dataset.command_routines["pick-and-place"].resolve()

    async def test_a_changed_copy_is_not_resolved(self, fetched, datasets_api):
        # NOVA would resolve the stored routine and drop the change without a word
        changed = fetched.command_routines["pick-and-place"].model_copy(update={"tcp": "Gripper"})

        with pytest.raises(DatasetError, match="not a routine of a Dataset fetched from NOVA"):
            await changed.resolve()
        datasets_api.resolve_dataset_command_routine.assert_not_awaited()

    async def test_frames_set_locally_are_not_ignored(self, fetched, datasets_api):
        # NOVA resolves with the frames stored on it, not with one measured at runtime
        fetched.set_frame("table", Pose((10, 0, 0, 0, 0, 0)))

        with pytest.raises(DatasetError, match=r"frames set locally.*\['table'\]"):
            await fetched.command_routines["pick-and-place"].resolve()
        datasets_api.resolve_dataset_command_routine.assert_not_awaited()

    async def test_missing_routine_raises_not_found(self, fetched, datasets_api):
        datasets_api.resolve_dataset_command_routine.side_effect = api.exceptions.NotFoundException(
            status=404, reason="not found"
        )

        with pytest.raises(DatasetNotFoundError):
            await fetched.command_routines["pick-and-place"].resolve()

    async def test_unresolvable_pose_raises_dataset_error_naming_it(self, fetched, datasets_api):
        datasets_api.resolve_dataset_command_routine.side_effect = (
            api.exceptions.UnprocessableEntityException(
                status=422, body='{"message": "pose \'slot\' cannot be resolved"}'
            )
        )

        with pytest.raises(DatasetError, match="slot"):
            await fetched.command_routines["pick-and-place"].resolve()
