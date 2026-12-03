from datetime import datetime, timezone
from unittest.mock import AsyncMock, MagicMock, Mock

import pytest

from nova import api
from nova.cell.motion_group import MotionGroup
from nova.command_routines import (
    CommandRoutine,
    CommandRoutineError,
    UnsupportedRoutineCommand,
    command_routine,
    move_joint_ptp,
    set_io,
)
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


def _run(state=api.models.CommandRoutineRunState.RUNNING) -> api.models.CommandRoutineRun:
    return api.models.CommandRoutineRun(
        run="run-1",
        controller="test-controller",
        command_routine="routine",
        state=state,
        created_at=datetime(2026, 1, 1, tzinfo=timezone.utc),
    )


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
def motion_group(routines_api):
    api_client = MagicMock()
    api_client.command_routines_api = routines_api
    return MotionGroup(
        api_client=api_client,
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
        self, motion_group, routines_api
    ):
        # GIVEN a routine written for another motion group
        routine = _routine(motion_group="0@other")

        # WHEN
        plan = await routine.plan(motion_group)

        # THEN NOVA plans it for this controller and motion group, the routine itself stays as authored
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

    async def test_io_only_routine_is_planned_without_a_motion_group(
        self, motion_group, routines_api
    ):
        # GIVEN a routine without a motion group setup, which NOVA rejects with a motion group
        routine = command_routine("io", commands=[set_io("OUT#1", True)])
        routines_api.plan_command_routine.side_effect = None
        routines_api.plan_command_routine.return_value = api.models.PlanCommandRoutineResponse(
            command_routine="io", commands=[]
        )

        # WHEN
        plan = await routine.plan(motion_group)

        # THEN only the controller is passed
        assert _plan_request(routines_api).controller == "test-controller"
        assert _plan_request(routines_api).command_routine.motion_group is None
        assert plan.joint_trajectory is None


class TestExecute:
    async def test_plans_the_routine_and_runs_that_plan(self, motion_group, routines_api):
        # GIVEN
        routine = _routine(motion_group="0@test-controller")

        # WHEN
        await routine.execute(motion_group)

        # THEN the plan NOVA returned is sent as it is, to this controller and motion group
        planned = _plan(motion_group=api.models.MotionGroupReference(id="0@test-controller"))
        request = _start_request(routines_api)
        assert request.model_dump() == planned.model_dump()
        assert routines_api.start_command_routine_run.await_args.kwargs["controller"] == (
            "test-controller"
        )
        assert request.motion_group == api.models.MotionGroupReference(id="0@test-controller")

    async def test_routine_of_this_motion_group_is_planned_as_it_is(
        self, motion_group, routines_api
    ):
        # GIVEN a routine that names this motion group
        routine = _routine(motion_group="0@test-controller")

        # WHEN
        await routine.execute(motion_group)

        # THEN
        request = routines_api.plan_command_routine.await_args.kwargs[
            "plan_command_routine_request"
        ]
        assert request.controller == "test-controller"
        assert request.command_routine is routine

    async def test_routine_of_another_motion_group_is_planned_and_run_on_this_one(
        self, motion_group, routines_api
    ):
        # GIVEN
        routine = _routine(motion_group="0@other")

        # WHEN
        await routine.execute(motion_group)

        # THEN
        plan_request = routines_api.plan_command_routine.await_args.kwargs[
            "plan_command_routine_request"
        ]
        assert plan_request.command_routine.motion_group == api.models.MotionGroupReference(
            id="0@test-controller"
        )
        assert _start_request(routines_api).motion_group.id == "0@test-controller"

    async def test_runs_a_given_plan_without_planning_again(self, motion_group, routines_api):
        # GIVEN a plan that was drawn before
        plan = _plan(motion_group=api.models.MotionGroupReference(id="0@test-controller"))

        # WHEN
        await _routine().execute(motion_group, plan)

        # THEN what was drawn is what runs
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
    async def test_a_plan_that_does_not_fit_is_not_run(self, motion_group, routines_api, plan):
        # GIVEN a plan of another routine or for another robot
        routine = _routine()

        # WHEN
        # THEN NOVA would run it without comparing it with the routine or the robot
        with pytest.raises(CommandRoutineError, match="plan"):
            await routine.execute(motion_group, plan)
        routines_api.start_command_routine_run.assert_not_awaited()

    async def test_io_only_plan_is_run_without_a_motion_group(self, motion_group, routines_api):
        # GIVEN
        routine = command_routine("io", commands=[set_io("OUT#1", True)])
        plan = api.models.PlanCommandRoutineResponse(
            command_routine="io",
            commands=[
                api.models.CommandRoutinePlanCommand(location=0.0, command=set_io("OUT#1", True))
            ],
        )

        # WHEN
        await routine.execute(motion_group, plan)

        # THEN
        assert _start_request(routines_api).motion_group is None

    async def test_returns_the_started_run_without_waiting(self, motion_group, routines_api):
        # GIVEN
        # WHEN
        run = await _routine().execute(motion_group)

        # THEN the run NOVA accepted is returned, nothing is polled or stopped
        assert run.run == "run-1"
        assert run.state == api.models.CommandRoutineRunState.RUNNING
        routines_api.get_command_routine_run.assert_not_awaited()
        routines_api.stop_command_routine_run.assert_not_awaited()

    @pytest.mark.parametrize(
        "status, error", [(501, UnsupportedRoutineCommand), (422, CommandRoutineError)]
    )
    async def test_nova_rejection_names_the_command(
        self, motion_group, routines_api, status, error
    ):
        # GIVEN
        failure = api.models.CommandRoutineFailure(
            code=api.models.CommandRoutineErrorCode.NOT_IMPLEMENTED,
            message="command 0 'spline' is rejected",
            command_index=0,
        )
        routines_api.start_command_routine_run.side_effect = api.ApiException(
            status=status, data=failure
        )

        # WHEN
        # THEN the status and NOVA's failure are kept, e.g. to retry a 409
        with pytest.raises(error, match="command 0") as raised:
            await _routine().execute(motion_group)
        assert raised.value.status == status
        assert raised.value.failure == failure

    async def test_a_planning_failure_keeps_where_planning_stopped(
        self, motion_group, routines_api
    ):
        # GIVEN NOVA could plan the routine only up to a singularity in its second motion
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

        # WHEN
        # THEN e.g. to draw the part that could be planned and mark where it stopped
        with pytest.raises(CommandRoutineError, match="Command 1") as raised:
            await _routine().plan(motion_group)
        assert raised.value.status == 422
        assert raised.value.failure is not None
        assert raised.value.failure.code == api.models.CommandRoutineErrorCode.PLANNING_FAILED
        assert raised.value.failure.command_index == 1
        assert raised.value.failure.error_location_on_trajectory == 1.12
        assert raised.value.failure.joint_trajectory == failure.joint_trajectory

    async def test_an_error_without_a_routine_failure_keeps_the_status(
        self, motion_group, routines_api
    ):
        # GIVEN the API gateway answers before the routines service, e.g. for an unknown controller
        routines_api.start_command_routine_run.side_effect = api.ApiException(
            status=404,
            data=api.models.Error(code="NotFound", message="controller 'missing' not found"),
        )

        # WHEN
        # THEN
        with pytest.raises(CommandRoutineError, match="controller 'missing'") as raised:
            await _routine().execute(motion_group)
        assert raised.value.status == 404
        assert raised.value.failure is None


class TestStop:
    @pytest.mark.parametrize("by_id", [False, True])
    async def test_stops_the_run_given_or_its_id(self, motion_group, routines_api, by_id):
        # GIVEN
        run = _run()

        # WHEN
        stopped = await CommandRoutine.stop(motion_group, run.run if by_id else run)

        # THEN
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
        # GIVEN
        resolved = command_routine("pick-and-place", commands=[move_joint_ptp([0.0] * 6)])
        nova = _nova_mock(resolve_dataset_command_routine=resolved)

        # WHEN
        routine = await CommandRoutine.resolve(
            nova, "default", "pick-and-place", cell="cell", revision=2
        )

        # THEN
        assert routine == resolved
        nova.api.datasets_api.resolve_dataset_command_routine.assert_awaited_once_with(
            cell="cell", dataset="default", command_routine="pick-and-place", revision=2
        )

    async def test_missing_routine_raises_not_found(self):
        # GIVEN
        nova = _nova_mock(
            resolve_dataset_command_routine=api.exceptions.NotFoundException(
                status=404, reason="not found"
            )
        )

        # WHEN
        # THEN
        with pytest.raises(DatasetNotFoundError):
            await CommandRoutine.resolve(nova, "default", "missing")

    async def test_unresolvable_pose_raises_dataset_error_naming_it(self):
        # GIVEN
        nova = _nova_mock(
            resolve_dataset_command_routine=api.exceptions.UnprocessableEntityException(
                status=422, body='{"message": "pose \'slot\' cannot be resolved"}'
            )
        )

        # WHEN
        # THEN
        with pytest.raises(DatasetError, match="slot"):
            await CommandRoutine.resolve(nova, "default", "pick-and-place")
