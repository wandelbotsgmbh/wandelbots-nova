"""A viewer shows the plans of action lists and of command routines the same way."""

from unittest.mock import AsyncMock, Mock, patch

from nova import api
from nova.actions import cartesian_ptp, io_write, joint_ptp, linear
from nova.actions.mock import wait
from nova.command_routines import (
    CommandRoutineError,
    command_routine,
    generated_motion,
    local_pose,
    marker,
    move_circular,
    move_joint_ptp,
    move_linear,
    set_io,
)
from nova.exceptions import PlanTrajectoryFailed
from nova.types import Pose
from nova.viewers import PlannedMotion, Rerun, Target, Viewer
from nova.viewers.plan import from_actions, from_routine

_TRAJECTORY = api.models.JointTrajectory(
    joint_positions=[[0.0] * 6, [0.1] * 6], times=[0.0, 1.0], locations=[0.0, 1.0]
)
_SETUP = api.models.CollisionSetup(colliders={})


def _inline(pose: Pose, frame=None) -> api.models.InlinePose:
    return api.models.InlinePose(
        pose=pose.to_api_model(),
        frame=frame or api.models.WorldFrameReference(),
        tcp="Flange",
        kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
    )


def _routine(*commands):
    return command_routine(
        "routine",
        motion_group="0@ur",
        tcp="Flange",
        motion_group_setup=api.models.MotionGroupSetup(
            motion_group_model="UniversalRobots_UR10e",
            cycle_time=8,
            collision_setups={"scene": _SETUP},
        ),
        commands=list(commands),
    )


class TestFromActions:
    def test_targets_follow_the_actions(self):
        pose = Pose((1, 2, 3, 0, 0, 0))
        actions = [
            joint_ptp((0.0,) * 6),
            io_write("OUT#1", True),
            linear(pose),
            wait(1),
            cartesian_ptp(pose, collision_setup=_SETUP),
        ]

        plan = from_actions(actions, Mock(), "Flange", trajectory=_TRAJECTORY)

        assert plan.targets == [
            Target("joint_ptp", joints=(0.0,) * 6),
            Target("Write"),
            Target("linear", pose=pose),
            Target("cartesian_ptp", pose=pose),
        ]
        assert list(plan.collision_setups.values()) == [_SETUP]
        assert plan.trajectory is _TRAJECTORY
        assert plan.actions == actions
        assert plan.error is None

    def test_a_failed_plan_keeps_where_planning_stopped(self):
        response = api.models.PlanTrajectoryFailedResponse(
            error_feedback=api.models.FeedbackSingularity(),
            error_location_on_trajectory=0.5,
            joint_trajectory=_TRAJECTORY,
        )
        error = PlanTrajectoryFailed(response, "0@ur")

        plan = from_actions([joint_ptp((0.0,) * 6)], Mock(), "Flange", error=error)

        assert plan.error is error
        assert plan.failure is response
        assert plan.trajectory is _TRAJECTORY


class TestFromRoutine:
    def test_targets_follow_the_commands(self):
        start, via, end = (Pose((x, 0, 0, 0, 0, 0)) for x in (1, 2, 3))
        routine = _routine(
            move_joint_ptp([0.0] * 6),
            set_io("OUT#1", True),
            move_linear(_inline(start)),
            move_circular(_inline(end), via_pose=_inline(via)),
            generated_motion(
                _inline(end), api.models.MotionGenerator(algorithm=api.models.RRTConnectAlgorithm())
            ),
            marker("done"),
        )
        plan = api.models.PlanCommandRoutineResponse(
            command_routine="routine", joint_trajectory=_TRAJECTORY, commands=[]
        )

        planned = from_routine(routine, Mock(), plan=plan)

        assert planned.targets == [
            Target("joint_ptp", joints=(0.0,) * 6),
            Target("set_io"),
            Target("linear", pose=start),
            Target("circular", pose=end),
            Target("collision_free", pose=end),
            Target("marker"),
        ]
        assert planned.tcp == "Flange"
        assert planned.collision_setups == {"scene": _SETUP}
        assert planned.trajectory is _TRAJECTORY
        assert planned.actions is None

    def test_poses_the_viewer_cannot_place_are_marked_unplaced(self):
        routine = _routine(
            move_linear(local_pose("pick")),
            move_linear(
                _inline(Pose((1, 0, 0, 0, 0, 0)), api.models.DatasetFrameReference(frame="table"))
            ),
        )

        assert from_routine(routine, Mock()).targets == [
            Target("linear", unplaced=True),
            Target("linear", unplaced=True),
        ]

    def test_a_failed_plan_keeps_where_planning_stopped(self):
        failure = api.models.CommandRoutineFailure(
            code=api.models.CommandRoutineErrorCode.PLANNING_FAILED,
            message="Command 0 (motion_command) cannot be planned",
            command_index=0,
            joint_trajectory=_TRAJECTORY,
        )
        error = CommandRoutineError(failure.message, status=422, failure=failure)

        planned = from_routine(_routine(move_joint_ptp([0.0] * 6)), Mock(), error=error)

        assert planned.error is error
        assert planned.failure is failure
        assert planned.trajectory is _TRAJECTORY


class _ActionListViewer(Viewer):
    """A viewer written before command routines: it knows only the action list hooks."""

    def __init__(self):
        self.success = AsyncMock()
        self.failure = AsyncMock()

    def configure(self, nova):
        pass

    def cleanup(self):
        pass

    async def log_planning_success(self, actions, trajectory, tcp, motion_group):
        await self.success(actions, trajectory, tcp, motion_group)

    async def log_planning_failure(self, actions, error, tcp, motion_group):
        await self.failure(actions, error, tcp, motion_group)


class TestViewerDefault:
    async def test_plans_of_action_lists_reach_the_action_list_hooks(self):
        viewer = _ActionListViewer()
        actions = [joint_ptp((0.0,) * 6)]
        motion_group = Mock()
        error = Exception("no")

        await viewer.log_plan(from_actions(actions, motion_group, "Flange", trajectory=_TRAJECTORY))
        await viewer.log_plan(from_actions(actions, motion_group, "Flange", error=error))

        viewer.success.assert_awaited_once_with(actions, _TRAJECTORY, "Flange", motion_group)
        viewer.failure.assert_awaited_once_with(actions, error, "Flange", motion_group)

    async def test_plans_of_routines_are_ignored(self):
        viewer = _ActionListViewer()

        await viewer.log_plan(from_routine(_routine(move_joint_ptp([0.0] * 6)), Mock()))

        viewer.success.assert_not_awaited()
        viewer.failure.assert_not_awaited()


@patch("nova_rerun_bridge.NovaRerunBridge")
class TestRerunLogPlan:
    def _viewer(self, bridge_class) -> tuple[Rerun, AsyncMock]:
        bridge = AsyncMock()
        bridge.log_collision_setups = Mock()
        bridge_class.return_value = bridge
        viewer = Rerun(show_safety_zones=False, tcp_tools={"Flange": "tool.stl"})
        viewer.configure(Mock())
        return viewer, bridge

    async def test_draws_targets_trajectory_and_collision_setups(self, bridge_class):
        viewer, bridge = self._viewer(bridge_class)
        motion_group = Mock(id="0@ur")
        targets = [Target("joint_ptp", joints=(0.0,) * 6)]

        await viewer.log_plan(
            PlannedMotion(
                motion_group=motion_group,
                tcp="Flange",
                targets=targets,
                collision_setups={"scene": _SETUP},
                trajectory=_TRAJECTORY,
            )
        )

        bridge.log_targets.assert_awaited_once_with(
            targets, motion_group=motion_group, tcp="Flange"
        )
        trajectory = bridge.log_trajectory.await_args.kwargs
        assert trajectory["tcp"] == "Flange"
        assert trajectory["motion_group"] is motion_group
        assert trajectory["collision_setups"] == {"scene": _SETUP}
        assert trajectory["tool_asset"] == "tool.stl"
        bridge.log_collision_setups.assert_called_once_with(collision_setups={"scene": _SETUP})
        bridge.log_error_feedback.assert_not_awaited()

    async def test_a_failed_routine_plan_shows_novas_feedback(self, bridge_class):
        viewer, bridge = self._viewer(bridge_class)
        failure = api.models.CommandRoutineFailure(
            code=api.models.CommandRoutineErrorCode.PLANNING_FAILED,
            message="Command 0 (motion_command) cannot be planned",
            error_feedback=api.models.FeedbackSingularity(),
            joint_trajectory=_TRAJECTORY,
        )
        error = CommandRoutineError(failure.message, status=422, failure=failure)

        with patch("rerun.log") as rr_log:
            await viewer.log_plan(
                from_routine(_routine(move_joint_ptp([0.0] * 6)), Mock(id="0@ur"), error=error)
            )

        bridge.log_error_feedback.assert_awaited_once_with(failure)
        bridge.log_trajectory.assert_awaited_once()
        (entity, text), _ = rr_log.call_args
        assert entity == "planning/errors"
        assert (
            "Command 0 (motion_command) cannot be planned" in text.text.as_arrow_array()[0].as_py()
        )
