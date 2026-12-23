"""Tests for how robot limits flow into plan requests (the "global limits" behaviour).

The two planning paths treat user ``MotionSettings`` differently, and that divergence is the
subtle part worth locking in:

- ``_plan_with_collision_check`` (collision-checked ``plan_trajectory``) keeps
  ``MotionGroupSetup.global_limits`` at the controller maximum and sends the user limits as a
  per-segment ``limits_override`` inside each motion command.
- ``_plan_collision_free`` has no per-segment override, so the user limits are folded directly
  into ``global_limits`` -- then clamped back down to the controller maximum (a workaround until
  the collision-free planner clamps server-side).

These tests also assert the no-mutation invariants of the setup helpers, since both paths must
deep-copy the caller's setup before patching it.
"""

from unittest.mock import AsyncMock, MagicMock

import pytest

from nova.actions import cartesian_ptp, collision_free
from nova.api import models
from nova.cell.motion_group import MotionGroup, _with_collision_setup
from nova.core.gateway import ApiGateway
from nova.types.motion_settings import DEFAULT_TCP_VELOCITY_LIMIT, MotionSettings
from nova.utils.motion_group_setup import motion_group_setup_from_motion_group_description

CONTROLLER_MAX_TCP_VELOCITY = 250.0
CONTROLLER_MAX_JOINT_VELOCITY = 3.0
START = (0.0,) * 6


def _controller_max_description() -> models.MotionGroupDescription:
    """A description whose auto (controller-max) limits are deliberately high."""
    return models.MotionGroupDescription(
        motion_group_model="UniversalRobots_UR5e",
        operation_limits=models.OperationLimits(
            auto_limits=models.LimitSet(
                joints=[
                    models.JointLimits(velocity=CONTROLLER_MAX_JOINT_VELOCITY, acceleration=10.0)
                    for _ in range(6)
                ],
                tcp=models.CartesianLimits(velocity=CONTROLLER_MAX_TCP_VELOCITY),
            )
        ),
    )


def _motion_group() -> MotionGroup:
    api_client = MagicMock(spec=ApiGateway)
    api_client.trajectory_planning_api = MagicMock()
    api_client.trajectory_planning_api.plan_trajectory = AsyncMock(return_value=MagicMock())
    api_client.trajectory_planning_api.plan_collision_free = AsyncMock()
    return MotionGroup(
        api_client=api_client, cell="cell", controller_id="ur5e", motion_group_id="0"
    )


def _joint_trajectory() -> models.JointTrajectory:
    return models.JointTrajectory(
        joint_positions=[[0.0] * 6, [0.1] * 6], times=[0.0, 1.0], locations=[0.0, 1.0]
    )


def _collision_free_response(traj: models.JointTrajectory) -> MagicMock:
    response = MagicMock()
    response.response = traj
    return response


def _collision_setup() -> models.CollisionSetup:
    collider = models.Collider(
        shape=models.Sphere(radius=1.0),
        pose=models.Pose(position=[1.0, 0.0, 0.0], orientation=[0.0, 0.0, 0.0]),
    )
    return models.CollisionSetup(colliders={"c": collider})


# ---------------------------------------------------------------------------
# Collision-checked path: user limits -> per-segment override, global stays at max
# ---------------------------------------------------------------------------


@pytest.mark.asyncio
async def test_collision_check_sends_user_limits_as_override_and_keeps_global_at_max():
    setup = motion_group_setup_from_motion_group_description(_controller_max_description())
    motion_group = _motion_group()

    await motion_group._plan_with_collision_check(
        actions=[
            cartesian_ptp((1, 2, 3, 0, 0, 0), settings=MotionSettings(tcp_velocity_limit=10.0))
        ],
        tcp="Flange",
        motion_group_setup=setup,
        start_joint_position=START,
    )

    plan_trajectory = motion_group._api_client.trajectory_planning_api.plan_trajectory
    plan_trajectory.assert_awaited_once()
    request = plan_trajectory.await_args.kwargs["plan_trajectory_request"]

    # global_limits is left at the controller maximum...
    assert request.motion_group_setup.global_limits.tcp.velocity == CONTROLLER_MAX_TCP_VELOCITY
    # ...while the user's limit is applied per-segment as a limits_override.
    assert request.motion_commands[0].limits_override is not None
    assert request.motion_commands[0].limits_override.tcp_velocity_limit == 10.0


@pytest.mark.asyncio
async def test_collision_check_does_not_mutate_caller_setup():
    setup = motion_group_setup_from_motion_group_description(_controller_max_description())
    motion_group = _motion_group()

    await motion_group._plan_with_collision_check(
        actions=[
            cartesian_ptp((1, 2, 3, 0, 0, 0), settings=MotionSettings(tcp_velocity_limit=10.0))
        ],
        tcp="Flange",
        motion_group_setup=setup,
        start_joint_position=START,
    )

    # The caller's setup must be untouched: limits unchanged and no "collision-check" key added.
    assert setup.global_limits.tcp.velocity == CONTROLLER_MAX_TCP_VELOCITY
    assert "collision-check" not in setup.collision_setups


# ---------------------------------------------------------------------------
# Collision-free path: user limits folded into global_limits (no per-segment override)
# ---------------------------------------------------------------------------


@pytest.mark.asyncio
async def test_collision_free_folds_user_limits_into_global():
    setup = motion_group_setup_from_motion_group_description(_controller_max_description())
    motion_group = _motion_group()
    traj = _joint_trajectory()
    plan_collision_free = AsyncMock(return_value=_collision_free_response(traj))
    motion_group._api_client.trajectory_planning_api.plan_collision_free = plan_collision_free

    # Joint-space target avoids the inverse-kinematics round-trip, keeping this a focused unit test.
    result = await motion_group._plan_collision_free(
        action=collision_free((0.1,) * 6, settings=MotionSettings(tcp_velocity_limit=10.0)),
        tcp=None,
        motion_group_setup=setup,
        start_joint_position=START,
    )

    assert result == traj
    plan_collision_free.assert_awaited_once()
    request = plan_collision_free.await_args.kwargs["plan_collision_free_request"]
    # No per-segment override exists for collision-free; the user limit lives in global_limits.
    assert request.motion_group_setup.global_limits.tcp.velocity == 10.0


@pytest.mark.asyncio
async def test_collision_free_forwards_constraint_to_request():
    setup = motion_group_setup_from_motion_group_description(_controller_max_description())
    motion_group = _motion_group()
    plan_collision_free = AsyncMock(return_value=_collision_free_response(_joint_trajectory()))
    motion_group._api_client.trajectory_planning_api.plan_collision_free = plan_collision_free

    constraint = models.DirectionConstraint(
        world=[0.0, 0.0, 1.0], tcp=[0.0, 1.0, 0.0], tolerance=0.05
    )

    await motion_group._plan_collision_free(
        action=collision_free((0.1,) * 6, constraints=[constraint]),
        tcp=None,
        motion_group_setup=setup,
        start_joint_position=START,
    )

    request = plan_collision_free.await_args.kwargs["plan_collision_free_request"]
    assert request.constraint == constraint


@pytest.mark.asyncio
async def test_collision_free_default_settings_clamp_global_to_default_velocity():
    """Even without explicit user limits, collision_free folds the *default* MotionSettings
    (``tcp_velocity_limit`` defaults to 50 mm/s) into global_limits, clamping the controller max.
    """
    setup = motion_group_setup_from_motion_group_description(_controller_max_description())
    motion_group = _motion_group()
    plan_collision_free = AsyncMock(return_value=_collision_free_response(_joint_trajectory()))
    motion_group._api_client.trajectory_planning_api.plan_collision_free = plan_collision_free

    await motion_group._plan_collision_free(
        action=collision_free((0.1,) * 6),
        tcp=None,
        motion_group_setup=setup,
        start_joint_position=START,
    )

    request = plan_collision_free.await_args.kwargs["plan_collision_free_request"]
    assert request.motion_group_setup.global_limits.tcp.velocity == DEFAULT_TCP_VELOCITY_LIMIT


@pytest.mark.asyncio
async def test_collision_free_does_not_mutate_caller_setup():
    setup = motion_group_setup_from_motion_group_description(_controller_max_description())
    motion_group = _motion_group()
    plan_collision_free = AsyncMock(return_value=_collision_free_response(_joint_trajectory()))
    motion_group._api_client.trajectory_planning_api.plan_collision_free = plan_collision_free

    await motion_group._plan_collision_free(
        action=collision_free((0.1,) * 6, settings=MotionSettings(tcp_velocity_limit=10.0)),
        tcp=None,
        motion_group_setup=setup,
        start_joint_position=START,
    )

    assert setup.global_limits.tcp.velocity == CONTROLLER_MAX_TCP_VELOCITY


@pytest.mark.asyncio
async def test_collision_free_clamps_tcp_limit_above_controller_max():
    """A user TCP limit above the controller maximum is clamped back to the controller maximum.

    WORKAROUND behaviour: folding would otherwise raise global_limits above what the hardware
    supports. Clamping keeps the collision-free request within the controller ceiling.
    """
    setup = motion_group_setup_from_motion_group_description(_controller_max_description())
    motion_group = _motion_group()
    plan_collision_free = AsyncMock(return_value=_collision_free_response(_joint_trajectory()))
    motion_group._api_client.trajectory_planning_api.plan_collision_free = plan_collision_free

    await motion_group._plan_collision_free(
        action=collision_free(
            (0.1,) * 6, settings=MotionSettings(tcp_velocity_limit=CONTROLLER_MAX_TCP_VELOCITY * 4)
        ),
        tcp=None,
        motion_group_setup=setup,
        start_joint_position=START,
    )

    request = plan_collision_free.await_args.kwargs["plan_collision_free_request"]
    assert request.motion_group_setup.global_limits.tcp.velocity == CONTROLLER_MAX_TCP_VELOCITY


@pytest.mark.asyncio
async def test_collision_free_clamps_joint_limits_above_controller_max():
    """User joint velocity limits above the controller maximum are clamped element-wise."""
    setup = motion_group_setup_from_motion_group_description(_controller_max_description())
    motion_group = _motion_group()
    plan_collision_free = AsyncMock(return_value=_collision_free_response(_joint_trajectory()))
    motion_group._api_client.trajectory_planning_api.plan_collision_free = plan_collision_free

    too_fast = (CONTROLLER_MAX_JOINT_VELOCITY * 3,) * 6
    await motion_group._plan_collision_free(
        action=collision_free((0.1,) * 6, settings=MotionSettings(joint_velocity_limits=too_fast)),
        tcp=None,
        motion_group_setup=setup,
        start_joint_position=START,
    )

    request = plan_collision_free.await_args.kwargs["plan_collision_free_request"]
    joints = request.motion_group_setup.global_limits.joints
    assert all(joint.velocity == CONTROLLER_MAX_JOINT_VELOCITY for joint in joints)


# ---------------------------------------------------------------------------
# _with_collision_setup helper
# ---------------------------------------------------------------------------


def _bare_setup() -> models.MotionGroupSetup:
    return models.MotionGroupSetup(motion_group_model="test", cycle_time=8, collision_setups=None)


def test_with_collision_setup_registers_under_key():
    collision_setup = _collision_setup()

    result = _with_collision_setup(_bare_setup(), "collision-check", collision_setup)

    assert result.collision_setups is not None
    assert result.collision_setups["collision-check"] == collision_setup


def test_with_collision_setup_does_not_mutate_caller():
    setup = _bare_setup()

    result = _with_collision_setup(setup, "collision-check", _collision_setup())

    # Input setup is deep-copied: its collision_setups stays None.
    assert setup.collision_setups is None
    assert "collision-check" in result.collision_setups


def test_with_collision_setup_none_collision_is_noop():
    result = _with_collision_setup(_bare_setup(), "collision-check", None)

    assert result.collision_setups is not None
    assert "collision-check" not in result.collision_setups


# ---------------------------------------------------------------------------
# Collision-free path: one location unit per action (NDX-956)
# ---------------------------------------------------------------------------


@pytest.mark.asyncio
async def test_collision_free_with_intermediate_waypoints_executes_with_actions():
    """RRT returns one location unit per internal waypoint; ``plan()`` must rescale each
    collision-free segment to one unit so ``TrajectoryCursor`` accepts the real action list."""
    import asyncio
    import contextlib

    from nova.actions import joint_ptp
    from nova.cell.movement_controller.trajectory_cursor import TrajectoryCursor

    setup = motion_group_setup_from_motion_group_description(_controller_max_description())
    motion_group = _motion_group()
    rrt_traj = models.JointTrajectory(
        joint_positions=[[0.0] * 6, [0.1] * 6, [0.2] * 6, [0.3] * 6],
        times=[0.0, 1.0, 2.0, 3.0],
        locations=[0.0, 1.0, 2.0, 3.0],
    )
    motion_group._api_client.trajectory_planning_api.plan_collision_free = AsyncMock(
        side_effect=lambda **_: _collision_free_response(rrt_traj.model_copy(deep=True))
    )
    motion_group._api_client.trajectory_planning_api.plan_trajectory = AsyncMock(
        return_value=_collision_free_response(
            models.JointTrajectory(
                joint_positions=[[0.3] * 6, [0.4] * 6], times=[0.0, 1.0], locations=[0.0, 1.0]
            )
        )
    )
    actions = [collision_free((0.3,) * 6), collision_free((0.3,) * 6), joint_ptp((0.4,) * 6)]

    trajectory = await motion_group._plan(
        actions, tcp=None, start_joint_position=START, motion_group_setup=setup
    )

    assert trajectory.locations[-1] == pytest.approx(len(actions))
    cursor = TrajectoryCursor(
        motion_id="rrt",
        motion_group_state_stream=AsyncMock(),
        joint_trajectory=trajectory,
        actions=actions,
    )
    cursor._initialize_task.cancel()
    with contextlib.suppress(asyncio.CancelledError):
        await cursor._initialize_task


def test_public_with_collision_setup_keeps_existing_safety_setup():
    from nova.utils.motion_group_setup import with_collision_setup

    safety = _collision_setup()
    scene = _collision_setup()
    setup = _bare_setup().model_copy(update={"collision_setups": {"safety": safety}})

    result = with_collision_setup(setup, "scene", scene)

    assert result.collision_setups == {"safety": safety, "scene": scene}
    assert setup.collision_setups == {"safety": safety}
