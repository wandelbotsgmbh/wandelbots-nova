from datetime import datetime, timezone
from unittest.mock import AsyncMock, MagicMock

import pytest

from nova import api
from nova.actions import after_start, cartesian_ptp, collision_free, io_write, jnt, linear, wait
from nova.actions.base import Action
from nova.actions.container import CombinedActions
from nova.actions.io import ReadAction
from nova.cell.motion_group import MotionGroup, split_actions_into_batches
from nova.command_routines import command_routine, move_joint_ptp
from nova.core.gateway import ApiGateway
from nova.exceptions import InconsistentCollisionScenes
from nova.types import Pose
from nova.types.motion_settings import MotionSettings
from nova.utils.collision_setup import compare_collision_setups, validate_collision_setups


@pytest.mark.asyncio
async def test_empty_list():
    assert split_actions_into_batches([]) == []


def create_collision_setup(
    *, radius: float = 1.0, collider_id: str | None = None
) -> api.models.CollisionSetup:
    collider_id = collider_id or f"test_collider_{radius}"
    collider = api.models.Collider(
        shape=api.models.Sphere(radius=radius),
        pose=api.models.Pose(position=[radius, 0, 0], orientation=[0, 0, 0]),
    )
    return api.models.CollisionSetup(colliders={collider_id: collider})


@pytest.fixture
def collision_setup():
    return create_collision_setup()


@pytest.mark.asyncio
async def test_only_actions():
    # Create only normal actions.
    a1 = linear((-60.4, -652.0, 851.3, 2.14, 2.14, -0.357))
    a2 = cartesian_ptp((-91.4, -462.0, 851.3, 2.14, 2.14, -0.357))
    a3 = linear((10, 20, 30, 1, 2, 3))
    # Expect a single batch containing all the actions.
    assert split_actions_into_batches([a1, a2, a3]) == [[a1, a2, a3]]


@pytest.mark.asyncio
async def test_only_collision_free(collision_setup):
    # Create only collision free motions.
    cfm1 = collision_free((1, 2, 3, 4, 5, 6), collision_setup=collision_setup)
    cfm2 = collision_free((7, 8, 9, 10, 11, 12), collision_setup=collision_setup)
    # Each collision free motion should be yielded immediately.
    assert split_actions_into_batches([cfm1, cfm2]) == [[cfm1], [cfm2]]


@pytest.mark.asyncio
async def test_collision_free_first(collision_setup):
    # Collision free motion comes first.
    cfm1 = collision_free((1, 2, 3, 4, 5, 6), collision_setup=collision_setup)
    a1 = linear((0, 0, 0, 0, 0, 0))
    a2 = cartesian_ptp((1, 1, 1, 1, 1, 1))
    # Expect: first the collision free motion, then the batch of actions.
    assert split_actions_into_batches([cfm1, a1, a2]) == [[cfm1], [a1, a2]]


@pytest.mark.asyncio
async def test_collision_free_last(collision_setup):
    # Collision free motion comes last.
    a1 = linear((0, 0, 0, 0, 0, 0))
    a2 = cartesian_ptp((1, 1, 1, 1, 1, 1))
    cfm1 = collision_free((1, 2, 3, 4, 5, 6), collision_setup=collision_setup)
    # Expect: first a batch of actions, then the collision free motion.
    assert split_actions_into_batches([a1, a2, cfm1]) == [[a1, a2], [cfm1]]


@pytest.mark.asyncio
async def test_interleaved(collision_setup):
    # Test interleaved actions and collision free motions.
    a1 = linear((0, 0, 0, 0, 0, 0))
    a2 = cartesian_ptp((1, 1, 1, 1, 1, 1))
    a3 = linear((2, 2, 2, 2, 2, 2))
    cfm1 = collision_free((10, 20, 30, 40, 50, 60), collision_setup=collision_setup)
    cfm2 = collision_free((70, 80, 90, 100, 110, 120), collision_setup=collision_setup)

    actions = [a1, cfm1, a2, cfm2, a3]
    expected = [[a1], [cfm1], [a2], [cfm2], [a3]]
    assert split_actions_into_batches(actions) == expected


@pytest.mark.asyncio
async def test_multiple_collision_free_in_row(collision_setup):
    # Sequence: [action, collision free, collision free, action]
    a1 = linear((0, 0, 0, 0, 0, 0))
    a2 = cartesian_ptp((1, 1, 1, 1, 1, 1))
    cfm1 = collision_free((10, 20, 30, 40, 50, 60), collision_setup=collision_setup)
    cfm2 = collision_free((70, 80, 90, 100, 110, 120), collision_setup=collision_setup)

    expected = [[a1], [cfm1], [cfm2], [a2]]
    assert split_actions_into_batches([a1, cfm1, cfm2, a2]) == expected


@pytest.mark.asyncio
async def test_complex_sequence(collision_setup):
    # A more complex sequence mixing several patterns:
    # Sequence: [a1, cfm1, cfm2, a2, a3, cfm3]
    a1 = linear((0, 0, 0, 0, 0, 0))
    a2 = cartesian_ptp((1, 1, 1, 1, 1, 1))
    a3 = linear((2, 2, 2, 2, 2, 2))
    cfm1 = collision_free((10, 20, 30, 40, 50, 60), collision_setup=collision_setup)
    cfm2 = collision_free((70, 80, 90, 100, 110, 120), collision_setup=collision_setup)
    cfm3 = collision_free((130, 140, 150, 160, 170, 180), collision_setup=collision_setup)

    actions = [a1, cfm1, cfm2, a2, a3, cfm3]
    expected = [[a1], [cfm1], [cfm2], [a2, a3], [cfm3]]
    assert split_actions_into_batches(actions) == expected


def test_writes_never_form_a_batch(collision_setup):
    # Writes carry no joint samples; they must not end up alone in a batch that
    # would be sent to plan_trajectory with zero motion commands (NDX-1026).
    cfm = collision_free((1, 2, 3, 4, 5, 6), collision_setup=collision_setup)
    j = jnt((0, 0, 0, 0, 0, 0))
    w = wait(1)
    write = io_write("digital_out[0]", True)

    assert split_actions_into_batches([cfm, write]) == [[cfm]]
    assert split_actions_into_batches([write, cfm]) == [[cfm]]
    assert split_actions_into_batches([j, w, write]) == [[j], [w]]
    assert split_actions_into_batches([j, write, j]) == [[j, j]]
    assert split_actions_into_batches([write]) == []


def _segment() -> api.models.JointTrajectory:
    return api.models.JointTrajectory(
        joint_positions=[[0.0] * 6, [0.1] * 6], times=[0.0, 1.0], locations=[0.0, 1.0]
    )


@pytest.fixture
def planning_motion_group():
    """A MotionGroup whose planner calls return one-motion segments (locations 0..1)."""
    motion_group = MotionGroup(
        api_client=MagicMock(spec=ApiGateway),
        cell="cell",
        controller_id="ctrl",
        motion_group_id="0@ctrl",
    )
    motion_group._resolve_setup_for_plan = AsyncMock(return_value=MagicMock())
    motion_group._plan_collision_free = AsyncMock(side_effect=lambda **_: _segment())
    motion_group._plan_with_collision_check = AsyncMock(side_effect=lambda **_: _segment())
    return motion_group


@pytest.mark.parametrize(
    ("actions", "write_location"),
    [
        # The write is set when the collision free motion ends ...
        ([collision_free((1, 2, 3, 4, 5, 6)), io_write("digital_out[0]", True)], 1.0),
        # ... or before it starts.
        ([io_write("digital_out[0]", True), collision_free((1, 2, 3, 4, 5, 6))], 0.0),
    ],
)
@pytest.mark.asyncio
async def test_plan_write_next_to_collision_free(planning_motion_group, actions, write_location):
    trajectory = await planning_motion_group._plan(actions, start_joint_position=(0.0,) * 6)

    planning_motion_group._plan_with_collision_check.assert_not_awaited()
    assert trajectory.locations[0] == 0.0 and trajectory.locations[-1] == 1.0
    set_io = CombinedActions(items=tuple(actions)).to_set_io()
    assert [entry.location for entry in set_io] == [write_location]


@pytest.mark.asyncio
async def test_plan_write_after_wait_warns(planning_motion_group, caplog):
    j = jnt((0.1, 0.1, 0.1, 0.1, 0.1, 0.1))
    actions = [j, wait(0.2), io_write("digital_out[0]", True)]

    with caplog.at_level("WARNING", logger="nova.cell.motion_group"):
        await planning_motion_group._plan(actions, start_joint_position=(0.0,) * 6)

    # Only the motion reaches plan_trajectory; the write does not.
    planning_motion_group._plan_with_collision_check.assert_awaited_once()
    assert planning_motion_group._plan_with_collision_check.await_args.kwargs["actions"] == [j]
    assert "set when the wait starts" in caplog.text


@pytest.mark.asyncio
async def test_plan_only_writes_raises(planning_motion_group):
    with pytest.raises(ValueError, match="only writes"):
        await planning_motion_group._plan(
            [io_write("digital_out[0]", True)], start_joint_position=(0.0,) * 6
        )


def mock_collision_setup():
    colliders = MagicMock(spec=dict)
    colliders.__eq__.side_effect = lambda other, self=colliders: other is self
    colliders.__ne__.side_effect = lambda other, self=colliders: other is not self

    motion_groups = MagicMock(spec=dict)
    motion_groups.__eq__.side_effect = lambda other, self=motion_groups: other is self
    motion_groups.__ne__.side_effect = lambda other, self=motion_groups: other is not self

    return api.models.CollisionSetup.model_construct(
        colliders={"test_collider": api.models.Collider(shape=api.models.Sphere(radius=1))}
        # link_chain=api.models.LinkChain(
        #    list(api.models.Link(link) for link in robot_link_colliders)
        # ),
        # tool=api.models.Tool(
        #    {"tool_geometry": tool_collider}
        # ),
    )


def _test_collider(position: list[float]) -> api.models.CollisionSetup:
    return api.models.CollisionSetup.model_construct(
        colliders={
            "test_collider": api.models.Collider(
                shape=api.models.Sphere(radius=1), pose=api.models.Pose(position=tuple(position))
            )
        }
    )


@pytest.mark.asyncio
async def test_compare_collision_setup():
    collision_setup_1 = _test_collider([0, 0, 0])
    collision_setup_2 = _test_collider([0, 10, 0])

    assert compare_collision_setups(collision_setup_1, collision_setup_1) is True
    assert compare_collision_setups(collision_setup_1, collision_setup_2) is False


def test_validate_collision_setup_single_action():
    validate_collision_setups([linear((0, 0, 0, 0, 0, 0))])
    validate_collision_setups([linear((0, 0, 0, 0, 0, 0), settings=MotionSettings())])
    validate_collision_setups(
        [linear((0, 0, 0, 0, 0, 0), collision_setup=_test_collider([0, 0, 0]))]
    )

    validate_collision_setups(
        [
            linear((0, 0, 0, 0, 0, 0), collision_setup=_test_collider([0, 0, 0])),
            linear((0, 0, 0, 0, 0, 0), collision_setup=_test_collider([0, 0, 0])),
        ]
    )

    with pytest.raises(InconsistentCollisionScenes):
        validate_collision_setups(
            [
                linear((0, 0, 0, 0, 0, 0), collision_setup=_test_collider([0, 0, 0])),
                linear((0, 0, 0, 0, 0, 0), collision_setup=_test_collider([0, 0, 1])),
            ]
        )


@pytest.mark.asyncio
async def test_split_and_verify_collision_setup():
    def split_and_verify(actions: list[Action]):
        for batch in split_actions_into_batches(actions):
            validate_collision_setups(actions=batch)

    # A complex mixture of actions
    collision_scene_1 = _test_collider([0, 0, 0])
    collision_scene_2 = _test_collider([0, 10, 0])
    collision_scene_3 = _test_collider([0, 20, 0])
    split_and_verify(
        [
            linear(target=(0, 0, 0, 0, 0, 0), collision_setup=collision_scene_1),
            io_write("digital", 0),
            linear(target=(0, 0, 0, 0, 0, 0), collision_setup=collision_scene_1),
            collision_free((1, 2, 3, 4, 5, 6), collision_setup=collision_scene_2),
            wait(1),
            linear(Pose((1, 2, 3, 4, 5, 6))),
            collision_free((7, 8, 9, 10, 11, 12), collision_setup=collision_scene_1),
            linear(target=(0, 0, 0, 0, 0, 0)),
            collision_free((7, 8, 9, 10, 11, 12), collision_setup=collision_scene_3),
        ]
    )

    # This should fail because two consecutive linear motions should't have different collision scenes
    with pytest.raises(InconsistentCollisionScenes):
        split_and_verify(
            [
                linear(target=(0, 0, 0, 0, 0, 0), collision_setup=_test_collider([0, 0, 0])),
                linear(target=(1, 2, 3, 4, 5, 6), collision_setup=_test_collider([1, 2, 3])),
            ]
        )

    with pytest.raises(Exception):
        split_and_verify(
            [
                linear(target=(0, 0, 0, 0, 0, 0), collision_setup=_test_collider([0, 0, 0])),
                linear(target=(1, 2, 3, 4, 5, 6)),
            ]
        )


@pytest.fixture
def mock_motion_group():
    """Create a MotionGroup instance for testing."""
    mock_api_client = MagicMock(spec=ApiGateway)
    mock_api_client.bus_ios_api = MagicMock()
    mock_api_client.bus_ios_api.set_bus_io_values = AsyncMock()
    mock_api_client.controller_ios_api = MagicMock()
    mock_api_client.controller_ios_api.set_output_values = AsyncMock()
    mock_api_client.trajectory_planning_api = MagicMock()
    mock_api_client.trajectory_planning_api.plan_trajectory = AsyncMock()
    mock_api_client.virtual_controller_api = MagicMock()
    mock_api_client.virtual_controller_api.add_virtual_controller_tcp = AsyncMock()
    mock_api_client.motion_group_api = MagicMock()
    mock_api_client.motion_group_api.get_motion_group_description = AsyncMock()
    mock_api_client.kinematics_api = MagicMock()
    mock_api_client.kinematics_api.forward_kinematics = AsyncMock()
    mock_api_client.kinematics_api.get_kinematic_configuration = AsyncMock()
    mock_api_client.command_routines_api = MagicMock()
    mock_api_client.command_routines_api.plan_command_routine = AsyncMock(
        return_value=api.models.PlanCommandRoutineResponse(
            joint_trajectory=api.models.JointTrajectory(
                joint_positions=[[0.0] * 6, [0.1] * 6], times=[0.0, 1.0], locations=[0.0, 1.0]
            )
        )
    )
    mock_api_client.command_routines_api.start_command_routine_run = AsyncMock(
        return_value=api.models.CommandRoutineRun(
            run="run-1",
            command_routine="routine",
            state=api.models.CommandRoutineRunState.RUNNING,
            created_at=datetime(2026, 1, 1, tzinfo=timezone.utc),
        )
    )
    mock_api_client.command_routines_api.get_command_routine_run = AsyncMock()
    mock_api_client.command_routines_api.stop_command_routine_run = AsyncMock()
    return MotionGroup(
        api_client=mock_api_client,
        cell="test_cell",
        controller_id="test-controller",
        motion_group_id="0@test-controller",
    )


@pytest.mark.asyncio
async def test_project_joint_position_direction_constraint_uses_resolved_setup(mock_motion_group):
    mock_motion_group._api_client.kinematics_api = MagicMock()
    mock_motion_group._api_client.kinematics_api.project_joint_position_direction_constraint = (
        AsyncMock(
            return_value=api.models.ProjectJointPositionDirectionConstraintResponse(
                projected_joint_positions=[[0.2, -0.3], None]
            )
        )
    )
    mock_motion_group.get_model = AsyncMock(return_value="test-model")
    mock_motion_group.tcp_offset = AsyncMock(return_value=Pose((10, 20, 30, 0.1, 0.2, 0.3)))
    mock_motion_group.get_mounting = AsyncMock(return_value=Pose((100, 200, 300, 0.4, 0.5, 0.6)))
    mock_motion_group.get_setup = AsyncMock(
        return_value=api.models.MotionGroupSetup(
            motion_group_model="test-model",
            cycle_time=8,
            global_limits=api.models.LimitSet(
                joints=[
                    api.models.JointLimits(
                        position=api.models.LimitRange(lower_limit=-1.0, upper_limit=1.0)
                    )
                ]
            ),
        )
    )
    constraint = api.models.DirectionConstraint(
        world=[0.0, 0.0, 1.0], tcp=[0.0, 1.0, 0.0], tolerance=5.0
    )

    projected = await mock_motion_group.project_joint_position_direction_constraint(
        joints=[(0.1, -0.2), (1.1, -1.2)], constraint=constraint, tcp="Flange"
    )

    assert projected == [(0.2, -0.3), None]
    mock_motion_group.get_setup.assert_awaited_once_with("Flange")
    call_kwargs = mock_motion_group._api_client.kinematics_api.project_joint_position_direction_constraint.await_args.kwargs
    assert call_kwargs["cell"] == "test_cell"
    request = call_kwargs["project_joint_position_direction_constraint_request"]
    assert request.motion_group_model == "test-model"
    assert request.joint_positions == [[0.1, -0.2], [1.1, -1.2]]
    assert request.constraint == constraint
    assert request.joint_position_limits == [
        api.models.LimitRange(lower_limit=-1.0, upper_limit=1.0)
    ]


@pytest.mark.asyncio
async def test_project_joint_position_direction_constraint_uses_explicit_setup(mock_motion_group):
    mock_motion_group._api_client.kinematics_api = MagicMock()
    mock_motion_group._api_client.kinematics_api.project_joint_position_direction_constraint = (
        AsyncMock(
            return_value=api.models.ProjectJointPositionDirectionConstraintResponse(
                projected_joint_positions=[[0.5, 0.6]]
            )
        )
    )
    mock_motion_group.get_model = AsyncMock(return_value="test-model")
    mock_motion_group.tcp_offset = AsyncMock(return_value=Pose((0, 0, 0, 0, 0, 0)))
    mock_motion_group.get_mounting = AsyncMock(return_value=None)
    mock_motion_group.get_setup = AsyncMock()
    setup = api.models.MotionGroupSetup(
        motion_group_model="test-model", cycle_time=8, collision_setups={}
    )
    constraint = api.models.DirectionConstraint(
        world=[1.0, 0.0, 0.0], tcp=[1.0, 0.0, 0.0], tolerance=2.0
    )

    projected = await mock_motion_group.project_joint_position_direction_constraint(
        joints=[(0.4, 0.5)], constraint=constraint, tcp="Tool0", motion_group_setup=setup
    )

    assert projected == [(0.5, 0.6)]
    mock_motion_group.get_setup.assert_not_awaited()
    call_kwargs = mock_motion_group._api_client.kinematics_api.project_joint_position_direction_constraint.await_args.kwargs
    request = call_kwargs["project_joint_position_direction_constraint_request"]
    assert request.collision_setups == setup.collision_setups


@pytest.mark.asyncio
async def test_plan_and_execute_write_only_actions_use_direct_io_calls(mock_motion_group):
    actions = [
        io_write("digital_in[0]", True),
        io_write("test_bool", True, origin=api.models.IOOrigin.BUS_IO),
    ]

    await mock_motion_group.plan_and_execute(actions, "Flange")

    mock_motion_group._api_client.trajectory_planning_api.plan_trajectory.assert_not_awaited()
    mock_motion_group._api_client.controller_ios_api.set_output_values.assert_awaited_once_with(
        cell="test_cell",
        controller="test-controller",
        io_value=[api.models.IOBooleanValue(io="digital_in[0]", value=True)],
    )
    mock_motion_group._api_client.bus_ios_api.set_bus_io_values.assert_awaited_once_with(
        cell="test_cell", io_value=[api.models.IOBooleanValue(io="test_bool", value=True)]
    )


@pytest.mark.asyncio
async def test_plan_and_execute_wait_only_actions_use_direct_sleep(mock_motion_group, monkeypatch):
    sleep = AsyncMock()
    monkeypatch.setattr("nova.cell.motion_group.asyncio.sleep", sleep)

    await mock_motion_group.plan_and_execute([wait(1.25)], "Flange")

    mock_motion_group._api_client.trajectory_planning_api.plan_trajectory.assert_not_awaited()
    sleep.assert_awaited_once_with(1.25)


@pytest.mark.asyncio
async def test_plan_and_execute_mixed_non_motion_actions_run_in_order(
    mock_motion_group, monkeypatch
):
    call_order: list[str] = []

    async def record_controller_write(*args, **kwargs):
        call_order.append("controller_write")

    async def record_bus_write(*args, **kwargs):
        call_order.append("bus_write")

    async def record_sleep(seconds: float):
        call_order.append(f"sleep:{seconds}")

    mock_motion_group._api_client.controller_ios_api.set_output_values = AsyncMock(
        side_effect=record_controller_write
    )
    mock_motion_group._api_client.bus_ios_api.set_bus_io_values = AsyncMock(
        side_effect=record_bus_write
    )
    monkeypatch.setattr("nova.cell.motion_group.asyncio.sleep", AsyncMock(side_effect=record_sleep))

    await mock_motion_group.plan_and_execute(
        [
            io_write("digital_in[0]", True),
            wait(0.5),
            io_write("test_bool", True, origin=api.models.IOOrigin.BUS_IO),
        ],
        "Flange",
    )

    mock_motion_group._api_client.trajectory_planning_api.plan_trajectory.assert_not_awaited()
    assert call_order == ["controller_write", "sleep:0.5", "bus_write"]


@pytest.mark.asyncio
async def test_plan_and_execute_actions_with_motion_do_not_use_direct_non_motion_path(
    mock_motion_group,
):
    mock_motion_group._execute_direct_non_motion_actions = AsyncMock()
    mock_motion_group.plan = AsyncMock(
        return_value=api.models.JointTrajectory(
            joint_positions=[[0.0] * 6, [0.0] * 6], times=[0.0, 0.1], locations=[0.0, 1.0]
        )
    )
    mock_motion_group.execute = AsyncMock()

    await mock_motion_group.plan_and_execute([wait(0.1), linear((0, 0, 0, 0, 0, 0))], "Flange")

    mock_motion_group._execute_direct_non_motion_actions.assert_not_awaited()
    mock_motion_group.plan.assert_awaited_once()
    mock_motion_group.execute.assert_awaited_once()


@pytest.mark.asyncio
async def test_supports_direct_non_motion_actions_rejects_unsupported_non_motion_actions(
    mock_motion_group,
):
    actions = [ReadAction(key="digital_in[0]", device_id="test-device")]

    assert mock_motion_group._supports_direct_non_motion_actions(actions) is False


@pytest.mark.asyncio
async def test_execute_direct_non_motion_actions_raises_value_error_for_unsupported_actions(
    mock_motion_group,
):
    actions = [ReadAction(key="digital_in[0]", device_id="test-device")]

    with pytest.raises(ValueError, match="Unsupported non-motion action type: ReadAction"):
        await mock_motion_group._execute_direct_non_motion_actions(actions)


@pytest.mark.asyncio
async def test_ensure_virtual_tcp_creates_new_tcp(mock_motion_group):
    """Test that ensure_virtual_tcp creates a new TCP when it doesn't exist."""
    tcp = api.models.RobotTcp(
        id="test_tcp",
        name="Test TCP",
        position=[0, 0, 150],
        orientation=[0, 0, 0],
        orientation_type=api.models.OrientationType.ROTATION_VECTOR,
    )

    mock_motion_group.tcps = AsyncMock(side_effect=[{}, {"test_tcp": tcp}])

    result = await mock_motion_group.ensure_virtual_tcp(tcp)

    assert result == tcp
    mock_motion_group._api_client.virtual_controller_api.add_virtual_controller_tcp.assert_called_once_with(
        cell="test_cell",
        controller="test-controller",
        motion_group=mock_motion_group.id,
        tcp=tcp.id,
        robot_tcp_data=api.models.RobotTcpData(
            name=tcp.name,
            position=tcp.position,
            orientation=tcp.orientation,
            orientation_type=tcp.orientation_type,
        ),
    )


@pytest.mark.asyncio
async def test_ensure_virtual_tcp_returns_existing_identical_tcp(mock_motion_group):
    """Test that ensure_virtual_tcp returns existing TCP when configurations are identical."""
    tcp = api.models.RobotTcp(
        id="test_tcp",
        position=[0, 0, 150],
        orientation=[0, 0, 0],
        orientation_type=api.models.OrientationType.ROTATION_VECTOR,
    )

    existing_tcp = api.models.RobotTcp(
        id="test_tcp",
        position=[0, 0, 150],
        orientation=[0, 0, 0],
        orientation_type=api.models.OrientationType.ROTATION_VECTOR,
    )

    mock_motion_group.tcps = AsyncMock(side_effect=[[existing_tcp], [tcp]])

    result = await mock_motion_group.ensure_virtual_tcp(tcp)

    assert result == existing_tcp
    mock_motion_group._api_client.virtual_controller_api.add_virtual_controller_tcp.assert_not_called()


@pytest.mark.asyncio
async def test_ensure_virtual_tcp_updates_different_tcp(mock_motion_group):
    """Test that ensure_virtual_tcp updates TCP when configurations differ."""
    tcp = api.models.RobotTcp(
        id="test_tcp",
        position=[0, 0, 150],
        orientation=[0, 0, 0],
        orientation_type=api.models.OrientationType.EULER_ANGLES_EXTRINSIC_XYZ,
    )

    existing_tcp = api.models.RobotTcp(
        id="test_tcp",
        position=[10, 0, 150],
        orientation=[0, 0, 0],
        orientation_type=api.models.OrientationType.ROTATION_VECTOR,
    )

    mock_motion_group.tcps = AsyncMock(side_effect=[[existing_tcp], [tcp]])

    result = await mock_motion_group.ensure_virtual_tcp(tcp)

    assert result == tcp
    mock_motion_group._api_client.virtual_controller_api.add_virtual_controller_tcp.assert_called_once_with(
        cell="test_cell",
        controller="test-controller",
        motion_group=mock_motion_group.id,
        tcp=tcp.id,
        robot_tcp_data=api.models.RobotTcpData(
            position=tcp.position,
            orientation=tcp.orientation,
            orientation_type=tcp.orientation_type,
        ),
    )


@pytest.mark.parametrize(
    "orientation_type",
    [
        api.models.OrientationType.EULER_ANGLES_EXTRINSIC_XYZ,
        api.models.OrientationType.EULER_ANGLES_INTRINSIC_XYZ,
        api.models.OrientationType.QUATERNION,
        api.models.OrientationType.ROTATION_VECTOR,
    ],
)
@pytest.mark.asyncio
async def test_ensure_virtual_tcp_different_rotation_types(mock_motion_group, orientation_type):
    """Test that ensure_virtual_tcp works with different rotation types."""
    angles = (
        [0, 0, 0] if orientation_type != api.models.OrientationType.QUATERNION else [0, 0, 0, 1]
    )

    tcp = api.models.RobotTcp(
        id="test_tcp", position=[0, 0, 150], orientation=angles, orientation_type=orientation_type
    )

    mock_motion_group.tcps = AsyncMock(side_effect=[{}, {"test_tcp": tcp}])

    result = await mock_motion_group.ensure_virtual_tcp(tcp)

    assert result == tcp
    mock_motion_group._api_client.virtual_controller_api.add_virtual_controller_tcp.assert_called_once_with(
        cell="test_cell",
        controller="test-controller",
        motion_group=mock_motion_group.id,
        tcp=tcp.id,
        robot_tcp_data=api.models.RobotTcpData(
            name=tcp.name,
            position=tcp.position,
            orientation=tcp.orientation,
            orientation_type=tcp.orientation_type,
        ),
    )


@pytest.mark.asyncio
async def test_ensure_virtual_tcp_different_rotation_types_not_equal(mock_motion_group):
    """Test that TCPs with different rotation types are not considered equal."""
    tcp = api.models.RobotTcp(
        id="test_tcp",
        position=[0, 0, 150],
        orientation=[0, 0, 0],
        orientation_type=api.models.OrientationType.EULER_ANGLES_EXTRINSIC_XYZ,
    )

    existing_tcp = api.models.RobotTcp(
        id="test_tcp",
        position=[0, 0, 150],
        orientation=[0, 0, 0],
        orientation_type=api.models.OrientationType.EULER_ANGLES_INTRINSIC_XYZ,
    )

    mock_motion_group.tcps = AsyncMock(side_effect=[{"test_tcp": existing_tcp}, {"test_tcp": tcp}])

    result = await mock_motion_group.ensure_virtual_tcp(tcp)

    assert result == tcp
    mock_motion_group._api_client.virtual_controller_api.add_virtual_controller_tcp.assert_called_once_with(
        cell="test_cell",
        controller="test-controller",
        motion_group=mock_motion_group.id,
        tcp=tcp.id,
        robot_tcp_data=api.models.RobotTcpData(
            name=tcp.name,
            position=tcp.position,
            orientation=tcp.orientation,
            orientation_type=tcp.orientation_type,
        ),
    )


@pytest.mark.asyncio
async def test_forward_kinematics_without_tcp_skips_tcp_offset(mock_motion_group):
    """tcp=None must compute the flange pose and must not resolve any TCP offset."""
    gripper_pose = api.models.Pose(position=[10, 20, 30], orientation=[0, 0, 0])
    mock_motion_group._api_client.motion_group_api.get_motion_group_description.return_value = (
        api.models.MotionGroupDescription(
            motion_group_model="test-model",
            operation_limits=api.models.OperationLimits(),
            mounting=None,
            tcps={"gripper": api.models.TcpOffset(name="gripper", pose=gripper_pose)},
        )
    )
    flange_pose = api.models.Pose(position=[1, 2, 3], orientation=[0, 0, 0])
    mock_motion_group._api_client.kinematics_api.forward_kinematics.return_value = MagicMock(
        tcp_poses=[flange_pose]
    )

    result = await mock_motion_group.forward_kinematics(joints=[(0, 0, 0, 0, 0, 0)], tcp=None)

    assert result == [Pose(flange_pose)]
    request = mock_motion_group._api_client.kinematics_api.forward_kinematics.call_args.kwargs[
        "forward_kinematics_request"
    ]
    assert request.tcp_offset is None
    # Optional, so existing callers keep working without an external tool.
    assert request.external_tool_coordinate_system is None


@pytest.mark.asyncio
async def test_forward_kinematics_with_tcp_applies_tcp_offset(mock_motion_group):
    """tcp=<name> must resolve and forward that TCP's offset to the API request."""
    gripper_pose = api.models.Pose(position=[10, 20, 30], orientation=[0, 0, 0])
    mock_motion_group._api_client.motion_group_api.get_motion_group_description.return_value = (
        api.models.MotionGroupDescription(
            motion_group_model="test-model",
            operation_limits=api.models.OperationLimits(),
            mounting=None,
            tcps={"gripper": api.models.TcpOffset(name="gripper", pose=gripper_pose)},
        )
    )
    tcp_pose = api.models.Pose(position=[11, 22, 33], orientation=[0, 0, 0])
    mock_motion_group._api_client.kinematics_api.forward_kinematics.return_value = MagicMock(
        tcp_poses=[tcp_pose]
    )

    result = await mock_motion_group.forward_kinematics(joints=[(0, 0, 0, 0, 0, 0)], tcp="gripper")

    assert result == [Pose(tcp_pose)]
    request = mock_motion_group._api_client.kinematics_api.forward_kinematics.call_args.kwargs[
        "forward_kinematics_request"
    ]
    assert request.tcp_offset == Pose(gripper_pose).to_api_model()


@pytest.mark.asyncio
async def test_get_kinematic_configuration_empty_joints_raises(mock_motion_group):
    """Passing an empty joints list must raise ValueError."""
    with pytest.raises(ValueError, match="at least one"):
        await mock_motion_group.get_kinematic_configuration(joints=[])


@pytest.mark.asyncio
async def test_get_kinematic_configuration_happy_path(mock_motion_group):
    """Returns the kinematic configurations from the API response unchanged."""
    kin_config = api.models.KinematicConfiguration(
        kinematic_branch=api.models.KinematicBranch(
            shoulder_branch=api.models.KinematicBranchShoulder.FRONT,
            elbow_branch=api.models.KinematicBranchElbow.UP,
            wrist_branch=api.models.KinematicBranchWrist.NO_FLIP,
        )
    )
    mock_motion_group._api_client.motion_group_api.get_motion_group_description.return_value = (
        api.models.MotionGroupDescription(
            motion_group_model="test-model",
            operation_limits=api.models.OperationLimits(),
            mounting=None,
            tcps={},
        )
    )
    mock_motion_group._api_client.kinematics_api.get_kinematic_configuration.return_value = (
        MagicMock(kinematic_configurations=[kin_config])
    )

    result = await mock_motion_group.get_kinematic_configuration(joints=[(0, 0, 0, 0, 0, 0)])

    assert result == [kin_config]
    assert result[0].kinematic_branch.shoulder_branch == api.models.KinematicBranchShoulder.FRONT
    assert result[0].kinematic_branch.elbow_branch == api.models.KinematicBranchElbow.UP
    assert result[0].kinematic_branch.wrist_branch == api.models.KinematicBranchWrist.NO_FLIP


@pytest.mark.asyncio
async def test_get_kinematic_configuration_request_construction(mock_motion_group):
    """Verifies the request sent to the kinematics API is built correctly from inputs."""
    mock_motion_group._api_client.motion_group_api.get_motion_group_description.return_value = (
        api.models.MotionGroupDescription(
            motion_group_model="test-model",
            operation_limits=api.models.OperationLimits(),
            mounting=None,
            tcps={},
        )
    )
    mock_motion_group._api_client.kinematics_api.get_kinematic_configuration.return_value = (
        MagicMock(kinematic_configurations=[])
    )

    await mock_motion_group.get_kinematic_configuration(joints=[(1, 2, 3, 4, 5, 6)])

    req = mock_motion_group._api_client.kinematics_api.get_kinematic_configuration.call_args.kwargs[
        "get_kinematic_configuration_request"
    ]
    assert req.motion_group_model == "test-model"
    assert req.joint_positions == [[1, 2, 3, 4, 5, 6]]


# --- path trigger resolution --------------------------------------------------


def _planned_line() -> api.models.JointTrajectory:
    """Two motions, five samples; joint 0 doubles as a 100 mm/s x-axis stand-in."""
    return api.models.JointTrajectory(
        joint_positions=[[float(i)] + [0.0] * 5 for i in range(5)],
        times=[0.0, 1.0, 2.0, 3.0, 4.0],
        locations=[0.0, 0.5, 1.0, 1.5, 2.0],
    )


@pytest.mark.asyncio
async def test_resolve_set_outputs_without_triggers_returns_none(mock_motion_group):
    mock_motion_group.forward_kinematics = AsyncMock()
    actions = CombinedActions(items=(linear((1, 2, 3)), io_write("a", True), linear((4, 5, 6))))

    assert await mock_motion_group._resolve_set_outputs(actions, _planned_line(), "Flange") is None
    mock_motion_group.forward_kinematics.assert_not_awaited()


@pytest.mark.asyncio
async def test_resolve_set_outputs_time_trigger_needs_no_kinematics(mock_motion_group):
    mock_motion_group.forward_kinematics = AsyncMock()
    actions = CombinedActions(
        items=(
            linear((1, 2, 3)),
            io_write("a", True, at=after_start(seconds=1.0)),
            linear((4, 5, 6)),
        )
    )

    set_outputs = await mock_motion_group._resolve_set_outputs(actions, _planned_line(), None)

    assert [entry.location for entry in set_outputs] == [1.5]
    mock_motion_group.forward_kinematics.assert_not_awaited()


@pytest.mark.asyncio
async def test_resolve_set_outputs_distance_trigger_uses_forward_kinematics(mock_motion_group):
    trajectory = _planned_line()
    mock_motion_group.forward_kinematics = AsyncMock(
        return_value=[Pose((50.0 * i, 0, 0, 0, 0, 0)) for i in range(5)]
    )
    actions = CombinedActions(
        items=(
            linear((1, 2, 3)),
            io_write("a", True, at=after_start(millimeters=25)),
            linear((4, 5, 6)),
        )
    )

    set_outputs = await mock_motion_group._resolve_set_outputs(actions, trajectory, "Flange")

    # anchor arc length 100 mm + 25 mm -> 125 mm -> location 1.25
    assert [entry.location for entry in set_outputs] == [1.25]
    # No external tool: forward kinematics gets None for its coordinate system.
    mock_motion_group.forward_kinematics.assert_awaited_once_with(
        [tuple(sample) for sample in trajectory.joint_positions], "Flange", None
    )


@pytest.mark.asyncio
async def test_resolve_set_outputs_distance_trigger_without_tcp_falls_back(
    mock_motion_group, caplog
):
    mock_motion_group.forward_kinematics = AsyncMock()
    actions = CombinedActions(
        items=(
            linear((1, 2, 3)),
            io_write("a", True, at=after_start(millimeters=25)),
            linear((4, 5, 6)),
        )
    )

    with caplog.at_level("WARNING"):
        set_outputs = await mock_motion_group._resolve_set_outputs(actions, _planned_line(), None)

    assert [entry.location for entry in set_outputs] == [1.0]
    assert "require a TCP" in caplog.text
    mock_motion_group.forward_kinematics.assert_not_awaited()


@pytest.mark.asyncio
async def test_direct_non_motion_path_warns_when_a_trigger_has_no_motion(mock_motion_group, caplog):
    """Without a motion there is no segment to anchor to: the write still happens,
    immediately and in list order, but the dropped trigger must not pass silently."""
    actions = [io_write("OUT#1", True, at=after_start(seconds=2.0)), io_write("OUT#2", False)]

    with caplog.at_level("WARNING"):
        await mock_motion_group.plan_and_execute(actions, "Flange")

    assert mock_motion_group._api_client.controller_ios_api.set_output_values.await_count == 2
    assert "Path trigger" in caplog.text and "no motion" in caplog.text


@pytest.mark.asyncio
async def test_plan_routine_of_another_motion_group_plans_it_on_this_one(mock_motion_group):
    # GIVEN a routine written for another motion group
    routine = command_routine(
        "routine", motion_group="0@other", commands=[move_joint_ptp([0.0] * 6)]
    )

    # WHEN
    await mock_motion_group.plan(routine)

    # THEN NOVA plans it for this controller and motion group, and the routine stays as authored
    routines_api = mock_motion_group._api_client.command_routines_api
    request = routines_api.plan_command_routine.await_args.kwargs["plan_command_routine_request"]
    assert request.controller == "test-controller"
    assert request.motion_group_override == api.models.MotionGroupReference(id="0@test-controller")
    assert request.command_routine == routine
    routines_api.start_command_routine_run.assert_not_awaited()


@pytest.mark.asyncio
async def test_routine_of_this_motion_group_is_not_overridden(mock_motion_group):
    # GIVEN a routine that names this motion group
    routine = command_routine(
        "routine", motion_group="0@test-controller", commands=[move_joint_ptp([0.0] * 6)]
    )

    # WHEN
    await mock_motion_group.plan_and_execute(routine)

    # THEN NOVA runs it with its own setup: only the controller is passed
    routines_api = mock_motion_group._api_client.command_routines_api
    request = routines_api.start_command_routine_run.await_args.kwargs[
        "start_command_routine_run_request"
    ]
    assert request.controller == "test-controller"
    assert request.motion_group_override is None


@pytest.mark.asyncio
async def test_plan_and_execute_routine_returns_the_started_run_without_waiting(mock_motion_group):
    # GIVEN
    routine = command_routine("routine", commands=[move_joint_ptp([0.0] * 6)])

    # WHEN
    run = await mock_motion_group.plan_and_execute(routine)

    # THEN the run NOVA accepted is returned, nothing is planned, polled or stopped
    routines_api = mock_motion_group._api_client.command_routines_api
    assert run.run == "run-1"
    assert run.state == api.models.CommandRoutineRunState.RUNNING
    routines_api.plan_command_routine.assert_not_awaited()
    routines_api.get_command_routine_run.assert_not_awaited()
    routines_api.stop_command_routine_run.assert_not_awaited()


@pytest.mark.asyncio
async def test_routine_does_not_take_arguments_that_override_its_context(mock_motion_group):
    # GIVEN
    routine = command_routine("routine", tcp="Flange", commands=[move_joint_ptp([0.0] * 6)])

    # WHEN
    # THEN the routine's own context is used, so these raise before NOVA is called
    with pytest.raises(ValueError, match="start_joint_position"):
        await mock_motion_group.plan(routine, start_joint_position=(0.0,) * 6)
    with pytest.raises(ValueError, match="movement_controller"):
        await mock_motion_group.plan_and_execute(routine, movement_controller=MagicMock())
    with pytest.raises(ValueError, match="tcp"):
        await mock_motion_group.plan(routine, "OtherTcp")
    routines_api = mock_motion_group._api_client.command_routines_api
    routines_api.plan_command_routine.assert_not_awaited()
    routines_api.start_command_routine_run.assert_not_awaited()


@pytest.mark.asyncio
async def test_execute_does_not_take_a_routine(mock_motion_group):
    # GIVEN
    routine = command_routine("routine", commands=[move_joint_ptp([0.0] * 6)])
    trajectory = api.models.JointTrajectory(
        joint_positions=[[0.0] * 6, [0.1] * 6], times=[0.0, 1.0], locations=[0.0, 1.0]
    )

    # WHEN
    # THEN a routine is started by plan_and_execute, there is no trajectory to execute
    with pytest.raises(ValueError, match="plan_and_execute"):
        await mock_motion_group.execute(trajectory, "Flange", routine)
