"""Where the bridge's visualization goes: into a recording stream the caller
hands it, or into the connection it sets up itself.

These tests read back what reached real in-memory recordings rather than
which ``rr`` function got called.
"""

from pathlib import Path
from unittest.mock import AsyncMock, Mock

import pytest
import rerun as rr
from rerun.experimental import RrdReader

from nova import api
from nova.types import Pose
from nova_rerun_bridge.consts import TIME_INTERVAL_NAME
from nova_rerun_bridge.nova_rerun_bridge import NovaRerunBridge


def recorded(memory: rr.MemoryRecording, tmp_path: Path) -> RrdReader:
    """What reached a memory recording so far."""
    path = tmp_path / f"{id(memory)}.rrd"
    path.write_bytes(memory.drain_as_bytes())
    return RrdReader(path)


def entities(reader: RrdReader) -> dict[str, set[str]]:
    """Its entity paths, each with the timelines it was logged on."""
    logged: dict[str, set[str]] = {}
    for chunk in reader.stream().to_chunks():
        if chunk.entity_path != "/__properties":
            logged.setdefault(chunk.entity_path, set()).update(chunk.timeline_names)
    return logged


def drawn(reader: RrdReader) -> set[str]:
    """Its entity paths without loguru's lines: a bridge another test left
    open still sends those to the global recording."""
    return {path for path in entities(reader) if not path.startswith("/logs/handler/")}


@pytest.fixture
def global_recording():
    """A memory recording standing in for the global one, so a test can see
    what reached it. Thread-local, because that one can be put back."""
    probe = rr.RecordingStream("global-probe")
    memory = probe.memory_recording()
    previous = rr.set_thread_local_data_recording(probe)
    yield memory
    rr.set_thread_local_data_recording(previous)


@pytest.fixture
def bridge_for():
    """Builds bridges and closes them afterwards, which detaches their log sinks."""
    bridges: list[NovaRerunBridge] = []

    def build(nova, **kwargs) -> NovaRerunBridge:
        bridges.append(NovaRerunBridge(nova, **kwargs))
        return bridges[-1]

    yield build
    for bridge in bridges:
        bridge.close()


def collision_setup() -> dict[str, api.models.CollisionSetup]:
    return {
        "table": api.models.CollisionSetup(
            colliders={"ball": api.models.Collider(shape=api.models.Sphere(radius=10))}
        )
    }


def motion_group(motion_group_id: str = "0@robot") -> Mock:
    """A motion group as far as the bridge reads one, without a NOVA behind it."""
    group = Mock()
    group.id = motion_group_id
    group.get_setup = AsyncMock(
        return_value=api.models.MotionGroupSetup(
            motion_group_model="UniversalRobots_UR5e",
            cycle_time=8,
            mounting=api.models.Pose(position=(0, 0, 0), orientation=(0, 0, 0)),
        )
    )
    group.get_description = AsyncMock(
        return_value=api.models.MotionGroupDescription(
            motion_group_model="UniversalRobots_UR5e",
            operation_limits=api.models.OperationLimits(auto_limits=None),
            dh_parameters=[
                api.models.DHParameter(a=0, d=162.5, alpha=1.5708, theta=0),
                api.models.DHParameter(a=-425, d=0, alpha=0, theta=0),
            ],
        )
    )
    group.tcp_names = AsyncMock(return_value=["Flange"])
    group.forward_kinematics = AsyncMock(
        side_effect=lambda joints, tcp: [
            Pose((100.0 * i, 0, 500, 0, 0, 0)) for i in range(len(joints))
        ]
    )
    return group


def nova_with(*motion_groups: Mock) -> Mock:
    controller = Mock()
    controller.motion_groups = AsyncMock(return_value=list(motion_groups))
    nova = Mock()
    nova.cell.return_value.controllers = AsyncMock(return_value=[controller])
    return nova


def trajectory() -> api.models.JointTrajectory:
    return api.models.JointTrajectory(
        joint_positions=[[0.0, 0.0], [0.5, 0.5]], times=[0.0, 1.0], locations=[0.0, 1.0]
    )


def test_a_given_stream_gets_the_collision_setup_and_the_global_recording_nothing(
    global_recording, bridge_for, tmp_path
):
    stream = rr.RecordingStream("mine")
    memory = stream.memory_recording()
    bridge = bridge_for(Mock(), recording=stream)

    bridge.log_collision_setups(collision_setup())

    assert "/collision_setups/table/ball" in entities(recorded(memory, tmp_path))
    assert drawn(recorded(global_recording, tmp_path)) == set()


async def test_a_given_stream_gets_the_blueprint_and_the_trajectory(
    global_recording, bridge_for, tmp_path
):
    stream = rr.RecordingStream("mine")
    memory = stream.memory_recording()
    group = motion_group()
    bridge = bridge_for(nova_with(group), recording=stream)

    await bridge.setup_blueprint()
    await bridge.log_trajectory(trajectory(), tcp="Flange", motion_group=group, collision_setups={})

    reader = recorded(memory, tmp_path)
    assert [store.application_id for store in reader.blueprints()] == ["mine"]
    logged = entities(reader)
    assert "/coordinate_system_world" in logged
    assert r"/motion/0\@robot/trajectory" in logged
    assert TIME_INTERVAL_NAME in logged[r"/motion/0\@robot/dh_parameters"]
    assert drawn(recorded(global_recording, tmp_path)) == set()


async def test_a_given_stream_gets_the_streamed_robot_state(global_recording, bridge_for, tmp_path):
    import asyncio

    async def states():
        yield Mock(joint_position=[0.1, 0.2], tcp_pose=api.models.Pose(position=(1, 2, 3)))

    stream = rr.RecordingStream("mine")
    memory = stream.memory_recording()
    group = motion_group()
    group.stream_state = states
    bridge = bridge_for(Mock(), recording=stream)

    await bridge.start_streaming(group)
    await asyncio.gather(*bridge._streaming_tasks.values())

    assert r"/0\@robot/tcp_position" in entities(recorded(memory, tmp_path))
    assert drawn(recorded(global_recording, tmp_path)) == set()


def test_two_bridges_log_only_into_their_own_streams(bridge_for, tmp_path):
    a, b = rr.RecordingStream("a"), rr.RecordingStream("b")
    memory_a, memory_b = a.memory_recording(), b.memory_recording()
    x = bridge_for(Mock(), recording=a)
    bridge_for(Mock(), recording=b)

    x.log_collision_setups(collision_setup())

    assert "/collision_setups/table/ball" in entities(recorded(memory_a, tmp_path))
    assert entities(recorded(memory_b, tmp_path)) == {}


def test_the_sdks_log_lines_go_to_the_given_stream(bridge_for, tmp_path):
    from loguru import logger

    stream = rr.RecordingStream("mine")
    memory = stream.memory_recording()
    bridge_for(Mock(), recording=stream)

    logger.warning("a line for the stream")

    assert any(path.startswith("/logs/handler/") for path in entities(recorded(memory, tmp_path)))


def test_a_given_stream_is_not_saved_spawned_or_made_global(monkeypatch, bridge_for, tmp_path):
    monkeypatch.setenv("VSCODE_PROXY_URI", "test")
    monkeypatch.chdir(tmp_path)
    before = rr.get_global_data_recording()
    stream = rr.RecordingStream("mine")
    stream.memory_recording()

    bridge_for(Mock(), recording=stream)

    assert not (tmp_path / "nova.rrd").exists()
    assert rr.get_global_data_recording() == before
    assert rr.get_thread_local_data_recording() != stream


def test_a_closed_bridge_leaves_the_given_stream_usable(tmp_path):
    stream = rr.RecordingStream("mine")
    memory = stream.memory_recording()
    bridge = NovaRerunBridge(Mock(), recording=stream)

    bridge.close()
    rr.log("mine/point", rr.Points3D([[1, 2, 3]]), recording=stream)

    assert "/mine/point" in entities(recorded(memory, tmp_path))


def test_a_given_stream_with_a_recording_id_is_rejected():
    with pytest.raises(ValueError, match="recording_id"):
        NovaRerunBridge(Mock(), recording=rr.RecordingStream("mine"), recording_id="other")


@pytest.fixture
def viewer_for():
    """Builds Rerun viewers and takes them out of the global set afterwards."""
    from nova.viewers import Rerun, get_viewer_manager

    viewers: list[Rerun] = []

    def build(**kwargs) -> Rerun:
        viewers.append(Rerun(**kwargs))
        return viewers[-1]

    yield build
    for viewer in viewers:
        get_viewer_manager().cleanup_viewer(viewer)


async def test_the_viewer_logs_a_planned_motion_to_its_given_stream(
    global_recording, viewer_for, tmp_path
):
    from nova.actions import joint_ptp

    stream = rr.RecordingStream("mine")
    memory = stream.memory_recording()
    group = motion_group()
    viewer = viewer_for(recording=stream)
    viewer.configure(nova_with(group))

    await viewer.log_planning_success(
        actions=[joint_ptp((0.5, 0.5))], trajectory=trajectory(), tcp="Flange", motion_group=group
    )

    assert r"/motion/0\@robot/trajectory" in entities(recorded(memory, tmp_path))
    assert drawn(recorded(global_recording, tmp_path)) == set()


async def test_the_viewer_logs_a_planning_error_to_its_given_stream(
    global_recording, viewer_for, tmp_path
):
    from nova.actions import joint_ptp

    stream = rr.RecordingStream("mine")
    memory = stream.memory_recording()
    group = motion_group()
    viewer = viewer_for(recording=stream)
    viewer.configure(nova_with(group))

    await viewer.log_planning_failure(
        [joint_ptp((0.5, 0.5))], RuntimeError("no way there"), tcp="Flange", motion_group=group
    )

    assert "/planning/errors" in entities(recorded(memory, tmp_path))
    assert drawn(recorded(global_recording, tmp_path)) == set()


async def test_the_viewer_keeps_its_given_stream_with_another_nova(viewer_for, tmp_path):
    from nova.actions import joint_ptp

    stream = rr.RecordingStream("mine")
    memory = stream.memory_recording()
    group = motion_group()
    viewer = viewer_for(recording=stream)
    viewer.configure(nova_with(group))
    viewer.configure(nova_with(group))

    await viewer.log_planning_failure(
        [joint_ptp((0.5, 0.5))], RuntimeError("no way there"), tcp="Flange", motion_group=group
    )

    assert "/planning/errors" in entities(recorded(memory, tmp_path))


def test_the_viewer_visualizes_an_operator_run_only_into_a_given_stream(viewer_for):
    from nova.program.runner import is_operator_execution_var

    token = is_operator_execution_var.set(True)
    try:
        with_stream = viewer_for(recording=rr.RecordingStream("mine"))
        without = viewer_for(spawn=False)
        with_stream.configure(Mock())
        without.configure(Mock())
    finally:
        is_operator_execution_var.reset(token)

    assert with_stream.is_configured
    assert not without.is_configured


def test_a_viewer_with_a_given_stream_and_an_application_id_is_rejected(viewer_for):
    with pytest.raises(ValueError, match="application_id"):
        viewer_for(recording=rr.RecordingStream("mine"), application_id="other")
