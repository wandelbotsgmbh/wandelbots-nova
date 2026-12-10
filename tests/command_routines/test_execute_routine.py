"""Running CommandRoutines with a ``Controller`` on a virtual KUKA controller.

Every test defines the routine it runs, so what it does is visible where it is asserted.
Tests that only need the outcome use ``Controller.execute_routine``, which returns once the run
has ended. Tests that act while the routine runs start it with ``start_routine`` and follow the
command it is on by polling the API themselves; awaiting the run follows it on NATS.
"""

import asyncio
import math
import re
from contextlib import asynccontextmanager
from dataclasses import dataclass

import pytest

from nova import Nova, api
from nova import datasets as ds
from nova.actions import joint_ptp
from nova.cell.controllers import virtual_controller
from nova.command_routines import (
    CommandRoutine,
    CommandRoutineError,
    UnsupportedRoutineCommand,
    at_path_fraction,
    command_routine,
    io_value,
    marker,
    move_cartesian_ptp,
    move_circular,
    move_joint_ptp,
    move_linear,
    set_io,
    wait_for_io,
    wait_for_time,
)
from nova.types import Pose

pytestmark = [pytest.mark.integration, pytest.mark.asyncio]

_State = api.models.CommandRoutineRunState
_FINAL = (_State.COMPLETED, _State.FAILED, _State.STOPPED)

OUT_1, OUT_2, IN_1 = "OUT#1", "OUT#2", "IN#1"
_MIN_SERVER_VERSION = (26, 9)
_OTHER_ROBOT = "kuka-routine-other"
HOME = (0.0, -math.pi / 2, math.pi / 2, 0.0, math.pi / 2, math.pi)
"""Where every test starts: the position a virtual KUKA has when it is created."""


@dataclass(frozen=True)
class Context:
    """The robot a routine is written for, as it stands now."""

    start: list[float]
    """Joint position the robot is at, in radians."""
    moved: list[float]
    """Joint position a little away from ``start``."""
    tcp_pose: Pose
    """Pose of the TCP at ``start``; motion targets are offsets from it."""
    setup: api.models.MotionGroupSetup
    tcp: str
    motion_group: str


def _kuka(name: str):
    return virtual_controller(
        name=name, manufacturer=api.models.Manufacturer.KUKA, type="kuka-kr16_r2010_2"
    )


async def _context(mg) -> Context:
    tcp = (await mg.tcp_names())[0]
    start = list(await mg.joints())
    return Context(
        start=start,
        moved=[start[0] + 0.2, *start[1:]],
        tcp_pose=await mg.tcp_pose(tcp),
        setup=await mg.get_setup(tcp),
        tcp=tcp,
        motion_group=mg.id,
    )


def _routine(ctx: Context, name: str, *commands, **settings) -> CommandRoutine:
    """A routine written for the robot of ``ctx``, with its start position, TCP and setup."""
    return command_routine(
        name,
        motion_group=ctx.motion_group,
        tcp=ctx.tcp,
        motion_group_setup=ctx.setup,
        start_joint_position=ctx.start,
        commands=list(commands),
        **settings,
    )


def _pose(ctx: Context, dx: float = 0.0, dy: float = 0.0, *, tcp: str | None = None):
    """An inline world pose ``dx``/``dy`` millimetres from the start pose."""
    pose = ctx.tcp_pose @ Pose((dx, dy, 0, 0, 0, 0))
    return api.models.InlinePose(
        pose=pose.to_api_model(),
        frame=api.models.WorldFrameReference(),
        tcp=tcp or ctx.tcp,
        kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
    )


def _input_is_true(io: str) -> api.models.IOConditionExpression:
    return api.models.IOConditionExpression(
        io=io_value(io, True),
        comparator=api.models.Comparator.COMPARATOR_EQUALS,
        io_origin=api.models.IOOrigin.CONTROLLER,
    )


async def _final(nova: Nova, run: api.models.CommandRoutineRun, seen: list | None = None):
    """Follow the run until it ends; ``seen`` collects the commands it was on."""
    routines = nova.api.command_routines_api
    async with asyncio.timeout(90):
        while run.state not in _FINAL:
            if seen is not None:
                seen.append(run.current_command_index)
            await asyncio.sleep(0.1)
            run = await routines.get_command_routine_run(
                cell=nova.cell().cell_id, controller=run.controller, run=run.run
            )
    return run


@asynccontextmanager
async def _watch_runs(nova: Nova):
    """Collect every change of every run NOVA publishes on NATS, in order.

    Polling the run misses commands the robot only passes (a marker lasts an instant), NATS
    carries one message per change.
    """
    updates: list[api.models.CommandRoutineRun] = []

    async def collect(message):
        updates.append(api.models.CommandRoutineRun.model_validate_json(message.data))

    subscription = await nova.nats.subscribe(
        f"nova.v2.cells.{nova.cell().cell_id}.controllers.*.command-routines.runs.*", cb=collect
    )
    try:
        yield updates
    finally:
        await subscription.unsubscribe()


def _markers_passed(
    updates: list[api.models.CommandRoutineRun],
    run: api.models.CommandRoutineRun,
    routine: CommandRoutine,
) -> list[str]:
    """Names of the markers the run was on, in order. A marker's payload is not published."""
    indices = [u.current_command_index for u in updates if u.run == run.run]
    return [
        routine.commands[index].name
        for index in dict.fromkeys(i for i in indices if i is not None)  # each command once
        if isinstance(routine.commands[index], api.models.MarkerCommand)
    ]


async def _latest_run(nova: Nova, command_routine: str) -> api.models.CommandRoutineRun:
    runs = await nova.api.command_routines_api.list_command_routine_runs(cell=nova.cell().cell_id)
    return max(
        (r for r in runs.runs if r.command_routine == command_routine), key=lambda r: r.created_at
    )


async def _on_command(nova: Nova, run: api.models.CommandRoutineRun, index: int):
    """Follow the run until it is executing or waiting on the command ``index``."""
    routines = nova.api.command_routines_api
    async with asyncio.timeout(30):
        while run.current_command_index != index:
            await asyncio.sleep(0.05)
            run = await routines.get_command_routine_run(
                cell=nova.cell().cell_id, controller=run.controller, run=run.run
            )
    return run


async def _go_home(mg):
    """Bring the robot to ``HOME``; an earlier test may have left it elsewhere."""
    tcp = (await mg.tcp_names())[0]
    await mg.plan_and_execute([joint_ptp(HOME)], tcp)


async def _require_command_routines(nova: Nova) -> None:
    """NOVA has the routines service, which plans and runs routines, from 26.9 on."""
    version = await nova.api.system_api.get_system_version()
    match = re.match(r"(\d+)\.(\d+)", str(version))
    if match is None:
        return  # unknown format: run the test rather than skip it silently
    if (int(match[1]), int(match[2])) < _MIN_SERVER_VERSION:
        required = ".".join(map(str, _MIN_SERVER_VERSION))
        pytest.skip(f"command routines need NOVA >= {required}, the server is {version}")


async def _stop_active_runs(nova: Nova):
    """A run that is left active keeps its motion group busy for every later test."""
    routines = nova.api.command_routines_api
    cell = nova.cell().cell_id
    for run in (await routines.list_command_routine_runs(cell=cell)).runs:
        if run.state not in _FINAL:
            await routines.stop_command_routine_run(
                cell=cell, controller=run.controller, run=run.run
            )


@pytest.fixture
async def robot():
    async with Nova() as nova:
        await _require_command_routines(nova)
        controller = await nova.cell().ensure_controller(_kuka("kuka-routine-test"))
        async with controller[0] as mg:
            await _stop_active_runs(nova)
            await _go_home(mg)
            try:
                yield nova, controller, mg
            finally:
                await _stop_active_runs(nova)
                await _go_home(mg)


class TestRun:
    async def test_every_motion_type_runs(self, robot):
        nova, controller, mg = robot
        ctx = await _context(mg)
        routine = _routine(
            ctx,
            "motion-types",
            move_joint_ptp(ctx.moved),
            move_cartesian_ptp(_pose(ctx, 20)),
            move_linear(_pose(ctx, 40)),
            move_circular(_pose(ctx, 60), via_pose=_pose(ctx, 50, 20)),
        )

        final = await controller.execute_routine(routine)

        assert final.state == _State.COMPLETED

    async def test_set_io_is_written_where_the_robot_stands_and_on_the_way(self, robot):
        nova, controller, mg = robot
        ctx = await _context(mg)
        await controller.write(OUT_1, False)
        await controller.write(OUT_2, False)
        routine = _routine(
            ctx,
            "set-io",
            set_io(OUT_1, True),  # where the robot stands: written by the service
            move_joint_ptp(ctx.moved),
            set_io(OUT_2, True),  # between two motions: written by the controller
            move_joint_ptp(ctx.start),
        )

        final = await controller.execute_routine(routine)

        assert final.state == _State.COMPLETED
        assert await controller.read(OUT_1) is True
        assert await controller.read(OUT_2) is True
        await controller.write(OUT_1, False)
        await controller.write(OUT_2, False)

    async def test_wait_for_time_holds_the_run_on_the_wait(self, robot):
        nova, controller, mg = robot
        ctx = await _context(mg)
        routine = _routine(
            ctx,
            "wait-for-time",
            move_joint_ptp(ctx.moved),
            wait_for_time(1500),  # command 1
            move_joint_ptp(ctx.start),
        )
        seen: list = []

        run = await controller.start_routine(routine)
        final = await _final(nova, run, seen)

        assert final.state == _State.COMPLETED, final.error
        assert 1 in seen

    async def test_wait_for_io_continues_when_the_input_becomes_true(self, robot):
        nova, controller, mg = robot
        ctx = await _context(mg)
        await controller.write(IN_1, False)
        routine = _routine(
            ctx,
            "wait-for-io",
            move_joint_ptp(ctx.moved),
            wait_for_io(_input_is_true(IN_1), timeout_ms=30_000),
            move_joint_ptp(ctx.start),
        )

        run = await controller.start_routine(routine)
        await asyncio.sleep(1.5)  # the routine waits for this input
        await controller.write(IN_1, True)
        final = await _final(nova, run)

        assert final.state == _State.COMPLETED, final.error

    async def test_markers_are_passed_in_order(self, robot):
        nova, controller, mg = robot
        ctx = await _context(mg)
        routine = _routine(
            ctx,
            "markers",
            marker("start", payload={"stage": "idle"}),  # where the robot stands
            move_joint_ptp(ctx.moved),
            marker("passed"),  # passed while the robot moves on
            move_joint_ptp(ctx.start),
            marker("end", payload={"count": 3}),
        )

        async with _watch_runs(nova) as updates:
            final = await controller.execute_routine(routine)
            await asyncio.sleep(0.5)  # the last messages are still on their way

        assert final.state == _State.COMPLETED
        assert _markers_passed(updates, final, routine) == ["start", "passed", "end"]

    async def test_default_and_per_motion_speed_settings_run(self, robot):
        nova, controller, mg = robot
        ctx = await _context(mg)
        default = api.models.MotionSettings(
            blending=api.models.BlendingPosition(position_zone_radius=5.0),
            limits_override=api.models.LimitsOverride(tcp_velocity_limit=100.0),
        )
        slower = api.models.MotionSettings(
            limits_override=api.models.LimitsOverride(tcp_velocity_limit=25.0)
        )
        routine = _routine(
            ctx,
            "motion-settings",
            move_cartesian_ptp(_pose(ctx, 20)),  # the routine's default settings
            move_cartesian_ptp(_pose(ctx, 40), settings=slower),  # overridden speed
            default_motion_settings=default,
        )

        final = await controller.execute_routine(routine)

        assert final.state == _State.COMPLETED

    async def test_a_run_can_be_stopped(self, robot):
        nova, controller, mg = robot
        ctx = await _context(mg)
        routine = _routine(
            ctx, "stop", move_joint_ptp(ctx.moved), wait_for_time(1500), move_joint_ptp(ctx.start)
        )
        started = await controller.start_routine(routine)

        await _on_command(nova, started, 1)  # the robot has moved and now waits
        stopped = await started.stop()

        # Awaiting the run sees it end STOPPED
        assert stopped.state == _State.STOPPED
        with pytest.raises(CommandRoutineError, match="STOPPED"):
            await asyncio.wait_for(started, 30)


class TestExecute:
    async def test_a_run_that_fails_raises_naming_the_command(self, robot):
        # A wait for an input that never becomes true
        nova, controller, mg = robot
        ctx = await _context(mg)
        await controller.write(IN_1, False)
        routine = _routine(
            ctx,
            "wait-for-io-times-out",
            move_joint_ptp(ctx.moved),
            wait_for_io(_input_is_true(IN_1), timeout_ms=1000),  # command 1
            move_joint_ptp(ctx.start),
        )

        # Execute waits for the run and raises with NOVA's cause
        with pytest.raises(CommandRoutineError, match="Command 1") as raised:
            await controller.execute_routine(routine)
        assert raised.value.failure is not None
        assert raised.value.failure.code == api.models.CommandRoutineErrorCode.EXECUTION_FAILED
        assert raised.value.failure.command_index == 1
        assert await mg.joints() == pytest.approx(ctx.moved, abs=1e-2)  # stopped on the wait

    async def test_a_run_longer_than_the_timeout_is_stopped(self, robot):
        nova, controller, mg = robot
        ctx = await _context(mg)
        routine = _routine(
            ctx,
            "longer-than-the-timeout",
            move_joint_ptp(ctx.moved),
            wait_for_time(20_000),
            move_joint_ptp(ctx.start),
        )

        # The run is stopped when the timeout expires
        with pytest.raises(CommandRoutineError, match="within the timeout"):
            await controller.execute_routine(routine, timeout=3)
        assert (await _latest_run(nova, "longer-than-the-timeout")).state == _State.STOPPED
        assert await mg.joints() == pytest.approx(ctx.moved, abs=1e-2)  # never moved back

    async def test_cancelling_execute_stops_the_run(self, robot):
        # A routine that waits 20 s after its first motion
        nova, controller, mg = robot
        ctx = await _context(mg)
        routine = _routine(
            ctx,
            "cancelled",
            move_joint_ptp(ctx.moved),
            wait_for_time(20_000),
            move_joint_ptp(ctx.start),
        )
        task = asyncio.create_task(controller.execute_routine(routine))
        await asyncio.sleep(4)  # the robot has moved and waits

        task.cancel()

        # Execute stops the run before it gives up
        with pytest.raises(asyncio.CancelledError):
            await task
        assert (await _latest_run(nova, "cancelled")).state == _State.STOPPED
        assert await mg.joints() == pytest.approx(ctx.moved, abs=1e-2)  # never moved back


class TestPlan:
    async def test_returns_the_trajectory_without_moving_the_robot(self, robot):
        nova, controller, mg = robot
        ctx = await _context(mg)
        routine = _routine(ctx, "plan", move_joint_ptp(ctx.moved), move_joint_ptp(ctx.start))

        plan = await controller.plan_routine(routine)

        assert len(plan.joint_trajectory.joint_positions) > 1
        assert await mg.joints() == pytest.approx(ctx.start, abs=1e-3)


class TestAtTrigger:
    async def test_set_io_at_a_fraction_of_the_motion_is_written_during_that_motion(self, robot):
        nova, controller, mg = robot
        ctx = await _context(mg)
        await controller.write(OUT_1, False)
        routine = _routine(
            ctx,
            "set-io-at",
            move_joint_ptp(ctx.moved),  # command 0: from location 0 to location 1
            set_io(OUT_1, True, at=at_path_fraction(0.5)),  # command 1: halfway along command 0
            move_joint_ptp(ctx.start),  # command 2: from location 1 to location 2
        )

        plan = await controller.plan_routine(routine)
        final = await controller.execute_routine(routine, plan)  # what was planned is what runs

        placed = plan.commands[1]  # the plan lists the routine's commands in order
        assert placed.location == pytest.approx(0.5, abs=0.05)  # inside the first motion
        assert final.state == _State.COMPLETED, final.error
        assert await controller.read(OUT_1) is True
        await controller.write(OUT_1, False)


class TestDatasetPoses:
    async def test_a_routine_of_a_fetched_dataset_is_resolved_by_nova_and_runs(self, robot):
        """A pose taught 50 mm along x of a frame at the start TCP pose ends there in world."""
        nova, controller, mg = robot
        ctx = await _context(mg)
        cell, dataset = nova.cell().cell_id, "sdk-routine-test"
        stored = _routine(ctx, "dataset-pose", move_linear("ahead"))
        await nova.api.datasets_api.create_dataset(
            cell=cell,
            create_dataset_request=api.models.CreateDatasetRequest(
                dataset=dataset,
                frames=[
                    api.models.DatasetFrame(
                        frame="start", dataset=dataset, pose=ctx.tcp_pose.to_api_model()
                    )
                ],
                poses=[
                    api.models.DatasetPose(
                        dataset_pose="ahead",
                        dataset=dataset,
                        pose=Pose((50, 0, 0)).to_api_model(),
                        frame=api.models.DatasetFrameReference(frame="start"),
                        tcp=ctx.tcp,
                        kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
                    )
                ],
                command_routines=[stored],
            ),
        )

        try:
            fetched = await ds.fetch(nova, dataset, cell=cell)
            routine = await fetched.command_routines["dataset-pose"].resolve()
            final = await controller.execute_routine(routine)
        finally:
            await nova.api.datasets_api.delete_dataset(cell=cell, dataset=dataset)

        assert final.state == _State.COMPLETED, final.error
        expected = ctx.tcp_pose @ Pose((50, 0, 0))
        reached = await mg.tcp_pose(ctx.tcp)
        assert tuple(reached.position.to_tuple()) == pytest.approx(
            tuple(expected.position.to_tuple()), abs=1.0
        )
        await mg.plan_and_execute([joint_ptp(tuple(ctx.start))], ctx.tcp)


@pytest.fixture
async def two_robots():
    """The robot of ``robot`` and a second one, which is removed again afterwards."""
    async with Nova() as nova:
        await _require_command_routines(nova)
        cell = nova.cell()
        first = await cell.ensure_controller(_kuka("kuka-routine-test"))
        second = await cell.ensure_controller(_kuka(_OTHER_ROBOT))
        try:
            async with first[0] as mg_named, second[0] as mg_used:
                await _stop_active_runs(nova)
                await _go_home(mg_named)
                await _go_home(mg_used)
                try:
                    yield first, second, mg_named, mg_used
                finally:
                    await _stop_active_runs(nova)
                    await _go_home(mg_named)
                    await _go_home(mg_used)
        finally:
            await cell.delete_robot_controller(_OTHER_ROBOT)


class TestOtherMotionGroup:
    async def test_a_routine_runs_on_a_motion_group_other_than_the_routines(self, two_robots):
        _, second, mg_named, mg_used = two_robots
        ctx = await _context(mg_named)  # the routine names the first motion group
        routine = _routine(ctx, "other-motion-group", move_joint_ptp(ctx.moved))
        assert await mg_used.joints() == pytest.approx(ctx.start, abs=1e-2)

        with pytest.warns(UserWarning, match="names motion group"):
            final = await second.execute_routine(routine, motion_group=mg_used)

        assert final.state == _State.COMPLETED, final.error
        assert await mg_used.joints() == pytest.approx(ctx.moved, abs=1e-2)
        assert await mg_named.joints() == pytest.approx(ctx.start, abs=1e-2)

    async def test_a_plan_for_another_motion_group_is_not_run(self, two_robots):
        # A plan made for the first robot
        first, second, mg_named, mg_used = two_robots
        ctx = await _context(mg_named)
        routine = _routine(ctx, "plan-of-another-robot", move_joint_ptp(ctx.moved))
        plan = await first.plan_routine(routine)

        # Neither another controller nor another motion group runs it
        with pytest.raises(CommandRoutineError, match="plan"):
            await second.execute_routine(routine, plan)
        with pytest.raises(CommandRoutineError, match="plan"):
            await second.execute_routine(routine, plan, motion_group=mg_used)
        assert await mg_used.joints() == pytest.approx(ctx.start, abs=1e-3)  # nothing moved

    async def test_a_routine_of_another_controllers_motion_group_is_refused(self, two_robots):
        _, second, mg_named, mg_used = two_robots
        ctx = await _context(mg_named)
        routine = _routine(ctx, "of-another-controller", move_joint_ptp(ctx.moved))

        with pytest.raises(ValueError, match="not a motion group of controller"):
            await second.execute_routine(routine)
        assert await mg_used.joints() == pytest.approx(ctx.start, abs=1e-3)  # nothing moved


class TestErrors:
    async def test_an_unresolved_pose_is_a_command_routine_error(self, robot):
        nova, controller, mg = robot
        ctx = await _context(mg)
        routine = _routine(ctx, "unresolved", move_linear("slot"))  # a local pose id

        with pytest.raises(CommandRoutineError) as raised:
            await controller.execute_routine(routine)
        assert type(raised.value) is CommandRoutineError
        assert raised.value.status == 422
        assert raised.value.failure is not None
        assert raised.value.failure.code == api.models.CommandRoutineErrorCode.INVALID_ROUTINE
        assert raised.value.failure.command_index == 0
        assert "slot" in raised.value.failure.message
        assert await mg.joints() == pytest.approx(ctx.start, abs=1e-3)  # nothing moved

    async def test_a_pose_of_another_tcp_is_unsupported(self, robot):
        nova, controller, mg = robot
        ctx = await _context(mg)
        routine = _routine(ctx, "other-tcp", move_linear(_pose(ctx, 20, tcp="OtherTcp")))

        with pytest.raises(UnsupportedRoutineCommand) as raised:
            await controller.execute_routine(routine)
        assert raised.value.status == 501
        assert raised.value.failure is not None
        assert raised.value.failure.code == api.models.CommandRoutineErrorCode.NOT_IMPLEMENTED
        assert raised.value.failure.command_index == 0
        assert "OtherTcp" in raised.value.failure.message
        assert await mg.joints() == pytest.approx(ctx.start, abs=1e-3)  # nothing moved

    async def test_a_target_that_cannot_be_reached_names_where_planning_stopped(self, robot):
        # A second motion to a pose 5 m away
        nova, controller, mg = robot
        ctx = await _context(mg)
        routine = _routine(
            ctx,
            "unreachable",
            move_joint_ptp(ctx.moved),  # command 0: from location 0 to location 1
            move_linear(_pose(ctx, 5000)),  # command 1: from location 1 to location 2
        )

        # The failure names the motion and where on it planning stopped
        with pytest.raises(CommandRoutineError) as raised:
            await controller.plan_routine(routine)
        assert raised.value.status == 422
        failure = raised.value.failure
        assert failure is not None
        assert failure.code == api.models.CommandRoutineErrorCode.PLANNING_FAILED
        assert failure.command_index == 1
        assert failure.error_location_on_trajectory is not None
        assert 1.0 <= failure.error_location_on_trajectory < 2.0  # inside command 1
        assert failure.joint_trajectory is not None  # the part that could be planned
        assert failure.error_feedback is not None  # e.g. the singularity it ran into
        assert await mg.joints() == pytest.approx(ctx.start, abs=1e-3)  # nothing moved
