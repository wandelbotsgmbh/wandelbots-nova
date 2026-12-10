"""TEMPORARY, for local testing only: shared setup for the SDK versions of the routines service examples.

Each script in this folder rebuilds one example of
nova-developer-tools/apps/routines/examples with `nova.command_routines`, plans it, runs the plan on the
virtual KUKA KR16 R2010 `kuka-kr16-r2010` and follows the run until it ends. It prints whether the
outcome matches the one `outcomes.json` documents.
"""

from __future__ import annotations

import asyncio

import nova
from nova import api
from nova.actions import joint_ptp
from nova.cell import virtual_controller
from nova.cell.motion_group import MotionGroup
from nova.command_routines import CommandRoutine, CommandRoutineError

CONTROLLER = "kuka-kr16-r2010"
START = [0, -1.570796, 1.570796, 0, 1.570796, 3.141593]
DOWN = [-3.141593, 0.0, 0.0]  # the flange points down
FINAL = {
    api.models.CommandRoutineRunState.COMPLETED,
    api.models.CommandRoutineRunState.FAILED,
    api.models.CommandRoutineRunState.STOPPED,
}

PRECONDITIONS = nova.ProgramPreconditions(
    controllers=[
        virtual_controller(
            name=CONTROLLER, manufacturer=api.models.Manufacturer.KUKA, type="kuka-kr16_r2010_2"
        )
    ],
    cleanup_controllers=False,
)

Input = tuple[api.models.IOOrigin, str, bool]


def pose(
    x: float, y: float, z: float, tcp: str, frame: api.models.FrameReference | None = None
) -> api.models.InlinePose:
    """An inline pose with the flange pointing down, in the world frame unless ``frame`` is given."""
    return api.models.InlinePose(
        pose=api.models.Pose(position=[x, y, z], orientation=DOWN),
        frame=frame or api.models.WorldFrameReference(),
        tcp=tcp,
        kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
    )


def io_is(
    io: str, value: bool = True, origin: api.models.IOOrigin = api.models.IOOrigin.CONTROLLER
) -> api.models.IOConditionExpression:
    """The condition ``io == value``."""
    return api.models.IOConditionExpression(
        io=api.models.IOBooleanValue(io=io, value=value),
        comparator=api.models.Comparator.COMPARATOR_EQUALS,
        io_origin=origin,
    )


def controller_input(io: str, value: bool) -> Input:
    return (api.models.IOOrigin.CONTROLLER, io, value)


def bus_input(io: str, value: bool) -> Input:
    return (api.models.IOOrigin.BUS_IO, io, value)


_current_nova: nova.Nova | None = None


async def kuka(ctx: nova.ProgramContext) -> tuple[MotionGroup, str]:
    """The motion group of the virtual KUKA and its TCP."""
    global _current_nova
    _current_nova = ctx.nova
    controller = await ctx.cell.controller(CONTROLLER)
    motion_group = controller[0]
    tcp = (await motion_group.tcp_names())[0]
    return motion_group, tcp


async def motion_context(motion_group: MotionGroup, tcp: str) -> dict:
    """The context of a motion routine: motion group, its setup, TCP and the start joints."""
    return {
        "motion_group": motion_group.id,
        "motion_group_setup": await motion_group.get_setup(tcp),
        "tcp": tcp,
        "start_joint_position": START,
    }


async def set_inputs(motion_group: MotionGroup, inputs: list[Input]) -> None:
    """Set virtual controller inputs and bus IOs."""
    assert _current_nova is not None, "Call kuka(ctx) before set_inputs(...)"
    gateway = _current_nova.api
    for origin, io, value in inputs:
        io_value = api.models.IOBooleanValue(io=io, value=value)
        if origin == api.models.IOOrigin.BUS_IO:
            await gateway.bus_ios_api.set_bus_io_values(cell=motion_group.cell, io_value=[io_value])
        else:
            await api.api.VirtualControllerInputsOutputsApi(
                api_client=gateway._api_client
            ).set_io_values(
                cell=motion_group.cell, controller=motion_group.controller_id, io_value=[io_value]
            )
        print(f"  set {origin.value}:{io} = {value}")


async def move_to_start(motion_group: MotionGroup, tcp: str) -> None:
    joints = await motion_group.joints()
    if max(abs(a - b) for a, b in zip(joints, START, strict=False)) > 1e-3:
        print("  moving to the start joints ...")
        await motion_group.plan_and_execute([joint_ptp(tuple(START))], tcp)


async def run(
    motion_group: MotionGroup,
    tcp: str,
    routine: CommandRoutine,
    *,
    expect: str,
    inputs: list[Input] | None = None,
    release: list[Input] | None = None,
    release_at: int | None = None,
) -> None:
    """Plan ``routine``, run its plan and follow the run until it ends.

    Args:
        expect: the final run state (``COMPLETED``, ``FAILED``), or a part of the refusal's message.
        inputs: set before the routine is planned.
        release: set once the run waits on command ``release_at``.
    """
    print(f"\n=== {routine.command_routine}: {routine.description or ''}")
    print(f"    expected: {expect}")
    if inputs:
        await set_inputs(motion_group, inputs)
    if routine.start_joint_position is not None and expect in {s.value for s in FINAL}:
        await move_to_start(motion_group, tcp)

    assert _current_nova is not None, "Call kuka(ctx) before run(...)"
    nova_client = _current_nova

    try:
        plan = await routine.plan(nova_client, motion_group)
        trajectory = plan.joint_trajectory
        print(
            "  planned: I/O-only, no trajectory"
            if trajectory is None
            else f"  planned: {len(trajectory.times)} samples, {trajectory.times[-1]:.2f} s"
        )
        if not release:
            run_ = await routine.execute(nova_client, motion_group, plan)
        else:
            started = await routine.start_run(nova_client, motion_group, plan)
            print(f"  started run {started.run}")

            async def _release_when_waiting() -> None:
                commands_api = nova_client.api.command_routines_api
                while True:
                    current = await commands_api.get_command_routine_run(
                        cell=motion_group.cell,
                        controller=motion_group.controller_id,
                        run=started.run,
                    )
                    if current.state in FINAL:
                        return
                    if (
                        current.state == api.models.CommandRoutineRunState.RUNNING
                        and current.current_command_index == release_at
                    ):
                        await asyncio.sleep(1.0)  # let it wait visibly
                        await set_inputs(motion_group, release)
                        return
                    await asyncio.sleep(0.2)

            releaser = asyncio.create_task(_release_when_waiting())
            try:
                run_ = await started
            except asyncio.CancelledError:
                print("  stopping the run ...")
                await CommandRoutine.stop(nova_client, motion_group, started)
                raise
            finally:
                releaser.cancel()
    except CommandRoutineError as error:
        print(f"  refused/failed ({type(error).__name__}): {error}")
        _verdict(expect in str(error))
        return

    print(f"  {_describe(run_)}")
    _verdict(run_.state.value == expect)


def _describe(run_: api.models.CommandRoutineRun) -> str:
    text = f"{run_.state.value:9}"
    if run_.current_command_index is not None:
        text += f" command {run_.current_command_index}"
    if run_.error is not None:
        text += f"  error: {run_.error.message}"
    return text


def _verdict(matched: bool) -> None:
    print("OK   documented outcome" if matched else "FAIL not the documented outcome")
