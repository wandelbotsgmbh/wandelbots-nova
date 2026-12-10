"""Two KUKA motion groups on one controller start the same CommandRoutine at once, on a controller IO.

One virtual controller drives two KR16 R2010 arms, `0@kuka-pair` and `1@kuka-pair`; the second is
added to the virtual controller when it is missing. Both arms share the controller's IOs, so a
controller input can gate both: each routine begins with a ``wait_for_io`` on `IN#1`, NOVA starts
one run per motion group, and the program sets the input once both runs wait on it. Then both arms
move the same path, each relative to its own base, in parallel.

`command_routine_sync_two_robots.py` does the same with two controllers, synchronized on a bus IO.
See `docs/command_routines.md` for what is supported.
"""

import asyncio
import json
import math

import nova
from nova import api, run_program
from nova.actions import joint_ptp
from nova.cell import virtual_controller
from nova.cell.controller import Controller
from nova.cell.motion_group import MotionGroup
from nova.command_routines import (
    CommandRoutine,
    command_routine,
    move_circular,
    move_joint_ptp,
    move_linear,
    wait_for_io,
)

CONTROLLER = "kuka-pair"
MODEL = "KUKA_KR16_R2010_2"
# The bases of the two arms along the world y axis, by motion group.
ARMS = {f"0@{CONTROLLER}": 0, f"1@{CONTROLLER}": 1000.0}
SYNC_IO = "IN#1"

START = [0.0, -math.pi / 2, math.pi / 2, 0.0, math.pi / 2, math.pi]
DOWN = [-math.pi, 0.0, 0.0]  # the flange points down
FINAL = {
    api.models.CommandRoutineRunState.COMPLETED,
    api.models.CommandRoutineRunState.FAILED,
    api.models.CommandRoutineRunState.STOPPED,
}


async def ensure_second_arm(ctx: nova.ProgramContext, controller: Controller) -> None:
    """Add the second arm to the virtual controller unless it has it already."""
    vc = ctx.nova.api.virtual_controller_api
    cell = ctx.cell.cell_id

    async def motion_groups() -> set[str]:
        groups = await vc.get_motion_groups(cell=cell, controller=controller.id)
        return {group.motion_group for group in groups}

    if set(ARMS) <= await motion_groups():
        return
    await vc.add_virtual_controller_motion_group(
        cell=cell,
        controller=controller.id,
        add_virtual_controller_motion_group_request=api.models.MotionGroupFromType(
            motion_group="1",  # the number; NOVA names it 1@<controller>
            motion_group_model=MODEL,
            initial_joint_position=json.dumps(START),
        ),
    )
    # The virtual controller restarts to apply the new motion group and answers before it is back.
    async with asyncio.timeout(120):
        while not set(ARMS) <= await motion_groups():
            await asyncio.sleep(2)
    for name in ARMS:
        await wait_until_ready(controller.motion_group(name))


async def wait_until_ready(mg: MotionGroup) -> api.models.MotionGroupDescription:
    """Wait until the motion group answers again after the virtual controller restarted."""
    async with asyncio.timeout(120):
        while True:
            try:
                description = await mg.get_description()
                await mg.joints()
                await mg.tcp_names()
                return description
            except api.ApiException:
                await asyncio.sleep(1)


async def mount(ctx: nova.ProgramContext, mg: MotionGroup, y: float) -> None:
    """Place the arm's base at ``y`` on the world y axis.

    A new mounting restarts the virtual controller, so a mounting already in place is not set again
    and the call waits until the arm reports the new one.
    """

    def mounted_at(description: api.models.MotionGroupDescription) -> bool:
        mounting = description.mounting
        return (
            mounting is not None
            and mounting.position is not None
            and math.isclose(mounting.position[1], y, abs_tol=0.1)
        )

    if mounted_at(await wait_until_ready(mg)):
        return
    await ctx.nova.api.virtual_controller_api.set_virtual_controller_mounting(
        cell=mg.cell,
        controller=mg.controller_id,
        motion_group=mg.id,
        coordinate_system=api.models.CoordinateSystem(
            coordinate_system="world",
            name="mounting",
            position=[0.0, y, 0.0],
            orientation=[0.0, 0.0, 0.0],
            orientation_type=api.models.OrientationType.EULER_ANGLES_EXTRINSIC_XYZ,
        ),
    )
    async with asyncio.timeout(120):
        while not mounted_at(await wait_until_ready(mg)):
            await asyncio.sleep(1)


async def set_sync(ctx: nova.ProgramContext, mg: MotionGroup, value: bool) -> None:
    """Set the virtual controller's sync input."""
    await api.api.VirtualControllerInputsOutputsApi(
        api_client=ctx.nova.api._api_client
    ).set_io_values(
        cell=mg.cell,
        controller=mg.controller_id,
        io_value=[api.models.IOBooleanValue(io=SYNC_IO, value=value)],
    )


def pose(x: float, y: float, z: float, tcp: str) -> api.models.InlinePose:
    """A world pose with the flange pointing down."""
    return api.models.InlinePose(
        pose=api.models.Pose(position=[x, y, z], orientation=DOWN),
        frame=api.models.WorldFrameReference(),
        tcp=tcp,
        kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
    )


async def synced_routine(mg: MotionGroup, tcp: str, base_y: float) -> CommandRoutine:
    """Wait for the sync input, then the same path relative to the arm's base at ``base_y``."""

    def at(x: float, y: float, z: float) -> api.models.InlinePose:
        return pose(x, base_y + y, z, tcp)

    return command_routine(
        f"synced-{mg.id.replace('@', '-')}",
        description="Waits for the controller input, then a line down and up and a circle.",
        motion_group=mg.id,
        motion_group_setup=await mg.get_setup(tcp),
        tcp=tcp,
        start_joint_position=START,
        commands=[
            wait_for_io(
                api.models.IOConditionExpression(
                    io=api.models.IOBooleanValue(io=SYNC_IO, value=True),
                    comparator=api.models.Comparator.COMPARATOR_EQUALS,
                    io_origin=api.models.IOOrigin.CONTROLLER,
                ),
                timeout_ms=60000,
            ),
            move_linear(at(1020, -250, 1447)),
            move_linear(at(1020, -250, 1197)),
            move_linear(at(1020, -250, 1447)),
            move_circular(at(1020, 250, 1447), via_pose=at(1150, 0, 1447)),
            move_joint_ptp(START),
        ],
    )


async def follow(
    ctx: nova.ProgramContext, mg: MotionGroup, run: api.models.CommandRoutineRun, *, until=FINAL
):
    """Poll the run until its state is in ``until`` or it ends."""
    routines = ctx.nova.api.command_routines_api
    while run.state not in until | FINAL:
        await asyncio.sleep(0.1)
        run = await routines.get_command_routine_run(
            cell=mg.cell, controller=run.controller, run=run.run
        )
    return run


@nova.program(
    id="command_routine_sync_two_motion_groups",
    name="Two KUKA motion groups of one controller start a routine on one IO",
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name=CONTROLLER, manufacturer=api.models.Manufacturer.KUKA, type="kuka-kr16_r2010_2"
            )
        ],
        cleanup_controllers=False,
    ),
)
async def main(ctx: nova.ProgramContext):
    controller = await ctx.cell.controller(CONTROLLER)
    await ensure_second_arm(ctx, controller)
    groups = {name: controller.motion_group(name) for name in ARMS}
    for name, mg in groups.items():
        await mount(ctx, mg, ARMS[name])
    # Mounting one arm restarts the whole virtual controller: wait for every arm again.
    for mg in groups.values():
        await wait_until_ready(mg)

    first = groups[f"0@{CONTROLLER}"]
    await set_sync(ctx, first, False)

    tcps = {name: (await mg.tcp_names())[0] for name, mg in groups.items()}
    await asyncio.gather(
        *(mg.plan_and_execute([joint_ptp(tuple(START))], tcps[name]) for name, mg in groups.items())
    )

    routines = {
        name: await synced_routine(mg, tcps[name], ARMS[name]) for name, mg in groups.items()
    }
    plans = await asyncio.gather(
        *(routines[name].plan(ctx.nova, mg) for name, mg in groups.items())
    )
    runs = await asyncio.gather(
        *(
            routines[name].start_run(ctx.nova, mg, plan)
            for (name, mg), plan in zip(groups.items(), plans)
        )
    )
    for name, run in zip(groups, runs):
        print(f"{name}: run {run.run} started, {run.state.value}")

    try:
        # Both runs wait on command 0, the wait_for_io, before the input is set.
        waiting = {api.models.CommandRoutineRunState.RUNNING}
        await asyncio.gather(
            *(follow(ctx, mg, run, until=waiting) for mg, run in zip(groups.values(), runs))
        )
        print(f"both runs wait for {SYNC_IO}; setting it")
        await set_sync(ctx, first, True)
        runs = await asyncio.gather(*runs)
    except asyncio.CancelledError:
        for mg, run in zip(groups.values(), runs):
            await CommandRoutine.stop(ctx.nova, mg, run)
        raise
    finally:
        await set_sync(ctx, first, False)

    for name, run in zip(groups, runs):
        print(f"{name}: {run.state.value}" + (f" ({run.error.message})" if run.error else ""))
    ended = [run.ended_at for run in runs if run.ended_at is not None]
    if len(ended) == len(runs):
        print(f"end skew: {(max(ended) - min(ended)).total_seconds() * 1000:.0f} ms")


if __name__ == "__main__":
    run_program(main)
