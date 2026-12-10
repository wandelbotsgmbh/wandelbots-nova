"""Two KUKAs next to each other start the same CommandRoutine at once, synchronized on a bus IO.

Each robot is its own virtual controller, so a controller IO could only gate one of them. A bus IO
belongs to the cell: both routines begin with a ``wait_for_io`` on the same bus input, NOVA starts
both runs, and the program sets the input once both runs wait on it. Then both robots move the
same path, each relative to its own base, in parallel.

The bus input is declared on whichever fieldbus the cell runs; a cell without a bus IO service gets
NOVA's virtual MODBUS one.

See `docs/command_routines.md` for what is supported.
"""

import asyncio
import json
import math

import nova
from nova import api, run_program
from nova.actions import joint_ptp
from nova.cell import virtual_controller
from nova.cell.motion_group import MotionGroup
from nova.command_routines import (
    CommandRoutine,
    command_routine,
    move_circular,
    move_joint_ptp,
    move_linear,
    wait_for_io,
)

# The two robots stand side by side along the world y axis, 4.6 m apart.
ROBOTS = {"kuka-left": 000.0, "kuka-right": 1000.0}
SYNC_IO = "routine-sync-start"

START = [0.0, -math.pi / 2, math.pi / 2, 0.0, math.pi / 2, math.pi]
DOWN = [-math.pi, 0.0, 0.0]  # the flange points down
FINAL = {
    api.models.CommandRoutineRunState.COMPLETED,
    api.models.CommandRoutineRunState.FAILED,
    api.models.CommandRoutineRunState.STOPPED,
}


async def bus_io_service(ctx: nova.ProgramContext, gateway, cell: str) -> api.models.BusIOType:
    """The cell's bus IO service, adding the virtual MODBUS one if it has none."""
    try:
        return await gateway.bus_ios_api.get_bus_io_service(cell=cell)
    except api.ApiException:
        pass

    connected = asyncio.Event()

    async def on_status(message) -> None:
        state = json.loads(message.data)["state"]
        if state == api.models.BusIOsStateEnum.BUS_IOS_STATE_CONNECTED.value:
            connected.set()

    await ctx.nova.nats.subscribe(f"nova.v2.cells.{cell}.bus-ios.status", cb=on_status)
    service = api.models.BusIOModbusVirtual()
    await gateway.bus_ios_api.add_bus_io_service(cell=cell, bus_io_type=service)
    # A service that just reported itself connected still rejects the first requests.
    await asyncio.wait_for(connected.wait(), timeout=60)
    await asyncio.sleep(5)
    return service


async def declare_sync_input(ctx: nova.ProgramContext, gateway, cell: str) -> None:
    """Declare the sync input as a boolean on whichever bus the cell runs."""
    match await bus_io_service(ctx, gateway, cell):
        case api.models.BusIOProfinet() | api.models.BusIOProfinetVirtual():
            await gateway.bus_ios_api.add_profinet_io(
                cell=cell,
                io=SYNC_IO,
                profinet_io_data=api.models.ProfinetIOData(
                    description="synchronized routine start",
                    type=api.models.ProfinetIOTypeEnum.PROFINET_IO_TYPE_BOOL,
                    direction=api.models.ProfinetIODirection.PROFINET_IO_DIRECTION_OUTPUT,
                    byte_address=901,
                    bit_address=0,
                ),
            )
        case _:
            await gateway.bus_ios_api.add_modbus_io(
                cell=cell,
                io=SYNC_IO,
                modbus_io_data=api.models.ModbusIOData(
                    description="synchronized routine start",
                    address=1,
                    type=api.models.ModbusIOTypeEnum.MODBUS_IO_TYPE_BOOL,
                    byte_order=api.models.ModbusIOByteOrder.MODBUS_IO_BYTE_ORDER_ABCD,
                    area=api.models.ModbusIOArea.MODBUS_IO_AREA_COILS,
                ),
            )


async def set_sync(gateway, cell: str, value: bool) -> None:
    await gateway.bus_ios_api.set_bus_io_values(
        cell=cell, io_value=[api.models.IOBooleanValue(io=SYNC_IO, value=value)]
    )


async def wait_until_ready(mg: MotionGroup) -> api.models.MotionGroupDescription:
    """Wait until the motion group answers again after its virtual controller restarted."""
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
    """Place the robot's base at ``y`` on the world y axis.

    A new mounting restarts the virtual controller, so a mounting already in place is not set again
    and the call waits until the robot reports the new one.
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


def pose(x: float, y: float, z: float, tcp: str) -> api.models.InlinePose:
    """A world pose with the flange pointing down."""
    return api.models.InlinePose(
        pose=api.models.Pose(position=[x, y, z], orientation=DOWN),
        frame=api.models.WorldFrameReference(),
        tcp=tcp,
        kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
    )


async def synced_routine(mg: MotionGroup, tcp: str, base_y: float) -> CommandRoutine:
    """Wait for the sync input, then the same path relative to the robot's base at ``base_y``."""

    def at(x: float, y: float, z: float) -> api.models.InlinePose:
        return pose(x, base_y + y, z, tcp)

    return command_routine(
        f"synced-{mg.controller_id}",
        description="Waits for the bus input, then a line down and up and a circle.",
        motion_group=mg.id,
        motion_group_setup=await mg.get_setup(tcp),
        tcp=tcp,
        start_joint_position=START,
        commands=[
            wait_for_io(
                api.models.IOConditionExpression(
                    io=api.models.IOBooleanValue(io=SYNC_IO, value=True),
                    comparator=api.models.Comparator.COMPARATOR_EQUALS,
                    io_origin=api.models.IOOrigin.BUS_IO,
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
    id="command_routine_sync_two_robots",
    name="Two KUKAs start a routine on one bus IO",
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name=name, manufacturer=api.models.Manufacturer.KUKA, type="kuka-kr16_r2010_2"
            )
            for name in ROBOTS
        ],
        cleanup_controllers=False,
    ),
)
async def main(ctx: nova.ProgramContext):
    groups = {name: (await ctx.cell.controller(name))[0] for name in ROBOTS}
    for name, mg in groups.items():
        await mount(ctx, mg, ROBOTS[name])

    gateway = ctx.nova.api
    cell = ctx.cell.cell_id
    await declare_sync_input(ctx, gateway, cell)
    await set_sync(gateway, cell, False)

    tcps = {name: (await mg.tcp_names())[0] for name, mg in groups.items()}
    await asyncio.gather(
        *(mg.plan_and_execute([joint_ptp(tuple(START))], tcps[name]) for name, mg in groups.items())
    )

    routines = {
        name: await synced_routine(mg, tcps[name], ROBOTS[name]) for name, mg in groups.items()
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
        print("both runs wait for the bus input; setting it")
        await set_sync(gateway, cell, True)
        runs = await asyncio.gather(*runs)
    except asyncio.CancelledError:
        for mg, run in zip(groups.values(), runs):
            await CommandRoutine.stop(ctx.nova, mg, run)
        raise
    finally:
        await set_sync(gateway, cell, False)

    for name, run in zip(groups, runs):
        print(f"{name}: {run.state.value}" + (f" ({run.error.message})" if run.error else ""))
    ended = [run.ended_at for run in runs if run.ended_at is not None]
    if len(ended) == len(runs):
        print(f"end skew: {(max(ended) - min(ended)).total_seconds() * 1000:.0f} ms")


if __name__ == "__main__":
    run_program(main)
