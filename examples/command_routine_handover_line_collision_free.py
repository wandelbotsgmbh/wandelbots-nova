"""Four KUKAs in a line hand a workpiece over from left to right, planned collision-free.

`command_routine_handover_line.py` with collision-free motions: every robot plans its routine with
a collision model of the cell, the bases of the other three robots, and moves between its start and
the handover points along paths the planner generates around them. Only the last 200 mm into a
handover and out of it are straight lines, which the planner checks against the same model.

The line along the world y axis: `kuka-left`, the two arms of `kuka-pair` (`0@kuka-pair`,
`1@kuka-pair`) in the middle and `kuka-right`, 1 m apart. The workpiece goes

1. `kuka-left` -> `0@kuka-pair`: both start together and meet in the middle between their bases,
2. `0@kuka-pair` -> `1@kuka-pair`: the receiver starts once the giver is in the middle,
3. `1@kuka-pair` -> `kuka-right`: the same.

At a handover the giver holds the workpiece with its tool facing up, the receiver comes from above
with its tool facing down. Each robot runs one CommandRoutine; they coordinate over bus IOs, which
belong to the cell and so connect robots of different controllers:

- `handover-start`: set by the program once all four runs wait for it,
- `handover-<n>-ready`: the giver of handover n is in the middle,
- `handover-<n>-taken`: the receiver of handover n holds the workpiece; the giver lets go and leaves.

The bus IOs are declared on the cell's bus IO service; a cell without one gets NOVA's virtual MODBUS
one. See `docs/command_routines.md` for what is supported.

The collision model only knows where the robots stand, not where their arms are while they move:
two arms are kept apart by the handshake (a receiver only comes in once the giver is in the
middle), not by the planner.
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
    generated_motion,
    joint_position,
    move_linear,
    set_io,
    wait_for_io,
)

PAIR = "kuka-pair"
MODEL = "KUKA_KR16_R2010_2"
# The robots from left to right: motion group -> base on the world y axis.
LINE = {"0@kuka-left": -1000.0, f"0@{PAIR}": 0.0, f"1@{PAIR}": 1000.0, "0@kuka-right": 2000.0}
ROBOTS = list(LINE)

START_IO = "handover-start"
HANDOVERS = 3

START = [0.0, -math.pi / 2, math.pi / 2, 0.0, math.pi / 2, math.pi]
UP = [0.0, 0.0, 0.0]  # the tool points up
DOWN = [-math.pi, 0.0, 0.0]  # the tool points down
HANDOVER_X = 1000.0  # in front of the line
GIVE_Z = 1000.0  # the giver's flange, facing up
TAKE_Z = 1150.0  # the receiver's flange, facing down, 150 mm above
APPROACH = 200.0  # how far both come in straight
WAIT_MS = 120000
# Each robot's base and lower arm, as the others see it: a box around the base, 0.7 m wide, 0.9 m high.
BASE_SIZE = (700.0, 700.0, 900.0)
FINAL = {
    api.models.CommandRoutineRunState.COMPLETED,
    api.models.CommandRoutineRunState.FAILED,
    api.models.CommandRoutineRunState.STOPPED,
}


def ready(n: int) -> str:
    return f"handover-{n}-ready"


def taken(n: int) -> str:
    return f"handover-{n}-taken"


def middle(n: int) -> float:
    """The y of handover n (1-based): halfway between the giver's and the receiver's base."""
    return (LINE[ROBOTS[n - 1]] + LINE[ROBOTS[n]]) / 2


# --- Cell setup ------------------------------------------------------------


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


async def declare_bus_ios(ctx: nova.ProgramContext, gateway, cell: str) -> list[str]:
    """Declare every handshake IO as a boolean on whichever bus the cell runs."""
    ios = [START_IO] + [io for n in range(1, HANDOVERS + 1) for io in (ready(n), taken(n))]
    service = await bus_io_service(ctx, gateway, cell)
    for offset, io in enumerate(ios):
        match service:
            case api.models.BusIOProfinet() | api.models.BusIOProfinetVirtual():
                await gateway.bus_ios_api.add_profinet_io(
                    cell=cell,
                    io=io,
                    profinet_io_data=api.models.ProfinetIOData(
                        description="workpiece handover",
                        type=api.models.ProfinetIOTypeEnum.PROFINET_IO_TYPE_BOOL,
                        direction=api.models.ProfinetIODirection.PROFINET_IO_DIRECTION_OUTPUT,
                        byte_address=910,
                        bit_address=offset,
                    ),
                )
            case _:
                await gateway.bus_ios_api.add_modbus_io(
                    cell=cell,
                    io=io,
                    modbus_io_data=api.models.ModbusIOData(
                        description="workpiece handover",
                        address=10 + offset,
                        type=api.models.ModbusIOTypeEnum.MODBUS_IO_TYPE_BOOL,
                        byte_order=api.models.ModbusIOByteOrder.MODBUS_IO_BYTE_ORDER_ABCD,
                        area=api.models.ModbusIOArea.MODBUS_IO_AREA_COILS,
                    ),
                )
    return ios


async def set_bus(gateway, cell: str, ios: list[str], value: bool) -> None:
    await gateway.bus_ios_api.set_bus_io_values(
        cell=cell, io_value=[api.models.IOBooleanValue(io=io, value=value) for io in ios]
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


async def ensure_second_arm(ctx: nova.ProgramContext, pair: Controller) -> None:
    """Add the second arm to the pair's virtual controller unless it has it already."""
    vc = ctx.nova.api.virtual_controller_api
    cell = ctx.cell.cell_id

    async def motion_groups() -> set[str]:
        return {g.motion_group for g in await vc.get_motion_groups(cell=cell, controller=pair.id)}

    wanted = {f"0@{PAIR}", f"1@{PAIR}"}
    if wanted <= await motion_groups():
        return
    await vc.add_virtual_controller_motion_group(
        cell=cell,
        controller=pair.id,
        add_virtual_controller_motion_group_request=api.models.MotionGroupFromType(
            motion_group="1",  # the number; NOVA names it 1@<controller>
            motion_group_model=MODEL,
            initial_joint_position=json.dumps(START),
        ),
    )
    # The virtual controller restarts to apply the new motion group and answers before it is back.
    async with asyncio.timeout(120):
        while not wanted <= await motion_groups():
            await asyncio.sleep(2)
    for name in sorted(wanted):
        await wait_until_ready(pair.motion_group(name))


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


# --- Routines --------------------------------------------------------------


def pose(y: float, z: float, orientation: list[float], tcp: str) -> api.models.InlinePose:
    """A world pose in front of the line."""
    return api.models.InlinePose(
        pose=api.models.Pose(position=[HANDOVER_X, y, z], orientation=orientation),
        frame=api.models.WorldFrameReference(),
        tcp=tcp,
        kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
    )


def bus_is_true(io: str) -> api.models.IOConditionExpression:
    return api.models.IOConditionExpression(
        io=api.models.IOBooleanValue(io=io, value=True),
        comparator=api.models.Comparator.COMPARATOR_EQUALS,
        io_origin=api.models.IOOrigin.BUS_IO,
    )


def set_bus_io(io: str) -> api.models.SetIOCommand:
    return set_io(io, True, io_origin=api.models.IOOrigin.BUS_IO)


def collision_free(
    target: api.models.InlinePose | api.models.JointPositionReference,
) -> api.models.GeneratedPathMotionCommand:
    """A motion to ``target`` along a path the planner generates around the cell's colliders."""
    return generated_motion(
        target, api.models.MotionGenerator(algorithm=api.models.RRTConnectAlgorithm())
    )


def approach(target: api.models.InlinePose) -> api.models.GeneratedPathMotionCommand:
    """Collision-free to ``target``; the planner also picks the arm configuration (tool up or down)."""
    return collision_free(target)


def other_robots(name: str) -> dict[str, api.models.Collider]:
    """The bases of every robot of the line but ``name``, in world coordinates."""
    size_x, size_y, size_z = BASE_SIZE
    return {
        f"base-{other.replace('@', '-')}": api.models.Collider(
            shape=api.models.Box(
                size_x=size_x,
                size_y=size_y,
                size_z=size_z,
                shape_type="box",
                box_type=api.models.BoxType.FULL,
            ),
            pose=api.models.Pose(position=[0.0, y, size_z / 2], orientation=[0.0, 0.0, 0.0]),
        )
        for other, y in LINE.items()
        if other != name
    }


async def setup_with_cell(mg: MotionGroup, tcp: str) -> api.models.MotionGroupSetup:
    """The motion group's setup, its safety collision setup extended by the other robots' bases."""
    setup = await mg.get_setup(tcp)
    setups = dict(setup.collision_setups or {})
    safety = setups.get("safety", api.models.CollisionSetup())
    setups["safety"] = safety.model_copy(
        update={"colliders": {**(safety.colliders or {}), **other_robots(mg.id)}}
    )
    return setup.model_copy(update={"collision_setups": setups})


def give(n: int, tcp: str) -> list[api.models.Command]:
    """Bring the workpiece to handover n from below, tool up; let go once the receiver holds it."""
    below = pose(middle(n), GIVE_Z - APPROACH, UP, tcp)
    return [
        approach(below),
        move_linear(pose(middle(n), GIVE_Z, UP, tcp)),
        set_bus_io(ready(n)),
        wait_for_io(bus_is_true(taken(n)), timeout_ms=WAIT_MS),
        move_linear(below),
    ]


def take(n: int, tcp: str) -> list[api.models.Command]:
    """Come to handover n from above, tool down, take the workpiece and leave upwards."""
    above = pose(middle(n), TAKE_Z + APPROACH, DOWN, tcp)
    return [
        approach(above),
        move_linear(pose(middle(n), TAKE_Z, DOWN, tcp)),
        wait_for_io(bus_is_true(ready(n)), timeout_ms=WAIT_MS),
        set_bus_io(taken(n)),
        move_linear(above),
    ]


def commands_of(index: int, tcp: str) -> list[api.models.Command]:
    """The commands of the robot at ``index`` in the line (0 = leftmost)."""
    receives, gives = index, index + 1  # the handovers it takes part in, 1-based
    commands: list[api.models.Command]
    if receives == 0:
        # The first giver starts with the first receiver, on the program's start signal.
        commands = [wait_for_io(bus_is_true(START_IO), timeout_ms=WAIT_MS)]
    elif receives == 1:
        commands = [wait_for_io(bus_is_true(START_IO), timeout_ms=WAIT_MS), *take(1, tcp)]
    else:
        # A later receiver starts moving only once its giver is in the middle.
        commands = [wait_for_io(bus_is_true(ready(receives)), timeout_ms=WAIT_MS)]
        commands += take(receives, tcp)
    if gives <= HANDOVERS:
        commands += give(gives, tcp)
    return [*commands, collision_free(joint_position(START))]


async def handover_routine(mg: MotionGroup, index: int) -> CommandRoutine:
    tcp = (await mg.tcp_names())[0]
    return command_routine(
        f"handover-{mg.id.replace('@', '-')}",
        description=f"Robot {index} of the handover line.",
        motion_group=mg.id,
        motion_group_setup=await setup_with_cell(mg, tcp),
        tcp=tcp,
        start_joint_position=START,
        commands=commands_of(index, tcp),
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


# --- Program ---------------------------------------------------------------


@nova.program(
    id="command_routine_handover_line_collision_free",
    name="Four KUKAs hand a workpiece along a line, collision-free",
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name=name, manufacturer=api.models.Manufacturer.KUKA, type="kuka-kr16_r2010_2"
            )
            for name in ("kuka-left", PAIR, "kuka-right")
        ],
        cleanup_controllers=False,
    ),
)
async def main(ctx: nova.ProgramContext):
    await ensure_second_arm(ctx, await ctx.cell.controller(PAIR))
    groups: dict[str, MotionGroup] = {}
    for name in ROBOTS:
        controller = await ctx.cell.controller(name.split("@", 1)[1])
        groups[name] = controller.motion_group(name)
    for name, mg in groups.items():
        await mount(ctx, mg, LINE[name])
    # Mounting one arm of the pair restarts both: wait for every robot again.
    for mg in groups.values():
        await wait_until_ready(mg)

    gateway = ctx.nova.api
    cell = ctx.cell.cell_id
    ios = await declare_bus_ios(ctx, gateway, cell)
    await set_bus(gateway, cell, ios, False)

    tcps = {name: (await mg.tcp_names())[0] for name, mg in groups.items()}
    await asyncio.gather(
        *(mg.plan_and_execute([joint_ptp(tuple(START))], tcps[name]) for name, mg in groups.items())
    )

    routines = [await handover_routine(mg, index) for index, mg in enumerate(groups.values())]
    plans = await asyncio.gather(
        *(routine.plan(ctx.nova, mg) for routine, mg in zip(routines, groups.values()))
    )
    runs = list(
        await asyncio.gather(
            *(
                routine.start_run(ctx.nova, mg, plan)
                for routine, mg, plan in zip(routines, groups.values(), plans)
            )
        )
    )
    for name, run in zip(groups, runs):
        print(f"{name}: run {run.run} started, {run.state.value}")

    try:
        # Every run waits on its first command, a wait_for_io, before the start signal is set.
        waiting = {api.models.CommandRoutineRunState.RUNNING}
        await asyncio.gather(
            *(follow(ctx, mg, run, until=waiting) for mg, run in zip(groups.values(), runs))
        )
        print(f"all runs wait; setting {START_IO}")
        await set_bus(gateway, cell, [START_IO], True)
        runs = await asyncio.gather(*runs)
    except asyncio.CancelledError:
        for mg, run in zip(groups.values(), runs):
            await CommandRoutine.stop(ctx.nova, mg, run)
        raise
    finally:
        await set_bus(gateway, cell, ios, False)

    for name, run in zip(groups, runs):
        print(f"{name}: {run.state.value}" + (f" ({run.error.message})" if run.error else ""))


if __name__ == "__main__":
    run_program(main)
