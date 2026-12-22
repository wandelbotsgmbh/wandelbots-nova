"""
Palletizing: stack parts from a fixed pick station onto a pallet, layer by layer.

The slot grid is defined once in pallet coordinates. The pallet itself is a dataset frame
sitting on the "table" frame, so `frames["pallet"].as_world()` gives the transform that
turns every slot into a world pose with a single `@`.

Because the pallet is only dropped roughly into place, its frame is replaced at runtime with
what a camera measured. `set_frame()` rebinds it in the in-memory dataset and every slot -
and anything else taught on the pallet - follows. The grid never changes.

The whole job is one command routine: NOVA plans every move, gripper switch and wait of all
slots at once, and the robot runs it without stopping to plan.
"""

import numpy as np

import nova
from nova import api, run_program
from nova import datasets as ds
from nova.cell import virtual_controller
from nova.command_routines import (
    command_routine,
    move_cartesian_ptp,
    move_joint_ptp,
    move_linear,
    set_io,
    wait_for_time,
    with_settings,
)
from nova.types import Pose

COLS, ROWS, LAYERS = 4, 3, 2
PITCH_X, PITCH_Y, LAYER_H = 150.0, 120.0, 200.0
APPROACH = 100.0

# Parts are gripped from above, so the tool points down the pallet's -Z axis.
GRIP = Pose((0, 0, 0, np.pi, 0, 0))
RETREAT = Pose((0, 0, -APPROACH, 0, 0, 0))

# The gripper: closed while this output is True. It takes this long to close or open; a cell
# with a gripper feedback input waits for that instead, with `wait_for_io(..., timeout_ms=...)`.
GRIPPER_IO = "OUT#2"
GRIPPER_MS = 200


def at(pose: Pose, tcp: str) -> api.models.InlinePose:
    """A routine target: ``pose`` in the world frame, reached with ``tcp``."""
    return api.models.InlinePose(
        pose=pose.to_api_model(),
        frame=api.models.WorldFrameReference(),
        tcp=tcp,
        kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
    )


def speed(tcp_velocity: float) -> api.models.MotionSettings:
    """Motion settings that limit the TCP velocity, in mm/s."""
    return api.models.MotionSettings(
        limits_override=api.models.LimitsOverride(tcp_velocity_limit=tcp_velocity)
    )


def pallet_grid() -> list[Pose]:
    """Every slot in pallet coordinates, in the order the pallet gets filled."""
    return [
        Pose((col * PITCH_X, row * PITCH_Y, layer * LAYER_H, 0, 0, 0)) @ GRIP
        for layer in range(LAYERS)
        for row in range(ROWS)
        for col in range(COLS)
    ]


def measure_pallet(taught: Pose) -> Pose:
    """Stand-in for a camera: the pallet landed 12 mm off and rotated by 1.5 degrees."""
    return taught @ Pose((12, -5, 0, 0, 0, np.radians(1.5)))


def rebind_pallet_frame(dataset: ds.Dataset) -> Pose:
    """Replace the taught pallet frame with the measured one and return its world transform."""
    taught = dataset.frames["pallet"]
    before = taught.as_world()

    dataset.set_frame("pallet", measure_pallet(taught.pose), reference_frame=taught.reference_frame)
    after = dataset.frames["pallet"].as_world()

    print(f"pallet as taught:   {before}")
    print(f"pallet as measured: {after}")
    return after


@nova.program(
    id="palletizing",
    name="Palletizing",
    # viewer=nova.viewers.Rerun(),  # add this line for a 3D visualization
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name="kuka-kr16-r2010",
                manufacturer=api.models.Manufacturer.KUKA,
                type="kuka-kr16_r2010_2",
            )
        ],
        dataset=ds.local_dataset("palletizing_dataset.json"),
        cleanup_controllers=False,
    ),
)
async def palletize(ctx: nova.ProgramContext):
    """Pick from the "pick" pose and fill the pallet grid, slot by slot."""
    assert ctx.dataset is not None, "This program requires the palletizing dataset."

    controller = await ctx.cell.controller("kuka-kr16-r2010")
    motion_group = controller[0]
    tcp = (await motion_group.tcp_names())[0]
    home = list(await motion_group.joints())
    fast = speed(500)
    slow = speed(80)

    pick = ctx.dataset.poses["pick"].as_world()
    pallet = rebind_pallet_frame(ctx.dataset)
    slots = [pallet @ slot for slot in pallet_grid()]

    # Fast moves use the routine's default settings; `with_settings` slows down the moves of a
    # pick and of a place, and leaves the gripper's commands in between as they are. The
    # gripper switches where the robot stands, between two moves.
    commands: list[api.models.Command] = [set_io(GRIPPER_IO, False), move_joint_ptp(home)]
    for place in slots:
        above = place @ RETREAT
        commands += [
            move_cartesian_ptp(at(pick @ RETREAT, tcp)),
            *with_settings(
                slow,
                [
                    move_linear(at(pick, tcp)),
                    set_io(GRIPPER_IO, True),
                    wait_for_time(GRIPPER_MS),
                    move_linear(at(pick @ RETREAT, tcp)),
                ],
            ),
            move_cartesian_ptp(at(above, tcp)),
            *with_settings(
                slow,
                [
                    move_linear(at(place, tcp)),
                    set_io(GRIPPER_IO, False),
                    wait_for_time(GRIPPER_MS),
                    move_linear(at(above, tcp)),
                ],
            ),
        ]
    commands.append(move_joint_ptp(home))

    routine = command_routine(
        "palletize",
        motion_group=motion_group.id,
        tcp=tcp,
        motion_group_setup=await motion_group.get_setup(tcp),
        start_joint_position=home,
        default_motion_settings=fast,
        commands=commands,
    )

    print(f"Palletizing {len(slots)} slots ({COLS}x{ROWS} per layer, {LAYERS} layers)")
    await controller.execute_routine(routine)
    print("Pallet complete")


if __name__ == "__main__":
    run_program(palletize)
