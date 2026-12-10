"""TEMPORARY: SDK version of routines example 02-set-io."""

from _routine import PRECONDITIONS, START, kuka, motion_context, pose, run

import nova
from nova import run_program
from nova.command_routines import (
    command_routine,
    move_cartesian_ptp,
    move_joint_ptp,
    move_linear,
    set_io,
)


@nova.program(id="routine_02_set_io", name="Routine 02", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "set-io",
        description="Shows who writes an output: OUT#1 before the first and after the last motion is written "
        "by the service while the robot stands; OUT#2 between two motions travels with the trajectory "
        "and the controller writes it as the robot passes.",
        commands=[
            set_io("OUT#1", True),
            move_cartesian_ptp(pose(1020, -250, 1447, tcp)),
            set_io("OUT#2", True),
            move_linear(pose(1020, -250, 1297, tcp)),
            move_linear(pose(1020, -250, 1447, tcp)),
            move_joint_ptp(START),
            set_io("OUT#1", False),
        ],
        **await motion_context(mg, tcp),
    )
    await run(mg, tcp, routine, expect="COMPLETED")


if __name__ == "__main__":
    run_program(main)
