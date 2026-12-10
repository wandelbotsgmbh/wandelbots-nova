"""TEMPORARY: SDK version of routines example 01-motion-types."""

from _routine import PRECONDITIONS, START, kuka, motion_context, pose, run

import nova
from nova import run_program
from nova.command_routines import (
    command_routine,
    move_cartesian_ptp,
    move_circular,
    move_joint_ptp,
    move_linear,
)


@nova.program(id="routine_01_motion_types", name="Routine 01", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "motion-types",
        description="Shows every explicit path type: joint PTP, cartesian PTP, line and circle, back to the start joints.",
        commands=[
            move_cartesian_ptp(pose(1020, -250, 1447, tcp)),
            move_linear(pose(1020, -250, 1297, tcp)),
            move_linear(pose(1020, -250, 1447, tcp)),
            move_circular(pose(1020, 250, 1447, tcp), via_pose=pose(1100, 0, 1447, tcp)),
            move_joint_ptp(START),
        ],
        **await motion_context(mg, tcp),
    )
    await run(mg, tcp, routine, expect="COMPLETED")


if __name__ == "__main__":
    run_program(main)
