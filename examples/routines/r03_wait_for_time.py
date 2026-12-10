"""TEMPORARY: SDK version of routines example 03-wait-for-time."""

from _routine import PRECONDITIONS, START, kuka, motion_context, pose, run

import nova
from nova import run_program
from nova.command_routines import command_routine, move_cartesian_ptp, move_joint_ptp, wait_for_time


@nova.program(id="routine_03_wait_for_time", name="Routine 03", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "wait-for-time",
        description="Shows a timed hold: the robot stands above the pick for 1.5 s; the run stays RUNNING "
        "with current_command_index on the wait.",
        commands=[
            move_cartesian_ptp(pose(1020, -250, 1447, tcp)),
            wait_for_time(1500),
            move_joint_ptp(START),
        ],
        **await motion_context(mg, tcp),
    )
    await run(mg, tcp, routine, expect="COMPLETED")


if __name__ == "__main__":
    run_program(main)
