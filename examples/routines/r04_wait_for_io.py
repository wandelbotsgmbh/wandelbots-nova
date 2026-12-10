"""TEMPORARY: SDK version of routines example 04-wait-for-io.

IN#1 is reset to false first and set to true by the script once the run waits on command 1.
"""

from _routine import PRECONDITIONS, START, controller_input, io_is, kuka, motion_context, pose, run

import nova
from nova import run_program
from nova.command_routines import (
    command_routine,
    move_cartesian_ptp,
    move_joint_ptp,
    move_linear,
    wait_for_io,
)


@nova.program(id="routine_04_wait_for_io", name="Routine 04", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "wait-for-io",
        description="Shows waiting for a controller input: the robot holds above the pick until IN#1 is true "
        "(at most 30 s, else the run FAILS).",
        commands=[
            move_cartesian_ptp(pose(1020, -250, 1447, tcp)),
            wait_for_io(io_is("IN#1"), timeout_ms=30000),
            move_linear(pose(1020, -250, 1297, tcp)),
            move_joint_ptp(START),
        ],
        **await motion_context(mg, tcp),
    )
    await run(
        mg,
        tcp,
        routine,
        expect="COMPLETED",
        inputs=[controller_input("IN#1", False)],
        release=[controller_input("IN#1", True)],
        release_at=1,
    )


if __name__ == "__main__":
    run_program(main)
