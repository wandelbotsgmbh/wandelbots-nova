"""TEMPORARY: SDK version of routines example 10-pause-on-io.

IN#2 and IN#4 are reset to false first. To see a pause, set one of them to true while the robot
moves (e.g. in the NOVA UI) and back to false.
"""

from _routine import PRECONDITIONS, START, controller_input, io_is, kuka, motion_context, pose, run

import nova
from nova import run_program
from nova.command_routines import (
    at_path_fraction,
    command_routine,
    move_cartesian_ptp,
    move_joint_ptp,
    move_linear,
    pause_on_io,
)


@nova.program(id="routine_10_pause_on_io", name="Routine 10", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "pause-on-io",
        description="Shows pause_on_io (ADR 026): a light curtain on IN#2 armed from the start and a second "
        "monitor on IN#4 armed halfway down to the pick; the robot pauses on its path while one is "
        "true and continues when it is false again.",
        commands=[
            pause_on_io(io_is("IN#2")),
            move_cartesian_ptp(pose(1020, -250, 1447, tcp)),
            move_linear(pose(1020, -250, 1297, tcp)),
            pause_on_io(io_is("IN#4"), at=at_path_fraction(0.5)),
            move_linear(pose(1020, -250, 1447, tcp)),
            move_joint_ptp(START),
        ],
        **await motion_context(mg, tcp),
    )
    await run(
        mg,
        tcp,
        routine,
        expect="COMPLETED",
        inputs=[controller_input("IN#2", False), controller_input("IN#4", False)],
    )


if __name__ == "__main__":
    run_program(main)
