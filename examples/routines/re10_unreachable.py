"""TEMPORARY: SDK version of routines example e10-unreachable."""

from _routine import PRECONDITIONS, kuka, motion_context, pose, run

import nova
from nova import run_program
from nova.command_routines import command_routine, move_cartesian_ptp, move_linear


@nova.program(id="routine_e10_unreachable", name="Routine e10", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "unreachable",
        description="Refused with 422 by the planner: command 1 lies 5 m away, out of the robot's workspace.",
        commands=[
            move_cartesian_ptp(pose(1020, -250, 1447, tcp)),
            move_linear(pose(5000, 0, 1447, tcp)),
        ],
        **await motion_context(mg, tcp),
    )
    await run(mg, tcp, routine, expect="Command 1 (motion_command) cannot be planned")


if __name__ == "__main__":
    run_program(main)
