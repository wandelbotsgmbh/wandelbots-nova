"""TEMPORARY: SDK version of routines example e09-multiple-tcps."""

from _routine import PRECONDITIONS, kuka, motion_context, pose, run

import nova
from nova import run_program
from nova.command_routines import command_routine, move_cartesian_ptp


@nova.program(id="routine_e09_multiple_tcps", name="Routine e09", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "multiple-tcps",
        description=f"Refused with 501: the target was taught with the TCP Gripper, the routine's tcp names "
        f"{tcp}; a routine with more than one TCP is not implemented yet.",
        commands=[move_cartesian_ptp(pose(1020, -250, 1447, "Gripper"))],
        **await motion_context(mg, tcp),
    )
    await run(mg, tcp, routine, expect="a routine with more than one TCP is not implemented yet")


if __name__ == "__main__":
    run_program(main)
