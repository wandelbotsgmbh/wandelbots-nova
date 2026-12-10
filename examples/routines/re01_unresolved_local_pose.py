"""TEMPORARY: SDK version of routines example e01-unresolved-local-pose."""

from _routine import PRECONDITIONS, kuka, motion_context, pose, run

import nova
from nova import run_program
from nova.command_routines import command_routine, local_pose, move_cartesian_ptp, move_linear


@nova.program(
    id="routine_e01_unresolved_local_pose", name="Routine e01", preconditions=PRECONDITIONS
)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "unresolved-local-pose",
        description="Refused with 422: command 1 still refers to the dataset pose pick; resolve the routine first.",
        commands=[move_cartesian_ptp(pose(1020, -250, 1447, tcp)), move_linear(local_pose("pick"))],
        **await motion_context(mg, tcp),
    )
    await run(
        mg, tcp, routine, expect="Command 1 (motion_command): target is the local pose 'pick'"
    )


if __name__ == "__main__":
    run_program(main)
