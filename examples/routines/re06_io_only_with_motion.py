"""TEMPORARY: SDK version of routines example e06-io-only-with-motion."""

from _routine import PRECONDITIONS, START, kuka, run

import nova
from nova import run_program
from nova.command_routines import command_routine, move_joint_ptp


@nova.program(id="routine_e06_io_only_with_motion", name="Routine e06", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "io-only-with-motion",
        description="Refused with 422: without a motion group setup the routine cannot move.",
        motion_group_setup=None,
        commands=[move_joint_ptp(START)],
    )
    await run(
        mg, tcp, routine, expect="an I/O-only routine, without a motion group setup, cannot move"
    )


if __name__ == "__main__":
    run_program(main)
