"""TEMPORARY: SDK version of routines example e11-wait-for-io-timeout."""

from _routine import PRECONDITIONS, START, controller_input, io_is, kuka, motion_context, pose, run

import nova
from nova import run_program
from nova.command_routines import command_routine, move_cartesian_ptp, move_joint_ptp, wait_for_io


@nova.program(id="routine_e11_wait_for_io_timeout", name="Routine e11", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "wait-for-io-timeout",
        description="Accepted (201), then FAILED after 2 s: IN#3 does not become true; the error names command 1.",
        commands=[
            move_cartesian_ptp(pose(1020, -250, 1447, tcp)),
            wait_for_io(io_is("IN#3"), timeout_ms=2000),
            move_joint_ptp(START),
        ],
        **await motion_context(mg, tcp),
    )
    await run(mg, tcp, routine, expect="FAILED", inputs=[controller_input("IN#3", False)])


if __name__ == "__main__":
    run_program(main)
