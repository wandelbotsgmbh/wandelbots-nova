"""TEMPORARY: SDK version of routines example 05-wait-for-io-expression.

IN#1 and IN#4 are reset to false first; IN#1 is set to true by the script once the run waits on
command 1.
"""

from _routine import PRECONDITIONS, START, controller_input, io_is, kuka, motion_context, pose, run

import nova
from nova import api, run_program
from nova.command_routines import command_routine, move_cartesian_ptp, move_joint_ptp, wait_for_io


@nova.program(
    id="routine_05_wait_for_io_expression", name="Routine 05", preconditions=PRECONDITIONS
)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    condition = api.models.IOAllOfExpression(
        operands=[io_is("IN#1"), api.models.IONotExpression(operand=io_is("IN#4"))]
    )
    routine = command_routine(
        "wait-for-io-expression",
        description="Shows a compound IO condition: the robot holds until IN#1 is true and IN#4 is not "
        "(all_of with a not).",
        commands=[
            move_cartesian_ptp(pose(1020, -250, 1447, tcp)),
            wait_for_io(condition, timeout_ms=30000),
            move_joint_ptp(START),
        ],
        **await motion_context(mg, tcp),
    )
    await run(
        mg,
        tcp,
        routine,
        expect="COMPLETED",
        inputs=[controller_input("IN#1", False), controller_input("IN#4", False)],
        release=[controller_input("IN#1", True)],
        release_at=1,
    )


if __name__ == "__main__":
    run_program(main)
