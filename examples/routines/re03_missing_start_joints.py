"""TEMPORARY: SDK version of routines example e03-missing-start-joints."""

from _routine import PRECONDITIONS, kuka, motion_context, pose, run

import nova
from nova import run_program
from nova.command_routines import command_routine, move_cartesian_ptp


@nova.program(
    id="routine_e03_missing_start_joints", name="Routine e03", preconditions=PRECONDITIONS
)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    context = await motion_context(mg, tcp)
    context["start_joint_position"] = None
    routine = command_routine(
        "missing-start-joints",
        description="Refused with 422: a motion routine needs start_joint_position.",
        commands=[move_cartesian_ptp(pose(1020, -250, 1447, tcp))],
        **context,
    )
    await run(mg, tcp, routine, expect="has no start_joint_position")


if __name__ == "__main__":
    run_program(main)
