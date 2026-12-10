"""TEMPORARY: SDK version of routines example e07-direction-constrained."""

from _routine import PRECONDITIONS, kuka, motion_context, pose, run

import nova
from nova import api, run_program
from nova.command_routines import command_routine, motion


@nova.program(
    id="routine_e07_direction_constrained", name="Routine e07", preconditions=PRECONDITIONS
)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    path = api.models.PathTypeDirectionConstrainedCartesianPTP(
        constraint=api.models.DirectionConstraint(world=[0, 0, -1], tcp=[0, 0, 1], tolerance=5.0)
    )
    routine = command_routine(
        "direction-constrained",
        description="Refused with 501: direction-constrained path types are not implemented yet.",
        commands=[motion(pose(1020, -250, 1447, tcp), path)],
        **await motion_context(mg, tcp),
    )
    await run(
        mg, tcp, routine, expect="PathDirectionConstrainedCartesianPTP is not implemented yet"
    )


if __name__ == "__main__":
    run_program(main)
