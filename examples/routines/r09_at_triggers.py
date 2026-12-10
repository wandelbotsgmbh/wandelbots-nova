"""TEMPORARY: SDK version of routines example 09-at-triggers."""

from _routine import PRECONDITIONS, START, kuka, motion_context, pose, run

import nova
from nova import api, run_program
from nova.command_routines import (
    at_distance,
    at_path_fraction,
    at_time,
    command_routine,
    marker,
    move_cartesian_ptp,
    move_joint_ptp,
    move_linear,
    set_io,
    wait_for_time,
)

NEXT = api.models.AtReference.NEXT
PREVIOUS = api.models.AtReference.PREVIOUS


@nova.program(id="routine_09_at_triggers", name="Routine 09", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "at-triggers",
        description="Shows commands on the path (at triggers, ADR 017): OUT#1 on 30 mm before the pick is "
        "reached, a marker halfway down, a 0.5 s hold 0.2 s after the lift starts, OUT#1 off 50 mm "
        "into the lift.",
        commands=[
            move_cartesian_ptp(pose(1020, -250, 1447, tcp)),
            move_linear(pose(1020, -250, 1297, tcp)),
            set_io("OUT#1", True, at=at_distance(30, NEXT)),
            marker("halfway-down", at=at_path_fraction(0.5)),
            move_linear(pose(1020, -250, 1447, tcp)),
            wait_for_time(500, at=at_time(0.2, PREVIOUS)),
            set_io("OUT#1", False, at=at_distance(50, PREVIOUS)),
            move_joint_ptp(START),
        ],
        **await motion_context(mg, tcp),
    )
    await run(mg, tcp, routine, expect="COMPLETED")


if __name__ == "__main__":
    run_program(main)
