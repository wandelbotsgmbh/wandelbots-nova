"""TEMPORARY: SDK version of routines example e04-io-only-with-motion-group."""

from _routine import PRECONDITIONS, kuka, run

import nova
from nova import api, run_program
from nova.command_routines import command_routine, set_io


@nova.program(
    id="routine_e04_io_only_with_motion_group", name="Routine e04", preconditions=PRECONDITIONS
)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "io-only-with-motion-group",
        description="Refused with 422: an I/O-only routine must not have a motion_group (nor tcp, "
        "start_joint_position).",
        motion_group=mg.id,
        motion_group_setup=None,
        commands=[set_io("lamp", True, io_origin=api.models.IOOrigin.BUS_IO)],
    )
    await run(mg, tcp, routine, expect="must not have a motion_group")


if __name__ == "__main__":
    run_program(main)
