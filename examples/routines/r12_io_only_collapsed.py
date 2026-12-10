"""TEMPORARY: SDK version of routines example 12-io-only-collapsed."""

from _routine import PRECONDITIONS, controller_input, io_is, kuka, run

import nova
from nova import api, run_program
from nova.command_routines import (
    at_path_fraction,
    at_time,
    command_routine,
    marker,
    pause_on_io,
    set_io,
)

PREVIOUS = api.models.AtReference.PREVIOUS


@nova.program(id="routine_12_io_only_collapsed", name="Routine 12", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "io-only-collapsed",
        description="Shows how an I/O-only routine treats path commands (spec 8.2, ADR 027): every at "
        "trigger collapses to the start and the commands run in order; a pause_on_io on IN#2 arms but "
        "pauses nothing. Run on kuka-kr16-r2010's controller IOs.",
        motion_group_setup=None,
        commands=[
            set_io("OUT#1", True),
            pause_on_io(io_is("IN#2")),
            set_io("IN#2", False, at=at_time(0.1, PREVIOUS)),
            marker("halfway", at=at_path_fraction(0.5)),
            set_io("OUT#1", False, at=at_time(0.5, PREVIOUS)),
        ],
    )
    await run(mg, tcp, routine, expect="COMPLETED", inputs=[controller_input("IN#2", False)])


if __name__ == "__main__":
    run_program(main)
