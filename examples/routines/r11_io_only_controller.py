"""TEMPORARY: SDK version of routines example 11-io-only-controller.

IN#1 is reset to false first and set to true by the script once the run waits on command 1.
"""

from _routine import PRECONDITIONS, controller_input, io_is, kuka, run

import nova
from nova import run_program
from nova.command_routines import command_routine, set_io, wait_for_io


@nova.program(id="routine_11_io_only_controller", name="Routine 11", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "io-only-controller",
        description="Shows an I/O-only routine on controller IOs, run with the request's controller "
        "kuka-kr16-r2010: switches OUT#1, waits until IN#1 is true, switches OUT#1 off. Nothing is "
        "planned or moved.",
        motion_group_setup=None,
        commands=[
            set_io("OUT#1", True),
            wait_for_io(io_is("IN#1"), timeout_ms=30000),
            set_io("OUT#1", False),
        ],
    )
    await run(
        mg,
        tcp,
        routine,
        expect="COMPLETED",
        inputs=[controller_input("IN#1", False)],
        release=[controller_input("IN#1", True)],
        release_at=1,
    )


if __name__ == "__main__":
    run_program(main)
