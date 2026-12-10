"""TEMPORARY: SDK version of routines example 13-io-only-bus (needs a bus IO service on the cell).

conveyor_ready is reset to false first and set to true by the script once the run waits on command 1.
"""

from _routine import PRECONDITIONS, bus_input, io_is, kuka, run

import nova
from nova import api, run_program
from nova.command_routines import command_routine, marker, set_io, wait_for_io

BUS = api.models.IOOrigin.BUS_IO


@nova.program(id="routine_13_io_only_bus", name="Routine 13", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "io-only-bus",
        description="Shows an I/O-only routine on bus IOs (needs a bus IO service on the cell): switches the "
        "bus output lamp, waits until conveyor_ready, marks the hand-over and switches the lamp off. "
        "Nothing is planned or moved.",
        motion_group_setup=None,
        commands=[
            set_io("lamp", True, io_origin=BUS),
            wait_for_io(io_is("conveyor_ready", origin=BUS), timeout_ms=30000),
            marker("handed-over"),
            set_io("lamp", False, io_origin=BUS),
        ],
    )
    await run(
        mg,
        tcp,
        routine,
        expect="COMPLETED",
        inputs=[bus_input("conveyor_ready", False)],
        release=[bus_input("conveyor_ready", True)],
        release_at=1,
    )


if __name__ == "__main__":
    run_program(main)
