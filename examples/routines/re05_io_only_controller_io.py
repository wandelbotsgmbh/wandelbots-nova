"""TEMPORARY: SDK version of routines example e05-io-only-controller-io.

The example plans without the request's `controller`. `CommandRoutine.plan` always sends the
controller of the motion group it gets, so this script asks NOVA directly, without one.
"""

from _routine import PRECONDITIONS, _verdict, kuka

import nova
from nova import api, run_program
from nova.command_routines import command_routine, set_io
from nova.command_routines.command_routines import _PlanCommandRoutineRequest
from nova.command_routines.exceptions import error_from_api_exception

EXPECT = "names no controller, so it can only use BUS_IO"


@nova.program(
    id="routine_e05_io_only_controller_io", name="Routine e05", preconditions=PRECONDITIONS
)
async def main(ctx: nova.ProgramContext):
    mg, _ = await kuka(ctx)
    routine = command_routine(
        "io-only-controller-io",
        description="Refused with 422 when run without the request's controller: an I/O-only routine names "
        "no controller, so it can only use BUS_IO. 11-io-only-controller shows the same with a controller.",
        motion_group_setup=None,
        commands=[set_io("OUT#1", True)],
    )
    print(f"\n=== {routine.command_routine}: {routine.description}")
    print(f"    expected: {EXPECT}")
    try:
        await mg.api_client.command_routines_api.plan_command_routine(
            cell=mg.cell,
            plan_command_routine_request=_PlanCommandRoutineRequest(command_routine=routine),
        )
    except api.ApiException as exc:
        error = error_from_api_exception(exc)
        print(f"  refused ({type(error).__name__}): {error}")
        _verdict(EXPECT in str(error))
        return
    print("  planned")
    _verdict(False)


if __name__ == "__main__":
    run_program(main)
