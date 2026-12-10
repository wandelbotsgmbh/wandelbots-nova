"""
Run a CommandRoutine stored in a Dataset on a virtual KUKA KR16.

The program's preconditions fetch the Dataset `default` from the NOVA instance. NOVA resolves its
routine `pick-and-place`: the routine's references to the dataset's poses and frames become inline
poses in the world frame, so it runs without the dataset. The controller lets NOVA plan and run the
whole routine with its own context. The program runs it twice: with `execute_routine`, which
returns once the run has completed, and with `start_routine`, which returns once NOVA has accepted
the run and gives a run to await.

See `docs/command_routines.md` for what is supported.
"""

import nova
from nova import api, run_program
from nova import datasets as ds
from nova.cell import virtual_controller

DATASET = "default"
ROUTINE = "pick-and-place"


@nova.program(
    id="command_routine",
    name="Command routine",
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name="kuka-kr16-r2010",
                manufacturer=api.models.Manufacturer.KUKA,
                type="kuka-kr16_r2010_2",
            )
        ],
        dataset=ds.remote_dataset(DATASET),
        cleanup_controllers=False,
    ),
)
async def start(ctx: nova.ProgramContext):
    """Run a routine of the program's dataset."""
    assert ctx.dataset is not None, "This program requires its dataset to be loaded."
    controller = await ctx.cell.controller("kuka-kr16-r2010")

    # Let NOVA resolve the dataset's routine, from the revision the program fetched: its pose and
    # frame references become world poses.
    routine = await ctx.dataset.command_routines[ROUTINE].resolve()

    # `execute_routine` runs the routine on the motion group it names and returns once the run
    # has completed, like `MotionGroup.execute`. A run that fails or is stopped raises
    # `CommandRoutineError`, as does one that exceeds `timeout`, which is stopped; cancelling the
    # call stops the robot. `motion_group=controller[0]` would run it on another motion group.
    print("Running routine...")
    run = await controller.execute_routine(routine)
    print(f"Run {run.run} is {run.state.value}.")

    # `start_routine` returns as soon as NOVA has accepted the run, while the robot still moves,
    # so the program can do something else meanwhile. `await run` waits until the run has ended;
    # `await run.stop()` would stop it earlier.
    print("Starting routine...")
    run = await controller.start_routine(routine)
    print(f"Run {run.run} is {run.state.value}.")
    final = await run
    print(f"Run {final.run} is {final.state.value}.")


if __name__ == "__main__":
    run_program(start)
