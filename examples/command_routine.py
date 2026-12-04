"""
Run a CommandRoutine stored in a Dataset on a virtual KUKA KR16.

The program's preconditions load the Dataset `default` from the NOVA instance. NOVA resolves its
routine `pick-and-place`: the routine's references to the dataset's poses and frames become inline
poses in the world frame, so it runs without the dataset. NOVA plans and runs the whole routine
with its own context. The program runs it twice: with `execute`, which returns once the run has
completed, and with `start_run`, which returns once NOVA has accepted the run.

See `docs/command_routines.md` for what is supported.
"""

import asyncio

import nova
from nova import api, run_program
from nova import datasets as ds
from nova.cell import virtual_controller
from nova.command_routines import CommandRoutine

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
    motion_group = controller[0]

    # Let NOVA resolve the dataset's routine: its pose and frame references become world poses.
    routine = await CommandRoutine.resolve(ctx.nova, ctx.dataset.id, ROUTINE)

    # `execute` runs the routine and returns once the run has completed, like
    # `MotionGroup.execute`. A run that fails, is stopped or exceeds `timeout` raises
    # `CommandRoutineError`; cancelling the call stops the robot.
    print("Running routine...")
    run = await routine.execute(ctx.nova, motion_group)
    print(f"Run {run.run} is {run.state.value}.")

    # `start_run` returns as soon as NOVA has accepted the run, while the robot still moves, so
    # the program can do something else meanwhile. `CommandRoutine.stop` stops the run.
    print("Starting routine...")
    run = await routine.start_run(ctx.nova, motion_group)
    print(f"Run {run.run} is {run.state.value}.")
    await asyncio.sleep(1)  # e.g. watch a sensor while the routine runs


if __name__ == "__main__":
    run_program(start)
