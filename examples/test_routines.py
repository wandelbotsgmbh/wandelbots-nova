"""Plan and execute the command routine `test-routine` of the dataset `routines-test` on `0@abb`.

The routine in the dataset names no motion group, setup, TCP or start joints, so the program
takes them from the motion group: where it stands now, with its first TCP.
"""

import nova
from nova import api, run_program
from nova import datasets as ds
from nova.cell import abb_controller
from nova.command_routines import CommandRoutine

DATASET = "routines-test"
ROUTINE = "test-routine"
FINAL = {
    api.models.CommandRoutineRunState.COMPLETED,
    api.models.CommandRoutineRunState.FAILED,
    api.models.CommandRoutineRunState.STOPPED,
}


@nova.program(
    id="command_routines",
    name="TEST Routine",
    preconditions=nova.ProgramPreconditions(
        controllers=[
            abb_controller(
                name="abb",
                controller_ip="192.168.101.51",
                egm_server_ip="192.168.101.50",
                egm_server_port=30101,
            )
        ],
        cleanup_controllers=False,
        dataset=ds.remote_dataset(DATASET),
    ),
)
async def main(ctx: nova.ProgramContext):
    assert ctx.dataset is not None
    motion_group = (await ctx.cell.controller("abb"))[0]
    tcp = (await motion_group.tcp_names())[0]

    # The routine with its poses resolved, from the revision the program loaded.
    routine = await CommandRoutine.resolve(
        ctx.nova, DATASET, ROUTINE, cell=ctx.cell.cell_id, revision=ctx.dataset.revision
    )
    routine = routine.model_copy(
        update={
            "motion_group": routine.motion_group
            or api.models.MotionGroupReference(id=motion_group.id),
            "tcp": routine.tcp or tcp,
            "motion_group_setup": routine.motion_group_setup
            or await motion_group.get_setup(routine.tcp or tcp),
            "start_joint_position": list(await motion_group.joints()),
        }
    )

    plan = await routine.plan(motion_group)
    run = await routine.execute(motion_group, plan)
    print(run)
    # print(f"{ROUTINE}: run {run.run} started")
    # # Follow the run until it ends; it runs on even if this program stops.
    # while run.state not in FINAL:
    #     await asyncio.sleep(0.2)
    #     run = await motion_group.api_client.command_routines_api.get_command_routine_run(
    #         cell=motion_group.cell, controller=run.controller, run=run.run
    #     )
    # print(f"{ROUTINE}: {run.state.value}" + (f" ({run.error.message})" if run.error else ""))


if __name__ == "__main__":
    run_program(main)
