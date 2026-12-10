"""TEMPORARY: SDK version of routines example e02-pose-in-dataset-frame."""

from _routine import PRECONDITIONS, kuka, motion_context, pose, run

import nova
from nova import api, run_program
from nova.command_routines import command_routine, move_cartesian_ptp


@nova.program(
    id="routine_e02_pose_in_dataset_frame", name="Routine e02", preconditions=PRECONDITIONS
)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    table = api.models.DatasetFrameReference(frame="table")
    routine = command_routine(
        "pose-in-dataset-frame",
        description="Refused with 422: the target of command 0 is given in the dataset frame table.",
        commands=[move_cartesian_ptp(pose(100, 0, 50, tcp, frame=table))],
        **await motion_context(mg, tcp),
    )
    await run(mg, tcp, routine, expect="target is given in the dataset frame 'table'")


if __name__ == "__main__":
    run_program(main)
