"""TEMPORARY: SDK version of routines example 07-generated-to-pose."""

from _routine import PRECONDITIONS, START, kuka, motion_context, pose, run

import nova
from nova import api, run_program
from nova.command_routines import command_routine, generated_motion, move_joint_ptp


@nova.program(id="routine_07_generated_to_pose", name="Routine 07", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "generated-to-pose",
        description="Shows a generated motion to a pose: inverse kinematics (closest solution first), "
        "then collision-free planning.",
        commands=[
            generated_motion(
                pose(1020, 250, 1447, tcp),
                api.models.MotionGenerator(algorithm=api.models.MidpointInsertionAlgorithm()),
            ),
            move_joint_ptp(START),
        ],
        **await motion_context(mg, tcp),
    )
    await run(mg, tcp, routine, expect="COMPLETED")


if __name__ == "__main__":
    run_program(main)
