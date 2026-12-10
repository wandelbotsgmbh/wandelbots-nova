"""TEMPORARY: SDK version of routines example 06-generated-to-joints."""

from _routine import PRECONDITIONS, START, kuka, motion_context, pose, run

import nova
from nova import api, run_program
from nova.command_routines import (
    command_routine,
    generated_motion,
    joint_position,
    move_cartesian_ptp,
    move_joint_ptp,
)


@nova.program(id="routine_06_generated_to_joints", name="Routine 06", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "generated-to-joints",
        description="Shows a generated (collision-free, RRT-Connect) motion to joints between two explicit motions.",
        commands=[
            move_cartesian_ptp(pose(1020, -250, 1447, tcp)),
            generated_motion(
                joint_position([0.5, -1.4, 1.5, 0.0, 1.4, 3.141593]),
                api.models.MotionGenerator(algorithm=api.models.RRTConnectAlgorithm()),
            ),
            move_joint_ptp(START),
        ],
        **await motion_context(mg, tcp),
    )
    await run(mg, tcp, routine, expect="COMPLETED")


if __name__ == "__main__":
    run_program(main)
