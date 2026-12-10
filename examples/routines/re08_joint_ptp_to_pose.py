"""TEMPORARY: SDK version of routines example e08-joint-ptp-to-pose."""

from _routine import PRECONDITIONS, kuka, motion_context, pose, run

import nova
from nova import run_program
from nova.command_routines import command_routine, move_joint_ptp


@nova.program(id="routine_e08_joint_ptp_to_pose", name="Routine e08", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "joint-ptp-to-pose",
        description="Refused with 501: a joint PTP needs a joint position target.",
        commands=[move_joint_ptp(pose(1020, -250, 1447, tcp))],
        **await motion_context(mg, tcp),
    )
    await run(mg, tcp, routine, expect="a joint PTP to a pose target is not implemented yet")


if __name__ == "__main__":
    run_program(main)
