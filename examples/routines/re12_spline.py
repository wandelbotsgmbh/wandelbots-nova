"""TEMPORARY: SDK version of routines example e12-spline."""

from _routine import PRECONDITIONS, START, kuka, motion_context, pose, run

import nova
from nova import api, run_program
from nova.command_routines import command_routine, motion, move_cartesian_ptp, move_joint_ptp


@nova.program(id="routine_e12_spline", name="Routine e12", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    spline = api.models.PathTypeCubicSpline(
        via_points=[
            api.models.CubicSplineViaPoint(pose=pose(1100, 0, 1447, tcp), path_parameter=0.5),
            api.models.CubicSplineViaPoint(pose=pose(1060, 120, 1447, tcp), path_parameter=0.8),
        ]
    )
    routine = command_routine(
        "spline",
        description="Refused with 501: PathCubicSpline is not implemented yet (the SDK does not support "
        "splines either).",
        commands=[
            move_cartesian_ptp(pose(1020, -250, 1447, tcp)),
            motion(pose(1020, 250, 1447, tcp), spline),
            move_joint_ptp(START),
        ],
        **await motion_context(mg, tcp),
    )
    await run(mg, tcp, routine, expect="the path type PathCubicSpline is not implemented yet")


if __name__ == "__main__":
    run_program(main)
