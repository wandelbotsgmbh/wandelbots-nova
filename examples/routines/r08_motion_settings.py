"""TEMPORARY: SDK version of routines example 08-motion-settings.

Known client limit (docs/command_routines.md): `blending: None` on the last line is dropped when the
request is sent, so that line inherits the routine's default blending instead of clearing it.
"""

from _routine import PRECONDITIONS, START, kuka, motion_context, pose, run

import nova
from nova import api, run_program
from nova.command_routines import command_routine, move_cartesian_ptp, move_joint_ptp, move_linear


@nova.program(id="routine_08_motion_settings", name="Routine 08", preconditions=PRECONDITIONS)
async def main(ctx: nova.ProgramContext):
    mg, tcp = await kuka(ctx)
    routine = command_routine(
        "motion-settings",
        description="Shows the motion settings cascade (ADR 014): the routine default (100 mm/s, 20 mm "
        "blending) applies to the first line, the second overrides the velocity and inherits the "
        "blending, the third clears the blending with null.",
        default_motion_settings=api.models.MotionSettings(
            blending=api.models.BlendingPosition(position_zone_radius=20),
            limits_override=api.models.LimitsOverride(tcp_velocity_limit=100),
        ),
        commands=[
            move_cartesian_ptp(pose(1020, -250, 1447, tcp)),
            move_linear(pose(1020, -250, 1297, tcp)),
            move_linear(
                pose(1020, -250, 1447, tcp),
                settings=api.models.MotionSettings(
                    limits_override=api.models.LimitsOverride(tcp_velocity_limit=50)
                ),
            ),
            move_linear(
                pose(1020, 250, 1447, tcp), settings=api.models.MotionSettings(blending=None)
            ),
            move_joint_ptp(START),
        ],
        **await motion_context(mg, tcp),
    )
    await run(mg, tcp, routine, expect="COMPLETED")


if __name__ == "__main__":
    run_program(main)
