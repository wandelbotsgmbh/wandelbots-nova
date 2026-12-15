"""
Example: Blend between motion commands so the velocity does not drop to zero.

The motion settings of a command routine take the API blending messages, so every option the
NOVA API offers is available: `api.models.BlendingAuto` for auto-blending and
`api.models.BlendingPosition` for zone-based blending in position, orientation or joint space.

Prerequisites:
- Create an NOVA instance
- Set env variables (you can specify them in an .env file):
    - NOVA_API=<api>
    - NOVA_ACCESS_TOKEN=<token>
"""

import nova
from nova import api, run_program, viewers
from nova.cell import virtual_controller
from nova.command_routines import command_routine, move_cartesian_ptp, move_joint_ptp
from nova.types import Pose


def at(pose: Pose, tcp: str) -> api.models.InlinePose:
    """A routine target: ``pose`` in the world frame, reached with ``tcp``."""
    return api.models.InlinePose(
        pose=pose.to_api_model(),
        frame=api.models.WorldFrameReference(),
        tcp=tcp,
        kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
    )


@nova.program(
    name="Blending",
    viewer=viewers.Rerun(),
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name="ur10e",
                manufacturer=api.models.Manufacturer.UNIVERSALROBOTS,
                type="universalrobots-ur10e",
            )
        ],
        cleanup_controllers=False,
    ),
)
async def blending(ctx: nova.ProgramContext):
    cell = ctx.nova.cell()
    controller = await cell.controller("ur10e")

    motion_group = controller[0]
    home_joints = list(await motion_group.joints())
    tcp = (await motion_group.tcp_names())[0]

    current_pose = await motion_group.tcp_pose(tcp)

    # Settings given to a motion replace the routine's default settings, so they repeat the limit.
    limits = api.models.LimitsOverride(tcp_velocity_limit=50)

    # Auto-blending keeps at least 30% of the original velocity at the target point.
    auto = api.models.MotionSettings(
        limits_override=limits, blending=api.models.BlendingAuto(min_velocity_in_percent=30)
    )

    # Position blending restricts the blending zone to a radius around the target point.
    # Use the percentage variant to express the zone relative to the trajectory length instead.
    position = api.models.MotionSettings(
        limits_override=limits,
        blending=api.models.BlendingPosition(
            position_zone_radius=25.0, orientation_zone_radius=0.2
        ),
    )

    # Blending can also be expressed in joint space.
    joint_space = api.models.MotionSettings(
        limits_override=limits,
        blending=api.models.BlendingPosition(
            joints_zone_radius=0.1,
            joints_zone_percentage=20.0,
            space=api.models.BlendingSpace.JOINT,
        ),
    )

    routine = command_routine(
        "blending",
        motion_group=motion_group.id,
        tcp=tcp,
        motion_group_setup=await motion_group.get_setup(tcp),
        start_joint_position=home_joints,
        default_motion_settings=api.models.MotionSettings(limits_override=limits),
        commands=[
            move_joint_ptp(home_joints),
            move_cartesian_ptp(at(current_pose @ Pose((100, 0, 0, 0, 0, 0)), tcp), settings=auto),
            move_cartesian_ptp(
                at(current_pose @ Pose((100, 100, 0, 0, 0, 0)), tcp), settings=position
            ),
            move_cartesian_ptp(
                at(current_pose @ Pose((0, 100, 0, 0, 0, 0)), tcp), settings=joint_space
            ),
            move_joint_ptp(home_joints),
        ],
    )

    await controller.execute_routine(routine)


if __name__ == "__main__":
    run_program(blending)
