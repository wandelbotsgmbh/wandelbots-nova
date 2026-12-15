"""
Example: Plan a command routine, then execute the plan.

Prerequisites:
- Create an NOVA instance
- Set env variables (you can specify them in an .env file):
    - NOVA_API=<api>
    - NOVA_ACCESS_TOKEN=<token>
"""

import nova
from nova import api, run_program, viewers
from nova.cell import virtual_controller
from nova.command_routines import (
    command_routine,
    move_cartesian_ptp,
    move_joint_ptp,
    set_io,
    with_settings,
)
from nova.types import Pose


def at(pose: Pose, tcp: str) -> api.models.InlinePose:
    """A routine target: ``pose`` in the world frame, reached with ``tcp``."""
    return api.models.InlinePose(
        pose=pose.to_api_model(),
        frame=api.models.WorldFrameReference(),
        tcp=tcp,
        kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
    )


def speed(
    tcp_velocity: float, blending: api.models.BlendingPosition | None = None
) -> api.models.MotionSettings:
    """Motion settings that limit the TCP velocity, in mm/s, and optionally blend."""
    return api.models.MotionSettings(
        limits_override=api.models.LimitsOverride(tcp_velocity_limit=tcp_velocity),
        blending=blending,
    )


@nova.program(
    name="Plan and Execute",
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
async def plan_and_execute(ctx: nova.ProgramContext):
    nova = ctx.nova
    cell = nova.cell()
    controller = await cell.controller("ur10e")

    # Connect to the controller and activate motion groups
    motion_group = controller[0]
    home_joints = list(await motion_group.joints())
    tcp_names = await motion_group.tcp_names()
    tcp = tcp_names[0]

    # Get current TCP pose and offset it slightly along the x-axis
    current_pose = await motion_group.tcp_pose(tcp)
    target_pose = current_pose @ Pose((1, 0, 0, 0, 0, 0))

    slow = speed(50)
    normal = speed(250)
    fast = speed(500, blending=api.models.BlendingPosition(position_zone_radius=10))

    routine = command_routine(
        "plan-and-execute",
        motion_group=motion_group.id,
        tcp=tcp,
        motion_group_setup=await motion_group.get_setup(tcp),
        start_joint_position=home_joints,
        # The routine's default settings apply to every motion without its own
        default_motion_settings=normal,
        commands=[
            # First move to the home position; the "slow" settings of the motion override the
            # routine's default settings
            move_joint_ptp(home_joints, settings=slow),
            move_cartesian_ptp(at(target_pose, tcp)),
            move_joint_ptp(home_joints),
            move_cartesian_ptp(at(target_pose @ Pose((0, 100, 100, 0, 0, 0)), tcp)),
            move_cartesian_ptp(
                at(
                    target_pose @ Pose.from_euler((0, 100, 200), (0, 45, 0), "xyz", degrees=True),
                    tcp,
                )
            ),  # used from_euler util function to specify orientation in euler angles
            set_io("tool_out[0]", False),
            # with_settings gives a group of motions the same settings, except for motions
            # that have their own
            *with_settings(
                fast,
                [
                    move_cartesian_ptp(
                        at(
                            target_pose
                            @ Pose.from_euler((0, 0, 200), (0, 45, 0), "xyz", degrees=True),
                            tcp,
                        ),
                        settings=slow,
                    ),  # moving with slow setting
                    move_joint_ptp(home_joints),
                    move_cartesian_ptp(at(target_pose @ Pose((0, 50, 0, 0, 0, 0)), tcp)),
                ],
            ),
            move_joint_ptp(home_joints, settings=slow),
        ],
    )

    # NOVA plans the whole routine; the plan holds the joint trajectory, e.g. to inspect it
    plan = await controller.plan_routine(routine)
    # NOVA runs the plan without planning again; the call returns once the run has completed
    await controller.execute_routine(routine, plan)

    # Read and write IO values
    io_value = await controller.read("tool_out[0]")
    print(io_value)
    await controller.write("tool_out[0]", True)
    written_io_value = await controller.read("tool_out[0]")
    print(written_io_value)


if __name__ == "__main__":
    run_program(plan_and_execute)
