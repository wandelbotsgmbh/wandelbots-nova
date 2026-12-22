"""
Example: Perform a multi-step command routine with a collision-free motion and an IO write.

A command routine mixes motions with explicit paths and motions whose path NOVA generates:
`generated_motion` asks NOVA for a collision-free path to the target, checked against the
collision setups of the routine's motion group setup (here the safety setup the controller
reports: the robot, its tool and the safety zones).

Prerequisites:
- Create an NOVA instance
- Set env variables (you can specify them in an .env file):
    - NOVA_API=<api>
    - NOVA_ACCESS_TOKEN=<token>
"""

import nova
from nova import run_program
from nova.api import models
from nova.cell import virtual_controller
from nova.command_routines import (
    command_routine,
    generated_motion,
    joint_position,
    move_cartesian_ptp,
    move_joint_ptp,
    set_io,
)
from nova.types import Pose


def at(pose: Pose, tcp: str) -> models.InlinePose:
    """A routine target: ``pose`` in the world frame, reached with ``tcp``."""
    return models.InlinePose(
        pose=pose.to_api_model(),
        frame=models.WorldFrameReference(),
        tcp=tcp,
        kinematic_configuration=models.UnspecifiedKinematicConfiguration(),
    )


@nova.program(
    name="Multi-Step Movement with Collision Free",
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name="ur",
                manufacturer=models.Manufacturer.UNIVERSALROBOTS,
                type="universalrobots-ur10e",
            )
        ],
        cleanup_controllers=False,
    ),
)
async def multi_step_movement_with_collision_free(ctx: nova.ProgramContext):
    cell = ctx.nova.cell()
    controller = await cell.controller("ur")

    # Connect to the controller and activate motion groups
    motion_group = controller[0]
    home_joints = list(await motion_group.joints())

    tcp_names = await motion_group.tcp_names()
    tcp = tcp_names[0]

    # Get current TCP pose and offset it slightly along the x-axis
    current_pose = await motion_group.tcp_pose(tcp)
    target_pose = current_pose @ Pose((100, 0, 0, 0, 0, 0))

    routine = command_routine(
        "multi-step",
        motion_group=motion_group.id,
        tcp=tcp,
        motion_group_setup=await motion_group.get_setup(tcp),
        start_joint_position=home_joints,
        default_motion_settings=models.MotionSettings(
            limits_override=models.LimitsOverride(tcp_velocity_limit=50)
        ),
        commands=[
            move_cartesian_ptp(at(target_pose, tcp)),
            move_cartesian_ptp(at(target_pose @ Pose((50, 0, 0, 0, 0, 0)), tcp)),
            set_io("digital_out[0]", True),
            # NOVA plans a collision-free path back home instead of a fixed path shape
            generated_motion(
                joint_position(home_joints),
                models.MotionGenerator(algorithm=models.RRTConnectAlgorithm()),
            ),
            move_cartesian_ptp(at(target_pose @ Pose((50, 100, 0, 0, 0, 0)), tcp)),
            move_cartesian_ptp(at(target_pose @ Pose((0, 50, 0, 0, 0, 0)), tcp)),
            move_joint_ptp(home_joints),
        ],
    )

    await controller.execute_routine(routine)

    value = await controller.read("digital_out[0]")
    print(f"digital out: {value}")


if __name__ == "__main__":
    run_program(multi_step_movement_with_collision_free)
