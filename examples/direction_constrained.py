# Stays on action lists: NOVA does not run direction-constrained paths in command routines yet.
"""
Example: Plan and execute a direction-constrained motion.

See also https://docs.wandelbots.com/nova/latest/nova-api/core-concepts/direction-constraint.

To plan with direction constraints the robot first has to move to a valid position that satisfies the constraint.
Such a valid position can be determined by projecting the current position to the constraint.
Either in cartesian space or joint space.

In this example first a cartesian projection is used (z-axis up). And then a joint projection is used (z-axis down).
Every time the robot first moves into a valid start position and then executes a constrained motion
(using the normal PTP helpers with ``constraints``).

Prerequisites:
- Create an NOVA instance
- Set env variables (you can specify them in an .env file):
    - NOVA_API=<api>
    - NOVA_ACCESS_TOKEN=<token>
"""

import numpy as np
from scipy.spatial.transform import Rotation as R

from nova import ProgramContext, ProgramPreconditions, api, program, run_program, viewers
from nova.actions import cartesian_ptp, joint_ptp, linear
from nova.cell import virtual_controller
from nova.types import MotionSettings, Pose, Vector3d
from nova.utils import shift_joint_position_close_to_reference


def project_cartesian_pose_direction_constraint(
    world_tcp_pose: Pose, constraint: api.models.DirectionConstraint
) -> Pose:
    """Rotate a pose so the constrained TCP direction aligns with the target world direction."""
    constraint_tcp = np.array(constraint.tcp, dtype=float)
    target_constraint_world = np.array(constraint.world, dtype=float)

    world_tcp_rotation = R.from_rotvec(np.asarray(world_tcp_pose.orientation, dtype=float))
    current_constraint_world = world_tcp_rotation.apply(constraint_tcp)

    rotation_correction = R.align_vectors([target_constraint_world], [current_constraint_world])[0]
    projected_rotation = rotation_correction * world_tcp_rotation

    return Pose(
        position=world_tcp_pose.position,
        orientation=Vector3d.from_tuple(tuple(projected_rotation.as_rotvec())),
        kinematic_configuration=world_tcp_pose.kinematic_configuration,
    )


@program(
    name="Plan and Execute (Direction Constrained)",
    viewer=viewers.Rerun(),
    preconditions=ProgramPreconditions(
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
async def plan_and_execute_direction_constrained(ctx: ProgramContext):
    cell = ctx.nova.cell()
    controller = await cell.controller("ur10e")
    motion_group = controller[0]

    normal = MotionSettings(tcp_velocity_limit=120)
    fast = MotionSettings(tcp_velocity_limit=250)

    home_joints = [
        0.9097772836685181,
        -2.177454710006714,
        -1.063799500465393,
        1.8133413791656494,
        1.5707963705062866,
        1.1610190868377686,
    ]
    tcp = (await motion_group.tcp_names())[0]

    start_actions = [joint_ptp(home_joints, settings=normal)]
    await motion_group.plan_and_execute(start_actions, tcp)

    current_pose = await motion_group.tcp_pose(tcp)

    # first phase:
    # project current pose to direction constraint (tcp +z-axis) in cartesian space
    direction_constraint_pos_z = api.models.DirectionConstraint(
        world=[0.0, 0.0, 1.0],  # world z-axis
        tcp=[0.0, 0.0, 1.0],  # tcp z-axis
        tolerance=0.05,
    )

    projected_pose = project_cartesian_pose_direction_constraint(
        current_pose, direction_constraint_pos_z
    )

    # move robot to cartesian target pose while satisfying constraints on the tcp orientation
    target_pose = projected_pose @ Pose((100.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    constrained_target_pose = api.models.ConstrainedPose(
        position=target_pose.position.to_api_model(), orientation=0.5
    )
    first_phase_actions = [
        joint_ptp(home_joints, settings=normal),
        linear(projected_pose, settings=normal),  # keep tcp position fixed
        cartesian_ptp(
            constrained_target_pose, constraints=[direction_constraint_pos_z], settings=fast
        ),
    ]
    await motion_group.plan_and_execute(first_phase_actions, tcp)

    # second phase:
    # project current target and home joint positions to a new direction constraint (tcp -z-axis) in joint space,
    # move to the projected current position (keep first 3 joints fixed), then return via direction-constrained joint PTP.
    current_joints = home_joints
    direction_constraint_neg_z = api.models.DirectionConstraint(
        world=[0.0, 0.0, 1.0],  # world z-axis
        tcp=[0.0, 0.0, -1.0],  # tcp -z-axis
        tolerance=0.05,
    )
    projected_joint_positions = await motion_group.project_joint_position_direction_constraint(
        joints=[current_joints, home_joints], constraint=direction_constraint_neg_z, tcp=tcp
    )

    projected_current_joints, projected_home_joints = projected_joint_positions
    if projected_current_joints is None or projected_home_joints is None:
        raise ValueError(
            "Failed to project current/home joints for direction constraint with tcp axis -z"
        )

    # ensure start and target are nearby
    setup = await motion_group.get_setup(tcp)
    joint_limits = setup.global_limits.joints if setup.global_limits is not None else None
    projected_home_joints = shift_joint_position_close_to_reference(
        np.array(projected_home_joints), np.array(projected_current_joints), joint_limits
    ).tolist()
    projected_current_joints = shift_joint_position_close_to_reference(
        np.array(projected_current_joints), np.array(projected_home_joints), joint_limits
    ).tolist()

    second_phase_actions = [
        joint_ptp(projected_current_joints, settings=normal),
        joint_ptp(projected_home_joints, constraints=[direction_constraint_neg_z], settings=fast),
    ]
    await motion_group.plan_and_execute(second_phase_actions, tcp)


if __name__ == "__main__":
    run_program(plan_and_execute_direction_constrained)
