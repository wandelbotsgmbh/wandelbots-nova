"""
Example: Plan multiple trajectories and merge them with collision-aware blending.

This example demonstrates the MergeTrajectories endpoint which combines
separately planned trajectories into one smooth trajectory with blending
between segments.

Prerequisites:
- Set env variables (you can specify them in an .env file):
    - NOVA_API=<api>
    - NOVA_ACCESS_TOKEN=<token>
"""

import nova
from nova import api, run_program
from nova.cell import virtual_controller
from nova.command_routines import command_routine, move_joint_ptp, move_linear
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
    name="Merge Trajectories",
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name="ur5e",
                manufacturer=api.models.Manufacturer.UNIVERSALROBOTS,
                type="universalrobots-ur5e",
            )
        ],
        cleanup_controllers=False,
    ),
)
async def merge_trajectories(ctx: nova.ProgramContext):
    nova = ctx.nova
    cell = nova.cell()
    controller = await cell.controller("ur5e")
    motion_group = controller[0]

    tcp_names = await motion_group.tcp_names()
    tcp = tcp_names[0]

    # Fixed start joints for deterministic behavior
    start_joints = [1.169, -1.57, 1.36, 1.029, 1.289, 1.279]

    # Absolute target poses known to be reachable from start_joints
    pose_1 = Pose((400, 0, 100, 0, 0, 0))
    pose_2 = Pose((400, 300, 100, 0, 0, 0))
    pose_3 = Pose((300, 200, 200, 0, 0, 0))

    # Get motion group setup from controller and limit the TCP velocity to 50 mm/s,
    # the same setup for planning and merging gives consistent merge behavior
    setup = await motion_group.get_setup(tcp)
    if setup.global_limits and setup.global_limits.tcp:
        setup.global_limits.tcp.velocity = 50.0

    async def plan_segment(
        name: str, start: list[float], target: Pose
    ) -> api.models.JointTrajectory:
        """Let NOVA plan one linear segment from ``start`` without moving the robot."""
        plan = await controller.plan_routine(
            command_routine(
                name,
                motion_group=motion_group.id,
                tcp=tcp,
                motion_group_setup=setup,
                start_joint_position=start,
                commands=[move_linear(at(target, tcp))],
            )
        )
        assert plan.joint_trajectory is not None
        return plan.joint_trajectory

    # Plan 3 separate trajectories using the same setup as merge
    traj_1 = await plan_segment("segment-1", start_joints, pose_1)
    traj_2 = await plan_segment("segment-2", list(traj_1.joint_positions[-1]), pose_2)
    traj_3 = await plan_segment("segment-3", list(traj_2.joint_positions[-1]), pose_3)

    # Build merge request with blending between segments
    # Blending on a segment means: blend end of this segment into start of next segment
    # Last segment has no blending (nothing to blend into)
    merge_request = api.models.MergeTrajectoriesRequest(
        motion_group_setup=setup,
        trajectory_segments=[
            api.models.MergeTrajectoriesSegment(
                trajectory=traj_1, blending=api.models.BlendingPosition(position_zone_radius=100.0)
            ),
            api.models.MergeTrajectoriesSegment(
                trajectory=traj_2, blending=api.models.BlendingPosition(position_zone_radius=100.0)
            ),
            api.models.MergeTrajectoriesSegment(trajectory=traj_3),
        ],
    )

    # Call merge trajectories endpoint
    response = await nova.api.trajectory_planning_api.merge_trajectories(
        cell=cell.id, merge_trajectories_request=merge_request
    )

    if response.joint_trajectory is None:
        raise RuntimeError("Merge returned no trajectory")
    merged_trajectory = response.joint_trajectory
    print(f"Merged trajectory has {len(merged_trajectory.joint_positions)} points")

    if response.feedback:
        for fb in response.feedback:
            print(f"  Feedback: {fb}")

    # Move to start configuration before executing merged trajectory
    await controller.execute_routine(
        command_routine(
            "to-start",
            motion_group=motion_group.id,
            tcp=tcp,
            motion_group_setup=await motion_group.get_setup(tcp),
            start_joint_position=list(await motion_group.joints()),
            default_motion_settings=api.models.MotionSettings(
                limits_override=api.models.LimitsOverride(tcp_velocity_limit=50)
            ),
            commands=[move_joint_ptp(start_joints)],
        )
    )

    # Execute the merged trajectory
    await motion_group.execute(merged_trajectory, tcp, actions=[])


if __name__ == "__main__":
    run_program(merge_trajectories)
