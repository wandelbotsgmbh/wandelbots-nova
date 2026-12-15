"""
Example: Kinematic configuration controls which IK branch the planner uses.

A 6-axis robot can reach the same TCP pose with multiple joint configurations
(up to 8 for a standard 6-axis arm). The kinematic configuration specifies which
"branch" of the inverse kinematics to use: shoulder (FRONT/BACK), elbow (UP/DOWN),
and wrist (FLIP/NO_FLIP).

Key insight: When a cartesian PTP motion is planned WITHOUT a kinematic configuration, the
planner stays in the robot's current branch. If the target pose is only reachable
in a DIFFERENT branch, the plan fails. An explicit kinematic configuration on the
target pose forces the planner to switch into the specified branch.

This example demonstrates:
  1. Switch elbow config at the current pose (UP -> DOWN) — same TCP position,
     only joints change visibly (uses get_kinematic_configuration to query current branch)
  2. Plan to a distant target WITHOUT config -> CommandRoutineError
     (target not reachable in the current branch)
  3. Plan the same motion WITH explicit config (wrist FLIP) -> succeeds and executes;
     verified afterwards with get_kinematic_configuration

Prerequisites:
- Set env variables (you can specify them in an .env file):
    - NOVA_API=<api>
    - NOVA_ACCESS_TOKEN=<token>
"""

import asyncio
from math import degrees, pi

import nova
from nova import api, run_program
from nova.cell import virtual_controller
from nova.command_routines import (
    CommandRoutineError,
    command_routine,
    move_cartesian_ptp,
    move_joint_ptp,
)
from nova.types import Pose

Shoulder = api.models.KinematicBranchShoulder
Elbow = api.models.KinematicBranchElbow
Wrist = api.models.KinematicBranchWrist


def at(pose: Pose, tcp: str) -> api.models.InlinePose:
    """A routine target: ``pose`` in the world frame, reached with ``tcp``.

    The pose's kinematic configuration, if it has one, selects the IK branch.
    """
    configuration = pose.kinematic_configuration
    return api.models.InlinePose(
        pose=pose.to_api_model(),
        frame=api.models.WorldFrameReference(),
        tcp=tcp,
        kinematic_configuration=(
            api.models.SpecifiedKinematicConfiguration(
                kinematic_branch=configuration.kinematic_branch,
                axis_ranges=configuration.axis_ranges,
            )
            if configuration is not None
            else api.models.UnspecifiedKinematicConfiguration()
        ),
    )


@nova.program(
    name="Kinematic Configuration",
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
async def kinematic_configuration(ctx: nova.ProgramContext):
    cell = ctx.nova.cell()
    controller = await cell.controller("ur10e")
    motion_group = controller[0]
    tcp_names = await motion_group.tcp_names()
    tcp = tcp_names[0]

    # Init position: FRONT/UP/NO_FLIP branch (simple joint values)
    init_joints = [pi, -pi / 2, pi / 2, -pi / 2, pi / 2, -pi / 2]
    fast = api.models.MotionSettings(
        limits_override=api.models.LimitsOverride(tcp_velocity_limit=250)
    )
    setup = await motion_group.get_setup(tcp)

    # Target pose: not reachable in FRONT/UP/NO_FLIP, requires a wrist FLIP
    target = Pose((1300, 0, 100, -pi, 0, 0))

    async def routine(name: str, command: api.models.Command):
        """A routine of one motion, starting where the robot is now."""
        return command_routine(
            name,
            motion_group=motion_group.id,
            tcp=tcp,
            motion_group_setup=setup,
            start_joint_position=list(await motion_group.joints()),
            default_motion_settings=fast,
            commands=[command],
        )

    async def move_to_init():
        await controller.execute_routine(await routine("init", move_joint_ptp(init_joints)))

    # --- Demo ---

    await move_to_init()

    # Document starting configuration
    init_deg = [round(degrees(j), 1) for j in init_joints]
    print("Init: FRONT/UP/NO_FLIP")
    print(f"  Joints: {init_deg}")

    # Step 1: Query current config, then switch only elbow (UP -> DOWN).
    # The robot stays at the same TCP position, but joints change visibly.
    print("\nStep 1: Switch elbow config at current pose (UP -> DOWN)")
    state = await motion_group.get_state(tcp)
    current_pose = state.pose
    # Query the current kinematic configuration from joints
    [current_config] = await motion_group.get_kinematic_configuration([state.joints])
    print(
        f"  Current config: shoulder={current_config.kinematic_branch.shoulder_branch.value}, "
        f"elbow={current_config.kinematic_branch.elbow_branch.value}, "
        f"wrist={current_config.kinematic_branch.wrist_branch.value}"
    )
    # Flip only the elbow, keep shoulder and wrist from the queried config
    switched_config = api.models.KinematicConfiguration(
        kinematic_branch=api.models.KinematicBranch(
            shoulder_branch=current_config.kinematic_branch.shoulder_branch,
            elbow_branch=Elbow.DOWN,
            wrist_branch=current_config.kinematic_branch.wrist_branch,
        )
    )
    configured_pose = Pose(current_pose.to_tuple(), kinematic_configuration=switched_config)
    switch = await routine("switch-elbow", move_cartesian_ptp(at(configured_pose, tcp)))
    plan = await controller.plan_routine(switch)
    assert plan.joint_trajectory is not None
    joints_deg = [round(degrees(j), 1) for j in plan.joint_trajectory.joint_positions[-1]]
    print(f"  Before (UP):   {init_deg}")
    print(f"  After (DOWN):  {joints_deg}")
    print("  -> J1, J5, J6 unchanged — only elbow flipped")
    await controller.execute_routine(switch, plan)
    await asyncio.sleep(3)
    await move_to_init()
    await asyncio.sleep(3)

    # Step 2: Plan to target WITHOUT config — planner stays in current branch, fails.
    print("\nStep 2: Plan to target WITHOUT kinematic configuration")
    try:
        await controller.plan_routine(
            await routine("no-config", move_cartesian_ptp(at(target, tcp)))
        )
    except CommandRoutineError as error:
        print(f"  CommandRoutineError — target not reachable in current branch: {error}")

    # Step 3: Plan to target WITH explicit config — forces branch switch, succeeds.
    print("\nStep 3: Plan to target WITH kinematic configuration (FRONT/UP/FLIP)")
    configured_target = Pose(
        target.to_tuple(),
        kinematic_configuration=api.models.KinematicConfiguration(
            kinematic_branch=api.models.KinematicBranch(
                shoulder_branch=Shoulder.FRONT, elbow_branch=Elbow.UP, wrist_branch=Wrist.FLIP
            )
        ),
    )
    flip = await routine("with-config", move_cartesian_ptp(at(configured_target, tcp)))
    plan = await controller.plan_routine(flip)
    assert plan.joint_trajectory is not None
    joints_deg = [round(degrees(j), 1) for j in plan.joint_trajectory.joint_positions[-1]]
    print(f"  Success! Joints: {joints_deg}")
    await controller.execute_routine(flip, plan)
    await asyncio.sleep(3)
    # Verify the robot actually landed in FLIP config
    final_joints = await motion_group.joints()
    [final_config] = await motion_group.get_kinematic_configuration([final_joints])
    print(
        f"  Verified: shoulder={final_config.kinematic_branch.shoulder_branch.value}, "
        f"elbow={final_config.kinematic_branch.elbow_branch.value}, "
        f"wrist={final_config.kinematic_branch.wrist_branch.value}"
    )
    await move_to_init()

    print("\nWithout explicit config, the planner cannot switch branches.")
    print("With kinematic configuration, you control which IK solution is used.")


if __name__ == "__main__":
    run_program(kinematic_configuration)
