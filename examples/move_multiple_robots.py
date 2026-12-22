"""
Example: Move multiple robots simultaneously.

Prerequisites:
- Create an NOVA instance
- Set env variables (you can specify them in an .env file):
    - NOVA_API=<api>
    - NOVA_ACCESS_TOKEN=<token>
"""

import asyncio

import nova
from nova import Controller, api, run_program
from nova.cell import virtual_controller
from nova.command_routines import (
    CommandRoutine,
    command_routine,
    move_cartesian_ptp,
    move_joint_ptp,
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


async def routine_for(controller: Controller) -> CommandRoutine:
    """A routine of the controller's robot: to a pose 100 mm away and back."""
    motion_group = controller[0]
    home_joints = list(await motion_group.joints())
    tcp_names = await motion_group.tcp_names()
    tcp = tcp_names[0]

    current_pose = await motion_group.tcp_pose(tcp)
    target_pose = current_pose @ Pose((100, 0, 0, 0, 0, 0))
    return command_routine(
        "move-robot",
        motion_group=motion_group.id,
        tcp=tcp,
        motion_group_setup=await motion_group.get_setup(tcp),
        start_joint_position=home_joints,
        default_motion_settings=api.models.MotionSettings(
            limits_override=api.models.LimitsOverride(tcp_velocity_limit=50)
        ),
        commands=[
            move_joint_ptp(home_joints),
            move_cartesian_ptp(at(target_pose, tcp)),
            move_joint_ptp(home_joints),
        ],
    )


@nova.program(
    id="move_multiple_robots",
    name="Move Multiple Robots",
    viewer=nova.viewers.Rerun(),
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name="ur10",
                manufacturer=api.models.Manufacturer.UNIVERSALROBOTS,
                type="universalrobots-ur10e",
            ),
            virtual_controller(
                name="ur5",
                manufacturer=api.models.Manufacturer.UNIVERSALROBOTS,
                type="universalrobots-ur5e",
            ),
        ],
        cleanup_controllers=False,
    ),
)
async def move_multiple_robots(ctx: nova.ProgramContext):
    cell = ctx.nova.cell()
    ur10 = await cell.controller("ur10")
    ur5 = await cell.controller("ur5")
    robots = [ur5, ur10]
    routines = await asyncio.gather(*(routine_for(robot) for robot in robots))

    # Plan both first, so the robots start right after each other instead of one planning time
    # apart. Each controller runs its own routine; `start_routine` returns once NOVA accepted
    # the run, and the runs are awaited together.
    plans = await asyncio.gather(
        *(robot.plan_routine(routine) for robot, routine in zip(robots, routines))
    )
    runs = [
        await robot.start_routine(routine, plan)
        for robot, routine, plan in zip(robots, routines, plans)
    ]
    for run in await asyncio.gather(*runs):
        print(f"{run.controller}: run {run.run} {run.state.value}")


if __name__ == "__main__":
    run_program(move_multiple_robots)
