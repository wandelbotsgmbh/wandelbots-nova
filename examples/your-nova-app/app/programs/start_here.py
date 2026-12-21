"""
This example shows how to use the Python SDK to control a virtual KUKA KR16 R2010 robot.

This demonstrates:
- Setting up a virtual robot controller
- Connecting to the robot
- Writing a command routine and letting NOVA plan and execute it
- Using joint, point-to-point, linear and circular motions

Key robotics concepts:
- Motion groups: Controllable robot parts (usually the arm)
- TCP (Tool Center Point): The point you control on the robot
- Command routine: An ordered list of commands (motions, IO writes, waits) that NOVA plans and runs
- Joint movement (move_joint_ptp): Move by specifying joint angles in radians
- Point-to-point movement (move_cartesian_ptp): Move to a specific position/orientation (x,y,z, rotation angle in radians)
- Pose: Position (x,y,z) and orientation (rx,ry,rz) in 3D space

Drop a file like this into the ``programs`` directory and NOVAx picks it up
automatically -- no manual import needed.
"""

import asyncio

from pydantic import BaseModel

import nova
from nova import api, run_program
from nova.cell import virtual_controller
from nova.command_routines import (
    command_routine,
    move_cartesian_ptp,
    move_circular,
    move_joint_ptp,
    move_linear,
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


def speed(tcp_velocity: float) -> api.models.MotionSettings:
    """Motion settings that limit the TCP velocity, in mm/s."""
    return api.models.MotionSettings(
        limits_override=api.models.LimitsOverride(tcp_velocity_limit=tcp_velocity)
    )


class Greeting(BaseModel):
    message: str
    count: int


@nova.program()
async def p2(ctx: nova.ProgramContext, count: int = 3) -> Greeting:
    """Say hello a few times. The return type becomes the program's output schema."""
    for i in range(count):
        print(f"Hello World {i + 1}/{count}")
        await asyncio.sleep(1)  # Simulate some work being done
    return Greeting(message="Hello World", count=count)


# Configure the robot program
@nova.program(
    id="start_here",  # Unique identifier of the program. If not provided, the function name will be used.
    name="Start Here",  # Readable name of the program
    # viewer=nova.viewers.Rerun(),  # add this line for a 3D visualization (headless in-cluster: leave disabled)
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name="kuka-kr16-r2010",
                manufacturer=api.models.Manufacturer.KUKA,
                type="kuka-kr16_r2010_2",
            )
        ],
        cleanup_controllers=False,
    ),
)
async def start(ctx: nova.ProgramContext):
    """Main robot control function."""
    cell = ctx.cell
    controller = await cell.controller("kuka-kr16-r2010")
    cycle = ctx.cycle(extra={"program": "start_here"})

    slow = speed(50)

    motion_group = controller[0]
    home_joints = list(await motion_group.joints())
    tcp_names = await motion_group.tcp_names()
    tcp = tcp_names[0]

    # Get current TCP pose and create target poses
    current_pose = await motion_group.tcp_pose(tcp)
    # Define the target pose based on the current pose with an offset of 100 mm on the x-axis
    target_pose = current_pose @ Pose((100, 0, 0, 0, 0, 0))
    offset = 200

    # A command routine is the sequence of movements and other commands the robot executes.
    # It carries its own context: the motion group, the TCP, the motion group setup and the
    # joint position it starts from, which is where the robot is now.
    routine = command_routine(
        "start-here",
        motion_group=motion_group.id,
        tcp=tcp,
        motion_group_setup=await motion_group.get_setup(tcp),
        start_joint_position=home_joints,
        default_motion_settings=speed(100),  # used by every motion without its own settings
        commands=[
            move_joint_ptp(home_joints, settings=slow),  # Move to home position slowly
            move_cartesian_ptp(at(target_pose, tcp)),  # Move to target pose
            move_joint_ptp(home_joints),  # Return to home
            move_cartesian_ptp(
                at(target_pose @ Pose((offset, 0, 0, 0, 0, 0)), tcp)
            ),  # Move 200mm in target pose's local x-axis
            move_joint_ptp(home_joints),
            move_linear(
                at(target_pose @ Pose((offset, offset, 0, 0, 0, 0)), tcp)
            ),  # Move 200mm in local x and y axes
            move_joint_ptp(home_joints, settings=slow),
            move_cartesian_ptp(at(target_pose @ Pose((0, offset, 0, 0, 0, 0)), tcp)),
            move_joint_ptp(home_joints),
            move_circular(
                at(target_pose @ Pose((0, 200, 0, 0, 0, 0)), tcp),
                via_pose=at(target_pose @ Pose((200, 0, 0, 0, 0, 0)), tcp),
            ),
            move_joint_ptp(home_joints),
        ],
    )

    # Start the cycle
    await cycle.start()

    # Let NOVA plan the routine (shows in 3D viewer or creates an rrd file)
    plan = await controller.plan_routine(routine)

    # OPTIONAL: Execute the planned routine; NOVA runs the plan without planning again
    # You can comment out the lines below to only see the plan in Rerun
    print("Executing planned movements...")
    await controller.execute_routine(routine, plan)

    # Finish the cycle
    await cycle.finish()
    print("Movement execution completed!")


if __name__ == "__main__":
    run_program(start)
