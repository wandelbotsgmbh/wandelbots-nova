"""
Example: Serialize and Deserialize a Program for later Execution

A command routine and the plan NOVA made for it are data: both are written to a file
and read back, and the plan read back is executed without planning again.

Prerequisites:
- Create an NOVA instance
- Set env variables (you can specify them in an .env file):
    - NOVA_API=<api>
    - NOVA_ACCESS_TOKEN=<token>
"""

import json

import nova
from nova import run_program
from nova.api import models
from nova.cell import virtual_controller
from nova.command_routines import (
    CommandRoutine,
    command_routine,
    move_cartesian_ptp,
    move_joint_ptp,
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
    name="Serialize Program",
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name="ur10e",
                manufacturer=models.Manufacturer.UNIVERSALROBOTS,
                type="universalrobots-ur10e",
            )
        ],
        cleanup_controllers=False,
    ),
)
async def main(ctx: nova.ProgramContext):
    cell = ctx.nova.cell()
    controller = await cell.controller("ur10e")

    # Connect to the controller and activate motion groups
    motion_group = controller[0]
    home_joints = list(await motion_group.joints())
    tcp_names = await motion_group.tcp_names()
    tcp = tcp_names[0]

    # Get current TCP pose and offset it slightly along the z-axis
    current_pose = await motion_group.tcp_pose(tcp)
    target_pose = current_pose @ Pose((0, 0, 200, 0, 0, 0))

    routine = command_routine(
        "serialize-program",
        motion_group=motion_group.id,
        tcp=tcp,
        motion_group_setup=await motion_group.get_setup(tcp),
        start_joint_position=home_joints,
        default_motion_settings=models.MotionSettings(
            limits_override=models.LimitsOverride(tcp_velocity_limit=50)
        ),
        commands=[
            move_joint_ptp(home_joints),
            move_cartesian_ptp(at(target_pose, tcp)),
            move_joint_ptp(home_joints),
        ],
    )

    plan = await controller.plan_routine(routine)

    # Create a complete serializable representation of the routine and its plan
    serialized_program = {
        "routine": routine.model_dump(mode="json"),
        "plan": plan.model_dump(mode="json"),
    }

    with open("serialized_program.json", "w") as f:
        json.dump(serialized_program, f)

    # Later, to load and execute:
    with open("serialized_program.json", "r") as f:
        loaded_program = json.load(f)

    loaded_routine = CommandRoutine.model_validate(loaded_program["routine"])
    loaded_plan = models.PlanCommandRoutineResponse.model_validate(loaded_program["plan"])
    print(
        "Loaded routine:", loaded_routine.command_routine, len(loaded_routine.commands), "commands"
    )

    # Execute with the loaded objects; NOVA runs the loaded plan without planning again
    await controller.execute_routine(loaded_routine, loaded_plan)


if __name__ == "__main__":
    run_program(main)
