"""
Example: This example shows the usage of Bus IOs in Nova.
We will demonstrate setting and getting Bus IO values, and using Bus IOs in a command
routine: the routine writes a Bus IO and the robot waits for one, held by NOVA, before it
moves on.

Prerequisites:
- A nova instance
- Enable virtual profinet from the setup application
- Add bus io variables used in the example (test_bool, test_int)
  - test_bool: Boolean type
  - test_int: Integer type
- Run this example script
    e.g. uv run python examples/signals.py
- The robot sets 'test_bool' to True, moves and waits at the target until 'test_bool' is False.
- Navigate to the signals application and update the value of 'test_bool' to False: the robot
  moves back and the script completes.
"""

import nova
from nova import api, run_program
from nova.cell import virtual_controller
from nova.command_routines import (
    command_routine,
    io_value,
    move_cartesian_ptp,
    move_joint_ptp,
    set_io,
    wait_for_io,
)
from nova.types.pose import Pose
from nova.utils.io import get_bus_io_value, set_bus_io_value


@nova.program(
    id="bus_io_example",
    name="Bus IO Example",
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name="ur5",
                manufacturer=api.models.Manufacturer.UNIVERSALROBOTS,
                type="universalrobots-ur5e",
            )
        ],
        cleanup_controllers=False,
    ),
)
async def main(ctx: nova.ProgramContext) -> None:
    nova_instance = ctx.nova
    cell = nova_instance.cell()

    # set value of the bus io names used in this example
    await set_bus_io_value({"test_bool": True, "test_int": 42})

    # get bus io values
    values = await get_bus_io_value(["test_bool", "test_int"])
    print(f"value of test_bool: {values['test_bool']}, value of test_int: {values['test_int']}")

    # Set io on the path
    controller = await cell.controller("ur5")
    motion_group = controller[0]
    current_pose = await motion_group.tcp_pose("Flange")
    target_pose = current_pose @ Pose((100, 0, 0, 0, 0, 0))

    start_joints = list(await motion_group.joints())
    test_bool_is_false = api.models.IOConditionExpression(
        io=io_value("test_bool", False),
        comparator=api.models.Comparator.COMPARATOR_EQUALS,
        io_origin=api.models.IOOrigin.BUS_IO,
    )

    routine = command_routine(
        "bus-io",
        motion_group=motion_group.id,
        tcp="Flange",
        motion_group_setup=await motion_group.get_setup("Flange"),
        start_joint_position=start_joints,
        default_motion_settings=api.models.MotionSettings(
            limits_override=api.models.LimitsOverride(tcp_velocity_limit=50)
        ),
        commands=[
            # Written where the robot starts, so it is set long before the wait reads it
            set_io("test_bool", True, io_origin=api.models.IOOrigin.BUS_IO),
            move_cartesian_ptp(
                api.models.InlinePose(
                    pose=target_pose.to_api_model(),
                    frame=api.models.WorldFrameReference(),
                    tcp="Flange",
                    kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
                )
            ),
            # NOVA holds the robot here until test_bool is False; `timeout_ms` would fail the
            # run, naming this command, if it took longer.
            wait_for_io(test_bool_is_false),
            move_joint_ptp(start_joints),
        ],
    )

    print("the robot sets test_bool to True, moves and waits at the target until it is False...")
    await controller.execute_routine(routine)
    print("test_bool is now False, the robot is back.")


if __name__ == "__main__":
    run_program(main)
