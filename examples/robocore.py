"""
This example demonstrates a handover between four different robots brands.
Each robot picks up a cube and passes it to the next robot in the sequence.

All robots are operating in the world coordinate system.
"""

import asyncio
from dataclasses import dataclass
from math import pi

import numpy as np

import nova
from nova import Controller, api, run_program
from nova.cell import MotionGroup, virtual_controller
from nova.command_routines import command_routine, move_cartesian_ptp, move_joint_ptp
from nova.types import Pose


@dataclass
class RobotPosition:
    """Represents a robot's position and associated poses"""

    mounting: api.models.Vector3d
    orientation: api.models.Orientation
    orientation_type: api.models.OrientationType
    cube_position: tuple[float, float, float, float, float, float]
    handover_position: tuple[float, float, float, float, float, float]
    home_position: tuple[float, ...]
    motion_group_id: int


ROBOT_POSITIONS = {
    "FANUC": RobotPosition(
        mounting=[600, 0, 350],
        orientation=[0, 0, 0],
        orientation_type=api.models.OrientationType.EULER_ANGLES_EXTRINSIC_XYZ,
        cube_position=(1000, 0, 100, pi, 0, 0),  # TCP down
        # Halfway between FANUC and KUKA
        handover_position=(300, 300, 400, pi, 0, 0),  # TCP down for handover
        home_position=(0.0, 0.0, 0.0, 0.0, -pi / 2, 0.0),
        motion_group_id=1,
    ),
    "KUKA": RobotPosition(
        mounting=[0, 600, 0],
        orientation=[0, 0, pi / 2],
        orientation_type=api.models.OrientationType.EULER_ANGLES_EXTRINSIC_XYZ,
        cube_position=(0, 1000, 100, pi, 0, 0),  # TCP down
        # Halfway between KUKA and YASKAWA
        handover_position=(-300, 300, 400, pi, 0, 0),  # TCP down for handover
        home_position=(0.0, -pi / 2, pi / 2, 0.0, pi / 2, 0.0),
        motion_group_id=0,
    ),
    "YASKAWA": RobotPosition(
        mounting=[-600, 0, 350],
        orientation=[0, 0, pi],
        orientation_type=api.models.OrientationType.EULER_ANGLES_EXTRINSIC_XYZ,
        cube_position=(-1000, 0, 100, pi, 0, 0),  # TCP down
        # Halfway between YASKAWA and ABB
        handover_position=(-300, -300, 400, pi, 0, 0),  # TCP down for handover
        home_position=(0.0, 0.0, 0.0, 0.0, -pi / 2, 0.0),
        motion_group_id=0,
    ),
    "ABB": RobotPosition(
        mounting=[0, -600, 0],
        orientation=[0, 0, -pi / 2],
        orientation_type=api.models.OrientationType.EULER_ANGLES_EXTRINSIC_XYZ,
        cube_position=(0, -1000, 100, pi, 0, 0),  # TCP down
        # Halfway between ABB and FANUC
        handover_position=(300, -300, 400, pi, 0, 0),  # TCP down for handover
        home_position=(0.0, 0.0, 0.0, 0.0, pi / 2, 0.0),
        motion_group_id=0,
    ),
}


def at(pose: tuple[float, ...], tcp: str) -> api.models.InlinePose:
    """A routine target: ``pose`` in the world frame, reached with ``tcp``."""
    return api.models.InlinePose(
        pose=Pose(pose).to_api_model(),
        frame=api.models.WorldFrameReference(),
        tcp=tcp,
        kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
    )


async def run_routine(
    controller: Controller, motion_group: MotionGroup, tcp: str, commands: list[api.models.Command]
) -> None:
    """Run ``commands`` on ``motion_group``, starting where the robot is now."""
    routine = command_routine(
        "robocore",
        motion_group=motion_group.id,
        tcp=tcp,
        motion_group_setup=await motion_group.get_setup(tcp),
        start_joint_position=list(await motion_group.joints()),
        default_motion_settings=api.models.MotionSettings(
            limits_override=api.models.LimitsOverride(tcp_velocity_limit=50)
        ),
        commands=commands,
    )
    await controller.execute_routine(routine)


async def pick_and_pass_cube(
    controller: Controller,
    pos_config: RobotPosition,
    action: str,
    motion_group_id: int = 0,
    sync: bool = False,
):
    """Handle cube picking and passing for a single robot"""
    async with controller[motion_group_id] as motion_group:
        tcp = (await motion_group.tcp_names())[0]

        # Calculate handover position with orientation
        handover_pos = list(pos_config.handover_position)
        if action in ["pickup_and_handover", "go_to_handover"]:
            handover_pos[3:] = calculate_handover_orientation(
                pos_config.mounting, tuple(handover_pos), is_receiver=(action == "go_to_handover")
            )
        handover_target: tuple[float, float, float, float, float, float] = (
            handover_pos[0],
            handover_pos[1],
            handover_pos[2],
            handover_pos[3],
            handover_pos[4],
            handover_pos[5],
        )

        # Define commands based on robot state
        commands_map: dict[str, list[api.models.Command]] = {
            "pickup_and_handover": [
                move_cartesian_ptp(at(pos_config.cube_position, tcp)),
                move_cartesian_ptp(at(handover_target, tcp)),
            ],
            "go_to_handover": [move_cartesian_ptp(at(handover_target, tcp))],
            "go_home_with_cube": [move_joint_ptp(list(pos_config.home_position))],
            "place_cube": [
                move_cartesian_ptp(at(pos_config.cube_position, tcp)),
                move_joint_ptp(list(pos_config.home_position)),
            ],
        }

        await run_routine(controller, motion_group, tcp, commands_map[action])


async def move_to_initial_positions(
    robots: dict[str, Controller], positions: dict[str, RobotPosition]
) -> None:
    """Move all robots to their initial pickup positions"""
    tasks = []
    for robot_name, pos_config in positions.items():

        async def move_robot(robot_name=robot_name, pos_config=pos_config):
            async with robots[robot_name][pos_config.motion_group_id] as motion_group:
                tcp_names = await motion_group.tcp_names()
                tcp = tcp_names[0]

                # Move to home
                await run_routine(
                    robots[robot_name],
                    motion_group,
                    tcp,
                    [move_joint_ptp(list(pos_config.home_position))],
                )

        tasks.append(move_robot())

    await asyncio.gather(*tasks)


def calculate_handover_orientation(
    base_pos: api.models.Vector3d, handover_pos: tuple[float, ...], is_receiver: bool = False
) -> tuple[float, float, float]:
    """Calculate TCP orientation for handover using axis-angle representation"""
    direction = np.array(
        [
            handover_pos[0] - base_pos[0],
            handover_pos[1] - base_pos[1],
            0,  # Ignore Z for horizontal orientation
        ]
    )
    direction = direction / np.linalg.norm(direction)
    if not is_receiver:
        direction = -direction

    # Cross product with downward vector to get rotation axis
    rotation_axis = np.cross([0, 0, -1], direction)
    angle = np.arccos(-direction[1])  # Angle from downward

    return (
        float(rotation_axis[0] * angle),
        float(rotation_axis[1] * angle),
        float(rotation_axis[2] * angle),
    )


@nova.program(
    name="robocore",
    viewer=nova.viewers.Rerun(application_id="robocore"),
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name="fanuc",
                manufacturer=api.models.Manufacturer.FANUC,
                type="fanuc-lrmate200id_7l",
            ),
            virtual_controller(
                name="kuka", manufacturer=api.models.Manufacturer.KUKA, type="kuka-kr6_r700_2"
            ),
            virtual_controller(
                name="abb", manufacturer=api.models.Manufacturer.ABB, type="abb-irb1200_7"
            ),
            virtual_controller(
                name="yaskawa", manufacturer=api.models.Manufacturer.YASKAWA, type="yaskawa-gp7"
            ),
        ],
        cleanup_controllers=False,
    ),
)
async def main(ctx: nova.ProgramContext):
    cell = ctx.nova.cell()

    # Get robot controllers
    fanuc = await cell.controller("fanuc")
    kuka = await cell.controller("kuka")
    abb = await cell.controller("abb")
    yaskawa = await cell.controller("yaskawa")

    # Set robot mountings
    for robot, pos in [
        (fanuc, ROBOT_POSITIONS["FANUC"]),
        (kuka, ROBOT_POSITIONS["KUKA"]),
        (abb, ROBOT_POSITIONS["ABB"]),
        (yaskawa, ROBOT_POSITIONS["YASKAWA"]),
    ]:
        await ctx.nova.api.virtual_robot_setup_api.set_virtual_controller_mounting(
            cell=cell.id,
            controller=robot.id,
            motion_group=f"{pos.motion_group_id}@{robot.id}",
            coordinate_system=api.models.CoordinateSystem(
                coordinate_system="world",
                name="mounting",
                position=pos.mounting,
                orientation=pos.orientation,
                orientation_type=api.models.OrientationType.EULER_ANGLES_EXTRINSIC_XYZ,
            ),
        )

    await asyncio.sleep(3)  # Wait for setup

    robots = {"FANUC": fanuc, "KUKA": kuka, "ABB": abb, "YASKAWA": yaskawa}
    robot_sequence = ["FANUC", "KUKA", "YASKAWA", "ABB", "FANUC"]  # Complete circle
    await move_to_initial_positions(robots, ROBOT_POSITIONS)

    for i in range(len(robot_sequence) - 1):
        current_robot = robots[robot_sequence[i]]
        next_robot = robots[robot_sequence[i + 1]]
        current_pos = ROBOT_POSITIONS[robot_sequence[i]]
        next_pos = ROBOT_POSITIONS[robot_sequence[i + 1]]

        # Step 1: First robot picks up cube and moves to handover
        await asyncio.gather(
            pick_and_pass_cube(
                current_robot,
                current_pos,
                "pickup_and_handover",
                current_pos.motion_group_id,
                sync=True,
            ),
            # Step 2: Next robot moves to handover position
            pick_and_pass_cube(
                next_robot,
                current_pos,  # Use current robot's handover position
                "go_to_handover",
                next_pos.motion_group_id,
                sync=True,
            ),
        )

        # Step 3: Both robots move to home (after handover)
        await asyncio.gather(
            pick_and_pass_cube(
                current_robot,
                current_pos,
                "go_home_with_cube",
                current_pos.motion_group_id,
                sync=True,
            ),
            pick_and_pass_cube(
                next_robot, next_pos, "go_home_with_cube", next_pos.motion_group_id, sync=True
            ),
        )

        # Step 4: Next robot places cube and returns home
        await pick_and_pass_cube(next_robot, next_pos, "place_cube", next_pos.motion_group_id)

        await asyncio.sleep(1)  # Small delay between transfers


if __name__ == "__main__":
    run_program(main)
