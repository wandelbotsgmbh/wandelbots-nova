"""
This example demonstrates a handover between four different robots brands.
Each robot picks up a cube and passes it to the next robot in the sequence.

All robots are operating in the world coordinate system.
"""

import asyncio
from dataclasses import dataclass
from math import pi

import numpy as np
from scipy.spatial.transform import Rotation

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


@dataclass
class Step:
    """A planned routine of one robot, ready to run."""

    controller: Controller
    routine: CommandRoutine
    plan: api.models.PlanCommandRoutineResponse


async def plan_step(
    controller: Controller, motion_group_id: int, commands: list[api.models.Command], tcp: str
) -> Step:
    """Let NOVA plan ``commands`` for the robot, starting where it is now; nothing moves."""
    motion_group = controller[motion_group_id]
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
    return Step(controller, routine, await controller.plan_routine(routine))


async def run_together(*steps: Step) -> None:
    """Run the planned steps of several robots at the same time and wait until all are done.

    They were planned before, so the robots start at once, not one planning time apart. If one
    run fails, the task group cancels the others, which stops those robots too.
    """
    async with asyncio.TaskGroup() as group:
        for step in steps:
            group.create_task(step.controller.execute_routine(step.routine, step.plan))


async def pick_and_pass_cube(
    controller: Controller, pos_config: RobotPosition, action: str, motion_group_id: int = 0
) -> Step:
    """Plan the routine of one robot for ``action`` of the cube handover."""
    tcp = (await controller[motion_group_id].tcp_names())[0]

    # Calculate handover position with orientation
    handover_pos = list(pos_config.handover_position)
    if action in ["pickup_and_handover", "go_to_handover"]:
        handover_pos[3:] = calculate_handover_orientation(
            pos_config.mounting, tuple(handover_pos), is_receiver=(action == "go_to_handover")
        )
    handover_target = tuple(handover_pos)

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
    return await plan_step(controller, motion_group_id, commands_map[action], tcp)


async def move_to_initial_positions(
    robots: dict[str, Controller], positions: dict[str, RobotPosition]
) -> None:
    """Move all robots home, all at the same time."""

    async def go_home(name: str, pos: RobotPosition) -> Step:
        tcp = (await robots[name][pos.motion_group_id].tcp_names())[0]
        return await plan_step(
            robots[name], pos.motion_group_id, [move_joint_ptp(list(pos.home_position))], tcp
        )

    steps = await asyncio.gather(*(go_home(name, pos) for name, pos in positions.items()))
    await run_together(*steps)


def is_mounted(description: api.models.MotionGroupDescription, pos: RobotPosition) -> bool:
    """Whether the robot reports ``pos``'s mounting and its TCPs, i.e. is up with it."""
    mounting = description.mounting
    if mounting is None or not description.tcps:
        return False
    orientation = Rotation.from_rotvec(list(mounting.orientation)).as_matrix()
    return bool(
        np.allclose(list(mounting.position), pos.mounting, atol=1e-3)
        and np.allclose(
            orientation, Rotation.from_euler("xyz", pos.orientation).as_matrix(), atol=1e-6
        )
    )


async def mount(
    ctx: nova.ProgramContext, cell_id: str, robot: Controller, pos: RobotPosition
) -> None:
    """Mount ``robot`` at ``pos`` unless it is mounted there, and wait until it is back."""
    motion_group = robot[pos.motion_group_id]
    if is_mounted(await motion_group.get_description(), pos):
        return
    await ctx.nova.api.virtual_robot_setup_api.set_virtual_controller_mounting(
        cell=cell_id,
        controller=robot.id,
        motion_group=motion_group.id,
        coordinate_system=api.models.CoordinateSystem(
            coordinate_system="world",
            name="mounting",
            position=pos.mounting,
            orientation=pos.orientation,
            orientation_type=api.models.OrientationType.EULER_ANGLES_EXTRINSIC_XYZ,
        ),
    )
    async with asyncio.timeout(120):
        while True:
            await asyncio.sleep(1)
            try:
                if is_mounted(await motion_group.get_description(), pos):
                    return
            except api.ApiException:
                pass  # restarting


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
                type="fanuc-lr_mate_200iD7L",
            ),
            virtual_controller(
                name="kuka", manufacturer=api.models.Manufacturer.KUKA, type="kuka-kr6_r700_2"
            ),
            virtual_controller(
                name="abb", manufacturer=api.models.Manufacturer.ABB, type="abb-irb1200_07_7"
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

    # Set robot mountings. A new mounting restarts the virtual robot, so it is written only when
    # it differs, and then the robot is waited for until it reports the new mounting.
    await asyncio.gather(
        mount(ctx, cell.id, fanuc, ROBOT_POSITIONS["FANUC"]),
        mount(ctx, cell.id, kuka, ROBOT_POSITIONS["KUKA"]),
        mount(ctx, cell.id, abb, ROBOT_POSITIONS["ABB"]),
        mount(ctx, cell.id, yaskawa, ROBOT_POSITIONS["YASKAWA"]),
    )

    robots = {"FANUC": fanuc, "KUKA": kuka, "ABB": abb, "YASKAWA": yaskawa}
    robot_sequence = ["FANUC", "KUKA", "YASKAWA", "ABB", "FANUC"]  # Complete circle
    await move_to_initial_positions(robots, ROBOT_POSITIONS)

    for i in range(len(robot_sequence) - 1):
        current_robot = robots[robot_sequence[i]]
        next_robot = robots[robot_sequence[i + 1]]
        current_pos = ROBOT_POSITIONS[robot_sequence[i]]
        next_pos = ROBOT_POSITIONS[robot_sequence[i + 1]]

        # Steps 1 and 2: the first robot picks up the cube and moves to the handover, while the
        # next robot moves to the handover position (the current robot's)
        await run_together(
            *await asyncio.gather(
                pick_and_pass_cube(
                    current_robot, current_pos, "pickup_and_handover", current_pos.motion_group_id
                ),
                pick_and_pass_cube(
                    next_robot, current_pos, "go_to_handover", next_pos.motion_group_id
                ),
            )
        )

        # Step 3: Both robots move to home (after handover)
        await run_together(
            *await asyncio.gather(
                pick_and_pass_cube(
                    current_robot, current_pos, "go_home_with_cube", current_pos.motion_group_id
                ),
                pick_and_pass_cube(
                    next_robot, next_pos, "go_home_with_cube", next_pos.motion_group_id
                ),
            )
        )

        # Step 4: Next robot places cube and returns home
        place = await pick_and_pass_cube(
            next_robot, next_pos, "place_cube", next_pos.motion_group_id
        )
        await next_robot.execute_routine(place.routine, place.plan)

        await asyncio.sleep(1)  # Small delay between transfers


if __name__ == "__main__":
    run_program(main)
