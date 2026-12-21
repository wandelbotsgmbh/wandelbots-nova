import asyncio

import numpy as np
import rerun as rr

import nova
from nova import Nova, api, run_program
from nova.cell import virtual_controller
from nova.command_routines import (
    CommandRoutineError,
    command_routine,
    generated_motion,
    move_cartesian_ptp,
)
from nova.program import ProgramPreconditions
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


async def build_collision_world(
    nova: Nova, cell_name: str, motion_group_description: api.models.MotionGroupDescription
) -> str:
    store_collision_components_api = nova.api.store_collision_components_api
    store_collision_setups_api = nova.api.store_collision_setups_api
    motion_group_models_api = nova.api.motion_group_models_api

    motion_group_model = motion_group_description.motion_group_model

    # define annoying obstacle
    sphere_collider_lower = api.models.Collider(
        shape=api.models.Sphere(radius=500, shape_type="sphere"),
        pose=api.models.Pose(position=[-100, -800, 200], orientation=[0, 0, 0]),
    )
    sphere_collider_upper = api.models.Collider(
        shape=api.models.Sphere(radius=500, shape_type="sphere"),
        pose=api.models.Pose(position=[0, 0, 1500], orientation=[0, 0, 0]),
    )
    sphere_collider_side = api.models.Collider(
        shape=api.models.Sphere(radius=400, shape_type="sphere"),
        pose=api.models.Pose(position=[-1000, -700, 1000], orientation=[0, 0, 0]),
    )
    sphere_collider_small = api.models.Collider(
        shape=api.models.Sphere(radius=300, shape_type="sphere"),
        pose=api.models.Pose(position=[600, -700, 200], orientation=[0, 0, 0]),
    )

    wall_collider = api.models.Collider(
        shape=api.models.Box(
            size_x=10000,
            size_y=10,
            size_z=10000,
            shape_type="box",
            box_type=api.models.BoxType.FULL,
        ),
        pose=api.models.Pose(position=[0, 700, 0], orientation=[0, 0, 0]),
    )
    await store_collision_components_api.store_collider(
        cell=cell_name, collider="annoying_obstacle", collider2=sphere_collider_lower
    )

    ## define TCP collider geometry
    # tool_collider = api.models.Collider(
    #    shape=api.models.Box(
    #        size_x=100,
    #        size_y=100,
    #        size_z=100,
    #        shape_type="box",
    #        box_type=api.models.BoxType.FULL,
    #    )
    # )
    # await store_collision_components_api.store_collision_tool(
    #    cell=cell_name, tool="tool_box", request_body={"tool_collider": tool_collider}
    # )

    # define robot link geometries
    robot_link_colliders = await motion_group_models_api.get_motion_group_collision_model(
        motion_group_model=motion_group_model
    )
    await store_collision_components_api.store_collision_link_chain(
        cell=cell_name, link_chain="robot_links", collider=robot_link_colliders
    )

    # assemble scene
    collision_setup = api.models.CollisionSetup(
        colliders={
            "sphere_lower": sphere_collider_lower,
            "sphere_upper": sphere_collider_upper,
            "sphere_small": sphere_collider_small,
            "wall": wall_collider,
            "sphere_side": sphere_collider_side,
        },
        link_chain=list(robot_link_colliders),
    )
    scene_id = "collision_scene"
    await store_collision_setups_api.store_collision_setup(
        cell=cell_name, setup="collision_scene", collision_setup=collision_setup
    )
    return scene_id


@nova.program(
    viewer=nova.viewers.Rerun(),
    preconditions=ProgramPreconditions(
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
async def collision_free_p2p(ctx: nova.ProgramContext) -> None:
    """
    Example of planning a collision free PTP motion. A sphere is placed in the robot's path and the robot uses collision free p2p to move around it.
    """
    nova = ctx.nova
    cell = nova.cell()
    controller = await cell.controller("kuka-kr16-r2010")

    await nova.api.virtual_robot_setup_api.set_virtual_controller_mounting(
        cell="cell",
        controller=controller.id,
        motion_group=f"0@{controller.id}",
        coordinate_system=api.models.CoordinateSystem(
            name="mounting",
            coordinate_system="world",
            position=[0, 0, 0],
            orientation=[0, 0, 0],
            orientation_type=api.models.OrientationType.EULER_ANGLES_EXTRINSIC_XYZ,
        ),
    )

    # NC-1047
    await asyncio.sleep(5)

    # Connect to the controller and activate motion groups
    motion_group = controller[0]
    tcp = "Flange"

    motion_group_description: api.models.MotionGroupDescription = (
        await motion_group.get_description()
    )
    collision_scene_id = await build_collision_world(nova, "cell", motion_group_description)
    store_collision_setups_api = nova.api.store_collision_setups_api
    collision_setup = await store_collision_setups_api.get_stored_collision_setup(
        cell="cell", setup=collision_scene_id
    )
    setup = await motion_group.get_setup(tcp)
    start_joints = [0, -np.pi / 2, np.pi / 2, 0, 0, 0]

    def routine(
        name: str,
        start: list[float],
        commands: list[api.models.Command],
        scene: api.models.CollisionSetup | None = None,
    ):
        """A routine planned from ``start``; ``scene`` is the collision setup it is checked against."""
        return command_routine(
            name,
            motion_group=motion_group.id,
            tcp=tcp,
            motion_group_setup=setup.model_copy(
                update={"collision_setups": {collision_scene_id: scene} if scene else None}
            ),
            start_joint_position=start,
            commands=commands,
        )

    # Use default planner to move to the right of the sphere
    home = await motion_group.tcp_pose(tcp)
    plan = await controller.plan_routine(
        routine(
            "to-the-right",
            start_joints,
            [
                move_cartesian_ptp(at(home, tcp), settings=speed(200)),
                move_cartesian_ptp(
                    at(Pose((1000, -400, 200, np.pi, 0, 0)), tcp), settings=speed(200)
                ),
            ],
        )
    )
    assert plan.joint_trajectory is not None
    right_of_sphere = list(plan.joint_trajectory.joint_positions[-1])

    target_pose = Pose((-1500, -400, 200, np.pi, 0, 0))
    rr.log(
        "motion/target_",
        rr.Points3D([target_pose.position.to_tuple()], radii=[10], colors=[(0, 255, 0)]),
    )

    # Use default planner to move to the left of the sphere -> this will collide
    # only plan don't move
    try:
        await controller.plan_routine(
            routine(
                "through-the-sphere",
                right_of_sphere,
                [move_cartesian_ptp(at(target_pose, tcp), settings=speed(200))],
                scene=collision_setup,
            )
        )
    except CommandRoutineError as e:
        print(f"Planning failed, we continue with the collision avoidance: {e}")

    # Plan collision free PTP motion around the sphere
    await controller.plan_routine(
        routine(
            "around-the-sphere",
            right_of_sphere,
            [
                generated_motion(
                    at(target_pose, tcp),
                    api.models.MotionGenerator(
                        algorithm=api.models.RRTConnectAlgorithm()
                        # optionally enforce a tcp orientation
                        # constraint=api.models.DirectionConstraint(
                        #     world=[0.0, 0.0, 1.0], tcp=[0.0, 0.0, -1.0], tolerance=0.05
                        # ),
                    ),
                    settings=speed(30),
                )
            ],
            scene=collision_setup,
        )
    )


if __name__ == "__main__":
    run_program(collision_free_p2p)
