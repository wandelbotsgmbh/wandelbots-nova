import nova
from nova import Nova, api, run_program
from nova.cell import virtual_controller
from nova.command_routines import command_routine, move_cartesian_ptp
from nova.types import Pose


def at(pose: Pose, tcp: str) -> api.models.InlinePose:
    """A routine target: ``pose`` in the world frame, reached with ``tcp``."""
    return api.models.InlinePose(
        pose=pose.to_api_model(),
        frame=api.models.WorldFrameReference(),
        tcp=tcp,
        kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
    )


async def build_and_store_collision_world(
    nova: Nova, cell_name: str, motion_group_description: api.models.MotionGroupDescription
) -> str:
    collision_components_api = nova.api.store_collision_components_api
    collision_setup_api = nova.api.store_collision_setups_api

    # Load all colliders from the JSON data
    colliders: dict[str, api.models.Collider] = {}

    # Box collider
    box_collider = api.models.Collider(
        shape=api.models.Box(
            size_x=100, size_y=50, size_z=200, shape_type="box", box_type=api.models.BoxType.FULL
        ),
        pose=api.models.Pose(position=[0, 400, 0], orientation=[0, 0, 0]),
    )
    colliders["box"] = box_collider

    # Sphere collider
    sphere_collider = api.models.Collider(
        shape=api.models.Sphere(radius=30, shape_type="sphere"),
        pose=api.models.Pose(position=[0, 200, 0], orientation=[0, 0, 0]),
    )
    colliders["sphere"] = sphere_collider

    # Cylinder collider
    cylinder_collider = api.models.Collider(
        shape=api.models.Cylinder(radius=30, height=100, shape_type="cylinder"),
        pose=api.models.Pose(position=[0, -600, 0], orientation=[0, 0, 0]),
    )
    colliders["cylinder"] = cylinder_collider

    # Capsule collider
    capsule_collider = api.models.Collider(
        shape=api.models.Capsule(radius=30, cylinder_height=100, shape_type="capsule"),
        pose=api.models.Pose(position=[0, -400, 0], orientation=[0, 0, 0]),
    )
    colliders["capsule"] = capsule_collider

    # Rectangular capsule collider
    rect_capsule_collider = api.models.Collider(
        shape=api.models.RectangularCapsule(
            radius=30,
            sphere_center_distance_x=100,
            sphere_center_distance_y=50,
            shape_type="rectangular_capsule",
        ),
        pose=api.models.Pose(position=[0, -200, 0], orientation=[0, 0, 0]),
    )
    colliders["rectangular_capsule"] = rect_capsule_collider

    # Rectangle collider
    rectangle_collider = api.models.Collider(
        shape=api.models.Rectangle(size_x=30, size_y=100, shape_type="rectangle"),
        pose=api.models.Pose(position=[0, 0, 0], orientation=[0, 0, 0]),
    )
    colliders["rectangle"] = rectangle_collider

    # Add rotated variants (x-axis 45 degrees)
    for name, collider in list(colliders.items()):
        rotated = api.models.Collider(
            shape=collider.shape,
            pose=api.models.Pose(
                position=(
                    -300,
                    collider.pose.position[1] if collider.pose and collider.pose.position else 0,
                    collider.pose.position[2] if collider.pose and collider.pose.position else 0,
                ),
                orientation=(0.7853981633974484, 0, 0),  # 45 degrees in radians
            ),
        )
        colliders[f"{name}_rot_x_45"] = rotated

    # Add rotated variants (y-axis 45 degrees)
    for name, collider in list(colliders.items()):
        if "_rot_" not in name:  # Only rotate original objects
            rotated = api.models.Collider(
                shape=collider.shape,
                pose=api.models.Pose(
                    position=(
                        300,
                        collider.pose.position[1]
                        if collider.pose and collider.pose.position
                        else 0,
                        collider.pose.position[2]
                        if collider.pose and collider.pose.position
                        else 0,
                    ),
                    orientation=(0, 0.7853981633974484, 0),  # 45 degrees in radians
                ),
            )
            colliders[f"{name}_rot_y_45"] = rotated

    # Store all colliders
    for name, collider in colliders.items():
        await collision_components_api.store_collider(
            cell=cell_name, collider=name, collider2=collider
        )

    # Define TCP collider geometry
    tool_collider = api.models.Collider(
        shape=api.models.Box(
            size_x=100, size_y=100, size_z=100, shape_type="box", box_type=api.models.BoxType.FULL
        )
    )
    await collision_components_api.store_collision_tool(
        cell=cell_name, tool="tool_box", request_body={"tool_collider": tool_collider}
    )

    # Define robot link geometries
    robot_link_colliders = await nova.api.motion_group_models_api.get_motion_group_collision_model(
        motion_group_model=motion_group_description.motion_group_model
    )
    link_chain = list(robot_link_colliders)
    robot_tool = {"tool_geometry": tool_collider}

    # Assemble scene with all colliders
    collision_setup = api.models.CollisionSetup(
        colliders=colliders, tool=robot_tool, link_chain=link_chain
    )
    setup_id = "collision_scene"
    await collision_setup_api.store_collision_setup(
        cell=cell_name, setup=setup_id, collision_setup=collision_setup
    )

    return setup_id


@nova.program(
    name="15_collison_world",
    viewer=nova.viewers.Rerun(),  # add this line for a 3D visualization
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
async def test(ctx: nova.ProgramContext):

    cell = ctx.nova.cell()
    controller = await cell.controller("ur5")
    motion_group = controller[0]

    motion_group_description = await motion_group.get_description()

    collision_setup_id = await build_and_store_collision_world(
        ctx.nova, cell.id, motion_group_description
    )

    # this is how already stored collision setups can be loaded from NOVA
    collision_setup = await ctx.nova.api.store_collision_setups_api.get_stored_collision_setup(
        cell=cell.id,  # your cell identifier, typically "cell"
        setup=collision_setup_id,  # the string key stored on the NOVA instance
    )

    tcp_names = await motion_group.tcp_names()
    tcp = tcp_names[0]
    current_pose = await motion_group.tcp_pose(tcp)
    target_pose = current_pose @ Pose((100, 0, 0, 0, 0, 0))

    # The motion group setup carries the collision setups every motion of the routine is
    # checked against.
    setup = (await motion_group.get_setup(tcp)).model_copy(
        update={"collision_setups": {collision_setup_id: collision_setup}}
    )

    routine = command_routine(
        "collision-setup",
        motion_group=motion_group.id,
        tcp=tcp,
        motion_group_setup=setup,
        start_joint_position=list(await motion_group.joints()),
        default_motion_settings=api.models.MotionSettings(
            limits_override=api.models.LimitsOverride(tcp_velocity_limit=50)
        ),
        commands=[
            move_cartesian_ptp(at(target_pose, tcp)),
            move_cartesian_ptp(at(current_pose, tcp)),
        ],
    )

    plan = await controller.plan_routine(routine)

    await controller.execute_routine(routine, plan)


if __name__ == "__main__":
    run_program(test)
