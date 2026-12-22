import numpy as np
import rerun as rr
import trimesh

import nova
from nova import Nova, api, run_program
from nova.cell import virtual_controller
from nova.command_routines import (
    command_routine,
    generated_motion,
    joint_position,
    move_linear,
    set_io,
)
from nova.types import Pose

"""
Simple example to demonstrate how to add a welding part to the collision world and move the robot to a two seams.

The torch is a digital output the routines switch on at the start of each seam and off at its end.
The example only plans; it prints where NOVA placed the torch switches on the planned trajectory.
"""

# The torch's digital output on the UR controller
TORCH_IO = "tool_out[0]"


def at(pose: Pose, tcp: str) -> api.models.InlinePose:
    """A routine target: ``pose`` in the world frame, reached with ``tcp``."""
    return api.models.InlinePose(
        pose=pose.to_api_model(),
        frame=api.models.WorldFrameReference(),
        tcp=tcp,
        kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
    )


async def load_and_transform_mesh(filepath: str, pose: api.models.Pose) -> trimesh.Trimesh:
    """Load mesh and transform to desired position."""
    scene: trimesh.Trimesh = trimesh.load_mesh(filepath, file_type="stl")

    # Create transformation matrix from Pose
    transform = np.eye(4)
    transform[:3, 3] = pose.position if pose.position else [0, 0, 0]
    scene.apply_transform(transform)
    return scene


async def log_mesh_to_rerun(scene: trimesh.Trimesh) -> None:
    """Log mesh to rerun visualization."""
    vertices = scene.vertices
    faces = scene.faces
    vertex_normals = scene.vertex_normals
    vertex_colors = np.ones((len(vertices), 3), dtype=np.float32)

    rr.log(
        "motion/welding_benchmark",
        rr.Mesh3D(
            vertex_positions=vertices,
            triangle_indices=faces,
            vertex_normals=vertex_normals,
            albedo_factor=vertex_colors,
        ),
        static=True,
    )


async def add_mesh_to_collision_world(
    collision_api, cell_name: str, scene: trimesh.Trimesh, collider_name: str = "welding_part"
) -> api.models.Collider:
    """Add mesh as convex hull to collision world."""
    # Create convex hull
    convex_hull = scene.convex_hull

    # Create collider from convex hull vertices
    mesh_collider = api.models.Collider(
        shape=api.models.ConvexHull(
            vertices=convex_hull.vertices.tolist(), shape_type="convex_hull"
        ),
        margin=10,  # add 10mm margin to the convex hull
    )

    await collision_api.store_collider(
        cell=cell_name, collider=collider_name, collider2=mesh_collider
    )
    return mesh_collider


async def build_collision_world(
    nova: Nova,
    cell_name: str,
    motion_group_description: api.models.MotionGroupDescription,
    additional_colliders: dict = {},
) -> str:
    """Build collision world with robot, environment and optional additional colliders.

    Args:
        nova: Nova instance
        cell_name: Name of the cell
        motion_group_description: Motion group description
        additional_colliders: Optional dictionary of additional colliders to add
    """
    collision_api = nova._api_client.store_collision_components_api
    scene_api = nova._api_client.store_collision_setups_api

    # define robot base
    base_collider = api.models.Collider(
        shape=api.models.Cylinder(radius=200, height=300, shape_type="cylinder"),
        pose=api.models.Pose(position=[0, 0, -155], orientation=[0, 0, 0]),
    )
    await collision_api.store_collider(cell=cell_name, collider="base", collider2=base_collider)

    # define floor
    floor_collider = api.models.Collider(
        shape=api.models.Box(
            size_x=2000, size_y=2000, size_z=10, shape_type="box", box_type=api.models.BoxType.FULL
        ),
        pose=api.models.Pose(position=[0, 0, -310], orientation=[0, 0, 0]),
    )
    await collision_api.store_collider(cell=cell_name, collider="floor", collider2=floor_collider)

    # define TCP collider geometry
    tool_collider = api.models.Collider(
        shape=api.models.Box(
            size_x=5, size_y=5, size_z=100, shape_type="box", box_type=api.models.BoxType.FULL
        ),
        pose=api.models.Pose(position=[0, 0, 50], orientation=[0, 0, 0]),
    )
    await collision_api.store_collision_tool(
        cell=cell_name, tool="tool_box", request_body={"tool_collider": tool_collider}
    )

    # Prepare colliders dictionary
    colliders = {"base": base_collider, "floor": floor_collider}

    # Add additional colliders if provided
    if additional_colliders:
        colliders.update(additional_colliders)

    # assemble scene
    robot_link_colliders = await nova.api.motion_group_models_api.get_motion_group_collision_model(
        motion_group_model=motion_group_description.motion_group_model
    )
    link_chain = list(robot_link_colliders)
    robot_tool = {"tool_geometry": tool_collider}

    collision_setup = api.models.CollisionSetup(
        colliders=colliders, tool=robot_tool, link_chain=link_chain
    )
    setup_id = "collision_scene"
    await scene_api.store_collision_setup(
        cell=cell_name, setup=setup_id, collision_setup=collision_setup
    )
    return setup_id


async def calculate_seam_poses(mesh_pose: api.models.Pose) -> tuple[Pose, Pose, Pose, Pose]:
    """Calculate seam poses relative to the mesh pose using @ operator.

    Args:
        mesh_pose: Position and orientation of the welding piece
    Returns:
        tuple containing start and end poses for both seams
    """
    # Convert mesh_pose to Pose for @ operator usage
    mesh_transform = Pose(mesh_pose)

    # Define seams in local coordinates (relative to mesh center)
    local_seam1_start = Pose((150, -6, 3, -np.pi / 2 - np.pi / 4, 0, 0))  # -135° around X
    local_seam1_end = Pose((30, -6, 3, -np.pi / 2 - np.pi / 4, 0, 0))
    local_seam2_start = Pose((150, 6, 3, np.pi / 2 + np.pi / 4, 0, 0))  # 135° around X
    local_seam2_end = Pose((30, 6, 3, np.pi / 2 + np.pi / 4, 0, 0))

    # Transform to global coordinates using @ operator
    seam1_start = mesh_transform @ local_seam1_start
    seam1_end = mesh_transform @ local_seam1_end
    seam2_start = mesh_transform @ local_seam2_start
    seam2_end = mesh_transform @ local_seam2_end

    return seam1_start, seam1_end, seam2_start, seam2_end


@nova.program(
    name="14_welding_example",
    # viewer=nova.viewers.Rerun(application_id="14_welding_example", show_collision_link_chain=True),
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name="ur10e-welding",
                manufacturer=api.models.Manufacturer.UNIVERSALROBOTS,
                type="universalrobots-ur10e",
            )
        ],
        cleanup_controllers=False,
    ),
)
async def test(ctx: nova.ProgramContext):
    # Define position for the welding part
    mesh_pose = api.models.Pose(
        position=[500, 0, -300], orientation=[0, 0, 0]
    )  # in front of robot, on floor

    # Load and transform mesh
    scene = await load_and_transform_mesh(
        "nova_rerun_bridge/example_data/Welding_Benchmark_USA_01.stl", mesh_pose
    )

    # Log to rerun
    await log_mesh_to_rerun(scene)

    cell = ctx.nova.cell()
    controller = await cell.controller("ur10e-welding")
    # Plan for the flange with the torch offset applied to the targets: adding a torch TCP
    # would restart the virtual robot.
    tcp_name = "Flange"
    flange_from_torch = ~Pose((0, 0, 100, 0, 0, 0))

    # Connect to the controller and activate motion groups
    motion_group = controller[0]
    motion_group_description = await motion_group.get_description()

    # Add mesh to collision world
    mesh_collider = await add_mesh_to_collision_world(
        collision_api=ctx.nova.api.store_collision_components_api, cell_name=cell.id, scene=scene
    )

    # Build collision world with welding part included
    collision_setup_id = await build_collision_world(
        ctx.nova,
        cell.id,
        motion_group_description,
        additional_colliders={"welding_part": mesh_collider},
    )
    setup_api = ctx.nova.api.store_collision_setups_api
    collision_setup = await setup_api.get_stored_collision_setup(
        cell=cell.id, setup=collision_setup_id
    )
    # Calculate seam positions based on mesh pose
    seam1_start, seam1_end, seam2_start, seam2_end = (
        seam @ flange_from_torch for seam in await calculate_seam_poses(mesh_pose)
    )

    # Define approach offset in local coordinates
    approach_offset = Pose((0, 0, -60, 0, 0, 0))

    # Create approach and departure poses using @ operator
    seam1_approach = seam1_start @ approach_offset
    seam1_departure = seam1_end @ approach_offset
    seam2_approach = seam2_start @ approach_offset
    seam2_departure = seam2_end @ approach_offset

    # Collision-free moves between the seams, welding along them with a blended linear move
    def collision_free(
        target: api.models.PoseRef, algorithm: api.models.CollisionFreeAlgorithm
    ) -> api.models.GeneratedPathMotionCommand:
        return generated_motion(
            target,
            api.models.MotionGenerator(algorithm=algorithm),
            settings=api.models.MotionSettings(
                limits_override=api.models.LimitsOverride(tcp_velocity_limit=500)
            ),
        )

    weld = api.models.MotionSettings(
        limits_override=api.models.LimitsOverride(tcp_velocity_limit=30),
        blending=api.models.BlendingPosition(position_zone_radius=10),
    )

    # A routine checks every motion against the collision setups of its motion group setup.
    # The torch touches the part while welding, so the moves between the seams are planned with
    # the collision setup and the seams without it, each phase starting where the last one ended.
    setup = await motion_group.get_setup(tcp_name)
    checked = setup.model_copy(update={"collision_setups": {collision_setup_id: collision_setup}})
    home = [0, -np.pi / 2, np.pi / 2, 0, 0, 0]

    async def plan(
        name: str,
        start: list[float],
        commands: list[api.models.Command],
        motion_group_setup: api.models.MotionGroupSetup,
    ) -> list[float]:
        """Let NOVA plan a phase from ``start``; returns the joints it ends at."""
        planned = await controller.plan_routine(
            command_routine(
                name,
                motion_group=motion_group.id,
                tcp=tcp_name,
                motion_group_setup=motion_group_setup,
                start_joint_position=start,
                commands=commands,
            )
        )
        assert planned.joint_trajectory is not None
        # The plan says where on the trajectory each command happens, e.g. the torch switches
        for placed in planned.commands:
            if isinstance(placed.command, api.models.SetIOCommand):
                state = "on" if placed.command.io_value.value else "off"
                print(f"{name}: torch {state} at location {placed.location:.2f}")
        return list(planned.joint_trajectory.joint_positions[-1])

    # First seam
    joints = await plan(
        "to-seam-1",
        home,
        [collision_free(at(seam1_approach, tcp_name), api.models.MidpointInsertionAlgorithm())],
        checked,
    )

    def seam(start: Pose, end: Pose, departure: Pose) -> list[api.models.Command]:
        """Weld from ``start`` to ``end``, with the torch on from the seam start to the seam end."""
        return [
            move_linear(at(start, tcp_name), settings=weld),
            set_io(TORCH_IO, True),  # at the seam start, when the weld motion begins
            move_linear(at(end, tcp_name), settings=weld),
            set_io(TORCH_IO, False),  # at the seam end
            move_linear(at(departure, tcp_name), settings=weld),
        ]

    joints = await plan("seam-1", joints, seam(seam1_start, seam1_end, seam1_departure), setup)
    # Move to second seam
    joints = await plan(
        "to-seam-2",
        joints,
        [collision_free(at(seam2_approach, tcp_name), api.models.RRTConnectAlgorithm())],
        checked,
    )
    joints = await plan("seam-2", joints, seam(seam2_start, seam2_end, seam2_departure), setup)
    await plan(
        "to-home",
        joints,
        [collision_free(joint_position(home), api.models.RRTConnectAlgorithm())],
        checked,
    )


if __name__ == "__main__":
    run_program(test)
