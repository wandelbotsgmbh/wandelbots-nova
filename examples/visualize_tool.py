import asyncio

import nova
from nova import api, run_program
from nova.cell import virtual_controller
from nova.command_routines import command_routine, move_cartesian_ptp, move_joint_ptp
from nova.types import Pose

TOOL_ASSET = "nova_rerun_bridge/example_data/tool.stl"
robot_tcp_data = api.models.RobotTcpData(
    name="vacuum",
    position=[0, -80, 340],
    orientation=[0, 0, 0],
    orientation_type=api.models.OrientationType.ROTATION_VECTOR,
)


@nova.program(
    name="visualize_tool",
    viewer=nova.viewers.Rerun(application_id="visualize-tool", tcp_tools={"vacuum": TOOL_ASSET}),
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name="ur10",
                manufacturer=api.models.Manufacturer.UNIVERSALROBOTS,
                type="universalrobots-ur10e",
            )
        ],
        cleanup_controllers=True,
    ),
)
async def test(ctx: nova.ProgramContext):
    cell = ctx.nova.cell()
    controller = await cell.controller("ur10")

    # Connect to the controller and activate motion groups
    motion_group_idx = 0
    async with controller[motion_group_idx] as motion_group:
        # Define home
        home_joints = await motion_group.joints()

        # Define new TCP on virtual robot
        tcp_id = robot_tcp_data.name
        await ctx.nova.api.virtual_robot_setup_api.add_virtual_controller_tcp(
            cell=cell.id,
            controller=controller.id,
            motion_group=motion_group.id,
            tcp=tcp_id,
            robot_tcp_data=robot_tcp_data,
        )

        # Adding a TCP restarts the virtual robot: until it is back, NOVA rejects requests for
        # the motion group or reports its state without the new TCP. Wait for the TCP.
        async with asyncio.timeout(120):
            while True:
                try:
                    await motion_group.tcp_pose(tcp_id)
                    break
                except (api.ApiException, KeyError):
                    await asyncio.sleep(0.5)

        tcps = await motion_group.tcps()
        print(tcps)

        # Get current TCP pose and offset it slightly along the x-axis
        current_pose = await motion_group.tcp_pose(tcp_id)
        target_pose = current_pose @ Pose((0, 0, 1, 0, 0, 0))

        routine = command_routine(
            "visualize-tool",
            motion_group=motion_group.id,
            tcp=tcp_id,
            motion_group_setup=await motion_group.get_setup(tcp_id),
            start_joint_position=list(home_joints),
            commands=[
                move_joint_ptp(list(home_joints)),
                move_cartesian_ptp(
                    api.models.InlinePose(
                        pose=target_pose.to_api_model(),
                        frame=api.models.WorldFrameReference(),
                        tcp=tcp_id,
                        kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
                    )
                ),
                move_joint_ptp(list(home_joints)),
            ],
        )
        # The viewer draws the planned routine with the tool mesh on the "vacuum" TCP
        await controller.plan_routine(routine)


if __name__ == "__main__":
    run_program(test)
