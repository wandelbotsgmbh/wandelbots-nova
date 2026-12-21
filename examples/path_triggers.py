"""
Example: Path triggers ("Bahnschaltpunkte") for IO writes within a motion.

A path trigger lets you fire a ``set_io`` at a precise point on the planned path
*within* a motion, instead of only at the motion-command boundaries.

Place the ``set_io`` directly *after* the motion it belongs to. Without a trigger it fires
at that boundary, i.e. when the motion has reached its target. With a trigger it fires inside
the motion, measured from the motion's start or back from its target:

- ``at_time(0.3, PREVIOUS)``          -> 0.3 s after the motion starts
- ``at_distance(50, PREVIOUS)``       -> 50 mm of TCP travel after the motion starts
- ``at_time(0.3, NEXT)``              -> 0.3 s before the motion reaches its target
- ``at_distance(50, NEXT)``           -> 50 mm of TCP travel before the target
- ``at_path_fraction(0.5)``           -> halfway through the motion (fraction in [0, 1))

NOVA places the triggers when it plans the routine; the plan says where each command
happens on the trajectory.

This example provisions a virtual KUKA and pulses a single controller digital output
at several points along a square-ish path so you can observe the output toggling as
the robot moves. Adjust ``TRIGGER_IO`` to a digital output that exists on your
controller.

Prerequisites:
- A NOVA instance (see .env / NOVA_API, NOVA_ACCESS_TOKEN)
- Run this example script:
    PYTHONPATH=. uv run python examples/path_triggers.py
"""

import nova
from nova import api, run_program
from nova.cell import virtual_controller
from nova.command_routines import (
    at_distance,
    at_path_fraction,
    at_time,
    command_routine,
    move_cartesian_ptp,
    move_joint_ptp,
    set_io,
)
from nova.types import Pose

CONTROLLER_NAME = "kuka"

# Digital output that gets pulsed by the path triggers. Adjust to an output that
# exists on your controller (KUKA controllers expose e.g. "OUT#1").
TRIGGER_IO = "OUT#1"

# A trigger counts from the motion's start (the boundary with the PREVIOUS motion) or back from
# its target (the boundary with the NEXT one).
PREVIOUS = api.models.AtReference.PREVIOUS
NEXT = api.models.AtReference.NEXT

virtual_kuka = virtual_controller(
    name=CONTROLLER_NAME, manufacturer=api.models.Manufacturer.KUKA, type="kuka-kr240_r2900"
)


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


@nova.program(
    id="path_triggers",
    name="Path Triggers",
    # viewer=nova.viewers.Rerun(),  # uncomment for a 3D visualization
    preconditions=nova.ProgramPreconditions(controllers=[virtual_kuka], cleanup_controllers=False),
)
async def main(ctx: nova.ProgramContext) -> None:
    cell = ctx.cell
    controller = await cell.controller(CONTROLLER_NAME)
    motion_group = controller[0]

    normal = speed(100)
    fast = speed(250)

    tcp = (await motion_group.tcp_names())[0]
    home_joints = list(await motion_group.joints())
    home_pose = await motion_group.tcp_pose(tcp)

    # Four corners of a square in the home pose's local frame.
    p1 = home_pose @ Pose((150, 0, 0, 0, 0, 0))
    p2 = home_pose @ Pose((150, 150, 0, 0, 0, 0))
    p3 = home_pose @ Pose((0, 150, 0, 0, 0, 0))

    # Every set_io with a trigger belongs to the motion before it in this list.
    routine = command_routine(
        "path-triggers",
        motion_group=motion_group.id,
        tcp=tcp,
        motion_group_setup=await motion_group.get_setup(tcp),
        start_joint_position=home_joints,
        commands=[
            move_joint_ptp(home_joints, settings=normal),
            # No trigger: fires at the boundary, right when the home -> p1 move starts.
            set_io(TRIGGER_IO, False),
            # --- home -> p1: raise the output 0.3 s after the move starts.
            move_cartesian_ptp(at(p1, tcp), settings=fast),
            set_io(TRIGGER_IO, True, at=at_time(0.3, PREVIOUS)),
            # --- p1 -> p2: drop it 50 mm into the move.
            move_cartesian_ptp(at(p2, tcp), settings=fast),
            set_io(TRIGGER_IO, False, at=at_distance(50, PREVIOUS)),
            # --- p2 -> p3: raise it 50 mm before reaching p3.
            move_cartesian_ptp(at(p3, tcp), settings=fast),
            set_io(TRIGGER_IO, True, at=at_distance(50, NEXT)),
            # --- p3 -> home: drop it halfway, raise it 0.3 s before arriving home.
            move_joint_ptp(home_joints, settings=normal),
            set_io(TRIGGER_IO, False, at=at_path_fraction(0.5)),
            set_io(TRIGGER_IO, True, at=at_time(0.3, NEXT)),
        ],
    )

    print("Planning routine with path-triggered IO writes...")
    plan = await controller.plan_routine(routine)
    for index, command in enumerate(plan.commands):
        if isinstance(command.command, api.models.SetIOCommand):
            print(f"  command {index} (set_io) at location {command.location:.2f}")

    print("Executing... watch", TRIGGER_IO, "toggle along the path.")
    await controller.execute_routine(routine, plan)
    print("Done.")


if __name__ == "__main__":
    run_program(main)
