"""
Example: a motion-enable signal per robot — the robot moves only while its IO reads True.

A ``pause_on_io`` command in a command routine gives the robot controller an IO condition to
watch while it runs the routine. While the condition holds, the controller pauses the robot
gracefully on path, and once the condition clears the robot drives on, so the routine's run
completes only when the whole path is traversed.

The fail-safe form of that condition pauses while the signal reads False: the robot is allowed
to move while the signal reads True and pauses as soon as it reads False. A PLC drops the signal
to stop the robot — and a broken wire or a lost Profinet connection reads False as well, so the
robot stops in that case too. The robot resumes once the signal is back.

The signal is per motion group: give every robot its own signal to stop them individually,
or the same signal to several robots to stop them together. Both controller IOs
(``IOOrigin.CONTROLLER``) and bus IOs such as Profinet variables (``IOOrigin.BUS_IO``) work.

This example runs two virtual robots (KUKA + UR), each enabled by its own controller
output, and drives the signals from a second task while they move: first only the KUKA
loses its enable, then both, then both get it back and finish.

Prerequisites:
- A NOVA instance (see .env / NOVA_API, NOVA_ACCESS_TOKEN)
- Run this example script:
    PYTHONPATH=. uv run python examples/pause_on_signal.py
"""

import asyncio
from math import pi

from nova import Controller, ProgramContext, api, program, run_program
from nova.cell import virtual_controller
from nova.command_routines import command_routine, io_value, move_joint_ptp, pause_on_io
from nova.program import ProgramPreconditions

KUKA = "kuka-pause-example"
UR = "ur-pause-example"
# One enable signal per robot — here a digital output of each controller; a Profinet
# variable with ``IOOrigin.BUS_IO`` works the same way.
ENABLE_IO = {KUKA: "OUT#900", UR: "digital_out[0]"}


def pause_while_disabled(io: str) -> api.models.PauseOnIOCommand:
    """Pause the robot while ``io`` reads False, from the start of the routine on."""
    return pause_on_io(
        api.models.IOConditionExpression(
            io=io_value(io, False),
            comparator=api.models.Comparator.COMPARATOR_EQUALS,
            io_origin=api.models.IOOrigin.CONTROLLER,
        )
    )


async def operator(kuka, ur) -> None:
    """Stand in for the PLC / the person responsible for the cell."""
    await asyncio.sleep(3.0)
    print("operator: dropping the KUKA's enable signal — it stops, the UR keeps moving")
    await kuka.write(ENABLE_IO[KUKA], False)
    await asyncio.sleep(3.0)
    print("operator: dropping the UR's enable signal too — both stopped")
    await ur.write(ENABLE_IO[UR], False)
    await asyncio.sleep(3.0)
    print("operator: enable signals back — both resume")
    await kuka.write(ENABLE_IO[KUKA], True)
    await ur.write(ENABLE_IO[UR], True)


@program(
    name="pause_on_signal",
    preconditions=ProgramPreconditions(
        controllers=[
            virtual_controller(
                name=KUKA,
                manufacturer=api.models.Manufacturer.KUKA,
                type="kuka-kr6_r700_sixx",
                position=[0.0, -pi / 2, -pi / 2, 0.0, 0.0, 0.0, 0.0],
            ),
            virtual_controller(
                name=UR,
                manufacturer=api.models.Manufacturer.UNIVERSALROBOTS,
                type="universalrobots-ur10e",
                position=[pi / 2, -pi / 2, pi / 2, 0.0, pi / 2, 0.0, 0.0],
            ),
        ],
        cleanup_controllers=False,
    ),
)
async def main(ctx: ProgramContext):
    cell = ctx.cell
    kuka = await cell.controller(KUKA)
    ur = await cell.controller(UR)
    # Enable both robots before they start; with the signal low a robot would wait at
    # the start of its trajectory until it is allowed to move.
    await kuka.write(ENABLE_IO[KUKA], True)
    await ur.write(ENABLE_IO[UR], True)

    slow = api.models.MotionSettings(
        limits_override=api.models.LimitsOverride(tcp_velocity_limit=30)
    )

    async def move(controller: Controller):
        motion_group = controller[0]
        joints = list(await motion_group.joints())
        target = list(joints)
        target[0] += 1.0
        routine = command_routine(
            "pause-on-signal",
            motion_group=motion_group.id,
            tcp="Flange",
            motion_group_setup=await motion_group.get_setup("Flange"),
            start_joint_position=joints,
            commands=[
                # Pause while the signal is low and drive on once it is back.
                pause_while_disabled(ENABLE_IO[controller.id]),
                move_joint_ptp(target, settings=slow),
            ],
        )
        await controller.execute_routine(routine)
        print(f"{controller.id}: routine finished")

    await asyncio.gather(move(kuka), move(ur), operator(kuka, ur))


if __name__ == "__main__":
    run_program(main)
