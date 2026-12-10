"""Move the `abb` robot of the cell up and down five times.

A mini example: it takes the robot where it stands and moves its TCP straight up by `STROKE` and
back down, five times, slowly. It creates no controller: `abb` must be on the cell already.

The `abb` controller may be a real robot. Before running this, make sure the robot is free to move
`STROKE` up from where it stands and that someone can stop it.
"""

import nova
from nova import run_program
from nova.actions import linear
from nova.types import MotionSettings, Pose

CONTROLLER = "abb"
STROKE = 50.0  # mm, along the world z axis
TIMES = 5
SLOW = MotionSettings(tcp_velocity_limit=50)  # mm/s


@nova.program(id="abb_up_and_down", name="ABB up and down")
async def main(ctx: nova.ProgramContext):
    motion_group = (await ctx.cell.controller(CONTROLLER))[0]
    tcp = (await motion_group.tcp_names())[0]

    down = await motion_group.tcp_pose(tcp)
    up = Pose((0, 0, STROKE, 0, 0, 0)) @ down  # the same pose, STROKE higher in world coordinates

    actions = [linear(pose, settings=SLOW) for _ in range(TIMES) for pose in (up, down)]
    await motion_group.plan_and_execute(actions, tcp)
    print(f"{motion_group.id} moved {TIMES} times {STROKE:.0f} mm up and down with TCP {tcp}")


if __name__ == "__main__":
    run_program(main)
