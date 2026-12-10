"""Upload the CommandRoutines of the command routine examples to the dataset service.

Each example becomes one dataset with one routine per robot, built by the example's own functions,
so the stored routines are the ones the example runs:

| Dataset                        | Example                                         |
| ------------------------------ | ----------------------------------------------- |
| `sync-two-robots`              | `command_routine_sync_two_robots.py`            |
| `sync-two-motion-groups`       | `command_routine_sync_two_motion_groups.py`     |
| `handover-line`                | `command_routine_handover_line.py`              |
| `handover-line-collision-free` | `command_routine_handover_line_collision_free.py` |

Each dataset also holds the poses of its routines, per robot: `<robot>-start`, where the tool is at
the routine's start joints, and `<robot>-end-<n>`, where motion n ends (`<robot>` is e.g.
`kuka-pair-1` for `1@kuka-pair`). The routines refer to these poses instead of carrying them inline,
so a pose changed in the dataset changes every routine that uses it. A motion that ends where an
earlier one of the robot did refers to that pose, so the numbers can have gaps. A motion back to
the start joints keeps its joint target; the pose it ends at is `<robot>-start`.

A routine carries its motion group setup, including where the robot is mounted. The examples
mount the same controllers at different places, so each routine gets the mounting of its own
example; the controllers on the cell keep theirs. Uploading a dataset id that exists already adds
a new revision of it.

Run a stored routine with `CommandRoutine.resolve(nova, "<dataset>", "<routine>")`, which puts the
poses back inline, and `execute`.
"""

import command_routine_handover_line as handover
import command_routine_handover_line_collision_free as handover_cf
import command_routine_sync_two_motion_groups as two_motion_groups
import command_routine_sync_two_robots as two_robots

import nova
from nova import api, run_program
from nova.cell import virtual_controller
from nova.cell.motion_group import MotionGroup
from nova.command_routines import CommandRoutine

_MOTIONS = (api.models.ExplicitPathMotionCommand, api.models.GeneratedPathMotionCommand)


class DatasetContent:
    """The routines and poses of one dataset, collected robot by robot."""

    def __init__(self, ctx: nova.ProgramContext, dataset: str):
        self._ctx = ctx
        self.dataset = dataset
        self.routines: list[api.models.CommandRoutine] = []
        self.poses: list[api.models.DatasetPose] = []

    async def add(self, routine: CommandRoutine, y: float) -> None:
        """Add ``routine``, its setup mounted at ``y`` on the world y axis as in its example.

        Its start pose and the end pose of every motion become dataset poses, which the routine
        refers to.
        """
        setup = routine.motion_group_setup
        assert setup is not None and routine.motion_group is not None, "a routine that moves"
        assert routine.start_joint_position is not None and routine.tcp is not None
        setup = setup.model_copy(
            update={
                "mounting": api.models.Pose(position=[0.0, y, 0.0], orientation=[0.0, 0.0, 0.0])
            }
        )
        number, controller = routine.motion_group.id.split("@", 1)
        robot = f"{controller}-{number}"

        start = await self._forward_kinematics(setup, routine.start_joint_position)
        self._pose(
            f"{robot}-start", start, routine.tcp, f"The tool at the start joints of {robot}."
        )

        names: dict[tuple, str] = {}  # one dataset pose per distinct pose of the robot

        def local(target: api.models.PoseRef, name: str, description: str) -> api.models.PoseRef:
            if not isinstance(target, api.models.InlinePose):
                return target
            key = (tuple(target.pose.position), tuple(target.pose.orientation), target.tcp)
            if key not in names:
                names[key] = name
                self._pose(name, target.pose, target.tcp, description)
            return api.models.LocalPoseReference(dataset_pose=names[key])

        commands: list[api.models.Command] = []
        motions = 0
        for command in routine.commands:
            if isinstance(command, _MOTIONS):
                motions += 1
                update: dict = {
                    "target": local(
                        command.target,
                        f"{robot}-end-{motions}",
                        f"Where motion {motions} of {robot} ends.",
                    )
                }
                path = getattr(command, "path_type", None)
                if isinstance(path, api.models.PathTypeCircle):
                    update["path_type"] = path.model_copy(
                        update={
                            "via_pose": local(
                                path.via_pose,
                                f"{robot}-via-{motions}",
                                f"The via pose of motion {motions} of {robot}.",
                            )
                        }
                    )
                command = command.model_copy(update=update)
            commands.append(command)

        self.routines.append(
            api.models.CommandRoutine.model_validate(
                routine.model_copy(
                    update={
                        "dataset": self.dataset,
                        "motion_group_setup": setup,
                        "commands": commands,
                    }
                ).model_dump()
            )
        )

    def _pose(self, name: str, pose: api.models.Pose, tcp: str, description: str) -> None:
        self.poses.append(
            api.models.DatasetPose(
                dataset_pose=name,
                dataset=self.dataset,
                description=description,
                pose=pose,
                frame=api.models.WorldFrameReference(),
                tcp=tcp,
                kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
            )
        )

    async def _forward_kinematics(
        self, setup: api.models.MotionGroupSetup, joints: list[float]
    ) -> api.models.Pose:
        response = await self._ctx.nova.api.kinematics_api.forward_kinematics(
            cell=self._ctx.cell.cell_id,
            forward_kinematics_request=api.models.ForwardKinematicsRequest(
                motion_group_model=setup.motion_group_model,
                joint_positions=[joints],
                tcp_offset=setup.tcp_offset,
                mounting=setup.mounting,
            ),
        )
        return response.tcp_poses[0]


async def upload(ctx: nova.ProgramContext, content: DatasetContent, description: str) -> None:
    created = await ctx.nova.api.datasets_api.create_dataset(
        cell=ctx.cell.cell_id,
        create_dataset_request=api.models.CreateDatasetRequest(
            dataset=content.dataset,
            description=description,
            poses=content.poses,
            command_routines=content.routines,
        ),
    )
    names = ", ".join(routine.command_routine for routine in created.command_routines)
    print(f"{content.dataset} revision {created.revision}: {len(created.poses)} poses; {names}")


@nova.program(
    id="upload_command_routines",
    name="Upload the command routine examples to the dataset service",
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name=name, manufacturer=api.models.Manufacturer.KUKA, type="kuka-kr16_r2010_2"
            )
            for name in ("kuka-left", handover.PAIR, "kuka-right")
        ],
        cleanup_controllers=False,
    ),
)
async def main(ctx: nova.ProgramContext):
    await handover.ensure_second_arm(ctx, await ctx.cell.controller(handover.PAIR))

    async def motion_group(name: str) -> MotionGroup:
        return (await ctx.cell.controller(name.split("@", 1)[1])).motion_group(name)

    async def tcp(mg: MotionGroup) -> str:
        return (await mg.tcp_names())[0]

    content = DatasetContent(ctx, "sync-two-robots")
    for controller, y in two_robots.ROBOTS.items():
        mg = await motion_group(f"0@{controller}")
        await content.add(await two_robots.synced_routine(mg, await tcp(mg), y), y)
    await upload(ctx, content, "Two KUKAs start the same path at once, on a bus IO.")

    content = DatasetContent(ctx, "sync-two-motion-groups")
    for name, y in two_motion_groups.ARMS.items():
        mg = await motion_group(name)
        await content.add(await two_motion_groups.synced_routine(mg, await tcp(mg), y), y)
    await upload(ctx, content, "Two arms of one controller start the same path at once, on IN#1.")

    for module, dataset, description in (
        (handover, "handover-line", "Four KUKAs hand a workpiece along a line."),
        (
            handover_cf,
            "handover-line-collision-free",
            "Four KUKAs hand a workpiece along a line, planned collision-free.",
        ),
    ):
        content = DatasetContent(ctx, dataset)
        for index, (name, y) in enumerate(module.LINE.items()):
            mg = await motion_group(name)
            await content.add(await module.handover_routine(mg, index), y)
        await upload(ctx, content, description)


if __name__ == "__main__":
    run_program(main)
