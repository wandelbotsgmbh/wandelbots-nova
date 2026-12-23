"""Assemble NOVA CommandRoutine objects declaratively.

``command_routine`` builds a ``CommandRoutine`` (the generated ``api.models.CommandRoutine``)
so a routine reads as an ordered list of commands. ``with_settings`` stamps shared motion
settings onto a group of motion commands that do not define their own.
"""

from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING, Any

from pydantic import ConfigDict, PrivateAttr, model_validator

from nova import api
from nova.command_routines.commands import Settings, _as_api_settings, _PoseTarget

if TYPE_CHECKING:
    from nova.datasets.types import Dataset

_MOTION_COMMANDS = (api.models.ExplicitPathMotionCommand, api.models.GeneratedPathMotionCommand)


def command_routine(
    routine_id: str,
    *,
    commands: list[api.models.Command],
    motion_group_setup: api.models.MotionGroupSetup | None = None,
    tcp: str | None = None,
    start_joint_position: Sequence[float] | None = None,
    default_motion_settings: Settings | None = None,
    name: str | None = None,
    description: str | None = None,
    dataset: str | None = None,
    motion_group: api.models.MotionGroupReference | str | None = None,
    metadata: dict[str, str] | None = None,
) -> CommandRoutine:
    """Build a ``CommandRoutine`` from an ordered list of commands.

    Args:
        routine_id: The routine id (must start with a letter and contain only
            letters, digits and hyphens).
        commands: The ordered commands. Must contain at least one command.
        motion_group_setup: The baseline motion group setup, or ``None`` for an
            I/O-only routine.
        tcp: The routine-level tool-center-point identifier. Motions to an SDK ``Pose`` that name
            no TCP of their own are reached with this one.
        start_joint_position: The starting joints a motion routine requires.
        default_motion_settings: The routine-level baseline motion settings, the API's or the
            SDK's ``MotionSettings``. A motion's own settings override them field by field.
        name: A human-readable routine name.
        description: A routine description.
        dataset: The owning dataset id.
        motion_group: The executing motion group, given as a reference or an id.
        metadata: String-valued annotations preserved on round-trip.

    Examples:
    >>> from nova.command_routines import set_io
    >>> routine = command_routine(
    ...     "pick-and-place",
    ...     commands=[set_io("digital_out[0]", True)],
    ... )
    >>> routine.command_routine, len(routine.commands)
    ('pick-and-place', 1)
    """
    return CommandRoutine(
        command_routine=routine_id,
        dataset=dataset,
        name=name,
        description=description,
        motion_group=(
            api.models.MotionGroupReference(id=motion_group)
            if isinstance(motion_group, str)
            else motion_group
        ),
        motion_group_setup=motion_group_setup,
        tcp=tcp,
        start_joint_position=list(start_joint_position)
        if start_joint_position is not None
        else None,
        default_motion_settings=_as_api_settings(default_motion_settings),
        commands=commands,
        metadata=metadata,
    )


def _complete(target: Any, index: int, tcp: str | None) -> Any:
    """``target`` as NOVA takes it: an SDK ``Pose`` target with its TCP (its own, else ``tcp``)."""
    if not isinstance(target, _PoseTarget):
        return target
    effective = target.tcp or tcp
    if effective is None:
        raise ValueError(
            f"Command {index} moves to a Pose but names no TCP; pass tcp= to command_routine "
            "or to the command"
        )
    return api.models.InlinePose(
        pose=target.pose,
        frame=target.frame,
        tcp=effective,
        kinematic_configuration=target.kinematic_configuration,
        metadata=target.metadata,
    )


def _with_tcp(command: api.models.Command, index: int, tcp: str | None) -> api.models.Command:
    """``command`` with the TCP of its SDK ``Pose`` targets completed."""
    if not isinstance(command, _MOTION_COMMANDS):
        return command
    update: dict[str, Any] = {"target": _complete(command.target, index, tcp)}
    path_type = getattr(command, "path_type", None)
    if isinstance(path_type, api.models.PathTypeCircle):
        update["path_type"] = path_type.model_copy(
            update={"via_pose": _complete(path_type.via_pose, index, tcp)}
        )
    return command.model_copy(update=update)


def with_settings(
    settings: Settings, commands: list[api.models.Command]
) -> list[api.models.Command]:
    """Apply ``settings`` (the API's or the SDK's ``MotionSettings``) to motion commands in
    ``commands`` that lack their own.

    Returns a new list; motion commands that already define ``motion_settings`` and
    non-motion commands are passed through unchanged.

    Examples:
    >>> from nova.command_routines import move_linear
    >>> commands_with_settings = with_settings(
    ...     api.models.MotionSettings(),
    ...     [move_linear("a")],
    ... )
    >>> commands_with_settings[0].motion_settings is not None
    True
    """
    api_settings = _as_api_settings(settings)
    result: list[api.models.Command] = []
    for command in commands:
        if isinstance(command, _MOTION_COMMANDS) and command.motion_settings is None:
            result.append(command.model_copy(update={"motion_settings": api_settings}))
        else:
            result.append(command)
    return result


class CommandRoutine(api.models.CommandRoutine):
    """A CommandRoutine: the generated ``api.models.CommandRoutine`` with all its fields.

    A routine is data. NOVA plans and runs it on a controller (:meth:`Controller.plan_routine`,
    :meth:`Controller.execute_routine`, :meth:`Controller.start_routine`); the routine is sent as
    it is, without being converted into an action list. Poses must be inline poses in the
    ``world`` frame: resolve a routine of a Dataset fetched from NOVA first with :meth:`resolve`.

    Examples:
    >>> from nova.command_routines import set_io
    >>> routine = command_routine("io", commands=[set_io("OUT#1", True)])
    >>> routine.command_routine
    'io'
    """

    # `from_attributes` lets an `api.models.CommandRoutine` be validated into this type as-is.
    model_config = ConfigDict(from_attributes=True)

    _dataset: Any = PrivateAttr(default=None)  # Dataset; set by the Dataset that holds the routine

    @model_validator(mode="after")
    def _complete_pose_tcps(self) -> CommandRoutine:
        """Reach SDK ``Pose`` targets that name no TCP with the routine's ``tcp``.

        Runs however the routine is built, so NOVA never gets a pose without a TCP.
        """
        self.commands = [
            _with_tcp(command, index, self.tcp) for index, command in enumerate(self.commands)
        ]
        return self

    async def resolve(self) -> CommandRoutine:
        """This routine as NOVA resolves it from the Dataset it belongs to, ready to run.

        NOVA turns every local pose reference and every pose in a Dataset frame into an inline
        pose in the ``world`` frame, so the routine runs without the Dataset. It resolves the
        routine as stored in the revision the Dataset was fetched with (``dataset.revision``),
        with the poses and frames stored on NOVA: what you inspected is what runs.

        Raises:
            DatasetError: The routine is not one of a Dataset fetched from NOVA
                (``nova.datasets.fetch``), e.g. built in code, read from a file or a copy; the
                Dataset has frames set locally (``set_frame``), which NOVA does not know; or a
                pose of the routine cannot be resolved, the error names it.
            DatasetNotFoundError: The Dataset, its revision or the routine no longer exists on
                NOVA; fetch the Dataset again.
        """
        from nova.datasets.datasets import _dataset_error
        from nova.datasets.exceptions import DatasetError

        dataset: Dataset | None = self._dataset
        if (
            dataset is None
            or dataset._origin is None
            or dataset.command_routines.get(self.command_routine) is not self
        ):
            raise DatasetError(
                f"Routine '{self.command_routine}' is not a routine of a Dataset fetched from "
                "NOVA; take it from `(await nova.datasets.fetch(nova, ...)).command_routines`"
            )
        if dataset._unsaved_frames:
            raise DatasetError(
                f"Dataset '{dataset.id}' has frames set locally that NOVA does not know: "
                f"{sorted(dataset._unsaved_frames)}. NOVA resolves the routine with the frames "
                "stored on it; store the frames on NOVA and fetch the Dataset again."
            )
        origin = dataset._origin
        try:
            resolved = await origin.api.datasets_api.resolve_dataset_command_routine(
                cell=origin.cell,
                dataset=dataset.id,
                command_routine=self.command_routine,
                revision=dataset.revision,
            )
        except api.ApiException as exc:
            raise _dataset_error(exc) from exc
        return CommandRoutine.model_validate(resolved.model_dump())
