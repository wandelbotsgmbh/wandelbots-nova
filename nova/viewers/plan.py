"""What a viewer shows of a plan, whatever was planned.

A viewer draws a plan the same way whether it was made from an action list
(``MotionGroup.plan``) or from a command routine (``Controller.plan_routine``,
``execute_routine``, ``start_routine``). :func:`from_actions` and :func:`from_routine` turn each
into a :class:`PlannedMotion`; the viewers only read that.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
import logging
from dataclasses import dataclass
from typing import TYPE_CHECKING, Union

from nova import api
from nova.types.pose import Pose

if TYPE_CHECKING:
    from nova.actions import Action
    from nova.cell.motion_group import MotionGroup
    from nova.command_routines.command_routines import CommandRoutine
    from nova.command_routines.run import ControllerScope

logger = logging.getLogger(__name__)

PlanFailure = Union[api.models.PlanTrajectoryFailedResponse, api.models.CommandRoutineFailure]
"""NOVA's account of a failed plan: where on the trajectory it failed and why."""

_PATH_KINDS = {
    "PathJointPTP": "joint_ptp",
    "PathCartesianPTP": "cartesian_ptp",
    "PathLine": "linear",
    "PathCircle": "circular",
    "PathCubicSpline": "spline",
}


@dataclass(frozen=True)
class Target:
    """Where a step of a plan goes: a pose, a joint position, or neither.

    A step with neither, such as an IO write, happens where the step before it ended.
    """

    kind: str
    """What the step is, e.g. ``"linear"``, ``"joint_ptp"``, ``"set_io"``."""
    pose: Pose | None = None
    """The TCP pose in the world frame."""
    joints: tuple[float, ...] | None = None
    """The joint position, when the step targets joints."""
    unplaced: bool = False
    """The step goes somewhere the viewer cannot place, such as a Dataset pose or a pose in
    another frame. Where it and the steps without a place after it happen is unknown."""


@dataclass(frozen=True)
class PlannedMotion:
    """A plan of one motion group, as a viewer shows it.

    A failed plan has ``error`` set; ``trajectory`` is then as far as planning got, if NOVA
    said, and ``failure`` NOVA's account of where and why it failed.
    """

    motion_group: MotionGroup
    tcp: str | None
    targets: Sequence[Target]
    collision_setups: Mapping[str, api.models.CollisionSetup]
    trajectory: api.models.JointTrajectory | None
    error: Exception | None = None
    failure: PlanFailure | None = None
    actions: Sequence[Action] | None = None
    """The action list the plan was made from, ``None`` for a command routine."""


def targets_from_actions(actions: Sequence[Action]) -> list[Target]:
    """The targets of an action list; actions without a place in space are left out."""
    from nova.actions.io import WriteAction
    from nova.actions.motions import Motion

    targets: list[Target] = []
    for action in actions:
        kind = getattr(action, "type", type(action).__name__)
        if isinstance(action, WriteAction):
            targets.append(Target(kind))
        elif isinstance(action, Motion) and isinstance(action.target, Pose):
            targets.append(Target(kind, pose=action.target))
        elif isinstance(action, Motion) and isinstance(action.target, tuple):
            targets.append(Target(kind, joints=tuple(action.target)))
    return targets


def from_actions(
    actions: Sequence[Action],
    motion_group: MotionGroup,
    tcp: str | None,
    trajectory: api.models.JointTrajectory | None = None,
    error: Exception | None = None,
) -> PlannedMotion:
    """The plan of an action list: its ``trajectory``, or the ``error`` planning raised."""
    from nova.exceptions import PlanTrajectoryFailed
    from nova.viewers.utils import extract_collision_setups_from_actions

    failure = None
    if isinstance(error, PlanTrajectoryFailed) and isinstance(
        error.error, api.models.PlanTrajectoryFailedResponse
    ):
        failure = error.error
        trajectory = failure.joint_trajectory
    return PlannedMotion(
        motion_group=motion_group,
        tcp=tcp,
        targets=targets_from_actions(actions),
        collision_setups=extract_collision_setups_from_actions(actions),
        trajectory=trajectory,
        error=error,
        failure=failure,
        actions=list(actions),
    )


def _routine_target(command: api.models.Command) -> Target:
    if isinstance(command, api.models.ExplicitPathMotionCommand):
        name = command.path_type.path_definition_name
        kind = _PATH_KINDS.get(name, name)
    elif isinstance(command, api.models.GeneratedPathMotionCommand):
        kind = "collision_free"
    else:
        return Target(command.type)
    target = command.target
    if isinstance(target, api.models.JointPositionReference):
        return Target(kind, joints=tuple(target.joints))
    if isinstance(target, api.models.InlinePose) and isinstance(
        target.frame, api.models.WorldFrameReference
    ):
        return Target(kind, pose=Pose(target.pose))
    # A pose of a Dataset or in another frame: NOVA resolves it, the viewer cannot place it.
    return Target(kind, unplaced=True)


def from_routine(
    routine: CommandRoutine,
    motion_group: MotionGroup,
    plan: api.models.PlanCommandRoutineResponse | None = None,
    error: Exception | None = None,
) -> PlannedMotion:
    """The plan of a command routine: NOVA's ``plan``, or the ``error`` planning raised."""
    from nova.command_routines.exceptions import CommandRoutineError

    failure = error.failure if isinstance(error, CommandRoutineError) else None
    if plan is not None:
        trajectory = plan.joint_trajectory
    else:
        trajectory = failure.joint_trajectory if failure is not None else None
    setup = routine.motion_group_setup
    return PlannedMotion(
        motion_group=motion_group,
        tcp=routine.tcp,
        targets=[_routine_target(command) for command in routine.commands],
        collision_setups=dict(setup.collision_setups or {}) if setup is not None else {},
        trajectory=trajectory,
        error=error,
        failure=failure,
    )


def show_action_plan(
    actions: Sequence[Action],
    motion_group: MotionGroup,
    tcp: str | None,
    trajectory: api.models.JointTrajectory | None = None,
    error: Exception | None = None,
) -> None:
    """Show the plan of an action list, or why planning it failed, in the active viewers.

    Returns at once; the viewers draw it in the background.
    """
    from nova.viewers.manager import get_viewer_manager

    viewers = get_viewer_manager()
    if viewers.has_active_viewers:
        viewers._log_action_plan(actions, tcp, motion_group, trajectory=trajectory, error=error)


def show_routine_plan(
    scope: ControllerScope,
    routine: CommandRoutine,
    plan: api.models.PlanCommandRoutineResponse | None = None,
    error: Exception | None = None,
) -> None:
    """Show the plan of ``routine``, or why planning it failed, in the active viewers.

    Returns at once; the viewers draw it in the background. Showing a plan never changes the
    outcome of planning it, so nothing here raises.
    """
    from nova.viewers.manager import get_viewer_manager

    viewers = get_viewer_manager()
    if not viewers.has_active_viewers or routine.motion_group is None:
        return
    from nova.cell.motion_group import MotionGroup

    try:
        # The scope has no controller object to look the motion group up in; the routine
        # names it, which is all a viewer needs.
        motion_group = MotionGroup(
            api_client=scope.api,
            cell=scope.cell,
            controller_id=scope.controller,
            motion_group_id=routine.motion_group.id,
            nats_client=scope.nats,
        )
        viewers.log_plan(from_routine(routine, motion_group, plan=plan, error=error))
    except Exception as exc:  # noqa: BLE001 - a viewer is not worth a plan
        logger.warning(
            f"Could not show routine '{routine.command_routine}' in the viewers: {exc!r}"
        )
