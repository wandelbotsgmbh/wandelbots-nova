"""Ergonomic constructors for the NOVA CommandRoutine command types.

These factories wrap the generated ``api.models.*`` command routine models so a routine can be
assembled without importing the generated classes directly. Motion targets may be SDK
``nova.types.Pose`` objects and settings SDK ``nova.types.MotionSettings``; :func:`command_routine`
completes them into the models NOVA takes.
"""

from __future__ import annotations

from datetime import timedelta
from typing import Any

from nova import api
from nova.types.motion_settings import MotionSettings
from nova.types.pose import Pose

Joints = list[float] | tuple[float, ...]
"""A joint position in radians, e.g. ``await motion_group.joints()``."""

Settings = api.models.MotionSettings | MotionSettings
"""Motion settings of a command or a routine: the API's, or the SDK's ``MotionSettings``."""

_LIMIT_FIELDS = tuple(api.models.LimitsOverride.model_fields)

# --- I/O values ------------------------------------------------------------


def io_value(io: str, value: bool | int | float) -> api.models.IOValue:
    """Build the discriminated ``IOValue`` for a digital, integer or analog output.

    ``bool`` maps to a boolean value, ``int`` to an integer value (transmitted as a
    string to avoid precision loss) and ``float`` to an analog value.
    """
    # bool is a subclass of int, so it must be checked first.
    if isinstance(value, bool):
        return api.models.IOBooleanValue(io=io, value=value)
    if isinstance(value, int):
        return api.models.IOIntegerValue(io=io, value=str(value))
    if isinstance(value, float):
        return api.models.IOFloatValue(io=io, value=value)
    raise TypeError(f"Unsupported I/O value type: {type(value)!r}")


# --- Pose references -------------------------------------------------------


def local_pose(pose_id: str) -> api.models.LocalPoseReference:
    """Reference a pose taught in the enclosing dataset."""
    return api.models.LocalPoseReference(dataset_pose=pose_id)


def joint_position(joints: Joints) -> api.models.JointPositionReference:
    """Target a joint configuration (radians)."""
    return api.models.JointPositionReference(joints=list(joints))


class PoseTarget(api.models.InlinePose):
    """An SDK ``Pose`` as a motion target: an inline pose in the ``world`` frame.

    Its ``tcp`` is the one given to the motion, else :func:`command_routine` sets the routine's.
    """

    tcp: str | None = None  # completed by command_routine


def inline_pose(pose: Pose, tcp: str | None = None) -> PoseTarget:
    """Target ``pose`` in the ``world`` frame, reached with ``tcp`` (default: the routine's).

    A kinematic configuration of ``pose`` selects the IK branch.
    """
    configuration = pose.kinematic_configuration
    return PoseTarget(
        pose=pose.to_api_model(),
        frame=api.models.WorldFrameReference(),
        tcp=tcp,
        kinematic_configuration=(
            api.models.SpecifiedKinematicConfiguration(
                kinematic_branch=configuration.kinematic_branch,
                axis_ranges=configuration.axis_ranges,
            )
            if configuration is not None
            else api.models.UnspecifiedKinematicConfiguration()
        ),
    )


def _as_pose_ref(target: api.models.PoseRef | Pose | str, tcp: str | None) -> api.models.PoseRef:
    """A pose target: a ``Pose`` inline, a bare pose id as a :func:`local_pose` reference."""
    if isinstance(target, Pose):
        return inline_pose(target, tcp)
    if tcp is not None:
        raise ValueError(
            "tcp= applies to a Pose target only; set the tcp of an api.models.InlinePose on it"
        )
    return local_pose(target) if isinstance(target, str) else target


def _as_joint_ref(target: api.models.PoseRef | Joints) -> api.models.PoseRef:
    """Coerce bare joints (a list or tuple) into a :func:`joint_position` reference."""
    return joint_position(target) if isinstance(target, (list, tuple)) else target


def as_api_settings(settings: Settings | None) -> api.models.MotionSettings | None:
    """``settings`` as the API's motion settings.

    Of an SDK ``MotionSettings`` only the fields set on it are taken: a field left out inherits
    the routine's default (``default_motion_settings``), and without one the robot's limits.
    The SDK's default TCP velocity of action lists does not apply.
    """
    if settings is None or isinstance(settings, api.models.MotionSettings):
        return settings
    limits: dict[str, Any] = {}
    for name in _LIMIT_FIELDS:
        value = getattr(settings, name) if name in settings.model_fields_set else None
        if value is not None:
            limits[name] = list(value) if isinstance(value, tuple) else value
    return api.models.MotionSettings(
        blending=settings.as_blending_setting() if settings.has_blending_settings() else None,
        limits_override=api.models.LimitsOverride(**limits) if limits else None,
    )


# --- Path types ------------------------------------------------------------


def path_line() -> api.models.PathTypeLine:
    """A straight Cartesian path."""
    return api.models.PathTypeLine()


def path_cartesian_ptp() -> api.models.PathTypeCartesianPTP:
    """A Cartesian point-to-point path."""
    return api.models.PathTypeCartesianPTP()


def path_joint_ptp() -> api.models.PathTypeJointPTP:
    """A joint-space point-to-point path."""
    return api.models.PathTypeJointPTP()


def path_circle(
    via_pose: api.models.PoseRef | Pose, tcp: str | None = None
) -> api.models.PathTypeCircle:
    """A circular Cartesian path shaped by ``via_pose``."""
    return api.models.PathTypeCircle(via_pose=_as_pose_ref(via_pose, tcp))


# --- Triggers --------------------------------------------------------------


def at_path_fraction(value: float) -> api.models.PathFractionTrigger:
    """Place an overlay command at a fraction ``[0, 1)`` of the anchor motion segment."""
    return api.models.PathFractionTrigger(value=value)


def at_distance(
    millimeters: float, reference: api.models.AtReference
) -> api.models.DistanceTrigger:
    """Place an overlay command at a Cartesian distance from a motion boundary."""
    return api.models.DistanceTrigger(millimeters=millimeters, reference=reference)


def at_time(seconds: float, reference: api.models.AtReference) -> api.models.TimeTrigger:
    """Place an overlay command at a duration from a motion boundary."""
    return api.models.TimeTrigger(seconds=seconds, reference=reference)


def after_start(
    *, seconds: float | timedelta | None = None, millimeters: float | None = None
) -> api.models.TimeTrigger | api.models.DistanceTrigger:
    """Trigger ``seconds`` or ``millimeters`` of TCP travel after the start of the command's motion.

    In a routine, a command's motion is the motion before it; in an action list, an ``io_write``
    belongs to the motion after it. Pass exactly one of the two keywords.
    """
    return _relative_trigger(api.models.AtReference.PREVIOUS, seconds, millimeters)


def before_target(
    *, seconds: float | timedelta | None = None, millimeters: float | None = None
) -> api.models.TimeTrigger | api.models.DistanceTrigger:
    """Trigger ``seconds`` or ``millimeters`` of TCP travel before the command's motion reaches
    its target.

    In a routine, a command's motion is the motion before it; in an action list, an ``io_write``
    belongs to the motion after it. Pass exactly one of the two keywords.
    """
    return _relative_trigger(api.models.AtReference.NEXT, seconds, millimeters)


def _relative_trigger(
    reference: api.models.AtReference, seconds: float | timedelta | None, millimeters: float | None
) -> api.models.TimeTrigger | api.models.DistanceTrigger:
    if (seconds is None) == (millimeters is None):
        raise ValueError("pass exactly one of seconds= or millimeters=")
    if seconds is not None:
        if isinstance(seconds, timedelta):
            seconds = seconds.total_seconds()
        return at_time(seconds, reference)
    assert millimeters is not None
    return at_distance(millimeters, reference)


# --- Commands --------------------------------------------------------------


def motion(
    target: api.models.PoseRef | Pose,
    path_type: api.models.PathType,
    *,
    settings: Settings | None = None,
    tcp: str | None = None,
    intent: str | None = None,
    metadata: dict[str, str] | None = None,
) -> api.models.ExplicitPathMotionCommand:
    """A motion command whose path is authored explicitly."""
    return api.models.ExplicitPathMotionCommand(
        target=_as_pose_ref(target, tcp) if isinstance(target, Pose) or tcp else target,
        path_type=path_type,
        motion_settings=as_api_settings(settings),
        intent=intent,
        metadata=metadata,
    )


def generated_motion(
    target: api.models.PoseRef | Pose | Joints,
    generator: api.models.MotionGenerator,
    *,
    settings: Settings | None = None,
    tcp: str | None = None,
    intent: str | None = None,
    metadata: dict[str, str] | None = None,
) -> api.models.GeneratedPathMotionCommand:
    """A motion command whose path the planner generates from ``generator``.

    ``target`` is a pose (an SDK ``Pose`` or a reference) or joints (a list or tuple).
    """
    if isinstance(target, (list, tuple)):
        if tcp is not None:
            raise ValueError("tcp= applies to a Pose target only, not to joints")
        ref = joint_position(target)
    else:
        ref = _as_pose_ref(target, tcp)
    return api.models.GeneratedPathMotionCommand(
        target=ref,
        generator=generator,
        motion_settings=as_api_settings(settings),
        intent=intent,
        metadata=metadata,
    )


def move_linear(
    target: api.models.PoseRef | Pose | str,
    *,
    settings: Settings | None = None,
    tcp: str | None = None,
    intent: str | None = None,
    metadata: dict[str, str] | None = None,
) -> api.models.ExplicitPathMotionCommand:
    """A straight-line motion to ``target``: an SDK ``Pose``, a pose id or a reference.

    ``tcp`` reaches a ``Pose`` target with another TCP than the routine's.
    """
    return motion(
        _as_pose_ref(target, tcp), path_line(), settings=settings, intent=intent, metadata=metadata
    )


def move_cartesian_ptp(
    target: api.models.PoseRef | Pose | str,
    *,
    settings: Settings | None = None,
    tcp: str | None = None,
    intent: str | None = None,
    metadata: dict[str, str] | None = None,
) -> api.models.ExplicitPathMotionCommand:
    """A Cartesian point-to-point motion to ``target``: an SDK ``Pose``, a pose id or a reference.

    ``tcp`` reaches a ``Pose`` target with another TCP than the routine's.
    """
    return motion(
        _as_pose_ref(target, tcp),
        path_cartesian_ptp(),
        settings=settings,
        intent=intent,
        metadata=metadata,
    )


def move_joint_ptp(
    target: api.models.PoseRef | Joints,
    *,
    settings: Settings | None = None,
    intent: str | None = None,
    metadata: dict[str, str] | None = None,
) -> api.models.ExplicitPathMotionCommand:
    """A joint-space point-to-point motion to ``target``: joints (a list or tuple) or a reference."""
    return motion(
        _as_joint_ref(target), path_joint_ptp(), settings=settings, intent=intent, metadata=metadata
    )


def move_circular(
    target: api.models.PoseRef | Pose | str,
    via_pose: api.models.PoseRef | Pose,
    *,
    settings: Settings | None = None,
    tcp: str | None = None,
    intent: str | None = None,
    metadata: dict[str, str] | None = None,
) -> api.models.ExplicitPathMotionCommand:
    """A circular motion to ``target`` shaped by ``via_pose``: SDK ``Pose`` objects or references.

    ``tcp`` reaches ``Pose`` targets with another TCP than the routine's.
    """
    return motion(
        _as_pose_ref(target, tcp),
        path_circle(via_pose, tcp if isinstance(via_pose, Pose) else None),
        settings=settings,
        intent=intent,
        metadata=metadata,
    )


def set_io(
    io: str,
    value: bool | int | float,
    *,
    io_origin: api.models.IOOrigin = api.models.IOOrigin.CONTROLLER,
    at: api.models.AtTrigger | None = None,
    intent: str | None = None,
    metadata: dict[str, str] | None = None,
) -> api.models.SetIOCommand:
    """A non-blocking output command that writes ``value`` to ``io``."""
    return api.models.SetIOCommand(
        io_value=io_value(io, value), io_origin=io_origin, at=at, intent=intent, metadata=metadata
    )


def wait_for_time(
    duration_ms: int,
    *,
    at: api.models.AtTrigger | None = None,
    intent: str | None = None,
    metadata: dict[str, str] | None = None,
) -> api.models.WaitForTimeCommand:
    """Block at a trajectory location for a fixed duration."""
    return api.models.WaitForTimeCommand(
        duration_ms=duration_ms, at=at, intent=intent, metadata=metadata
    )


def wait_for_io(
    condition: api.models.IOExpression,
    *,
    timeout_ms: int | None = None,
    at: api.models.AtTrigger | None = None,
    intent: str | None = None,
    metadata: dict[str, str] | None = None,
) -> api.models.WaitForIOCommand:
    """Block at a trajectory location until an I/O expression becomes true."""
    return api.models.WaitForIOCommand(
        condition=condition, timeout_ms=timeout_ms, at=at, intent=intent, metadata=metadata
    )


def pause_on_io(
    condition: api.models.IOExpression,
    *,
    at: api.models.AtTrigger | None = None,
    intent: str | None = None,
    metadata: dict[str, str] | None = None,
) -> api.models.PauseOnIOCommand:
    """Pause while an I/O expression is true."""
    return api.models.PauseOnIOCommand(condition=condition, at=at, intent=intent, metadata=metadata)


def marker(
    name: str,
    *,
    payload: dict[str, Any] | None = None,
    at: api.models.AtTrigger | None = None,
    intent: str | None = None,
    metadata: dict[str, str] | None = None,
) -> api.models.MarkerCommand:
    """Emit a named point of interest when execution crosses a trajectory location."""
    return api.models.MarkerCommand(
        name=name, payload=payload, at=at, intent=intent, metadata=metadata
    )
