"""Assemble NOVA CommandRoutine objects declaratively.

Build a routine by passing an ordered list of commands to :func:`command_routine`.
The command, pose, path and trigger factories in :mod:`nova.command_routines.commands`
construct the individual pieces; motion targets may be SDK ``Pose`` objects and settings SDK
``MotionSettings``. :func:`with_settings` shares motion settings across a group of motions. A routine of a Dataset fetched from NOVA is resolved with
:meth:`CommandRoutine.resolve`. A controller plans and runs routines
(``Controller.plan_routine``, ``execute_routine``, ``start_routine``); ``start_routine`` returns a
:class:`CommandRoutineRun` to await or stop. NOVA's rejections are raised as
:class:`CommandRoutineError`, or :class:`UnsupportedRoutineCommand` for a feature it does not
implement yet.
"""

from nova.command_routines.command_routines import CommandRoutine, command_routine, with_settings
from nova.command_routines.commands import (
    PoseTarget,
    after_start,
    as_api_settings,
    at_distance,
    at_path_fraction,
    at_time,
    before_target,
    generated_motion,
    inline_pose,
    io_value,
    joint_position,
    local_pose,
    marker,
    motion,
    move_cartesian_ptp,
    move_circular,
    move_joint_ptp,
    move_linear,
    path_cartesian_ptp,
    path_circle,
    path_joint_ptp,
    path_line,
    pause_on_io,
    set_io,
    wait_for_io,
    wait_for_time,
)
from nova.command_routines.exceptions import CommandRoutineError, UnsupportedRoutineCommand
from nova.command_routines.run import CommandRoutineRun

__all__ = [
    "CommandRoutine",
    "CommandRoutineError",
    "CommandRoutineRun",
    "PoseTarget",
    "UnsupportedRoutineCommand",
    "command_routine",
    "with_settings",
    "motion",
    "generated_motion",
    "move_linear",
    "move_cartesian_ptp",
    "move_joint_ptp",
    "move_circular",
    "set_io",
    "wait_for_time",
    "wait_for_io",
    "pause_on_io",
    "marker",
    "io_value",
    "as_api_settings",
    "inline_pose",
    "local_pose",
    "joint_position",
    "path_line",
    "path_cartesian_ptp",
    "path_joint_ptp",
    "path_circle",
    "at_path_fraction",
    "at_distance",
    "at_time",
    "after_start",
    "before_target",
]
