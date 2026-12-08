"""Assemble NOVA CommandRoutine objects declaratively.

Build a routine by passing an ordered list of commands to :func:`command_routine`.
The command, pose, path and trigger factories in :mod:`nova.command_routines.commands`
construct the individual pieces; :func:`with_settings` shares motion settings across a
group of motions. :class:`CommandRoutine` resolves, plans and executes a routine on a motion group;
:meth:`CommandRoutine.start_run` returns a :class:`CommandRoutineRun` to await. NOVA's
rejections of it are raised as :class:`CommandRoutineError`, or :class:`UnsupportedRoutineCommand`
for a feature it does not implement yet.
"""

from nova.command_routines.command_routines import CommandRoutine, command_routine, with_settings
from nova.command_routines.commands import (
    at_distance,
    at_path_fraction,
    at_time,
    generated_motion,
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
    "local_pose",
    "joint_position",
    "path_line",
    "path_cartesian_ptp",
    "path_joint_ptp",
    "path_circle",
    "at_path_fraction",
    "at_distance",
    "at_time",
]
