"""A command routine that is planned: what a :class:`CommandRoutineCursor` executes.

The cursor plans nothing (ADR 004). Whoever planned the routine hands over the trajectory and
a schedule of what happens where on it. Locations count the routine's motions: motion *i*
spans ``[i, i + 1]``, across all legs.
"""

from __future__ import annotations

import pydantic

from nova import api

StopCommand = (
    api.models.SetIOCommand
    | api.models.WaitForIOCommand
    | api.models.WaitForTimeCommand
    | api.models.PauseOnIOCommand
    | api.models.MarkerCommand
)
"""A command that is not a motion."""


class PlannedCommand(pydantic.BaseModel, frozen=True):
    """A command that is not a motion, placed on the trajectory."""

    index: int
    """Its index in the routine's ``commands``."""
    location: float
    command: StopCommand


class PlannedPauseOnIO(pydantic.BaseModel, frozen=True):
    """A ``pause_on_io``: from ``location`` to the end of the routine, the robot stands while
    the command's condition is true."""

    index: int
    """Its index in the routine's ``commands``."""
    location: float
    command: api.models.PauseOnIOCommand


class Stop(pydantic.BaseModel, frozen=True):
    """A place where the robot stands while the cursor runs commands in the routine's order."""

    location: float
    commands: list[PlannedCommand]


class Leg(pydantic.BaseModel, frozen=True):
    """A part of the routine that runs with one TCP. The robot stands where two legs meet.

    The first leg starts at the first location of its trajectory. Every other leg starts where
    the one before ends, whether its own trajectory counts on from there or from 0 again.
    """

    joint_trajectory: api.models.JointTrajectory
    tcp: str | None = None
    payload: str | None = None
    """The payload the leg was planned with. The cursor does not use it: the controller takes
    no payload with a trajectory or an execution."""


class PlannedCommandRoutine(pydantic.BaseModel, frozen=True):
    """The trajectory of a routine and everything that happens along it."""

    legs: list[Leg]
    stops: list[Stop]
    """In the order of their locations."""
    set_outputs: list[api.models.SetIO]
    """Outputs the controller writes as the robot passes them forward."""
    passing: list[PlannedCommand]
    """The commands the robot passes without stopping, in the order of their locations: an
    output of ``set_outputs`` or a marker. The cursor reports each as the robot passes it.
    With ``OutputMode.AT_STANDSTILL`` the robot stops at each and the cursor carries it out."""
    pauses_on_io: list[PlannedPauseOnIO] = []
