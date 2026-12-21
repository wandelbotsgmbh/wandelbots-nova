"""Plan, start, follow and stop command routines on a controller.

NOVA scopes command routines to a controller: it plans a routine for a controller, and starts,
reads and stops its runs under ``cells/{cell}/controllers/{controller}``. The motion group a
routine runs on is a field of the routine and of its plan, not a parameter of any call. These
functions take that scope; :class:`nova.cell.controller.Controller` offers them as methods.
"""

from __future__ import annotations

import asyncio
import contextlib
import logging
import math
import warnings
from typing import TYPE_CHECKING

from nova import api
from nova.command_routines.command_routines import CommandRoutine
from nova.command_routines.exceptions import (
    CommandRoutineError,
    UnsupportedRoutineCommand,
    error_from_api_exception,
)
from nova.command_routines.run import (
    CommandRoutineRun,
    ControllerScope,
    completed_or_raise,
    require_nats,
    stop_run,
)

if TYPE_CHECKING:
    from nova.cell.motion_group import MotionGroup

logger = logging.getLogger(__name__)

DEFAULT_EXECUTE_TIMEOUT = 3600.0
"""Seconds a run of :meth:`Controller.execute_routine` may take unless its ``timeout`` says otherwise."""

_ENDED_BY_ITSELF = (
    api.models.CommandRoutineRunState.COMPLETED,
    api.models.CommandRoutineRunState.FAILED,
)


def _motion_group_id(motion_group: MotionGroup | str | None) -> str | None:
    return (
        motion_group if motion_group is None or isinstance(motion_group, str) else motion_group.id
    )


def _on_controller(scope: ControllerScope, motion_group: str) -> bool:
    """Whether ``motion_group`` (an id such as ``0@kuka``) belongs to the controller of ``scope``."""
    return motion_group.rpartition("@")[2] == scope.controller


def _check_override(scope: ControllerScope, routine: CommandRoutine, override: str | None) -> None:
    """Reject a ``motion_group`` argument the routine cannot run on, before anything is sent."""
    if override is None:
        return
    if routine.motion_group_setup is None:
        raise ValueError(
            f"Routine '{routine.command_routine}' is I/O-only (motion_group_setup is None) and "
            f"runs on no motion group; do not pass motion_group '{override}'"
        )
    if not _on_controller(scope, override):
        raise ValueError(
            f"Motion group '{override}' is not a motion group of controller '{scope.controller}'"
        )


def _to_send(
    scope: ControllerScope, routine: CommandRoutine, override: str | None
) -> CommandRoutine:
    """The routine as NOVA is asked to plan it: naming the motion group it runs on.

    NOVA runs a routine on the motion group it names. Without ``override`` that is the routine's
    own; with one, a copy naming ``override`` is sent and the caller is warned when the routine
    names another motion group, since its own setup, TCP and start position are used.
    An I/O-only routine names none: NOVA rejects one that does.
    """
    _check_override(scope, routine, override)
    if routine.motion_group_setup is None:
        return routine
    named = routine.motion_group.id if routine.motion_group is not None else None
    if override is None:
        if named is None:
            raise ValueError(
                f"Routine '{routine.command_routine}' names no motion group; pass the motion "
                "group to run it on as `motion_group`"
            )
        if not _on_controller(scope, named):
            raise ValueError(
                f"Routine '{routine.command_routine}' names motion group '{named}', which is not "
                f"a motion group of controller '{scope.controller}'; run it on that motion "
                "group's controller, or pass `motion_group`"
            )
        return routine
    if named == override:
        return routine
    if named is not None:
        warnings.warn(
            f"Routine '{routine.command_routine}' names motion group '{named}' but runs on "
            f"'{override}', with its own motion_group_setup, tcp and start_joint_position. "
            "Replace them if they do not fit this robot.",
            UserWarning,
            stacklevel=4,
        )
    return routine.model_copy(update={"motion_group": api.models.MotionGroupReference(id=override)})


def _check_supported(routine: CommandRoutine) -> None:
    """Reject what cannot reach NOVA as it is, before anything is sent."""
    if routine.motion_group_setup is None:
        raise UnsupportedRoutineCommand(
            f"Routine '{routine.command_routine}' is I/O-only (motion_group_setup is None), which "
            "cannot be run yet: the API client leaves out `motion_group_setup: None`, so NOVA "
            "would reject the routine."
        )


def _check_plan(
    scope: ControllerScope,
    routine: CommandRoutine,
    plan: api.models.PlanCommandRoutineResponse,
    override: str | None,
) -> None:
    """Refuse a plan that does not fit; NOVA runs any plan on any robot of the controller."""
    if plan.command_routine != routine.command_routine:
        raise CommandRoutineError(
            f"The plan is of routine '{plan.command_routine}', not of '{routine.command_routine}'"
        )
    planned = plan.motion_group.id if plan.motion_group is not None else None
    if planned is not None and not _on_controller(scope, planned):
        raise CommandRoutineError(
            f"The plan is for motion group '{planned}', which is not a motion group of "
            f"controller '{scope.controller}'"
        )
    if override is not None and planned != override:
        raise CommandRoutineError(
            f"The plan is for motion group '{planned}', not for '{override}'; plan the routine "
            f"for '{override}'"
        )


async def plan_routine(
    scope: ControllerScope, routine: CommandRoutine, motion_group: MotionGroup | str | None = None
) -> api.models.PlanCommandRoutineResponse:
    """Let NOVA plan ``routine`` on the controller of ``scope``; nothing moves."""
    sent = _to_send(scope, routine, _motion_group_id(motion_group))
    _check_supported(routine)
    try:
        plan = await scope.api.command_routines_api.plan_command_routine(
            cell=scope.cell,
            plan_command_routine_request=api.models.PlanCommandRoutineRequest(
                command_routine=sent, controller=scope.controller
            ),
        )
    except api.ApiException as exc:
        error = error_from_api_exception(exc)
        await _show_in_viewers(scope, sent, error=error)
        raise error from exc
    await _show_in_viewers(scope, sent, plan=plan)
    return plan


async def _show_in_viewers(
    scope: ControllerScope,
    routine: CommandRoutine,
    plan: api.models.PlanCommandRoutineResponse | None = None,
    error: CommandRoutineError | None = None,
) -> None:
    """Show the plan of ``routine``, or why planning it failed, in the active viewers."""
    from nova.viewers import get_viewer_manager

    viewers = get_viewer_manager()
    if not viewers.has_active_viewers or routine.motion_group is None:
        return
    from nova.cell.motion_group import MotionGroup
    from nova.viewers.plan import from_routine

    # Showing a plan must never change the outcome of planning it.
    try:
        motion_group = MotionGroup(
            api_client=scope.api,
            cell=scope.cell,
            controller_id=scope.controller,
            motion_group_id=routine.motion_group.id,
            nats_client=scope.nats,
        )
        await viewers.log_plan(from_routine(routine, motion_group, plan=plan, error=error))
    except Exception as exc:  # noqa: BLE001 - a viewer is not worth a plan
        logger.warning(
            f"Could not show routine '{routine.command_routine}' in the viewers: {exc!r}"
        )


async def start_routine(
    scope: ControllerScope,
    routine: CommandRoutine,
    plan: api.models.PlanCommandRoutineResponse | None = None,
    motion_group: MotionGroup | str | None = None,
) -> CommandRoutineRun:
    """Start ``plan`` (made first when omitted) and return the run once NOVA accepted it."""
    override = _motion_group_id(motion_group)
    if plan is None:
        plan = await plan_routine(scope, routine, override)
    else:
        _check_override(scope, routine, override)
        _check_supported(routine)
        _check_plan(scope, routine, plan, override)
    # NOVA may start the run before its answer arrives. Shielded, a cancel cannot drop that
    # answer: it is awaited for the run id, the run is stopped and the cancel goes on.
    starting = asyncio.ensure_future(
        scope.api.command_routines_api.start_command_routine_run(
            cell=scope.cell,
            controller=scope.controller,
            start_command_routine_run_request=api.models.StartCommandRoutineRunRequest.model_validate(
                plan.model_dump()
            ),
        )
    )
    try:
        run = await asyncio.shield(starting)
    except asyncio.CancelledError:
        await _stop_once_started(scope, starting)
        raise
    except api.ApiException as exc:
        raise error_from_api_exception(exc) from exc
    return CommandRoutineRun._started(scope, run)


async def execute_routine(
    scope: ControllerScope,
    routine: CommandRoutine,
    plan: api.models.PlanCommandRoutineResponse | None = None,
    motion_group: MotionGroup | str | None = None,
    *,
    timeout: float = DEFAULT_EXECUTE_TIMEOUT,
) -> api.models.CommandRoutineRun:
    """:func:`start_routine` and an ``await`` of the run, bounded by ``timeout``; never leaves it running."""
    if timeout is None or not math.isfinite(timeout) or timeout <= 0:
        raise ValueError(f"timeout must be a positive finite number of seconds, not {timeout!r}")
    require_nats(scope.nats)
    run = await start_routine(scope, routine, plan, motion_group)
    try:
        async with asyncio.timeout(timeout) as deadline:
            ended = await run._ended()
    except TimeoutError as exc:
        if not deadline.expired():
            await _stop_quietly(scope, run)
            raise
        ended = await stop_run(scope, run)
        # The run may have ended just before the deadline, its end not yet seen: NOVA then
        # answers the stop with that end, which is the outcome, not the timeout.
        if ended.state not in _ENDED_BY_ITSELF:
            raise CommandRoutineError(
                f"Run '{run.run}' of routine '{routine.command_routine}' did not end within the "
                f"timeout of {timeout} s and was stopped"
            ) from exc
    except asyncio.CancelledError:
        # A failing stop is logged: the cancellation must reach the caller as such.
        await asyncio.shield(_stop_quietly(scope, run))
        raise
    except Exception:
        # The run could not be followed to its end; do not leave the robot moving.
        await _stop_quietly(scope, run)
        raise
    return completed_or_raise(ended)


async def _stop_quietly(scope: ControllerScope, run: api.models.CommandRoutineRun) -> None:
    """Stop ``run`` on the way out of a failure; a failing stop does not hide that failure."""
    try:
        await stop_run(scope, run)
    except Exception as error:  # noqa: BLE001 - the original failure is raised instead
        logger.warning(f"Could not stop run '{run.run}': {error!r}")


async def _stop_once_started(
    scope: ControllerScope, starting: asyncio.Future[api.models.CommandRoutineRun]
) -> None:
    """Wait for the start request of a cancelled call to end and stop the run it started.

    Further cancels while waiting do not end the wait: without the run's id, the robot would
    move on untracked. A start that fails started nothing to stop.
    """
    while not starting.done():
        with contextlib.suppress(asyncio.CancelledError, Exception):
            await asyncio.shield(starting)
    if starting.cancelled() or starting.exception() is not None:
        return
    await asyncio.shield(_stop_quietly(scope, starting.result()))
