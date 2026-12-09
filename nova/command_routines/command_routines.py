"""Assemble NOVA CommandRoutine objects declaratively.

``command_routine`` builds a ``CommandRoutine`` (the generated ``api.models.CommandRoutine``
with resolve, plan, execute and stop) so a
routine reads as an ordered list of commands. ``with_settings`` stamps shared motion
settings onto a group of motion commands that do not define their own.
"""

from __future__ import annotations

import asyncio
import contextlib
import logging
import math
import warnings
from typing import TYPE_CHECKING

from pydantic import ConfigDict

from nova import api
from nova.command_routines.exceptions import (
    CommandRoutineError,
    UnsupportedRoutineCommand,
    error_from_api_exception,
)
from nova.command_routines.run import CommandRoutineRun, completed_or_raise, require_nats
from nova.config import CELL_NAME

if TYPE_CHECKING:
    from nova.cell.motion_group import MotionGroup
    from nova.core.nova import Nova

logger = logging.getLogger(__name__)

_MOTION_COMMANDS = (api.models.ExplicitPathMotionCommand, api.models.GeneratedPathMotionCommand)

DEFAULT_EXECUTE_TIMEOUT = 3600.0
"""Seconds a run of :meth:`CommandRoutine.execute` may take unless its ``timeout`` says otherwise."""


def command_routine(
    routine_id: str,
    *,
    commands: list[api.models.Command],
    motion_group_setup: api.models.MotionGroupSetup | None = None,
    tcp: str | None = None,
    start_joint_position: list[float] | None = None,
    default_motion_settings: api.models.MotionSettings | None = None,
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
        tcp: The routine-level tool-center-point identifier.
        start_joint_position: The starting joints a motion routine requires.
        default_motion_settings: The routine-level baseline motion settings.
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
        start_joint_position=start_joint_position,
        default_motion_settings=default_motion_settings,
        commands=commands,
        metadata=metadata,
    )


def with_settings(
    settings: api.models.MotionSettings, commands: list[api.models.Command]
) -> list[api.models.Command]:
    """Apply ``settings`` to motion commands in ``commands`` that lack their own.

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
    result: list[api.models.Command] = []
    for command in commands:
        if isinstance(command, _MOTION_COMMANDS) and command.motion_settings is None:
            result.append(command.model_copy(update={"motion_settings": settings}))
        else:
            result.append(command)
    return result


class CommandRoutine(api.models.CommandRoutine):
    """A CommandRoutine that NOVA plans and runs on a motion group.

    Extends the generated ``api.models.CommandRoutine`` (all its fields are available) with
    resolve, plan, execute, start_run and stop. NOVA plans the whole routine with its own context (TCP, start joint
    position, motion group setup, default motion settings) and runs that plan; the routine is sent as it
    is, without being converted into an action list. Poses must be inline poses in the ``world`` frame, resolve a
    routine stored in a Dataset first with :meth:`resolve`.

    Examples:
    >>> from nova.command_routines import set_io
    >>> routine = command_routine("io", commands=[set_io("OUT#1", True)])
    >>> routine.command_routine
    'io'
    """

    # `from_attributes` lets an `api.models.CommandRoutine` be validated into this type as-is.
    model_config = ConfigDict(from_attributes=True)

    @classmethod
    async def resolve(
        cls,
        nova: Nova,
        dataset: api.models.DatasetId,
        command_routine: str,
        *,
        cell: str = CELL_NAME,
        revision: int | None = None,
    ) -> CommandRoutine:
        """Fetch a command routine of a dataset stored on the NOVA instance, with its poses resolved.

        Every local pose reference and every pose in a dataset frame becomes an inline pose in the
        `world` frame, so the routine runs without the dataset.

        Args:
            nova: A NOVA instance.
            dataset: Identifier of the dataset that holds the routine.
            command_routine: Identifier of the routine within the dataset.
            cell: The cell the dataset belongs to.
            revision: Revision to use. When omitted, the latest revision is used.

        Raises:
            DatasetNotFoundError: The dataset, its revision or the routine does not exist.
            DatasetError: A pose of the routine cannot be resolved; the error names the pose.
        """
        from nova.datasets.datasets import _dataset_error

        try:
            resolved = await nova.api.datasets_api.resolve_dataset_command_routine(
                cell=cell, dataset=str(dataset), command_routine=command_routine, revision=revision
            )
        except api.ApiException as exc:
            raise _dataset_error(exc) from exc
        return cls.model_validate(resolved.model_dump())

    def _on(self, motion_group: MotionGroup) -> CommandRoutine:
        """The routine naming ``motion_group``; NOVA runs a routine on the motion group it names.

        An I/O-only routine (no ``motion_group_setup``) names none: NOVA rejects one that does.
        A routine that names another motion group is planned with its own setup, so the caller is
        warned.
        """
        if self.motion_group_setup is None or (
            self.motion_group is not None and self.motion_group.id == motion_group.id
        ):
            return self
        if self.motion_group is not None:
            warnings.warn(
                f"Routine '{self.command_routine}' names motion group '{self.motion_group.id}' "
                f"but runs on '{motion_group.id}', with its own motion_group_setup, tcp and "
                "start_joint_position. Replace them if they do not fit this robot.",
                UserWarning,
                stacklevel=3,
            )
        return self.model_copy(
            update={"motion_group": api.models.MotionGroupReference(id=motion_group.id)}
        )

    def _check_supported(self) -> None:
        """Reject what cannot reach NOVA as it is, before anything is sent."""
        if self.motion_group_setup is None:
            raise UnsupportedRoutineCommand(
                f"Routine '{self.command_routine}' is I/O-only (motion_group_setup is None), which "
                "cannot be run yet: the API client leaves out `motion_group_setup: None`, so NOVA "
                "would reject the routine."
            )

    async def plan(
        self, nova: Nova, motion_group: MotionGroup
    ) -> api.models.PlanCommandRoutineResponse:
        """Let NOVA plan the routine for ``motion_group`` without moving the robot.

        NOVA plans it with the routine's own context; a routine that names another motion group is
        planned for ``motion_group`` with the routine's ``motion_group_setup``. The plan holds the
        trajectory (``joint_trajectory``) and where each command happens on it. What is drawn is
        what runs: pass the plan to :meth:`execute` and the run follows it without planning again.

        Args:
            nova: The NOVA instance to plan on.
            motion_group: The motion group to plan for.

        Raises:
            CommandRoutineError: NOVA rejects the routine; the error names the command.
            UnsupportedRoutineCommand: The routine uses a feature NOVA does not implement yet, or is
                I/O-only (``motion_group_setup`` is ``None``), which cannot be sent yet.
        """
        self._check_supported()
        try:
            return await nova.api.command_routines_api.plan_command_routine(
                cell=motion_group.cell,
                plan_command_routine_request=api.models.PlanCommandRoutineRequest(
                    command_routine=self._on(motion_group), controller=motion_group.controller_id
                ),
            )
        except api.ApiException as exc:
            raise error_from_api_exception(exc) from exc

    async def execute(
        self,
        nova: Nova,
        motion_group: MotionGroup,
        plan: api.models.PlanCommandRoutineResponse | None = None,
        *,
        timeout: float = DEFAULT_EXECUTE_TIMEOUT,
    ) -> api.models.CommandRoutineRun:
        """Run the routine on ``motion_group`` and return once the run has completed.

        :meth:`start_run` and an ``await`` of the run it returns, in one call: NOVA runs the plan and
        never plans again and, like ``MotionGroup.execute``, the call waits until the robot is done.
        Cancelling the call stops the run. When the call raises, the run is not left running: it
        has ended, or ``execute`` stopped it.

        Args:
            nova: The NOVA instance to run on. Its NATS client must be connected.
            motion_group: The motion group to run on. It must be at the start of the plan's trajectory.
            plan: The plan to run, as returned by :meth:`plan` for this routine and ``motion_group``.
                When omitted, the routine is planned for ``motion_group`` first.
            timeout: Seconds the run may take, a positive finite number; one hour by default. When
                they have passed, the run is stopped; a run that turns out to have completed or
                failed just before is reported as such. For a run without a limit, use
                :meth:`start_run` and ``await`` the run.

        Raises:
            ValueError: ``timeout`` is not a positive finite number; nothing is started.
            CommandRoutineError: The run failed (``failure`` holds NOVA's cause and the command it
                failed at), was stopped, or did not end within ``timeout``; or :meth:`start_run`
                raised it. Without a connected NATS client, nothing is started.
            UnsupportedRoutineCommand: See :meth:`start_run`.
        """
        if timeout is None or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError(
                f"timeout must be a positive finite number of seconds, not {timeout!r}"
            )
        require_nats(nova)
        run = await self.start_run(nova, motion_group, plan)
        try:
            async with asyncio.timeout(timeout) as deadline:
                ended = await run._ended()
        except TimeoutError as exc:
            if not deadline.expired():
                await self._stop_quietly(nova, motion_group, run)
                raise
            ended = await self.stop(nova, motion_group, run)
            # The run may have ended just before the deadline, its end not yet seen: NOVA then
            # answers the stop with that end, which is the outcome, not the timeout.
            if ended.state not in (
                api.models.CommandRoutineRunState.COMPLETED,
                api.models.CommandRoutineRunState.FAILED,
            ):
                raise CommandRoutineError(
                    f"Run '{run.run}' of routine '{self.command_routine}' did not end within the "
                    f"timeout of {timeout} s and was stopped"
                ) from exc
        except asyncio.CancelledError:
            # A failing stop is logged: the cancellation must reach the caller as such.
            await asyncio.shield(self._stop_quietly(nova, motion_group, run))
            raise
        except Exception:
            # The run could not be followed to its end; do not leave the robot moving.
            await self._stop_quietly(nova, motion_group, run)
            raise
        return completed_or_raise(ended)

    @classmethod
    async def _stop_quietly(
        cls, nova: Nova, motion_group: MotionGroup, run: api.models.CommandRoutineRun
    ) -> None:
        """Stop ``run`` on the way out of a failure; a failing stop does not hide that failure."""
        try:
            await cls.stop(nova, motion_group, run)
        except Exception as error:  # noqa: BLE001 - the original failure is raised instead
            logger.warning(f"Could not stop run '{run.run}': {error!r}")

    async def start_run(
        self,
        nova: Nova,
        motion_group: MotionGroup,
        plan: api.models.PlanCommandRoutineResponse | None = None,
    ) -> CommandRoutineRun:
        """Start the routine on ``motion_group``; NOVA runs the plan and never plans again.

        Returns the run once NOVA has accepted it, not when the robot is done. ``await run`` waits
        until it has completed, :meth:`stop` stops it. Cancelling the call while NOVA starts the
        run waits for NOVA's answer and stops the run it started, so nothing is left running.

        Args:
            nova: The NOVA instance to run on.
            motion_group: The motion group to run on. It must be at the start of the plan's trajectory.
            plan: The plan to run, as returned by :meth:`plan` for this routine and ``motion_group``.
                When omitted, the routine is planned for ``motion_group`` first.

        Raises:
            CommandRoutineError: The plan is of another routine or for another motion group (NOVA
                does not compare them), or NOVA rejects the plan; the error names the command.
            UnsupportedRoutineCommand: The routine uses a feature NOVA does not implement yet, or is
                I/O-only (``motion_group_setup`` is ``None``), which cannot be sent yet.
        """
        self._check_supported()
        if plan is None:
            plan = await self.plan(nova, motion_group)
        if plan.command_routine != self.command_routine:
            raise CommandRoutineError(
                f"The plan is of routine '{plan.command_routine}', not of '{self.command_routine}'"
            )
        if plan.motion_group is not None and plan.motion_group.id != motion_group.id:
            raise CommandRoutineError(
                f"The plan is for motion group '{plan.motion_group.id}', not for "
                f"'{motion_group.id}'; plan the routine for '{motion_group.id}'"
            )
        # NOVA may start the run before its answer arrives. Shielded, a cancel cannot drop that
        # answer: it is awaited for the run id, the run is stopped and the cancel goes on.
        start = asyncio.ensure_future(
            nova.api.command_routines_api.start_command_routine_run(
                cell=motion_group.cell,
                controller=motion_group.controller_id,
                start_command_routine_run_request=api.models.StartCommandRoutineRunRequest.model_validate(
                    plan.model_dump()
                ),
            )
        )
        try:
            run = await asyncio.shield(start)
        except asyncio.CancelledError:
            await self._stop_once_started(nova, motion_group, start)
            raise
        except api.ApiException as exc:
            raise error_from_api_exception(exc) from exc
        return CommandRoutineRun._started(nova, motion_group.cell, run)

    @classmethod
    async def _stop_once_started(
        cls,
        nova: Nova,
        motion_group: MotionGroup,
        start: asyncio.Future[api.models.CommandRoutineRun],
    ) -> None:
        """Wait for the start request of a cancelled call to end and stop the run it started.

        Further cancels while waiting do not end the wait: without the run's id, the robot would
        move on untracked. A start that fails started nothing to stop.
        """
        while not start.done():
            with contextlib.suppress(asyncio.CancelledError, Exception):
                await asyncio.shield(start)
        if start.cancelled() or start.exception() is not None:
            return
        await asyncio.shield(cls._stop_quietly(nova, motion_group, start.result()))

    @staticmethod
    async def stop(
        nova: Nova, motion_group: MotionGroup, run: api.models.CommandRoutineRun | str
    ) -> api.models.CommandRoutineRun:
        """Stop a run: the robot stops and no further outputs of the run are written.

        Stopping a run that already ended succeeds and leaves its state unchanged.

        Args:
            nova: The NOVA instance the run belongs to.
            motion_group: A motion group of the controller the run belongs to.
            run: The run, or its id, as returned by :meth:`start_run`.
        """
        run_id = run if isinstance(run, str) else run.run
        try:
            return await nova.api.command_routines_api.stop_command_routine_run(
                cell=motion_group.cell, controller=motion_group.controller_id, run=run_id
            )
        except api.ApiException as exc:
            raise error_from_api_exception(exc) from exc
