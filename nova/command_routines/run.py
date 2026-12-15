"""A started command routine run that can be awaited until it ends."""

from __future__ import annotations

import asyncio
import contextlib
import logging
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

from pydantic import PrivateAttr

from nova import api
from nova.command_routines.exceptions import CommandRoutineError, error_from_api_exception
from nova.core.nats_state import ReconnectSignal, nats_usable

if TYPE_CHECKING:
    from nova.core.gateway import ApiGateway

logger = logging.getLogger(__name__)

_ENDED = {
    api.models.CommandRoutineRunState.COMPLETED,
    api.models.CommandRoutineRunState.FAILED,
    api.models.CommandRoutineRunState.STOPPED,
}
_RECONNECTED = object()

REREAD_SECONDS = 5.0
"""Seconds without a message on the run's subject after which an awaited run is read again."""


def completed_or_raise(run: api.models.CommandRoutineRun) -> api.models.CommandRoutineRun:
    """``run`` when it has completed; :class:`CommandRoutineError` when it failed or was stopped."""
    if run.state != api.models.CommandRoutineRunState.COMPLETED:
        cause = f": {run.error.message}" if run.error is not None else ""
        raise CommandRoutineError(
            f"Run '{run.run}' of routine '{run.command_routine}' ended {run.state.value}{cause}",
            failure=run.error,
        )
    return run


@dataclass(frozen=True)
class ControllerScope:
    """Where NOVA keeps a controller's command routines: its cell and controller, and how to reach them."""

    api: ApiGateway
    nats: Any
    cell: str
    controller: str


def require_nats(nats_client: Any) -> Any:
    """``nats_client``; waiting for a run needs one that is connected."""
    if not nats_usable(nats_client):
        raise CommandRoutineError(
            "Waiting for a command routine run needs a connected NATS client; open Nova first "
            "(`async with Nova() as nova`)"
        )
    return nats_client


async def stop_run(
    scope: ControllerScope, run: api.models.CommandRoutineRun | str
) -> api.models.CommandRoutineRun:
    """Stop ``run`` (a run or its id) on the controller of ``scope``."""
    run_id = run if isinstance(run, str) else run.run
    try:
        return await scope.api.command_routines_api.stop_command_routine_run(
            cell=scope.cell, controller=scope.controller, run=run_id
        )
    except api.ApiException as exc:
        raise error_from_api_exception(exc) from exc


class CommandRoutineRun(api.models.CommandRoutineRun):
    """A run returned by :meth:`Controller.start_routine`; await it to wait until it has ended.

    Its fields are the run as NOVA accepted it. ``await run`` follows the run on NATS, reading it
    again when no message has come for a few seconds, and returns the run once it has completed,
    or raises :class:`CommandRoutineError` when it failed or was stopped. It has no timeout of its
    own; wrap it in ``asyncio.timeout`` to bound the wait.
    Cancelling the ``await`` only stops waiting: the run goes on until :meth:`stop`.
    """

    _scope: ControllerScope = PrivateAttr()

    @classmethod
    def _started(
        cls, scope: ControllerScope, run: api.models.CommandRoutineRun
    ) -> CommandRoutineRun:
        started = cls.model_validate(run.model_dump())
        started._scope = scope
        return started

    async def stop(self) -> api.models.CommandRoutineRun:
        """Stop the run: the robot stops and no further outputs of the run are written.

        Returns the run as NOVA stopped it. Stopping a run that already ended succeeds and
        leaves its state unchanged.
        """
        return await stop_run(self._scope, self)

    def __hash__(self) -> int:
        # Pydantic models are unhashable by default; asyncio.gather keys its internal dict by awaitable.
        return hash((self.controller, self.run))

    def __await__(self):
        return self._completed().__await__()

    async def _completed(self) -> api.models.CommandRoutineRun:
        return completed_or_raise(await self._ended())

    async def _ended(self) -> api.models.CommandRoutineRun:
        """Follow the run on NATS until it has ended, in whatever state.

        NATS does not replay messages, so the run is read once after subscribing (it may have
        ended before) and again after every reconnect (it may have ended while the connection
        was down). It is also read whenever no message has arrived for ``REREAD_SECONDS``: the
        message that the run ended can be lost without any reconnect (NATS closed for good,
        e.g. by ``Nova.close()``, a client without reconnects, a slow consumer, a restarted
        publisher), and the wait must still end.

        Raises:
            CommandRoutineError: There is no connected NATS client, or NOVA did not answer a read
                of the run.
        """
        nats_client = require_nats(self._scope.nats)
        subject = (
            f"nova.v2.cells.{self._scope.cell}.controllers.{self.controller}"
            f".command-routines.runs.{self.run}"
        )
        updates: asyncio.Queue[api.models.CommandRoutineRun | object] = asyncio.Queue()

        async def on_message(message) -> None:
            try:
                await updates.put(api.models.CommandRoutineRun.model_validate_json(message.data))
            except ValueError as error:
                logger.debug(f"Unparseable command routine run message: {error!r}")

        reconnects: asyncio.Task | None = None
        subscription = None
        try:
            reconnects = _relay_reconnects(nats_client, updates)
            subscription = await nats_client.subscribe(subject, cb=on_message)
            run = await self._read()
            while run.state not in _ENDED:
                try:
                    update = await asyncio.wait_for(updates.get(), timeout=REREAD_SECONDS)
                except TimeoutError:
                    run = await self._read()
                    continue
                if update is _RECONNECTED:
                    # Nova's reopen starts without subscriptions
                    with contextlib.suppress(Exception):
                        await subscription.unsubscribe()
                    subscription = await nats_client.subscribe(subject, cb=on_message)
                    run = await self._read()
                elif isinstance(update, api.models.CommandRoutineRun) and update.run == self.run:
                    run = update
            return run
        finally:
            if reconnects is not None:
                reconnects.cancel()
            if subscription is not None:
                with contextlib.suppress(Exception):
                    await subscription.unsubscribe()

    async def _read(self) -> api.models.CommandRoutineRun:
        try:
            return await self._scope.api.command_routines_api.get_command_routine_run(
                cell=self._scope.cell, controller=self.controller, run=self.run
            )
        except api.ApiException as exc:
            raise error_from_api_exception(exc) from exc


def _relay_reconnects(nats_client, queue: asyncio.Queue) -> asyncio.Task | None:
    """Put ``_RECONNECTED`` on ``queue`` after every NATS reconnect from now on.

    Clients without a ``reconnected`` signal (plain ``nats.NATS``, test doubles) get no relay.
    """
    signal = getattr(nats_client, "reconnected", None)
    if not isinstance(signal, ReconnectSignal):
        return None
    since = signal.generation

    async def relay() -> None:
        nonlocal since
        while True:
            await signal.wait(since)
            since = signal.generation
            await queue.put(_RECONNECTED)

    return asyncio.create_task(relay())
