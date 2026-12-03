from __future__ import annotations

import contextvars
import logging
from datetime import datetime
from typing import TYPE_CHECKING, Any

import nats.errors
from pydantic import BaseModel, Field

from nova.core.nats_state import nats_usable
from nova.utils import timestamp

if TYPE_CHECKING:
    from nova import Nova
    from nova.datasets import Dataset

current_program_context_var: contextvars.ContextVar["ProgramContext | None"] = (
    contextvars.ContextVar("current_program_context_var", default=None)
)


logger = logging.getLogger(__name__)

# How long ctx.checkpoint() waits for a reply before it asks again. If the host is gone, the
# next request finds no responder and the program continues, so this bounds a lost pause.
CHECKPOINT_REQUEST_TIMEOUT = 30.0


class ProgramCheckpoint(BaseModel):
    """Request a program sends at `ctx.checkpoint()`. A host replies once the run may go on."""

    run: str | None = Field(description="Unique identifier of the program run")
    program: str = Field(description="Unique identifier of the program")
    app: str = Field(description="The app name where the program is hosted")
    timestamp: datetime = Field(description="The RFC3339 timestamp when the message was created")


class ProgramProgress(BaseModel):
    """Event a program publishes at `ctx.report_progress()`."""

    run: str | None = Field(description="Unique identifier of the program run")
    program: str = Field(description="Unique identifier of the program")
    app: str = Field(description="The app name where the program is hosted")
    index: int = Field(description="Progress index chosen by the program, e.g. the current step")
    message: str | None = Field(default=None, description="Human-readable progress message")
    timestamp: datetime = Field(description="The RFC3339 timestamp when the message was created")


class ProgramContext:
    """Context passed into every program execution."""

    def __init__(
        self,
        nova: Nova,
        program_id: str | None = None,
        dataset: Dataset | None = None,
        *,
        app_name: str | None = None,
        run_id: str | None = None,
    ):
        self._nova = nova
        self._program_id = program_id
        self._cell = nova.cell()
        self._dataset = dataset
        self._app_name = app_name
        self._run_id = run_id

    @property
    def nova(self) -> Nova:
        """Returns the Nova instance for the program."""
        return self._nova

    @property
    def cell(self):
        """Returns the default cell for the program, if available."""
        return self._cell

    @property
    def program_id(self) -> str | None:
        """Returns the program ID for the program."""
        return self._program_id

    @property
    def dataset(self) -> Dataset | None:
        """Returns the dataset requested for the program.

        This is resolved once, before the program body starts running, so
        accessing this property does not require awaiting anything.
        """
        return self._dataset

    def cycle(self, extra: dict[str, Any] | None = None):
        """Create a Cycle with program pre-populated in the extra data."""
        from nova.events import Cycle

        if self._cell is None:
            raise AttributeError(
                "ProgramContext.cell is not available; the provided Nova instance does not expose cell()."
            )

        merged_extra = {"program": self.program_id} if self.program_id else {}
        if extra:
            merged_extra.update(extra)
        return Cycle(cell=self.cell, extra=merged_extra)

    def _host_subject(self, kind: str) -> str | None:
        """Subject of a host message, or None if no host can listen (no app or no NATS)."""
        if not (self._app_name and self._program_id) or not nats_usable(self._nova.nats):
            return None
        return f"nova.v2.cells.{self._cell.id}.programs.{self._app_name}.{self._program_id}.{kind}"

    async def checkpoint(self) -> None:
        """Pause point: wait here while a host (e.g. NovaFlow) holds the run.

        Sends a request on `nova.v2.cells.{cell}.programs.{app}.{program}.checkpoint` and
        returns once a host replies. Returns at once when nobody listens, e.g. when the
        program was started from NOVA. Without a reply the request is sent again every
        `CHECKPOINT_REQUEST_TIMEOUT` seconds, so a lost host releases the program within
        that time. Stopping the program while it waits here ends the run as STOPPED.
        """
        subject = self._host_subject("checkpoint")
        if subject is None or self._app_name is None or self._program_id is None:
            return
        while True:
            payload = ProgramCheckpoint(
                run=self._run_id,
                program=self._program_id,
                app=self._app_name,
                timestamp=timestamp.now_utc(),
            )
            try:
                await self._nova.nats.request(
                    subject, payload.model_dump_json().encode(), timeout=CHECKPOINT_REQUEST_TIMEOUT
                )
                return
            except nats.errors.NoRespondersError:
                return
            except nats.errors.TimeoutError:
                continue
            except Exception as e:
                logger.warning(f"Checkpoint of program {self._program_id} skipped: {e}")
                return

    async def report_progress(self, index: int, message: str | None = None) -> None:
        """Publish a progress event on `nova.v2.cells.{cell}.programs.{app}.{program}.progress`.

        Never raises: without NATS this does nothing, and publish errors are logged.
        """
        subject = self._host_subject("progress")
        if subject is None or self._app_name is None or self._program_id is None:
            return
        try:
            payload = ProgramProgress(
                run=self._run_id,
                program=self._program_id,
                app=self._app_name,
                index=index,
                message=message,
                timestamp=timestamp.now_utc(),
            )
            await self._nova.nats.publish(subject, payload.model_dump_json().encode())
        except Exception as e:
            logger.warning(f"Progress of program {self._program_id} not published: {e}")
