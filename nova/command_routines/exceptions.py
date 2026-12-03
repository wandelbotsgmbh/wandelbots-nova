from nova import api


class CommandRoutineError(Exception):
    """Base class for all nova.command_routines errors.

    Attributes:
        status: The HTTP status NOVA answered with, e.g. 409 for a busy motion group, which is worth
            retrying, or 422 for a routine NOVA rejects. ``None`` when the SDK raised the error.
        failure: NOVA's failure with its ``code``, ``command_index`` and, for a planning failure,
            where on the trajectory it happened. ``None`` when NOVA sent none.
    """

    def __init__(
        self,
        message: str,
        *,
        status: int | None = None,
        failure: api.models.CommandRoutineFailure | None = None,
    ):
        super().__init__(message)
        self.status = status
        self.failure = failure


class UnsupportedRoutineCommand(CommandRoutineError):
    """The routine uses a feature NOVA cannot execute yet; the message names the command."""


def error_from_api_exception(exc: api.ApiException) -> CommandRoutineError:
    """Map a raw API-client exception onto the stable `nova.command_routines` exception type.

    NOVA's message already names the command, its index and the reason, so it is reused as-is.
    A 501 means NOVA cannot execute a feature of the routine yet.
    """
    failure = (api.models.Error, api.models.CommandRoutineFailure)
    message = exc.data.message if isinstance(exc.data, failure) else str(exc)
    error_cls = UnsupportedRoutineCommand if exc.status == 501 else CommandRoutineError
    return error_cls(
        message,
        status=exc.status,
        failure=exc.data if isinstance(exc.data, api.models.CommandRoutineFailure) else None,
    )
