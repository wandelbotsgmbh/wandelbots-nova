import io
import sys
import threading
from collections.abc import Awaitable, Iterable, Iterator
from contextlib import contextmanager
from contextvars import ContextVar
from typing import Any, TextIO

import anyio
from exceptiongroup import ExceptionGroup


class Tee(io.StringIO):
    def __init__(self, stream: TextIO, *args, **kwargs) -> None:
        self.stream = stream
        super().__init__(*args, **kwargs)

    def write(self, string: str) -> int:
        self.stream.write(string)
        return super().write(string)


_stdout_capture: ContextVar[Tee | None] = ContextVar("_stdout_capture", default=None)
_stdout_lock = threading.Lock()
_stdout_captures: list[Tee] = []
# The only active capture, if exactly one is active; read without the lock
_sole_stdout_capture: Tee | None = None


class _ContextStdout:
    """Process-wide stdout that writes to the capture of the current context, if any.

    Writes from a context without a capture, e.g. a plain `threading.Thread` started by a
    program, go to the capture only while it is the only one. Every other attribute
    (`encoding`, `isatty()`, `fileno()`, ...) is the real stream's.
    """

    def __init__(self, fallback: TextIO) -> None:
        self.fallback = fallback

    def _target(self) -> TextIO:
        return _stdout_capture.get() or _sole_stdout_capture or self.fallback

    def write(self, string: str) -> int:
        return self._target().write(string)

    def writelines(self, lines: Iterable[str]) -> None:
        self._target().writelines(lines)

    def flush(self) -> None:
        self._target().flush()

    def __getattr__(self, name: str) -> Any:
        return getattr(self.fallback, name)


def _set_sole_stdout_capture() -> None:
    global _sole_stdout_capture
    _sole_stdout_capture = _stdout_captures[0] if len(_stdout_captures) == 1 else None


@contextmanager
def capture_stdout() -> Iterator[Tee]:
    """Capture what the current context prints, while still printing it.

    Unlike `contextlib.redirect_stdout`, captures of runs that overlap in different threads
    stay separate, and `sys.stdout` is restored once the last capture ends.
    """
    with _stdout_lock:
        # Someone else (e.g. pytest) may have replaced sys.stdout since the last capture began.
        if not isinstance(sys.stdout, _ContextStdout):
            sys.stdout = _ContextStdout(sys.stdout)
        tee = Tee(sys.stdout.fallback)
        _stdout_captures.append(tee)
        _set_sole_stdout_capture()
    token = _stdout_capture.set(tee)
    try:
        yield tee
    finally:
        _stdout_capture.reset(token)
        with _stdout_lock:
            _stdout_captures.remove(tee)
            _set_sole_stdout_capture()
            if not _stdout_captures and isinstance(sys.stdout, _ContextStdout):
                sys.stdout = sys.stdout.fallback


async def stoppable_run(run: Awaitable[None], stop: Awaitable[None]) -> None:
    async def group():
        run_scope = anyio.CancelScope(shield=True)
        stop_scope = anyio.CancelScope()

        async def waiter():
            with stop_scope:
                await stop
                run_scope.cancel()

        async def runner():
            with run_scope:
                await run
                stop_scope.cancel()

        async with anyio.create_task_group() as tg:
            tg.start_soon(runner)
            tg.start_soon(waiter)

    try:
        await group()
    except ExceptionGroup as eg:
        # since we only have two tasks, we can be sure that the first exception is the one we want to raise
        # in case of debugging, one might want to log all exceptions
        raise eg.exceptions[0]


def ensure_trailing_newline(s: str):
    if not s:
        return s
    return s if s[-1] == "\n" else s + "\n"
