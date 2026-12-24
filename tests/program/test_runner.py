import asyncio
import contextlib
import sys
import threading
from types import SimpleNamespace

import anyio
import pytest
from loguru import logger
from pydantic import BaseModel

import nova
from nova import api, run_program
from nova.cell import virtual_controller
from nova.cell.simulation import SimulatedRobotCell
from nova.program.exceptions import NotPlannableError
from nova.program.function import Program, ProgramOutputError
from nova.program.runner import (
    ProgramRunner,
    ProgramStatus,
    PythonProgramRunner,
    _cleanup_preconditions,
    _ensure_preconditions,
)
from nova.program.utils import capture_stdout


@nova.program()
async def hello_world_program(ctx: nova.ProgramContext):
    print("Hello, world")


class TestProgramRunner(ProgramRunner):
    """Concrete implementation of ProgramRunner for testing"""

    def __init__(
        self,
        program: Program,
        inputs: dict,
        should_fail: bool = False,
        should_not_plannable: bool = False,
    ):
        super().__init__(program, inputs=inputs)
        self._should_fail = should_fail
        self._should_not_plannable = should_not_plannable

    async def _run(self, execution_context):
        if self._should_not_plannable:
            raise NotPlannableError(location=None, value="Test not plannable error")
        if self._should_fail:
            raise RuntimeError("Test failure")
        self._program_run.state = api.models.ProgramRunState.RUNNING


def test_program_runner_initialization():
    # Test basic initialization
    runner = TestProgramRunner(hello_world_program, inputs={})

    assert runner.run_id is not None
    assert runner.state == api.models.ProgramRunState.PREPARING
    assert not runner.is_running()


@pytest.mark.integration
def test_program_runner_state_transitions() -> None:
    runner = TestProgramRunner(hello_world_program, inputs={})

    # Test state transitions
    assert runner.state == api.models.ProgramRunState.PREPARING
    runner.start(sync=True)
    assert runner.state == api.models.ProgramRunState.COMPLETED  # type: ignore


@pytest.mark.integration
def test_program_runner_stop():
    runner = TestProgramRunner(hello_world_program, inputs={})

    # Test stopping before start
    with pytest.raises(RuntimeError):
        runner.stop()

    # Test stopping after start
    runner.start(sync=True)
    assert runner.state == api.models.ProgramRunState.COMPLETED
    assert not runner.is_running()


@pytest.mark.integration
def test_program_runner_double_start():
    runner = TestProgramRunner(hello_world_program, inputs={})

    # Test starting twice
    runner.start(sync=True)
    with pytest.raises(RuntimeError):
        runner.start()


@pytest.mark.integration
def test_program_runner_error_handling():
    # Test general exception handling
    with pytest.raises(RuntimeError):
        runner = TestProgramRunner(hello_world_program, inputs={}, should_fail=True)
        runner.start(sync=True)
        assert runner.state == api.models.ProgramRunState.FAILED
        assert runner.program_run.error is not None
        assert runner.program_run.traceback is not None

    # Test NotPlannableError handling
    with pytest.raises(NotPlannableError):
        runner = TestProgramRunner(hello_world_program, inputs={}, should_not_plannable=True)
        runner.start(sync=True)
        assert runner.state == api.models.ProgramRunState.FAILED
        assert "NotPlannableError" in runner.program_run.error


@pytest.mark.integration
def test_program_runner_logs_and_stdout():
    runner = TestProgramRunner(hello_world_program, inputs={})

    # Test initial state
    assert runner.program_run.logs is None
    assert runner.program_run.stdout is None

    # Run the program
    runner.start(sync=True)

    # Verify logs and stdout are captured
    assert runner.program_run.logs is not None
    assert runner.program_run.stdout is not None


@pytest.mark.integration
def test_simple_program():
    @nova.program()
    async def test_program(ctx: nova.ProgramContext):
        print("Hello, world")

    runner = run_program(test_program)
    assert runner.state == api.models.ProgramRunState.COMPLETED
    assert runner.program_run.error is None


def _fake_nova(ensured: list[str], deleted: list[str], delete_started=None, delete_done=None):
    async def ensure_controller(controller_config):
        ensured.append(controller_config.name)
        return SimpleNamespace(id=controller_config.name)

    async def delete_robot_controller(name):
        await anyio.sleep(0)
        if delete_started is not None:
            delete_started.set()
            await delete_done.wait()
        deleted.append(name)

    return SimpleNamespace(
        cell=lambda: SimpleNamespace(
            ensure_controller=ensure_controller, delete_robot_controller=delete_robot_controller
        )
    )


def _preconditions(cleanup: bool) -> nova.ProgramPreconditions:
    return nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name="shared-ctrl", manufacturer=api.models.Manufacturer.UNIVERSALROBOTS
            )
        ],
        cleanup_controllers=cleanup,
    )


@pytest.mark.parametrize("cleanup_first, cleanup_last", [(True, True), (True, False)])
async def test_last_run_deletes_shared_controller_if_any_run_asked(cleanup_first, cleanup_last):
    ensured, deleted = [], []
    nova_ = _fake_nova(ensured, deleted)
    first, last = _preconditions(cleanup_first), _preconditions(cleanup_last)
    ids_first = await _ensure_preconditions(nova_, first)
    ids_last = await _ensure_preconditions(nova_, last)

    await _cleanup_preconditions(nova_, first, ids_first)
    assert deleted == []
    await _cleanup_preconditions(nova_, last, ids_last)
    assert deleted == ["shared-ctrl"]


async def test_ensure_waits_for_a_pending_delete_of_the_controller():
    ensured, deleted = [], []
    delete_started, delete_done = asyncio.Event(), asyncio.Event()
    nova_ = _fake_nova(ensured, deleted, delete_started, delete_done)
    preconditions = _preconditions(cleanup=True)
    ids_a = await _ensure_preconditions(nova_, preconditions)

    cleanup_a = asyncio.create_task(_cleanup_preconditions(nova_, preconditions, ids_a))
    await delete_started.wait()
    ensure_b = asyncio.create_task(_ensure_preconditions(nova_, preconditions))
    await asyncio.sleep(0.3)
    assert ensured == ["shared-ctrl"]  # run B has not ensured while A deletes

    delete_done.set()
    ids_b = await ensure_b
    await cleanup_a
    assert ensured == ["shared-ctrl", "shared-ctrl"]
    assert deleted == ["shared-ctrl"]
    await _cleanup_preconditions(nova_, preconditions, ids_b)
    assert deleted == ["shared-ctrl", "shared-ctrl"]


async def test_cancelled_release_frees_all_controllers():
    ensured, deleted = [], []
    nova_ = _fake_nova(ensured, deleted)
    preconditions = nova.ProgramPreconditions(
        controllers=[
            virtual_controller(name=name, manufacturer=api.models.Manufacturer.UNIVERSALROBOTS)
            for name in ("ctrl-a", "ctrl-b")
        ],
        cleanup_controllers=True,
    )
    ids = await _ensure_preconditions(nova_, preconditions)

    with anyio.CancelScope() as scope:
        scope.cancel()
        await _cleanup_preconditions(nova_, preconditions, ids)

    with anyio.fail_after(2):  # a stuck claim would wait forever
        ids = await _ensure_preconditions(nova_, preconditions)
    await _cleanup_preconditions(nova_, preconditions, ids)
    assert sorted(deleted) == ["ctrl-a", "ctrl-b"]


class _FailingRobotCell(SimulatedRobotCell):
    async def __aenter__(self):
        raise RuntimeError("cannot open robot cell")


def test_log_sink_is_removed_when_run_fails_before_the_program():
    handlers_before = set(logger._core.handlers)  # type: ignore[attr-defined]
    runner = PythonProgramRunner(hello_world_program, robot_cell_override=_FailingRobotCell())
    with pytest.raises(RuntimeError, match="cannot open robot cell"):
        runner.start(sync=True)

    assert runner.state == api.models.ProgramRunState.FAILED
    assert set(logger._core.handlers) == handlers_before  # type: ignore[attr-defined]
    assert "cannot open robot cell" in (runner.program_run.logs or "")


def test_captured_stdout_keeps_the_real_streams_attributes():
    real = sys.stdout
    with capture_stdout():
        assert sys.stdout.encoding == real.encoding
        assert sys.stdout.isatty() == real.isatty()
    assert sys.stdout is real


def _print_from_thread(text: str) -> None:
    thread = threading.Thread(target=print, args=[text])
    thread.start()
    thread.join()


def test_prints_from_plain_threads_go_to_the_only_capture():
    with capture_stdout() as only:
        _print_from_thread("from a thread")
    assert "from a thread" in only.getvalue()

    with capture_stdout() as first:
        with capture_stdout() as second:
            _print_from_thread("not attributable")
    assert "not attributable" not in first.getvalue() + second.getvalue()


class _PickResult(BaseModel):
    picked: bool
    count: int


@nova.program
async def returns_model(ctx: nova.ProgramContext) -> _PickResult:
    return _PickResult(picked=True, count=2)


@nova.program
async def returns_scalar(ctx: nova.ProgramContext) -> float:
    return 3.5


@nova.program
async def returns_nothing(ctx: nova.ProgramContext) -> None:
    pass


@nova.program
async def returns_wrong_type(ctx: nova.ProgramContext) -> _PickResult:
    return "not a pick result"  # ty: ignore[invalid-return-type]


@nova.program
async def returns_oversized(ctx: nova.ProgramContext) -> str:
    return "x" * (128 * 1024)


def _run_and_record_statuses(program: Program) -> tuple[ProgramRunner, list[ProgramStatus]]:
    runner = PythonProgramRunner(program, robot_cell_override=SimulatedRobotCell())
    statuses: list[ProgramStatus] = []

    async def record(_program_run):
        statuses.append(runner.program_status)

    runner.start(on_state_change=record)
    with contextlib.suppress(ProgramOutputError):
        runner.join()
    return runner, statuses


@pytest.mark.parametrize(
    ("program", "expected_output"),
    [
        (returns_model, {"picked": True, "count": 2}),
        (returns_scalar, {"result": 3.5}),
        (returns_nothing, None),
    ],
)
def test_program_run_output_on_completion(program, expected_output):
    runner, statuses = _run_and_record_statuses(program)

    assert runner.state == api.models.ProgramRunState.COMPLETED
    assert runner.program_run.output == expected_output
    assert [s.state for s in statuses] == [
        api.models.ProgramRunState.PREPARING,
        api.models.ProgramRunState.RUNNING,
        api.models.ProgramRunState.COMPLETED,
    ]
    assert [s.output for s in statuses] == [None, None, expected_output]


@pytest.mark.parametrize(
    ("program", "error"),
    [(returns_wrong_type, "output validation"), (returns_oversized, "object store")],
)
def test_program_run_fails_on_invalid_output(program, error):
    runner, statuses = _run_and_record_statuses(program)

    assert runner.state == api.models.ProgramRunState.FAILED
    assert error in (runner.program_run.error or "")
    assert runner.program_run.output is None
    assert all(status.output is None for status in statuses)


def test_program_status_without_output_still_parses():
    event = (
        '{"run": "r", "program": "p", "app": "a", "state": "COMPLETED",'
        ' "timestamp": "2026-12-01T00:00:00Z"}'
    )
    assert ProgramStatus.model_validate_json(event).output is None
