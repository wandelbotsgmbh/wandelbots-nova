import contextlib

import pytest
from pydantic import BaseModel

import nova
from nova import api, run_program
from nova.cell.simulation import SimulatedRobotCell
from nova.program.exceptions import NotPlannableError
from nova.program.function import Program, ProgramOutputError
from nova.program.runner import ProgramRunner, ProgramStatus, PythonProgramRunner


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


async def test_cleanup_keeps_controllers_that_other_runs_use():
    from types import SimpleNamespace

    from nova.program.runner import _acquire_controllers, _cleanup_preconditions

    deleted = []

    async def delete_robot_controller(controller_id):
        deleted.append(controller_id)

    nova_ = SimpleNamespace(
        cell=lambda: SimpleNamespace(delete_robot_controller=delete_robot_controller)
    )
    preconditions = nova.ProgramPreconditions(controllers=[], cleanup_controllers=True)
    _acquire_controllers(["shared-ctrl"])  # run A
    _acquire_controllers(["shared-ctrl"])  # run B

    await _cleanup_preconditions(nova_, preconditions, ["shared-ctrl"])  # A ends
    assert deleted == []
    await _cleanup_preconditions(nova_, preconditions, ["shared-ctrl"])  # B ends
    assert deleted == ["shared-ctrl"]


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
