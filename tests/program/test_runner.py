import asyncio
import threading
import time

import nats as nats_client
import pytest

import nova
from nova import api, run_program
from nova.cell.simulation import SimulatedRobotCell
from nova.program.exceptions import NotPlannableError
from nova.program.function import Program
from nova.program.runner import ProgramRunner, PythonProgramRunner
from tests.nats_live import nats_server_url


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


@pytest.mark.nats
def test_stop_while_waiting_in_checkpoint_ends_stopped():
    with nats_server_url() as url:
        in_checkpoint = threading.Event()

        @nova.program(id="waits_at_checkpoint")
        async def waits_at_checkpoint(ctx: nova.ProgramContext):
            await ctx.nova.nats.connect(url)
            in_checkpoint.set()
            await ctx.checkpoint()

        async def hold_every_checkpoint(stop: threading.Event):
            host = await nats_client.connect(url)
            await host.subscribe(
                "nova.v2.cells.*.programs.app.waits_at_checkpoint.checkpoint", cb=_never_reply
            )
            await host.flush()
            host_ready.set()
            while not stop.is_set():
                await asyncio.sleep(0.05)
            await host.close()

        host_ready = threading.Event()
        stop_host = threading.Event()
        host_thread = threading.Thread(
            target=asyncio.run, args=(hold_every_checkpoint(stop_host),), daemon=True
        )
        host_thread.start()
        assert host_ready.wait(5)

        runner = PythonProgramRunner(
            waits_at_checkpoint, robot_cell_override=SimulatedRobotCell(), app_name="app"
        )
        runner.start()
        assert in_checkpoint.wait(5)
        time.sleep(0.3)
        assert runner.is_running()

        runner.stop(sync=True)
        stop_host.set()
        host_thread.join(5)

        assert runner.state == api.models.ProgramRunState.STOPPED


async def _never_reply(msg):
    pass
