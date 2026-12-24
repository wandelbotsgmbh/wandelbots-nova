import asyncio
import time

import pytest

import nova
from nova import api
from nova.cell.simulation import SimulatedRobotCell
from novax.program_manager import ProgramManager


@nova.program(
    id="simple_program_test",
    name="Simple Program",
    description="Simple program that prints 'Hello World!' and then sleeps a bit.",
)
async def simple_program(ctx: nova.ProgramContext, number_of_steps: int = 30):
    """Simple program that prints 'Hello World!' and then sleeps a bit."""
    print("Hello World!")

    for i in range(number_of_steps):
        print(f"Step: {i}")
        await asyncio.sleep(1)

    print("Finished Hello World!")


@nova.program(name="long_running_program")
async def long_running_program(ctx: nova.ProgramContext):
    for i in range(10):
        await asyncio.sleep(0.1)
        if i == 5:
            # This will be interrupted by stop
            pass
    return "Long program completed"


@nova.program(name="parameterized_program")
async def parameterized_program(ctx: nova.ProgramContext, message: str = "default", count: int = 1):
    """A program that accepts parameters"""
    result = []
    for i in range(count):
        result.append(f"{message} - iteration {i}")
    return result


def test_register_program():
    manager = ProgramManager(robot_cell_override=SimulatedRobotCell())

    # Register a program
    program_id = manager.register_program(simple_program)

    # Verify program is registered
    assert manager.has_program(program_id)
    assert program_id == "simple_program_test"

    # Verify program details are stored correctly
    assert program_id in manager._programs
    assert program_id in manager._program_functions

    program_details = manager._programs[program_id]
    assert program_details.name == "Simple Program"
    assert (
        program_details.description
        == "Simple program that prints 'Hello World!' and then sleeps a bit."
    )


def test_deregister_program():
    manager = ProgramManager(robot_cell_override=SimulatedRobotCell())

    # Register a program
    program_id = manager.register_program(simple_program)
    assert manager.has_program(program_id)

    # Deregister the program
    manager.deregister_program(program_id)

    # Verify program is no longer registered
    assert not manager.has_program(program_id)
    assert program_id not in manager._programs
    assert program_id not in manager._program_functions


def test_deregister_nonexistent_program():
    manager = ProgramManager(robot_cell_override=SimulatedRobotCell())
    # This should not raise an error
    manager.deregister_program("nonexistent_program")


@pytest.mark.asyncio
async def test_start_program_success():
    manager = ProgramManager(robot_cell_override=SimulatedRobotCell())

    # Register a program
    program_id = manager.register_program(simple_program)

    # Verify no program is running initially
    assert not manager.is_any_program_running
    assert manager.running_programs == []

    # Start the program
    program_run = await manager.start_program(program_id, inputs={"number_of_steps": 5})

    # Verify program is running
    assert manager.is_any_program_running
    assert manager.running_programs == [program_id]
    assert program_run is not None

    # Wait for program to complete
    await asyncio.sleep(10)

    # Verify program completed successfully
    assert not manager.is_any_program_running
    assert manager.running_programs == []


@pytest.mark.asyncio
async def test_start_program_when_another_is_running():
    manager = ProgramManager(robot_cell_override=SimulatedRobotCell())

    # Register programs
    manager.register_program(simple_program)

    # Start the first program
    await manager.start_program("simple_program_test", inputs={"number_of_steps": 5})

    # Try to start the same program again while it is running
    with pytest.raises(RuntimeError, match="already running"):
        await manager.start_program("simple_program_test")
    assert manager.running_programs == ["simple_program_test"]
    await manager.stop_all_programs()


@pytest.mark.asyncio
async def test_stop_running_program():
    manager = ProgramManager(robot_cell_override=SimulatedRobotCell())

    # Register a long-running program
    program_id = manager.register_program(simple_program)

    # Start the program
    await manager.start_program(program_id)

    # Verify program is running
    assert manager.is_any_program_running
    assert manager.running_programs == [program_id]

    # Stop the program
    await manager.stop_program(program_id)

    # Verify program is no longer running
    assert not manager.is_any_program_running
    assert manager.running_programs == []


@pytest.mark.asyncio
async def test_stop_program_when_none_running():
    manager = ProgramManager(robot_cell_override=SimulatedRobotCell())

    # Try to stop a program when none is running
    with pytest.raises(RuntimeError):
        await manager.stop_program("test_program")


@pytest.mark.asyncio
async def test_stop_wrong_program():
    manager = ProgramManager(robot_cell_override=SimulatedRobotCell())

    # Register programs
    program_id_1 = manager.register_program(long_running_program)
    program_id_2 = manager.register_program(simple_program)

    # Start the first program
    await manager.start_program(program_id_1)

    # Try to stop a different program
    with pytest.raises(RuntimeError, match=f"Program {program_id_2} is not running"):
        await manager.stop_program(program_id_2)


@pytest.mark.asyncio
async def test_get_programs():
    """Test getting all registered programs"""
    manager = ProgramManager(robot_cell_override=SimulatedRobotCell())

    # Register multiple programs
    manager.register_program(simple_program)
    manager.register_program(parameterized_program)

    # Get all programs
    programs = await manager.get_programs()

    # Verify programs are returned
    assert len(programs) == 2
    assert "simple_program_test" in programs
    assert "parameterized_program" in programs

    # Verify program details
    test_prog_details = programs["simple_program_test"]
    assert test_prog_details.name == "Simple Program"
    assert (
        test_prog_details.description
        == "Simple program that prints 'Hello World!' and then sleeps a bit."
    )


@pytest.mark.asyncio
async def test_get_program():
    """Test getting a specific program by ID"""
    manager = ProgramManager(robot_cell_override=SimulatedRobotCell())

    # Register a program
    program_id = manager.register_program(simple_program)

    # Get the specific program
    program_details = await manager.get_program(program_id)

    # Verify program details
    assert program_details is not None
    assert program_details.name == "Simple Program"
    assert (
        program_details.description
        == "Simple program that prints 'Hello World!' and then sleeps a bit."
    )

    # Test getting non-existent program
    non_existent = await manager.get_program("nonexistent")
    assert non_existent is None


@nova.program(id="wait_a")
async def wait_a(ctx: nova.ProgramContext, seconds: float = 0.5) -> str:
    print("output of a")
    await asyncio.sleep(seconds)
    return "a"


@nova.program(id="wait_b")
async def wait_b(ctx: nova.ProgramContext, seconds: float = 0.5) -> str:
    print("output of b")
    await asyncio.sleep(seconds)
    return "b"


async def _wait_until_finished(manager: ProgramManager, timeout: float = 10) -> None:
    for _ in range(int(timeout / 0.05)):
        if not manager.is_any_program_running:
            return
        await asyncio.sleep(0.05)
    raise TimeoutError("programs did not finish")


@pytest.mark.asyncio
async def test_different_programs_run_in_parallel():
    manager = ProgramManager(robot_cell_override=SimulatedRobotCell())
    manager.register_program(wait_a)
    manager.register_program(wait_b)

    run_a = await manager.start_program("wait_a", inputs={"seconds": 0.5})
    run_b = await manager.start_program("wait_b", inputs={"seconds": 0.5})

    assert manager.running_programs == ["wait_a", "wait_b"]
    assert run_a.run != run_b.run
    await _wait_until_finished(manager)
    assert manager.running_programs == []


def test_parallel_runs_capture_their_own_stdout():
    from nova.program.runner import PythonProgramRunner

    runner_a = PythonProgramRunner(
        wait_a, inputs={"seconds": 0.3}, robot_cell_override=SimulatedRobotCell()
    )
    runner_b = PythonProgramRunner(
        wait_b, inputs={"seconds": 0.1}, robot_cell_override=SimulatedRobotCell()
    )
    runner_a.start()
    runner_b.start()
    runner_a.join()
    runner_b.join()

    assert runner_a.state == api.models.ProgramRunState.COMPLETED, runner_a.program_run.error
    assert "output of a" in (runner_a.program_run.stdout or "")
    assert "output of b" not in (runner_a.program_run.stdout or "")
    assert "output of b" in (runner_b.program_run.stdout or "")
    assert "output of a" not in (runner_b.program_run.stdout or "")


@pytest.mark.asyncio
async def test_stop_one_program_leaves_the_other_running():
    manager = ProgramManager(robot_cell_override=SimulatedRobotCell())
    manager.register_program(wait_a)
    manager.register_program(wait_b)
    await manager.start_program("wait_a", inputs={"seconds": 30})
    await manager.start_program("wait_b", inputs={"seconds": 1})
    runner_a, runner_b = manager._runners["wait_a"], manager._runners["wait_b"]

    await manager.stop_program("wait_a")

    assert runner_a.state == api.models.ProgramRunState.STOPPED
    assert manager.running_programs == ["wait_b"]
    await _wait_until_finished(manager)
    assert runner_b.state == api.models.ProgramRunState.COMPLETED


@pytest.mark.asyncio
async def test_stop_all_programs_stops_every_run():
    manager = ProgramManager(robot_cell_override=SimulatedRobotCell())
    manager.register_program(wait_a)
    manager.register_program(wait_b)
    await manager.start_program("wait_a", inputs={"seconds": 30})
    await manager.start_program("wait_b", inputs={"seconds": 30})
    runners = dict(manager._runners)

    await manager.stop_all_programs()

    assert manager.running_programs == []
    assert {r.state for r in runners.values()} == {api.models.ProgramRunState.STOPPED}


def test_running_program_is_deprecated():
    manager = ProgramManager(robot_cell_override=SimulatedRobotCell())
    with pytest.deprecated_call():
        assert manager.running_program is None


@pytest.mark.asyncio
async def test_stop_all_programs_continues_after_a_failing_stop(monkeypatch):
    manager = ProgramManager(robot_cell_override=SimulatedRobotCell())
    manager.register_program(wait_a)
    manager.register_program(wait_b)
    await manager.start_program("wait_a", inputs={"seconds": 30})
    await manager.start_program("wait_b", inputs={"seconds": 30})
    runner_a, runner_b = manager._runners["wait_a"], manager._runners["wait_b"]
    join_a = runner_a.join

    def failing_join():
        join_a()
        raise RuntimeError("robot did not stop")

    monkeypatch.setattr(runner_a, "join", failing_join)

    await manager.stop_all_programs()

    assert runner_b.state == api.models.ProgramRunState.STOPPED
    assert manager.running_programs == []


@pytest.mark.asyncio
async def test_stop_program_does_not_block_the_event_loop(monkeypatch):
    manager = ProgramManager(robot_cell_override=SimulatedRobotCell())
    manager.register_program(wait_a)
    await manager.start_program("wait_a", inputs={"seconds": 30})
    runner = manager._runners["wait_a"]
    join = runner.join

    def slow_join():
        time.sleep(0.5)  # e.g. a long teardown
        join()

    monkeypatch.setattr(runner, "join", slow_join)
    ticks = 0

    async def tick():
        nonlocal ticks
        while True:
            ticks += 1
            await asyncio.sleep(0.05)

    ticker = asyncio.create_task(tick())
    await manager.stop_program("wait_a")
    ticker.cancel()

    assert ticks >= 5
    assert runner.state == api.models.ProgramRunState.STOPPED


class _SlowToOpenRobotCell(SimulatedRobotCell):
    async def __aenter__(self):
        await asyncio.sleep(30)
        return await super().__aenter__()


@pytest.mark.asyncio
async def test_program_stopped_while_preparing_can_start_again():
    manager = ProgramManager(robot_cell_override=_SlowToOpenRobotCell())
    manager.register_program(wait_a)
    await manager.start_program("wait_a", inputs={"seconds": 0})
    runner = manager._runners["wait_a"]
    await asyncio.sleep(0.3)

    await manager.stop_program("wait_a")

    assert runner.state == api.models.ProgramRunState.STOPPED
    assert manager.running_programs == []
    await manager.start_program("wait_a", inputs={"seconds": 0})
    await manager.stop_program("wait_a")
