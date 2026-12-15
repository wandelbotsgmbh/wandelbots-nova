import asyncio
from concurrent.futures import Future

import pytest
from fastapi.testclient import TestClient
from pydantic import BaseModel, Field

import nova
from nova import api
from nova.core.nova import Nova
from nova.program.function import Program
from nova.program.runner import ProgramRun, ProgramStatus
from novax.novax import Novax
from tests.novax.api.wait_utils import wait_for_message_count


@nova.program(
    id="sucessful_program",
    name="Simple Test Program",
    description="A simple program for testing program run reporting",
)
async def sucessful_program(ctx: nova.ProgramContext):
    """Simple program that counts and sleeps."""
    print("simple test program run")


@pytest.mark.integration
@pytest.mark.xdist_group("program-runs")
@pytest.mark.asyncio
async def test_novax_program_successful_run(novax_app):
    nova = Nova()
    await nova.open()

    # subscribe to program run messages
    program_status_messages = []

    async def cb(msg):
        program_status_messages.append(msg)

    await nova.nats.subscribe("nova.v2.cells.cell.programs", cb=cb)

    with TestClient(novax_app) as client:
        start_program = client.post("/programs/sucessful_program/start", json={"arguments": {}})
        assert start_program.status_code == 200, "Failed to start test program"

        await wait_for_message_count(program_status_messages, 3)

        assert len(program_status_messages) == 3, (
            f"Expected 3 program status messages, but got {len(program_status_messages)}"
        )

        # verify program run messages
        models = [
            ProgramStatus.model_validate_json(message.data) for message in program_status_messages
        ]
        assert models[0].state == api.models.ProgramRunState.PREPARING
        assert models[1].state == api.models.ProgramRunState.RUNNING
        assert models[2].state == api.models.ProgramRunState.COMPLETED

        for model in models:
            assert model.app == "novax_test"


@nova.program(
    id="failing_program",
    name="Failing Test Program",
    description="A program that always fails for testing error handling",
)
async def failing_program(ctx: nova.ProgramContext):
    """Program that always fails."""
    raise ValueError("This program is designed to fail for testing purposes")


@pytest.mark.integration
@pytest.mark.xdist_group("program-runs")
@pytest.mark.asyncio
async def test_novax_program_failed_run(novax_app):
    nova = Nova()
    await nova.connect()

    # subscribe to program run messages
    program_status_messages = []

    async def cb(msg):
        program_status_messages.append(msg)

    await nova.nats.subscribe("nova.v2.cells.cell.programs", cb=cb)

    with TestClient(novax_app) as client:
        start_program = client.post("/programs/failing_program/start", json={"arguments": {}})
        assert start_program.status_code == 200, "Failed to start test program"

        await wait_for_message_count(program_status_messages, 3)

        assert len(program_status_messages) == 3, (
            f"Expected 3 program status messages, but got {len(program_status_messages)}"
        )

        # verify program status messages
        models = [
            ProgramStatus.model_validate_json(message.data) for message in program_status_messages
        ]
        assert models[0].state == api.models.ProgramRunState.PREPARING
        assert models[1].state == api.models.ProgramRunState.RUNNING
        assert models[2].state == api.models.ProgramRunState.FAILED

        for model in models:
            assert model.app == "novax_test"


@nova.program(
    id="long_running_program",
    name="Long Running Test Program",
    description="A program that takes some time to complete for testing stop functionality",
)
async def long_running_program(ctx: nova.ProgramContext):
    """Program that runs for a while and can be stopped."""
    for _ in range(100):
        await asyncio.sleep(1)


@pytest.mark.integration
@pytest.mark.xdist_group("program-runs")
@pytest.mark.asyncio
async def test_novax_program_stopped_run(novax_app):
    nova = Nova()
    await nova.connect()

    # subscribe to program run messages
    program_status_messages = []

    async def cb(msg):
        program_status_messages.append(msg)

    await nova.nats.subscribe("nova.v2.cells.cell.programs", cb=cb)

    with TestClient(novax_app) as client:
        start_program = client.post("/programs/long_running_program/start", json={"arguments": {}})

        assert start_program.status_code == 200, "Failed to start test program"

        # Wait for the program to start running
        await wait_for_message_count(program_status_messages, 2)

        # Verify program is running
        assert len(program_status_messages) >= 2, (
            f"Expected at least 2 program run messages, but got {len(program_status_messages)}"
        )
        models = [
            ProgramStatus.model_validate_json(message.data) for message in program_status_messages
        ]
        assert models[0].state == api.models.ProgramRunState.PREPARING
        assert models[1].state == api.models.ProgramRunState.RUNNING

        # Stop the program
        stop_program = client.post("/programs/long_running_program/stop")
        assert stop_program.status_code == 200, "Failed to stop test program"

        # Wait for the stop event to be processed
        await wait_for_message_count(program_status_messages, 3)

        # Verify that we received the STOPPED event
        assert len(program_status_messages) == 3, (
            f"Expected 3 program status messages, but got {len(program_status_messages)}"
        )

        # verify program status messages
        final_models = [
            ProgramStatus.model_validate_json(message.data) for message in program_status_messages
        ]
        assert final_models[0].state == api.models.ProgramRunState.PREPARING
        assert final_models[1].state == api.models.ProgramRunState.RUNNING
        assert final_models[2].state == api.models.ProgramRunState.STOPPED

        for model in final_models:
            assert model.app == "novax_test"


@pytest.mark.integration
@pytest.mark.xdist_group("program-runs")
@pytest.mark.asyncio
async def test_novax_program_pass_arguments():
    novax = Novax()
    app = novax.create_app()

    assertion = Future()

    @nova.program()
    async def example_program(ctx: nova.ProgramContext, number_of_iterations: int):
        try:
            assert number_of_iterations == 5
            assertion.set_result(True)
        except Exception:
            assertion.set_result(False)

    novax.register_program(example_program)
    novax.include_programs_router(app)

    with TestClient(app) as client:
        start_program = client.post(
            f"/programs/{example_program.program_id}/start",
            json={"arguments": {"number_of_iterations": 5}},
        )
        # TODO: this should return 400 Bad Request when schema validation is implemented
        assert start_program.status_code == 200, "Failed to start test program"

        assert assertion.result(timeout=10)


@pytest.mark.integration
@pytest.mark.xdist_group("program-runs")
@pytest.mark.asyncio
async def test_novax_program_pass_arguments_with_default_params():
    novax = Novax()
    app = novax.create_app()

    assertion = Future()

    @nova.program()
    async def example_program(
        ctx: nova.ProgramContext, number_of_iterations: int, some_defaul_param: str = "default"
    ):
        try:
            assert number_of_iterations == 5
            assert some_defaul_param == "default"
            assertion.set_result(True)
        except Exception:
            assertion.set_result(False)

    novax.register_program(example_program)
    novax.include_programs_router(app)

    with TestClient(app) as client:
        start_program = client.post(
            f"/programs/{example_program.program_id}/start",
            json={"arguments": {"number_of_iterations": 5}},
        )
        # TODO: this should return 400 Bad Request when schema validation is implemented
        assert start_program.status_code == 200, "Failed to start test program"

        assert assertion.result(timeout=10)


@pytest.mark.integration
@pytest.mark.xdist_group("program-runs")
@pytest.mark.asyncio
async def test_novax_program_pass_arguments_with_pydantic_model():
    novax = Novax()
    app = novax.create_app()

    assertion = Future()

    class ProgramArgs(BaseModel):
        number_of_iterations: int = Field(5, description="Number of iterations")
        some_defaul_param: str = Field("default", description="Some default parameter")

    @nova.program()
    async def example_program(ctx: nova.ProgramContext, args: ProgramArgs):
        try:
            assert args.number_of_iterations == 5
            assert args.some_defaul_param == "default"
            assertion.set_result(True)
        except Exception:
            assertion.set_result(False)

    novax.register_program(example_program)
    novax.include_programs_router(app)

    with TestClient(app) as client:
        start_program = client.post(
            f"/programs/{example_program.program_id}/start",
            json={"arguments": {"args": {"number_of_iterations": 5}}},
        )
        # TODO: this should return 400 Bad Request when schema validation is implemented
        assert start_program.status_code == 200, "Failed to start test program"

        assert assertion.result(timeout=10)


@pytest.mark.integration
@pytest.mark.xdist_group("program-runs")
@pytest.mark.asyncio
async def test_program_run_contains_init_args():
    novax = Novax()
    app = novax.create_app()

    @nova.program()
    async def example_program(ctx: nova.ProgramContext, cycle_count: int = 1):
        pass

    novax.register_program(example_program)
    novax.include_programs_router(app)

    args = {"cycle_count": 5}
    with TestClient(app) as client:
        start_program = client.post(
            f"/programs/{example_program.program_id}/start", json={"arguments": args}
        )
        # TODO: this should return 400 Bad Request when schema validation is implemented
        assert start_program.status_code == 200, "Failed to start test program"
        program_run = ProgramRun.model_validate(start_program.json())

        assert program_run.input_data == args


@pytest.mark.integration
@pytest.mark.xdist_group("program-runs")
@pytest.mark.asyncio
async def test_stop_program_on_lifespan_end():
    @nova.program(name="endless_program")
    async def endless_program(ctx: nova.ProgramContext):
        while True:
            await asyncio.sleep(1)

    novax = Novax()
    novax.register_program(endless_program)
    app = novax.create_app()
    novax.include_programs_router(app)

    with TestClient(app) as client:
        start_response = client.post("/programs/endless_program/start", json={"arguments": {}})
        assert start_response.status_code == 200

    assert novax.program_manager.is_any_program_running is False


class PickResult(BaseModel):
    picked: bool
    count: int


@nova.program(id="program_with_output")
async def program_with_output(ctx: nova.ProgramContext) -> PickResult:
    return PickResult(picked=True, count=2)


@nova.program(id="program_with_oversized_output")
async def program_with_oversized_output(ctx: nova.ProgramContext) -> str:
    return "x" * (128 * 1024)


async def _run_and_collect_statuses(program: Program) -> list[ProgramStatus]:
    novax = Novax(app_name="novax_test")
    app = novax.create_app()
    novax.register_program(program)
    novax.include_programs_router(app)

    nova_client = Nova()
    await nova_client.open()
    messages = []

    async def cb(msg):
        status = ProgramStatus.model_validate_json(msg.data)
        if status.program == program.program_id:
            messages.append(status)

    subscription = await nova_client.nats.subscribe("nova.v2.cells.cell.programs", cb=cb)
    try:
        with TestClient(app) as client:
            response = client.post(f"/programs/{program.program_id}/start", json={"arguments": {}})
            assert response.status_code == 200
            await wait_for_message_count(messages, 3)
    finally:
        await subscription.unsubscribe()
        await nova_client.close()
    return messages


@pytest.mark.integration
@pytest.mark.xdist_group("program-runs")
@pytest.mark.asyncio
async def test_completed_run_event_carries_output():
    statuses = await _run_and_collect_statuses(program_with_output)

    assert [s.state for s in statuses] == [
        api.models.ProgramRunState.PREPARING,
        api.models.ProgramRunState.RUNNING,
        api.models.ProgramRunState.COMPLETED,
    ]
    assert [s.output for s in statuses] == [None, None, {"picked": True, "count": 2}]


@pytest.mark.integration
@pytest.mark.xdist_group("program-runs")
@pytest.mark.asyncio
async def test_oversized_output_fails_run_without_publishing_it():
    statuses = await _run_and_collect_statuses(program_with_oversized_output)

    assert statuses[-1].state == api.models.ProgramRunState.FAILED
    assert "object store" in (statuses[-1].error or "")
    assert all(s.output is None for s in statuses)
