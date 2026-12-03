import asyncio
import json
import time
from collections.abc import AsyncIterator
from types import SimpleNamespace

import nats
import pytest

from nova.program import context as context_module
from nova.program.context import ProgramContext
from tests.nats_live import nats_server_url

pytestmark = pytest.mark.nats

CHECKPOINT = "nova.v2.cells.cell.programs.app.pick.checkpoint"
PROGRESS = "nova.v2.cells.cell.programs.app.pick.progress"


@pytest.fixture
def nats_url():
    with nats_server_url() as url:
        yield url


@pytest.fixture
async def program_nc(nats_url) -> AsyncIterator[nats.NATS]:
    nc = await nats.connect(nats_url)
    yield nc
    await nc.close()


@pytest.fixture
async def host_nc(nats_url) -> AsyncIterator[nats.NATS]:
    nc = await nats.connect(nats_url)
    yield nc
    await nc.close()


def _ctx(nc, app_name: str | None = "app") -> ProgramContext:
    nova = SimpleNamespace(nats=nc, cell=lambda: SimpleNamespace(id="cell"))
    return ProgramContext(nova, program_id="pick", app_name=app_name, run_id="run-1")


async def test_checkpoint_without_host_returns_at_once(program_nc):
    started = time.monotonic()
    await _ctx(program_nc).checkpoint()
    assert time.monotonic() - started < 1


async def test_checkpoint_without_app_does_not_use_nats():
    await _ctx(SimpleNamespace(), app_name=None).checkpoint()
    await _ctx(SimpleNamespace(), app_name=None).report_progress(1, "no app")


async def test_checkpoint_returns_when_host_does_not_hold(program_nc, host_nc):
    requests = []

    async def reply(msg):
        requests.append(json.loads(msg.data))
        await msg.respond(b"")

    await host_nc.subscribe(CHECKPOINT, cb=reply)
    await host_nc.flush()

    await asyncio.wait_for(_ctx(program_nc).checkpoint(), timeout=1)
    assert requests[0]["run"] == "run-1"
    assert requests[0]["program"] == "pick"
    assert requests[0]["app"] == "app"


async def test_checkpoint_blocks_while_host_holds(program_nc, host_nc):
    released = asyncio.Event()

    async def reply_when_released(msg):
        await released.wait()
        await msg.respond(b"")

    await host_nc.subscribe(CHECKPOINT, cb=reply_when_released)
    await host_nc.flush()

    checkpoint = asyncio.create_task(_ctx(program_nc).checkpoint())
    await asyncio.sleep(0.5)
    assert not checkpoint.done()

    released.set()
    await asyncio.wait_for(checkpoint, timeout=1)


async def test_checkpoint_resumes_when_host_is_gone(program_nc, host_nc, monkeypatch):
    monkeypatch.setattr(context_module, "CHECKPOINT_REQUEST_TIMEOUT", 0.3)
    requests = []

    async def hold(msg):
        requests.append(msg)

    subscription = await host_nc.subscribe(CHECKPOINT, cb=hold)
    await host_nc.flush()

    checkpoint = asyncio.create_task(_ctx(program_nc).checkpoint())
    await asyncio.sleep(0.8)
    assert not checkpoint.done()
    assert len(requests) >= 2  # sent again after each timeout

    await subscription.unsubscribe()
    await host_nc.flush()
    await asyncio.wait_for(checkpoint, timeout=1)


async def test_report_progress_reaches_host(program_nc, host_nc):
    received: asyncio.Queue = asyncio.Queue()

    async def on_progress(msg):
        await received.put(json.loads(msg.data))

    await host_nc.subscribe(PROGRESS, cb=on_progress)
    await host_nc.flush()

    await _ctx(program_nc).report_progress(2, "placing")
    await program_nc.flush()

    event = await asyncio.wait_for(received.get(), timeout=1)
    assert event["index"] == 2
    assert event["message"] == "placing"
    assert event["run"] == "run-1"


async def test_report_progress_and_checkpoint_never_raise_on_closed_connection(nats_url):
    nc = await nats.connect(nats_url)
    ctx = _ctx(nc)
    await nc.close()

    await ctx.report_progress(1, "closed")
    await ctx.checkpoint()


async def test_report_progress_with_invalid_arguments_does_not_raise(program_nc):
    await _ctx(program_nc).report_progress(1.5, 123)
