"""Live-broker tests for the interlock.

These verify the JetStream semantics the unit-test FakeKV merely assumes:
atomic create-if-absent, revision-guarded delete (and the error nats-py raises
when it fails), recreate after a delete tombstone, watch-based wake-up, and the
bucket-creation race between concurrently starting robot processes.

Two backends, picked per run:

- **NOVA** — when ``NOVA_API`` is set (the CI ``integration`` job, or a local
  ``.env``), every connection is a ``Nova()`` client's ``nats``: the same NATS a
  robot program reaches through ``ctx.nova.nats``.
- **local** — otherwise a throwaway ``nats-server -js`` on a free port, if the
  binary is installed; without it the module is skipped.

Each test uses a fresh cell name, hence its own KV bucket, deleted afterwards.
"""

import asyncio
import contextlib
import os
import shutil
import socket
import subprocess
import time
import uuid
from collections.abc import AsyncIterator, Generator

import nats
import pytest

from nova import Nova
from nova.core.nats_state import ReconnectSignal
from nova.interlock import (
    BUCKET_TEMPLATE,
    OWNERS_BUCKET_TEMPLATE,
    ForeignRelease,
    InterlockClient,
    InterlockOperator,
    InterlockTimeout,
    LockId,
    OwnershipConflict,
    OwnershipLost,
    OwnershipUnanswerable,
    RobotOwnership,
)

pytestmark = [pytest.mark.integration, pytest.mark.nats]

NATS_SERVER = shutil.which("nats-server")


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@contextlib.contextmanager
def _nats_server(*args: str) -> Generator[str, None, None]:
    """A throwaway nats-server started with *args*; yields its URL."""
    assert NATS_SERVER is not None
    port = _free_port()
    proc = subprocess.Popen(
        [NATS_SERVER, "-p", str(port), *args], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    try:
        deadline = time.monotonic() + 10
        while True:
            try:
                with socket.create_connection(("127.0.0.1", port), timeout=0.2):
                    break
            except OSError:
                if time.monotonic() > deadline or proc.poll() is not None:
                    pytest.fail("nats-server did not start")
                time.sleep(0.05)
        yield f"nats://127.0.0.1:{port}"
    finally:
        proc.terminate()
        proc.wait(timeout=5)


@pytest.fixture(scope="module")
def local_nats_url(tmp_path_factory):
    """A throwaway JetStream server, only started when no NOVA instance is configured."""
    if os.environ.get("NOVA_API"):
        yield None
        return
    if NATS_SERVER is None:
        pytest.skip("neither NOVA_API nor a nats-server binary is available")
    with _nats_server("-js", "-sd", str(tmp_path_factory.mktemp("jetstream"))) as url:
        yield url


class Processes:
    """Opens one NATS connection per simulated robot process, and lets one die."""

    def __init__(self, local_nats_url: str | None) -> None:
        self._url = local_nats_url
        self._novas: list[Nova] = []
        self._clients: list[nats.NATS] = []

    async def __call__(self) -> nats.NATS:
        if self._url is None:
            nova = Nova()
            await nova.open()
            self._novas.append(nova)
            return nova.nats
        client = await nats.connect(self._url)
        self._clients.append(client)
        return client

    async def die(self, nc: nats.NATS) -> None:
        """The process behind *nc* dies: its connection ends and nothing reopens it.

        Closing only the connection of a live ``Nova`` is not that: Nova reopens it, as
        it would after a long outage.
        """
        for nova in self._novas:
            if nova.nats is nc:
                await nova.close()
                return
        await nc.close()

    async def close(self) -> None:
        for client in self._clients:
            with contextlib.suppress(Exception):
                await client.drain()
        for nova in self._novas:
            with contextlib.suppress(Exception):
                await nova.close()


@pytest.fixture
async def connect(local_nats_url) -> AsyncIterator[Processes]:
    """Factory for NATS connections — one per simulated robot process."""
    processes = Processes(local_nats_url)
    yield processes
    await processes.close()


@pytest.fixture
async def cell(connect) -> AsyncIterator[str]:
    """A fresh cell (hence a fresh KV bucket) per test; the bucket is removed afterwards."""
    name = f"livetest-{uuid.uuid4().hex[:8]}"
    yield name
    js = (await connect()).jetstream()
    for template in (BUCKET_TEMPLATE, OWNERS_BUCKET_TEMPLATE):
        with contextlib.suppress(Exception):
            await js.delete_key_value(template.format(cell=name))


@pytest.fixture
async def nc(connect) -> nats.NATS:
    return await connect()


async def owned(nc: nats.NATS, cell: str, robot: str) -> InterlockClient:
    """A client for *robot* under a fresh claim — one robot process."""
    owner = RobotOwnership(nc, cell=cell, robot=robot)
    await owner.claim()
    return owner.client()


async def test_roundtrip_against_jetstream(nc, cell):
    r01 = await owned(nc, cell, "robot-a")
    lock = LockId.of("robot-a", "robot-b", 9)

    grant = await r01.acquire([lock], label="live roundtrip")
    assert r01.held == [lock.key]
    state = await r01.inspect()
    assert state[lock.key].holder == "robot-a"

    await r01.release(grant)
    assert await r01.inspect() == {}


async def test_mutual_exclusion_and_watch_wakeup(nc, cell):
    r01 = await owned(nc, cell, "robot-a")
    r02 = await owned(nc, cell, "robot-b")
    lock = LockId.of("robot-a", "robot-b", 9)

    grant = await r01.acquire([lock])
    waiter = asyncio.create_task(r02.acquire([lock], timeout=10, poll_interval=0.05))
    await asyncio.sleep(0.3)
    assert not waiter.done(), "r02 must not enter while r01 holds the zone"

    released_at = asyncio.get_running_loop().time()
    await r01.release(grant)
    second = await asyncio.wait_for(waiter, timeout=5)
    handover = asyncio.get_running_loop().time() - released_at
    assert second.holder == "robot-b"
    assert handover < 2.0, f"hand-over took {handover:.2f}s — watch wake-up seems dead"


async def test_recreate_after_delete_tombstone(nc, cell):
    """JetStream delete leaves a tombstone in the stream; create must keep
    working across repeated hold/release cycles."""
    r01 = await owned(nc, cell, "robot-a")
    lock = LockId.of("robot-a", "robot-b", 9)
    for _ in range(5):
        grant = await r01.acquire([lock])
        await r01.release(grant)


async def test_lock_changing_hands_mid_release_is_foreign(nc, cell, monkeypatch):
    """Against a real server a revision-guarded delete on a changed key raises
    nats-py's untranslated BadRequestError (err_code 10071), not
    KeyWrongLastSequenceError; release() must still report ForeignRelease."""
    r01 = await owned(nc, cell, "robot-a")
    r02 = await owned(nc, cell, "robot-b")
    operator = InterlockOperator(nc, cell=cell)
    lock = LockId.of("robot-a", "robot-b", 9)
    grant = await r01.acquire([lock])

    read = r01._read

    async def read_then_hand_over(kv, key):
        result = await read(kv, key)
        monkeypatch.setattr(r01, "_read", read)
        assert await operator.force_release(key, reason="live test")
        await r02.acquire([lock], timeout=5)
        return result

    monkeypatch.setattr(r01, "_read", read_then_hand_over)
    with pytest.raises(ForeignRelease):
        await r01.release(grant)
    assert (await r01.inspect())[lock.key].holder == "robot-b"


async def test_bucket_creation_race(connect, cell):
    """The cell starts up to 13 robot processes at once; concurrent first use
    must not crash on 'stream name already in use'."""

    async def first_use(robot: str) -> None:
        locks = await owned(await connect(), cell, robot)
        grant = await locks.acquire([LockId.of(robot, "partner", 1)])
        await locks.release(grant)

    await asyncio.gather(*(first_use(f"rob{i:02d}") for i in range(8)))


async def test_crashed_holder_lock_survives_disconnect(connect, cell):
    """A holder that vanishes without releasing must keep blocking its partner
    (no TTL), and the restarted process recovers via include_previous_runs."""
    lock = LockId.of("robot-a", "robot-b", 9)

    nc1 = await connect()
    owner = RobotOwnership(nc1, cell=cell, robot="robot-a")
    await owner.claim()
    r01 = owner.client()
    await r01.acquire([lock])
    await connect.die(nc1)  # process dies without releasing

    nc2 = await connect()
    r02 = await owned(nc2, cell, "robot-b")
    with pytest.raises(InterlockTimeout):
        await r02.acquire([lock], timeout=1.0, poll_interval=0.05)

    # recovery: the restarted r01 takes over the dead owner's robot id and
    # asserts the robot is physically clear
    restarted_owner = RobotOwnership(nc2, cell=cell, robot="robot-a")
    await restarted_owner.claim()
    r01_restarted = restarted_owner.client()
    released = await r01_restarted.release_all(include_previous_runs=True)
    assert released == [lock.key]

    grant = await r02.acquire([lock], timeout=5)
    assert grant.holder == "robot-b"


async def test_live_owner_on_another_connection_blocks_a_second_claim(connect, cell):
    """Two processes, one robot id: the second one is refused while the first answers."""
    first = RobotOwnership(await connect(), cell=cell, robot="robot-a")
    await first.claim()
    second = RobotOwnership(await connect(), cell=cell, robot="robot-a", liveness_timeout=0.5)
    with pytest.raises(OwnershipConflict):
        await second.claim()
    await first.verify()


async def test_owner_whose_connection_died_is_taken_over(connect, cell):
    nc1 = await connect()
    dead = RobotOwnership(nc1, cell=cell, robot="robot-a")
    await dead.claim()
    await connect.die(nc1)  # the process dies without releasing the robot id

    started = asyncio.get_running_loop().time()
    successor = RobotOwnership(await connect(), cell=cell, robot="robot-a", liveness_timeout=0.3)
    await successor.claim()
    elapsed = asyncio.get_running_loop().time() - started
    assert successor.claimed
    assert elapsed < 3.0, f"takeover took {elapsed:.2f}s"


async def test_a_user_that_may_not_subscribe_to_the_ping_subject_cannot_claim(tmp_path):
    """The server refuses the subscription, and nats-py reports that only to its error
    callback: the claim must fail, or this owner would look dead to every later claimant."""
    if NATS_SERVER is None:
        pytest.skip("needs a nats-server binary: the permissions are set on a server of its own")
    config = tmp_path / "nats.conf"
    config.write_text(
        f"""
        jetstream {{ store_dir: "{tmp_path / "jetstream"}" }}
        authorization {{
          users = [
            {{ user: "limited", password: "limited",
               permissions: {{ subscribe: {{ deny: "nova.interlock.>" }} }} }}
          ]
        }}
        """
    )
    cell = f"livetest-{uuid.uuid4().hex[:8]}"
    denied: list[Exception] = []

    async def note(error: Exception) -> None:
        denied.append(error)

    with _nats_server("-c", str(config)) as url:
        nc = await nats.connect(url, user="limited", password="limited", error_cb=note)
        try:
            owner = RobotOwnership(nc, cell=cell, robot="robot-a", liveness_timeout=0.2)
            with pytest.raises(OwnershipUnanswerable):
                await owner.claim()
            assert not owner.claimed
            kv = await nc.jetstream().key_value(OWNERS_BUCKET_TEMPLATE.format(cell=cell))
            assert not await _has_keys(kv), "the robot id must stay free"
        finally:
            await nc.close()
    assert denied, "the server did refuse the subscription"


async def _has_keys(kv) -> bool:
    try:
        return bool(await kv.keys())
    except Exception:  # noqa: BLE001 — nats-py raises when a bucket has no keys
        return False


async def test_superseded_owner_cannot_acquire(connect, cell):
    nc1 = await connect()
    old = RobotOwnership(nc1, cell=cell, robot="robot-a")
    await old.claim()
    old_locks = old.client()
    await old._stop_answering()  # alive, but unreachable for pings

    new = RobotOwnership(await connect(), cell=cell, robot="robot-a", liveness_timeout=0.3)
    await new.claim()
    with pytest.raises(OwnershipLost):
        await old_locks.acquire([LockId.of("robot-a", "robot-b", 9)], timeout=1)
    assert await new.client().inspect() == {}


async def test_an_owner_keeps_its_robot_id_after_nova_reopens_the_connection(connect, cell):
    """After a long outage Nova reopens NATS from scratch, without the old subscriptions.
    The live owner must answer pings again, or a process started later takes over."""
    nc = await connect()
    reconnected = getattr(nc, "reconnected", None)
    if not isinstance(reconnected, ReconnectSignal):
        pytest.skip("needs a Nova connection (NOVA_API), which reopens after a close")
    owner = RobotOwnership(nc, cell=cell, robot="robot-a")
    await owner.claim()

    since = reconnected.generation
    await nc.close()  # what nats-py does once its own reconnects are exhausted
    await asyncio.wait_for(reconnected.wait(since), 30)
    await asyncio.sleep(0.5)  # the resubscription runs after the signal

    second = RobotOwnership(await connect(), cell=cell, robot="robot-a", liveness_timeout=0.5)
    with pytest.raises(OwnershipConflict):
        await second.claim()
    await owner.verify()
