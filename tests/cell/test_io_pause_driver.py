"""``IOPauseDriver`` when the pause the SDK sends itself does not take effect.

The SDK pauses the robot itself when the controller stops evaluating the condition
(the bus-IO service went away) or when the SDK can no longer watch it. If that pause
fails, nothing guards the robot: the driver must fail at once instead of waiting for
the signal as if the robot were standing.
"""

import asyncio

import pytest

from nova.cell.io_condition import IOConditionUnavailable
from nova.cell.movement_controller import io_pause_driver
from nova.cell.movement_controller.io_pause_driver import IOPauseDriver

pytestmark = pytest.mark.asyncio


def _driver(pause, *, wait_for_signal_loss, released: asyncio.Event) -> IOPauseDriver[bool]:
    async def wait_for_release():
        released.set()
        await asyncio.Future()  # the signal never returns

    return IOPauseDriver(
        asyncio.Future(),  # the movement is under way and does not end by itself
        start=asyncio.Future,
        pause=pause,
        paused_on_io=lambda paused: paused,
        location=lambda: 0.7,
        wait_for_release=wait_for_release,
        wait_for_signal_loss=wait_for_signal_loss,
    )


async def _lost() -> None:
    return None  # the bus-IO service is gone at once


async def test_a_failing_sdk_pause_after_a_signal_loss_ends_the_run(caplog):
    caplog.set_level("ERROR", logger="nova")

    async def pause_fails():
        raise RuntimeError("pause request rejected")

    released = asyncio.Event()
    driver = _driver(pause_fails, wait_for_signal_loss=_lost, released=released)

    with pytest.raises(IOConditionUnavailable, match="may still be moving") as raised:
        async with asyncio.timeout(5):
            await driver.run()
    assert isinstance(raised.value.__cause__, RuntimeError)
    assert not released.is_set(), "must not wait for the signal while nothing guards the robot"
    assert "Could not pause the movement from the SDK" in caplog.text


async def test_an_sdk_pause_that_never_settles_ends_the_run(monkeypatch):
    monkeypatch.setattr(io_pause_driver, "_PAUSE_SETTLE_TIMEOUT_SECS", 0.05)
    released = asyncio.Event()
    driver = _driver(lambda: asyncio.Future(), wait_for_signal_loss=_lost, released=released)

    with pytest.raises(IOConditionUnavailable, match="did not stop within"):
        async with asyncio.timeout(5):
            await driver.run()
    assert not released.is_set()


async def test_a_failing_sdk_pause_after_a_watcher_error_ends_the_run():
    async def guard_fails():
        raise RuntimeError("subscribe failed")

    def pause_raises():
        raise RuntimeError("no connection")

    released = asyncio.Event()
    driver = _driver(pause_raises, wait_for_signal_loss=guard_fails, released=released)

    with pytest.raises(IOConditionUnavailable, match="may still be moving"):
        async with asyncio.timeout(5):
            await driver.run()
    assert not released.is_set()


async def test_a_settled_sdk_pause_still_waits_for_the_signal():
    async def pause_settles():
        return None

    released = asyncio.Event()
    driver = _driver(pause_settles, wait_for_signal_loss=_lost, released=released)
    run = asyncio.create_task(driver.run())
    async with asyncio.timeout(5):
        await released.wait()
    assert not run.done()
    run.cancel()
    with pytest.raises(asyncio.CancelledError):
        await run
