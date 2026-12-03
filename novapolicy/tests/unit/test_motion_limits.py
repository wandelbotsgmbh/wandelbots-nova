"""The robot's speed and acceleration limits, read for path-shaping modules (ADR 0023)."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock, patch

import pytest

from novapolicy.mapping.motion_limits import (
    MotionLimits,
    fetch_motion_limits,
    limits_from_description,
    limits_from_limit_set,
)


def _set(tcp_velocity: float | None, joint_velocity: float | None = 2.0) -> SimpleNamespace:
    return SimpleNamespace(
        joints=[SimpleNamespace(velocity=joint_velocity, acceleration=10.0)] * 6,
        tcp=SimpleNamespace(
            velocity=tcp_velocity,
            acceleration=5000.0,
            orientation_velocity=3.0,
            orientation_acceleration=20.0,
        ),
    )


def _description(auto: object, manual: object) -> SimpleNamespace:
    return SimpleNamespace(operation_limits=SimpleNamespace(auto_limits=auto, manual_limits=manual))


def test_a_limit_set_is_read_in_full() -> None:
    limits = limits_from_limit_set(_set(1000.0), source="auto_limits")
    assert limits == MotionLimits(
        joint_velocity=(2.0,) * 6,
        joint_acceleration=(10.0,) * 6,
        tcp_velocity=1000.0,
        tcp_acceleration=5000.0,
        tcp_orientation_velocity=3.0,
        tcp_orientation_acceleration=20.0,
        joint_lower=(None,) * 6,
        joint_upper=(None,) * 6,
        source="auto_limits",
    )


@pytest.mark.parametrize("bad", [None, 0.0, -1.0, float("inf"), float("nan"), True])
def test_an_unusable_value_is_no_limit(bad: object) -> None:
    limits = limits_from_limit_set(_set(bad, joint_velocity=bad))  # type: ignore[arg-type]
    assert limits is not None
    assert limits.tcp_velocity is None
    assert limits.joint_velocity == (None,) * 6


def test_a_set_without_any_limit_is_none() -> None:
    assert limits_from_limit_set(SimpleNamespace(joints=None, tcp=None)) is None
    assert limits_from_limit_set(None) is None


@pytest.mark.parametrize(
    ("mode", "expected"),
    [
        ("OPERATION_MODE_AUTO", 1500.0),
        ("OPERATION_MODE_MANUAL_T1", 250.0),
        ("OPERATION_MODE_MANUAL", 250.0),
        (None, 1500.0),
    ],
)
def test_the_set_follows_the_operation_mode(mode: str | None, expected: float) -> None:
    limits = limits_from_description(_description(_set(1500.0), _set(250.0)), mode)
    assert limits is not None
    assert limits.tcp_velocity == expected


def test_the_other_set_stands_in_when_one_is_missing() -> None:
    limits = limits_from_description(_description(None, _set(250.0)), "OPERATION_MODE_AUTO")
    assert limits is not None
    assert (limits.tcp_velocity, limits.source) == (250.0, "manual_limits")


def _motion_group(description: object, mode: str | Exception) -> MagicMock:
    mg = MagicMock()
    mg.id = "0@ur10e"
    if isinstance(description, Exception):
        mg.get_description = AsyncMock(side_effect=description)
    else:
        mg.get_description = AsyncMock(return_value=description)
    gateway = MagicMock()
    state = SimpleNamespace(operation_mode=SimpleNamespace(value=mode))
    call = (
        AsyncMock(side_effect=mode)
        if isinstance(mode, Exception)
        else AsyncMock(return_value=state)
    )
    gateway.controller_api.get_current_robot_controller_state = call
    return MagicMock(mg=mg, gateway=gateway)


@pytest.mark.asyncio
@pytest.mark.parametrize(
    ("mode", "expected"),
    [("OPERATION_MODE_MANUAL_T1", 250.0), (RuntimeError("no state"), 1500.0)],
)
async def test_fetching_reads_the_mode_and_falls_back_to_auto(
    mode: str | Exception, expected: float
) -> None:
    parts = _motion_group(_description(_set(1500.0), _set(250.0)), mode)
    with (
        patch("novapolicy.mapping.motion_limits.get_api_gateway", return_value=parts.gateway),
        patch("novapolicy.mapping.motion_limits.get_cell", return_value="cell"),
        patch("novapolicy.mapping.motion_limits.get_controller_id", return_value="ur10e"),
    ):
        limits = await fetch_motion_limits(parts.mg)
    assert limits is not None
    assert limits.tcp_velocity == expected


@pytest.mark.asyncio
async def test_a_failing_description_is_none_not_fatal() -> None:
    parts = _motion_group(RuntimeError("gateway down"), "OPERATION_MODE_AUTO")
    assert await fetch_motion_limits(parts.mg) is None
