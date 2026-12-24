"""The robot's speed and acceleration limits, for modules that shape a path (ADR 0023).

They come from the motion group description's ``operation_limits``: ``manual_limits`` while the
controller is in a manual mode, ``auto_limits`` otherwise.
"""

from __future__ import annotations

from dataclasses import dataclass
import logging
import math
from typing import TYPE_CHECKING

from nova import api
from novapolicy._sdk import get_api_gateway, get_cell, get_controller_id

if TYPE_CHECKING:
    from nova.cell.motion_group import MotionGroup

logger = logging.getLogger(__name__)

_MANUAL_MODES = {"OPERATION_MODE_MANUAL", "OPERATION_MODE_MANUAL_T1", "OPERATION_MODE_MANUAL_T2"}


@dataclass(frozen=True)
class MotionLimits:
    """One motion group's speed and acceleration limits; ``None`` where NOVA reports none.

    Joints in rad/s and rad/s², in the motion group's axis order; the TCP in mm/s and mm/s²,
    its rotation in rad/s and rad/s².
    """

    joint_velocity: tuple[float | None, ...] = ()
    joint_acceleration: tuple[float | None, ...] = ()
    tcp_velocity: float | None = None
    tcp_acceleration: float | None = None
    tcp_orientation_velocity: float | None = None
    tcp_orientation_acceleration: float | None = None
    elbow_velocity: float | None = None
    """mm/s, the elbow's linear speed."""
    flange_velocity: float | None = None
    """mm/s, the flange's linear speed."""
    joint_lower: tuple[float | None, ...] = ()
    """rad, each joint's lower position limit."""
    joint_upper: tuple[float | None, ...] = ()
    """rad, each joint's upper position limit."""
    source: str = ""
    """Which limit set they came from, ``auto_limits`` or ``manual_limits``."""


def _finite(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value) if math.isfinite(value) else None


def _positive(value: object) -> float | None:
    """A usable limit: a positive finite number, else ``None``."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    value = float(value)
    return value if math.isfinite(value) and value > 0 else None


def limits_from_limit_set(limit_set: object, source: str = "") -> MotionLimits | None:
    """Read one ``LimitSet``; ``None`` when it reports no speed or acceleration at all."""
    joints = getattr(limit_set, "joints", None) or []
    tcp = getattr(limit_set, "tcp", None)
    positions = [getattr(j, "position", None) for j in joints]
    limits = MotionLimits(
        joint_velocity=tuple(_positive(getattr(j, "velocity", None)) for j in joints),
        joint_acceleration=tuple(_positive(getattr(j, "acceleration", None)) for j in joints),
        tcp_velocity=_positive(getattr(tcp, "velocity", None)),
        tcp_acceleration=_positive(getattr(tcp, "acceleration", None)),
        tcp_orientation_velocity=_positive(getattr(tcp, "orientation_velocity", None)),
        tcp_orientation_acceleration=_positive(getattr(tcp, "orientation_acceleration", None)),
        elbow_velocity=_positive(getattr(getattr(limit_set, "elbow", None), "velocity", None)),
        flange_velocity=_positive(getattr(getattr(limit_set, "flange", None), "velocity", None)),
        joint_lower=tuple(_finite(getattr(p, "lower_limit", None)) for p in positions),
        joint_upper=tuple(_finite(getattr(p, "upper_limit", None)) for p in positions),
        source=source,
    )
    found = (
        *limits.joint_velocity,
        *limits.joint_acceleration,
        limits.tcp_velocity,
        limits.tcp_acceleration,
        limits.tcp_orientation_velocity,
        limits.tcp_orientation_acceleration,
        limits.elbow_velocity,
        limits.flange_velocity,
    )
    return limits if any(v is not None for v in found) else None


def limits_from_description(description: object, operation_mode: str | None) -> MotionLimits | None:
    """The limit set for ``operation_mode``: manual in a manual mode, auto otherwise, and the
    other set when that one reports nothing."""
    operation_limits = getattr(description, "operation_limits", None)
    order = ["auto_limits", "manual_limits"]
    if operation_mode in _MANUAL_MODES:
        order.reverse()
    for name in order:
        found = limits_from_limit_set(getattr(operation_limits, name, None), source=name)
        if found is not None:
            return found
    return None


async def _operation_mode(mg: MotionGroup) -> str | None:
    state = await get_api_gateway(mg).controller_api.get_current_robot_controller_state(
        cell=get_cell(mg), controller=get_controller_id(mg)
    )
    mode = getattr(state, "operation_mode", None)
    return None if mode is None else str(getattr(mode, "value", mode))


async def fetch_motion_limits(mg: MotionGroup) -> MotionLimits | None:
    """The limits the motion group runs under now; ``None`` when they cannot be read.

    A failure is logged and never stops a run from starting: the module's own settings apply.
    """
    errors = (OSError, RuntimeError, ValueError, TypeError, AttributeError, api.OpenApiException)
    try:
        description = await mg.get_description()
    except errors as exc:
        logger.warning("Could not read motion limits for %s: %s", mg.id, exc)
        return None
    try:
        mode = await _operation_mode(mg)
    except errors as exc:  # the auto limits are the usual set; say which was taken
        logger.warning("Could not read the operation mode of %s: %s", mg.id, exc)
        mode = None
    limits = limits_from_description(description, mode)
    if limits is None:
        logger.warning("%s reports no speed or acceleration limits", mg.id)
        return None
    logger.info(
        "%s %s (%s): tcp %s mm/s, %s mm/s², rotation %s rad/s, %s rad/s²; "
        "joints %s rad/s, %s rad/s²",
        mg.id,
        limits.source,
        mode or "operation mode unknown",
        limits.tcp_velocity,
        limits.tcp_acceleration,
        limits.tcp_orientation_velocity,
        limits.tcp_orientation_acceleration,
        list(limits.joint_velocity),
        list(limits.joint_acceleration),
    )
    return limits
