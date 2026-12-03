"""Chunk module: follow live targets with a spring-damper and send its braking path (ADR 0022)."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import logging
import math
from typing import TYPE_CHECKING, ClassVar
import warnings

from novapolicy.mapping.motion_limits import MotionLimits
from novapolicy.pipeline.placement import on_cycle
from novapolicy.transport.clock import ServerMs

if TYPE_CHECKING:
    from novapolicy.pipeline.base import ModuleContext
    from novapolicy.transport.action_chunks import PendingChunk

TICK_MS = 2.0
"""The integration step."""
CYCLE_MS = 8.0
"""The controller cycle when the description reports none (a UR's); the first waypoint is due on
a cycle and the waypoints are a multiple of it apart (ADR 0021)."""
_NO_ROTATION = 1e-9

logger = logging.getLogger(__name__)

_Group = tuple[range, float, float]
"""Axes limited together: their indices, acceleration and speed."""


@dataclass
class SpringServo:
    """Chunk module: a live target becomes the reference of a spring-damper,
    ``q'' = gain * (ref - (q + lookahead_s * q'))``, and the chunk sent is that spring's path
    with the target held: where it is when the target is due, then braking onto it.

    A live target says where the hand is now; sent alone, NOVA's follower drives at it without
    braking for what comes next and overshoots a sudden stop. The spring rounds a turn the arm
    cannot take into one it can, holds a constant speed ``lookahead_s`` behind the target and, at
    ``lookahead_s = 2 / sqrt(gain)``, settles without overshoot. Accelerations and speeds above the
    limits scale the whole step down, keeping its direction. The waypoints are
    about ``step_ms`` apart for ``horizon_ms``: on the controller's cycle (``context.cycle_ms``,
    from the description; ADR 0021), the first due on one, the spacing the nearest multiple. A new
    target takes effect at its due time: until then the spring runs on the previous one, the path
    NOVA already has queued (ADR 0024).

    The spring starts at rest where the robot is measured, so the first target is limited
    too. For live targets (``set_target``) only: a chunk of several steps, or one without its own
    start time, passes through and resets the state. TCP poses are ``[x, y, z, rx, ry, rz]`` in
    mm and rad; a rotation vector is taken as the equivalent closest to the spring's, so a tool
    turning through a half-turn does not swing the long way. Joint targets use the angular limits
    per joint.

    The robot's own limits (``context.motion_limits``, ADR 0023) cap the settings: a speed or
    acceleration is at most ``robot_limit_fraction`` of the robot's, so the path stays one the
    arm can follow with room to correct. In TCP mode the joints' limits are not known on the
    path: a joint can still saturate while the TCP is within its limits.
    """

    stage: ClassVar[str] = "input"  # its place among the chunk modules (CHUNK_STAGES)
    uses_motion_limits: ClassVar[bool] = True
    uses_cycle: ClassVar[bool] = True
    """The session reads the controller's cycle at start (``ModuleContext.cycle_ms``)."""
    """The session reads the robot's speed limits at start (``ModuleContext.motion_limits``)."""

    gain: float = 300.0
    """Spring stiffness, 1/s²."""
    lookahead_s: float = 0.115
    """Damping time, s: the lag behind a target at constant speed."""
    horizon_ms: float = 400.0
    step_ms: float = 32.0
    linear_acceleration: float = 8000.0
    """mm/s², TCP position."""
    linear_speed: float = 1500.0
    """mm/s, TCP position."""
    angular_acceleration: float = 40.0
    """rad/s², TCP rotation or each joint."""
    angular_speed: float = 3.0
    """rad/s, TCP rotation or each joint."""
    robot_limit_fraction: float = 0.85
    """The share of the robot's own speed limits (and, for the TCP, acceleration limits) the path
    may use."""
    acceleration_fraction: float = 0.5
    """Joint targets: the share of each joint's acceleration the path may use, of the lower of the
    reported limit and what NOVA's follower allows, ``v_max / follower_acceleration_time_s``.
    Above about half of that the follower overshoots a path it could follow (ADR 0024)."""
    follower_acceleration_time_s: float = 0.14
    """NOVA's follower caps a joint's acceleration at its speed limit over this time."""
    _t_ms: float | None = field(default=None, init=False, repr=False)
    _q: list[float] = field(default_factory=list, init=False, repr=False)
    _qd: list[float] = field(default_factory=list, init=False, repr=False)
    _caps: dict[tuple[str, int], list[_Group]] = field(default_factory=dict, init=False, repr=False)
    _ref: list[float] | None = field(default=None, init=False, repr=False)
    """The target of the last chunk sent: the path up to the next target's due time is its."""

    def __post_init__(self) -> None:
        positive = (
            self.gain,
            self.lookahead_s,
            self.horizon_ms,
            self.step_ms,
            self.linear_acceleration,
            self.linear_speed,
            self.angular_acceleration,
            self.angular_speed,
            self.robot_limit_fraction,
            self.acceleration_fraction,
            self.follower_acceleration_time_s,
        )
        if not all(math.isfinite(v) and v > 0 for v in positive):
            raise ValueError("SpringServo needs positive finite settings")
        if self.robot_limit_fraction > 1.0 or self.acceleration_fraction > 1.0:
            raise ValueError(
                "SpringServo needs robot_limit_fraction and acceleration_fraction <= 1"
            )
        if self.step_ms < TICK_MS or self.horizon_ms < self.step_ms:
            raise ValueError("SpringServo needs step_ms >= 2 and horizon_ms >= step_ms")

    def on_chunk(self, chunk: PendingChunk, context: ModuleContext) -> PendingChunk:
        if len(chunk.steps) != 1 or chunk.first_timestamp_ms is None:
            self._t_ms = None
            self._ref = None
            return chunk
        cartesian = context.mode == "cartesian"
        ref = list(chunk.steps[0])
        cycle = float(context.cycle_ms or CYCLE_MS)
        start_ms = float(math.ceil(chunk.first_timestamp_ms / cycle) * cycle)
        t_ms = self._t_ms
        if t_ms is None or len(self._q) != len(ref) or self._ref is None:
            t_ms = self._start(ref, start_ms, context, cycle)
            self._ref = None
        if cartesian:
            ref[3:6] = _closest_rotation_vector(ref[3:6], self._q[3:6])
        groups = self._groups(context, len(ref))
        previous = ref if self._ref is None else self._ref
        while t_ms + 1e-9 < start_ms:  # the path already sent, until the new target is due
            self._q, self._qd = self._tick(self._q, self._qd, previous, groups)
            t_ms += TICK_MS
        self._t_ms, self._ref = t_ms, ref
        steps, q, qd = [list(self._q)], list(self._q), list(self._qd)
        every = max(1, round(on_cycle(self.step_ms, cycle) / TICK_MS))
        for tick in range(1, round(self.horizon_ms / TICK_MS) + 1):  # then the target held
            q, qd = self._tick(q, qd, ref, groups)
            if tick % every == 0:
                steps.append(list(q))
        return replace(
            chunk,
            steps=steps,
            dt_ms=every * TICK_MS,
            first_timestamp_ms=ServerMs(round(t_ms)),
            timestamp_offset_steps=0,
            lead=False,
            observed_at_ms=None,
            extend_buffer=False,
            caller_step_count=len(steps),
            # The spring's position now is the first step: the target's IO and hooks go with it.
            when_due=None if chunk.when_due is None else (0, chunk.when_due[1]),
        )

    def _start(
        self, ref: list[float], start_ms: float, context: ModuleContext, cycle: float = CYCLE_MS
    ) -> float:
        """Rest the spring where the robot is now, so the first target is limited too; at the
        target itself when no measured position of its form is known. Returns its time."""
        self._qd = [0.0] * len(ref)
        position = context.position
        if position is None or len(position) != len(ref):
            self._q = list(ref)
            return start_ms
        self._q = list(position)
        if context.mode == "cartesian":
            self._q[3:6] = _closest_rotation_vector(self._q[3:6], ref[3:6])
        return min(float(math.ceil(context.now_ms / cycle) * cycle), start_ms)

    def _groups(self, context: ModuleContext, width: int) -> list[_Group]:
        """The axes limited together: TCP position, TCP rotation, or each joint; their limits
        are the settings, capped by the robot's own."""
        key = (context.mode, width)
        if key not in self._caps:
            self._caps[key] = self._make_groups(context.mode, width, context.motion_limits)
            self._log_caps(context, self._caps[key])
        return self._caps[key]

    def _make_groups(self, mode: str, width: int, robot: MotionLimits | None) -> list[_Group]:
        share = self.robot_limit_fraction
        robot = robot or MotionLimits()

        def capped(own: float, limit: float | None) -> float:
            return own if limit is None else min(own, share * limit)

        if mode == "cartesian":
            return [
                (
                    range(3),
                    capped(self.linear_acceleration, robot.tcp_acceleration),
                    capped(self.linear_speed, robot.tcp_velocity),
                ),
                (
                    range(3, 6),
                    capped(self.angular_acceleration, robot.tcp_orientation_acceleration),
                    capped(self.angular_speed, robot.tcp_orientation_velocity),
                ),
            ]
        velocity = robot.joint_velocity if len(robot.joint_velocity) == width else ()
        acceleration = robot.joint_acceleration if len(robot.joint_acceleration) == width else ()

        def joint_acceleration(i: int) -> float:
            """The lower of the reported limit and the follower's, at ``acceleration_fraction``."""
            speed = velocity[i] if velocity else None
            reported = acceleration[i] if acceleration else None
            follower = None if speed is None else speed / self.follower_acceleration_time_s
            bounds = [b for b in (reported, follower) if b is not None]
            if not bounds:
                return self.angular_acceleration
            return min(self.angular_acceleration, self.acceleration_fraction * min(bounds))

        return [
            (
                range(i, i + 1),
                joint_acceleration(i),
                capped(self.angular_speed, velocity[i] if velocity else None),
            )
            for i in range(width)
        ]

    def _log_caps(self, context: ModuleContext, groups: list[_Group]) -> None:
        if context.motion_limits is None:
            return
        logger.info(
            "SpringServo %s limits (%s of the robot's %s): %s",
            context.motion_group_id or "motion group",
            self.robot_limit_fraction,
            context.motion_limits.source or "limits",
            ", ".join(
                f"[{axes.start}:{axes.stop}] {speed:.3g}/s {acceleration:.3g}/s²"
                for axes, acceleration, speed in groups
            ),
        )

    def _tick(
        self,
        q: list[float],
        qd: list[float],
        ref: list[float],
        groups: list[_Group],
    ) -> tuple[list[float], list[float]]:
        """One tick: the spring, one scale for all axes, semi-implicit Euler."""
        dt = TICK_MS / 1000.0
        qdd = [
            self.gain * (r - (x + self.lookahead_s * v)) for r, x, v in zip(ref, q, qd, strict=True)
        ]
        scale = 1.0
        for axes, max_acceleration, max_speed in groups:
            acceleration = math.hypot(*(qdd[i] for i in axes))
            if acceleration > max_acceleration:
                scale = min(scale, max_acceleration / acceleration)
            speed = math.hypot(*(qd[i] for i in axes))
            next_speed = math.hypot(*(qd[i] + qdd[i] * dt for i in axes))
            if next_speed > max_speed and acceleration > 0:
                scale = min(scale, max(0.0, (max_speed - speed) / (acceleration * dt)))
        qd = [v + a * scale * dt for v, a in zip(qd, qdd, strict=True)]
        return [x + v * dt for x, v in zip(q, qd, strict=True)], qd


def _closest_rotation_vector(rotvec: list[float], near: list[float]) -> list[float]:
    """``rotvec``, or the same rotation the other way round the axis, whichever is closer to
    ``near``: past a half-turn the shortest vector flips sign, a jump of 2 pi."""
    angle = math.hypot(*rotvec)
    if angle < _NO_ROTATION:
        return list(rotvec)
    other = [v * (1.0 - 2.0 * math.pi / angle) for v in rotvec]
    if math.dist(other, near) < math.dist(rotvec, near):
        return other
    return list(rotvec)


class ServoHorizon(SpringServo):
    """Deprecated: the name of :class:`SpringServo` until 2026-12-02. It works as before and
    warns once per instance."""

    def __post_init__(self) -> None:
        warnings.warn(
            "ServoHorizon is renamed SpringServo; the old name will be removed",
            DeprecationWarning,
            stacklevel=3,
        )
        super().__post_init__()
