"""Chunk module: follow live TCP targets in joint space, within every speed limit (ADR 0024).

:class:`CartesianServoCore` is the math and uses numpy and :class:`ArmKinematics` only, so it can
move to a lower layer unchanged. :class:`CartesianServo` runs it on live targets and sends the
result as joint waypoints.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import logging
import math
from typing import TYPE_CHECKING, ClassVar

import numpy as np

from novapolicy.mapping.kinematics import pose_matrix, rotation_exp, rotation_log
from novapolicy.pipeline.placement import on_cycle
from novapolicy.transport.clock import ServerMs

if TYPE_CHECKING:
    from novapolicy.mapping.kinematics import ArmKinematics
    from novapolicy.mapping.motion_limits import MotionLimits
    from novapolicy.pipeline.base import ModuleContext
    from novapolicy.transport.action_chunks import PendingChunk

logger = logging.getLogger(__name__)

CYCLE_MS = 8
"""The controller cycle when the description reports none (a UR's)."""
MAX_TICK_MS = 8.0
"""The integration step is the cycle, divided until at most this: the spring and the correction
gain need small steps (K dt = 0.4 at 8 ms), and some controllers run 24 or 44 ms cycles."""
"""NOVA's controller cycle: the first waypoint is due on one (ADR 0021)."""
_SI = np.array([1e-3, 1e-3, 1e-3, 1.0, 1.0, 1.0])
"""mm to m for the Jacobian's linear rows: conditioning and damping are judged in SI units, as
MoveIt Servo does."""


@dataclass(frozen=True)
class ServoLimits:
    """The limits the path keeps, margins applied. Joints in rad, rad/s, rad/s²; Cartesian
    speeds in mm/s or rad/s, accelerations in mm/s² or rad/s². ``inf`` where none applies."""

    joint_velocity: np.ndarray
    joint_acceleration: np.ndarray
    joint_lower: np.ndarray
    joint_upper: np.ndarray
    tcp_angular_velocity: float = math.inf
    tcp_acceleration: float = math.inf
    tcp_angular_acceleration: float = math.inf
    point_velocity: float = math.inf
    """mm/s, every joint's origin, the flange and the TCP."""


def _lowest(*values: float | None) -> float | None:
    known = [v for v in values if v is not None]
    return min(known) if known else None


def _or(value: float | None, default: float) -> float:
    return default if value is None else value


def resolve_limits(
    robot: MotionLimits | None,
    width: int,
    *,
    speed_fraction: float,
    acceleration_fraction: float,
    follower_acceleration_time_s: float,
    joint_speed: float,
    joint_acceleration: float,
    linear_speed: float,
    linear_acceleration: float,
    angular_speed: float,
    angular_acceleration: float,
) -> ServoLimits:
    """The robot's limits (or the settings where it reports none), each capped by its setting,
    speeds at ``speed_fraction``. A joint's acceleration is also capped at what NOVA's follower
    allows, ``v_max / follower_acceleration_time_s``, and taken at ``acceleration_fraction``: the
    follower needs the rest to correct its error without overshooting (measured, ADR 0024)."""

    def per_joint(values: tuple[float | None, ...], default: float) -> np.ndarray:
        if len(values) != width:
            return np.full(width, default)
        return np.array([_or(v, default) for v in values])

    robot_v = per_joint(robot.joint_velocity if robot else (), joint_speed)
    robot_a = per_joint(robot.joint_acceleration if robot else (), joint_acceleration)
    velocity = np.minimum(robot_v, joint_speed)
    acceleration = np.minimum.reduce([
        robot_a,
        robot_v / follower_acceleration_time_s,
        np.full(width, joint_acceleration),
    ])
    lower = per_joint(robot.joint_lower if robot else (), -math.inf)
    upper = per_joint(robot.joint_upper if robot else (), math.inf)

    def cartesian(value: float | None, setting: float = math.inf) -> float:
        return speed_fraction * min(_or(value, setting), setting)

    return ServoLimits(
        joint_velocity=speed_fraction * velocity,
        joint_acceleration=acceleration_fraction * acceleration,
        joint_lower=lower,
        joint_upper=upper,
        tcp_angular_velocity=cartesian(
            robot.tcp_orientation_velocity if robot else None, angular_speed
        ),
        tcp_acceleration=acceleration_fraction
        * min(
            _or(robot.tcp_acceleration if robot else None, linear_acceleration), linear_acceleration
        ),
        tcp_angular_acceleration=acceleration_fraction
        * min(
            _or(robot.tcp_orientation_acceleration if robot else None, angular_acceleration),
            angular_acceleration,
        ),
        # One linear limit for every point of the arm, the lowest the robot reports for TCP,
        # elbow and flange: vendors name different points the elbow, and a UR10e's description
        # reports 1500 mm/s for the elbow while NOVA pauses at the TCP's value (ADR 0024).
        point_velocity=cartesian(
            _lowest(robot.tcp_velocity, robot.elbow_velocity, robot.flange_velocity)
            if robot
            else None,
            linear_speed,
        ),
    )


@dataclass
class CartesianServoCore:
    """One servo step in joint space for a TCP target.

    The reference is a spring-damper on the TCP pose, as UR's servoj but in TCP space:
    ``a = gain * (e - lookahead_s * v_ref)``, critically damped at ``lookahead_s = 2/sqrt(gain)``.
    Each step:

    1. ``a`` is scaled as a whole to stay within the TCP's accelerations and, mapped to the joints
       (``J^# a``), within ``task_acceleration_share`` of each joint's: task scaling at
       acceleration level (Flacco, De Luca & Khatib, ICRA 2012, eq. 22, which also subtracts
       ``J' q'``; omitted here).
    2. ``q' = J^# (f v + K e_ref)``, ``v = v_ref + a dt``: the reference's velocity fed forward
       plus a fixed gain on the commanded TCP's distance from the reference (resolved-rate
       control with feedforward and feedback, Lynch & Park, Modern Robotics, eq. 11.16). ``J^#``
       is the damped least squares inverse with Maciejewski & Klein's (1988) damping, judged in
       SI units.
    3. ``f`` is the factor closest to the wanted 1 for which ``q'`` stays in each joint's box and
       every point's speed ``|J_point q'|`` (each joint's origin, the flange, the TCP) within one
       linear limit, and the TCP's rotation within its own: task scaling at
       velocity level (Flacco et al. 2012). The box is the joint's speed limit and the bound
       ``sqrt(2 a_max d)`` before its position limit (their eqs. 10-12), plus ``q'_prev +- a_max
       dt``, which they derive but do not use. The speed toward the target is held within the same
       kind of bound, ``sqrt(2 a_brake d)``, ``a_brake`` the deceleration the joints allow along
       that direction. MoveIt Servo's singularity factor lowers the wanted 1.
    4. The limited velocity is the reference's state, ``v_ref = f v``, as servoj and Ruckig keep
       their commanded state: nothing winds up, and a slowed reference brakes from the speed it
       really has.

    Scaling ``v`` as a whole keeps the TCP's direction: a target the arm cannot follow at full
    speed is followed more slowly along the same line. When no ``f`` fits (the arm cannot brake
    as fast as asked), the acceleration box is widened first, to the follower's full cap, then
    dropped: speeds and positions stay hard. If speeds alone do not fit, the whole command,
    correction included, is scaled down until they do (``clamped`` counts those steps). The
    combination, the margins, the box's acceleration term, the target bound and the widening
    order are this module's, not taken from one source (ADR 0024).
    """

    arm: ArmKinematics
    limits: ServoLimits
    gain: float = 300.0
    lookahead_s: float = 0.115
    task_acceleration_share: float = 0.5
    """The share of each joint's acceleration the reference's spring may use; the rest is for
    the speed factor to change and for the correction."""
    correction_gain: float = 50.0
    """``K``, 1/s: how fast the commanded TCP closes on the reference."""
    singularity_slow: float = 17.0
    singularity_stop: float = 30.0
    damping_threshold: float = 0.05
    """``d``: damping starts below this smallest singular value, in SI units."""
    singularity_probe_s: float = 0.01
    last_scale: float = field(default=1.0, init=False)
    """The scale ``f`` of the last step, 1 when no limit bound."""
    clamped: int = field(default=0, init=False)
    """Steps where no ``f`` fitted and joints were held in their boxes."""
    relaxed: int = field(default=0, init=False)
    """Steps that needed more than the planned acceleration to keep the speed limits."""
    _ref: np.ndarray | None = field(default=None, init=False, repr=False)
    """The reference TCP transform."""
    _ref_velocity: np.ndarray = field(default_factory=lambda: np.zeros(6), init=False, repr=False)

    def reset(self, q: np.ndarray) -> None:
        """Rest the reference at the TCP of ``q``."""
        self._ref = self.arm.tcp(q)
        self._ref_velocity = np.zeros(6)
        self.last_scale = 1.0

    def state(self) -> tuple[np.ndarray | None, np.ndarray, float]:
        ref = None if self._ref is None else self._ref.copy()
        return ref, self._ref_velocity.copy(), self.last_scale

    def restore(self, state: tuple[np.ndarray | None, np.ndarray, float]) -> None:
        ref, velocity, scale = state
        self._ref = None if ref is None else ref.copy()
        self._ref_velocity, self.last_scale = velocity.copy(), scale

    def step(
        self, q: np.ndarray, qd: np.ndarray, target: np.ndarray, dt: float
    ) -> tuple[np.ndarray, np.ndarray]:
        """One step toward ``target`` (4x4 TCP transform); returns the new ``(q, q')``."""
        if self._ref is None:
            self.reset(q)
        ref = self._ref
        assert ref is not None
        tcp, points, inverse, condition = self._local(q)
        error = _pose_error(target, ref)
        velocity = self._ref_velocity + self._reference_acceleration(error, inverse) * dt
        feedforward = inverse @ velocity
        correction = inverse @ (self.correction_gain * _pose_error(ref, tcp))
        wanted = self._singularity_scale(q, condition, feedforward + correction)
        interval = self._feasible(
            (q, qd, dt), (feedforward, correction), points, (error, velocity, inverse)
        )
        if interval is None:
            # No factor fits even without the acceleration box: scale the whole command,
            # correction included, by the largest g in [0, 1] within the hard limits (g = 0
            # always is), and take the motion made as the reference's (SNS; MoveIt servo.cpp).
            self.clamped += 1
            command = wanted * feedforward + correction
            whole = self._scale_interval(
                self._box(q, qd, dt, math.inf), command, np.zeros_like(command), points
            )
            qd = (0.0 if whole is None else min(1.0, whole[1])) * command
            self.last_scale = 0.0
            self._ref_velocity = points[0] @ qd
        else:
            scale = float(np.clip(wanted, *interval))
            qd = scale * feedforward + correction
            self.last_scale = scale
            self._ref_velocity = scale * velocity
        self._ref = _moved(ref, self._ref_velocity * dt)
        return q + qd * dt, qd

    def _local(self, q: np.ndarray) -> tuple[np.ndarray, tuple[np.ndarray, ...], np.ndarray, float]:
        """At ``q``: the TCP transform; the TCP's Jacobian and the linear Jacobians of every
        joint's origin and the flange; the damped inverse and the condition number."""
        frames = self.arm.frames(q)
        tcp_jac, *point_jacs = self.arm.jacobians(
            q, range(1, self.arm.flange_frame + 1), frames=frames
        )
        inverse, condition = self._inverse(tcp_jac)
        return frames[-1], (tcp_jac, *point_jacs), inverse, condition

    def _feasible(
        self,
        state: tuple[np.ndarray, np.ndarray, float],
        command: tuple[np.ndarray, np.ndarray],
        points: tuple[np.ndarray, ...],
        stop: tuple[np.ndarray, np.ndarray, np.ndarray],
    ) -> tuple[float, float] | None:
        """The scales that keep every limit, the acceleration box widened in turn when none
        does: acceleration is soft, speed and position are hard."""
        q, qd, dt = state
        for relax in _RELAX:
            interval = self._scale_interval(self._box(q, qd, dt, relax), *command, points)
            if interval is not None:
                interval = self._stopping_bound(interval, *stop)
            if interval is not None:
                self.relaxed += relax > 1.0
                return interval
        return None

    def _reference_acceleration(self, error: np.ndarray, inverse: np.ndarray) -> np.ndarray:
        lim = self.limits
        accel = self.gain * (error - self.lookahead_s * self._ref_velocity)
        joints = inverse @ accel
        return accel * min(
            1.0,
            _ratio(lim.tcp_acceleration, np.linalg.norm(accel[:3])),
            _ratio(lim.tcp_angular_acceleration, np.linalg.norm(accel[3:])),
            *(
                _ratio(self.task_acceleration_share * a, abs(j))
                for a, j in zip(lim.joint_acceleration, joints, strict=True)
            ),
        )

    def _stopping_bound(
        self,
        interval: tuple[float, float],
        error: np.ndarray,
        velocity: np.ndarray,
        inverse: np.ndarray,
    ) -> tuple[float, float] | None:
        """``interval`` narrowed so the speed toward the target, translation and rotation each,
        stays within ``sqrt(2 a_brake d)``: the reference can still stop on the target."""
        lim = self.limits
        low, high = interval
        for axes, cap in (
            (slice(0, 3), lim.tcp_acceleration),
            (slice(3, 6), lim.tcp_angular_acceleration),
        ):
            distance = float(np.linalg.norm(error[axes]))
            if distance <= _NOTHING:
                continue
            toward = float(velocity[axes] @ error[axes]) / distance
            if toward <= _NOTHING:
                continue
            direction = np.zeros(6)
            direction[axes] = error[axes] / distance
            joints = inverse @ direction
            brake = min(
                cap,
                *(
                    _ratio(self.task_acceleration_share * a, abs(j))
                    for a, j in zip(lim.joint_acceleration, joints, strict=True)
                ),
            )
            high = min(high, math.sqrt(2.0 * brake * distance) / toward)
        return (low, high) if low <= high else None

    def _inverse(self, jac: np.ndarray) -> tuple[np.ndarray, float]:
        """The damped least squares inverse, twists in mm and rad to joint velocities, and the
        condition number, both judged in SI units."""
        u, values, vt = np.linalg.svd(jac * _SI[:, None], full_matrices=False)
        smallest, d = values[-1], self.damping_threshold
        # Maciejewski & Klein 1988: lambda = d/2, sqrt(s (d - s)), or 0, by the smallest value s
        if smallest <= d / 2:
            damping = (d / 2) ** 2
        elif smallest < d:
            damping = smallest * (d - smallest)
        else:
            damping = 0.0
        inverse = (vt.T * (values / (values**2 + damping))) @ u.T * _SI[None, :]
        condition = math.inf if smallest <= 0 else float(values[0] / smallest)
        return inverse, condition

    def _box(
        self, q: np.ndarray, qd: np.ndarray, dt: float, relax: float = 1.0
    ) -> tuple[np.ndarray, np.ndarray]:
        """Each joint's velocity bounds for this step: speed, acceleration (times ``relax``),
        position."""
        lim = self.limits
        reach = 2.0 * lim.joint_acceleration
        high = np.minimum.reduce([
            lim.joint_velocity,
            qd + relax * lim.joint_acceleration * dt,
            np.sqrt(reach * np.maximum(lim.joint_upper - q, 0.0)),
        ])
        low = np.maximum.reduce([
            -lim.joint_velocity,
            qd - relax * lim.joint_acceleration * dt,
            -np.sqrt(reach * np.maximum(q - lim.joint_lower, 0.0)),
        ])
        return low, high

    def _scale_interval(
        self,
        box: tuple[np.ndarray, np.ndarray],
        feedforward: np.ndarray,
        correction: np.ndarray,
        points: tuple[np.ndarray, ...],
    ) -> tuple[float, float] | None:
        """The ``f >= 0`` for which ``f feedforward + correction`` keeps every limit; ``None``
        when there is none."""
        low_box, high_box = box
        low, high = 0.0, math.inf
        for u, w, lo, hi in zip(feedforward, correction, low_box, high_box, strict=True):
            if abs(u) <= _NOTHING:
                if not lo - 1e-9 <= w <= hi + 1e-9:
                    return None
                continue
            a, b = (lo - w) / u, (hi - w) / u
            low, high = max(low, min(a, b)), min(high, max(a, b))
        lim = self.limits
        jac, *others = points
        checks = [(jac[:3], lim.point_velocity), (jac[3:], lim.tcp_angular_velocity)]
        checks += [(rows, lim.point_velocity) for rows in others]
        for rows, limit in checks:
            found = _norm_interval(rows @ feedforward, rows @ correction, limit)
            if found is None:
                return None
            low, high = max(low, found[0]), min(high, found[1])
        return (low, high) if low <= high else None

    def _singularity_scale(self, q: np.ndarray, condition: float, desired: np.ndarray) -> float:
        """MoveIt Servo's factor toward a singularity (``velocityScalingFactorForSingularity``):
        1 below ``singularity_slow``, linear to 0 at ``singularity_stop``. Leaving one is not
        slowed (MoveIt slows that too, on a wider ramp, and halts past the stop): with the factor
        on the reference's own speed, slowing the way out would keep the arm there."""
        if condition < self.singularity_slow:
            return 1.0
        probe = q + desired * self.singularity_probe_s
        if _condition(self.arm.jacobians(probe)[0]) <= condition:
            return 1.0  # leaving it
        span = self.singularity_stop - self.singularity_slow
        return float(np.clip((self.singularity_stop - condition) / span, 0.0, 1.0))


def _moved(pose: np.ndarray, twist: np.ndarray) -> np.ndarray:
    """``pose`` moved by ``twist``: translated, and turned about the base axes."""
    out = pose.copy()
    out[:3, 3] += twist[:3]
    out[:3, :3] = rotation_exp(twist[3:]) @ pose[:3, :3]
    return out


def _pose_error(target: np.ndarray, current: np.ndarray) -> np.ndarray:
    """``[dx, dy, dz, rx, ry, rz]`` from ``current`` to ``target``: the position difference and
    the rotation vector of ``R_target R_current^T``."""
    return np.concatenate((
        target[:3, 3] - current[:3, 3],
        rotation_log(target[:3, :3] @ current[:3, :3].T),
    ))


def _norm_interval(a: np.ndarray, b: np.ndarray, limit: float) -> tuple[float, float] | None:
    """The ``f`` with ``|f a + b| <= limit``: between the roots of
    ``|a|^2 f^2 + 2 (a . b) f + |b|^2 - limit^2``; ``None`` when there are none."""
    if math.isinf(limit):
        return (-math.inf, math.inf)
    aa, ab, bb = float(a @ a), float(a @ b), float(b @ b) - limit * limit
    if aa <= _NOTHING:
        return (-math.inf, math.inf) if bb <= 0 else None
    disc = ab * ab - aa * bb
    if disc < 0:
        return None
    root = math.sqrt(disc)
    return ((-ab - root) / aa, (-ab + root) / aa)


def _condition(jac: np.ndarray) -> float:
    values = np.linalg.svd(jac * _SI[:, None], compute_uv=False)
    return math.inf if values[-1] <= 0 else float(values[0] / values[-1])


_NOTHING = 1e-12
_RELAX = (1.0, 2.0, math.inf)
"""The acceleration box, widened in turn when no scale fits: planned, the follower's full cap
(the planned is half of it), none. Speed and position limits are never widened."""


def _ratio(limit: float, value: float | np.floating) -> float:
    """``limit / value``; ``inf`` when nothing is asked."""
    return math.inf if value <= _NOTHING else limit / float(value)


@dataclass
class CartesianServo:
    """Chunk module: a live TCP target (``jog_tcp(...).set_target(pose)``), followed in joint
    space by :class:`CartesianServoCore`; the chunk sent is its joint path, where it is when the
    target is due and then braking onto it with the target held, ``step_ms`` apart for
    ``horizon_ms``. With it in the pipeline ``jog_tcp`` sends joint waypoints; a chunk of several
    steps (``set_chunk``) is refused.

    The limits are the robot's own (``context.motion_limits``): speeds at ``speed_fraction``,
    accelerations at ``acceleration_fraction`` of the follower's, each capped by the settings.
    The kinematics come from the motion group's DH parameters (``context.kinematics``) for
    ``tcp`` (the session's TCP when ``None``). It starts at rest at the measured joints.
    """

    stage: ClassVar[str] = "input"
    uses_motion_limits: ClassVar[bool] = True
    uses_kinematics: ClassVar[bool] = True
    uses_cycle: ClassVar[bool] = True
    sends_joints: ClassVar[bool] = True
    """A TCP jogger with this module sends joint waypoints (``jog_tcp``)."""

    tcp: str | None = None
    gain: float = 300.0
    lookahead_s: float = 0.115
    horizon_ms: float = 400.0
    step_ms: float | None = None
    """Waypoint spacing, a multiple of the controller cycle; ``None``: the multiple nearest
    32 ms."""
    tick_ms: float | None = None
    """The integration step; ``None``: the cycle, divided until at most 8 ms."""
    speed_fraction: float = 0.85
    acceleration_fraction: float = 0.5
    task_acceleration_share: float = 0.5
    """The share of the joints' planned acceleration the reference may use (CartesianServoCore)."""
    follower_acceleration_time_s: float = 0.14
    """NOVA's follower caps a joint's acceleration at its speed limit over this time."""
    joint_speed: float = 3.0
    joint_acceleration: float = 40.0
    linear_speed: float = 1500.0
    linear_acceleration: float = 8000.0
    angular_speed: float = 3.0
    angular_acceleration: float = 40.0
    _core: CartesianServoCore | None = field(default=None, init=False, repr=False)
    _t_ms: float | None = field(default=None, init=False, repr=False)
    _target: np.ndarray | None = field(default=None, init=False, repr=False)
    """The target of the last chunk sent: the path up to the next target's due time is its."""
    _q: np.ndarray = field(default_factory=lambda: np.zeros(0), init=False, repr=False)
    _qd: np.ndarray = field(default_factory=lambda: np.zeros(0), init=False, repr=False)
    scales: list[float] = field(default_factory=list, init=False, repr=False)
    """The speed factor at each target's due time, for inspection."""

    def __post_init__(self) -> None:
        values = (
            self.gain, self.lookahead_s, self.horizon_ms,
            self.step_ms or 1.0, self.tick_ms or 1.0,
            self.speed_fraction, self.acceleration_fraction, self.task_acceleration_share,
            self.follower_acceleration_time_s,
            self.joint_speed, self.joint_acceleration, self.linear_speed,
            self.linear_acceleration, self.angular_speed, self.angular_acceleration,
        )  # fmt: skip
        if not all(math.isfinite(v) and v > 0 for v in values):
            raise ValueError("CartesianServo needs positive finite settings")
        if max(self.speed_fraction, self.acceleration_fraction, self.task_acceleration_share) > 1.0:
            raise ValueError("CartesianServo needs fractions of at most 1")
        if self.step_ms is not None and self.tick_ms is not None and self.step_ms % self.tick_ms:
            raise ValueError("CartesianServo needs step_ms a multiple of tick_ms")
        if self.step_ms is not None and self.horizon_ms < self.step_ms:
            raise ValueError("CartesianServo needs horizon_ms >= step_ms")

    def on_chunk(self, chunk: PendingChunk, context: ModuleContext) -> PendingChunk:
        if len(chunk.steps) != 1:
            msg = "CartesianServo follows live TCP targets (set_target); it cannot send a chunk"
            raise ValueError(msg)
        if chunk.first_timestamp_ms is None:
            self._t_ms = None
            return chunk
        if context.mode != "joint":
            raise ValueError("CartesianServo sends joint waypoints: use it with jog_tcp")
        core = self._core_for(context)
        cycle, tick_ms, step_ms = self._grid(context)
        target = pose_matrix(chunk.steps[0])
        start_ms = float(math.ceil(chunk.first_timestamp_ms / cycle) * cycle)
        t_ms = self._t_ms
        if t_ms is None or self._target is None:
            t_ms = self._start(start_ms, context, cycle)
            self._target = target
        dt = tick_ms / 1000.0
        # Until the new target is due, the path is the one already sent: the previous target's
        # forecast, which NOVA has queued. Re-simulating it with the new target would start the
        # new chunk off that path, and NOVA's follower would jump to it (ADR 0024).
        while t_ms + 1e-9 < start_ms:
            self._q, self._qd = core.step(self._q, self._qd, self._target, dt)
            t_ms += tick_ms
        self._t_ms, self._target = t_ms, target
        self.scales.append(core.last_scale)
        steps, q, qd = [self._q.tolist()], self._q, self._qd
        saved = core.state()  # the horizon is a forecast: the reference goes back after it
        every = round(step_ms / tick_ms)
        for tick in range(1, round(self.horizon_ms / tick_ms) + 1):  # then the target held
            q, qd = core.step(q, qd, target, dt)
            if tick % every == 0:
                steps.append(q.tolist())
        core.restore(saved)
        return replace(
            chunk,
            steps=steps,
            dt_ms=step_ms,
            first_timestamp_ms=ServerMs(round(t_ms)),
            timestamp_offset_steps=0,
            lead=False,
            observed_at_ms=None,
            extend_buffer=False,
            caller_step_count=len(steps),
            when_due=None if chunk.when_due is None else (0, chunk.when_due[1]),
        )

    def _core_for(self, context: ModuleContext) -> CartesianServoCore:
        if self._core is not None:
            return self._core
        arm = context.kinematics
        if arm is None:
            raise ValueError(
                "CartesianServo needs the arm's kinematics: the motion group reported no "
                "DH parameters"
            )
        limits = resolve_limits(
            context.motion_limits,
            len(arm),
            speed_fraction=self.speed_fraction,
            acceleration_fraction=self.acceleration_fraction,
            follower_acceleration_time_s=self.follower_acceleration_time_s,
            joint_speed=self.joint_speed,
            joint_acceleration=self.joint_acceleration,
            linear_speed=self.linear_speed,
            linear_acceleration=self.linear_acceleration,
            angular_speed=self.angular_speed,
            angular_acceleration=self.angular_acceleration,
        )
        logger.info(
            "CartesianServo %s limits: joints %s rad/s, %s rad/s²; every point %.0f mm/s; "
            "tcp rotation %.3g rad/s",
            context.motion_group_id or "motion group",
            np.round(limits.joint_velocity, 2).tolist(),
            np.round(limits.joint_acceleration, 2).tolist(),
            limits.point_velocity,
            limits.tcp_angular_velocity,
        )
        self._core = CartesianServoCore(
            arm=arm,
            limits=limits,
            gain=self.gain,
            lookahead_s=self.lookahead_s,
            task_acceleration_share=self.task_acceleration_share,
        )
        return self._core

    def _grid(self, context: ModuleContext) -> tuple[float, float, float]:
        """The controller's cycle, the integration step and the waypoint spacing, in ms: the
        waypoints on the controller's own cycle (UR 8, KUKA 4, Yaskawa 16, FANUC 24-44 ms)."""
        cycle = float(context.cycle_ms or CYCLE_MS)
        tick = self.tick_ms or cycle / math.ceil(cycle / MAX_TICK_MS)
        step = self.step_ms or on_cycle(32.0, cycle)
        return cycle, tick, step

    def _start(self, start_ms: float, context: ModuleContext, cycle: float = CYCLE_MS) -> float:
        """Rest at the measured joints; returns the time the state is at."""
        position = context.position
        width = 0 if self._core is None else len(self._core.arm)
        if position is None or len(position) != width:
            raise ValueError("CartesianServo needs the measured joints to start from")
        self._q = np.array(position, dtype=float)
        self._qd = np.zeros(len(position))
        if self._core is not None:
            self._core.reset(self._q)
        return min(float(math.ceil(context.now_ms / cycle) * cycle), start_ms)
