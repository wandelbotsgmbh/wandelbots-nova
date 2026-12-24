"""CartesianServoCore / CartesianServo: TCP targets followed in joint space within every limit
(ADR 0024)."""

from __future__ import annotations

from itertools import pairwise
import math

import numpy as np
import pytest

from novapolicy import CartesianServo
from novapolicy.mapping.kinematics import ArmKinematics, DHJoint, pose_matrix
from novapolicy.mapping.motion_limits import MotionLimits
from novapolicy.pipeline.base import ModuleContext
from novapolicy.pipeline.modules.cartesian_servo import CartesianServoCore, resolve_limits
from novapolicy.transport.action_chunks import PendingChunk
from novapolicy.transport.clock import ServerMs

ELBOW_FRAME = 2  # on a UR: the end of the upper arm

UR10E = ArmKinematics(
    joints=tuple(
        DHJoint(a=a, alpha=alpha, d=d)
        for a, alpha, d in [
            (0.0, math.pi / 2, 180.7),
            (-612.7, 0.0, 0.0),
            (-571.55, 0.0, 0.0),
            (0.0, math.pi / 2, 174.15),
            (0.0, -math.pi / 2, 119.85),
            (0.0, 0.0, 116.55),
        ]
    )
)
START = np.array([0.9484, -2.128, 2.2734, -1.7487, -1.5773, 2.552])
UR10E_LIMITS = MotionLimits(
    joint_velocity=(2.085, 2.085, 3.132, 3.132, 3.132, 3.132),
    joint_acceleration=(40.0,) * 6,
    tcp_velocity=1500.0,
    elbow_velocity=1500.0,
    flange_velocity=1500.0,
    joint_lower=(-6.28,) * 6,
    joint_upper=(6.28,) * 6,
)
DT = 0.004


def _limits(robot: MotionLimits = UR10E_LIMITS, **settings: float):
    options = {
        "speed_fraction": 0.85,
        "acceleration_fraction": 0.5,
        "follower_acceleration_time_s": 0.14,
        "joint_speed": 3.0,
        "joint_acceleration": 40.0,
        "linear_speed": 1500.0,
        "linear_acceleration": 8000.0,
        "angular_speed": 3.0,
        "angular_acceleration": 40.0,
    }
    options.update(settings)
    return resolve_limits(robot, 6, **options)


def _run(core: CartesianServoCore, target: np.ndarray, seconds: float, q=START):
    q, qd = np.array(q, dtype=float), np.zeros(6)
    path = [(q, qd)]
    for _ in range(round(seconds / DT)):
        q, qd = core.step(q, qd, target, DT)
        path.append((q, qd))
    return path


def _moved(offset_mm: list[float]) -> np.ndarray:
    target = UR10E.tcp(START).copy()
    target[:3, 3] += offset_mm
    return target


def test_limits_take_the_follower_cap_and_the_margins() -> None:
    limits = _limits()
    # each capped by the setting, 3 rad/s
    expected = 0.85 * np.minimum(np.array(UR10E_LIMITS.joint_velocity), 3.0)
    assert limits.joint_velocity == pytest.approx(expected)
    # min(40, v / 0.14) at half: 2.085 / 0.14 = 14.9 rad/s² for the first two joints
    assert limits.joint_acceleration[0] == pytest.approx(0.5 * 2.085 / 0.14)
    assert limits.point_velocity == pytest.approx(0.85 * 1500.0)


def test_every_point_takes_the_lowest_cartesian_limit() -> None:
    """UR limits TCP and elbow with one value; NOVA reports the elbow's as 1500 regardless."""
    robot = MotionLimits(**{**UR10E_LIMITS.__dict__, "tcp_velocity": 400.0})
    assert _limits(robot).point_velocity == pytest.approx(0.85 * 400.0)


def test_without_robot_limits_the_settings_apply() -> None:
    limits = _limits(None)  # type: ignore[arg-type]
    assert limits.joint_velocity == pytest.approx(np.full(6, 0.85 * 3.0))
    assert limits.point_velocity == pytest.approx(0.85 * 1500.0)  # the linear_speed setting


SLOW = MotionLimits(**{**UR10E_LIMITS.__dict__, "tcp_velocity": 400.0})


@pytest.mark.parametrize(
    ("robot", "offset_mm"),
    [
        (UR10E_LIMITS, [0.0, -600.0, 0.0]),  # joint speed and acceleration bind
        (UR10E_LIMITS, [300.0, 200.0, -250.0]),  # toward the shoulder singularity
        (SLOW, [0.0, -600.0, 0.0]),  # the TCP and elbow speed limits bind
    ],
)
def test_a_straight_move_faster_than_the_arm_stays_on_its_line(
    robot: MotionLimits, offset_mm: list[float]
) -> None:
    """The arm is slower than the spring asks; scaling all joints by one factor keeps the TCP on
    the line instead of letting the saturated joint bend it, and it stops on the target."""
    limits = _limits(robot)
    core = CartesianServoCore(arm=UR10E, limits=limits)
    offset = np.array(offset_mm)
    distance = float(np.linalg.norm(offset))
    path = _run(core, _moved(list(offset)), 3.0)
    start = UR10E.tcp(START)[:3, 3]
    direction = offset / np.linalg.norm(offset)
    off_line, along = [], []
    for q, qd in path:
        p = UR10E.tcp(q)[:3, 3] - start
        along.append(p @ direction)
        off_line.append(np.linalg.norm(p - (p @ direction) * direction))
        jac, elbow = UR10E.jacobians(q, [ELBOW_FRAME])
        assert np.all(np.abs(qd) <= limits.joint_velocity + 1e-9)
        assert np.linalg.norm(jac[:3] @ qd) <= limits.point_velocity * 1.01
        assert np.linalg.norm(elbow @ qd) <= limits.point_velocity * 1.01
    for (_, a), (_, b) in pairwise(path):
        # within the follower's cap, twice the planned (acceleration is the soft limit)
        assert np.all(np.abs(b - a) / DT <= 2.0 * limits.joint_acceleration + 1e-6)
    assert core.clamped == 0
    assert max(off_line) < 0.5  # mm off the straight line
    assert max(along) <= distance + 0.5  # no overshoot past the target
    assert along[-1] == pytest.approx(distance, abs=0.1)


def test_the_speed_factor_binds_while_the_arm_is_too_slow() -> None:
    core = CartesianServoCore(arm=UR10E, limits=_limits())
    target = _moved([0.0, -600.0, 0.0])
    q, qd = START.copy(), np.zeros(6)
    scales = []
    for _ in range(round(1.0 / DT)):
        q, qd = core.step(q, qd, target, DT)
        scales.append(core.last_scale)
    assert min(scales) < 1.0


def test_a_joint_brakes_before_its_position_limit() -> None:
    upper = list(UR10E_LIMITS.joint_upper)
    upper[0] = START[0] + 0.05  # joint 0 may only move 0.05 rad further
    robot = MotionLimits(**{**UR10E_LIMITS.__dict__, "joint_upper": tuple(upper)})
    core = CartesianServoCore(arm=UR10E, limits=_limits(robot))
    path = _run(core, _moved([0.0, 600.0, 0.0]), 2.0)  # needs joint 0 to rise
    assert max(q[0] for q, _ in path) <= START[0] + 0.05 + 1e-6


def test_the_singularity_factor_falls_from_slow_to_stop() -> None:
    core = CartesianServoCore(arm=UR10E, limits=_limits())
    stretched = np.array([0.0, -math.pi / 2, 0.4, -math.pi / 2, 1.0, 0.0])  # elbow nearly straight
    _, condition = core._inverse(UR10E.jacobians(stretched)[0])
    toward = np.array([0.0, 0.0, -1.0, 0.0, 0.0, 0.0])  # straightening the elbow
    toward_scale = core._singularity_scale(stretched, condition, toward)
    away_scale = core._singularity_scale(stretched, condition, -toward)
    assert condition > core.singularity_slow
    assert toward_scale < 1.0
    assert away_scale == 1.0  # leaving is not slowed, so the arm cannot stay stuck there


@pytest.mark.parametrize("offset_mm", [[0.0, -2000.0, 0.0], [0.0, 0.0, 2000.0], [2000.0, 0.0, 0.0]])
def test_a_target_out_of_reach_then_back_does_not_stick(offset_mm: list[float]) -> None:
    """The arm stops short of the singularity at the edge of the workspace, and when the target
    comes back, so does the arm."""
    from novapolicy.pipeline.modules.cartesian_servo import _condition

    core = CartesianServoCore(arm=UR10E, limits=_limits())
    far = _moved(offset_mm)
    q, qd = START.copy(), np.zeros(6)
    for _ in range(round(2.0 / DT)):
        q, qd = core.step(q, qd, far, DT)
        assert _condition(UR10E.jacobians(q)[0]) < 50.0  # MoveIt stops at 30, from speed later
    home = UR10E.tcp(START)
    for _ in range(round(4.0 / DT)):
        q, qd = core.step(q, qd, home, DT)
    assert np.linalg.norm(UR10E.tcp(q)[:3, 3] - home[:3, 3]) < 1.0


# -- the module ---------------------------------------------------------------


def _context(now_ms: float, position=START) -> ModuleContext:
    return ModuleContext(
        now_ms=ServerMs(round(now_ms)),
        position=list(position),
        step_ms=50.0,
        mode="joint",
        motion_limits=UR10E_LIMITS,
        kinematics=UR10E,
    )


def _live(pose: list[float], due_ms: float) -> PendingChunk:
    return PendingChunk(steps=[pose], dt_ms=0.0, first_timestamp_ms=ServerMs(round(due_ms)))


def test_the_module_sends_joint_waypoints_on_the_cycle_grid() -> None:
    module = CartesianServo(step_ms=32.0, horizon_ms=320.0)
    pose = UR10E.tcp_pose(START)
    pose[1] -= 100.0
    out = [
        module.on_chunk(_live(pose, 1_100 + k * 14), _context(1_000 + k * 14)) for k in range(80)
    ]
    for chunk in out:
        assert chunk.first_timestamp_ms is not None
        assert chunk.first_timestamp_ms % 8 == 0
        assert len(chunk.steps) == 11
        assert len(chunk.steps[0]) == 6
    reached = UR10E.tcp_pose(out[-1].steps[-1])
    assert reached[:3] == pytest.approx(pose[:3], abs=0.5)


def test_the_module_needs_a_joint_session_and_kinematics() -> None:
    pose = UR10E.tcp_pose(START)
    tcp_session = ModuleContext(
        now_ms=ServerMs(0), position=pose, step_ms=50.0, mode="cartesian", kinematics=UR10E
    )
    with pytest.raises(ValueError, match="jog_tcp"):
        CartesianServo().on_chunk(_live(pose, 100), tcp_session)
    no_kinematics = ModuleContext(now_ms=ServerMs(0), position=list(START), step_ms=50.0)
    with pytest.raises(ValueError, match="kinematics"):
        CartesianServo().on_chunk(_live(pose, 100), no_kinematics)


def test_a_chunk_of_several_steps_is_refused() -> None:
    chunk = PendingChunk(steps=[list(START)] * 2, dt_ms=10.0, first_timestamp_ms=ServerMs(100))
    with pytest.raises(ValueError, match="cannot send a chunk"):
        CartesianServo().on_chunk(chunk, _context(0))


@pytest.mark.parametrize(
    "settings",
    [
        {"gain": 0.0},
        {"speed_fraction": 1.2},
        {"step_ms": 30.0, "tick_ms": 8.0},
        {"horizon_ms": 8.0, "step_ms": 32.0},
    ],
)
def test_settings_it_cannot_run_are_refused(settings: dict) -> None:
    with pytest.raises(ValueError, match="CartesianServo needs"):
        CartesianServo(**settings)


def test_pose_matrix_is_what_the_module_reads() -> None:
    pose = UR10E.tcp_pose(START)
    assert np.allclose(pose_matrix(pose), UR10E.tcp(START))


@pytest.mark.parametrize(
    ("axis", "angle", "in_tool"),
    [((0.0, 0.0, 1.0), math.pi / 2, True), ((1.0, 0.0, 0.0), math.pi / 3, False)],
)
def test_a_turn_keeps_the_angular_limit_and_does_not_overshoot(
    axis: tuple[float, float, float], angle: float, in_tool: bool
) -> None:
    from novapolicy.mapping.kinematics import rotation_exp, rotation_log

    limits = _limits()
    core = CartesianServoCore(arm=UR10E, limits=limits)
    start = UR10E.tcp(START)
    turn = rotation_exp(np.array(axis) * angle)
    target = start.copy()
    target[:3, :3] = start[:3, :3] @ turn if in_tool else turn @ start[:3, :3]
    path = _run(core, target, 3.0)
    remaining = []
    for q, qd in path:
        tcp = UR10E.tcp(q)
        jac = UR10E.jacobians(q)[0]
        assert np.linalg.norm(jac[3:] @ qd) <= limits.tcp_angular_velocity * 1.01
        assert np.all(np.abs(qd) <= limits.joint_velocity + 1e-9)
        remaining.append(float(np.linalg.norm(rotation_log(target[:3, :3] @ tcp[:3, :3].T))))
        assert np.linalg.norm(tcp[:3, 3] - start[:3, 3]) < 0.5  # the TCP stays put while turning
    # past the target by at most ~0.1 deg: the remaining angle grows back by less than that
    assert sum(max(0.0, b - a) for a, b in pairwise(remaining)) < 2e-3
    assert remaining[-1] < 1e-4
    assert core.clamped == 0


@pytest.mark.parametrize(
    ("cycle", "tick", "step"),
    [(8, 8.0, 32.0), (4, 4.0, 32.0), (16, 8.0, 32.0), (24, 8.0, 24.0), (44, 44 / 6, 44.0)],
)
def test_the_waypoints_follow_the_controllers_cycle(cycle: int, tick: float, step: float) -> None:
    """UR 8 ms, KUKA 4, Yaskawa 16, FANUC 24 or 44: the waypoints on the controller's own cycle,
    the integration step at most 8 ms."""
    module = CartesianServo()
    context = ModuleContext(
        now_ms=ServerMs(1_000),
        position=list(START),
        step_ms=50.0,
        mode="joint",
        motion_limits=UR10E_LIMITS,
        kinematics=UR10E,
        cycle_ms=cycle,
    )
    assert module._grid(context) == pytest.approx((cycle, tick, step))
    pose = UR10E.tcp_pose(START)
    for k in range(5):
        out = module.on_chunk(_live(pose, 1_100 + k * 14), context)
        assert out.first_timestamp_ms is not None
        assert out.first_timestamp_ms % cycle == 0
        assert out.dt_ms == pytest.approx(step)


def test_the_point_speed_interval_is_exact() -> None:
    from novapolicy.pipeline.modules.cartesian_servo import _norm_interval

    a, b, limit = np.array([1.0, 0.0, 0.0]), np.array([0.0, 3.0, 0.0]), 5.0
    found = _norm_interval(a, b, limit)  # |(f, 3, 0)| <= 5: f in [-4, 4]
    assert found == pytest.approx((-4.0, 4.0))
    assert _norm_interval(a, np.array([0.0, 6.0, 0.0]), limit) is None
    assert _norm_interval(np.zeros(3), b, limit) == (-math.inf, math.inf)


def test_when_nothing_fits_the_hard_limits_still_hold() -> None:
    """A joint moving at its limit toward its position bound cannot brake in one step: the
    fallback scales the whole command instead of clipping joints, so speeds stay within limits."""
    limits = _limits()
    core = CartesianServoCore(arm=UR10E, limits=limits)
    q = START.copy()
    qd = np.array(limits.joint_velocity) * np.array([1.0, -1.0, 1.0, -1.0, 1.0, -1.0])
    target = _moved([0.0, 600.0, 0.0])
    for _ in range(50):
        q, qd = core.step(q, qd, target, DT)
        jac, *points = UR10E.jacobians(q, range(1, UR10E.flange_frame + 1))
        assert np.all(np.abs(qd) <= limits.joint_velocity + 1e-9)
        assert np.linalg.norm(jac[:3] @ qd) <= limits.point_velocity * 1.01
        for rows in points:
            assert np.linalg.norm(rows @ qd) <= limits.point_velocity * 1.01


def test_jog_tcp_with_it_sends_joints_and_jog_joints_refuses_it() -> None:
    from novapolicy.jogging.jogger import _session_mode

    assert _session_mode("cartesian", [CartesianServo()]) == "joint"
    assert _session_mode("cartesian", None) == "cartesian"
    assert _session_mode("joint", None) == "joint"
    with pytest.raises(ValueError, match="use it with jog_tcp"):
        _session_mode("joint", [CartesianServo()])
