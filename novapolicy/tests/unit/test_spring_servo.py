"""SpringServo: a spring-damper on live targets, sent as the spring's braking path (ADR 0022)."""

from __future__ import annotations

from itertools import pairwise
import math

import pytest

from novapolicy import SpringServo
from novapolicy.mapping.motion_limits import MotionLimits
from novapolicy.pipeline.base import ModuleContext
from novapolicy.transport.action_chunks import PendingChunk
from novapolicy.transport.clock import ServerMs

START = [0.0, 0.0, 500.0, math.pi - 0.02, 0.0, 0.0]  # a tool pointing down, near the half-turn


def _context(mode: str = "cartesian") -> ModuleContext:
    return ModuleContext(now_ms=ServerMs(0), position=None, step_ms=50.0, mode=mode)


def _live(target: list[float], due_ms: float) -> PendingChunk:
    return PendingChunk(steps=[list(target)], dt_ms=0.0, first_timestamp_ms=ServerMs(round(due_ms)))


def _run(
    module: SpringServo, targets: list[list[float]], tick_ms: float = 10.0
) -> list[PendingChunk]:
    return [
        module.on_chunk(_live(t, 1_000 + k * tick_ms), _context()) for k, t in enumerate(targets)
    ]


def test_a_step_settles_on_the_target_without_overshoot() -> None:
    """Critically damped by default: a sudden 100 mm jump is approached, never passed."""
    target = [100.0, *START[1:]]
    out = _run(SpringServo(), [START] + [target] * 60)
    first = [chunk.steps[0][0] for chunk in out[1:]]
    assert max(first) <= 100.0 + 1e-6
    assert first[-1] == pytest.approx(100.0, abs=1.0)
    assert all(b >= a - 1e-9 for a, b in pairwise(first))  # moves one way only
    assert max(step[0] for step in out[1].steps) <= 100.0 + 1e-6  # the horizon brakes onto it


def test_waypoints_start_on_the_controller_cycle_and_are_evenly_spaced() -> None:
    module = SpringServo(step_ms=32.0, horizon_ms=320.0)
    for chunk in _run(module, [START] * 5, tick_ms=7.0):
        assert chunk.first_timestamp_ms is not None
        assert chunk.first_timestamp_ms % 8 == 0
        assert chunk.dt_ms == 32.0
        assert len(chunk.steps) == 11
        assert chunk.lead is False


def test_the_spring_keeps_to_the_limits() -> None:
    module = SpringServo(
        gain=2000.0, lookahead_s=0.045, linear_acceleration=2000.0, linear_speed=200.0
    )
    out = _run(module, [START] + [[500.0, *START[1:]]] * 80)
    path = [step[0] for step in out[-40].steps]  # mid-move: the horizon at 32 ms spacing
    speeds = [(b - a) / 0.032 for a, b in pairwise(path)]
    assert max(speeds) <= 200.0 + 1.0


def test_a_rotation_through_the_half_turn_goes_the_short_way() -> None:
    """Past pi the shortest rotation vector flips sign; the spring must not swing round."""
    beyond = [
        0.0,
        0.0,
        500.0,
        -(math.pi - 0.02),
        0.0,
        0.0,
    ]  # 2.3 deg further, written the short way
    out = _run(SpringServo(), [START] + [beyond] * 50)
    angles = [chunk.steps[0][3] for chunk in out]
    assert all(abs(b - a) < 0.01 for a, b in pairwise(angles))
    assert angles[-1] == pytest.approx(math.pi + 0.02, abs=1e-3)


def test_a_held_target_keeps_the_waypoints_still() -> None:
    out = _run(SpringServo(), [START] * 10)
    assert all(step == pytest.approx(START) for chunk in out for step in chunk.steps)


def test_a_chunk_of_several_steps_passes_through() -> None:
    chunk = PendingChunk(steps=[START, START], dt_ms=10.0, first_timestamp_ms=ServerMs(1_000))
    assert SpringServo().on_chunk(chunk, _context()) is chunk
    lead = PendingChunk(steps=[START], dt_ms=33.0, lead=True)
    assert SpringServo().on_chunk(lead, _context()) is lead


def test_joint_targets_use_the_angular_limits_per_joint() -> None:
    module = SpringServo(angular_speed=1.0)
    start, far = [0.0] * 6, [2.0] + [0.0] * 5
    out = [
        module.on_chunk(_live(t, 1_000 + k * 10), _context("joint"))
        for k, t in enumerate([start] + [far] * 60)
    ]
    path = [step[0] for step in out[30].steps]
    assert max((b - a) / 0.032 for a, b in pairwise(path)) <= 1.0 + 0.01


@pytest.mark.parametrize(
    "settings",
    [
        {"gain": 0.0},
        {"lookahead_s": -0.1},
        {"step_ms": 1.0},
        {"horizon_ms": 10.0},
        {"robot_limit_fraction": 1.5},
    ],
)
def test_spring_servo_refuses_settings_it_cannot_run(settings: dict) -> None:
    with pytest.raises(ValueError, match="SpringServo needs"):
        SpringServo(**settings)


def test_the_first_target_starts_from_the_measured_position_within_the_limits() -> None:
    """Regression: the spring started at the first target itself, so a target far from the arm
    was sent raw, without the speed and acceleration limits."""
    module = SpringServo(linear_speed=200.0)
    here = [0.0, 0.0, 500.0, -(math.pi - 0.02), 0.0, 0.0]  # the same tool, other rotvec sign
    context = ModuleContext(now_ms=ServerMs(900), position=here, step_ms=50.0, mode="cartesian")
    out = module.on_chunk(_live([200.0, *START[1:]], 1_000), context)
    assert out.first_timestamp_ms == 1_000
    # 100 ms of spring from rest at 200 mm/s at most.
    assert 0.0 < out.steps[0][0] <= 200.0 * 0.1 + 1e-6
    assert math.dist(out.steps[0][3:6], START[3:6]) < 0.1  # no swing the long way round
    for a, b in pairwise(out.steps):
        assert abs(b[0] - a[0]) / (out.dt_ms / 1000.0) <= 200.0 + 1e-6


# -- the robot's own limits (ADR 0023) ----------------------------------------


def _limited(mode: str, limits: MotionLimits | None) -> ModuleContext:
    return ModuleContext(
        now_ms=ServerMs(0), position=None, step_ms=50.0, mode=mode, motion_limits=limits
    )


def _peak_speed(out: list[PendingChunk], axis: int) -> float:
    """The fastest step of any horizon sent, per second."""
    return max(
        abs(b[axis] - a[axis]) / (chunk.dt_ms / 1000.0)
        for chunk in out
        for a, b in pairwise(chunk.steps)
    )


def test_the_robots_tcp_limits_cap_the_settings() -> None:
    """A robot slower than the defaults gets a path at a share of its own speed."""
    limits = MotionLimits(tcp_velocity=400.0, tcp_acceleration=3000.0)
    module = SpringServo(robot_limit_fraction=0.5)
    context = _limited("cartesian", limits)
    targets = [START] + [[1000.0, *START[1:]]] * 200
    out = [module.on_chunk(_live(t, 1_000 + k * 10), context) for k, t in enumerate(targets)]
    assert _peak_speed(out, 0) <= 200.0 + 1.0
    assert _peak_speed(out, 0) > 190.0  # it does reach the cap


def test_a_faster_robot_does_not_raise_the_settings() -> None:
    limits = MotionLimits(tcp_velocity=10_000.0, tcp_acceleration=100_000.0)
    module = SpringServo(linear_speed=300.0)
    context = _limited("cartesian", limits)
    targets = [START] + [[1000.0, *START[1:]]] * 200
    out = [module.on_chunk(_live(t, 1_000 + k * 10), context) for k, t in enumerate(targets)]
    assert _peak_speed(out, 0) <= 300.0 + 1.0


def test_each_joint_is_capped_by_its_own_limit() -> None:
    limits = MotionLimits(joint_velocity=(1.0, None, 2.0), joint_acceleration=(None,) * 3)
    module = SpringServo(robot_limit_fraction=1.0, angular_speed=3.0)
    context = _limited("joint", limits)
    targets = [[0.0] * 3] + [[3.0, 0.0, 0.0]] * 150
    out = [module.on_chunk(_live(t, 1_000 + k * 10), context) for k, t in enumerate(targets)]
    assert _peak_speed(out, 0) == pytest.approx(1.0, abs=0.01)  # joint 0 alone: its own limit
    module = SpringServo(robot_limit_fraction=1.0, angular_speed=3.0)
    targets = [[0.0] * 3] + [[0.0, 3.0, 0.0]] * 150
    out = [module.on_chunk(_live(t, 1_000 + k * 10), context) for k, t in enumerate(targets)]
    assert _peak_speed(out, 1) == pytest.approx(3.0, abs=0.05)  # no limit: the setting
    module = SpringServo(robot_limit_fraction=1.0, angular_speed=3.0)
    targets = [[0.0] * 3] + [[3.0] * 3] * 150
    out = [module.on_chunk(_live(t, 1_000 + k * 10), context) for k, t in enumerate(targets)]
    assert _peak_speed(out, 0) == pytest.approx(1.0, abs=0.01)
    # One scale for all joints keeps the path straight: the slowest joint sets the pace.
    assert _peak_speed(out, 1) <= 1.0 + 0.01
    assert _peak_speed(out, 2) <= 1.0 + 0.01


# -- the controller's cycle and the path already sent (ADR 0021, ADR 0024) --------------------


def _on_cycle_context(cycle: float | None) -> ModuleContext:
    return ModuleContext(
        now_ms=ServerMs(0), position=None, step_ms=50.0, mode="cartesian", cycle_ms=cycle
    )


@pytest.mark.parametrize(
    ("cycle", "spacing"), [(None, 32.0), (16.0, 32.0), (24.0, 24.0), (44.0, 44.0), (4.0, 32.0)]
)
def test_waypoints_follow_the_controllers_cycle(cycle: float | None, spacing: float) -> None:
    module = SpringServo(step_ms=32.0, horizon_ms=400.0)
    for k in range(5):
        out = module.on_chunk(
            _live([float(k), *START[1:]], 1_003 + k * 14), _on_cycle_context(cycle)
        )
        assert out.first_timestamp_ms is not None
        assert out.first_timestamp_ms % (cycle or 8.0) == 0
        assert out.dt_ms == spacing


def test_a_new_target_starts_on_the_path_already_sent() -> None:
    """Until a new target is due, the path is the previous chunk's forecast: the next chunk must
    start on it, or NOVA's follower jumps between them."""
    module = SpringServo(step_ms=8.0, horizon_ms=400.0)
    first = module.on_chunk(_live([100.0, *START[1:]], 1_000), _context())
    second = module.on_chunk(_live([-100.0, *START[1:]], 1_016), _context())  # turns round
    assert first.first_timestamp_ms is not None and second.first_timestamp_ms is not None
    k = round((second.first_timestamp_ms - first.first_timestamp_ms) / first.dt_ms)
    assert second.steps[0] == pytest.approx(first.steps[k], abs=1e-9)


def test_the_old_name_still_works_and_warns() -> None:
    from novapolicy import ServoHorizon
    from novapolicy.pipeline.modules.servo_horizon import ServoHorizon as FromOldPath

    assert FromOldPath is ServoHorizon
    with pytest.warns(DeprecationWarning, match="renamed SpringServo"):
        old = ServoHorizon(gain=200.0)
    assert isinstance(old, SpringServo)
    out = _run(old, [START] * 3)
    assert out[-1].steps[0] == pytest.approx(START)


def test_joint_accelerations_stay_within_what_the_follower_tracks() -> None:
    """Joint targets: half of the lower of the reported acceleration and v_max / 0.14 s, where
    NOVA's follower still tracks without overshooting (ADR 0024)."""
    limits = MotionLimits(joint_velocity=(2.085,) * 3, joint_acceleration=(40.0, 10.0, None))
    module = SpringServo()
    groups = module._make_groups("joint", 3, limits)
    accelerations = [group[1] for group in groups]
    assert accelerations == pytest.approx([0.5 * 2.085 / 0.14, 0.5 * 10.0, 0.5 * 2.085 / 0.14])
    assert module._make_groups("joint", 3, None)[0][1] == module.angular_acceleration
