"""Forward kinematics and Jacobians from DH parameters, against poses NOVA measured."""

from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from novapolicy.mapping.kinematics import (
    ArmKinematics,
    DHJoint,
    kinematics_from_description,
    matrix_pose,
    pose_matrix,
    rotation_exp,
    rotation_log,
)

ELBOW_FRAME = 2  # on a UR: the end of the upper arm

# A virtual UR10e's description, as NOVA reports it.
UR10E_DH = [
    (0.0, math.pi / 2, 180.7),
    (-612.7, 0.0, 0.0),
    (-571.55, 0.0, 0.0),
    (0.0, math.pi / 2, 174.15),
    (0.0, -math.pi / 2, 119.85),
    (0.0, 0.0, 116.55),
]
# Joints and the flange pose NOVA measured for them (virtual UR10e, 2026-12-01).
MEASURED = [
    (
        [0.9484, -2.128, 2.2734, -1.7487, -1.5773, 2.552],
        [-71.962398, -397.713096, 505.319267, 3.117937, -0.051309, -0.037203],
    ),
    (
        [0.98016, -2.080826, 2.252231, -1.774482, -1.578329, 2.583744],
        [-71.933851, -418.429991, 505.316256, 3.117937, -0.051309, -0.037203],
    ),
]


def _description(tcps: dict | None = None, **extra: object) -> SimpleNamespace:
    parameters = [
        SimpleNamespace(
            a=a, alpha=alpha, d=d, theta=0.0, reverse_rotation_direction=False, type=None
        )
        for a, alpha, d in UR10E_DH
    ]
    return SimpleNamespace(dh_parameters=parameters, tcps=tcps or {}, **extra)


def _ur10e(tcps: dict | None = None, tcp: str | None = None) -> ArmKinematics:
    arm = kinematics_from_description(_description(tcps), tcp)
    assert arm is not None
    return arm


@pytest.mark.parametrize(("joints", "pose"), MEASURED)
def test_the_flange_pose_matches_novas(joints: list[float], pose: list[float]) -> None:
    computed = _ur10e().tcp_pose(joints)
    assert computed[:3] == pytest.approx(pose[:3], abs=1e-4)
    turn = Rotation.from_rotvec(computed[3:]) * Rotation.from_rotvec(pose[3:]).inv()
    assert turn.magnitude() < 1e-5


def _numeric_jacobians(arm: ArmKinematics, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    h = 1e-6
    tcp, elbow = np.zeros((6, len(q))), np.zeros((3, len(q)))
    for i in range(len(q)):
        step = np.zeros(len(q))
        step[i] = h
        plus, minus = arm.frames(q + step), arm.frames(q - step)
        tcp[:3, i] = (plus[-1][:3, 3] - minus[-1][:3, 3]) / (2 * h)
        turn = plus[-1][:3, :3] @ minus[-1][:3, :3].T
        tcp[3:, i] = Rotation.from_matrix(turn).as_rotvec() / (2 * h)
        elbow[:, i] = (plus[ELBOW_FRAME][:3, 3] - minus[ELBOW_FRAME][:3, 3]) / (2 * h)
    return tcp, elbow


@pytest.mark.parametrize("reversed_joint", [None, 2])
def test_the_jacobians_match_finite_differences(reversed_joint: int | None) -> None:
    joints = [
        DHJoint(a=a, alpha=alpha, d=d, reversed=i == reversed_joint)
        for i, (a, alpha, d) in enumerate(UR10E_DH)
    ]
    arm = ArmKinematics(
        joints=tuple(joints), tcp_offset=pose_matrix([10.0, -20.0, 150.0, 0.3, 0.0, 0.2])
    )
    q = np.array(MEASURED[0][0])
    tcp, elbow = arm.jacobians(q, [ELBOW_FRAME])
    numeric_tcp, numeric_elbow = _numeric_jacobians(arm, q)
    assert np.abs(tcp - numeric_tcp).max() < 1e-5
    assert np.abs(elbow - numeric_elbow).max() < 1e-5
    assert not elbow[:, ELBOW_FRAME:].any()  # the wrist does not move the elbow


def test_a_tcp_offset_is_applied_in_the_flange_frame() -> None:
    offset = [0.0, 0.0, 200.0, 0.0, 0.0, 0.0]
    arm = _ur10e(
        {
            "tool": SimpleNamespace(
                pose=SimpleNamespace(position=offset[:3], orientation=offset[3:])
            )
        },
        "tool",
    )
    flange = _ur10e().tcp(MEASURED[0][0])
    expected = flange @ pose_matrix(offset)
    assert np.allclose(arm.tcp(MEASURED[0][0]), expected)


def test_an_unknown_tcp_is_the_flange() -> None:
    assert np.allclose(_ur10e(tcp="nope").tcp(MEASURED[0][0]), _ur10e().tcp(MEASURED[0][0]))


def test_a_description_without_revolute_dh_is_none() -> None:
    assert kinematics_from_description(SimpleNamespace(dh_parameters=None), None) is None
    prismatic = _description()
    prismatic.dh_parameters[0].type = SimpleNamespace(value="PRISMATIC_JOINT")
    assert kinematics_from_description(prismatic, None) is None


@pytest.mark.parametrize("angle", [0.0, 1e-10, 0.3, 2.0, math.pi - 1e-4, math.pi])
def test_rotation_log_and_exp_match_scipy(angle: float) -> None:
    axis = np.array([0.3, -0.5, 0.8]) / np.linalg.norm([0.3, -0.5, 0.8])
    rotvec = axis * angle
    matrix = Rotation.from_rotvec(rotvec).as_matrix()
    assert np.allclose(rotation_exp(rotvec), matrix, atol=1e-12)
    back = Rotation.from_rotvec(rotation_log(matrix))
    assert (back * Rotation.from_matrix(matrix).inv()).magnitude() < 1e-8


def test_a_pose_survives_the_round_trip() -> None:
    pose = [1.0, -2.0, 3.0, 0.4, -0.5, 0.6]
    assert matrix_pose(pose_matrix(pose)) == pytest.approx(pose)


def test_the_wrong_number_of_joints_is_refused() -> None:
    with pytest.raises(ValueError, match="expected 6 joint values"):
        _ur10e().frames([0.0] * 5)


def test_the_stream_check_accepts_the_mount_or_world_frame() -> None:
    from novapolicy.mapping.kinematics import matched_to_stream

    joints, pose = MEASURED[0]
    arm = _ur10e()
    assert matched_to_stream(arm, joints, pose) is arm
    mounting = SimpleNamespace(position=[100.0, 0.0, 50.0], orientation=[0.0, 0.0, 0.5])
    world = pose_matrix([100.0, 0.0, 50.0, 0.0, 0.0, 0.5]) @ pose_matrix(pose)
    matched = matched_to_stream(arm, joints, matrix_pose(world), mounting)
    assert np.allclose(matched.tcp(joints), world, atol=1e-3)


def test_the_stream_check_refuses_a_tcp_the_controller_does_not_use() -> None:
    from novapolicy.mapping.kinematics import matched_to_stream

    joints, pose = MEASURED[0]
    tool = SimpleNamespace(pose=SimpleNamespace(position=[0.0, 0.0, 150.0], orientation=[0, 0, 0]))
    arm = _ur10e({"tool": tool}, "tool")
    with pytest.raises(ValueError, match="do not reproduce the TCP pose"):
        matched_to_stream(arm, joints, pose)
