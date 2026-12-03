"""Forward kinematics and Jacobians of a serial arm from its Denavit-Hartenberg parameters.

The math (:class:`ArmKinematics`) uses plain numbers and numpy only, so it can move to a
lower layer unchanged; :func:`kinematics_from_description` reads a NOVA motion group
description into it. Positions are in mm, angles in rad, poses relative to the motion group's
mount (the frame NOVA reports TCP poses in), so ``mounting`` is not applied.

Conventions, as NOVA's: standard DH, joint ``i`` turns about the ``z`` axis of the frame
before its transform, ``theta_i + sign_i * q_i`` with ``sign_i = -1`` for a joint whose
rotation direction is reversed. The base of the chain is ``kinematic_chain_offset``; the
flange is the end of the chain times ``flange_offset``; the TCP is the flange times the TCP's
offset.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import math
from typing import TYPE_CHECKING

import numpy as np
from scipy.spatial.transform import Rotation

if TYPE_CHECKING:
    from collections.abc import Sequence


def pose_matrix(pose: Sequence[float]) -> np.ndarray:
    """4x4 transform of ``[x, y, z, rx, ry, rz]`` (mm, rotation vector in rad)."""
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_rotvec(np.asarray(pose[3:6], dtype=float)).as_matrix()
    matrix[:3, 3] = np.asarray(pose[:3], dtype=float)
    return matrix


def matrix_pose(matrix: np.ndarray) -> list[float]:
    """``[x, y, z, rx, ry, rz]`` of a 4x4 transform."""
    rotvec = Rotation.from_matrix(matrix[:3, :3]).as_rotvec()
    return [*(float(v) for v in matrix[:3, 3]), *(float(v) for v in rotvec)]


@dataclass(frozen=True)
class DHJoint:
    """One revolute joint's standard DH parameters: ``a``, ``d`` in mm, angles in rad."""

    a: float
    alpha: float
    d: float
    theta: float = 0.0
    reversed: bool = False

    def transform(self, q: float) -> np.ndarray:
        theta = self.theta + (-q if self.reversed else q)
        ct, st = math.cos(theta), math.sin(theta)
        ca, sa = math.cos(self.alpha), math.sin(self.alpha)
        return np.array([
            [ct, -st * ca, st * sa, self.a * ct],
            [st, ct * ca, -ct * sa, self.a * st],
            [0.0, sa, ca, self.d],
            [0.0, 0.0, 0.0, 1.0],
        ])


@dataclass(frozen=True)
class ArmKinematics:
    """A serial arm of revolute joints, from its base to a TCP."""

    joints: tuple[DHJoint, ...]
    chain_offset: np.ndarray = field(default_factory=lambda: np.eye(4))
    """Base of the motion group to the start of the DH chain."""
    flange_offset: np.ndarray = field(default_factory=lambda: np.eye(4))
    """End of the DH chain to the flange."""
    tcp_offset: np.ndarray = field(default_factory=lambda: np.eye(4))
    """Flange to the TCP."""

    def __len__(self) -> int:
        return len(self.joints)

    def frames(self, q: Sequence[float] | np.ndarray) -> list[np.ndarray]:
        """The chain's frames: the chain's base, one after each joint, the flange
        (:attr:`flange_frame`), then the TCP."""
        if len(q) != len(self.joints):
            raise ValueError(f"expected {len(self.joints)} joint values, got {len(q)}")
        matrix = self.chain_offset.copy()
        out = [matrix]
        for joint, value in zip(self.joints, q, strict=True):
            # Not @=: in place would overwrite the frames already in ``out``.
            matrix = matrix @ joint.transform(float(value))  # ruff: ignore[non-augmented-assignment]
            out.append(matrix)
        flange = matrix @ self.flange_offset
        out.extend((flange, flange @ self.tcp_offset))
        return out

    @property
    def flange_frame(self) -> int:
        """The flange's index in :meth:`frames`."""
        return len(self.joints) + 1

    def tcp(self, q: Sequence[float] | np.ndarray) -> np.ndarray:
        """4x4 TCP transform."""
        return self.frames(q)[-1]

    def tcp_pose(self, q: Sequence[float] | np.ndarray) -> list[float]:
        """``[x, y, z, rx, ry, rz]`` of the TCP."""
        return matrix_pose(self.tcp(q))

    def jacobians(
        self,
        q: Sequence[float] | np.ndarray,
        point_frames: Sequence[int] = (),
        frames: list[np.ndarray] | None = None,
    ) -> list[np.ndarray]:
        """The TCP's 6xn geometric Jacobian (linear mm/rad, then angular rad/rad), followed by
        the 3xn linear Jacobian of the origin of each frame in ``point_frames`` (indices into
        :meth:`frames`; a joint past that frame does not move it). ``frames`` are ``q``'s, when
        already computed."""
        if frames is None:
            frames = self.frames(q)
        n = len(self.joints)
        signs = np.array([-1.0 if j.reversed else 1.0 for j in self.joints])
        axes = np.array([frames[i][:3, 2] for i in range(n)]) * signs[:, None]
        origins = np.array([frames[i][:3, 3] for i in range(n)])
        tcp_jacobian = np.empty((6, n))
        tcp_jacobian[:3] = _cross(axes, frames[-1][:3, 3] - origins).T
        tcp_jacobian[3:] = axes.T
        out = [tcp_jacobian]
        for index in point_frames:
            jacobian = _cross(axes, frames[index][:3, 3] - origins).T
            jacobian[:, min(index, n) :] = 0.0
            out.append(jacobian)
        return out


def _cross(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Row-wise cross product of two ``(n, 3)`` arrays (``np.cross`` costs more for small
    arrays)."""
    return np.stack(
        (
            a[:, 1] * b[:, 2] - a[:, 2] * b[:, 1],
            a[:, 2] * b[:, 0] - a[:, 0] * b[:, 2],
            a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0],
        ),
        axis=1,
    )


_SMALL_ANGLE = 1e-9
_NEAR_HALF_TURN = math.pi - 1e-3


def rotation_log(matrix: np.ndarray) -> np.ndarray:
    """The rotation vector of a 3x3 rotation matrix (the shortest, angle in ``[0, pi]``)."""
    cosine = min(1.0, max(-1.0, (float(np.trace(matrix)) - 1.0) / 2.0))
    angle = math.acos(cosine)
    if angle > _NEAR_HALF_TURN:  # the axis is ill-conditioned from the skew part here
        return Rotation.from_matrix(matrix).as_rotvec()
    skew = np.array((
        matrix[2, 1] - matrix[1, 2],
        matrix[0, 2] - matrix[2, 0],
        matrix[1, 0] - matrix[0, 1],
    ))
    if angle < _SMALL_ANGLE:
        return 0.5 * skew
    return angle / (2.0 * math.sin(angle)) * skew


def rotation_exp(rotvec: np.ndarray) -> np.ndarray:
    """The 3x3 rotation matrix of a rotation vector (Rodrigues' formula)."""
    angle = float(np.linalg.norm(rotvec))
    if angle < _SMALL_ANGLE:  # first order
        x, y, z = rotvec
        return np.eye(3) + np.array(((0.0, -z, y), (z, 0.0, -x), (-y, x, 0.0)))
    x, y, z = rotvec / angle
    skew = np.array(((0.0, -z, y), (z, 0.0, -x), (-y, x, 0.0)))
    return np.eye(3) + math.sin(angle) * skew + (1.0 - math.cos(angle)) * (skew @ skew)


def _pose_or_identity(pose: object) -> np.ndarray:
    if pose is None:
        return np.eye(4)
    position = getattr(pose, "position", None) or [0.0, 0.0, 0.0]
    orientation = getattr(pose, "orientation", None) or [0.0, 0.0, 0.0]
    return pose_matrix([*(float(v) for v in position), *(float(v) for v in orientation)])


def kinematics_from_description(description: object, tcp: str | None) -> ArmKinematics | None:
    """The arm of a NOVA motion group description, to ``tcp`` (the flange for ``None`` or an
    unknown name); ``None`` when it has no DH parameters or a joint that is not revolute."""
    parameters = getattr(description, "dh_parameters", None)
    if not parameters:
        return None
    joints = []
    for p in parameters:
        kind = getattr(p, "type", None)
        if kind is not None and "REVOLUTE" not in str(getattr(kind, "value", kind)):
            return None
        joints.append(
            DHJoint(
                a=float(p.a or 0.0),
                alpha=float(p.alpha or 0.0),
                d=float(p.d or 0.0),
                theta=float(p.theta or 0.0),
                reversed=bool(p.reverse_rotation_direction),
            )
        )
    tcps = getattr(description, "tcps", None) or {}
    offset = tcps.get(tcp) if tcp is not None else None
    return ArmKinematics(
        joints=tuple(joints),
        chain_offset=_pose_or_identity(getattr(description, "kinematic_chain_offset", None)),
        flange_offset=_pose_or_identity(getattr(description, "flange_offset", None)),
        tcp_offset=_pose_or_identity(getattr(offset, "pose", None)),
    )


POSE_TOLERANCE_MM = 1.0
POSE_TOLERANCE_RAD = 1e-3


def matched_to_stream(
    arm: ArmKinematics, joints: Sequence[float], pose: Sequence[float], mounting: object = None
) -> ArmKinematics:
    """``arm`` in the frame the state stream reports its TCP pose in, checked against one
    streamed sample: the measured ``joints`` must give the streamed ``pose`` (``[x, y, z, rx,
    ry, rz]``), relative to the mount or, with ``mounting`` applied, to the world.

    Raises:
        ValueError: when neither matches: the description's kinematics, TCP or mounting are not
            the ones the controller moves with, and following them would drive the difference.
    """
    candidates = [arm]
    if mounting is not None:
        candidates.append(replace(arm, chain_offset=_pose_or_identity(mounting) @ arm.chain_offset))
    streamed = pose_matrix(pose)
    errors = []
    for candidate in candidates:
        computed = candidate.tcp(joints)
        position = float(np.linalg.norm(computed[:3, 3] - streamed[:3, 3]))
        rotation = float(np.linalg.norm(rotation_log(computed[:3, :3] @ streamed[:3, :3].T)))
        if position <= POSE_TOLERANCE_MM and rotation <= POSE_TOLERANCE_RAD:
            return candidate
        errors.append(f"{position:.1f} mm / {rotation:.4f} rad")
    msg = (
        "The motion group's DH parameters, TCP and mounting do not reproduce the TCP pose the "
        f"controller reports (off by {' or '.join(errors)}); refusing to servo with them"
    )
    raise ValueError(msg)
