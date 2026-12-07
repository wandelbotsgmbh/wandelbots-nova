"""novapolicy: run trained robot policies on NOVA through action chunk streaming.

.. warning::
    **EXPERIMENTAL**: the API will have breaking changes between releases.
"""

from __future__ import annotations

import importlib
from typing import TYPE_CHECKING

from novapolicy.cameras import CameraSource, WebRTCCameras
from novapolicy.executor import (
    ExecutionResult,
    ExecutorStatus,
    Phase,
    PolicyExecutor,
    resolve_actions,
)
from novapolicy.jogging.jogger import JointJogger, TcpJogger, jog_joints, jog_tcp
from novapolicy.mapping.ops import Clamp, OpDirection, Rad2Deg, Scale, ValueOp
from novapolicy.mapping.pose_sources import OmniverseScene, PoseSource
from novapolicy.mapping.poses import OrientationType
from novapolicy.mapping.schema import (
    Action,
    BoolMapping,
    Mapping,
    Observation,
    PolicySchema,
)
from novapolicy.pipeline import (
    Bridge,
    CartesianServo,
    DropLate,
    EaseIn,
    EndpointRamp,
    HoldPadding,
    JointClamp,
    ServoHorizon,
    Smoothing,
    SpringServo,
    Timestamps,
    default_pipeline,
)
from novapolicy.providers.base import CallbackPolicyClient, PolicyClient, resolve_control_freq
from novapolicy.providers.gr00t import Gr00tPolicyClient
from novapolicy.providers.queued import QueuedPolicyClient
from novapolicy.types import (
    ActionChunk,
    ActionChunkConfig,
    ActionMode,
    ContinuousExecution,
    EmergencyStopError,
    ExecutionMode,
    JoggingMode,
    JoggingNotSupportedError,
    MotionError,
    SequentialExecution,
    StopCondition,
    StopContext,
)

if TYPE_CHECKING:
    from novapolicy.providers.leapp import LeappPolicyClient
    from novapolicy.providers.lerobot import LeRobotPolicyClient


def __getattr__(name: str) -> object:
    """Load backend-specific clients only when requested."""
    if name == "LeRobotPolicyClient":
        try:
            return importlib.import_module("novapolicy.providers.lerobot").LeRobotPolicyClient
        except ModuleNotFoundError as exc:
            # pip cannot resolve this extra: LeRobot caps Pillow below the version the core needs.
            msg = (
                "LeRobotPolicyClient requires the LeRobot policy extra. Install it with uv: add "
                '`override-dependencies = ["pillow>=13.0.0"]` under `[tool.uv]` in your '
                "pyproject.toml, then run `uv add 'wandelbots-nova[novapolicy-lerobot]'` "
                "(novapolicy/providers/lerobot/README.md)."
            )
            raise ModuleNotFoundError(msg) from exc
    if name == "LeappPolicyClient":
        try:
            return importlib.import_module("novapolicy.providers.leapp").LeappPolicyClient
        except ModuleNotFoundError as exc:
            msg = (
                "LeappPolicyClient requires the LEAPP policy extra. "
                "Install with `python -m pip install 'wandelbots-nova[novapolicy-leapp]'`."
            )
            raise ModuleNotFoundError(msg) from exc
    raise AttributeError(name)


__all__ = [
    "Action",
    "ActionChunk",
    "ActionChunkConfig",
    "ActionMode",
    "BoolMapping",
    "Bridge",
    "CallbackPolicyClient",
    "CameraSource",
    "CartesianServo",
    "Clamp",
    "ContinuousExecution",
    "DropLate",
    "EaseIn",
    "EmergencyStopError",
    "EndpointRamp",
    "ExecutionMode",
    "ExecutionResult",
    "ExecutorStatus",
    "Gr00tPolicyClient",
    "HoldPadding",
    "JoggingNotSupportedError",
    "JointClamp",
    "JointJogger",
    "LeRobotPolicyClient",
    "LeappPolicyClient",
    "Mapping",
    "MotionError",
    "Observation",
    "OmniverseScene",
    "OpDirection",
    "OrientationType",
    "Phase",
    "PolicyClient",
    "PolicyExecutor",
    "PolicySchema",
    "PoseSource",
    "QueuedPolicyClient",
    "Rad2Deg",
    "Scale",
    "SequentialExecution",
    "ServoHorizon",
    "Smoothing",
    "SpringServo",
    "StopCondition",
    "StopContext",
    "TcpJogger",
    "Timestamps",
    "ValueOp",
    "WebRTCCameras",
    "default_pipeline",
    "jog_joints",
    "jog_tcp",
    "resolve_actions",
    "resolve_control_freq",
]
