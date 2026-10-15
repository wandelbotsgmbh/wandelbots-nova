import asyncio
import logging
from functools import partial
from typing import AsyncGenerator, cast

import numpy as np

from nova import api
from nova.actions import Action, CombinedActions, MovementController, MovementControllerContext
from nova.actions.io import WriteAction
from nova.actions.mock import WaitAction
from nova.actions.motions import (
    CartesianPTP,
    Circular,
    CollisionFreeMotion,
    Linear,
    _direction_constraint,
)
from nova.actions.path_trigger_resolver import (
    has_distance_triggers,
    has_path_triggers,
    resolve_set_outputs,
)
from nova.cell.io_condition import IOConditionWatcher
from nova.config import ENABLE_TRAJECTORY_TUNING
from nova.core.gateway import ApiGateway
from nova.datasets import Dataset
from nova.exceptions import LoadPlanFailed, NoInverseKinematicsSolutionFound, PlanTrajectoryFailed
from nova.types import Pose, RobotState
from nova.types.state import MotionState, motion_group_state_to_motion_state
from nova.utils.collision_setup import (
    get_safety_collision_setup_from_motion_group_description,
    validate_collision_setups,
)
from nova.utils.joint_position import shift_joint_position_close_to_reference
from nova.utils.joint_trajectory import as_one_motion, combine_trajectories
from nova.utils.motion_group_setup import (
    clamp_limit_set_to_max,
    get_joint_position_limits_from_motion_group_setup,
    motion_group_setup_from_motion_group_description,
    update_motion_group_setup_with_motion_settings,
)

from .movement_controller import move_forward
from .routine_execution import routine_to_actions
from .robot_cell import AbstractRobot
from .tuner import TrajectoryTuner

MAX_JOINT_VELOCITY_PREPARE_MOVE = 0.2
START_LOCATION_OF_MOTION = 0.0


logger = logging.getLogger(__name__)

# Sentinel: the joint types were not read yet (``None`` means "read, unknown").
_UNKNOWN = object()


# TODO: when collision scene is different in different motions
#  , we should plan them separately
def split_actions_into_batches(actions: list[Action]) -> list[list[Action]]:
    """
    Splits the list of actions into batches of actions, collision free motions and waits.
    Actions are sent to plan_trajectory API and collision free motions are sent to plan_collision_free_ptp API.
    Waits generate a trajectory with the same start and end position.

    Write actions are left out: they carry no joint samples, and their IO overlay is derived
    from the full action list at execute time (see ``located_writes``). Batching them would
    leave a write next to a collision free motion or a wait alone in a batch with no motion.
    """
    batches: list[list[Action]] = []
    for action in actions:
        if isinstance(action, WriteAction):
            continue
        if (
            # Start a new batch if:
            not batches  # first action no batches yet
            or isinstance(action, CollisionFreeMotion)
            or isinstance(batches[-1][-1], CollisionFreeMotion)
            or isinstance(action, WaitAction)
            or isinstance(batches[-1][-1], WaitAction)
        ):
            batches.append([action])
        else:
            batches[-1].append(action)
    return batches


def _warn_on_writes_after_waits(actions: list[Action]) -> None:
    """Warn about writes that follow a wait: IO is anchored to path locations, and a wait does
    not advance the location, so such a write is set when the wait starts, not when it ends."""
    last_non_write: Action | None = None
    for action in actions:
        if not isinstance(action, WriteAction):
            last_non_write = action
        elif action.at is None and isinstance(last_non_write, WaitAction):
            logger.warning(
                "io_write(%r) follows a wait(): it is set when the wait starts, not when it ends. "
                "Waits do not advance the path location that IO writes are anchored to.",
                action.key,
            )


def _find_and_sort_best_joint_solutions(
    start_joint_positions: tuple[float, ...],
    solutions: list[tuple[float, ...]],
    joint_limits: list[api.models.JointLimits] | None,
) -> list[tuple[float, ...]]:
    """Finds the best joint solutions by moving the solutions close to the start joint positions."""
    np_solutions = [np.array(solution) for solution in solutions]
    np_start_joint_positions = np.array(start_joint_positions)
    moved_solutions = [
        shift_joint_position_close_to_reference(
            joint_position=target_joints,
            reference_position=np_start_joint_positions,
            joint_limits=joint_limits,
        )
        for target_joints in np_solutions
    ]

    np_sorted_solutions = np.array(
        sorted(
            moved_solutions,
            key=lambda x: float(np.linalg.norm(np.array(x) - start_joint_positions, 1)),
        )
    )
    return [tuple(solution) for solution in np_sorted_solutions]


def _with_collision_setup(
    motion_group_setup: api.models.MotionGroupSetup,
    key: str,
    collision_setup: api.models.CollisionSetup | None,
) -> api.models.MotionGroupSetup:
    """Return a copy of the setup with ``collision_setup`` registered under ``key``.

    The input setup is deep-copied so the caller's instance is not mutated. The copy is
    intentionally a deep copy even though collision scenes can be large, because we must not
    create a side effect on the provided motion group setup.
    """
    motion_group_setup = motion_group_setup.model_copy(deep=True)
    if motion_group_setup.collision_setups is None:
        motion_group_setup.collision_setups = {}
    if collision_setup is not None:
        motion_group_setup.collision_setups[key] = collision_setup
    return motion_group_setup


class MotionGroup(AbstractRobot):
    """Manages motion planning and execution within a specified motion group."""

    def __init__(
        self,
        api_client: ApiGateway,
        cell: str,
        controller_id: str,
        motion_group_id: str,
        nats_client=None,
    ):
        """
        Initializes a new MotionGroup instance.

        Args:
            api_client (ApiGateway): The API gateway through which motion commands are sent.
            cell (str): The name or identifier of the robotic cell.
            motion_group_id (str): The identifier of the motion group.
            nats_client: Connected NATS client, used to observe bus-IO pause conditions
                (falls back to the current program context's client when omitted).
        """
        self._api_client = api_client
        self._cell = cell
        self._controller_id = controller_id
        self._motion_group_id = motion_group_id
        self._nats_client = nats_client
        self._current_motion: str | None = None
        self._prismatic_joints_cache: object = _UNKNOWN
        super().__init__(id=motion_group_id)

    @property
    def id(self) -> str:
        """The unique identifier for this motion group in the shape "motion_group_id@controller_id" e.g. "0@ur10e".

        Returns:
            str: The unique identifier for this motion group.
        """
        return self._motion_group_id

    @property
    def current_motion(self) -> str | None:
        return self._current_motion

    def _supports_direct_non_motion_actions(self, actions: list[Action]) -> bool:
        return len(actions) > 0 and all(
            isinstance(action, (WaitAction, WriteAction)) for action in actions
        )

    async def _execute_direct_non_motion_actions(self, actions: list[Action]) -> None:
        for action in actions:
            if isinstance(action, WaitAction):
                await asyncio.sleep(action.wait_for_in_seconds)
                continue

            if not isinstance(action, WriteAction):
                raise ValueError(f"Unsupported non-motion action type: {type(action).__name__}")

            if action.at is not None:
                # Without a motion there is no path to anchor the trigger to; the
                # write fires immediately in list order (the "no motion" collapse).
                logger.warning(
                    "Path trigger %r on io_write(%r) is ignored: the action list contains no "
                    "motion, so the write fires immediately.",
                    action.at,
                    action.key,
                )

            if action.origin == api.models.IOOrigin.BUS_IO:
                await self._api_client.bus_ios_api.set_bus_io_values(
                    cell=self._cell, io_value=[action.to_api_model()]
                )
            else:
                await self._api_client.controller_ios_api.set_output_values(
                    cell=self._cell,
                    controller=self._controller_id,
                    io_value=[action.to_api_model()],
                )

    async def _prismatic_joints(self) -> tuple[bool, ...] | None:
        """Per joint, whether it is prismatic — from the DH parameters, read once.

        ``None`` when the description has no DH parameters or cannot be read: the
        standstill estimator then leaves measured joints out rather than compare
        them in the wrong unit.
        """
        if self._prismatic_joints_cache is _UNKNOWN:
            try:
                description = await self._fetch_motion_group_description()
                dh_parameters = description.dh_parameters
                self._prismatic_joints_cache = (
                    tuple(
                        parameter.type == api.models.JointTypeEnum.PRISMATIC_JOINT
                        for parameter in dh_parameters
                    )
                    if dh_parameters
                    else None
                )
            except Exception as error:  # noqa: BLE001 — an optimisation input, never fatal
                logger.debug(f"Joint types of {self.id} unavailable: {error!r}")
                self._prismatic_joints_cache = None
        return cast(tuple[bool, ...] | None, self._prismatic_joints_cache)

    # TODO: does this needs to be cached?
    async def _fetch_motion_group_description(self) -> api.models.MotionGroupDescription:
        return await self._api_client.motion_group_api.get_motion_group_description(
            cell=self._cell, controller=self._controller_id, motion_group=self.id
        )

    async def get_description(self) -> api.models.MotionGroupDescription:
        """Get the motion group description.

        Returns:
            api.models.MotionGroupDescription: The motion group description.
        """
        return await self._fetch_motion_group_description()

    async def get_model(self) -> str:
        """Get the motion group model.

        Returns:
            api.models.MotionGroupModel: The motion group model.
        """
        motion_group_description = await self._fetch_motion_group_description()
        return motion_group_description.motion_group_model

    async def get_setup(
        self,
        tcp_name: str | None = None,
        payload_override: str | api.models.Payload | None = None,
        external_tool_coordinate_system_name: str | None = None,
    ) -> api.models.MotionGroupSetup:
        """Get the motion group setup.

        The returned setup carries a single payload that the planner uses for dynamics
        (torque limits, acceleration scaling, ...). The payload is resolved using the
        following precedence (first match wins):

        1. If the caller passes ``payload_override`` explicitly, it is used. A string
           is looked up in ``description.payloads`` (raises ``KeyError`` if unknown);
           a ``Payload`` instance is used as-is (this also allows passing ad-hoc
           payloads that are not registered on the controller).

           .. warning:: Only use this if you have ensured the physical controller is
              configured with the same payload. In most cases the automatic resolution
              (rules 2-4) is correct and should be preferred.

        2. **Convention:** if ``tcp_name`` is provided AND ``description.payloads``
           contains an entry whose key equals ``tcp_name``, that payload is used. A
           payload registered under the same name as a TCP is implicitly considered
           the payload for that tool. Document/register payloads accordingly to take
           advantage of this default.
        3. Otherwise the active payload selected on the controller
           (``MotionGroupState.payload``) is looked up in ``description.payloads``.
        4. Otherwise, if exactly one payload is registered, it is used.
        5. Otherwise no payload is set.

        Args:
            tcp_name: The TCP to get the setup for. Also feeds into payload
                resolution rule 2.
            payload_override: Explicit payload override. A string resolves a
                registered payload by name; a ``Payload`` instance is used directly.
                Only use this when you are certain the physical controller is
                configured with the same payload.

        Returns:
            api.models.MotionGroupSetup: The motion group setup.

        Raises:
            KeyError: If ``payload_override`` is a string that is not present in
                ``description.payloads``.
        """
        motion_group_description = await self._fetch_motion_group_description()
        resolved_external_tool_coordinate_system = (
            (await self._resolve_coordinate_system(external_tool_coordinate_system_name))
            if external_tool_coordinate_system_name is not None
            else None
        )

        resolved_payload = await self._resolve_payload(
            payload_override=payload_override,
            tcp_name=tcp_name,
            motion_group_description=motion_group_description,
        )

        return motion_group_setup_from_motion_group_description(
            motion_group_description=motion_group_description,
            tcp_name=tcp_name,
            payload=resolved_payload,
            external_tool_coordinate_system=resolved_external_tool_coordinate_system,
        )

    @staticmethod
    def _log_payload_override(name: str) -> None:
        logger.info(
            "Using explicit payload override '%s' for planning. "
            "Ensure the physical controller is configured with the same payload.",
            name,
        )

    async def _resolve_coordinate_system(self, coordinate_system_name: str) -> api.models.Pose:
        coordinate_system = await self._api_client.controller_api.get_coordinate_system(
            cell=self._cell,
            controller=self._controller_id,
            coordinate_system=coordinate_system_name,
            orientation_type=api.models.OrientationType.ROTATION_VECTOR,
        )

        return api.models.Pose(
            position=coordinate_system.position,
            orientation=(
                coordinate_system.orientation[0],
                coordinate_system.orientation[1],
                coordinate_system.orientation[2],
            )
            if coordinate_system.orientation is not None
            else None,
        )

    async def _resolve_payload(
        self,
        payload_override: str | api.models.Payload | None,
        tcp_name: str | None,
        motion_group_description: api.models.MotionGroupDescription,
    ) -> api.models.Payload | None:
        """Resolve a payload using the precedence documented in :meth:`get_setup`."""
        payloads = motion_group_description.payloads or {}

        # Rule 1: explicit caller arg
        if isinstance(payload_override, api.models.Payload):
            self._log_payload_override(payload_override.name)
            return payload_override
        if isinstance(payload_override, str):
            self._log_payload_override(payload_override)
            return payloads[payload_override]

        # Rule 2: TCP-name convention
        if tcp_name is not None and tcp_name in payloads:
            return payloads[tcp_name]

        # Rule 3: active payload from controller state
        try:
            state = await self._fetch_state()
        except Exception as e:
            logger.debug(f"Could not fetch motion group state for payload resolution: {e}")
            state = None
        active_id = state.payload if state is not None else None
        if active_id is not None and active_id in payloads:
            return payloads[active_id]

        # Rule 4: single registered payload
        if len(payloads) == 1:
            return next(iter(payloads.values()))

        # Rule 5: nothing
        return None

    async def payloads(self) -> dict[str, api.models.Payload]:
        """Return the payloads registered on the controller for this motion group.

        Maps payload id to its full :class:`api.models.Payload` configuration.
        """
        motion_group_description = await self._fetch_motion_group_description()
        return dict(motion_group_description.payloads or {})

    async def payload_names(self) -> list[str]:
        """Return the ids of the payloads registered for this motion group."""
        return list((await self.payloads()).keys())

    async def active_payload_name(self) -> str | None:
        """Return the id of the payload currently selected on the controller, if any."""
        return (await self._fetch_state()).payload

    async def active_payload(self) -> api.models.Payload | None:
        """Return the :class:`api.models.Payload` currently selected on the controller."""
        active = await self.active_payload_name()
        if active is None:
            return None
        return (await self.payloads()).get(active)

    async def get_mounting(self) -> Pose | None:
        """Get the mounting of the motion group.

        Returns:
            Pose | None: The mounting of the motion group. None if not available.
        """
        motion_group_description = await self._fetch_motion_group_description()
        return (
            Pose(motion_group_description.mounting)
            if motion_group_description.mounting is not None
            else None
        )

    async def get_safety_collision_setup(self, tcp: str) -> api.models.CollisionSetup:
        """Get the safety collision setup of the motion group.

        Returns:
            api.models.CollisionSetup: The safety collision setup of the motion group.
        """
        motion_group_description = await self._fetch_motion_group_description()
        return get_safety_collision_setup_from_motion_group_description(
            motion_group_description=motion_group_description, tcp_name=tcp
        )

    async def get_default_collision_link_chain(self) -> api.models.LinkChain:
        description = await self._fetch_motion_group_description()
        collision_model = (
            await self._api_client.motion_group_models_api.get_motion_group_collision_model(
                motion_group_model=description.motion_group_model
            )
        )

        return list(collision_model)

    # TODO: check the response type, it is not easy to use
    # API returns list of list of list of float ( 3 inner lists )
    async def _inverse_kinematics(
        self,
        poses: list[Pose],
        tcp: str,
        motion_group_setup: api.models.MotionGroupSetup | None = None,
        external_tool_coordinate_system: str | None = None,
    ) -> list[list[tuple[float, ...]]]:
        """Do inverse kinematics for the given poses for the motion group.

        This API will return all found solutions for each requested pose in a list.
        This list can contain multiple joint positions for each pose or be empty if no solution is found.


        Args:
            poses (list[Pose]): The target poses for which to calculate joint positions.
            tcp (str): The TCP to use for the calculations.
            collision_setup (api.models.CollisionSetup | None): Collision setup to use for the inverse kinematics calculation.
                When provided, the calculation will avoid configurations that lead to collisions.
                If link_chain or tool are not specified in the collision setup, they will be automatically populated
                from the motion group's default collision setup to ensure robot and tool geometry are included.
                Check `nova.utils.motion_group_setup.motion_group_setup_from_motion_group_description` for default collision setups used for the inverse kinematics calculation.

        Returns:
            list[list[tuple[float, ...]]]: All found joint position solutions for each pose. The outer list corresponds to each pose,
                                            and the inner list contains each valid joint configuration solution found for that pose.
        """
        motion_group_setup = motion_group_setup or await self.get_setup(tcp)

        tcp_offset = await self.tcp_offset(tcp)
        motion_group_model = await self.get_model()
        mounting = await self.get_mounting()
        resolved_external_tool_coordinate_system = (
            await self._resolve_coordinate_system(external_tool_coordinate_system)
            if external_tool_coordinate_system is not None
            else None
        )

        joint_position_limits = get_joint_position_limits_from_motion_group_setup(
            motion_group_setup
        )

        response = await self._api_client.kinematics_api.inverse_kinematics(
            cell=self._cell,
            inverse_kinematics_request=api.models.InverseKinematicsRequest(
                motion_group_model=motion_group_model,
                tcp_poses=[pose.to_api_model() for pose in poses],
                tcp_offset=tcp_offset.to_api_model(),
                mounting=mounting.to_api_model() if mounting is not None else None,
                joint_position_limits=joint_position_limits,
                collision_setups=motion_group_setup.collision_setups,
                external_tool_coordinate_system=resolved_external_tool_coordinate_system,
            ),
        )
        return response.joints  # ty: ignore[invalid-return-type]

    async def forward_kinematics(
        self,
        joints: list[tuple[float, ...]],
        tcp: str | None,
        external_tool_coordinate_system: str | None = None,
    ) -> list[Pose]:
        """Get the forward kinematics of the motion group.

        Args:
            joints: The joint configurations to compute poses for.
            tcp: The TCP to apply. If None, no TCP offset is applied and the returned
                poses are the flange poses.
            external_tool_coordinate_system: Name of the controller coordinate system of an
                external (stationary) tool. If None, no external tool is applied.

        Returns:
            list[Pose]: The forward kinematics of the motion group. Empty list if not available.
        """
        if len(joints) == 0:
            raise ValueError("Provide at least one joint configuration")

        joint_positions = [list(joint_config) for joint_config in joints]

        tcp_offset = (await self.tcp_offset(tcp)).to_api_model() if tcp is not None else None
        motion_group_model = await self.get_model()
        mounting = await self.get_mounting()

        resolved_external_tool_coordinate_system = (
            await self._resolve_coordinate_system(external_tool_coordinate_system)
            if external_tool_coordinate_system is not None
            else None
        )

        response = await self._api_client.kinematics_api.forward_kinematics(
            cell=self._cell,
            forward_kinematics_request=api.models.ForwardKinematicsRequest(
                motion_group_model=motion_group_model,
                joint_positions=joint_positions,
                tcp_offset=tcp_offset,
                mounting=mounting.to_api_model() if mounting is not None else None,
                external_tool_coordinate_system=resolved_external_tool_coordinate_system,
            ),
        )

        if len(response.tcp_poses) == 0:
            raise ValueError("No TCP poses returned from forward kinematics")

        return [Pose(tcp_pose) for tcp_pose in response.tcp_poses]

    async def get_kinematic_configuration(
        self, joints: list[tuple[float, ...]]
    ) -> list[api.models.KinematicConfiguration]:
        """Get the kinematic configuration for each joint configuration.

        Only supported for 6-DOF robots with spherical or offset wrist. Raises an API
        error (422) for unsupported motion groups.

        Args:
            joints: The joint configurations to compute kinematic configurations for.

        Returns:
            list[KinematicConfiguration]: One entry per input joint configuration.
        """
        if len(joints) == 0:
            raise ValueError("Provide at least one joint configuration")

        joint_positions = [list(j) for j in joints]
        motion_group_model = await self.get_model()

        response = await self._api_client.kinematics_api.get_kinematic_configuration(
            cell=self._cell,
            get_kinematic_configuration_request=api.models.GetKinematicConfigurationRequest(
                motion_group_model=motion_group_model, joint_positions=joint_positions
            ),
        )

        return response.kinematic_configurations

    async def project_joint_position_direction_constraint(
        self,
        joints: list[tuple[float, ...]],
        constraint: api.models.DirectionConstraint,
        tcp: str,
        motion_group_setup: api.models.MotionGroupSetup | None = None,
    ) -> list[tuple[float, ...] | None]:
        """Project joint positions to satisfy a direction constraint.

        This wraps the ``project_joint_position_direction_constraint`` kinematics endpoint.
        If a projected joint position violates collision or joint-position limits, the
        corresponding entry in the returned list is ``None``.
        """
        motion_group_setup = motion_group_setup or await self.get_setup(tcp)

        tcp_offset = await self.tcp_offset(tcp)
        motion_group_model = await self.get_model()
        mounting = await self.get_mounting()

        joint_position_limits = get_joint_position_limits_from_motion_group_setup(
            motion_group_setup
        )

        response = await self._api_client.kinematics_api.project_joint_position_direction_constraint(
            cell=self._cell,
            project_joint_position_direction_constraint_request=api.models.ProjectJointPositionDirectionConstraintRequest(
                motion_group_model=motion_group_model,
                joint_positions=[list(joint_config) for joint_config in joints],
                constraint=constraint,
                tcp_offset=tcp_offset.to_api_model(),
                mounting=mounting.to_api_model() if mounting is not None else None,
                joint_position_limits=joint_position_limits,
                collision_setups=motion_group_setup.collision_setups,
            ),
        )

        return [
            tuple(joint_position) if joint_position is not None else None
            for joint_position in response.projected_joint_positions
        ]

    async def open(self):
        # TODO if there is no explicit motion group activation, what should we do here?
        # maybe we set the mode to control mode? But this is not needed (implicitly done by the trajectory execution)
        return self

    async def close(self):
        # RPS-1174: when a motion group is deactivated, RAE closes all open connections
        #           this behaviour is not desired in some cases,
        #           so for now we will not deactivate for the user
        pass

    # TODO: should we remove this until we fix it?
    async def stop(self):
        """Stop the motion group.

        Raises:
            ValueError: If no motion to stop.
        """
        logger.debug(f"Stopping motion of {self}...")
        try:
            if self._current_motion is None:
                raise ValueError("No motion to stop")
            # FIXME: `motion_api` does not exist on ApiGateway in the v2 API, so this
            # call raises AttributeError if reached. Tracked by the TODO above.
            await self._api_client.motion_api.stop_execution(  # ty: ignore[unresolved-attribute]
                cell=self._cell, motion=self._current_motion
            )
            logger.debug(f"Motion {self.current_motion} stopped.")
        except ValueError as e:
            logger.debug(f"No motion to stop for {self}: {e}")

    async def get_state(self, tcp: str | None = None) -> RobotState:
        """
        Returns the motion group state.
        Args:
            tcp (str | None): The reference TCP for the cartesian pose part of the robot state. Defaults to None.
                                        If None, the current active/selected TCP of the motion group is used.
        """
        motion_group_state = await self._fetch_state()
        if tcp is None or tcp == motion_group_state.tcp:
            tcp = motion_group_state.tcp
            pose = Pose(motion_group_state.tcp_pose)
        else:
            tcps = await self.tcps()
            tcp_offset = Pose(position=tcps[tcp].position, orientation=tcps[tcp].orientation)
            pose = Pose(motion_group_state.flange_pose) @ tcp_offset

        measured_joints = tuple(motion_group_state.joint_position)
        commanded_joints = (
            None
            if motion_group_state.execute is None
            else tuple(motion_group_state.execute.joint_position)
        )

        return RobotState(
            pose=pose, tcp=tcp, joints=measured_joints, commanded_joints=commanded_joints
        )

    async def stream_state(
        self, response_rate_msecs: int | None = None
    ) -> AsyncGenerator[api.models.MotionGroupState, None]:
        """
        Streams the motion group state continuously.

        This method provides a real-time stream of robot state information including
        joint positions and TCP pose data for the motion group.

        All consumers of one motion group share a single underlying websocket per
        gateway; this call only subscribes to it. The websocket is opened at the
        rate of its first subscriber: a later subscriber asking for a slower rate
        is downsampled client-side, one asking for a faster rate receives the
        socket's (slower) rate and a warning is logged.

        Args:
            response_rate_msecs (int | None): The rate at which state updates are streamed
                                             in milliseconds. Defaults to None, which streams
                                             at the controller's own step rate — the fastest
                                             the server emits.
        """
        subscription = self._state_stream().subscribe(response_rate_msecs)
        try:
            async for state in subscription:
                yield state
        finally:
            await subscription.aclose()

    def _state_stream(self):
        """The shared state stream of this motion group on its gateway."""
        return self._api_client.motion_group_state_stream(
            cell=self._cell, controller_id=self._controller_id, motion_group_id=self.id
        )

    def _resolve_state_stream_rate(self, explicit_rate_msecs: int | None) -> int | None:
        """Resolution: explicit parameter, then NovaConfig, then None (controller step rate)."""
        if explicit_rate_msecs is not None:
            return explicit_rate_msecs
        config = getattr(self._api_client, "config", None)
        return config.motion_group_state_rate_msecs if config is not None else None

    async def joints(self) -> tuple[float, ...]:
        """Returns the current joint positions of the motion group."""
        current_state = await self.get_state()

        return current_state.commanded_joints or current_state.joints

    async def tcp_pose(self, tcp: str | None = None) -> Pose:
        """
        Returns the current TCP pose of the motion group.
        Args:
            tcp (str | None): The reference TCP for the returned pose. Defaults to None.
                                If None, the current active/selected TCP of the motion group is used.
        """
        return (await self.get_state(tcp=tcp)).pose

    @staticmethod
    def _tcps_as_dict(
        tcps: dict[str, api.models.RobotTcp] | list[api.models.RobotTcp],
    ) -> dict[str, api.models.RobotTcp]:
        if isinstance(tcps, dict):
            return tcps
        return {tcp.id: tcp for tcp in tcps}

    async def tcp_offset(self, tcp: str) -> Pose:
        motion_group_description = await self._fetch_motion_group_description()
        tcps = motion_group_description.tcps
        if tcps is None:
            raise ValueError("No TCPs found in motion group description")
        return Pose(tcps[tcp].pose)

    async def tcps(self) -> dict[str, api.models.RobotTcp]:
        motion_group_description = await self._fetch_motion_group_description()
        tcps = motion_group_description.tcps
        if tcps is None:
            return {}
        return {
            tcp: api.models.RobotTcp(
                id=tcp,
                name=tcp_offset.name,
                position=tcp_offset.pose.position,
                # TODO: what is the correct rotation type here then?
                orientation=list(tcp_offset.pose.orientation)
                if tcp_offset.pose.orientation is not None
                else None,
            )
            for tcp, tcp_offset in tcps.items()
            if tcp_offset.pose.position is not None
        }

    # TODO names?, ids?, both?, whatever? (probably ids atm)
    async def tcp_names(self) -> list[str]:
        tcps = await self.tcps()
        return list(tcps.keys())

    async def active_tcp_name(self) -> str | None:
        return (await self._fetch_state()).tcp

    async def active_tcp(self) -> api.models.RobotTcp | None:
        active_tcp_name = await self.active_tcp_name()
        if active_tcp_name is None:
            return None
        tcps = await self.tcps()
        return tcps.get(active_tcp_name)

    async def ensure_virtual_tcp(
        self, tcp: api.models.RobotTcp, timeout: int = 12
    ) -> api.models.RobotTcp:
        """
        Ensure that a virtual TCP with the expected configuration exists on this motion group.
        If it doesn't exist, it will be created. If it exists but has different configuration,
        it will be updated by recreating it.

        Args:
            tcp (models.RobotTcp): The expected TCP configuration

        Returns:
            models.RobotTcp: The TCP configuration
        """
        existing_tcps = self._tcps_as_dict(await self.tcps())

        existing_tcp = existing_tcps.get(tcp.id)
        if (
            existing_tcp
            and existing_tcp.position == tcp.position
            and existing_tcp.orientation == tcp.orientation
            and existing_tcp.orientation_type == tcp.orientation_type
        ):
            # if existing_tcp and existing_tcp.pose == Pose(tcp.orientation, tcp.position):
            return existing_tcp

        await self._api_client.virtual_controller_api.add_virtual_controller_tcp(
            cell=self._cell,
            controller=self._controller_id,
            motion_group=self._motion_group_id,
            tcp=tcp.id,
            robot_tcp_data=api.models.RobotTcpData(
                name=tcp.name,
                position=tcp.position,
                orientation=tcp.orientation,
                orientation_type=tcp.orientation_type,
            ),
        )

        # TODO: this is a workaround to wait for the TCP to be created (restart of the virtual controller?)
        t = timeout
        while t > 0:
            try:
                tcps = self._tcps_as_dict(await self.tcps())
                return tcps[tcp.id]
            except KeyError:
                await asyncio.sleep(1)
                t -= 1

        raise TimeoutError(f"Failed to create TCP '{tcp.id}' within {timeout} seconds")

    async def _fetch_state(self) -> api.models.MotionGroupState:
        return await self._api_client.motion_group_api.get_current_motion_group_state(
            cell=self._cell, controller=self._controller_id, motion_group=self.id
        )

    async def _load_planned_motion(
        self,
        joint_trajectory: api.models.JointTrajectory,
        tcp: str | None,
        external_tool_coordinate_system: str | None = None,
    ) -> str:
        load_plan_response = await self._api_client.trajectory_caching_api.add_trajectory(
            cell=self._cell,
            controller=self._controller_id,
            add_trajectory_request=api.models.AddTrajectoryRequest(
                motion_group=self.id,
                trajectory=joint_trajectory,
                tcp=tcp,
                external_tool_coordinate_system=external_tool_coordinate_system,
            ),
        )

        if load_plan_response.error is not None:
            raise LoadPlanFailed(load_plan_response.error)

        if load_plan_response.trajectory is None:
            raise ValueError("Trajectory is None")

        return load_plan_response.trajectory

    async def _plan_with_collision_check(
        self,
        actions: list[Action],
        tcp: str | None,
        motion_group_setup: api.models.MotionGroupSetup,
        start_joint_position: tuple[float, ...],
        singularity_handling: api.models.SingularityHandling | None = None,
    ) -> api.models.JointTrajectory:
        """
        This method plans a trajectory and checks for collisions.
        The collision check only happens if the actions have collision scene data.

        You must provide the exact same collision data into all the actions.
        Because the underlying API supports collision checks for the whole trajectory only.

        Raises:
            InconsistentCollisionScenes: If the collision scene data is not consistent across all actions

            Your actions should follow below rules to be considered consistent:
            1- They all should have the same collision scene data
            2- They all should have no collision data

            PlanTrajectoryFailed: If the trajectory planning failed including the collision check

        For more information about this API, please refer to the plan_trajectory in the API documentation.

        Args:
            actions: list of actions to plan, current supported actions are Motion and WriteActions
                     WriteAction you specify on your path is handled in a performant way.
                     Please check execute_trajectory.motion_command.set_io for more information.
            tcp:     The tool to use
            start_joint_position: The starting joint position, if none provided, current position of the robot is used
            motion_group_setup: The motion group setup

        Returns: planned joint trajectory

        """
        # PREPARE THE REQUEST
        collision_setups = validate_collision_setups(actions)
        first_collision_setup = collision_setups[0] if len(collision_setups) > 0 else None

        # global_limits stays at the controller maximum here; the user MotionSettings are sent as
        # a per-segment limits_override inside each motion command (see
        # CombinedActions.to_motion_command). This is possible because PlanTrajectoryRequest carries
        # a list of MotionCommands, each with its own LimitsOverride field. The collision-free path
        # (_plan_collision_free) cannot do this and folds the limits into global_limits instead --
        # see the note there for why the two paths necessarily differ.
        motion_group_setup = _with_collision_setup(
            motion_group_setup, "collision-check", first_collision_setup
        )

        motion_commands = CombinedActions(items=tuple(actions)).to_motion_command()  # ty: ignore[invalid-argument-type]

        # Plan the trajectory
        plan_trajectory_response = await self._api_client.trajectory_planning_api.plan_trajectory(
            cell=self._cell,
            plan_trajectory_request=api.models.PlanTrajectoryRequest(
                motion_group_setup=motion_group_setup,
                start_joint_position=list(start_joint_position),
                motion_commands=motion_commands,
                singularity_handling=singularity_handling or api.models.SingularityHandling.NONE,
            ),
        )

        # If the plan trajectory failed, raise an exception
        if isinstance(plan_trajectory_response.response, api.models.PlanTrajectoryFailedResponse):
            # TODO: handle partially executable path

            raise PlanTrajectoryFailed(
                error=plan_trajectory_response.response, motion_group_id=self.id
            )

        return plan_trajectory_response.response

    async def _plan_collision_free(
        self,
        action: CollisionFreeMotion,
        tcp: str | None,
        motion_group_setup: api.models.MotionGroupSetup,
        start_joint_position: tuple[float, ...] | None = None,
        external_tool_coordinate_system: str | None = None,
    ) -> api.models.JointTrajectory:
        """
        Plan a collision free trajectory to the target pose or joint positions.
        Collision setup can be provided in the action or in the motion group setup.


        Args:
            action: The target pose or joint positions to reach
            tcp:     The tool to use
            start_joint_position: The starting joint position
            motion_group_setup: The motion group setup

        Returns: planned joint trajectory


        """
        if start_joint_position is None:
            raise RuntimeError("start_joint_position must be provided for CollisionFreeMotion")

        motion_group_setup = _with_collision_setup(
            motion_group_setup, "collision-free-motion", action.collision_setup
        )

        best_joint_solutions: list[tuple[float, ...]] = []
        if isinstance(action.target, Pose):
            if tcp is None:
                raise ValueError("TCP is required for collision_free with Pose target")
            solutions = await self._inverse_kinematics(
                poses=[action.target],
                tcp=tcp,
                motion_group_setup=motion_group_setup,
                external_tool_coordinate_system=external_tool_coordinate_system,
            )
            if len(solutions) == 0 or len(solutions[0]) == 0:
                raise NoInverseKinematicsSolutionFound(action.target)

            joint_limits = (
                motion_group_setup.global_limits.joints
                if motion_group_setup.global_limits is not None
                else None
            )
            best_joint_solutions = _find_and_sort_best_joint_solutions(
                start_joint_position, solutions=solutions[0], joint_limits=joint_limits
            )
        elif isinstance(action.target, tuple):
            best_joint_solutions = [action.target]
        else:
            raise ValueError("Invalid target type for CollisionFreeMotion")

        # The collision-checked path keeps global_limits at the controller maximum and sends user
        # limits as a per-segment limits_override. We cannot mirror that here: PlanCollisionFreeRequest
        # has no limits_override field (only motion_group_setup, start_joint_position, target,
        # constraint, algorithm) and no per-segment motion-command list, so folding the user
        # MotionSettings into global_limits is the ONLY mechanism the released API offers. This is
        # API-forced, not a stylistic choice.
        #
        # The two paths are functionally equivalent whenever the user limit <= the controller
        # maximum (the effective ceiling is the user limit either way). If a user limit exceeds the
        # controller maximum, folding would raise global_limits above what the hardware supports, so
        # we clamp the folded limits back to the controller maximum below. This is a temporary
        # workaround until the collision-free planner clamps server-side (see clamp_limit_set_to_max).
        if action.settings is not None:
            # global_limits still holds the controller maximum here (from the setup builder); keep a
            # reference so the folded user limits can be clamped back to it.
            controller_max_limits = motion_group_setup.global_limits
            motion_group_setup = update_motion_group_setup_with_motion_settings(
                motion_group_setup=motion_group_setup, settings=action.settings
            )
            if motion_group_setup.global_limits is not None and controller_max_limits is not None:
                motion_group_setup.global_limits = clamp_limit_set_to_max(
                    motion_group_setup.global_limits, controller_max_limits
                )

        for best_joint_solution in best_joint_solutions:
            try:
                # try to plan the trajectory for the current joint solution
                response = await self._api_client.trajectory_planning_api.plan_collision_free(
                    cell=self._cell,
                    plan_collision_free_request=api.models.PlanCollisionFreeRequest(
                        motion_group_setup=motion_group_setup,
                        start_joint_position=list(start_joint_position),
                        target=list(best_joint_solution),
                        constraint=_direction_constraint(action.constraints)
                        if action.constraints is not None
                        else None,
                        algorithm=action.algorithm,
                    ),
                )

                if isinstance(response.response, api.models.PlanCollisionFreeFailedResponse):
                    raise PlanTrajectoryFailed(error=response.response, motion_group_id=self.id)

                if isinstance(response.response, api.models.JointTrajectory):
                    return as_one_motion(response.response)
            except Exception as e:
                logger.warning(
                    f"Failed to plan collision free trajectory for joint solution {best_joint_solution}: {e}"
                )
                continue

        raise ValueError("No collision free trajectory found")

    async def _plan(
        self,
        actions: list[Action],
        tcp: str | None = None,
        start_joint_position: tuple[float, ...] | None = None,
        motion_group_setup: api.models.MotionGroupSetup | None = None,
        payload_override: str | api.models.Payload | None = None,
        singularity_handling: api.models.SingularityHandling | None = None,
        external_tool_coordinate_system: str | None = None,
    ) -> api.models.JointTrajectory:
        if not actions:
            raise ValueError("No actions provided")

        if tcp is None:
            _requires_tcp = (Linear, CartesianPTP, Circular)
            for action in actions:
                if isinstance(action, _requires_tcp):
                    raise ValueError(
                        "TCP is required for cartesian motion actions (lin, ptp, cir). "
                        "Provide a TCP or use joint-space actions (jnt) instead."
                    )
                if isinstance(action, CollisionFreeMotion) and isinstance(action.target, Pose):
                    raise ValueError(
                        "TCP is required for collision_free motions with a Pose target. "
                        "Provide a TCP or use a joint-space target instead."
                    )

        current_joints = start_joint_position or await self.joints()
        motion_group_setup = await self._resolve_setup_for_plan(
            tcp=tcp,
            motion_group_setup=motion_group_setup,
            payload_override=payload_override,
            external_tool_coordinate_system=external_tool_coordinate_system,
        )

        # TODO: can be done in parallel, would be a big performance boost
        all_trajectories = []
        batches = split_actions_into_batches(actions)
        if not batches:
            raise ValueError(
                "The action list has no motion or wait to plan; it carries only writes."
            )
        _warn_on_writes_after_waits(actions)
        for batch in batches:
            if len(batch) == 0:
                raise ValueError("Empty batch of actions")

            if isinstance(batch[0], CollisionFreeMotion):
                motion: CollisionFreeMotion = batch[0]
                trajectory = await self._plan_collision_free(
                    action=motion,
                    tcp=tcp,
                    start_joint_position=current_joints,
                    motion_group_setup=motion_group_setup,
                    external_tool_coordinate_system=external_tool_coordinate_system,
                )
                all_trajectories.append(trajectory)
                # the last joint position of this trajectory is the starting point for the next one

                current_joints = tuple(trajectory.joint_positions[-1])
            elif isinstance(batch[0], WaitAction):
                trajectory = self._build_wait_trajectory(
                    current_joints, batch[0].wait_for_in_seconds
                )
                all_trajectories.append(trajectory)
                # the last joint position of this trajectory is the starting point for the next one
                current_joints = tuple(trajectory.joint_positions[-1])
            else:
                trajectory = await self._plan_with_collision_check(
                    actions=batch,
                    tcp=tcp,
                    start_joint_position=current_joints,
                    motion_group_setup=motion_group_setup,
                    singularity_handling=singularity_handling,
                )
                all_trajectories.append(trajectory)
                # the last joint position of this trajectory is the starting point for the next one
                current_joints = tuple(trajectory.joint_positions[-1])

        return combine_trajectories(all_trajectories)

    def _check_routine_motion_group(self, routine: api.models.CommandRoutine) -> None:
        if routine.motion_group is not None and routine.motion_group.id != self.id:
            raise ValueError(
                f"Routine '{routine.command_routine}' references motion group "
                f"'{routine.motion_group.id}', not '{self.id}'"
            )

    async def plan_routine(
        self, routine: api.models.CommandRoutine, dataset: Dataset | None = None
    ) -> api.models.JointTrajectory:
        """Plan a CommandRoutine using its own context.

        The routine's TCP, start joint position and motion group setup are used; per-command
        motion settings take precedence over the routine's default motion settings.

        Args:
            routine: The routine to plan.
            dataset: The dataset the routine's pose references point into. Required if the
                routine uses local pose references or poses given in a dataset frame; those are
                resolved to world poses (with their kinematic configuration) before planning.

        Raises:
            UnsupportedRoutineCommand: If the routine contains a command that is not supported yet.
            PoseResolutionError: If a pose cannot be resolved to a world pose.
            ValueError: If the routine references a different motion group.
        """
        self._check_routine_motion_group(routine)
        return await self.plan(
            routine_to_actions(routine, dataset),
            routine.tcp,
            start_joint_position=(
                tuple(routine.start_joint_position) if routine.start_joint_position else None
            ),
            motion_group_setup=routine.motion_group_setup,
        )

    async def execute_routine(
        self,
        routine: api.models.CommandRoutine,
        joint_trajectory: api.models.JointTrajectory,
        dataset: Dataset | None = None,
        *,
        state_stream_rate_msecs: int | None = None,
    ) -> None:
        """Execute a trajectory planned with :meth:`plan_routine` for the same routine and dataset.

        Cancel the task awaiting this call to stop the run.
        """
        self._check_routine_motion_group(routine)
        await self.execute(
            joint_trajectory,
            routine.tcp,
            routine_to_actions(routine, dataset),
            state_stream_rate_msecs=state_stream_rate_msecs,
        )

    async def plan_and_execute_routine(
        self,
        routine: api.models.CommandRoutine,
        dataset: Dataset | None = None,
        *,
        state_stream_rate_msecs: int | None = None,
    ) -> None:
        """Plan and execute a CommandRoutine.

        Everything is translated, resolved and planned before the robot moves. Cancel the task
        awaiting this call to stop the run. See :meth:`plan_routine` for ``dataset``.

        Raises:
            UnsupportedRoutineCommand: If the routine contains a command that is not supported yet.
            PoseResolutionError: If a pose cannot be resolved to a world pose.
            ValueError: If the routine references a different motion group.
        """
        joint_trajectory = await self.plan_routine(routine, dataset)
        await self.execute_routine(
            routine, joint_trajectory, dataset, state_stream_rate_msecs=state_stream_rate_msecs
        )

    async def _resolve_setup_for_plan(
        self,
        tcp: str | None,
        motion_group_setup: api.models.MotionGroupSetup | None,
        payload_override: str | api.models.Payload | None,
        external_tool_coordinate_system: str | None,
    ) -> api.models.MotionGroupSetup:
        """Return the motion group setup to plan with, applying any payload override."""
        if motion_group_setup is None:
            return await self.get_setup(
                tcp_name=tcp,
                payload_override=payload_override,
                external_tool_coordinate_system_name=external_tool_coordinate_system,
            )

        # Do not mutate the caller's setup.
        motion_group_setup = motion_group_setup.model_copy(deep=True)

        if payload_override is not None:
            if isinstance(payload_override, api.models.Payload):
                # Already a concrete Payload — no need to fetch the description.
                self._log_payload_override(payload_override.name)
                motion_group_setup.payload = payload_override
            else:
                description = await self._fetch_motion_group_description()
                motion_group_setup.payload = await self._resolve_payload(
                    payload_override=payload_override,
                    tcp_name=tcp,
                    motion_group_description=description,
                )

        if external_tool_coordinate_system is not None:
            motion_group_setup.external_tool_coordinate_system = (
                await self._resolve_coordinate_system(external_tool_coordinate_system)
            )

        return motion_group_setup

    @staticmethod
    def _build_wait_trajectory(
        current_joints: tuple[float, ...], wait_time: float
    ) -> api.models.JointTrajectory:
        """Build a trajectory that holds ``current_joints`` for ``wait_time`` seconds."""
        # Waits generate a trajectory with the same joint position at each timestep.
        # Use 50ms timesteps from 0 to wait_time.
        timestep = 0.050  # 50ms timestep
        num_steps = max(2, int(wait_time / timestep) + 1)  # Ensure at least 2 points

        joint_positions = [list(current_joints) for _ in range(num_steps)]
        times = [i * timestep for i in range(num_steps)]
        # Ensure the last timestep is exactly the wait duration
        times[-1] = wait_time
        return api.models.JointTrajectory(
            joint_positions=joint_positions, times=times, locations=[0.0 for _ in range(num_steps)]
        )

    async def _resolve_set_outputs(
        self,
        combined_actions: CombinedActions,
        joint_trajectory: api.models.JointTrajectory,
        tcp: str | None,
        external_tool_coordinate_system: str | None = None,
    ) -> list[api.models.SetIO] | None:
        """Resolve path-triggered write actions into the ``set_outputs`` IO overlay.

        Time and distance triggers only become concrete once the trajectory is
        planned. Distance triggers additionally need the per-sample TCP positions,
        computed here via forward kinematics (only when such triggers are present).

        Returns ``None`` when no write action carries a trigger, so the default
        ``CombinedActions.to_set_io()`` overlay applies unchanged.
        """
        if not has_path_triggers(combined_actions):
            return None

        tcp_positions: list[tuple[float, ...]] | None = None
        if has_distance_triggers(combined_actions):
            if tcp is None:
                logger.warning(
                    "Distance-based path triggers require a TCP but none was provided; "
                    "these triggers fall back to their motion boundary."
                )
            else:
                joints = [tuple(sample) for sample in joint_trajectory.joint_positions]
                poses = await self.forward_kinematics(joints, tcp, external_tool_coordinate_system)
                tcp_positions = [pose.position.to_tuple() for pose in poses]

        set_outputs = resolve_set_outputs(
            combined_actions, joint_trajectory.times, joint_trajectory.locations, tcp_positions
        )
        logger.debug(
            "Resolved path triggers to set_outputs locations: %s",
            [entry.location for entry in set_outputs],
        )
        return set_outputs

    # TODO: refactor and simplify code, tests are already there
    async def _execute(
        self,
        joint_trajectory: api.models.JointTrajectory,
        tcp: str | None,
        actions: list[Action],
        movement_controller: MovementController | None,
        start_on_io: api.models.StartOnIO | None = None,
        pause_on_io: api.models.PauseOnIO | None = None,
        *,
        state_stream_rate_msecs: int | None = None,
        resume_on_io_release: bool = False,
        external_tool_coordinate_system: str | None = None,
    ) -> AsyncGenerator[MotionState, None]:
        state_stream_rate = self._resolve_state_stream_rate(state_stream_rate_msecs)
        # This is the entrypoint for the trajectory tuning mode
        if ENABLE_TRAJECTORY_TUNING:
            logger.info("Entering trajectory tuning mode...")
            try:
                async for motion_group_state in self._tune_trajectory(
                    joint_trajectory,
                    tcp,
                    actions,
                    state_stream_rate_msecs=state_stream_rate,
                    external_tool_coordinate_system=external_tool_coordinate_system,
                ):
                    yield motion_group_state_to_motion_state(motion_group_state)
            except (Exception, BaseException) as e:
                logger.error(f"Trajectory tuning failed: {e}")
                raise e
            return

        if movement_controller is None:
            movement_controller = move_forward

        # Load planned trajectory
        trajectory_id = await self._load_planned_motion(
            joint_trajectory=joint_trajectory,
            tcp=tcp,
            external_tool_coordinate_system=external_tool_coordinate_system,
        )

        combined_actions = CombinedActions(items=tuple(actions))  # ty: ignore[invalid-argument-type]
        set_outputs = await self._resolve_set_outputs(
            combined_actions, joint_trajectory, tcp, external_tool_coordinate_system
        )

        # A controller-side IO pause is only resumed by a new start, and only
        # once the condition has cleared; the movement controller needs a way
        # to wait for that, which requires the API/NATS clients this class holds.
        # A bus-IO condition additionally gets a way to notice the bus itself
        # going away: the controller stops evaluating the condition then and
        # would keep moving (measured), so the SDK pauses in its place.
        # With resume_on_io_release=False the condition is a stop condition: no
        # release waiter, so the movement controller ends the execution where
        # the robot stopped.
        wait_for_pause_on_io_release = None
        wait_for_pause_on_io_hold = None
        wait_for_pause_signal_loss = None
        if pause_on_io is not None:
            watcher = IOConditionWatcher(
                self._api_client, self._cell, self._controller_id, nats_client=self._nats_client
            )
            # Fail before the robot moves, not once it is under way.
            watcher.require_observable(pause_on_io)
            if resume_on_io_release:
                wait_for_pause_on_io_release = partial(watcher.wait_until_released, pause_on_io)
                wait_for_pause_on_io_hold = partial(watcher.wait_until, pause_on_io, holds=True)
            if pause_on_io.io_origin == api.models.IOOrigin.BUS_IO:
                wait_for_pause_signal_loss = watcher.wait_until_bus_io_lost

        controller = movement_controller(
            MovementControllerContext(
                combined_actions=combined_actions,
                motion_id=trajectory_id,
                set_outputs=set_outputs,
                start_on_io=start_on_io,
                pause_on_io=pause_on_io,
                wait_for_pause_on_io_release=wait_for_pause_on_io_release,
                wait_for_pause_on_io_hold=wait_for_pause_on_io_hold,
                wait_for_pause_signal_loss=wait_for_pause_signal_loss,
                # The cursor subscribes to the same shared stream this relay
                # reads from: one state websocket per motion group, however many
                # consumers an execution has.
                motion_group_state_stream_gen=lambda: self._state_stream().subscribe(
                    state_stream_rate
                ),
                joint_trajectory=joint_trajectory,
                prismatic_joints=await self._prismatic_joints(),
            )
        )

        # The relay's own subscription. The execution task acloses it when the
        # protocol ends, which ends the iteration below; the TaskGroup exits
        # with all children already finished, so nothing is ever cancelled into
        # a websocket teardown (the socket itself is closed by the shared
        # stream's pump, in its own context).
        subscription = self._state_stream().subscribe(state_stream_rate)

        async def execution():
            try:
                await self._api_client.trajectory_execution_api.execute_trajectory(
                    cell=self._cell,
                    controller=self._controller_id,
                    client_request_generator=controller,  # ty: ignore[invalid-argument-type]
                )
            finally:
                await subscription.aclose()

        async with asyncio.TaskGroup() as tg:
            tg.create_task(execution(), name=f"execute_trajectory-{trajectory_id}-{self.id}")

            async for motion_group_state in subscription:
                if motion_group_state.execute and motion_group_state.execute.details is not None:
                    yield motion_group_state_to_motion_state(motion_group_state)

    async def _tune_trajectory(
        self,
        joint_trajectory: api.models.JointTrajectory,
        tcp: str | None,
        actions: list[Action],
        *,
        state_stream_rate_msecs: int | None = None,
        external_tool_coordinate_system: str | None,
    ) -> AsyncGenerator[api.models.MotionGroupState, None]:
        start_joints = await self.joints()

        async def plan_fn(actions: list[Action]) -> tuple[str, api.models.JointTrajectory]:
            # we fix the start joints here because the tuner might call plan multiple times whilst tuning
            # and the start joints would change to the respective joint positions at the time of planning
            # which is not what we want
            joint_trajectory = await self._plan(
                actions=actions,
                tcp=tcp,
                start_joint_position=start_joints,
                external_tool_coordinate_system=external_tool_coordinate_system,
            )
            load_planned_motion_response = await self._load_planned_motion(
                joint_trajectory, tcp, external_tool_coordinate_system
            )
            return load_planned_motion_response, joint_trajectory

        execute_fn = partial(
            self._api_client.trajectory_execution_api.execute_trajectory,
            cell=self._cell,
            controller=self._controller_id,
        )
        tuner = TrajectoryTuner(plan_fn, execute_fn)
        # The tuner calls the factory zero-arg; binding the resolved rate here
        # keeps that seam untouched (same pattern as the TrajectoryExecutor).
        state_stream_source = (
            partial(self.stream_state, state_stream_rate_msecs)
            if state_stream_rate_msecs is not None
            else self.stream_state
        )
        async for response in tuner.tune(actions, state_stream_source):
            yield response
