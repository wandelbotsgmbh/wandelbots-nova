import asyncio
import logging
from abc import ABC, abstractmethod
from collections import defaultdict
from collections.abc import Sequence
from contextlib import AsyncExitStack, aclosing
from functools import reduce
from typing import (
    AsyncGenerator,
    AsyncIterable,
    Awaitable,
    ClassVar,
    Generic,
    Literal,
    Protocol,
    TypeAlias,
    TypeVar,
    Union,
    final,
    get_origin,
    get_type_hints,
    runtime_checkable,
)

import anyio
import asyncstdlib
import pydantic
from aiostream import stream

from nova import api
from nova.actions import Action, MovementController
from nova.types import MotionState, Pose, RobotState

logger = logging.getLogger(__name__)

ActionsLike: TypeAlias = Action | Sequence[Action]
ActionsOrRoutine: TypeAlias = ActionsLike | api.models.CommandRoutine


def _normalize_actions(actions: ActionsOrRoutine) -> list[Action]:
    """
    Normalize `Action | Sequence[Action]` to `list[Action]`.

    Note: `list` is invariant in typing, so accepting `Sequence[Action]` allows callers
    to pass `list[Motion]` (and other Action subtypes) without casts.
    """
    if isinstance(actions, api.models.CommandRoutine):
        raise ValueError(
            "A CommandRoutine is planned and run with plan() and plan_and_execute() of a "
            "MotionGroup, not through the action-list functions"
        )
    if isinstance(actions, Action):
        return [actions]
    return list(actions)


class RobotCellError(Exception):
    """Base exception for all robot cell specific error"""


class RobotMotionError(RobotCellError):
    """Robot can not move as requested"""


class RobotCellKeyError(KeyError):
    pass


class ConfigurablePeriphery:
    """A device which is configurable"""

    all_classes: ClassVar[dict] = {}

    def __init_subclass__(cls, is_abstract=False):
        super().__init_subclass__()
        if not is_abstract:
            assert (
                hasattr(cls, "Configuration")
                and get_origin(get_type_hints(cls.Configuration)["type"]) is Literal
            ), f"{cls.__name__} has no type literal"
            assert ConfigurablePeriphery.Configuration is not cls.Configuration
            cls.all_classes[cls.Configuration] = cls

    class Configuration(pydantic.BaseModel):
        """Minimum configuration of a configurable periphery

        Args:
            id: A unique id to reference the periphery
        """

        model_config = pydantic.ConfigDict(frozen=True)

        type: str
        id: str

    _configuration: Configuration

    def __init__(self, configuration: Configuration, **kwargs):
        super().__init__(**kwargs)
        self._configuration = configuration

    @property
    def configuration(self):
        return self._configuration

    @property
    def id(self):
        return self.configuration.id


class Device(ABC):
    """A device that takes care of lifetime management"""

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self._is_active = False

    async def open(self) -> None:
        """Allocates the external hardware resource (i.e. establish a connection)"""
        self._is_active = True

    async def close(self):
        """Release the external hardware (i.e. close connection or set mode of external hardware back)"""
        self._is_active = False

    async def restart(self):
        if self._is_active:
            await self.close()
        await self.open()

    @final
    async def __aenter__(self):
        await self.open()
        return self

    @final
    async def __aexit__(self, exc_type, exc_val, exc_tb):
        await self.close()


T = TypeVar("T")


class AsyncCallableDevice(Generic[T], Device):
    """An awaitable external function or service in the robot cell"""

    async def __call__(self, *args, **kwargs) -> Awaitable[T]:
        if not self._is_active:
            raise ValueError("The device is not activated.")
        return await self._call(*args)

    @abstractmethod
    async def _call(self, key, *args) -> Awaitable[T]:
        """The implementation of the call method. AbstractAwaitable guarantees that the device is activated.

        Args:
            key: A key that represents the id of the external function or service that is called
            *args: Parameters of the external callable

        Returns: the returned values of the external called function or service
        """


ValueType = Union[int, str, bool, float, Pose]


@runtime_checkable
class InputDevice(Protocol):
    """A device which supports reading from"""

    async def read(self, key: str) -> ValueType:
        """Read a value given its key"""


@runtime_checkable
class OutputDevice(Protocol):
    """A device which supports writing to"""

    async def write(self, key: str, value: ValueType) -> None:
        """Write a value given its key and the new value"""


@runtime_checkable
class IODevice(InputDevice, OutputDevice, Protocol):
    """A device which supports reading and writing"""


class AbstractDeviceState(Protocol):
    """A state of a device"""

    def __eq__(self, other: "AbstractDeviceState") -> bool:  # ty: ignore[invalid-method-override]
        """Check if the state is equal to another state"""


@runtime_checkable
class StoppableDevice(Protocol):
    """A device that can be stopped"""

    async def stop(self) -> None:
        """Stop the device"""


@runtime_checkable
class StateStreamingDevice(Protocol):
    """A device which supports streaming its state"""

    def stream_state(self, rate_msecs: int) -> AsyncIterable[AbstractDeviceState]:
        """Read a value given its key
        Args:
            rate: The rate at which the state should be streamed
        """


class AbstractRobot(Device):
    """An interface for real and simulated robots"""

    _id: str

    def __init__(self, id: str, **kwargs):
        super().__init__(**kwargs)
        self._id = id

    @property
    def id(self):
        return self._id

    def _supports_direct_non_motion_actions(self, actions: list[Action]) -> bool:
        return False

    async def _execute_direct_non_motion_actions(self, actions: list[Action]) -> None:
        raise NotImplementedError(
            f"{self.__class__.__name__} does not support direct execution of non-motion action lists"
        )

    @abstractmethod
    async def _plan_routine(self, routine: api.models.CommandRoutine) -> api.models.JointTrajectory:
        """Plan a CommandRoutine for this robot, with the routine's own context.

        The routine is already checked: it takes no overrides. The returned trajectory is for
        display. Raise ``NotImplementedError`` if the robot cannot plan routines.
        """

    @abstractmethod
    async def _start_routine(
        self, routine: api.models.CommandRoutine
    ) -> api.models.CommandRoutineRun:
        """Start a CommandRoutine on this robot, which plans and runs it with its own context.

        Returns the run once it is accepted, not when the robot is done. Raise
        ``NotImplementedError`` if the robot cannot run routines.
        """

    @staticmethod
    def _check_routine_call(
        tcp: str | None, routine_tcp: str | None, **unsupported: object
    ) -> None:
        """Reject arguments that a routine, which brings its own context, cannot take."""
        given = [name for name, value in unsupported.items() if value is not None]
        if tcp not in (None, routine_tcp):
            given.append("tcp")
        if given:
            raise ValueError(
                f"A CommandRoutine runs with its own context; these arguments are not supported "
                f"for it: {', '.join(given)}"
            )

    @abstractmethod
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
        """Plan a trajectory for the given actions

        Args:
            actions (list[Action] | Action | CommandRoutine): The actions to be planned. Can be a single action
                or a list of actions. Only motion actions are considered for planning. A CommandRoutine is
                planned by NOVA for this robot, whatever robot it references, with its own context (TCP, start
                joint position, motion group setup, default motion settings): all other arguments must then be
                unset (``tcp`` may repeat the routine's TCP) and the trajectory is for display. Its poses must
                be resolved, see ``nova.datasets.resolve_command_routine``.
            tcp (str | None): The id of the tool center point (TCP). Can be None for joint-space-only motions.
            start_joint_position (tuple[float, ...] | None): The starting joint position. If None, the current joint
                position of the robot is used.
            payload_override (str | api.models.Payload | None): Override for the dynamics payload used by the planner.
                Only use this when you are certain the physical controller is configured with the same payload.
            singularity_handling (api.models.SingularityHandling | None): Strategy for handling wrist singularities
                along a cartesian path. If None, the API default (NONE) is used. Experimental.
            external_tool_coordinate_system (str | None): If set, the (moving) coordinate system defined by the root's kinematic chain
                is used as reference and the fixed tool is moving relative to it

        Returns:
            api.models.JointTrajectory: The planned joint trajectory
        """

    async def plan(
        self,
        actions: ActionsOrRoutine,
        tcp: str | None = None,
        start_joint_position: tuple[float, ...] | None = None,
        motion_group_setup: api.models.MotionGroupSetup | None = None,
        payload_override: str | api.models.Payload | None = None,
        singularity_handling: api.models.SingularityHandling | None = None,
        external_tool_coordinate_system: str | None = None,
    ) -> api.models.JointTrajectory:
        """Plan a trajectory for the given actions.

        Args:
            actions (list[Action] | Action): The actions to be planned. Can be a single action or a list of actions.
                Only motion actions are considered for planning.
            tcp (str | None): The id of the tool center point (TCP). Can be None for joint-space-only motions.
            start_joint_position (tuple[float, ...] | None): The starting joint position. If None, the current joint
                position of the robot is used.
            motion_group_setup (api.models.MotionGroupSetup | None): The motion group setup to be used for planning.
                 If None, the motion group setup will be fetched from the robot.
            payload_override (str | api.models.Payload | None): Override for the dynamics payload
                used by the planner. A string is resolved against the controller's registered
                payloads; an :class:`api.models.Payload` instance is used directly. When ``None``,
                the payload is resolved using the precedence documented in
                :meth:`MotionGroup.get_setup`. When ``motion_group_setup`` is also provided, this
                overrides its ``payload`` field.

                .. warning:: Only use this when you are certain the physical controller is
                   configured with the same payload. In most cases the automatic resolution
                   is correct and should be preferred.

            singularity_handling (api.models.SingularityHandling | None): Strategy for handling
                wrist singularities along a cartesian path. If None, the API default (NONE) is
                used. Experimental.

        Returns:
            api.models.JointTrajectory: The planned joint trajectory

        Raises:
            NoInverseKinematicsSolutionFound: When inverse kinematics cannot find a solution for a
                target pose in a collision-free motion.
            CommandRoutineError: When NOVA rejects a CommandRoutine; the error names the command.
        """
        if isinstance(actions, api.models.CommandRoutine):
            self._check_routine_call(
                tcp,
                actions.tcp,
                start_joint_position=start_joint_position,
                motion_group_setup=motion_group_setup,
                payload_override=payload_override,
                singularity_handling=singularity_handling,
            )
            return await self._plan_routine(actions)
        actions_list = _normalize_actions(actions)

        if len(actions_list) == 0:
            raise ValueError("No actions provided")

        try:
            trajectory = await self._plan(
                actions=actions_list,
                tcp=tcp,
                start_joint_position=start_joint_position,
                motion_group_setup=motion_group_setup,
                payload_override=payload_override,
                singularity_handling=singularity_handling,
                external_tool_coordinate_system=external_tool_coordinate_system,
            )

            # Automatic viewer integration - log planning results if viewers are active
            await self._log_planning_results(actions_list, trajectory, tcp)

            return trajectory

        except Exception as planning_error:
            # Log planning failure to viewers
            await self._log_planning_error(actions_list, planning_error, tcp)
            raise planning_error

    async def _log_planning_results(
        self, actions: list[Action], trajectory: api.models.JointTrajectory, tcp: str | None
    ) -> None:
        """Log planning results to active viewers if any are configured."""
        from nova.cell.motion_group import MotionGroup
        from nova.viewers import get_viewer_manager

        # Only log for motion groups
        # TODO: does it make sense to move the log planning directly to the MotionGroup?
        if not isinstance(self, MotionGroup):
            return

        viewer_manager = get_viewer_manager()
        if viewer_manager.has_active_viewers:
            await viewer_manager.log_planning_success(
                actions=actions, trajectory=trajectory, tcp=tcp, motion_group=self
            )

    async def _log_planning_error(
        self, actions: list[Action], error: Exception, tcp: str | None
    ) -> None:
        """Log planning error to active viewers if any are configured."""
        from nova.cell.motion_group import MotionGroup
        from nova.viewers import get_viewer_manager

        # Only log for motion groups
        if not isinstance(self, MotionGroup):
            return

        viewer_manager = get_viewer_manager()
        if viewer_manager.has_active_viewers:
            await viewer_manager.log_planning_failure(actions, error, tcp, self)

    @abstractmethod
    def _execute(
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
        """Execute a planned motion

        Args:
            joint_trajectory (api.models.JointTrajectory): The planned joint trajectory
            tcp (str | None): The id of the tool center point (TCP). Can be None for joint-space-only motions.
            actions (list[Action] | Action | None): The actions to be executed. Defaults to None.
            movement_controller (MovementController): The movement controller to be used. Defaults to move_forward
            start_on_io (StartOnIO | None): The start on IO. If none, does not wait for IO. Defaults to None.
            pause_on_io (PauseOnIO | None): The pause on IO. If none, does not pause on IO. Defaults to None.
            state_stream_rate_msecs (int | None): Rate of the motion-group state stream that feeds
                execution progress, in milliseconds. None falls back to
                NovaConfig.motion_group_state_rate_msecs, then to the controller's own step
                rate (the server's behavior when no rate is requested).
            resume_on_io_release (bool): What a ``pause_on_io`` pause means. False (default): it
                is a stop condition — the call returns at the location where the robot stopped
                (e.g. move until a contact sensor fires), and the program decides what follows.
                True: it is a pause — the call waits while the condition holds and drives on to
                the target once it clears (a motion-enable signal, see
                ``nova.cell.motion_enable_signal``). The SDK resumes by sending a new start; it
                does not use the controller's ``PauseOnIO.auto_resume``.
        """

    async def stream_execute(
        self,
        joint_trajectory: api.models.JointTrajectory,
        tcp: str | None,
        actions: ActionsLike,
        movement_controller: MovementController | None = None,
        start_on_io: api.models.StartOnIO | None = None,
        pause_on_io: api.models.PauseOnIO | None = None,
        *,
        state_stream_rate_msecs: int | None = None,
        resume_on_io_release: bool = False,
        external_tool_coordinate_system: str | None = None,
    ) -> AsyncGenerator[MotionState, None]:
        """Execute a planned motion

        Note that if an error happens during the consuming of states from the returned async generator,
        it is not guaranteed that the last state reported to you is the final state of the robot.

        Args:
            joint_trajectory (api.models.JointTrajectory): The planned joint trajectory
            tcp (str | None): The id of the tool center point (TCP). Can be None for joint-space-only motions.
            actions (list[Action] | Action | None): The actions to be executed. Defaults to None.
            movement_controller (MovementController): The movement controller to be used. Defaults to move_forward
            start_on_io (StartOnIO | None): The start on IO. If none, does not wait for IO. Defaults to None.
            pause_on_io (PauseOnIO | None): The pause on IO. If none, does not pause on IO. Defaults to None.
            state_stream_rate_msecs (int | None): Rate of the motion-group state stream that feeds
                execution progress, in milliseconds. None falls back to
                NovaConfig.motion_group_state_rate_msecs, then to the controller's own step
                rate (the server's behavior when no rate is requested).
            resume_on_io_release (bool): What a ``pause_on_io`` pause means. False (default): it
                is a stop condition — the call returns at the location where the robot stopped
                (e.g. move until a contact sensor fires), and the program decides what follows.
                True: it is a pause — the call waits while the condition holds and drives on to
                the target once it clears (a motion-enable signal, see
                ``nova.cell.motion_enable_signal``). The SDK resumes by sending a new start; it
                does not use the controller's ``PauseOnIO.auto_resume``.
        """
        actions_list = _normalize_actions(actions)

        motion_state_stream = self._execute(
            joint_trajectory=joint_trajectory,
            tcp=tcp,
            actions=actions_list,
            movement_controller=movement_controller,
            start_on_io=start_on_io,
            pause_on_io=pause_on_io,
            state_stream_rate_msecs=state_stream_rate_msecs,
            resume_on_io_release=resume_on_io_release,
            external_tool_coordinate_system=external_tool_coordinate_system,
        )

        async with aclosing(motion_state_stream) as motion_state_stream:
            async for motion_state in motion_state_stream:
                yield motion_state

    async def execute(
        self,
        joint_trajectory: api.models.JointTrajectory,
        tcp: str | None,
        actions: ActionsLike,
        movement_controller: MovementController | None = None,
        start_on_io: api.models.StartOnIO | None = None,
        pause_on_io: api.models.PauseOnIO | None = None,
        *,
        state_stream_rate_msecs: int | None = None,
        resume_on_io_release: bool = False,
        external_tool_coordinate_system: str | None = None,
    ) -> None:
        """Execute a planned motion

        Args:
            joint_trajectory (api.models.JointTrajectory): The planned joint trajectory
            tcp (str | None): The id of the tool center point (TCP). Can be None for joint-space-only motions.
            actions (list[Action] | Action): The actions to be executed.
            movement_controller (MovementController): The movement controller to be used. Defaults to move_forward
            start_on_io (StartOnIO | None): The start on IO. If none, does not wait for IO. Defaults to None.
            pause_on_io (PauseOnIO | None): The pause on IO. If none, does not pause on IO. Defaults to None.
            state_stream_rate_msecs (int | None): Rate of the motion-group state stream that feeds
                execution progress, in milliseconds. None falls back to
                NovaConfig.motion_group_state_rate_msecs, then to the controller's own step
                rate (the server's behavior when no rate is requested).
            resume_on_io_release (bool): What a ``pause_on_io`` pause means. False (default): it
                is a stop condition — the call returns at the location where the robot stopped
                (e.g. move until a contact sensor fires), and the program decides what follows.
                True: it is a pause — the call waits while the condition holds and drives on to
                the target once it clears (a motion-enable signal, see
                ``nova.cell.motion_enable_signal``). The SDK resumes by sending a new start; it
                does not use the controller's ``PauseOnIO.auto_resume``.
        """

        motion_state_stream = self.stream_execute(
            joint_trajectory,
            tcp,
            actions,
            movement_controller=movement_controller,
            start_on_io=start_on_io,
            pause_on_io=pause_on_io,
            state_stream_rate_msecs=state_stream_rate_msecs,
            resume_on_io_release=resume_on_io_release,
            external_tool_coordinate_system=external_tool_coordinate_system,
        )
        async with aclosing(motion_state_stream) as motion_state_stream:
            async for _ in motion_state_stream:
                pass

    async def stream_plan_and_execute(
        self,
        actions: ActionsLike,
        tcp: str | None = None,
        start_joint_position: tuple[float, ...] | None = None,
        movement_controller: MovementController | None = None,
        start_on_io: api.models.StartOnIO | None = None,
        pause_on_io: api.models.PauseOnIO | None = None,
        payload_override: str | api.models.Payload | None = None,
        singularity_handling: api.models.SingularityHandling | None = None,
        *,
        state_stream_rate_msecs: int | None = None,
        resume_on_io_release: bool = False,
        external_tool_coordinate_system: str | None = None,
    ) -> AsyncIterable[MotionState]:
        """Plan and execute a trajectory for the given actions.

        Args:
            actions (list[Action] | Action): The actions to be planned and executed.
            tcp (str | None): The id of the tool center point (TCP). Can be None for joint-space-only motions.
            start_joint_position (tuple[float, ...] | None): The starting joint position.
            movement_controller (MovementController | None): The movement controller to be used. Defaults to move_forward.
            start_on_io (StartOnIO | None): The start on IO. If none, does not wait for IO. Defaults to None.
            pause_on_io (PauseOnIO | None): The pause on IO. If none, does not pause on IO. Defaults to None.
            payload_override (str | api.models.Payload | None): Override for the dynamics payload
                used by the planner. See :meth:`plan` for resolution rules and caveats.
            singularity_handling (api.models.SingularityHandling | None): Strategy for handling
                wrist singularities along a cartesian path. If None, the API default (NONE) is
                used. Experimental.
            state_stream_rate_msecs (int | None): Rate of the motion-group state stream that feeds
                execution progress, in milliseconds. None falls back to
                NovaConfig.motion_group_state_rate_msecs, then to the controller's own step
                rate (the server's behavior when no rate is requested).
            resume_on_io_release (bool): What a ``pause_on_io`` pause means. False (default): it
                is a stop condition — the call returns at the location where the robot stopped
                (e.g. move until a contact sensor fires), and the program decides what follows.
                True: it is a pause — the call waits while the condition holds and drives on to
                the target once it clears (a motion-enable signal, see
                ``nova.cell.motion_enable_signal``). The SDK resumes by sending a new start; it
                does not use the controller's ``PauseOnIO.auto_resume``.
        """
        actions_list = _normalize_actions(actions)

        if self._supports_direct_non_motion_actions(actions_list):
            await self._execute_direct_non_motion_actions(actions_list)
            return

        joint_trajectory = await self.plan(
            actions_list,
            tcp,
            start_joint_position=start_joint_position,
            payload_override=payload_override,
            singularity_handling=singularity_handling,
            external_tool_coordinate_system=external_tool_coordinate_system,
        )
        motion_state_stream = self.stream_execute(
            joint_trajectory,
            tcp,
            actions_list,
            movement_controller=movement_controller,
            start_on_io=start_on_io,
            pause_on_io=pause_on_io,
            state_stream_rate_msecs=state_stream_rate_msecs,
            resume_on_io_release=resume_on_io_release,
            external_tool_coordinate_system=external_tool_coordinate_system,
        )
        async with aclosing(motion_state_stream) as motion_state_stream:
            async for motion_state in motion_state_stream:
                yield motion_state

    async def plan_and_execute(
        self,
        actions: ActionsOrRoutine,
        tcp: str | None = None,
        start_joint_position: tuple[float, ...] | None = None,
        movement_controller: MovementController | None = None,
        start_on_io: api.models.StartOnIO | None = None,
        pause_on_io: api.models.PauseOnIO | None = None,
        payload_override: str | api.models.Payload | None = None,
        singularity_handling: api.models.SingularityHandling | None = None,
        *,
        state_stream_rate_msecs: int | None = None,
        resume_on_io_release: bool = False,
        external_tool_coordinate_system: str | None = None,
    ) -> api.models.CommandRoutineRun | None:
        """Plan and execute a trajectory for the given actions.

        A CommandRoutine is started on NOVA for this robot, whatever robot it references, and NOVA
        plans and runs it with its own context. The call returns the started run once NOVA has
        accepted it, not when the robot is done; ``MotionGroup.stop_routine`` stops it. Only ``tcp``
        (repeating the routine's TCP) may be passed with a routine. An action list returns ``None``.

        Args:
            actions (list[Action] | Action | CommandRoutine): The actions to be planned and executed.
            tcp (str | None): The id of the tool center point (TCP). Can be None for joint-space-only motions.
            start_joint_position (tuple[float, ...] | None): The starting joint position.
            movement_controller (MovementController | None): The movement controller to be used. Defaults to move_forward.
            start_on_io (StartOnIO | None): The start on IO. If none, does not wait for IO. Defaults to None.
            pause_on_io (PauseOnIO | None): The pause on IO. If none, does not pause on IO. Defaults to None.
            payload_override (str | api.models.Payload | None): Override for the dynamics payload
                used by the planner. See :meth:`plan` for resolution rules and caveats.
            singularity_handling (api.models.SingularityHandling | None): Strategy for handling
                wrist singularities along a cartesian path. If None, the API default (NONE) is
                used. Experimental.
            state_stream_rate_msecs (int | None): Rate of the motion-group state stream that feeds
                execution progress, in milliseconds. None falls back to
                NovaConfig.motion_group_state_rate_msecs, then to the controller's own step
                rate (the server's behavior when no rate is requested).
            resume_on_io_release (bool): What a ``pause_on_io`` pause means. False (default): it
                is a stop condition — the call returns at the location where the robot stopped
                (e.g. move until a contact sensor fires), and the program decides what follows.
                True: it is a pause — the call waits while the condition holds and drives on to
                the target once it clears (a motion-enable signal, see
                ``nova.cell.motion_enable_signal``). The SDK resumes by sending a new start; it
                does not use the controller's ``PauseOnIO.auto_resume``.

        Raises:
            NoInverseKinematicsSolutionFound: When inverse kinematics cannot find a solution for a target
                pose in a collision-free motion.
        """
        if isinstance(actions, api.models.CommandRoutine):
            self._check_routine_call(
                tcp,
                actions.tcp,
                start_joint_position=start_joint_position,
                movement_controller=movement_controller,
                start_on_io=start_on_io,
                pause_on_io=pause_on_io,
                payload_override=payload_override,
                singularity_handling=singularity_handling,
                state_stream_rate_msecs=state_stream_rate_msecs,
            )
            return await self._start_routine(actions)
        actions_list = _normalize_actions(actions)

        if self._supports_direct_non_motion_actions(actions_list):
            await self._execute_direct_non_motion_actions(actions_list)
            return

        joint_trajectory = await self.plan(
            actions=actions_list,
            tcp=tcp,
            start_joint_position=start_joint_position,
            payload_override=payload_override,
            singularity_handling=singularity_handling,
            external_tool_coordinate_system=external_tool_coordinate_system,
        )
        await self.execute(
            joint_trajectory=joint_trajectory,
            tcp=tcp,
            actions=actions_list,
            movement_controller=movement_controller,
            start_on_io=start_on_io,
            pause_on_io=pause_on_io,
            state_stream_rate_msecs=state_stream_rate_msecs,
            resume_on_io_release=resume_on_io_release,
            external_tool_coordinate_system=external_tool_coordinate_system,
        )

    @abstractmethod
    async def get_state(self, tcp: str | None = None) -> RobotState:
        """Current state (pose, joints) of the robot based on the tcp.

        Args:
            tcp (str): The id of the tool center point (TCP) to be used for tcp_pose in response. If not set,
                the flange pose is returned as tcp_pose.

        Returns: the current state of the robot

        """

    @abstractmethod
    async def joints(self) -> tuple:
        """Return the current joint positions of the robot

        Returns: the current joint positions

        """

    @abstractmethod
    async def tcp_pose(self, tcp: str | None = None) -> Pose:
        """Return the current pose of the robot based on the tcp

        Args:
            tcp (str): The id of the tool center point (TCP) to be used for tcp_pose in response. If not set,
                the flange pose is returned as tcp_pose.

        Returns: the current pose of the robot

        """

    @abstractmethod
    async def tcps(self) -> dict[str, api.models.RobotTcp]:
        """Return all TCPs that are configured on the robot with corresponding offset from flange as pose

        Returns: a dict with {tcp_name: tcp_offset}

        """

    @abstractmethod
    async def tcp_names(self) -> list[str]:
        """Return the name of all TCPs that are configured on the robot

        Returns: a list of all TCPs

        """

    @abstractmethod
    async def active_tcp(self) -> api.models.RobotTcp | None:
        """Return the active TCP of the robot

        Returns: the active TCP or None if no TCP is active or the robot has no TCPs configured

        """

    @abstractmethod
    async def active_tcp_name(self) -> str | None:
        """Return the name of the active TCP of the robot

        Returns: the name of the active TCP or None if no TCP is active or the robot has no TCPs configured

        """

    @abstractmethod
    async def stop(self):
        """Stop behaviour of the robot"""


class AbstractController(Device):
    @abstractmethod
    def get_motion_groups(self) -> dict[str, AbstractRobot]:
        """Return all motion groups that are connected to the controller

        Returns: a dict with {motion_group_name: motion_group}
        """


class AbstractTimer(Device):
    """A timer"""

    @abstractmethod
    async def __call__(self, duration: float) -> None:
        """Wait for a duration ms"""


class Timer(ConfigurablePeriphery, AbstractTimer):
    """A real timer (blocking the execution)"""

    class Configuration(ConfigurablePeriphery.Configuration):
        type: Literal["timer", "simulated_timer"] = "timer"
        id: str = "timer"

    def __init__(self, configuration: Configuration = Configuration()):
        super().__init__(configuration)

    async def __call__(self, duration: float):
        await asyncio.sleep(duration / 1000)


class RobotCell:
    """Access a simulated or real robot"""

    _devices: dict

    def __init__(self, timer: AbstractTimer | None = None, **kwargs):
        if timer is None:
            timer = Timer()
        devices = {"timer": timer, **kwargs}
        # TODO: if "timer" has not the same id it cannot correctly be serialized/deserialized currently
        for device_name, device in devices.items():
            if device is not None and device_name != device.id:  # ty: ignore[unresolved-attribute]
                raise ValueError(
                    f"The device name should match its name in the robotcell but are '{device_name}' and '{device.id}'"  # ty: ignore[unresolved-attribute]
                )
        self._devices = devices
        self._device_exit_stack = AsyncExitStack()

    @property
    def devices(self) -> dict:
        return self._devices

    def set_configurations(self, configurations: list[ConfigurablePeriphery.Configuration]):
        """Set the configurations of all devices that are attached to the robot cell

        Args:
            configurations: the configurations of the robot cell

        """
        self._devices.clear()
        self.apply_configurations(configurations)

    def apply_configurations(self, configurations: list[ConfigurablePeriphery.Configuration]):
        """Applies all given device configurations to the robot cell. If the id is already in the
        robot cell the device gets overriden.

        Args:
            configurations: the given device configurations

        """
        for configuration in configurations:
            logger.info(f"Setup device with configuration: {configuration}...")
            device_id = configuration.id
            result = ConfigurablePeriphery.all_classes[type(configuration)](
                configuration=configuration
            )
            self._devices[device_id] = result

    def to_configurations(self) -> list[ConfigurablePeriphery.Configuration]:
        """Return the configurations of all devices that are attached to the robot cell

        Returns:
            [list[ConfigurablePeriphery.Configuration]]: the configurations of the robot cell

        """
        # TODO: remove 'hasattr(device, "configuration")' See: https://wandelbots.atlassian.net/browse/WP-554
        return [
            device.configuration
            for device in self._devices.values()
            if hasattr(device, "configuration")
        ]

    @classmethod
    def from_configurations(cls, configurations: list[ConfigurablePeriphery.Configuration]):
        """Construct a new robot_cell from the device configurations

        Returns:
            [RobotCell]: the newly created RobotCell

        """
        robot_cell = cls()
        robot_cell.apply_configurations(configurations)
        return robot_cell

    def get_controllers(self) -> list[AbstractController]:
        return list(
            controller
            for controller in self._devices.values()
            if isinstance(controller, AbstractController)
        )

    def get_controller(self, name: str) -> AbstractController:
        """Return the controller by its name"""
        controller = self[name]
        if not isinstance(controller, AbstractController):
            raise ValueError(f'Found no controller with name "{name}".')
        return controller

    def get_motion_groups(self) -> dict[str, AbstractRobot]:
        controllers = self.get_controllers()
        return reduce(
            lambda a, b: a.update(b) or a,
            (controller.get_motion_groups() for controller in controllers),
            {},
        )

    def get_motion_group_ids(self) -> list[str]:
        # TODO this should return a set
        return list(self.get_motion_groups().keys())

    def get_motion_group(self, motion_group_id: str) -> AbstractRobot:
        return self.get_motion_groups()[motion_group_id]

    @asyncstdlib.cached_property
    async def tcps(self) -> dict[str, set[str]]:
        """Return a mapping of all TCPs to the robots that have them configured"""
        result = defaultdict(set)
        for robot_name, robot in self.get_motion_groups().items():
            tcp_names = await robot.tcp_names()
            for tcp_name in tcp_names:
                result[tcp_name].add(robot_name)
        return result

    @property
    def timer(self) -> AbstractTimer:
        return self["timer"]

    async def stop(self):
        """Stop the robot cell"""
        stoppable_devices = [
            device for device in self._devices.values() if isinstance(device, StoppableDevice)
        ]
        if not stoppable_devices:
            return

        async with anyio.create_task_group() as task_group:
            for device in stoppable_devices:
                task_group.start_soon(device.stop)

    async def stream_state(self, rate_msecs: int):
        """Stream the state of the robot cell"""
        state_streaming_devices = [
            device for device in self._devices.values() if isinstance(device, StateStreamingDevice)
        ]
        if not state_streaming_devices:
            return

        state_streams = [device.stream_state(rate_msecs) for device in state_streaming_devices]
        async with stream.merge(*state_streams).stream() as devices_state_stream:
            async for state in devices_state_stream:
                yield state

    # async def open(self):
    #    for device in self.values():
    #       await self._exit_stack.enter_async_context(device)
    #    await super().open()
    #    raise NotImplementedError()

    # async def close(self):
    #    raise NotImplementedError()

    async def __aenter__(self):
        for device in self._devices.values():
            if device is not None:
                await self._device_exit_stack.enter_async_context(device)
        return self

    async def __aexit__(self, exc_type, exc_value, exc_traceback):
        return await self._device_exit_stack.aclose()

    def __getitem__(self, item):
        try:
            return self._devices.__getitem__(item)
        except KeyError as exc:
            raise RobotCellKeyError(item) from exc

    def __delitem__(self, key):
        try:
            return self._devices.__delitem__(key)
        except KeyError as exc:
            raise RobotCellKeyError(key) from exc
