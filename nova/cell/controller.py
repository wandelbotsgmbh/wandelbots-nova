from typing import AsyncGenerator, Literal, Sized

from nova import api
from nova.command_routines import execution as routines
from nova.command_routines.command_routines import CommandRoutine
from nova.command_routines.run import CommandRoutineRun, ControllerScope, stop_run
from nova.core.gateway import ApiGateway, NovaDevice

from .io import IOAccess
from .motion_group import MotionGroup
from .robot_cell import AbstractController, AbstractRobot, IODevice, ValueType


class Controller(Sized, AbstractController, NovaDevice, IODevice):
    """
    Represents a Nova controller, managing motion groups and IO interactions.
    """

    class Configuration(NovaDevice.Configuration):
        type: Literal["controller"] = "controller"
        id: str = "controller"
        cell_id: str
        controller_id: str

    def __init__(
        self,
        configuration: Configuration,
        *,
        api_gateway: ApiGateway | None = None,
        nats_client=None,
    ):
        super().__init__(configuration, api_gateway=api_gateway)
        self._motion_group_ids = None
        # Handed on to motion groups: bus-IO conditions are observed over NATS.
        self._nats_client = nats_client
        self._io_access = IOAccess(
            api_client=self._nova_api,
            cell=self.configuration.cell_id,
            controller_id=self.configuration.controller_id,
        )

    @property
    def id(self) -> str:
        """The unique identifier for this controller in the shape "controller_id" e.g. "ur10e".

        Returns:
            str: The unique identifier for this controller.
        """
        return self.configuration.controller_id

    async def open(self):
        self._motion_group_ids = (await self._fetch_description()).connected_motion_groups
        await super().open()
        return self

    async def close(self):
        # RPS-1174: when a motion group is deactivated, RAE closes all open connections
        #           this behaviour is not desired in some cases,
        #           so for now we will not deactivate for the user
        await super().close()

    def __len__(self) -> int:
        # TODO What is this for? Is it still needed when motion group activation is gone?
        return len(self._motion_group_ids) if self._motion_group_ids is not None else 0

    def motion_group(self, motion_group_id: str) -> MotionGroup:
        """Returns motion group with specific id.

        Args:
            motion_group_id (str): The ID of the motion group.

        Returns:
            MotionGroup: A MotionGroup instance corresponding to the given ID.
        """
        return MotionGroup(
            api_client=self._nova_api,
            cell=self.configuration.cell_id,
            controller_id=self.id,
            motion_group_id=motion_group_id,
            nats_client=self._nats_client,
        )

    def __getitem__(self, motion_group_id: int) -> MotionGroup:
        return self.motion_group(f"{motion_group_id}@{self.id}")

    async def motion_groups(self) -> list[MotionGroup]:
        """Retrieves a list of `MotionGroup` instances for all motion groups attached to this controller.

        Returns:
            list[MotionGroup]: All motion groups as `MotionGroup` objects.
        """
        motion_group_description = await self._nova_api.controller_api.get_controller_description(
            cell=self.configuration.cell_id, controller=self.id
        )
        return [
            self.motion_group(motion_group_id)
            for motion_group_id in motion_group_description.connected_motion_groups
        ]

    def get_motion_groups(self) -> dict[str, AbstractRobot]:
        """Retrieves a dictionary of motion group IDs to their corresponding robots.

        Note:
            This method interprets motion group IDs to create corresponding `MotionGroup`
            objects and returns them as `AbstractRobot` references.

        Returns:
            dict[str, AbstractRobot]: A mapping of motion group ID to `MotionGroup` instance.
        """
        if self._motion_group_ids is None:
            raise ValueError("Controller is not opened")
        return {  # type: ignore[unreachable]
            motion_group_id: self.motion_group(motion_group_id)
            for motion_group_id in self._motion_group_ids
        }

    async def read(self, key: str) -> ValueType:
        """Reads an IO value from the controller.

        Args:
            key (str): The IO key name.

        Returns:
            ValueType: The value associated with the specified IO key.
        """
        return await self._io_access.read(key)

    async def write(self, key: str, value: ValueType) -> None:
        """Writes an IO value to the controller.

        Args:
            key (str): The IO key name.
            value (ValueType): The value to write to the specified IO key.
        """
        return await self._io_access.write(key, value)

    async def stream_state(
        self, rate_msecs
    ) -> AsyncGenerator[api.models.RobotControllerState, None]:
        """
        Stream the robot controller state.
        """
        async for state in self._nova_api.controller_api.stream_robot_controller_state(
            cell=self.configuration.cell_id, controller=self.id, response_rate=rate_msecs
        ):
            yield state

    async def _fetch_description(self):
        return await self._nova_api.controller_api.get_controller_description(
            self.configuration.cell_id, self.id
        )

    async def get_estop(self) -> bool:
        """Get the emergency stop state for the controller. Works on virtual controllers only.

        Returns:
            bool: Whether the emergency stop is active (True) or not (False).

        Raises:
            NotImplementedError: If called on a non-virtual controller.
        """
        flag = await self._nova_api.virtual_controller_api.get_emergency_stop(
            cell=self.configuration.cell_id, controller=self.id
        )
        return flag.active

    async def set_estop(self, active: bool):
        """Set the emergency stop state for the controller. Works on virtual controllers only.

        Args:
            active (bool): Whether to activate (True) or deactivate (False) the emergency stop.

        Raises:
            NotImplementedError: If called on a non-virtual controller.
        """
        await self._nova_api.virtual_controller_api.set_emergency_stop(
            cell=self.configuration.cell_id, controller=self.id, active=active
        )

    def _routine_scope(self) -> ControllerScope:
        return ControllerScope(
            api=self._nova_api,
            nats=self._nats_client,
            cell=self.configuration.cell_id,
            controller=self.id,
        )

    async def plan_routine(
        self, routine: CommandRoutine, *, motion_group: MotionGroup | str | None = None
    ) -> api.models.PlanCommandRoutineResponse:
        """Let NOVA plan a command routine on this controller without moving the robot.

        NOVA plans the whole routine with its own context (TCP, start joint position, motion group
        setup, default motion settings). The plan holds the trajectory (``joint_trajectory``) and
        where each command happens on it. What is drawn is what runs: pass the plan to
        :meth:`execute_routine` or :meth:`start_routine` and the run follows it without planning
        again.

        Args:
            routine: The routine. Its poses must be inline poses in the ``world`` frame; resolve a
                routine of a Dataset first with :meth:`CommandRoutine.resolve`.
            motion_group: The motion group of this controller to run the routine on, as a
                ``MotionGroup`` or an id such as ``"0@kuka"``. When omitted, the routine runs on
                the motion group it names. A routine that names another motion group is planned
                with its own ``motion_group_setup``, ``tcp`` and ``start_joint_position``, and a
                ``UserWarning`` names both (turn it into an error with a warnings filter).

        Raises:
            ValueError: The motion group is not one of this controller; the routine names no
                motion group and none is given; or one is given for an I/O-only routine.
                Nothing is sent.
            CommandRoutineError: NOVA rejects the routine; the error names the command.
            UnsupportedRoutineCommand: The routine uses a feature NOVA does not implement yet, or
                is I/O-only (``motion_group_setup`` is ``None``), which cannot be sent yet.
        """
        return await routines.plan_routine(self._routine_scope(), routine, motion_group)

    async def execute_routine(
        self,
        routine: CommandRoutine,
        plan: api.models.PlanCommandRoutineResponse | None = None,
        *,
        motion_group: MotionGroup | str | None = None,
        timeout: float = routines.DEFAULT_EXECUTE_TIMEOUT,
    ) -> api.models.CommandRoutineRun:
        """Run a command routine and return the run once it has completed.

        :meth:`start_routine` and an ``await`` of the run it returns, in one call: NOVA runs the
        plan and never plans again and, like ``MotionGroup.execute``, the call waits until the
        robot is done. Cancelling the call stops the run. When the call raises, the run is not
        left running: it has ended, or ``execute_routine`` stopped it.

        Args:
            routine: The routine, see :meth:`plan_routine`.
            plan: The plan to run, as returned by :meth:`plan_routine` for this routine. When
                omitted, the routine is planned first. The robot must be at the start of its
                trajectory.
            motion_group: See :meth:`plan_routine`. With a ``plan``, it must be the motion
                group the plan was made for.
            timeout: Seconds the run may take, a positive finite number; one hour by default.
                When they have passed, the run is stopped; a run that turns out to have
                completed or failed just before is reported as such. For a run without a limit,
                use :meth:`start_routine` and ``await`` the run.

        Raises:
            ValueError: ``timeout`` is not a positive finite number, or see :meth:`plan_routine`;
                nothing is started.
            CommandRoutineError: The run failed (``failure`` holds NOVA's cause and the command it
                failed at), was stopped, or did not end within ``timeout``; or
                :meth:`start_routine` raised it. Without a connected NATS client, nothing is
                started.
            UnsupportedRoutineCommand: See :meth:`plan_routine`.
        """
        return await routines.execute_routine(
            self._routine_scope(), routine, plan, motion_group, timeout=timeout
        )

    async def start_routine(
        self,
        routine: CommandRoutine,
        plan: api.models.PlanCommandRoutineResponse | None = None,
        *,
        motion_group: MotionGroup | str | None = None,
    ) -> CommandRoutineRun:
        """Start a command routine; NOVA runs the plan and never plans again.

        Returns the run once NOVA has accepted it, not when the robot is done. ``await run``
        waits until it has completed, ``await run.stop()`` stops it. Cancelling the call while
        NOVA starts the run waits for NOVA's answer and stops the run it started, so nothing is
        left running.

        Args:
            routine: The routine, see :meth:`plan_routine`.
            plan: See :meth:`execute_routine`.
            motion_group: See :meth:`execute_routine`.

        Raises:
            ValueError: See :meth:`plan_routine`.
            CommandRoutineError: The plan is of another routine, for a motion group of another
                controller or for another motion group than ``motion_group`` (NOVA does not
                compare them), or NOVA rejects the plan; the error names the command.
            UnsupportedRoutineCommand: See :meth:`plan_routine`.
        """
        return await routines.start_routine(self._routine_scope(), routine, plan, motion_group)

    async def stop_routine_run(
        self, run: api.models.CommandRoutineRun | str
    ) -> api.models.CommandRoutineRun:
        """Stop a command routine run of this controller: the robot stops and no further outputs
        of the run are written.

        For a run returned by :meth:`start_routine`, ``await run.stop()`` does the same. Stopping
        a run that already ended succeeds and leaves its state unchanged.

        Args:
            run: The run, or its id.
        """
        return await stop_run(self._routine_scope(), run)
