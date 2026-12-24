import warnings
from typing import Any, Callable, Coroutine, Optional

from anyio import to_thread

from nova.cell.robot_cell import RobotCell
from nova.config import NovaConfig
from nova.logging import logger
from nova.program import Program, PythonProgramRunner, run_program
from nova.program.runner import ProgramRun
from nova.program.store import ProgramDescriptor
from novax.config import APP_NAME, CELL_NAME


class ProgramManager:
    """Manages program registration, storage, and execution"""

    def __init__(
        self,
        *,
        nova_config: NovaConfig | None = None,
        cell_id: str | None = None,
        app_name: str | None = None,
        robot_cell_override: RobotCell | None = None,
    ):
        """
        Initialize the ProgramManager.
        Args:
            robot_cell_override: Optional override for the robot cell the program runs against
            state_listener: Optional listener for program state changes
        """

        self._cell_id = cell_id or CELL_NAME
        self._app_name = app_name or APP_NAME
        self._programs: dict[str, ProgramDescriptor] = {}
        self._program_functions: dict[str, Program] = {}
        self._runners: dict[str, PythonProgramRunner] = {}
        self._nova_config: NovaConfig | None = nova_config
        self._robot_cell_override: RobotCell | None = robot_cell_override

    def has_program(self, program_id: str) -> bool:
        return program_id in self._programs

    def _drop_finished_runners(self) -> None:
        for program_id, runner in list(self._runners.items()):
            if not runner.is_running():
                del self._runners[program_id]

    def is_program_running(self, program_id: str) -> bool:
        runner = self._runners.get(program_id)
        return runner is not None and runner.is_running()

    @property
    def running_programs(self) -> list[str]:
        """IDs of all programs that are running, in the order they were started."""
        self._drop_finished_runners()
        return list(self._runners)

    @property
    def is_any_program_running(self) -> bool:
        return bool(self.running_programs)

    @property
    def running_program(self) -> Optional[str]:
        """Deprecated: different programs can run at once. Use `running_programs`.

        Returns the first running program, or None.
        """
        warnings.warn(
            "ProgramManager.running_program is deprecated, use running_programs",
            DeprecationWarning,
            stacklevel=2,
        )
        running = self.running_programs
        return running[0] if running else None

    def register_program(self, program: Program) -> str:
        """
        Register a function as a program.

        Args:
            program: A Program object (decorated with @nova.program)

        Returns:
            str: The program ID
        """

        func = program
        program_id = func.program_id

        # Create ProgramDetails instance
        program_details = ProgramDescriptor(
            app=self._app_name,
            program=program_id,
            name=program.name,
            description=program.description,
            preconditions=program.preconditions.model_dump(mode="json")
            if program.preconditions
            else None,
            input_schema=program.input_json_schema,
            output_schema=program.output_json_schema,
        )

        # Store program details and function separately
        self._programs[program_id] = program_details
        self._program_functions[program_id] = func

        return program_id

    def deregister_program(self, program_id: str):
        """
        Deregister a program from the program manager

        Args:
            program_id: The ID of the program to deregister
        """
        if program_id not in self._programs:
            return
        del self._programs[program_id]
        del self._program_functions[program_id]

    async def get_programs(self) -> dict[str, ProgramDescriptor]:
        """Get all registered programs"""
        return self._programs.copy()

    async def get_program(self, program_id: str) -> Optional[ProgramDescriptor]:
        """Get a specific program by ID"""
        return self._programs.get(program_id)

    async def start_program(
        self,
        program_id: str,
        inputs: dict[str, Any] | None = None,
        sync: bool = False,
        on_state_change: Callable[[ProgramRun], Coroutine[Any, Any, None]] | None = None,
    ) -> ProgramRun:
        """
        Start a registered program with given parameters.

        Args:
            program_id: The ID of the program to start
            parameters: Optional parameters to pass to the program function
            sync: If True, run the program synchronously
            on_state_change: Optional callback to handle program state changes
        """
        program = self._program_functions[program_id]
        if program is None:
            raise KeyError(f"Program {program_id} not found")

        if self.is_program_running(program_id):
            raise RuntimeError(f"Program {program_id} is already running")

        runner = run_program(
            program,
            inputs=inputs,
            sync=sync,
            on_state_change=on_state_change,
            nova_config=self._nova_config,
            robot_cell_override=self._robot_cell_override,
            app_name=self._app_name,
        )

        self._drop_finished_runners()
        self._runners[program_id] = runner
        return runner.program_run

    async def stop_program(self, program_id: str):
        """Stop a running program. Other running programs keep running."""
        if not self.is_program_running(program_id):
            raise RuntimeError(f"Program {program_id} is not running")

        runner = self._runners[program_id]
        runner.stop()
        # Wait in a worker thread, so other programs and requests are served meanwhile
        await to_thread.run_sync(runner.join)
        self._drop_finished_runners()

    async def stop_all_programs(self):
        """Stop every running program, e.g. when the app shuts down.

        Signals all runs before waiting for any, and keeps going if one fails to stop.
        """
        runners = [self._runners[program_id] for program_id in self.running_programs]
        for runner in runners:
            try:
                runner.stop()
            except RuntimeError:
                pass  # finished in the meantime
        for runner in runners:
            try:
                await to_thread.run_sync(runner.join)
            except Exception:
                pass  # the program's own error, already logged and kept in its run
            if runner.is_running():
                logger.error(f"Program {runner.program_id} did not stop cleanly")
        self._drop_finished_runners()
