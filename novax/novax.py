import importlib
import importlib.util
import sys
from contextlib import asynccontextmanager
from pathlib import Path
from types import ModuleType
from typing import Any, AsyncIterator, Optional

from fastapi import APIRouter, FastAPI

from nova import api
from nova.core.nova import Nova
from nova.logging import logger
from nova.program.function import Program
from nova.program.registry import get_registered_programs
from nova.program.store import ProgramStore
from novax.config import APP_NAME, CELL_NAME
from novax.program_manager import ProgramManager

# Sentinel so ``serve(programs_dir=...)`` can tell "not passed" apart from ``None`` (disable).
_UNSET: Any = object()


class Novax:
    def __init__(
        self,
        app: FastAPI | None = None,
        *,
        app_name: str | None = None,
        programs_dir: str | Path | None = None,
    ):
        """Initialize the Novax class.

        Args:
            app: Optional FastAPI app. If provided, the programs router is included
                and every already-imported ``@nova.program`` function is auto-registered.
                Pass ``programs_dir`` as well to also scan a directory for programs.
            app_name (str | None, optional): This one is read from the environment variable APP_NAME. Only change it for development purposes. Defaults to None.
            programs_dir: Directory scanned for ``@nova.program`` modules. Every ``.py``
                file under it is imported so its programs self-register -- drop a file
                in and it is picked up, no manual import required. Files whose name
                starts with ``_`` (e.g. ``__init__.py``) are skipped, and a missing
                directory is ignored so the convention stays opt-in. Defaults to
                ``None``, which disables directory scanning; set it to a path (e.g.
                ``Path(__file__).parent / "programs"``) to opt in. Programs imported
                anywhere else are still registered as well.
        """
        app_name = app_name or APP_NAME

        nova = Nova()
        self._nova = nova
        self._cell = self._nova.cell(cell_id=CELL_NAME)
        self._programs_dir = programs_dir

        self._program_manager: ProgramManager = ProgramManager(
            cell_id=CELL_NAME, app_name=app_name, nova_config=nova.config
        )
        self._app: FastAPI | None = None

        if app is not None:
            self.include_programs_router(app)
            self.scan_programs()

    @property
    def program_manager(self) -> ProgramManager:
        """Get the program manager instance"""
        return self._program_manager

    def register_program(self, program: Program) -> str:
        """
        Register a function or wandelscript file as a program.

        Args:
            program: A Program object (decorated with @nova.program)

        Returns:
            str: The program ID
        """
        return self._program_manager.register_program(program)

    def auto_register(self) -> list[str]:
        """Register every program defined with ``@nova.program`` that has been imported.

        Programs add themselves to a global registry when decorated, so importing the
        modules that define them (directly or via :meth:`register_module`) is enough to
        expose them. Returns the list of registered program IDs.
        """
        registered: list[str] = []
        for program in get_registered_programs():
            self._program_manager.register_program(program)
            registered.append(program.program_id)
        return registered

    def register_module(self, module: ModuleType | str) -> list[str]:
        """Import a module (or a path to a .py file) and register all its programs."""
        if isinstance(module, str):
            _import_module(module)
        return self.auto_register()

    def scan_programs(self, directory: str | Path | None = None) -> list[str]:
        """Import every program module under a directory, then register all programs.

        By default this scans the directory configured on the instance via
        ``Novax(programs_dir=...)``. Every ``.py`` file under it is
        imported recursively so its ``@nova.program`` functions self-register; files
        whose name starts with ``_`` (e.g. ``__init__.py``) are skipped. When no
        directory is configured (``None``) or it is missing, nothing is imported, so
        scanning stays opt-in.

        Either way this finishes by calling :meth:`auto_register`, so programs imported
        anywhere else are picked up too and a single ``scan_programs()`` call is enough.

        Args:
            directory: Directory to scan recursively. Defaults to the instance's
                configured programs directory. When that is ``None`` nothing is imported.

        Returns:
            The list of all registered program IDs.
        """
        target = directory if directory is not None else self._programs_dir
        if target is not None:
            root = Path(target)
            if root.is_dir():
                for py_file in sorted(root.rglob("*.py")):
                    if py_file.name.startswith("_"):
                        continue
                    rel = py_file.relative_to(root).with_suffix("")
                    module_name = "novax._scanned_programs." + ".".join(rel.parts)
                    _import_module(str(py_file), name=module_name)
        return self.auto_register()

    def deregister_program(self, program_id: str):
        """
        Deregister a program

        Args:
            program_id: The ID of the program to deregister
        """
        self._program_manager.deregister_program(program_id)

    @asynccontextmanager
    async def program_store_lifespan(self, router: APIRouter) -> AsyncIterator[None]:
        """
        Lifespan context manager for FastAPI application lifecycle.
        Handles startup and shutdown events.
        """
        await self._nova.open()
        logger.info("Novax: Connected to Nova API")
        store = ProgramStore(cell=self._cell)
        await self._register_programs(store)
        logger.info("Novax: Programs registered to store on startup")

        yield
        await self._deregister_programs(store)
        await self._stop_program()
        await self._nova.close()

    async def _stop_program(self):
        """
        Stop the currently running program, if any.
        """
        try:
            program_id = self._program_manager.running_program
            if program_id:
                await self._program_manager.stop_program(program_id)
        except Exception as e:
            logger.error(f"Failed to stop program: {e}")

    async def _register_programs(self, program_store: ProgramStore):
        """
        Handle FastAPI startup - discover and register programs from sources to store
        """
        try:
            logger.info("Novax: Starting program discovery and registration to store")
            programs = await self._program_manager.get_programs()

            store_programs = {}
            for program_id, program_details in programs.items():
                try:
                    # TODO: schema is not present in ProgramDetails
                    store_program = api.models.Program(
                        program=program_details.program,
                        name=program_details.name,
                        description=program_details.description,
                        app=APP_NAME,
                        preconditions=program_details.preconditions,
                        input_schema=program_details.input_schema,
                    )

                    store_programs[program_id] = store_program
                except Exception as e:
                    logger.error(f"Failed to convert program {program_id} to store format: {e}")

            for program_id, store_program in store_programs.items():
                try:
                    await program_store.put(f"{APP_NAME}.{program_id}", store_program)
                    logger.debug(f"Program {program_id} synced to store")
                except Exception as e:
                    logger.error(f"Failed to sync program {program_id} to store: {e}")

            logger.info(
                f"Novax: {len(store_programs)} programs discovered and synced to store on startup"
            )
        except Exception as e:
            logger.error(f"Novax startup error: Failed to register programs to store: {e}")
            # Don't raise the exception to prevent app startup failure

    async def _deregister_programs(self, program_store: ProgramStore):
        """
        Handle FastAPI shutdown - cleanup programs from store
        """
        try:
            logger.info("Novax: Starting program cleanup from store on shutdown")
            programs = self._program_manager._programs
            program_ids = list(programs.keys())
            program_count = len(program_ids)

            for program_id in program_ids:
                try:
                    await program_store.delete(f"{APP_NAME}.{program_id}")
                    logger.debug(f"Program {program_id} removed from store")
                except Exception as e:
                    logger.error(f"Failed to remove program {program_id} from store: {e}")

            logger.info(f"Novax: Shutdown complete, removed {program_count} programs from store")

        except Exception as e:
            logger.error(f"Novax shutdown error: {e}")

    async def get_programs(self) -> dict[str, api.models.Program]:
        """Get all registered programs"""
        return await self._program_manager.get_programs()

    async def get_program(self, program_id: str) -> Optional[api.models.Program]:
        """Get a specific program by ID"""
        return await self._program_manager.get_program(program_id)

    def create_app(self, title: str = "Novax API", version: str = "1.0.0", root_path="") -> FastAPI:
        """
        Create a FastAPI application with the programs router included.

        Args:
            title: The title of the API
            version: The version of the API

        Returns:
            FastAPI: The configured FastAPI application
        """
        if self._app is not None:
            return self._app

        self._app = FastAPI(
            title=title,
            version=version,
            description="Novax API for managing and executing programs",
            root_path=root_path,
            docs_url="/",
        )
        return self._app

    def include_programs_router(self, app: FastAPI) -> FastAPI:
        """
        Include the programs router in the FastAPI application.

        Args:
            app: The FastAPI application to include the programs router in

        Returns:
            FastAPI: The configured FastAPI application
        """
        from .api.programs import get_program_manager
        from .api.programs import router as programs_router

        # Override the dependency function to return our program manager
        def get_program_manager_override():
            return self._program_manager

        # Replace the dependency function on the FastAPI app
        app.dependency_overrides[get_program_manager] = get_program_manager_override

        if self._programs_dir is None:
            logger.info(
                "Novax: no programs_dir set; directory scanning is disabled. Pass "
                "programs_dir=... (e.g. Novax(app, programs_dir='programs')) to auto-import "
                "every @nova.program module under a directory."
            )

        if not CELL_NAME:
            logger.info(
                "Novax: CELL_NAME is not set; programs will not be synced to the NOVA store "
                "(local dev mode). Set CELL_NAME to make programs visible in NOVA."
            )
        else:
            programs_router.lifespan_context = self.program_store_lifespan

        # Include the programs router
        app.include_router(programs_router)

        return app

    def serve(
        self,
        *,
        host: str = "0.0.0.0",
        port: int = 3000,
        title: str = "Novax API",
        version: str = "1.0.0",
        root_path: str = "",
        programs_dir: str | Path | None = _UNSET,
        static_dir: str | Path | None = None,
    ) -> None:
        """Build the app, register all decorated programs and run the server.

        This is the one-call entry point for development and deployment: it creates the
        FastAPI app, wires the programs router, scans the configured ``programs``
        directory, auto-registers every imported ``@nova.program`` and starts uvicorn.
        CORS is open so the NOVA frontend can reach it.

        Args:
            host: Host to bind. Defaults to ``0.0.0.0``.
            port: Port to bind. Defaults to ``3000``.
            title: Title of the generated API. Defaults to ``"Novax API"``.
            version: Version of the generated API. Defaults to ``"1.0.0"``.
            root_path: ASGI root path (e.g. when served behind a proxy prefix).
            programs_dir: Overrides the programs directory to scan for this run. When
                omitted the instance's configured directory is used; pass ``None`` to
                disable scanning.
            static_dir: Optional directory served under ``/static`` (e.g. for an app
                icon). Its ``app_icon.png``, if any, is also served at ``/app_icon.png``,
                where NOVA looks for the home-screen icon. Ignored when the directory
                does not exist.
        """
        import uvicorn

        if programs_dir is not _UNSET:
            self._programs_dir = programs_dir

        app = self.build_app(
            title=title, version=version, root_path=root_path, static_dir=static_dir
        )
        uvicorn.run(
            app, host=host, port=port, log_level="info", proxy_headers=True, forwarded_allow_ips="*"
        )

    def build_app(
        self,
        *,
        title: str = "Novax API",
        version: str = "1.0.0",
        root_path: str = "",
        static_dir: str | Path | None = None,
    ) -> FastAPI:
        """Build the app `serve()` runs, without running it (e.g. for an ASGI server of your own).

        See `serve()` for the arguments.
        """
        from fastapi.middleware.cors import CORSMiddleware

        app = self.create_app(title=title, version=version, root_path=root_path)
        self.include_programs_router(app)
        self.scan_programs()

        if static_dir is not None:
            from fastapi.responses import FileResponse
            from fastapi.staticfiles import StaticFiles

            static_path = Path(static_dir)
            if static_path.is_dir():
                app.mount("/static", StaticFiles(directory=str(static_path)), name="static")
            app_icon = static_path / "app_icon.png"
            if app_icon.is_file():

                @app.get("/app_icon.png", include_in_schema=False)
                async def get_app_icon():
                    return FileResponse(app_icon, media_type="image/png")

        app.add_middleware(
            CORSMiddleware,
            allow_origins=["*"],
            allow_credentials=False,
            allow_methods=["*"],
            allow_headers=["*"],
        )
        return app


def _import_module(module: str, name: str | None = None) -> ModuleType:
    """Import a module by dotted path or a path to a ``.py`` file.

    Args:
        module: Dotted module path or filesystem path to a ``.py`` file.
        name: Optional module name to register a file under. Lets callers give scanned
            files unique, collision-free names based on their location.
    """
    path = Path(module)
    if path.suffix == ".py" and path.exists():
        spec = importlib.util.spec_from_file_location(name or path.stem, path)
        if spec is None or spec.loader is None:
            raise ImportError(f"Cannot import program file: {module}")
        # Reuse an already-loaded module to avoid duplicate instances on repeated imports.
        cached = sys.modules.get(spec.name)
        if cached is not None:
            return cached
        mod = importlib.util.module_from_spec(spec)
        # Register before executing so the module can import itself during execution.
        sys.modules[spec.name] = mod
        try:
            spec.loader.exec_module(mod)
        except Exception:
            sys.modules.pop(spec.name, None)
            raise
        return mod
    return importlib.import_module(module)
