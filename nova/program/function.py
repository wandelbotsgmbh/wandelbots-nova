import argparse
import asyncio
import inspect
import json
import logging
from collections.abc import Callable
from pathlib import Path
from typing import (
    Annotated,
    Any,
    Coroutine,
    Generic,
    Literal,
    ParamSpec,
    TypeVar,
    Union,
    cast,
    get_args,
    get_origin,
    get_type_hints,
    overload,
)

from docstring_parser import Docstring
from docstring_parser import parse as parse_docstring
from pydantic import (
    BaseModel,
    ConfigDict,
    Field,
    PrivateAttr,
    RootModel,
    TypeAdapter,
    ValidationError,
    create_model,
)
from pydantic.fields import FieldInfo
from pydantic.json_schema import JsonSchemaValue, models_json_schema

from nova import Nova, api
from nova import datasets as ds
from nova.datasets import Dataset, LoadDatasetRequest
from nova.program import registry
from nova.program.context import ProgramContext, current_program_context_var

logger = logging.getLogger(__name__)

Parameters = ParamSpec("Parameters")
Return = TypeVar("Return")

# Largest serialized program output; it is published on NATS with the run event.
PROGRAM_OUTPUT_MAX_SIZE = 128 * 1024


class ProgramOutputError(ValueError):
    """A program's return value does not match its return type or exceeds the size limit."""


class ProgramPreconditions(BaseModel):
    controllers: list[api.models.RobotController] | None = None
    cleanup_controllers: bool = False
    dataset: LoadDatasetRequest | None = Field(
        default=None,
        description=(
            "Dataset to load before the program runs, e.g. via `nova.datasets.local_dataset()` "
            "or `nova.datasets.remote_dataset()`. A local dataset's path is resolved relative to "
            "the file of the @nova.program that declares it, not the current working directory."
        ),
    )


class Program(BaseModel, Generic[Parameters, Return]):
    _wrapped: Callable[..., Coroutine[Any, Any, Return]] = PrivateAttr(  # ty: ignore[invalid-assignment]
        default_factory=lambda *args, **kwargs: None
    )
    _viewer: Any | None = PrivateAttr(default=None)
    _return_type: Any = PrivateAttr(default=None)
    program_id: str
    name: str | None
    description: str | None
    input_model: type[BaseModel] | None
    output_model: type[BaseModel]
    preconditions: ProgramPreconditions | None = None

    @classmethod
    def validate(cls, value: Callable[Parameters, Return]) -> "Program[Parameters, Return]":
        if isinstance(value, Program):
            return value

        # Enforce that the first parameter is named `ctx`
        signature = inspect.signature(value)
        params = list(signature.parameters.values())
        if not params or params[0].name != "ctx":
            raise TypeError(
                f"Program function '{value.__name__}' must have 'ctx' as its first parameter. "  # ty: ignore[unresolved-attribute]
                "Define it as 'async def "
                f"{value.__name__}(ctx, ...):'."  # ty: ignore[unresolved-attribute]
            )

        # If ctx is untyped, annotate it with NovaProgramContext for better introspection
        if params[0].annotation is inspect._empty:
            annotations = dict(getattr(value, "__annotations__", {}))
            annotations.setdefault("ctx", ProgramContext)
            value.__annotations__ = annotations

        program_id = value.__name__  # ty: ignore[unresolved-attribute]
        docstring = parse_docstring(value.__doc__ or "")
        description = docstring.description

        input_model_, output_type = input_and_output_types(value, docstring)

        program: "Program[Parameters, Return]" = cls(
            program_id=program_id,
            name=None,
            description=description,
            input_model=input_model_,
            output_model=output_type,
        )
        # mypy does not recognise that `value` is an async function returning a coroutine,
        # so we help it with a cast here.
        program._wrapped = cast(Callable[..., Coroutine[Any, Any, Return]], value)
        program._return_type = get_type_hints(value, include_extras=True).get("return")

        return program

    async def __call__(self, *args: Parameters.args, **kwargs: Parameters.kwargs) -> Return:  # pylint: disable=no-member
        if args:
            raise TypeError(
                "Nova programs must be called with keyword arguments only "
                "(e.g. 'await program(count=3)')."
            )

        ctx = kwargs.pop("ctx", None)
        nova_override_obj = kwargs.pop("nova", None)
        nova_override: Nova | None = cast(Nova | None, nova_override_obj)

        if ctx is not None and not isinstance(ctx, ProgramContext):
            raise TypeError("ctx must be a nova.ProgramContext instance")

        # Determine which Nova instance will actually be used for execution:
        # - if a ctx is provided, the wrapped program will use ctx.nova
        # - otherwise, a `nova=...` override must be provided
        nova: Nova | None = ctx.nova if ctx is not None else nova_override

        if nova is None:
            raise RuntimeError(
                "No NOVA instance provided for program execution. "
                "Programs must be executed with a connected NOVA instance. "
                "Use `from nova import run_program` and run your program via `run_program(my_program, ...)`."
                "OR provide an NOVA instance via `nova=...`."
            )

        if not nova.is_connected():
            logger.warning(
                "The provided NOVA instance is not connected. "
                "Use `from nova import run_program` and run your program via `run_program(my_program, ...)`."
                "OR provide an opened NOVA instance via `nova=...`."
            )

        if ctx is None:
            dataset = await self._load_dataset(nova)
            ctx = ProgramContext(nova=nova, program_id=self.program_id, dataset=dataset)

        current_program_context_var.set(ctx)

        # Remaining keyword arguments are treated as input parameters for the program.
        input_values: dict[str, Any] = kwargs

        try:
            if self.input_model is None:
                if input_values:
                    unexpected = ", ".join(sorted(input_values.keys()))
                    raise TypeError(
                        f"Program '{self.program_id}' does not accept any input parameters "
                        f"(unexpected: {unexpected})."
                    )
                validated_kwargs: dict[str, Any] = {}
            else:
                input_instance = self.input_model.model_validate(input_values)
                # Use attribute access instead of model_dump() so that nested
                # BaseModel instances (e.g. Person) are preserved instead of
                # being converted to plain dictionaries.
                validated_kwargs = {
                    field_name: getattr(input_instance, field_name)
                    for field_name in input_instance.model_dump().keys()
                }
        except ValidationError as e:
            raise Exception(
                "The program did not receive the parameters it expects. "
                f"Please make sure the right input parameters are configured. {e}"
            )

        viewer = await self._activate_viewer_for_direct_call(nova)
        try:
            return await self._wrapped(ctx, **validated_kwargs)
        finally:
            if viewer is not None:
                from nova.viewers import get_viewer_manager

                viewers = get_viewer_manager()
                # Let the viewer draw the plans still pending before it is cleaned up
                await viewers.flush()
                viewers.cleanup_viewer(viewer)

    async def _activate_viewer_for_direct_call(self, nova: Nova) -> Any | None:
        """Activate this program's viewer when it is awaited directly, not run by a runner.

        A runner activates the viewer itself and sets the execution context before it
        calls the program, so this only acts when there is no execution context.
        """
        from nova.program.runner import current_execution_context_var
        from nova.viewers import get_viewer_manager

        if self._viewer is None or current_execution_context_var.get(None) is not None:
            return None
        get_viewer_manager().activate_viewer(self._viewer)
        self._viewer.configure(nova)
        await self._viewer.setup_after_preconditions()
        return self._viewer

    async def _load_dataset(self, nova: Nova) -> Dataset | None:
        """Load the dataset declared in this program's preconditions, before it starts running.

        A relative local path resolves against the file that declares this program.
        """
        if not (self.preconditions and self.preconditions.dataset):
            return None

        dataset_request = self.preconditions.dataset
        if dataset_request.type == "remote":
            return await ds.fetch(nova, dataset_request.dataset, revision=dataset_request.revision)
        elif dataset_request.type == "local":
            code = getattr(inspect.unwrap(self._wrapped), "__code__", None)
            if code is None:
                raise RuntimeError(
                    f"Could not determine the file that declares program '{self.program_id}', "
                    f"which is required to resolve its relative local dataset path '{dataset_request.path}'."
                )
            program_dir = Path(code.co_filename).resolve().parent
            return await ds.read(dataset_request.path, base_dir=program_dir)

    def _log(self, level: str, message: str) -> None:
        """Log a message with program prefix."""
        prefix = f"Nova Program '{self.name}'"
        formatted_message = f"{prefix}: {message}"

        # TODO: use logger.log(...)
        if level == "info":
            logger.info(formatted_message)
        elif level == "error":
            logger.error(formatted_message)
        elif level == "warning":
            logger.warning(formatted_message)
        elif level == "debug":
            logger.debug(formatted_message)
        else:
            logger.info(formatted_message)

    @property
    def input_json_schema(self) -> dict[str, Any]:
        return self.input_model.model_json_schema() if self.input_model else {}

    @property
    def output_schema(self) -> dict[str, Any]:
        return self.output_model.model_json_schema()

    @property
    def output_json_schema(self) -> dict[str, Any] | None:
        """JSON object schema of the program's output, or None if it returns nothing.

        A Pydantic model return type is published as is, any other type is wrapped
        as `{"result": T}`.
        """
        model = self._output_object_model()
        return model.model_json_schema() if model else None

    def serialize_output(self, value: Any) -> dict[str, Any] | None:
        """Validate a return value against the return type and dump it as a JSON object.

        Raises:
            ProgramOutputError: If the value does not match the return type or its JSON is
                larger than `PROGRAM_OUTPUT_MAX_SIZE`.
        """
        if _strip_annotated(self._return_type) is type(None) and value is not None:
            raise ProgramOutputError(
                f"Program output validation failed: '{self.program_id}' is annotated to return "
                f"None but returned {type(value).__name__}"
            )
        model = self._output_object_model()
        if model is None:
            return None
        try:
            if model is _strip_annotated(self._return_type):
                # Dump as the declared model, so fields of a returned subclass stay out.
                output = TypeAdapter(model).dump_python(model.model_validate(value), mode="json")
            else:
                output = model.model_validate({"result": value}).model_dump(mode="json")
        except ValidationError as e:
            raise ProgramOutputError(f"Program output validation failed: {e}") from e

        size = len(json.dumps(output).encode())
        if size > PROGRAM_OUTPUT_MAX_SIZE:
            raise ProgramOutputError(
                f"Program output is {size} bytes, larger than the limit of "
                f"{PROGRAM_OUTPUT_MAX_SIZE // 1024} KiB. Store large data elsewhere, e.g. in an "
                "object store, and return a reference to it."
            )
        return output

    def _output_object_model(self) -> type[BaseModel] | None:
        return_type = self._return_type
        base_type = _strip_annotated(return_type)
        if base_type is None or base_type is type(None):
            return None
        if isinstance(base_type, type) and issubclass(base_type, BaseModel):
            return base_type
        # The full (possibly Annotated) type keeps constraints like Field(ge=0).
        description = self.output_model.model_fields["root"].description
        return create_model("Output", result=(return_type, Field(..., description=description)))

    @property
    def json_schema(self, title: str | None = None) -> JsonSchemaValue:
        schemas: list[tuple[type[BaseModel], Literal["validation"]]] = []
        if self.input_model:
            schemas.append((self.input_model, "validation"))
        schemas.append((self.output_model, "validation"))
        _, top_level_schema = models_json_schema(schemas, title=title or self.name)
        return top_level_schema

    def __repr__(self) -> str:
        if self.input_model:
            input_fields = ", ".join(
                f"{k}: {v.annotation.__name__}" for k, v in self.input_model.model_fields.items()
            )
        else:
            input_fields = "none"

        # Get the actual output type from RootModel
        if hasattr(self.output_model, "model_fields") and "root" in self.output_model.model_fields:
            root_annotation = self.output_model.model_fields["root"].annotation
            # If it's a TypeVar, get its bound type
            if hasattr(root_annotation, "__bound__") and root_annotation.__bound__:
                output_type = root_annotation.__bound__.__name__
            else:
                output_type = root_annotation.__name__
        else:
            output_type = self.output_model.__name__

        desc_part = f", description='{self.description}'" if self.description else ""
        return (
            f"Program(name='{self.name}'{desc_part}, input=({input_fields}), output={output_type})"
        )

    def create_parser(self) -> argparse.ArgumentParser:
        """Create an argument parser based on the function's input model.

        Returns:
            argparse.ArgumentParser: A parser configured with arguments matching the input model fields.
        """
        parser = argparse.ArgumentParser(description=self.description or self.name)

        if not self.input_model:
            return parser

        # Helper for JSON-typed arguments (used for complex config inputs).
        def json_type_for(field_name: str) -> Callable[[str], Any]:
            def _parse(value: str) -> Any:
                try:
                    return json.loads(value)
                except json.JSONDecodeError as e:
                    raise argparse.ArgumentTypeError(f"Invalid JSON for {field_name}: {e}")

            return _parse

        for name, field in self.input_model.model_fields.items():
            # Convert field type to appropriate Python type
            field_type = field.annotation
            if hasattr(field_type, "__origin__") and field_type.__origin__ is Annotated:
                field_type = field_type.__origin__

            # Handle optional fields
            is_optional = False
            if hasattr(field_type, "__origin__") and field_type.__origin__ is Union:
                field_type = field_type.__args__[0]
                is_optional = True

            # For complex types (like Pydantic models), use JSON parsing
            if isinstance(field_type, type) and issubclass(field_type, BaseModel):
                parser.add_argument(
                    f"--{name}",
                    dest=name,
                    type=json_type_for(name),
                    default=field.default if field.default is not None else None,
                    required=not is_optional and field.default is None,
                    help=field.description or f"{name} parameter (JSON format)",
                )
            else:
                # Add argument to parser
                parser.add_argument(
                    f"--{name}",
                    dest=name,
                    type=field_type,
                    default=field.default if field.default is not None else None,
                    required=not is_optional and field.default is None,
                    help=field.description or f"{name} parameter",
                )

        # Additionally, provide a generic JSON `--config` argument for complex
        # configurations. This is especially useful for CLI usage where a single
        # JSON object can represent all inputs.
        parser.add_argument(
            "--config",
            dest="config",
            type=json_type_for("config"),
            required=False,
            help="Configuration object (JSON format)",
        )

        return parser


def _strip_annotated(annotation: Any) -> Any:
    return get_args(annotation)[0] if get_origin(annotation) is Annotated else annotation


def input_and_output_types(
    func: Callable, docstring: Docstring
) -> tuple[type[BaseModel] | None, type[BaseModel]]:
    signature = inspect.signature(func)
    input_types = get_type_hints(func)
    output_type = input_types.pop("return", None)

    # Build an InputModel from all parameters *after* the first `ctx` parameter.
    input_field_definitions: dict[str, Any] = {}

    raw_doc = inspect.getdoc(func) or ""

    parameters_items = list(signature.parameters.items())
    for order, (name, parameter) in enumerate(parameters_items[1:], start=0):
        default: FieldInfo = (
            Field(...)
            if parameter.default is parameter.empty
            else (
                parameter.default
                if isinstance(parameter.default, FieldInfo)
                else Field(parameter.default)
            )
        )

        # Add field order
        default.json_schema_extra = {"x-order": order}

        # Add description from docstring if available
        if not default.description:
            param_doc = next((p for p in docstring.params if p.arg_name == name), None)
            if param_doc and param_doc.description:
                default.description = param_doc.description
            else:
                # Fallback: simple parsing of "Args:" section for this parameter.
                for line in raw_doc.splitlines():
                    stripped = line.strip()
                    if stripped.startswith(f"{name}:"):
                        _, _, desc = stripped.partition(":")
                        desc = desc.strip()
                        if desc:
                            default.description = desc
                        break

        input_field_definitions[name] = (parameter.annotation, default)

    input_type = (
        create_model(
            "Input",
            **input_field_definitions,
            __module__=func.__module__,
            __config__=ConfigDict(extra="forbid"),
        )
        if input_field_definitions
        else None
    )

    if output_type and isinstance(output_type, type) and issubclass(output_type, BaseModel):
        output = output_type
    else:
        T = TypeVar("T")
        description = None

        # Check if return type is Annotated
        if get_origin(signature.return_annotation) is Annotated:
            base_type, *annotations = get_args(signature.return_annotation)
            for annotation in annotations:
                if isinstance(annotation, FieldInfo):
                    description = annotation.description
                    break
            T = TypeVar("T", bound=base_type)  # type: ignore
        else:
            T = TypeVar("T", bound=output_type)  # type: ignore
            if docstring.returns:
                description = docstring.returns.description

        class Output(RootModel[T]):  # pylint: disable=redefined-outer-name
            root: T = Field(..., description=description)

        output = Output

    return input_type, output


@overload
def program(
    _func: Callable[Parameters, Return],
) -> Program[Parameters, Coroutine[Any, Any, Return]]: ...


@overload
def program(
    _func: None = None,
    *,
    id: str | None = None,
    name: str | None = None,
    description: str | None = None,
    preconditions: ProgramPreconditions | None = None,
    viewer: Any | None = None,
) -> Callable[[Callable[Parameters, Return]], Program[Parameters, Coroutine[Any, Any, Return]]]: ...


def program(
    # allows bare @nova.program
    _func: Callable[Parameters, Return] | None = None,
    *,
    id: str | None = None,
    name: str | None = None,
    description: str | None = None,
    preconditions: ProgramPreconditions | None = None,
    viewer: Any | None = None,
):
    """
    Decorator factory for creating Nova programs with declarative controller setup.

    Args:
        id: ID of the program (needs to be unique across all programs)
        name: Readable name of the program
        description: Description of the program
        preconditions: ProgramPreconditions containing controller configurations, cleanup settings,
            and an optional dataset to load before the program runs.
            Based on the program preconditions, a robot cell is created when running the program in a runner
            Only devices that are part of the preconditions are opened and listened for e.g. estop handling
            A local dataset's path (see `nova.datasets.local_dataset()`) is resolved relative to the
            file of this @nova.program, not the current working directory.
        viewer: Optional viewer instance for program visualization (e.g., nova.viewers.Rerun())

    Decorator / decorator-factory for creating Nova programs.
        - Bare usage:        @nova.program
        - With options:      @nova.program(id="...", name="...")

    Examples:
        >>> import nova
        >>> @nova.program
        ... async def simple_program(ctx: nova.ProgramContext):
        ...     print("Hello World!")
        >>> simple_program.program_id
        'simple_program'

        >>> @nova.program(id="my_program", name="My Program")
        ... async def program_with_options(ctx: nova.ProgramContext):
        ...     print("Hello from My Program!")
        >>> program_with_options.program_id
        'my_program'
    """

    def decorator(
        function: Callable[Parameters, Return],
    ) -> Program[Parameters, Coroutine[Any, Any, Return]]:
        # Validate that the function is async
        if not asyncio.iscoroutinefunction(function):
            raise TypeError(f"Program function '{function.__name__}' must be async")  # ty: ignore[unresolved-attribute]

        program_obj = Program.validate(function)
        if id:
            program_obj.program_id = id
        if name:
            program_obj.name = name
        if description:
            program_obj.description = description
        program_obj.preconditions = preconditions
        if viewer is not None:
            from nova.viewers import get_viewer_manager

            # Rerun() registers itself globally. The program owns this viewer and
            # activates it only while it runs, so other programs' runs don't log into it.
            get_viewer_manager().unregister_viewer(viewer)
        program_obj._viewer = viewer
        registry.register(program_obj)
        return program_obj

    # If used as @nova.program(), return the decorator.
    # If used as @nova.program, decorate immediately.
    return decorator if _func is None else decorator(_func)
