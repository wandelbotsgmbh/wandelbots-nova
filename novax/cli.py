"""``novax`` command line: ``novax serve`` starts a NOVAx app from its programs directory."""

import argparse
import os
from collections.abc import Sequence
from pathlib import Path

from decouple import config
from fastapi import FastAPI

from novax.novax import UVICORN_OPTIONS, Novax

# Passed from `novax serve --reload` to the app factory, which uvicorn imports in a subprocess
_PROGRAMS_DIR_ENV = "NOVAX_PROGRAMS_DIR"
_STATIC_DIR_ENV = "NOVAX_STATIC_DIR"


def _root_path() -> str:
    # NOVA serves an app under BASE_PATH (/<cell>/<app>) and passes the full path on.
    return config("BASE_PATH", default="", cast=str)


def create_app() -> FastAPI:
    """App factory for `novax serve --reload`."""
    novax = Novax(programs_dir=os.environ.get(_PROGRAMS_DIR_ENV, "programs"))
    return novax.build_app(
        root_path=_root_path(), static_dir=os.environ.get(_STATIC_DIR_ENV, "static")
    )


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="novax", description="Run NOVAx apps.")
    commands = parser.add_subparsers(dest="command", required=True)
    serve = commands.add_parser(
        "serve",
        help="serve the @nova.program functions of a programs directory",
        description=(
            "Serve every @nova.program in a programs directory. Reads NOVA_API, CELL_NAME "
            "and BASE_PATH from the environment (or .env), like NOVA sets them for an app."
        ),
    )
    serve.add_argument("--programs-dir", default="programs", help="default: programs")
    serve.add_argument("--host", default="0.0.0.0", help="default: 0.0.0.0")
    serve.add_argument("--port", type=int, default=3000, help="default: 3000")
    serve.add_argument(
        "--static-dir",
        default="static",
        help="served under /static, its app_icon.png at /app_icon.png (default: static)",
    )
    serve.add_argument(
        "--reload",
        action=argparse.BooleanOptionalAction,
        default=None,
        help="restart when a program file changes (needs watchfiles); default: $DEV_RELOAD",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> None:
    parser = _parser()
    args = parser.parse_args(argv)

    if args.reload is None:
        try:
            args.reload = config("DEV_RELOAD", default=False, cast=bool)
        except ValueError as exc:
            parser.error(f"DEV_RELOAD: {exc}")

    if args.reload:
        import uvicorn

        if not Path(args.programs_dir).is_dir():
            parser.error(f"--reload: programs directory {args.programs_dir!r} does not exist")

        os.environ[_PROGRAMS_DIR_ENV] = args.programs_dir
        os.environ[_STATIC_DIR_ENV] = args.static_dir
        uvicorn.run(
            "novax.cli:create_app",
            factory=True,
            host=args.host,
            port=args.port,
            reload=True,
            reload_dirs=[args.programs_dir],
            **UVICORN_OPTIONS,
        )
        return

    Novax(programs_dir=args.programs_dir).serve(
        host=args.host, port=args.port, root_path=_root_path(), static_dir=args.static_dir
    )


if __name__ == "__main__":
    main()
