# Deploying Programs with NOVAx

This guide is a quickstart for writing robot **programs** and deploying them with
**NOVAx**, the app framework in the Wandelbots NOVA Python SDK. A NOVAx app is a
FastAPI service that discovers your `@nova.program` functions, exposes them over HTTP,
and registers them with a NOVA cell so they appear in the NOVA frontend.

- [Deploying Programs with NOVAx](#deploying-programs-with-novax)
  - [What is a program?](#what-is-a-program)
  - [Prerequisites](#prerequisites)
  - [1. Write a program](#1-write-a-program)
  - [2. Run it locally (no app needed)](#2-run-it-locally-no-app-needed)
  - [3. Scaffold a NOVAx app](#3-scaffold-a-novax-app)
  - [4. Register programs](#4-register-programs)
  - [5. Serve the app](#5-serve-the-app)
  - [6. Deploy to a NOVA instance](#6-deploy-to-a-nova-instance)
    - [Hot reload during development (Skaffold)](#hot-reload-during-development-skaffold)
  - [Configuration reference](#configuration-reference)
  - [Troubleshooting](#troubleshooting)

## What is a program?

A **program** is an `async` function decorated with `@nova.program`. The decorator turns
the function into an executable, self-describing unit: it derives an input schema from
the function signature and a description from the docstring, and can declare
**preconditions** (e.g. the controllers it needs). The program name is taken from the
decorator's `name` argument (it is not derived from the docstring). Programs register
themselves in a global registry when their module is imported, which is how NOVAx
discovers them.

Every program takes a `ctx: nova.ProgramContext` as its **first parameter**. The context
gives you a connected `nova` instance, the `cell`, and cycle helpers.

## Prerequisites

- Python `>=3.12`
- [`uv`](https://docs.astral.sh/uv/getting-started/installation/) installed
- The `novax` extra installed:

  ```bash
  uv pip install 'wandelbots-nova[novax]'
  # or in a project managed by uv:
  uv sync --extra novax
  ```

- Access to a NOVA instance. Set these environment variables (e.g. in a `.env` file):

  ```bash
  NOVA_API=https://your-instance.wandelbots.io   # base URL of your NOVA instance
  NOVA_ACCESS_TOKEN=...                           # access token
  CELL_NAME=cell                                  # NOVA cell to register programs in
  ```

## 1. Write a program

Create a file, e.g. `programs/hello_robot.py`:

```python
import nova
from nova import api
from nova.actions import cartesian_ptp, joint_ptp
from nova.cell import virtual_controller
from nova.types import Pose


@nova.program(
    id="hello_robot",  # unique id; defaults to the function name
    name="Hello Robot",  # human-readable name shown in the UI
    preconditions=nova.ProgramPreconditions(
        controllers=[
            virtual_controller(
                name="ur10e",
                manufacturer=api.models.Manufacturer.UNIVERSALROBOTS,
                type="universalrobots-ur10e",
            )
        ],
        cleanup_controllers=False,  # keep the controller after the program ends
    ),
)
async def hello_robot(ctx: nova.ProgramContext, offset: float = 100.0):
    """Move the robot a bit along its x-axis and back.

    The docstring becomes the program description. Typed parameters (like
    ``offset``) become the program's input schema automatically.
    """
    cell = ctx.cell
    controller = await cell.controller("ur10e")
    motion_group = controller[0]

    home_joints = await motion_group.joints()
    tcp = (await motion_group.tcp_names())[0]
    current_pose = await motion_group.tcp_pose(tcp)
    target_pose = current_pose @ Pose((offset, 0, 0, 0, 0, 0))

    actions = [joint_ptp(home_joints), cartesian_ptp(target_pose), joint_ptp(home_joints)]

    trajectory = await motion_group.plan(actions, tcp)
    await motion_group.execute(trajectory, tcp, actions=actions)
```

Key points:

- The first parameter **must** be named `ctx`.
- Typed parameters with defaults (like `offset`) become the program's input schema and
  are surfaced in the API and NOVA UI.
- `preconditions` declares controllers the program needs; NOVA ensures they exist before
  running. Use `virtual_controller(...)` for a simulated robot, or real controllers on
  your instance.

### Program outputs

A program can return a result. Its return type becomes the program's output schema, and
the returned value is validated and delivered to whoever started the run:

```python
from pydantic import BaseModel

import nova
from nova.types import Pose


class PickResult(BaseModel):
    picked: bool
    grasp_pose: Pose


@nova.program
async def pick(ctx: nova.ProgramContext) -> PickResult:
    ...
    return PickResult(picked=True, grasp_pose=Pose((400, 0, 200, 0, 3.14, 0)))
```

- **Pydantic model** (`-> PickResult`): the output schema is the model's JSON schema, and
  the output is the model's JSON dump.
- **Any other type** (`-> float`, `-> list[Pose]`, ...): it is wrapped in an object with one
  field `result`, e.g. `-> float` returning `3.5` gives the output `{"result": 3.5}`.
- **No annotation or `-> None`**: the program has no output schema and no output.
- `nova.types.Pose` appears in schemas in its wire format, like the NOVA API `Pose`:
  `{"position": [x, y, z], "orientation": [rx, ry, rz]}`. Input and output schemas use the
  same format.

The output schema is published as `output_schema` in the cell's program store and by the
NOVAx endpoints `GET /programs` and `GET /programs/{program}`. When a run completes, its
output is sent as `output` on the COMPLETED run event on the NATS subject
`nova.v2.cells.{cell}.programs`; events in other states have no `output`. Locally,
`run_program(...)` returns a runner whose `program_run.output` holds it.

The run fails (state FAILED) if the returned value does not match the return type, or if
its JSON is larger than **128 KiB**. For larger data, store it elsewhere, e.g. in an object
store, and return a reference to it.

## 2. Run it locally (no app needed)

To iterate quickly without scaffolding an app, run `novax serve` in the folder that holds
your `programs/` directory, or serve your programs from a short script — no FastAPI
boilerplate:

```python
from nova import Novax

if __name__ == "__main__":
    novax = Novax(programs_dir="programs")  # scan ./programs
    novax.serve(port=3000)  # register programs and run uvicorn
```

Run it against your live NOVA, then open the API docs at `http://localhost:3000/`
and execute the program from there.

You can also run a single program directly as a script, without any server:

```python
from nova import run_program

if __name__ == "__main__":
    run_program(hello_robot, inputs={"offset": 150.0})
```

## 3. Scaffold a NOVAx app

For a deployable app, scaffold one with the
[NOVA CLI](https://github.com/wandelbotsgmbh/nova-cli):

```bash
nova app create "your-nova-app" -g python_app
```

The app consists of its programs and needs no server code of its own (the layout mirrors
[`examples/your-nova-app`](../examples/your-nova-app)):

```text
programs/       # your @nova.program functions
static/         # app_icon.png, the home-screen icon
pyproject.toml  # depends on wandelbots-nova[novax]
Dockerfile      # ends in `novax serve`
.nova           # NOVA app manifest for `nova app install`
```

`novax serve` imports every module under `programs/`, registers its programs and serves
them. If you need your own FastAPI app (extra routes, middleware), wire NOVAx into it
instead:

```python
from pathlib import Path

from decouple import config
from fastapi import FastAPI
from nova import Novax

# NOVA calls the app under BASE_PATH (/<cell>/<app>), so it must be the root path.
app = FastAPI(title="your-nova-app", root_path=config("BASE_PATH", default=""))

# Include the programs router and scan a directory for @nova.program modules.
novax = Novax(app, programs_dir=Path(__file__).parent / "programs")
```

`Novax(app)` includes the programs router and auto-registers every already-imported
``@nova.program``. Pass ``programs_dir`` to also scan a directory for programs; without
it no directory is scanned.

## 4. Register programs

A program is only available once the module defining it has been imported. There are
three ways to make that happen — they can be combined:

- **Directory scanning.** When you pass ``programs_dir``, NOVAx recursively imports every
  `.py` file under it, so **dropping a new file into that directory is enough** — no manual
  import. Files whose name starts with `_` (e.g. `__init__.py`) are skipped; a missing
  directory is ignored.

  ```python
  Novax(app)  # no scanning (default)
  Novax(app, programs_dir="my_pkg/robot_progs")  # scan a directory
  Novax(app, programs_dir=None)  # explicit: no scanning
  ```

- **Plain import.** Any program imported anywhere is registered:

  ```python
  import my_pkg.special_program  # noqa: F401  (registers on import)
  ```

- **Explicit.** Import a module/file and register its programs on demand:

  ```python
  novax.register_module("my_pkg.programs")
  ```

## 5. Serve the app

During development, in the app's folder:

```bash
uv run novax serve    # serves ./programs; API docs at http://localhost:3000/
```

`novax serve [--programs-dir programs] [--host 0.0.0.0] [--port 3000] [--static-dir static]
[--reload]` reads `NOVA_API`, `CELL_NAME` and `BASE_PATH` from the environment or the project's
`.env` file (found when the SDK is installed in the project's virtual environment, as with
`uv run`), the same variables NOVA sets for an installed app. It uses `BASE_PATH` as the app's
root path, serves `static/` under `/static` and its `app_icon.png` at `/app_icon.png`, and
with `--reload` (or `DEV_RELOAD=true`) restarts when a program file changes.

Or serve from a `Novax` instance in Python:

```python
from nova import Novax

novax = Novax(programs_dir="programs")  # scan ./programs
novax.serve(port=3000)  # builds the app, registers programs, runs uvicorn
```

When `CELL_NAME` is set, NOVAx connects to that cell on startup and syncs your programs
to the NOVA store so they show up in the NOVA frontend. If `CELL_NAME` is unset, the app
runs in local dev mode and programs are served but not synced to NOVA.

## 6. Deploy to a NOVA instance

Build, push, and install the app onto your instance:

```bash
nova app install .
```

This builds the container image, pushes it, and registers the app (including its
home-screen tile) on the cell. Your programs then appear in the NOVA frontend and can be
executed from there.

### Hot reload during development (Skaffold)

To develop against a real instance with hot reload, the scaffold ships a setup for
[Skaffold](https://skaffold.dev/), an external Kubernetes development tool you install
separately. Editing a program file syncs it into the running pod, `novax serve --reload`
restarts, and the program re-registers on the instance — no image rebuild per change:

```bash
export KUBECONFIG=/path/to/kubeconfig
skaffold dev
```

Skaffold deploys an `App` custom resource that the in-cluster app-operator reconciles
into a Deployment/Service/Ingress and registers the home-screen tile — the same thing
`nova app install` does — so `skaffold dev` alone is enough.

The container registry the image is pushed to is configured in the scaffold's
`skaffold.yaml` (the `build.artifacts[].image` field); point it at your own registry
when deploying to your instance.

## Configuration reference

| Variable            | Purpose                                                            |
| ------------------- | ------------------------------------------------------------------ |
| `NOVA_API`          | Base URL of the NOVA instance (required).                          |
| `NOVA_ACCESS_TOKEN` | Authentication token. Keep it out of committed `.env` files.       |
| `CELL_NAME`         | NOVA cell to register/sync programs in. Unset ⇒ local dev only.    |
| `BASE_PATH`         | Proxy prefix NOVAx derives the app name (`APP_NAME`) from. `novax serve` also applies it as the FastAPI `root_path`; `Novax.serve()` does not unless you pass `root_path`. |
| `DEV_RELOAD`        | `true` makes `novax serve` reload on program changes (as `--reload`). |
| `LOG_LEVEL`         | Log verbosity (e.g. `info`, `debug`).                              |

Common `Novax` options:

| API                                  | Description                                              |
| ------------------------------------ | ------------------------------------------------------- |
| `Novax(app)`                         | Wire router and auto-register imported programs (no scan). |
| `Novax(app, programs_dir=...)`       | Also scan a directory; `None` disables it (the default). |
| `novax serve` (command)              | Serve `./programs` with the settings NOVA sets for an app. |
| `novax.serve(host=..., port=...)`    | Build the app and run uvicorn in one call.              |
| `novax.register_module(mod)`         | Import a module/file and register its programs.         |
| `novax.scan_programs(directory)`     | Import a directory's programs and register them.        |

## Troubleshooting

- **Want a review of your programs?** Run `uv run nova-skills install` in your app and ask
  your coding agent to review the app. The bundled `nova-app-review` skill checks safety, motion,
  IO, async, performance and NOVA SDK usage and reports fixes per finding.
- **Program not showing up?** Make sure its module is imported — put the file under a
  directory passed as `programs_dir`, import it explicitly, or call `register_module`.
- **`ImportError` about the `novax` extra.** Install it with
  `uv pip install 'wandelbots-nova[novax]'` (or `uv sync --extra novax`).
- **Programs run locally but don't appear in NOVA.** Set `CELL_NAME` so NOVAx syncs them
  to the cell's program store on startup.
- **`Program function must have 'ctx' as its first parameter`.** The first argument of a
  `@nova.program` function must be named `ctx`.
- **No NOVA instance provided for execution.** Run programs through the app/CLI, via
  `run_program(...)`, or pass a connected `nova=...` instance.
