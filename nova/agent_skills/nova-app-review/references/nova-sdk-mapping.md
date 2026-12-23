# NOVA SDK mapping

How the rules map to the `wandelbots-nova` Python SDK. Written against **wandelbots-nova 6.1**.
If the project's installed SDK is newer, verify symbols in the installed package before citing
them:

```bash
uv run python -c "import nova, os; print(os.path.dirname(nova.__file__))"
```

Source: <https://github.com/wandelbotsgmbh/wandelbots-nova> (`nova/` package, `examples/`).

## Known SDK gaps (workaround required)

| Gap | Affects | Workaround |
|---|---|---|
| `MotionGroup.plan` / `execute` / `plan_and_execute` have no timeout parameter | MOT-001, ASY-002 | Wrap in `asyncio.timeout` (below) |
| `MotionGroup.stop()` is not functional (no-op, or `AttributeError` on the v2 API) | SAF-003, LIFE-001 | Cancel the execute task, or `TrajectoryCursor.pause()` |
| I/O-only command routines (`motion_group_setup=None`) raise `UnsupportedRoutineCommand` | IO-003 | Write the IOs with `controller.write(...)` or an action list |
| `nova.utils.io.wait_for_bus_io` and controller `wait_for_bool_io` have no timeout | IO-002, ASY-002 | Wrap in `asyncio.timeout` (below) |
| `Nova()` / `cell.controller()` have no connect timeout or retry | LIFE-003 | Wrap in `asyncio.timeout` + bounded retry (below) |
| `@nova.program` registry silently replaces duplicate ids | STR-001 | Give every program an explicit unique `id=` |
| Before `resume_on_io_release` exists, `execute(..., pause_on_io=...)` returns at an IO pause and nothing resumes it | IO-008 | Stop conditions: fine as is. Motion enable: upgrade the SDK and pass `resume_on_io_release=True` |

Report the workaround as the fix and mention the gap in one line. Do not invent SDK parameters.

## SDK examples are not production templates

`examples/*.py` and the `nova app create` template favour brevity. Patterns like
`controller[0]`, `tcp_names[0]`, literal `Pose((...))` targets, `print(...)` and missing timeouts
are intentional there. Do not accept "it is like the SDK example" as a reason to skip a finding.

## Rule → SDK

### MOT-001 · Plan / execute timeouts

```python
import asyncio

PLAN_TIMEOUT_S = 20.0
EXECUTE_TIMEOUT_S = 90.0


async def plan(mg, actions, tcp):
    async with asyncio.timeout(PLAN_TIMEOUT_S):
        return await mg.plan(actions, tcp)


async def execute(mg, trajectory, tcp, actions):
    async with asyncio.timeout(EXECUTE_TIMEOUT_S):
        await mg.execute(trajectory, tcp, actions=actions)
```

Cancelling (or timing out) the task that awaits `execute` / `plan_and_execute` stops the robot.
Treat a `TimeoutError` from `execute` as a fault: the robot stopped mid-path.

An execute with a resuming `pause_on_io` (IO-008) blocks for as long as the signal withholds
motion, so this timeout also bounds the pause. Size it for the longest pause the cell accepts
without operator action (it ends the motion as a fault), or keep the timeout per motion and
bound the pause separately in the cell logic.

Symbols: `nova.MotionGroup.plan`, `.execute`, `.plan_and_execute` (`nova/cell/motion_group.py`,
`nova/cell/robot_cell.py`).

### SAF-003 · Stop motion on fault

```python
STOP_TIMEOUT_S = 5.0

motion_task = asyncio.create_task(execute(mg, trajectory, TCP, actions))


async def on_fault() -> None:
    motion_task.cancel()  # first: stops the robot
    try:
        async with asyncio.timeout(STOP_TIMEOUT_S):
            await asyncio.gather(motion_task, return_exceptions=True)
    except TimeoutError:
        logger.critical("[FAULT] motion task did not finish within %.1f s", STOP_TIMEOUT_S)
    # only now: IO defaults, logging, plugin cleanup
```

Do **not** call `MotionGroup.stop()`. With a `TrajectoryCursor` movement controller,
`await cursor.pause()` stops along the path and allows resuming
(`nova/cell/movement_controller/trajectory_cursor.py`).

### MOT-001 / SAF-003 · Command routines

```python
from nova import datasets
from nova.command_routines import CommandRoutineError

ROUTINE_TIMEOUT_S = 120.0

dataset = await datasets.fetch(nova, "my-dataset")
routine = await dataset.command_routines["my-routine"].resolve()
controller = await cell.controller("kuka")
plan = await controller.plan_routine(routine)  # nothing moves
try:
    # returns once the run completed
    await controller.execute_routine(routine, plan, timeout=ROUTINE_TIMEOUT_S)
except CommandRoutineError as e:
    logger.error("routine failed: %s (command %s)", e, e.failure and e.failure.command_index)
    raise
```

NOVA plans and runs the whole routine; it is not an action list. The routine runs on the motion
group it names; `motion_group=` runs it on another motion group of the controller.
`execute_routine` waits like `MotionGroup.execute` (it follows the run on NATS, so `Nova` must be
open): cancelling the task that awaits it stops the run, and a run that fails or is stopped raises
`CommandRoutineError`, as does one that exceeds `timeout` (seconds, one hour by default, never
unbounded), which `execute_routine` stops. `start_routine` returns as soon as NOVA accepted the
run; `await run` waits for it to complete but does not stop it when cancelled, so the fault path
must call `await run.stop()`. Build routines in code with `command_routine(...)` and the command
helpers in `nova.command_routines`; they take `nova.types.Pose` targets (completed with the
routine's `tcp`) and `nova.types.MotionSettings`, of which only the fields set are sent
(`MotionSettings.as_routine_settings`): a routine has no default speed, so flag routines without
`default_motion_settings` or per-motion speeds. Symbols: `Controller.plan_routine`,
`.execute_routine`, `.start_routine`, `.stop_routine_run` (`nova/cell/controller.py`),
`CommandRoutine.resolve` (`nova/command_routines/command_routines.py`), `CommandRoutineRun.stop`
(`nova/command_routines/run.py`). Example: `examples/command_routine.py`.

A routine checks its motions against the collision setups of its `motion_group_setup`. Add a
scene with `nova.utils.motion_group_setup.with_collision_setup(setup, key, scene)`, which keeps
the robot's `"safety"` setup from `MotionGroup.get_setup()`; flag code that replaces
`collision_setups` wholesale. Example: `examples/collision_setup.py`.

### MOT-002 · TCP validation

```python
REQUIRED_TCPS = {cfg.TCP_GRIPPER, cfg.TCP_CAMERA}

missing = REQUIRED_TCPS - set(await mg.tcp_names())
if missing:
    raise RuntimeError(f"TCPs missing on {mg.id}: {sorted(missing)}")
```

Symbols: `MotionGroup.tcp_names()`, `.tcps()`, `.active_tcp_name()`, `.tcp_offset(tcp)`.
`tcp_names[0]` picks an arbitrary TCP and is a MOT-002 violation.

### MOT-009 · Motion group selection

```python
mg = controller.motion_group(cfg.MOTION_GROUP_ID)  # e.g. "0@ur10e"
if cfg.MOTION_GROUP_ID not in {m.id for m in await controller.motion_groups()}:
    raise RuntimeError(f"Motion group {cfg.MOTION_GROUP_ID} not found")
```

Avoid `controller[0]` (`Controller.__getitem__`).

### MOT-006 / SAF-013 · Speed profiles

`nova.types.MotionSettings` fields: `tcp_velocity_limit` (mm/s), `tcp_acceleration_limit`
(mm/s²), `tcp_orientation_velocity_limit` (rad/s), `joint_velocity_limits` (rad/s per joint),
`joint_acceleration_limits`, `blending`. Instances are immutable; derive variants with
`FAST.model_copy(update={...})`. The default `tcp_velocity_limit` is 50 mm/s. A command routine
takes the same `MotionSettings` as `default_motion_settings` and per command, but sends only the
fields set: it has no default speed, and fields a command leaves out come from the routine's
defaults, else the robot's limits. Flag a routine where some motion has no speed, from
neither `default_motion_settings` nor its own settings.

### MOT-007 · Datasets and frames

`@nova.program(preconditions=ProgramPreconditions(dataset=remote_dataset("cell-a")))` loads the
dataset before the program runs; read it from `ctx.dataset`. `DatasetPose.as_world()` resolves
frame-relative poses locally. Example: `examples/datasets.py`, `examples/palletizing.py`.

### MOT-008 · Pose composition

`nova.types.Pose`: `target @ offset` = offset in the target/tool frame; `offset @ target` = in
the reference frame. Example: `examples/pose_transformations.py`.

### MOT-010 · Blending

`MotionSettings(blending=api.models.BlendingPosition(position_zone_radius=10))` or
`api.models.BlendingAuto(min_velocity_in_percent=...)`. `blending_radius` / `blending_auto` are
deprecated. Not supported on `collision_free` motions. In a command routine the same
`MotionSettings(blending=...)` goes on a command. Example (command routine):
`examples/blending.py`.

### MOT-011 · Payload

`mg.plan(actions, tcp, payload_override="part_a")` (name of a payload registered on the
controller, or an `api.models.Payload`). Inspect with `mg.payloads()`, `mg.active_payload_name()`.
Only override when the physical controller is configured with the same payload.

### MOT-012 · Singularity handling

`mg.plan(..., singularity_handling=api.models.SingularityHandling.PALLETIZING_WRIST)`. Values:
`NONE` (default), `PALLETIZING_WRIST`, `ADAPTIVE_SAMPLING`. Experimental; pin the SDK version.

### MOT-013 · Controller limits

```python
limits = (await mg.get_description()).operation_limits.auto_limits
max_joint_velocity = [j.velocity for j in limits.joints]
max_tcp_velocity = limits.tcp.velocity if limits.tcp else None
```

### IO-002 · Bounded IO waits

```python
from nova.utils.io import wait_for_bus_io


async def wait_for_signal(io: str, expected: bool, timeout_s: float) -> None:
    try:
        async with asyncio.timeout(timeout_s):
            await wait_for_bus_io([io], on_change=lambda c: c[io].new_value is expected)
    except TimeoutError as e:
        raise TimeoutError(f"{io} did not become {expected} within {timeout_s} s") from e
```

`wait_for_bus_io` checks the current state first, so it returns immediately if the condition
already holds. It needs a connected NATS client (`nova.nats`). Controller IO equivalent:
`wait_for_bool_io(io, value)`, same wrapping.

### IO-008 · IO pause vs. stop condition

Check the installed SDK first; the meaning of `pause_on_io` depends on it:

```bash
uv run python -c "import inspect, nova; print('resume_on_io_release' in str(inspect.signature(nova.cell.MotionGroup.execute)))"
```

- `True`: `pause_on_io` is still a stop condition by default — `execute()` returns where the
  robot stopped. A motion-enable signal must pass `resume_on_io_release=True`; then `execute()`
  waits while the condition holds and continues to the target once it clears. The SDK resumes
  with a new start, not with the controller's `PauseOnIO.auto_resume`.
- `False`: `execute()` returns at the IO pause and nothing resumes it — a stop condition. A
  motion-enable signal does not work as intended there; the robot stays at the pause location.

Flag `resume_on_io_release=True` on a sensor condition (contact, part present, force): it drives
on into the part once the reading drops. Some pre-release builds resumed by default; code written
against them that omits the argument now stops instead of resuming.

Motion enable (the robot moves only while the PLC signal is `True`; a lost bus reads `False`):

```python
from nova.cell import motion_enable_signal

enable = motion_enable_signal(cfg.SIG_MOTION_ENABLE)  # bus IO by default
await mg.plan_and_execute(actions, tcp, pause_on_io=enable, resume_on_io_release=True)
```

For a bus-IO condition the SDK also pauses the robot itself if the bus-IO service goes away (the
controller then stops evaluating the condition), and raises `IOConditionUnavailable` if the
signal cannot be observed at all (no NATS connection) — before the robot moves.

Stop condition (move until contact, then decide):

```python
from nova import api
from nova.actions import linear
from nova.utils.io import get_bus_io_value

contact = api.models.PauseOnIO(
    io=api.models.IOBooleanValue(io=cfg.SIG_CONTACT, value=True),
    comparator=api.models.Comparator.COMPARATOR_EQUALS,
    io_origin=api.models.IOOrigin.BUS_IO,
)
# resume_on_io_release defaults to False: the call returns at the stop.
await mg.plan_and_execute([linear(probe_end, settings=SLOW)], tcp, pause_on_io=contact)
# Returned where the robot stopped: contact, or the end of the probe path. Check which.
if not (await get_bus_io_value([cfg.SIG_CONTACT])).get(cfg.SIG_CONTACT):
    raise RuntimeError("No contact within the probe distance")
```

A lost bus under a stop condition pauses the robot and raises `IOConditionUnavailable` rather
than returning as if the condition fired.

If the controller does not take up a resume (it keeps reporting the old IO pause for
`resume_detect_s`, 0.5 s, although the signal allows motion), the SDK sends the start once more
within `resume_window_s` (1 s) of the release. After that it pauses the robot and waits for a new
edge: the operator sets the signal to pause and releases it again, and only then does the robot
move. The SDK never starts a robot long after the operator released the signal. With
`NOVA_EXECUTION_POLICY=strict` or `diagnose` it raises `nova.exceptions.ResumeNotTakenUp` instead. If the
controller still moves after that pause, `execute()` raises `UnexpectedTrajectoryState`. Flag cell
logic that assumes the robot always continues after a release; an HMI should tell the operator
to toggle the signal when the log says "set the signal to pause and release it again".

Several motion groups that move together pause on **one** signal:
`MultiMotionGroup.execute(trajectory, pause_on_io=enable, resume_on_io_release=True)` attaches it
to every group and resumes them together through the start barrier; a controller-IO condition is rejected when the groups
span controllers. Per-group signals are for groups that move independently.

Symbols: `nova.cell.motion_enable_signal`, `nova.cell.IOConditionWatcher` (gate non-motion steps
on the same signal), `nova.cell.io_condition.IOConditionUnavailable`, `resume_on_io_release` on
`MotionGroup.execute` / `plan_and_execute` / `MultiMotionGroup.execute`.

In a command routine, a `pause_on_io` command (`nova.command_routines.pause_on_io`, condition an
`api.models.IOConditionExpression`) pauses the robot while the condition holds and NOVA drives on
once it clears; the run completes at the end of the path. NOVA runs it, so the SDK's resume
window and its bus-IO safeguards (`IOConditionUnavailable`) above do not apply. Example (command
routine): `examples/pause_on_signal.py`.

### IO-003 / SAF-009 · Bulk IO

`nova.utils.io.get_bus_io_value([...])` reads several bus IOs in one request;
`set_bus_io_value({...})` writes several at once. Controller IO: `controller.read(key)` /
`controller.write(key, value)` are single-signal.

### PERF-002 · Push instead of poll

Bus IO: `wait_for_bus_io` (NATS push). Motion group: `mg.stream_state(response_rate_msecs)`
(one shared websocket per motion group). Controller: `controller.stream_state(rate_msecs)`.

### PERF-005 · Preplanning

`trajectory = await mg.plan(actions, tcp, start_joint_position=...)` at startup; `await
mg.execute(trajectory, tcp, actions=actions)` per cycle. Re-plan when poses, TCP, payload or
profiles change.

### PERF-008 · Path-triggered IO

```python
from nova.actions import before_target, io_write, linear

actions = [
    io_write("gripper_open", True, at=before_target(millimeters=50)),
    linear(pick_approach, settings=NORMAL),
]
```

Helpers: `after_start(seconds=|millimeters=)`, `before_target(seconds=|millimeters=)`,
`at_path_fraction(f)`.

In a command routine the triggered `set_io` follows the motion it belongs to:

```python
from nova.command_routines import before_target, move_linear, set_io

commands = [
    move_linear(pick_approach),
    set_io("gripper_open", True, at=before_target(millimeters=50)),
]
```

The same helpers come from `nova.command_routines`; a trigger counts in the motion before the
`set_io`. Example (command routine):
`examples/path_triggers.py`.

### LIFE-003 / LIFE-004 · Connect and close

```python
async with Nova() as nova:  # always async with
    cell = nova.cell()
    for attempt in range(3):
        try:
            async with asyncio.timeout(45):
                controller = await cell.controller(cfg.CONTROLLER)
            break
        except TimeoutError:
            await asyncio.sleep(2**attempt)
    else:
        raise RuntimeError(f"Controller {cfg.CONTROLLER} not reachable")
```

`nova.exceptions.ControllerNotFound` is a configuration error; do not retry it.

### SAF-005 / ERR-004 · Fault classes

`nova.exceptions`: planning → `PlanTrajectoryFailed` (`.error`, `.to_pretty_string()`),
`NoInverseKinematicsSolutionFound` (`.pose`), `InconsistentCollisionScenes`; execution →
`InitMovementFailed`, `ErrorDuringMovement`, `LoadPlanFailed`. `UnexpectedTrajectoryState`
(an `ErrorDuringMovement`) means the controller reported a state the SDK cannot reconcile with
the execution; its subclass `ResumeNotTakenUp` is an ignored resume under the `strict` or
`diagnose` policy (IO-008). `nova.cell.io_condition.IOConditionUnavailable`: a `pause_on_io` signal cannot be
watched, or the SDK's own pause failed.

How strictly execution reads the controller's state is a process-wide policy, set by environment
variable (see `nova/cell/movement_controller/policy.py`):

| Variable | Default | Meaning |
| --- | --- | --- |
| `NOVA_EXECUTION_POLICY` | `robust` | `robust` debounces standstill, follows an IO pause the start did not arm, and retries an ignored resume; `strict` reads the raw flag and fails on both; `diagnose` debounces like `robust` but fails on every jitter, unexpected IO pause and ignored resume, to measure how often they happen. Under every preset, `RUNNING` while paused by the user or ended, with no start from the SDK, raises `UnexpectedTrajectoryState` |
| `NOVA_STANDSTILL_MOTION_VOTES` / `_REST_VOTES` | `3` / `2` | frames needed to accept motion / rest |
| `NOVA_STANDSTILL_LOCATION_EPSILON` | `1e-6` | location change that counts as motion (`none` disables) |
| `NOVA_STANDSTILL_JOINT_EPSILON` / `_PRISMATIC_JOINT_EPSILON` | `1e-3` rad / `0.1` mm | joint change that counts as motion (`none` disables) |
| `NOVA_RESUME_DETECT_MS` / `NOVA_RESUME_WINDOW_MS` | `500` / `1000` | ignored-resume detection and retry window (IO-008) |

Flag an app that sets `strict` or `diagnose` in production without handling
`UnexpectedTrajectoryState`.

### ERR-005 · Private SDK access

Private attributes such as `._api_client`, `._nova_api`, `._io_access`, `._current_motion` are not
stable. Use `nova.api` (raw generated client models) and the public `Nova.api` gateway instead,
behind one adapter module.

### STR-001 · Program ids

`@nova.program(id="pick_tray_1", name="Pick tray 1")`. Without `id=`, the function name is the id.
`nova.program.registry` replaces earlier programs with the same id without warning.

### OBS-001 / OBS-004 · Logging and cycles

`from nova.logging import logger` (level from `LOG_LEVEL`). `ctx.cycle()` returns a
`nova.events.Cycle` that publishes cycle start/finish/fail events. Example:
`examples/cycle_events.py`.

### TST-001 · Virtual cell

```python
from nova import ProgramPreconditions
from nova.cell import virtual_controller


@nova.program(
    id="pick_tray_1",
    preconditions=ProgramPreconditions(
        controllers=[
            virtual_controller(name="ur10e", manufacturer=..., type="universalrobots-ur10e")
        ],
        cleanup_controllers=True,
    ),
)
async def pick_tray_1(ctx: nova.ProgramContext): ...
```

Run one program locally with `nova.run_program(...)`. See `docs/programs.md`.
