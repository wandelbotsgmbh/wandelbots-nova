# Running CommandRoutines

A `CommandRoutine` is an ordered list of commands with its own context (motion group, TCP, start
joint position, default motion settings, motion group setup). You can build one in code
(`nova.command_routines`) or keep it in a Dataset. NOVA plans and runs the whole routine through
its command routines API; the SDK sends the routine as it is. `command_routine(...)` builds a
`CommandRoutine`, a subclass of the generated `api.models.CommandRoutine` (the command routines of
a loaded `Dataset` are `CommandRoutine`s too). A routine is data; NOVA scopes command routines to
a controller, so the `Controller` plans and runs them:

| Call | Result |
| --- | --- |
| `await dataset.command_routines["routine-id"].resolve()` | a routine of a Dataset fetched from NOVA, its poses resolved to world poses by NOVA |
| `plan = await controller.plan_routine(routine)` | the plan NOVA made for the routine: `joint_trajectory` (e.g. to draw its path) and where each command happens on it; nothing moves |
| `run = await controller.execute_routine(routine)` or `execute_routine(routine, plan)` | runs the routine and returns the `CommandRoutineRun` once it has **completed**, like `MotionGroup.execute`. NOVA runs the plan and never plans again, so what was drawn is what runs; without a `plan`, the routine is planned first. A run that fails or is stopped raises `CommandRoutineError`; one that takes longer than `timeout` (seconds, a positive finite number; default one hour) is stopped and raises it too (a run that turns out to have completed just before the deadline is returned). Cancelling the call stops the run |
| `run = await controller.start_routine(routine)` or `start_routine(routine, plan)` | starts the routine and returns a `CommandRoutineRun` once NOVA has accepted it, while the robot still moves; for code that acts during the run |
| `final = await run` | waits until the started run has **completed** and returns it; raises `CommandRoutineError` like `execute_routine` when it failed or was stopped. It has no timeout: wrap it in `asyncio.timeout` to bound the wait. Cancelling the `await` does not stop the run. Runs can be awaited together with `asyncio.gather` |
| `await run.stop()` | stops the started run: the robot stops and no further outputs are written |
| `await controller.stop_routine_run("run-id")` | stops a run of the controller by its id |

## The motion group a routine runs on

NOVA runs a routine on the motion group it names. `plan_routine`, `execute_routine` and
`start_routine` take an optional `motion_group` (a `MotionGroup` or an id such as `"0@kuka"`):

- **Without it,** the routine runs on the motion group it names. That motion group must be one of
  the controller's.
- **With it,** the routine runs on that motion group of the controller. The routine you hold is not
  changed: a copy naming the given motion group is sent, planned with the routine's own
  `motion_group_setup`, `tcp` and `start_joint_position` (replace them as shown below if they do
  not fit the robot). If the routine names another motion group, a `UserWarning` names both; turn
  it into an error with `warnings.filterwarnings("error", message="Routine .* names motion group")`
  if a routine must never run on another robot.

These raise `ValueError` before anything is sent: a motion group that is not one of the
controller's, a routine that names no motion group when none is given, and a motion group given
for an I/O-only routine.

A plan names the motion group it was made for, and runs there. `execute_routine` and
`start_routine` refuse a plan of another routine, a plan for a motion group of another controller,
or one for another motion group than the `motion_group` given, with `CommandRoutineError`: NOVA
would run it without comparing it with the robot.

## Waiting for a run

`execute_routine` is `start_routine` and `await run` in one call. Awaiting a run follows it on NATS
(`nova.v2.cells.{cell}.controllers.{controller}.command-routines.runs.{run}`), so `Nova` must be
open with its NATS client connected; without one, `execute_routine` raises `CommandRoutineError`
before anything is started. The run is read once after subscribing, again after every NATS
reconnect, and again whenever no message has arrived for 5 seconds, so an end NATS did not deliver
is not missed, even when the NATS client has closed for good. Cancelling `execute_routine` (or the
task awaiting it), its `timeout`, or an error while following the run (NOVA not answering a read)
stops the run: when `execute_routine` raises, the run has ended or was stopped. That holds for a
cancel while NOVA is still starting the run too: `execute_routine` and `start_routine` then wait
for NOVA's answer to learn the run's id and stop it. A stop that fails is logged, and the
cancellation still reaches the caller as `CancelledError`. A process that is killed stops nothing:
the run goes on until it ends.

The routine's own context is used; the methods take no arguments that override it.
`MotionGroup.plan`, `plan_and_execute` and the other action-list functions do not take a routine.

Per-command motion settings take precedence over the routine's default settings. The robot must be
at the routine's start joint position, so move it there first.

## Seeing a routine

A program with a viewer (`@nova.program(viewer=nova.viewers.Rerun())`) shows the routines NOVA
plans for it, like an action list: the planned trajectory, the routine's targets and the collision
setups of its `motion_group_setup`.

- **Shown:** every `plan_routine`, and every `execute_routine` or `start_routine` called without
  a `plan`. A plan you pass in was already shown when you made it.
- **On failure:** NOVA's error and, where NOVA reports it, the trajectory up to where planning
  stopped.
- **Left out:** targets the viewer cannot place, such as the poses of an unresolved Dataset
  routine, and the I/O writes and waits that follow one before the next target it can place.

## From code

```python
from nova.command_routines import command_routine, move_joint_ptp, move_linear, set_io
from nova.types import MotionSettings, Pose

home = await mg.joints()
pick = await mg.tcp_pose("Flange") @ Pose((0, 0, -100, 0, 0, 0))

routine = command_routine(
    "my-routine",
    motion_group=mg.id,
    tcp="Flange",
    motion_group_setup=await mg.get_setup("Flange"),
    start_joint_position=home,
    default_motion_settings=MotionSettings(tcp_velocity_limit=250),
    commands=[
        move_linear(pick, settings=MotionSettings(tcp_velocity_limit=50)),
        set_io("OUT#1", True),
        move_joint_ptp(home),
    ],
)
await controller.execute_routine(routine)
```

Targets and settings take the same types as action lists; `command_routine` completes them
into what NOVA takes:

- **A `nova.types.Pose`** becomes an inline pose in the `world` frame
  (`api.models.InlinePose`) with the routine's `tcp`; its kinematic configuration, if it has one,
  selects the IK branch. Joint targets have no TCP. A TCP per command
  (`move_linear(pose, tcp="camera")`) is part of NOVA's request format, but NOVA rejects routines
  with more than one TCP for now, see [Not supported yet](#not-supported-yet).
  Without any TCP, building the routine (`command_routine` or `CommandRoutine(...)`) raises
  `ValueError` naming the command. Poses in other frames, or of a Dataset, are given as API
  references (`api.models.InlinePose`, `local_pose`).
- **A `nova.types.MotionSettings`** sends only the fields set on it. A field a motion leaves out
  comes from the routine's `default_motion_settings`, and without one from the robot's limits
  (`global_limits`); a routine has no default speed. That differs from action lists, where
  `MotionSettings()` means 50 mm/s: give a routine its speed in `default_motion_settings`. To
  switch an inherited setting off for one command, use the API's
  `api.models.MotionSettings`, see [Known limits of the client](#known-limits-of-the-client).
- **Joints** may be a list or a tuple, e.g. `await mg.joints()`.

IO triggers take `after_start(seconds=|millimeters=)`, `before_target(...)` or
`at_path_fraction(f)` from `nova.command_routines`; in a routine, a triggered command follows
the motion it belongs to.

## From a Dataset

A routine stored in a Dataset on the NOVA instance refers to the Dataset's poses and frames.
Let NOVA resolve it first: local pose references and poses in a Dataset frame become inline world
poses, so the routine runs without the Dataset.

```python
from nova import datasets

dataset = await datasets.fetch(nova, "my-dataset")  # a program's `ctx.dataset` works the same
routine = await dataset.command_routines["my-routine"].resolve()
await controller.execute_routine(routine)
```

`resolve()` takes no arguments: NOVA resolves the routine as stored in the revision the Dataset
was fetched with (`dataset.revision`), with the poses and frames stored on NOVA, so what you
inspected is what runs. It raises `DatasetError` for a routine that is not one of a Dataset fetched
from NOVA (built in code, read from a file with `datasets.read`, a copy, or already resolved), and
for a Dataset with frames set locally with `set_frame`, which NOVA does not know.

If the routine's motion group setup does not match your controller, replace it with
`routine.model_copy(update={"motion_group_setup": await mg.get_setup(tcp)})`. Its TCP cannot be
replaced this way: every pose names its TCP (taught with it, or set by `command_routine` when the
routine was built), and changing only the routine's `tcp` leaves the routine with two TCPs. Teach
the poses with the other TCP, or build the routine with it (`command_routine(..., tcp=...)`).
The full flow is in [`examples/command_routine.py`](../examples/command_routine.py).

## What runs

| Scenario | Outcome |
| --- | --- |
| joint PTP, cartesian PTP, line, circle | runs |
| generated motions (collision-free, to joints or to a pose) | runs |
| `set_io` where the robot stands (written by the service) and between two motions (written by the controller) | runs |
| `wait_for_time`, `wait_for_io` (also compound conditions with `all_of`, `any_of`, `not`) | runs; a `wait_for_io` that times out fails the run, naming the command |
| `marker` (with payload) | runs |
| `at` triggers, `pause_on_io` | run |
| routine default settings, per-motion overrides | runs |
| I/O-only routine (`motion_group_setup: None`): IOs, waits, markers without a motion | **not supported yet**, see below |

## Not supported yet

**I/O-only routines.** A routine with `motion_group_setup: None` cannot be run yet: the client
leaves out the `None` (see [Known limits of the client](#known-limits-of-the-client)), and NOVA
would reject the routine. `plan_routine`, `execute_routine` and `start_routine` raise
`UnsupportedRoutineCommand` for it before anything is sent:

```text
UnsupportedRoutineCommand: Routine 'io' is I/O-only (motion_group_setup is None), which cannot be
run yet: the API client leaves out `motion_group_setup: None`, so NOVA would reject the routine.
```

Giving the routine a motion group setup does not help: NOVA needs at least one motion command in a
routine with a setup. Write such IOs with `controller.write(...)` or an action list instead. Once
the `None` is sent, NOVA also rejects (HTTP 422) an I/O-only routine with a `motion_group`, a
`CONTROLLER` IO, a motion, an `at` trigger or `pause_on_io`; the SDK then sends I/O-only routines
without a motion group.

NOVA answers these before the robot moves with HTTP 501, which the SDK raises as
`UnsupportedRoutineCommand` naming the command:

- `PathCubicSpline` and the direction-constrained path types,
- a joint PTP to a pose target, a cartesian path to a joint position target, a circle via a joint
  position,
- more than one TCP: poses with different TCPs, or with another TCP than the routine's (a TCP
  per command is in NOVA's request format, but NOVA rejects it for now).

NOVA answers these with HTTP 422, raised as `CommandRoutineError`: a local pose reference or a pose
in a Dataset frame (resolve the routine first), a motion routine without `start_joint_position`, a
target out of the workspace (the error names the command), and a routine that spans more than one
motion group.

## Known limits of the client

The generated API client leaves out fields that are `None` when it sends a request. That affects
two things, which cannot be sent today:

- `motion_group_setup: None`, which declares an I/O-only routine: the field is required, and
  NOVA never sees it.
- `blending: None` in a command's motion settings, which clears the routine's default blending.

## Stopping and errors

- **Stop:** cancel `execute_routine`, or call `await run.stop()` with the run from
  `start_routine` (`controller.stop_routine_run(run_id)` with only its id). Without a stop the
  routine runs to completion.
- **A run that does not complete:** `execute_routine` and `await run` raise `CommandRoutineError`
  with the run's id and state in the message; `execute_routine` also when it stopped the run at its
  `timeout`. For a failed run, `failure` is NOVA's
  cause with the command it failed at, e.g. `Command 1 (wait_for_io): The IO condition was not met
  within 1 s`.
- **Errors**, raised before the robot moves:
  - `UnsupportedRoutineCommand` and `CommandRoutineError` (`nova.command_routines`): see above.
    `UnsupportedRoutineCommand` is a `CommandRoutineError`; the message is NOVA's and names the
    command and its index. `status` is NOVA's HTTP status (e.g. 409 for a busy motion group, worth
    retrying; 422 for a rejected routine) and `failure` NOVA's `CommandRoutineFailure` (`code`,
    `command_index`, where on the trajectory planning failed); both are `None` for the errors the
    SDK raises itself, such as a plan that does not fit.
  - `ValueError` for a motion group the routine cannot run on, see above.
  - `DatasetNotFoundError` / `DatasetError` from `resolve()`: the Dataset, its revision or the
    routine no longer exists on NOVA, a pose cannot be resolved (the error names the pose), or the
    routine cannot be resolved through NOVA, see above.
