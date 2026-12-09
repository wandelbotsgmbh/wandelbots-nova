# Running CommandRoutines

A `CommandRoutine` is an ordered list of commands with its own context (motion group, TCP, start
joint position, default motion settings, motion group setup). You can build one in code
(`nova.command_routines`) or keep it in a Dataset. NOVA plans and runs the whole routine through
its command routines API; the SDK sends the routine as it is. `command_routine(...)` builds a `CommandRoutine`, a subclass of the generated
`api.models.CommandRoutine` that resolves, plans and executes itself on a motion group (the
command routines of a loaded `Dataset` are `CommandRoutine`s too):

| Call | Result |
| --- | --- |
| `await CommandRoutine.resolve(nova, dataset, "routine-id")` | a routine stored in a Dataset, its poses resolved to world poses by NOVA |
| `plan = await routine.plan(nova, mg)` | the plan NOVA made for the routine: `joint_trajectory` (e.g. to draw its path) and where each command happens on it; nothing moves |
| `run = await routine.execute(nova, mg)` or `routine.execute(nova, mg, plan)` | runs the routine and returns the `CommandRoutineRun` once it has **completed**, like `MotionGroup.execute`. NOVA runs the plan and never plans again, so what was drawn is what runs; without a `plan`, the routine is planned first. A run that fails or is stopped raises `CommandRoutineError`; one that takes longer than `timeout` (seconds, a positive finite number; default one hour) is stopped and raises it too (a run that turns out to have completed just before the deadline is returned). Cancelling the call stops the run |
| `run = await routine.start_run(nova, mg)` or `routine.start_run(nova, mg, plan)` | starts the routine and returns a `CommandRoutineRun` once NOVA has accepted it, while the robot still moves; for code that acts during the run |
| `final = await run` | waits until the started run has **completed** and returns it; raises `CommandRoutineError` like `execute` when it failed or was stopped. It has no timeout: wrap it in `asyncio.timeout` to bound the wait. Cancelling the `await` does not stop the run. Runs can be awaited together with `asyncio.gather` |
| `await CommandRoutine.stop(nova, mg, run)` | stops the run (a run or its id): the robot stops and no further outputs are written |

`execute` and `start_run` refuse a plan of another routine, or one made for another motion group,
with `CommandRoutineError`: NOVA would run it without comparing it with the robot.

`execute` is `start_run` and `await run` in one call. Awaiting a run follows it on NATS
(`nova.v2.cells.{cell}.controllers.{controller}.command-routines.runs.{run}`), so `Nova` must be
open with its NATS client connected; without one, `execute` raises `CommandRoutineError` before
anything is started. The run is read once after subscribing, again after every NATS reconnect, and
again whenever no message has arrived for 5 seconds, so an end NATS did not deliver is not missed,
even when the NATS client has closed for good. Cancelling `execute` (or the task awaiting it), its
`timeout`, or an error while following the run (NOVA not answering a read) stops the run with
`CommandRoutine.stop`: when `execute` raises, the run has ended or was stopped. That holds for a
cancel while NOVA is still starting the run too: `execute` and `start_run` then wait for NOVA's
answer to learn the run's id and stop it. A stop that fails is logged, and the cancellation still
reaches the caller as `CancelledError`. A process that is killed stops nothing: the run goes on
until it ends.

The routine's own context is used. `plan` and `execute` run it **on the given motion group,
whatever motion group the routine names**: a routine that names another motion group is sent
with the given one as its `motion_group`, and planned with the routine's own `motion_group_setup`
(replace it as shown below if it does not fit the robot). Planning such a routine raises a
`UserWarning` naming both motion groups; turn it into an error with
`warnings.filterwarnings("error", message="Routine .* names motion group")` if a routine must
never run on another robot. The routine you hold is not changed.
The methods take no arguments that override the routine's context.
`MotionGroup.plan`, `plan_and_execute` and the other action-list functions do not take a routine.

Per-command motion settings take precedence over the routine's default settings. The robot must be
at the routine's start joint position, so move it there first.

## From code

```python
from nova.command_routines import (
    CommandRoutine,
    command_routine,
    move_joint_ptp,
    move_linear,
    set_io,
)

routine = command_routine(
    "my-routine",
    tcp="Flange",
    motion_group_setup=await mg.get_setup("Flange"),
    start_joint_position=list(await mg.joints()),
    commands=[move_joint_ptp(target_joints), set_io("OUT#1", True), move_linear(inline_pose)],
)
await routine.execute(nova, mg)
```

Poses in a routine you run must be inline poses in the `world` frame (`api.models.InlinePose`).

## From a Dataset

A routine stored in a Dataset on the NOVA instance refers to the Dataset's poses and frames.
Let NOVA resolve it first: local pose references and poses in a Dataset frame become inline world
poses, so the routine runs without the Dataset.

```python
from nova.command_routines import CommandRoutine

routine = await CommandRoutine.resolve(nova, "my-dataset", "my-routine")
await routine.execute(nova, mg)
```

If the routine's TCP or motion group setup do not match your controller, replace them with
`routine.model_copy(update={"tcp": ..., "motion_group_setup": await mg.get_setup(tcp)})`.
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
would reject the routine. `plan`, `execute` and `start_run` raise `UnsupportedRoutineCommand` for
it before anything is sent:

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
- more than one TCP: poses taught with different TCPs, or with another TCP than the routine's.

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

- **Stop:** cancel `execute`, or call `await CommandRoutine.stop(nova, mg, run)` with the run from
  `start_run`. Without a stop the routine runs to completion.
- **A run that does not complete:** `execute` and `await run` raise `CommandRoutineError` with the
  run's id and state in the message; `execute` also when it stopped the run at its `timeout`. For a
  failed run, `failure` is NOVA's
  cause with the command it failed at, e.g. `Command 1 (wait_for_io): The IO condition was not met
  within 1 s`.
- **Errors**, raised before the robot moves:
  - `UnsupportedRoutineCommand` and `CommandRoutineError` (`nova.command_routines`): see above.
    `UnsupportedRoutineCommand` is a `CommandRoutineError`; the message is NOVA's and names the
    command and its index. `status` is NOVA's HTTP status (e.g. 409 for a busy motion group, worth
    retrying; 422 for a rejected routine) and `failure` NOVA's `CommandRoutineFailure` (`code`,
    `command_index`, where on the trajectory planning failed); both are `None` for the errors the
    SDK raises itself, such as a plan that does not fit.
  - `DatasetNotFoundError` / `DatasetError` from `CommandRoutine.resolve`: the Dataset or
    routine does not exist, or a pose cannot be resolved (the error names the pose).
