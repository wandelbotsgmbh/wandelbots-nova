# Spec: Execute CommandRoutines on a MotionGroup

**Parent:** NDX-883
**Seam:** the `CommandRoutine` class (`nova.command_routines`): `resolve(nova, dataset, routine_id)`, `plan(nova, motion_group)`, `execute(nova, motion_group)`, `start_run(nova, motion_group)` and `stop(nova, motion_group, run)`
**Status:** implemented; unit tests (API double) and the integration tests pass on a NOVA 26.9 instance with virtual controllers (2026-12-03); a run on a real controller is pending
**Codebase:** wandelbots-nova
**Related spec:** [Resolve a CommandRoutine of a Dataset](../pose-resolution/spec.md) (`CommandRoutine.resolve`), which turns Dataset routines into routines this seam runs

## Problem Statement

Robot Programmers using the NOVA Python SDK can build CommandRoutines in code and keep them in Datasets, but they cannot execute them. The SDK stops at the data model. To move a robot, programmers convert routines into action lists by hand, which loses the routine's own context, or they skip CommandRoutines entirely. As a result they cannot fully use Datasets and their tooling, and no further tooling can be built on CommandRoutines.

NDX-844 ("Add CommandRoutine execution to the Python SDK", released in 6.0.0) delivered only the routine builders. It added no execution.

## Solution

NOVA's command routines API plans and runs a whole CommandRoutine. The SDK sends the routine to it as it is, without converting it into an action list. A dedicated `CommandRoutine` class, inheriting from the API model, offers resolve, plan and execute as methods, which take the motion group to run on. `MotionGroup` and the action-list APIs are untouched.

- **What runs:** everything NOVA runs: explicit motions (joint PTP, cartesian PTP, line, circle), generated (collision-free) motions, set_io, wait_for_time, wait_for_io (also compound conditions), `at` triggers, pause_on_io and markers. I/O-only routines are part of the contract but cannot be sent yet (see Known limits); the SDK raises `UnsupportedRoutineCommand` for them.
- **What is rejected:** what NOVA does not implement yet (cubic splines, direction-constrained paths, a joint PTP to a pose, a cartesian path to a joint position, a circle via a joint position, more than one TCP), before the robot moves, with an error naming the command; and what is invalid (unresolved poses, a missing start joint position, an unreachable target).
- **What gets used:** the routine's own context. Routines with Dataset pose references are resolved first, see the related spec.
- **Where it runs:** on the motion group the call is made on, whatever motion group the routine names.
- **What the programmer can do:** plan a routine, run it and wait until it has completed (`execute`, like `MotionGroup.execute`), or start it and go on (`start_run`), stop the run. Following the state of a started run is not part of this step; it will be built on NATS.
- **What doesn't change:** existing plan/execute and action-list programs behave exactly as before.

## Glossary

- **Routine Context:** the values a CommandRoutine carries itself: motion group reference, TCP, start joint position, default motion settings and motion group setup.
- **Routine Run:** one execution of a routine on NOVA, with a state (`PREPARING`, `RUNNING`, `COMPLETED`, `FAILED`, `STOPPED`), the command it executes or waits on and, if it failed, the error.
- **Execution State:** the observable status of a running routine: moving, waiting (with reason), stopped, completed or failed.

## Requirements

Tags: **[Deferred]** not implemented. **[NOVA]** done by NOVA; the SDK passes the routine through and has no test of its own for it beyond what is sent. **[Pending]** implemented, verification on a NOVA instance or real controller outstanding. Untagged criteria are implemented and covered by the tests named in the Examples.

### R1 Run a routine with its own context

**User Story:** As a Robot Programmer, I want to run a CommandRoutine with one SDK call using the routine's own context, so that I don't convert it into an action list.

- **R1.1** WHEN `CommandRoutine.execute(nova, motion_group)` is called, THE CommandRoutine SHALL plan the routine (or take the plan given), run that plan on NOVA, which never plans again, and return the Routine Run once it has completed: it SHALL be `start_run` followed by an `await` of the run it returns. IF the run fails or is stopped, THEN it SHALL raise `CommandRoutineError` with the run's id and state and, for a failed run, NOVA's failure. IF the run exceeds `timeout` (seconds, a positive finite number, default 3600), THEN it SHALL stop the run and raise `CommandRoutineError`, unless the stop shows the run had already completed or failed, which it SHALL then report as such; IF `timeout` is not a positive finite number (`None` included), THEN it SHALL raise `ValueError` without starting a run. IF the run cannot be followed to its end (NOVA does not answer a read), THEN it SHALL stop the run and raise. IF Nova's NATS client is not connected, THEN it SHALL raise `CommandRoutineError` without starting a run.
- **R1.1a** WHEN `CommandRoutine.start_run(nova, motion_group)` is called, THE CommandRoutine SHALL do the same, but return the run once NOVA has accepted it, without waiting, as a `CommandRoutineRun` (a subclass of the generated `api.models.CommandRoutineRun`).
- **R1.1b** WHEN a `CommandRoutineRun` is awaited, THE SDK SHALL follow it on NATS until it has ended and return it if it completed, or raise `CommandRoutineError` as `execute` does. It SHALL read the run once after subscribing and again after every NATS reconnect, so an end NATS did not deliver is not missed. Cancelling the `await` SHALL NOT stop the run.
- **R1.2** THE CommandRoutine SHALL send the routine to NOVA unchanged, with the given motion group as the motion group to run on, whatever motion group the routine references. Only when the routine names another motion group (or none) is its `motion_group` set to the given one in the request; an I/O-only routine never gets one, since NOVA rejects it. The routine the programmer holds is not changed.
- **R1.2a** WHEN a routine that names another motion group is planned (also through `execute` or `start_run`), THE CommandRoutine SHALL issue a `UserWarning` naming both motion groups, since the routine's own `motion_group_setup`, `tcp` and `start_joint_position` are used for the motion group it runs on. A routine that names this motion group, or none, plans without a warning.
- **R1.3** THE CommandRoutine methods SHALL NOT take arguments that override the Routine Context (start joint position, motion group setup, TCP, payload, singularity handling) or execution arguments of action lists (`movement_controller`, `start_on_io`, `pause_on_io`, `state_stream_rate_msecs`); the routine's own context is always used.
- **R1.4** WHEN `CommandRoutine.plan(nova, motion_group)` is called, THE CommandRoutine SHALL return the plan NOVA made for it on this motion group (joint trajectory and where each command happens on it), without moving the robot.
- **R1.5** WHERE a motion command defines its own motion settings, NOVA SHALL apply them instead of the routine's defaults (speed overrides included). **[NOVA]**
- **R1.6** THE CommandRoutine SHALL run routines built with the existing routine builders and routines resolved from a Dataset (`CommandRoutine.resolve`) in the same way.
- **R1.7** `MotionGroup` and the action-list APIs SHALL NOT take a routine: a routine is neither planned nor executed through them.
- **R1.8** `CommandRoutine.resolve(nova, dataset, routine_id, *, cell, revision)` SHALL return a `CommandRoutine` with its poses resolved by NOVA, see the related spec.

### R2 Move along every supported path type

**User Story:** As a Robot Programmer, I want every motion command in a routine to execute, so that the robot path matches the authored routine.

- **R2.1** WHEN a routine contains joint PTP, cartesian PTP, line, circle or generated motions, NOVA SHALL move the robot along them. **[NOVA]** **[Pending]**

### R3 Switch outputs

**User Story:** As a Robot Programmer, I want set_io commands to switch outputs at the place the routine defines, so that I get precise process timing.

- **R3.1** WHEN a set_io command is where the robot stands, NOVA SHALL write it; WHEN it is between two motions, the controller SHALL write it on the way. Boolean, integer and analog values and the IO origin (controller or bus) are honoured. **[NOVA]** **[Pending]**

### R4 Reject what cannot run, before motion

**User Story:** As a Robot Programmer, I want routines that cannot run rejected before anything moves, so that adoption carries no risk.

- **R4.1** IF NOVA does not implement a feature of the routine yet (HTTP 501), THEN THE SDK SHALL raise `UnsupportedRoutineCommand` with NOVA's message naming the command and its index. Currently: a cubic spline, a direction-constrained path, a joint PTP to a pose, a cartesian path to a joint position, a circle via a joint position, a pose of another TCP.
- **R4.2** IF NOVA rejects the routine for another reason (HTTP 422, 404, 409: an unresolved pose, a missing start joint position, an unreachable target, an I/O-only routine with a motion group, a controller IO, a motion, an `at` trigger or pause_on_io, a busy motion group, a robot not at the start joint position), THEN THE SDK SHALL raise `CommandRoutineError` with NOVA's message.
- **R4.3** `UnsupportedRoutineCommand` SHALL be a `CommandRoutineError`.
- **R4.4** A `CommandRoutineError` raised for NOVA's answer SHALL keep NOVA's HTTP status (`status`) and its `CommandRoutineFailure` (`failure`), so a caller can tell a 409 (worth retrying) from a 422 or 404 without parsing the message.
- **R4.5** IF `execute` is given a plan of another routine, or a plan made for another motion group, THEN THE CommandRoutine SHALL raise `CommandRoutineError` without starting a run. NOVA does not compare a plan with the robot it runs on.
- **R4.6** IF `plan` or `execute` is called on an I/O-only routine (`motion_group_setup` is `None`), THEN THE CommandRoutine SHALL raise `UnsupportedRoutineCommand` naming the routine and the reason, without calling NOVA, as long as the client cannot send `motion_group_setup: null`.

### R5 Wait, markers and I/O-only routines **[NOVA]**

**User Story:** As a Robot Programmer, I want routines to wait for time and IO and to mark points, so that the robot synchronizes with processes and peripherals.

- **R5.1** WHEN execution reaches a wait_for_time command, the run SHALL hold for the command's duration. **[Pending]**
- **R5.2** WHEN execution reaches a wait_for_io command, the run SHALL hold until its IO expression (also all_of, any_of, not) is true. **[Pending]**
- **R5.3** IF a wait_for_io command's timeout elapses first, THEN the run SHALL fail naming the command. **[Pending]**
- **R5.4** **[Deferred]** A routine without a motion group setup SHALL run without planning or moving a robot. Blocked by the client dropping `motion_group_setup: null`; see R4.6.

### R6 Stop

**User Story:** As a Robot Programmer, I want to stop a running routine, so that I stay in control.

- **R6.1** WHEN `CommandRoutine.stop(nova, motion_group, run)` is called with a run or its id, THE CommandRoutine SHALL ask NOVA to stop the run; NOVA stops the robot and writes no further outputs of it. NOVA's rejections are raised as for a start.
- **R6.2** WHEN the task awaiting `execute` is cancelled, `execute` SHALL stop the run (`CommandRoutine.stop`; it ends `STOPPED`). IF the call is cancelled while NOVA starts the run, `execute` and `start_run` SHALL wait for NOVA's answer, also across further cancels, and stop the run it started. The `CancelledError` SHALL reach the caller even when the stop fails (the failure is logged). A killed process stops nothing; the run goes on until it ends.
- **R6.3** **[Deferred]** THE SDK SHALL let the programmer follow its Execution State and markers, built on NATS (`{instance}.v2.cells.{cell}.controllers.{controller}.command-routines.runs.{run}`), not on polling. Awaiting a run (R1.1b) already follows it on that subject, for its end only.

### R7 Compatibility

- **R7.1** THE SDK SHALL keep the behaviour of the existing MotionGroup plan/execute and action-list APIs unchanged; `MotionGroup` only gains the read-only properties `cell` and `controller_id`, which the CommandRoutine uses; its API gateway stays private.
- **R7.2** A routine SHALL run the same on the virtual controller as on a real controller. **[Pending]** Not yet verified.

## Examples

| ID | Given | When | Then | Test |
| --- | --- | --- | --- | --- |
| E1 | A routine written for `0@other` | `routine.start_run(nova, mg)` with `mg` = `0@ctrl` | NOVA is asked to run it on `0@ctrl`; the routine is sent as authored; the started run is returned and not waited for | `TestStartRun` (unit) |
| E1a | A routine | `routine.execute(nova, mg)`, `execute(nova, mg, timeout=30)` | `start_run`, then the run is awaited on NATS; the completed run is returned; a failed or stopped run raises `CommandRoutineError` with NOVA's failure; a run past the timeout, or a cancelled call, stops the run; without NATS nothing starts | `TestExecute` (unit, integration) |
| E1b | A started run | `await run` | the run is read once and followed on NATS (read again after a reconnect, and after 5 s without a message, so a lost end message or a NATS client closed for good does not hang the wait); the completed run is returned, a failed or stopped one raises; cancelling the `await` leaves the run running; runs can be awaited together with `asyncio.gather` | `TestAwaitRun` (unit), `TestRun` (integration) |
| E2 | A routine written for `0@other` | `routine.plan(nova, mg)` with `mg` = `0@ctrl` | NOVA is asked to plan it for `0@ctrl`; nothing is started | `TestPlan` (unit) |
| E3 | A routine on a motion group other than the routine's | it runs | the robot of the motion group the call was made on moves, the named one does not | `TestOtherMotionGroup` (integration) |
| E4 | A routine with default settings (speed 100), a motion with speed 25 and a motion without settings | it runs | NOVA receives exactly these settings | `TestRun` (integration) |
| E5 | Each feature scenario of NOVA's routines service (motion types, set_io, wait_for_time, wait_for_io, expressions, markers, spline, generated motions, settings, I/O-only) | it is planned and started | NOVA receives the routine unchanged | `TestRun` (integration) |
| E6 | The same scenarios on a virtual controller | they run | each run ends `COMPLETED` (04 once its input is true; 03 is seen waiting) | `TestRun` (integration) |
| E7 | Each error scenario | it is planned or started | NOVA's answer (422, 501) is raised as `CommandRoutineError` / `UnsupportedRoutineCommand` naming the command; the robot does not move | `TestErrors` (integration) |
| E8 | A wait_for_io on an input that never becomes true, timeout 2 s | it runs | the start is accepted and the run ends `FAILED` naming the command | - |
| E9 | A run | `CommandRoutine.stop(nova, mg, run)` or `stop(nova, mg, run id)` | NOVA is asked to stop that run; a run integration test sees it `STOPPED` | `TestStop` (unit), `TestRun` (integration) |
| E10 | A routine of this motion group | `execute(nova, mg)` | the routine is sent as it is, with the motion group's controller | `TestStartRun` (unit) |
| E11 | NOVA answers 501 or 422 | `execute(nova, mg)` | `UnsupportedRoutineCommand` / `CommandRoutineError` with NOVA's message | `TestStartRun` (unit) |
| E12 | An I/O-only routine | `plan(nova, mg)` or `execute(nova, mg)` | `UnsupportedRoutineCommand`, NOVA is not called | `TestPlan`, `TestStartRun` (unit) |
| E13 | A Dataset routine | `CommandRoutine.resolve(nova, ...)` | NOVA resolves it; not found / unresolvable pose raise `DatasetNotFoundError` / `DatasetError` | `TestResolve` (unit) |

## Implementation Decisions

- **A dedicated class, not the robot.** `CommandRoutine` (`nova/command_routines/command_routines.py`) inherits from the generated `api.models.CommandRoutine`, so it is a routine with all its fields; `command_routine(...)` builds one, and `Dataset.command_routines` holds them. It offers `resolve` (classmethod, via the Dataset service, as `nova.datasets` calls it through `nova.api.datasets_api`), `plan(nova, motion_group)`, `execute(nova, motion_group)`, `start_run(nova, motion_group)` and `stop(nova, motion_group, run)` (static). The robot classes (`AbstractRobot`, `MotionGroup`, `SimulatedRobot`) know nothing of routines, so the action-list path is unchanged; `MotionGroup` only exposes `cell` and `controller_id` read-only. Routine and action-list use are separated by type: a routine passed to the action-list APIs is not supported.
- **Errors in `nova.command_routines`.** `CommandRoutine.plan`, `execute` and `stop` call `nova.api.command_routines_api` (`planCommandRoutine`, `startCommandRoutineRun`, `stopCommandRoutineRun`) and map API errors with `error_from_api_exception` from `nova/command_routines/exceptions.py` (`CommandRoutineError`; `UnsupportedRoutineCommand` for 501), as `nova/datasets` maps its errors. Every call takes the `Nova` instance first, as `resolve` and `nova.datasets` do, and reaches NOVA through `nova.api`; the motion group gives the cell, controller and motion group. Nothing is threaded through `Cell` or `Controller`, and the motion group's own gateway stays private.
- **The motion group to run on is the routine's `motion_group`.** NOVA runs a routine on the motion group it names and has no override; to run it on another motion group, the routine is changed. `planCommandRoutine` takes the `controller` the routine is planned for in its body (required for a motion routine; NOVA never derives it from a motion group id); `startCommandRoutineRun`, `getCommandRoutineRun` and `stopCommandRoutineRun` take it in the path (`/cells/{cell}/controllers/{controller}/command-routines/runs`). The CommandRoutine always passes the motion group's controller and, unless the routine names that motion group already, sends a copy whose `motion_group` is this motion group. The routine's own `motion_group_setup` is used for planning, also on another motion group; replacing it is the programmer's choice. The plan names the motion group it was made for, and `execute` sends it as it is; a plan for another motion group, or of another routine, is refused before NOVA is called, because NOVA would run it on any robot of the controller. An I/O-only routine names no motion group (`_on` leaves it unset); until the client sends `motion_group_setup: null`, `plan` and `execute` reject it before NOVA is called.
- **No translation and no waiting.** The routine is not converted into actions; NOVA plans and runs it, so the SDK's trajectory execution (cursor, movement controllers, state streaming) is not used. `plan` returns NOVA's plan; `execute` and `start_run` run a plan (given, or made first) as it is, on this motion group's controller and motion group. `start_run` returns the run once it is accepted, as a `CommandRoutineRun` that is the handle for `stop` and can be awaited; `execute` is `start_run` and that `await` (review: functionistic). Awaiting follows the run's NATS subject: subscribe, then one `GET` of the run (it may have ended already; core NATS does not replay), and another `GET` plus a new subscription after every reconnect (Nova's `ReconnectSignal`, as the bus-IO conditions do). As a safety net, the run is read again whenever no message has arrived for 5 s (`REREAD_SECONDS`): the end message can be lost without a reconnect (NATS closed for good by `Nova.close()` or a client without reconnects, a slow consumer, a restarted publisher), and reproduced on NOVA 26.10 each of these hung the wait forever. `execute` has a finite default `timeout` of one hour, so it never waits without a bound; a run without a limit is `start_run` and `await run`. NOVA's synchronous start is no longer used: it cannot hand out the run before it has ended, and caps a run at 59 minutes. What it did for free, NOVA ending a run whose caller disconnects, `execute` now does with an explicit stop on cancel, timeout and a failure to follow the run; a killed process leaves the run running.
- **Errors.** NOVA's messages name the command and reason and are reused as they are. `ValueError` is raised by the SDK for arguments a routine cannot take.
- **Docs and example.** `docs/command_routines.md` and `examples/command_routine.py`.
- **Existing code is left alone.** The routine builders from NDX-844 and the action-list behaviour stay unchanged.

## Testing Decisions

- **One seam.** Every test calls `CommandRoutine.resolve`, `plan`, `execute` or `stop` and asserts only what is observable there: what NOVA was asked, the answer and the errors. Command semantics are NOVA's.
- **Unit:** `tests/command_routines/test_routine_execution.py` with a double of the API, each test defining its routine: plan and start for this and for another motion group, execute waiting with the timeout in milliseconds and raising for a failed or stopped run, a plan of another routine or for another motion group refused, the started run returned without waiting, NOVA's rejections (501, 422, a planning failure, a 404 without a routine failure) with status and failure, stop by run and by id, I/O-only routines rejected before NOVA is called, resolve (result, not found, unresolvable pose).
- **Integration:** `tests/command_routines/test_execute_routine.py` on a virtual KUKA; every test defines its routine: motion types, set_io, wait_for_time, wait_for_io, markers, speed settings, stop, plan, `at` triggers, dataset poses, another motion group (also a plan for another motion group refused), errors with their status and failure (code, command index, and for a planning failure where on the trajectory it stopped), and `execute` raising for a run that fails at a command, stopping a run longer than its timeout, and ending the run when it is cancelled. The tests skip on NOVA before 26.9, which has no routines service, and remove the second robot they create.
- **Regression:** the existing plan/execute, action and routine builder suites stay green.
- **Manual:** one recorded run on a real controller is still outstanding.

## Work Items

- [01 Tracer: run a code-built motion routine](issues/01-tracer-run-code-built-motion-routine.md)
- [03 set_io in routines](issues/03-set-io-in-routines.md)
- [04 Real-controller validation, example and docs](issues/04-real-controller-validation-and-docs.md) (real-controller run pending)
- [05 Plan, start and stop routines through NOVA's command routines API](issues/05-run-routines-through-nova-execution-api.md)

## Out of Scope

- Following the state and markers of a run started with `start_run` beyond its end: NATS-based, a later step (R6.3).
- Manual pause/resume and stepping.
- Synchronized execution across several motion groups; several routines in parallel or chained.
- Exposure via novax (program-run HTTP API). The Service Manager's Routine Execution service (NDX-938) runs routines over HTTP.
- Running routines with the SDK's trajectory execution (movement controllers, `start_on_io`, `pause_on_io`).
- Changes to NDX-844 or its changelog entry.

## Further Notes

- **External dependency.** The command routines API is experimental and needs `wandelbots-api-client` 26.9.0 (dev build `26.9.0+a3248.03b9fa45.517643`). The SDK cannot be released before that client is.
- **The client drops explicit nulls.** The generated client serializes with `exclude_none`, so `motion_group_setup: null`, which declares an I/O-only routine, never reaches NOVA, and `blending: null`, which clears a default, is lost. Both need a client or SDK fix before I/O-only routines and blending resets work. Until then the SDK rejects I/O-only routines with `UnsupportedRoutineCommand` (unit tests); blending resets have no test yet.
- **Earlier dev instance.** On 2026-10-28 runs on the dev instance moved the robot but stayed `RUNNING`. Check this when the instance is back.
