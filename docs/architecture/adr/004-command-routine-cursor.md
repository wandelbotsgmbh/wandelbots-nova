# ADR 004: Execute planned command routines with a `CommandRoutineCursor`; planning stays with the caller

**Status**: Proposed
**Date**: 2026-11-27, revised 2026-12-09
**Authors**:
**Supersedes**: ADR-001 (in part: single protocol owner, layering rule)

## Decision

We will add a `CommandRoutineCursor` to the SDK that **executes** a command routine which
someone else has already planned. Its input is a `PlannedCommandRoutine`: the planned joint
trajectories plus a schedule of what happens where on them. The cursor does not compile a
routine and does not call a planner. The routines service keeps planning, builds the
`PlannedCommandRoutine` and embeds the cursor. Programs run routines through that service
(PR #539), so this decision adds no program-facing API.

The cursor owns its own `executeTrajectory` loop. It reuses the building blocks of
`TrajectoryCursor` (`Intent`, `OperationHandler` and the operation types, `init_movement_gen`,
`TrajectoryExecutionMachine`, `StandstillEstimator`, `ExecutionPolicy`) and neither wraps nor
changes `TrajectoryCursor`.

> In the context of driving command routines from the routines service, facing a planner that
> lives in that service and behaviour the service must keep from the resolver it replaces, we
> chose a cursor that executes a planned routine and leaves planning with the caller, to get
> one execution engine with the SDK's state machine and standstill handling under it,
> accepting a second `executeTrajectory` loop and that programs cannot run a routine
> in-process yet.

Commitments that define the engine:

- **The planned routine is the joint.** A `PlannedCommandRoutine` is a list of **legs** and a
  **schedule**. A leg is one joint trajectory with the TCP and payload it runs with. The
  schedule holds, each at a location: **stops** (the robot stands still and the cursor runs
  that point's waits and outputs in routine order), **outputs set on the fly**, **markers**,
  and where a **pause on IO** becomes active. Locations count commands across all legs:
  motion *i* spans `[i, i+1]`. The type is serialisable.
- **One session, every operation.** A cursor is attached to one planned routine and one motion
  group. Until it is closed it accepts: travel forward or backward to a location, pause,
  change the speed, and stop. A run that goes through without interruption is the same
  session with one travel to the end.
- **A stop is a location.** The cursor travels to a stop's location and the robot stops
  there, wherever that is on the path. Whether a wait ends the blending before it is decided
  by planning (it does: the robot then stands on the taught target). The cursor does not
  rely on it and also stops on a blended curve.
- **Outputs and markers fire on the fly, forward only.** Each start carries only the outputs
  still ahead of the position. On request the cursor instead stops the robot at every output
  and marker and carries the command out there (output mode *at standstill*).
- **Backward travel is motion only.** No outputs, no waits, no markers. It ends at the first
  location of a `set_io` or `wait_for_io` behind the robot and names the commands there; what
  is done about them is the caller's decision. A backward travel that starts at such a
  location passes it. The next forward travel runs everything ahead of the position again,
  and also the commands at the location the robot came back to.
- **Step and run to a location are travels.** A step goes to the next whole location in its
  direction. Run to a location is a forward travel when the location is ahead and a backward
  travel when it is behind. Neither skips a command.
- **Waits run at a stop, client-side.** `wait_for_io` and `wait_for_time` are evaluated by
  the cursor while the robot stands. A wait that times out fails its operation and keeps the
  session, so the caller can repeat it or end the run.
- **Pause on IO has two paths.** Where the controller's own `pause_on_io` covers the
  condition, the cursor uses it and resumes when the condition clears, with `IOPauseDriver`
  (ADR 002). Every other condition is watched by the cursor, which pauses and resumes the
  movement itself. Either way the condition is observed over push only, through
  `IOConditionWatcher`; the cursor never polls the API.
- **Speed changes without a new start.** A speed change is sent on the open connection while
  the robot moves.
- **Several tools.** A change of TCP or payload ends a leg. The cursor runs one leg per
  connection; the robot stands at a leg boundary, and travel across it in either direction
  switches the leg.
- **Controlled stop.** Stop means: pause, wait for standstill, then close the connection and
  unload the trajectory. Cutting the connection is only the fallback when the pause is not
  answered. Whatever ends a session early takes this path.
- **Start at a command.** A session can begin at any stop. The robot must already stand at
  the trajectory's joints there; otherwise the cursor refuses and names the expected joints.
  A collision-free approach is opt-in and is planned by the caller, who hands it over as a
  leading leg.
- **Arrival is judged robustly.** Reports of another trajectory are ignored. A controller
  that reports no execution details at standstill is judged by the joints the robot stands
  at. A motion that ends where it began counts as run once it was seen running or its planned
  duration has passed. An arrival that does not come within the planned duration plus a
  margin fails the operation.
- **Boundary.** The cursor uses trajectory caching and execution, the state stream, and IO
  through an injected interface. It knows no planner, no routines service, no
  `ProgramContext`, no NATS and no global signals. Run states, pause reasons, keepalive and
  the decision about IO after backward travel belong to the caller.

## Forces

- **Programs do not need an in-process engine.** PR #539 lets a program plan and execute a
  routine on a motion group through the routines service. That removes the reason to put the
  whole pipeline into the SDK now.
- **The planner already exists in the service and does more than compile.** It merges
  generated (collision-free) motions with the motions around them, ends the blending before
  a wait, splits a routine by tool, and resolves collision setups, including named ones stored in the
  cell. Moving all of that is a second project.
- **The service replaces a resolver whose robot behaviour is the reference.** That resolver
  stops the robot at every output and marker, moves backward without setting an output, and
  holds a backward motion at an input or output until the user decides.
- **The service has its own `executeTrajectory` driver today.** It does not share the SDK's
  state machine, so the findings behind ADR 002 and ADR 003 would have to be found again
  there.
- **`TrajectoryCursor` is shaped by actions**, which are to be retired: action metadata,
  action-typed events, stepping by action. It has no lossless hook for crossing a location
  and no hook to shape the outputs of each start by direction and position.
- **The controller's IO primitives are narrow.** `pause_on_io` takes one IO and one
  comparator, and it only changes with a start.
- **The controller sets on-the-fly outputs regardless of direction and history.** They fire on
  backward travel and again at the location of a resume (ADR 001) unless the client leaves
  them out of the start.

## Alternatives considered

- **Compile, plan and execute in the SDK, with programs running routines in-process (the ADR
  proposed in PR #537).** It makes the SDK the one place for routines, but it needs the
  service's planning moved first and gives programs a second way to run a routine beside the
  service. Deferred, not refused: planning can move later behind the same
  `PlannedCommandRoutine`.
- **Keep the driver in the routines service.** No SDK work, but a second implementation of
  the execution protocol outside the SDK, without its state machine and standstill handling.
  Rejected.
- **Wrap `TrajectoryCursor`, teach it routines, or first extract a shared protocol core from
  it.** The first leaves routine semantics outside the protocol loop; the other two change
  the path of every `execute()` for a class that retires with actions. Rejected, as in
  PR #537.
- **Let the cursor end the blending before a wait.** Where the robot stops for a wait is a
  property of the plan, and the plan reports an ignored blending as a warning. Rejected; the
  cursor stops where the plan places the stop.
- **Use only the controller's `pause_on_io`.** One mechanism, but no compound conditions.
  Rejected; the controller's pause stays the path for the case it covers.
- **Let the cursor hold the run's state: paused for which reason, keepalive, the pending IO
  decision.** These are the vocabulary of the service's API and differ per caller. Rejected;
  the cursor reports facts and the caller names them.
- **A cursor that executes a planned routine, with its own loop and the shared building
  blocks.** Chosen.

## Consequences

- **Two `executeTrajectory` loops coexist** (`TrajectoryCursor`, `CommandRoutineCursor`).
  This knowingly reopens the fork risk ADR 001 closed. Mitigations: the state machine,
  `Intent`, the operation lifecycle, the initialize handshake and the standstill estimate are
  single-sourced; ADR 001's protocol contract is tested against both cursors; protocol fixes
  land in both until `TrajectoryCursor` retires.
- **`TrajectoryCursor` and `MotionGroup.execute` are unaffected.**
- **The routines service deletes its own driver** and keeps planning, the run's state, the
  API and NATS.
- **The SDK cannot run a routine by itself yet.** There is no `plan` or `execute` on a
  dataset's routine from this decision. Moving compile and plan into the SDK needs a new ADR.
- **`PlannedCommandRoutine` becomes a contract between two repositories.** A change to it
  needs an SDK release before the service can use it.
- **A stop can lie on a blended curve**: a wait with a trigger, and every output and marker in
  the output mode at standstill. This rests on the controller stopping a blended path at the
  requested location in both directions, which an integration test pins.
- **A tool change is a standstill**, and reconnecting takes time there.
- **A pause watched client-side reacts later than the controller's own** (the pushed value
  has to arrive, then the pause request goes out). Accepted for the conditions the controller
  does not cover.
- **Outputs fire once going forward and never going backward.** For routines this improves
  on ADR 001's accepted re-fire at the resume location. After backward travel, outputs ahead
  fire again; a list of outputs to skip is deferred.
- **An output at the location a backward travel ended at is written by the cursor**, at
  standstill, when the robot goes forward from there. The controller does not write an
  output at the location a start begins.
- **Starting at a command does not restore IO.** Outputs of the skipped commands stay as
  they are.
- **Deferred:** planning in the SDK, a program-facing API, a skip list for outputs, routines
  over several motion groups, moving action lists onto this engine and retiring
  `TrajectoryCursor`'s loop.

## References

- [ADR 001](./001-merge-movement-controllers-into-trajectory-cursor.md): single protocol
  owner and layering rule, superseded here in part; its protocol contract is reused as tests.
- [ADR 002](./002-io-pause-is-resumable.md): a controller-side IO pause is resumed, which the
  single-IO path of pause on IO relies on.
- [ADR 003](./003-trajectory-state-machine-armed-transient-rest.md): the state machine both
  cursors share.
- PR [#537](https://github.com/wandelbotsgmbh/wandelbots-nova/pull/537): the ADR this record
  is an alternative to. It numbers itself 002, which ADR 002 above also uses.
- PR [#539](https://github.com/wandelbotsgmbh/wandelbots-nova/pull/539): programs plan and
  execute command routines through the routines service.
- `nova/cell/movement_controller/trajectory_cursor.py`, `trajectory_state_machine.py`,
  `standstill.py`, `policy.py`: the reused building blocks.
- `nova/command_routines/`: the routine builders, where the engine will live.
