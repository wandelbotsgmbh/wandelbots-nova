"""State machine for trajectory execution lifecycle.

Provides a reusable :class:`TrajectoryExecutionMachine` that encapsulates the
state handling logic shared across movement controllers (``move_forward``,
``TrajectoryCursor``, …).

The machine processes :class:`~nova.api.models.MotionGroupState` updates and
determines trajectory execution state transitions — including forward/backward
movement, pauses and trajectory completion — in a single, testable place.

State diagram (``ss`` = standstill)::

    idle ──queue_start──→ pending ──start──→ armed ──RUNNING──→ executing
    idle ──start──→ armed                     (expect_start + start at once)
                      │                   │
                      │ parked PAUSED_BY_USER, stale terminal: stay
                      │
    executing ──ended+ss──→ ended        executing ──paused+ss──→ paused
    executing ──ended─────→ ending ──ss──→ ended
    executing ──paused────→ pausing ──ss──→ paused

    ending / pausing ──RUNNING──→ executing      (never settled)
    pausing ──ended──→ ending | ended            (pause overran the end)

    paused(IO)   ──RUNNING──→ executing          (observed resume)
    paused(USER) ──RUNNING──→ error              (no start was issued)
    ended        ──RUNNING──→ error

    paused / ended ──start──→ armed

    Any state may transition to ``error`` via :meth:`fail`.

Three regimes decide how a frame is read:

* **armed** — a start was issued but the robot has not moved yet. The
  controller publishes the *parked* shape (``PAUSED_BY_USER`` at standstill,
  level-based since robotics/wbr!2262) from initialization until motion begins,
  and re-publishes the terminal state a resume was started out of
  (``PAUSED_ON_IO``, ``END_OF_TRAJECTORY``) for a few cycles. Neither is a
  pause or a completion; ``armed`` waits for ``RUNNING``. Only a pause this
  machine was told about (:meth:`request_pause`), a parked frame after the
  robot was seen leaving standstill, or a fresh IO pause are real pauses here.
* **transient** (``ending`` / ``pausing``) — a terminal discriminator was seen
  while the robot was still moving; standstill concludes it. A ``RUNNING``
  frame in a transient state means the controller never settled (a stale
  pause frame at motion start, or a re-armed execution) and returns the
  machine to ``executing``: waiting for standstill would either hang or
  conclude the wrong thing at the next standstill flicker.
* **rest** (``paused`` / ``ended``) — the operation is resolved and standstill
  was confirmed. ``RUNNING`` here without a start from this machine is a
  contradiction: for a user pause or a finished trajectory the machine goes to
  ``error`` with :attr:`failure_reason` set, under every policy (nobody but this
  cursor may resume or restart, ADR 003 §3); for an IO pause it follows the wire
  (a controller that resumes an IO pause by itself is conceivable, ADR 002).

"Standstill" in all rules is the decision of a
:class:`~nova.cell.movement_controller.standstill.StandstillEstimator`, not the raw
flag: the flag currently flickers at rest. With the default
:meth:`StandstillConfig.passthrough` the two are the same.

``pending`` precedes ``armed`` when the owner queues an operation before its
command is on the wire (:meth:`expect_start`): frames seen then cannot belong to
the start, so nothing concludes.

The consumer guarantees that :meth:`arm` (``start``) is sent *before* the frame
that follows a new movement command is processed; "still at rest when RUNNING
arrives" therefore means "no start was issued".

The ``ss`` edges out of ``ending`` and ``pausing`` fire on any standstill
frame, **with or without an ``execute`` block**: RAE publishes the execute
state level-based, but controllers older than wbr!2262 drop the block the
instant the robot settles, leaving bare standstill frames as the only
completion signal. A bare standstill never concludes anything from ``armed``
or ``executing`` — without a terminal discriminator there is nothing to
conclude. See this package's README for the full wire behaviour.

Example::

    machine = TrajectoryExecutionMachine()
    machine.arm()

    async for state in motion_group_states:
        result = machine.process_motion_state(state)

        if result.location is not None:
            update_location(result.location)

        if machine.is_error:
            raise RuntimeError(machine.failure_reason)
        if machine.is_ended:
            break
        if machine.is_paused:
            handle_pause()
"""

from __future__ import annotations

import logging
from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum, auto

from statemachine import State, StateMachine

from nova import api
from nova.cell.movement_controller.standstill import (
    StandstillConfig,
    StandstillEstimator,
    StandstillReading,
)

logger = logging.getLogger(__name__)

# How far the commanded location must leave where the start found it to count as
# progress. The location is a commanded value, not a measurement, so any change is real.
_COMMANDED_PROGRESS_EPSILON = 1e-9

_TERMINAL_STATES = (
    api.models.TrajectoryEnded,
    api.models.TrajectoryPausedByUser,
    api.models.TrajectoryPausedOnIO,
)


class PauseReason(Enum):
    """Why the controller holds an execution in ``pausing``/``paused``.

    ``USER``: a ``PauseMovementRequest`` (or a stopped execution — the wire has no
    separate kind for it). ``IO``: the ``pause_on_io`` condition attached to the
    start became true. Both are resumed with a new ``StartMovementRequest``; the
    controller never resumes an IO pause by itself, even after the condition
    clears (measured 2026-09-03, see
    docs/architecture/incoming/pause-on-signal-evaluation.md).
    """

    USER = auto()
    IO = auto()


TrajectoryState = (
    api.models.TrajectoryRunning
    | api.models.TrajectoryEnded
    | api.models.TrajectoryPausedByUser
    | api.models.TrajectoryPausedOnIO
    | api.models.TrajectoryWaitForIO
    | None
)


# ---------------------------------------------------------------------------
# Result type returned by process_motion_state
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class StateUpdate:
    """Result of processing a single :class:`~nova.api.models.MotionGroupState`.

    Attributes:
        location: Updated trajectory location (``None`` when no
            :class:`~nova.api.models.TrajectoryDetails` were present).
        has_execute: ``True`` when the ``execute`` field was set on the
            incoming :class:`~nova.api.models.MotionGroupState`.
        state_changed: ``True`` when the machine transitioned to a
            different state during this processing step.
        previous_state_id: Identifier of the state *before* this step.
        current_state_id: Identifier of the state *after* this step.
        other_trajectory: ``True`` when the frame reports a trajectory other than
            the tracked one; it was ignored entirely.
    """

    location: float | None = None
    has_execute: bool = False
    state_changed: bool = False
    previous_state_id: str = ""
    current_state_id: str = ""
    other_trajectory: bool = False

    @property
    def skip(self) -> bool:
        """Convenience — ``True`` when the state carried no useful information."""
        return not self.has_execute and not self.state_changed


# ---------------------------------------------------------------------------
# State machine
# ---------------------------------------------------------------------------


class TrajectoryExecutionMachine(StateMachine):
    """Finite-state machine for a single trajectory execution lifecycle.

    **States**

    ============  =============================================================
    ``idle``       No trajectory active — waiting for :meth:`arm`.
    ``armed``      Start issued, robot not yet moving. The controller's parked
                   ``PAUSED_BY_USER`` frames and the re-published terminal
                   state of the stop a resume leaves (same kind, same
                   location) are expected here and change nothing.
    ``executing``  Robot is moving (``TrajectoryRunning``).
    ``ending``     ``TrajectoryEnded`` received but robot not yet at standstill.
    ``pausing``    ``TrajectoryPausedByUser`` or ``TrajectoryPausedOnIO``
                   received, not yet at standstill.
    ``paused``     Robot paused and at standstill — may :meth:`arm` again.
                   :attr:`pause_reason` tells a user pause from an IO pause.
    ``ended``      Trajectory finished **and** robot at standstill.
    ``error``      A frame contradicted the state the machine was in (see
                   :attr:`failure_reason`), or :meth:`fail` was called.
    ============  =============================================================

    **External commands**

    * :meth:`arm` (event ``start``) — begin (or resume) execution. A resume
      ignores frames repeating the terminal state it leaves until a different
      frame arrives, so they are not mistaken for a new completion.
    * :meth:`request_pause` — this machine's owner sent a pause request; the
      next parked-looking frame is a real pause even before the robot moved.
    * ``fail`` — signal an error from any non-terminal state.

    All trajectory-state transitions are triggered internally by
    :meth:`process_motion_state`. The owner must send ``start`` for a new
    movement command *before* processing the frames that follow it; the
    rest-state rules rely on it.
    """

    # -- States ---------------------------------------------------------------

    idle = State(initial=True)
    pending = State()
    armed = State()
    executing = State()
    ending = State()
    pausing = State()
    paused = State()
    ended = State()
    error = State(final=True)

    # -- External commands ----------------------------------------------------

    queue_start = (
        idle.to(pending)
        | paused.to(pending)
        | ended.to(pending)
        | pending.to(pending, internal=True)
    )
    start = idle.to(armed) | paused.to(armed) | ended.to(armed) | pending.to(armed)

    fail = (
        idle.to(error)
        | pending.to(error)
        | armed.to(error)
        | executing.to(error)
        | ending.to(error)
        | pausing.to(error)
        | paused.to(error)
        | ended.to(error)
    )

    # -- Internal transitions (triggered by process_motion_state) -------------

    _keep_pending = pending.to(pending, internal=True)
    # The controller moves before our start went out: follow the wire.
    _begin_executing_while_pending = pending.to(executing)

    _keep_armed = armed.to(armed, internal=True)
    _begin_executing = armed.to(executing)
    _end_while_armed = armed.to(ended)
    _begin_ending_while_armed = armed.to(ending)
    _pause_while_armed = armed.to(paused)
    _begin_pausing_while_armed = armed.to(pausing)

    _keep_executing = executing.to(executing, internal=True)

    _end_immediately = executing.to(ended)
    _begin_ending = executing.to(ending)

    _pause_immediately = executing.to(paused)
    _begin_pausing = executing.to(pausing)

    _end_after_standstill = ending.to(ended)
    _keep_ending = ending.to(ending, internal=True)
    _resume_from_ending = ending.to(executing)

    _pause_after_standstill = pausing.to(paused)
    _keep_pausing = pausing.to(pausing, internal=True)
    _resume_from_pausing = pausing.to(executing)
    _end_from_pausing = pausing.to(ended)
    _begin_ending_from_pausing = pausing.to(ending)

    # An IO pause the controller resumed without a start from this machine
    # (another client, or a controller that clears it by itself): follow the wire.
    _resume_observed = paused.to(executing)
    # The controller did not take up a resume start (see abandon_start).
    _start_not_taken_up = armed.to(paused)

    # -- Instance state -------------------------------------------------------

    def __init__(
        self,
        standstill: StandstillConfig | None = None,
        *,
        strict: bool = True,
        trajectory: str | None = None,
        prismatic_joints: Sequence[bool] | None = None,
    ) -> None:
        """Create a machine.

        Args:
            standstill: How the ``standstill`` flag is debounced (see
                :mod:`~nova.cell.movement_controller.standstill`). Defaults to
                :meth:`StandstillConfig.passthrough` — the raw flag.
            prismatic_joints: Per joint, whether it is prismatic; lets the
                estimator compare measured joints in their own unit. ``None``
                (unknown) disables joint evidence.
            strict: ``PAUSED_ON_IO`` although the start carried no ``pause_on_io``
                condition moves the machine to ``error``. When ``False`` it logs a
                warning and follows the controller (which holds the robot either
                way). ``RUNNING`` in ``paused(USER)`` or ``ended`` fails regardless.
            trajectory: Id of the tracked trajectory.  Frames that report another
                trajectory are ignored entirely — neither their execute state nor
                their ``standstill`` says anything about this execution.  ``None``
                treats every frame as the tracked trajectory's.
        """
        self._trajectory = trajectory
        self.strict = strict
        self._estimator = StandstillEstimator(standstill, prismatic_joints)
        self.last_reading: StandstillReading | None = None
        self.location: float | None = None
        self.pause_reason: PauseReason | None = None
        self.failure_reason: str | None = None
        self.failed_frame: api.models.MotionGroupState | None = None
        self._moved = False
        # (trajectory, location) of the first frame after the start; see
        # _track_commanded_progress.
        self._start_anchor: tuple[str, float] | None = None
        self._pause_requested = False
        # (state kind, location) of the last terminal frame seen, and the one a
        # resume must ignore while the controller still re-publishes it.
        self._last_terminal: tuple[type, float] | None = None
        self._stale_terminal: tuple[type, float] | None = None
        # Execution context of the operation being prepared / armed.
        self._pause_on_io_armed: bool | None = None
        self._accept_repeated_terminal = False
        # The rest state a start left (PauseReason.IO for a resume out of an IO pause).
        self.resuming_from: PauseReason | str | None = None
        self._prepared_from: State | None = None
        super().__init__()

    def _active_configuration_id(self) -> str:
        """String id for the active configuration (uses :attr:`StateChart.configuration`)."""
        cfg = self.configuration
        if not cfg:
            return ""
        if len(cfg) == 1:
            return next(iter(cfg)).id
        return ",".join(s.id for s in cfg)

    # -- Public API -----------------------------------------------------------

    def expect_start(
        self,
        *,
        pause_requested: bool = False,
        accept_repeated_terminal: bool = False,
        pause_on_io_armed: bool | None = None,
    ) -> None:
        """Record the operation the owner is about to command (event ``queue_start``).

        ``pending`` interprets nothing: the start has not been sent, so no frame can
        belong to it. :meth:`start` (or :meth:`arm`) follows once it is on the wire.
        Arguments as for :meth:`arm`.
        """
        self.send("queue_start")
        # Assigned, not ORed: a forward that replaces a pause before the pause went
        # out must not inherit it (a pause replacing a movement passes True itself).
        self._pause_requested = pause_requested
        self._accept_repeated_terminal = accept_repeated_terminal
        self._pause_on_io_armed = pause_on_io_armed

    def arm(
        self,
        *,
        pause_requested: bool = False,
        accept_repeated_terminal: bool = False,
        pause_on_io_armed: bool | None = None,
    ) -> None:
        """Begin or resume execution (sends ``start``).

        From ``pending`` the context recorded by :meth:`expect_start` is kept and the
        arguments are added to it; from rest this is ``expect_start`` + ``start`` at once.

        A start out of ``ended``/``paused`` ignores frames that repeat the terminal
        state it leaves — same kind at the same location — until any different
        frame arrives: level-based controllers keep re-publishing the previous
        stop until they take up the new command, and those frames belong to the
        old operation. A genuine new terminal state is always preceded by a
        different frame (``WAIT_FOR_IO`` or ``RUNNING``), which lifts the filter —
        including a start issued at the very end of the trajectory.

        Args:
            pause_requested: The operation being armed for is itself a pause (the
                owner paused before the machine ever left rest), so the parked
                frame concludes it — see :meth:`request_pause`.
            accept_repeated_terminal: The owner knows the command has nowhere to
                go (a forward at the end, a backward at the start, a target equal
                to the current location): the repeated terminal state *is* the
                genuine outcome, so it concludes the operation at once instead of
                waiting for the controller's ``WAIT_FOR_IO`` to lift the filter.
            pause_on_io_armed: Whether the start carries a ``pause_on_io``
                condition. ``False`` makes a ``PAUSED_ON_IO`` frame a contradiction;
                ``None`` (unknown) accepts it.
        """
        from_pending = self.current_state == self.pending
        pending_pause = self._pause_requested if from_pending else False
        self.send("start")
        self._pause_requested = pending_pause or pause_requested
        if from_pending:
            accept_repeated_terminal = accept_repeated_terminal or self._accept_repeated_terminal
            if pause_on_io_armed is None:
                pause_on_io_armed = self._pause_on_io_armed
        self._pause_on_io_armed = pause_on_io_armed
        self._accept_repeated_terminal = False
        if accept_repeated_terminal:
            self._stale_terminal = None

    def note_superseding_start(self, *, pause_on_io_armed: bool | None) -> None:
        """A movement start replaced the tracked one while the robot moves or stops.

        The machine stays where it is (the new start continues the same execution),
        but whether a ``PAUSED_ON_IO`` frame is expected now follows the new start:
        a ``forward(pause_on_io=...)`` that supersedes a start without a condition
        makes the controller's IO pause the expected outcome. Arguments as for
        :meth:`arm`.
        """
        self._pause_on_io_armed = pause_on_io_armed

    def abandon_start(self) -> None:
        """The controller did not take up the start: return to the rest state it left.

        Only for a resume out of an IO pause that is still ``armed`` on the old
        ``PAUSED_ON_IO`` frames; the next :meth:`arm` filters them again.
        """
        if not self.is_waiting_on_stale_terminal or self.resuming_from is not PauseReason.IO:
            raise RuntimeError("abandon_start() needs a resume armed on the old IO pause")
        self.pause_reason = PauseReason.IO
        self._start_not_taken_up()

    def conclude_at_rest(self, location: float, *, ended: bool) -> None:
        """The owner saw the robot stand at ``location`` and concludes the operation itself.

        For a controller that reports no trajectory once the robot stands: no frame brings
        the machine to rest then, and it would read the next start as part of the motion
        that is over. A frame that reports this stop late, after the next start, would
        conclude that start where it began.

        The machine takes the rest state the controller would have reported, ``ended``
        or paused by user, and remembers it as the terminal state the next start leaves.
        Without an operation in progress nothing happens.
        """
        state = self.current_state
        if state not in (self.armed, self.executing, self.ending, self.pausing):
            return
        # ``ending`` has seen the end of the trajectory already.
        ended = ended or state == self.ending
        self.location = location
        if ended:
            self._last_terminal = (api.models.TrajectoryEnded, location)
            if state == self.armed:
                self._end_while_armed()
            elif state == self.executing:
                self._end_immediately()
            elif state == self.ending:
                self._end_after_standstill()
            else:
                self._end_from_pausing()
            return
        self._last_terminal = (api.models.TrajectoryPausedByUser, location)
        self.pause_reason = PauseReason.USER
        if state == self.armed:
            self._pause_while_armed()
        elif state == self.executing:
            self._pause_immediately()
        else:
            self._pause_after_standstill()

    def request_pause(self) -> None:
        """Record that the owner sent a pause request.

        A ``PAUSED_BY_USER`` frame at standstill is then a real pause even while
        ``armed``, where it would otherwise be read as the parked pre-motion shape.
        """
        self._pause_requested = True

    def _is_other_trajectory(self, state: api.models.MotionGroupState) -> bool:
        details = state.execute.details if state.execute is not None else None
        return (
            self._trajectory is not None
            and isinstance(details, api.models.TrajectoryDetails)
            and details.trajectory != self._trajectory
        )

    def process_motion_state(self, state: api.models.MotionGroupState) -> StateUpdate:
        """Feed a :class:`~nova.api.models.MotionGroupState` into the machine.

        This is the **main entry point** for movement controllers.  It
        inspects the incoming state, fires the appropriate internal
        transition and returns a :class:`StateUpdate` describing what
        happened.

        Every rule that reads "standstill" reads the estimator's debounced
        decision (:attr:`last_reading`), not the raw flag.

        Args:
            state: The latest motion-group state from the API stream.

        Returns:
            A :class:`StateUpdate` with location, execute presence and
            transition information.
        """
        previous_state_id: str = self._active_configuration_id()
        if self._is_other_trajectory(state):
            # Since NOVA 26.8 the first frames after a new trajectory is initialized
            # can still report the previous one — running, or braking from a cancelled
            # execution.  Read as ours, they put the machine into `executing` (or
            # marked it as moved) before our trajectory parked at its start, and that
            # parked frame then concluded a pause by user.
            return StateUpdate(
                other_trajectory=True,
                previous_state_id=previous_state_id,
                current_state_id=previous_state_id,
            )
        has_execute = state.execute is not None
        location: float | None = None

        reading = self._estimator.update(state)
        self.last_reading = reading
        at_rest = reading.at_rest
        if reading.jitter is not None and self._on_jitter(state, reading):
            return self._update(None, has_execute, previous_state_id)

        if not has_execute:
            # No execute details on this frame. Current controllers drop the
            # trajectory `execute` block the instant the robot settles
            # (robotics/wbr MotionPointGenerator removes the provider on
            # END_OF_TRAJECTORY/USER_PAUSED, not only on STOPPED — slated to
            # change with wbr!2262), so a bare standstill can be the only
            # completion signal we ever receive. When we are already waiting
            # for standstill (`ending` / `pausing`), honour it: the
            # discriminator was already seen on the transition into that
            # state. Otherwise there is nothing to conclude from the frame.
            if at_rest:
                if self.current_state == self.ending:
                    self._end_after_standstill()
                elif self.current_state == self.pausing:
                    self._pause_after_standstill()
            return self._update(None, False, previous_state_id)

        # Execute *is* present ------------------------------------------------
        assert state.execute is not None  # mypy
        if isinstance(state.execute.details, api.models.TrajectoryDetails):
            location = state.execute.details.location
            self.location = location
            trajectory_state = state.execute.details.state

            terminal = (
                (type(trajectory_state), location)
                if isinstance(trajectory_state, _TERMINAL_STATES)
                else None
            )
            if self.current_state == self.armed:
                self._track_commanded_progress(state.execute.details)

            if self.current_state == self.pending:
                # The start is not on the wire yet: every frame still belongs to
                # the previous operation (or the parked trajectory).
                if terminal is not None:
                    self._last_terminal = terminal
                if isinstance(trajectory_state, api.models.TrajectoryRunning):
                    logger.warning(
                        "Controller reports RUNNING at location %s before the start was sent; "
                        "following it",
                        location,
                    )
                    self._begin_executing_while_pending()
                else:
                    self._keep_pending()
                return self._update(location, True, previous_state_id)

            if self._stale_terminal is not None:
                # A pause the owner requested is concluded by the very frame a
                # resume would otherwise ignore.
                requested_pause = self._pause_requested and isinstance(
                    trajectory_state, api.models.TrajectoryPausedByUser
                )
                if terminal == self._stale_terminal and not requested_pause:
                    if self.current_state == self.armed:
                        self._keep_armed()
                    return self._update(location, True, previous_state_id)
                # Anything else proves the controller has moved on from the
                # terminal state the current start was issued out of.
                self._stale_terminal = None
            if terminal is not None:
                self._last_terminal = terminal

            if isinstance(
                trajectory_state, api.models.TrajectoryPausedOnIO
            ) and self.current_state in (self.armed, self.executing, self.pausing):
                if self._pause_on_io_armed is False and self._unexpected_io_pause(state):
                    return self._update(location, True, previous_state_id)

            if self.current_state == self.armed:
                self._handle_armed(trajectory_state, state, at_rest=at_rest)
            elif self.current_state == self.executing:
                self._handle_executing(trajectory_state, standstill=at_rest)
            elif self.current_state == self.ending:
                self._handle_ending(trajectory_state, standstill=at_rest)
            elif self.current_state == self.pausing:
                self._handle_pausing(trajectory_state, standstill=at_rest)
            elif self.current_state in (self.paused, self.ended):
                self._handle_at_rest(trajectory_state, state)

        return self._update(location, True, previous_state_id)

    def _update(
        self, location: float | None, has_execute: bool, previous_state_id: str
    ) -> StateUpdate:
        current_id = self._active_configuration_id()
        return StateUpdate(
            location=location,
            has_execute=has_execute,
            state_changed=current_id != previous_state_id,
            previous_state_id=previous_state_id,
            current_state_id=current_id,
        )

    def _on_jitter(self, state: api.models.MotionGroupState, reading: StandstillReading) -> bool:
        """Report a debounced flicker; returns ``True`` when it failed the machine."""
        if self.current_state in (self.idle, self.error):
            return False
        description = (
            f"standstill flag flickered ({reading.jitter} run ignored, decision "
            f"at_rest={reading.at_rest}) at location {self.location} while "
            f"'{self._active_configuration_id()}'"
        )
        if self._estimator.config.strict:
            self.failure_reason = description
            self.failed_frame = state
            self.fail()
            return True
        logger.info("Ignored %s", description)
        return False

    def _unexpected_io_pause(self, state: api.models.MotionGroupState) -> bool:
        """``PAUSED_ON_IO`` although the start carried no ``pause_on_io``.

        Returns ``True`` when it failed the machine; otherwise the frame is
        followed as an IO pause (the controller holds the robot either way).
        """
        description = (
            f"controller reports TrajectoryPausedOnIO at location {self.location} but the "
            f"start carried no pause_on_io condition (execution "
            f"'{self._active_configuration_id()}')"
        )
        if self.strict:
            self.failure_reason = description
            self.failed_frame = state
            self.fail()
            return True
        logger.warning("%s; following the controller", description)
        return False

    # -- Convenience properties -----------------------------------------------

    @property
    def is_idle(self) -> bool:
        return self.current_state == self.idle

    @property
    def is_pending(self) -> bool:
        return self.current_state == self.pending

    @property
    def is_armed(self) -> bool:
        return self.current_state == self.armed

    @property
    def is_waiting_on_stale_terminal(self) -> bool:
        """``armed`` and so far only the stop the start left was reported."""
        return self.current_state == self.armed and self._stale_terminal is not None

    @property
    def is_executing(self) -> bool:
        return self.current_state == self.executing

    @property
    def is_ending(self) -> bool:
        return self.current_state == self.ending

    @property
    def is_pausing(self) -> bool:
        return self.current_state == self.pausing

    @property
    def is_paused(self) -> bool:
        return self.current_state == self.paused

    @property
    def is_paused_on_io(self) -> bool:
        """``True`` while the controller holds an IO pause (``pausing`` or ``paused``)."""
        return (
            self.current_state in (self.pausing, self.paused)
            and self.pause_reason is PauseReason.IO
        )

    @property
    def is_ended(self) -> bool:
        return self.current_state == self.ended

    @property
    def is_error(self) -> bool:
        return self.current_state == self.error

    @property
    def is_terminal(self) -> bool:
        """``True`` when in a final state (ended or error)."""
        return self.current_state in (self.ended, self.error)

    @property
    def is_waiting_for_standstill(self) -> bool:
        """``True`` when trajectory ended or paused but robot still decelerating."""
        return self.current_state in (self.ending, self.pausing)

    # -- Logging callbacks (python-statemachine hooks) ------------------------

    def on_queue_start(self, source: State) -> None:
        if source != self.pending:
            self._prepared_from = source
            self._pause_requested = False
            self._accept_repeated_terminal = False
            self._pause_on_io_armed = None

    def on_start(self, source: State) -> None:
        # Level-based publishing (robotics/wbr!2262) keeps re-publishing the
        # terminal state of the previous stop until the controller has taken up
        # the new command. Resuming from `ended`/`paused` therefore first sees
        # the old END_OF_TRAJECTORY / PAUSED_* frames again; concluding the new
        # operation from them would report it finished at its start. They are
        # told apart from a genuine new terminal state by identity: same kind at
        # the same location as the state we are leaving. A start out of
        # `pending` leaves the rest state `expect_start` left.
        left = self._prepared_from if source == self.pending else source
        self._prepared_from = None
        from_rest = left in (self.ended, self.paused)
        self._stale_terminal = self._last_terminal if from_rest else None
        if left == self.paused:
            self.resuming_from = self.pause_reason
        elif left == self.ended:
            self.resuming_from = "ended"
        else:
            self.resuming_from = None

    def on_enter_pending(self) -> None:
        logger.debug("Trajectory state machine → pending (start not sent yet)")

    def on_enter_armed(self) -> None:
        self._moved = False
        self._start_anchor = None
        self.pause_reason = None
        logger.debug("Trajectory state machine → armed (waiting for motion)")

    def on_enter_executing(self) -> None:
        self.pause_reason = None
        logger.debug("Trajectory state machine → executing")

    def on_enter_ending(self) -> None:
        logger.debug("Trajectory state machine → ending (waiting for standstill)")

    def on_enter_pausing(self) -> None:
        logger.debug("Trajectory state machine → pausing (waiting for standstill)")

    def on_enter_paused(self) -> None:
        logger.debug("Trajectory state machine → paused (%s)", self.pause_reason)

    def on_enter_ended(self) -> None:
        logger.debug("Trajectory state machine → ended")

    def on_enter_error(self) -> None:
        logger.error("Trajectory state machine → error: %s", self.failure_reason)

    # -- Private helpers ------------------------------------------------------

    def _handle_armed(
        self,
        trajectory_state: TrajectoryState,
        state: api.models.MotionGroupState,
        *,
        at_rest: bool,
    ) -> None:
        """Wait for motion; the parked shape is a no-op (stale terminals never get here)."""
        match trajectory_state:
            case api.models.TrajectoryRunning():
                self._begin_executing()

            case api.models.TrajectoryEnded():
                if at_rest:
                    self._end_while_armed()
                else:
                    self._begin_ending_while_armed()

            case api.models.TrajectoryPausedOnIO():
                # No parked look-alike exists for PAUSED_ON_IO: the controller only
                # reports it after a start armed with pause_on_io, also when the
                # condition already held at the start and the robot never moved.
                self.pause_reason = PauseReason.IO
                if at_rest:
                    self._pause_while_armed()
                else:
                    self._begin_pausing_while_armed()

            case api.models.TrajectoryPausedByUser():
                # Only commanded progress proves the start was taken up (see
                # _track_commanded_progress): before it, PAUSED_BY_USER is the
                # parked shape whatever the standstill flag says. A flicker of the
                # flag there concluded a "pause" at the start location and failed
                # one-shot executions (real cell 2026-09-30; CI on NOVA 26.8.1).
                if not at_rest:
                    # The robot is leaving standstill; the discriminator flips to
                    # RUNNING one cycle later (measured 2026-09-16).
                    self._keep_armed()
                elif self._moved or self._pause_requested:
                    self.pause_reason = PauseReason.USER
                    self._pause_while_armed()
                else:
                    # The parked pre-motion shape (robotics/wbr!2262).
                    self._keep_armed()

            case _:
                # WAIT_FOR_IO (start_on_io holding the robot) / unknown: not moving yet.
                self._keep_armed()

    def _track_commanded_progress(self, details: api.models.TrajectoryDetails) -> None:
        """Set :attr:`_moved` once the commanded location leaves where the start found it.

        The location is what the controller *commands*, not an observation: it
        advances only once the controller executes the start. Anchoring on the first
        frame instead of comparing with 0 also covers a resume from mid-trajectory.
        A frame of another trajectory (a stale frame of the previous execution on a
        shared stream) re-anchors instead of counting as progress.
        """
        anchor = self._start_anchor
        if anchor is None or anchor[0] != details.trajectory:
            self._start_anchor = (details.trajectory, details.location)
        elif abs(details.location - anchor[1]) > _COMMANDED_PROGRESS_EPSILON:
            self._moved = True

    def _handle_executing(self, trajectory_state: TrajectoryState, *, standstill: bool) -> None:
        """Determine the right transition while in ``executing`` state."""
        match trajectory_state:
            case api.models.TrajectoryEnded():
                if standstill:
                    self._end_immediately()
                else:
                    self._begin_ending()

            case api.models.TrajectoryPausedByUser() | api.models.TrajectoryPausedOnIO():
                # An IO pause is a suspended execution, not completion: the
                # controller holds it (level-based, re-published every step) until
                # a new start arrives. Treating it as ``ended`` made execute()
                # return mid-trajectory (docs/architecture/adr/002-io-pause-is-resumable.md).
                self.pause_reason = self._reason_of(trajectory_state)
                if standstill:
                    self._pause_immediately()
                else:
                    self._begin_pausing()

            case _:
                # RUNNING / WAIT_FOR_IO / unknown — stay executing. A standstill
                # flag on a RUNNING frame is jitter, not a completion.
                self._keep_executing()

    def _handle_ending(self, trajectory_state: TrajectoryState, *, standstill: bool) -> None:
        match trajectory_state:
            case api.models.TrajectoryRunning():
                logger.warning(
                    "Controller reports RUNNING at location %s while the trajectory was ending; "
                    "resuming execution tracking",
                    self.location,
                )
                self._resume_from_ending()
            case _:
                if standstill:
                    self._end_after_standstill()
                else:
                    self._keep_ending()

    def _handle_pausing(self, trajectory_state: TrajectoryState, *, standstill: bool) -> None:
        match trajectory_state:
            case api.models.TrajectoryRunning():
                # The pause never settled: a stale PAUSED_BY_USER at motion start,
                # or the controller re-armed. Waiting for standstill here would
                # hang, or conclude a "pause" at the next standstill flicker.
                self._resume_from_pausing()
            case api.models.TrajectoryEnded():
                if standstill:
                    self._end_from_pausing()
                else:
                    self._begin_ending_from_pausing()
            case api.models.TrajectoryPausedByUser() | api.models.TrajectoryPausedOnIO():
                self.pause_reason = self._reason_of(trajectory_state)
                if standstill:
                    self._pause_after_standstill()
                else:
                    self._keep_pausing()
            case _:
                if standstill:
                    self._pause_after_standstill()
                else:
                    self._keep_pausing()

    def _handle_at_rest(
        self, trajectory_state: TrajectoryState, state: api.models.MotionGroupState
    ) -> None:
        """``paused`` / ``ended``: the owner sends ``start`` before any frame of a new movement."""
        if self.current_state == self.paused:
            match trajectory_state:
                case api.models.TrajectoryRunning():
                    if self.pause_reason is PauseReason.IO:
                        self._resume_observed()
                    else:
                        self._contradiction(state, trajectory_state)
                case api.models.TrajectoryPausedByUser() | api.models.TrajectoryPausedOnIO():
                    # A user pause turns into an IO pause when the condition
                    # (re)starts being evaluated while the robot stands, e.g.
                    # after the bus-IO service came back (measured).
                    self.pause_reason = self._reason_of(trajectory_state)
                case api.models.TrajectoryEnded():
                    logger.warning(
                        "Controller reports END_OF_TRAJECTORY at location %s while paused",
                        self.location,
                    )
        else:
            match trajectory_state:
                case api.models.TrajectoryRunning():
                    self._contradiction(state, trajectory_state)
                case api.models.TrajectoryPausedOnIO():
                    logger.warning(
                        "Controller reports PAUSED_ON_IO at location %s after the trajectory ended",
                        self.location,
                    )

    def _contradiction(
        self, state: api.models.MotionGroupState, trajectory_state: TrajectoryState
    ) -> None:
        """The robot moves at rest without a start from this machine: ``error``.

        Not a policy knob (ADR 003 §3): following the wire here would let a robot
        run untracked to the end while the operation is already resolved.
        """
        self.failure_reason = (
            f"controller reports {type(trajectory_state).__name__} at location {self.location} "
            f"(standstill={state.standstill}) while the execution is "
            f"'{self._active_configuration_id()}' "
            "and no start was issued"
        )
        self.failed_frame = state
        self.fail()

    @staticmethod
    def _reason_of(trajectory_state: TrajectoryState) -> PauseReason:
        return (
            PauseReason.IO
            if isinstance(trajectory_state, api.models.TrajectoryPausedOnIO)
            else PauseReason.USER
        )
