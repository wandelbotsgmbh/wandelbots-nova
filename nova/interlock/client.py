"""NATS-backed robot↔robot interlock.

Replaces a PLC-based robot interlock handshake with NATS JetStream KV as the
atomic locking layer.  The mapping to a typical PLC implementation:

=================================  ===============================================
PLC handshake                      here
=================================  ===============================================
request bit per shared zone        :meth:`InterlockClient.acquire`
grant / acknowledge from the PLC   the KV ``create`` succeeding
partner-clear signal               (not modelled — see "Single-stage" below)
release bit                        :meth:`InterlockClient.release`
shared interlock table in the PLC  the KV bucket ``nova_cells_{cell}_interlocks``
one call requesting all zones      one :meth:`acquire` over the whole slot set
=================================  ===============================================

**Single-stage.**  A PLC interlock usually arbitrates a *reservation* and
separately broadcasts a *position-derived clearance*; a robot has to wait on
both.  Here the KV entry is the reservation *and* the occupancy: it exists
exactly while a robot is inside, because it is created before the move and
deleted after the retreat.  That collapses the handshake into one atomic
operation.

    The cost is that a crashed holder leaves the lock held.  That is deliberate:
    a stuck lock stops a robot (safe), whereas a lock that expires while a robot
    is physically still in the zone is a collision (unsafe).  There is therefore
    **no TTL by default**.  Use :meth:`InterlockOperator.inspect` to find stale
    locks and :meth:`InterlockOperator.force_release` to clear one, after
    confirming the robot is physically clear.

    The same fail-to-wait rule governs program failures: :meth:`hold` releases
    only on a **clean** exit of the guarded block.  On an exception or a
    cancellation the robot may have decelerated to a stop *inside* the zone, so
    the locks are kept.  Recovery is :meth:`release_all` once the robot is back
    in a position known to be clear (e.g. at home, where a robot program
    typically releases everything at its start), or an operator
    :meth:`InterlockOperator.force_release`.

**Who may do what.**  A robot program acts through an :class:`InterlockClient`,
which exists only under a :class:`~nova.interlock.RobotOwnership` claim: every
lock in the bucket then belongs to a session that answers liveness pings, and a
process that recovers its robot's locks knows no other live process holds them.
Operator tools that only look at the bucket or clear a stale lock use
:class:`InterlockOperator`, which needs no claim and acquires nothing.

**Atomicity.**  A robot typically needs several zones at once (in a cell where
three robots share zones pairwise, each robot takes its full set in one call).
:meth:`acquire` takes them in sorted key order and rolls back completely on any
conflict, so a caller never holds a partial set while waiting.  Rollback is free
here because acquisition happens with the robot stationary, before any motion is
planned or started — nothing has to be undone physically.  With no partial holds
there is no hold-and-wait, hence no deadlock — and *single acquire* is
**enforced**, not assumed: :meth:`acquire` raises :class:`AlreadyHeldError`
while anything is held.  Staged or nested acquisition (taking zones with the same
partner one after another) is therefore not supported by this prototype; take
the complete set for a step in one call.

.. warning::
    **Experimental.**  This is a prototype replacement for a PLC function.  It is
    not a safety function and carries no safety rating; the cell's safety-rated
    zone monitoring remains responsible for preventing collisions.  The API will
    change.
"""

from __future__ import annotations

import asyncio
import contextlib
import logging
import random
import uuid
from collections.abc import AsyncGenerator, Iterable, Sequence
from typing import TYPE_CHECKING

import nats
from nats.js.api import KeyValueConfig
from nats.js.client import KeyValue
from nats.js.errors import (
    APIError,
    BadRequestError,
    KeyNotFoundError,
    KeyWrongLastSequenceError,
    NotFoundError,
)
from nats.js.kv import KV_DEL, KV_PURGE
from pydantic import ValidationError

from nova.core.nats_state import nats_usable
from nova.interlock.models import (
    BUCKET_TEMPLATE,
    AlreadyHeldError,
    ForeignRelease,
    Grant,
    GrantLost,
    InterlockTimeout,
    LockId,
    LockRecord,
)

if TYPE_CHECKING:
    from nova.interlock.ownership import RobotOwnership

logger = logging.getLogger(__name__)

_MAX_VALUE_SIZE = 4 * 1024
_MAX_BUCKET_BYTES = _MAX_VALUE_SIZE * 512

#: Upper bound on a single watch-based wait.  A missed wake-up costs at most
#: this before the acquire loop re-attempts; a delete wakes waiters immediately.
_WATCH_WAIT_CAP = 5.0

#: Placeholder holder id for KV entries whose payload does not parse.  Such an
#: entry blocks acquisition (treated as held) and is surfaced by
#: :meth:`InterlockOperator.inspect` so an operator can ``force_release`` it.
CORRUPT_HOLDER = "<unparseable>"

#: JetStream "wrong last sequence" error codes.  nats-py translates them to
#: ``KeyWrongLastSequenceError`` for ``create``/``update`` only; a revision-guarded
#: ``delete`` raises the untranslated ``BadRequestError`` (err_code 10071).
_WRONG_LAST_SEQUENCE = (10071, 10164)


def _is_wrong_last_sequence(exc: BaseException) -> bool:
    """True if *exc* means the key's revision was not the expected one."""
    if isinstance(exc, KeyWrongLastSequenceError):
        return True
    if isinstance(exc, APIError) and exc.err_code in _WRONG_LAST_SEQUENCE:
        return True
    return "wrong last sequence" in str(exc).lower()


class _LockBucket:
    """Access to a cell's interlock bucket, shared by the client and the operator."""

    def __init__(self, nats_client: nats.NATS, *, cell: str, create_bucket: bool):
        self._nats = nats_client
        self._cell = cell
        self._bucket_name = BUCKET_TEMPLATE.format(cell=cell)
        self._create_bucket = create_bucket
        self._kv: KeyValue | None = None
        self._kv_lock = asyncio.Lock()

    @property
    def cell(self) -> str:
        return self._cell

    async def _bucket(self) -> KeyValue:
        async with self._kv_lock:
            if self._kv is not None:
                return self._kv
            if not nats_usable(self._nats):
                raise RuntimeError(f"NATS client is not connected for: {self._nats.connected_url}")
            js = self._nats.jetstream()
            try:
                self._kv = await js.key_value(self._bucket_name)
            except NotFoundError:
                if not self._create_bucket:
                    raise RuntimeError(
                        f"Interlock bucket {self._bucket_name} missing and create_bucket=False"
                    ) from None
                logger.info("Creating interlock bucket %s", self._bucket_name)
                try:
                    self._kv = await js.create_key_value(
                        KeyValueConfig(
                            bucket=self._bucket_name,
                            max_value_size=_MAX_VALUE_SIZE,
                            max_bytes=_MAX_BUCKET_BYTES,
                            history=1,
                        )
                    )
                except BadRequestError:
                    # Lost the creation race to a sibling robot process — the
                    # whole cell starts its processes at once, so this is routine.
                    self._kv = await js.key_value(self._bucket_name)
            return self._kv

    async def _keys(self) -> list[str]:
        """Every key the bucket has a subject for, deleted ones included (``_read`` skips them).

        Read from the stream's per-subject state, not ``KeyValue.keys()``: that one
        builds a watcher and nats-py ends its initial replay when the consumer reports
        no pending messages, which a message already in flight to us does not count.
        An existing key then reads as an empty bucket, and a recovery
        ``release_all`` released nothing (seen in CI, 2026-12-02). Errors propagate.
        """
        info = await self._nats.jetstream().stream_info(
            f"KV_{self._bucket_name}", subjects_filter=f"$KV.{self._bucket_name}.>"
        )
        prefix = f"$KV.{self._bucket_name}."
        return [subject.removeprefix(prefix) for subject in info.state.subjects or {}]

    async def _read(self, kv: KeyValue, key: str) -> tuple[LockRecord | None, int]:
        """Return the current record and revision, or ``(None, 0)`` if free.

        An unparseable payload is returned as a record held by
        :data:`CORRUPT_HOLDER`: it blocks acquisition like any foreign lock and
        stays visible to :meth:`inspect`, so the one tool an operator uses to
        find a lock that needs :meth:`force_release` can actually see it.
        """
        try:
            entry = await kv.get(key)
        except KeyNotFoundError:
            return None, 0
        if entry.value is None:
            return None, entry.revision or 0
        try:
            return LockRecord.model_validate_json(entry.value), entry.revision or 0
        except ValidationError:
            logger.warning("Corrupt interlock record at %s; treating as held", key)
            corrupt = LockRecord(
                holder=CORRUPT_HOLDER,
                run_id="",
                slot=0,
                label="unparseable record; force_release after confirming the zone is clear",
            )
            return corrupt, entry.revision or 0

    async def inspect(self) -> dict[str, LockRecord]:
        """Every currently-held lock in the cell.  For diagnostics and tooling."""
        kv = await self._bucket()
        out: dict[str, LockRecord] = {}
        for key in await self._keys():
            record, _ = await self._read(kv, key)
            if record is not None:
                out[key] = record
        return out


class InterlockOperator(_LockBucket):
    """Operator access to a cell's interlocks: look at every lock, clear a stale one.

    For tools and people, not robot programs: it needs no
    :class:`~nova.interlock.RobotOwnership` and cannot acquire.  Use it to wipe the
    locks of a crashed process or of an older SDK, after a human has confirmed the
    robots concerned are physically clear of the zones.

    Args:
        nats_client: a connected ``nats.NATS``.
        cell: cell id, e.g. ``"cell"``.
        create_bucket: create the bucket if missing.
    """

    def __init__(self, nats_client: nats.NATS, *, cell: str, create_bucket: bool = True):
        super().__init__(nats_client, cell=cell, create_bucket=create_bucket)

    async def force_release(self, key: str, *, reason: str) -> bool:
        """Clear a lock regardless of holder.

        Only for stale locks left by a crashed process, **after a human has
        confirmed the robot is physically clear of the zone**.  Loudly logged.

        Returns ``False`` if the key was already free, or if the lock changed
        hands between inspection and delete — in that case the operator's
        confirmation no longer describes the current holder, so nothing is
        touched; inspect again.
        """
        kv = await self._bucket()
        record, revision = await self._read(kv, key)
        if record is None and revision == 0:
            return False
        logger.warning(
            "FORCE RELEASE %s (was: %s) reason=%s",
            key,
            record.holder if record else "<free>",
            reason,
        )
        try:
            await kv.delete(key, last=revision)
        except Exception as exc:
            if not (isinstance(exc, KeyNotFoundError) or _is_wrong_last_sequence(exc)):
                raise
            logger.warning("force release of %s aborted: lock changed hands", key)
            return False
        return True


class InterlockClient(_LockBucket):
    """A robot program's access to the cell's interlocks, under a claim on its robot id.

    One instance per robot program (or one per stage, all sharing the claim);
    usually obtained through :meth:`RobotOwnership.client`.  Cheap to construct; the
    bucket handle is resolved lazily on first use.

    Every lock it takes records the owner's session, and every acquire first checks
    that the claim still holds.  So a process that recovers its robot's locks with
    ``release_all(include_previous_runs=True)`` knows that no other live process for
    the same robot holds them.

    Args:
        owner: this process's claim on its robot id.  Cell and robot come from it.
        create_bucket: create the bucket if missing.  Safe for every process to
            set (creation is idempotent), but one owner is tidier.
    """

    def __init__(self, owner: RobotOwnership, *, create_bucket: bool = True):
        super().__init__(owner.nats_client, cell=owner.cell, create_bucket=create_bucket)
        self._owner = owner
        self._robot = owner.robot
        self._run_id = uuid.uuid4().hex[:12]
        # Serialises acquire() so the "nothing held" check and the creates are one step
        # for tasks sharing this client; otherwise a second task would adopt the first
        # task's fresh lock as "our own" and both would get a grant.
        self._acquire_lock = asyncio.Lock()
        self._held: dict[str, int] = {}
        # The grant of the last successful acquire, for request_id retries.
        self._grant: Grant | None = None

    @property
    def robot(self) -> str:
        return self._robot

    @property
    def owner(self) -> RobotOwnership:
        return self._owner

    @property
    def run_id(self) -> str:
        return self._run_id

    @property
    def held(self) -> list[str]:
        """Keys currently held by this client, for diagnostics."""
        return sorted(self._held)

    # ------------------------------------------------------------------ acquire

    async def acquire(
        self,
        locks: Sequence[LockId],
        *,
        timeout: float = 120.0,
        label: str = "",
        poll_interval: float = 0.1,
        request_id: str | None = None,
    ) -> Grant:
        """Acquire every lock in *locks*, or none.  Blocks until granted.

        The equivalent of a robot program requesting all interlock zones a step
        needs from the PLC in one call: pass the complete set of slots the step
        needs.

        Call it with the robot stationary, before planning or executing motion.

        Acquiring while already holding locks is refused (:class:`AlreadyHeldError`):
        the no-deadlock argument of this prototype is *no hold-and-wait*, so each
        step must take its complete slot set in one call.

        Args:
            request_id: names this request, e.g. the program step.  Calling
                ``acquire`` again with the same id and the same slot set while
                its grant is still fully held returns that grant instead of
                raising :class:`AlreadyHeldError`, so a step that is retried
                after a failure *following* a successful acquire does not get
                stuck.  The grant is re-checked against the bucket first.

        Raises:
            InterlockTimeout: nothing was acquired and the robot has not moved.
                Abort the program; never proceed.
            AlreadyHeldError: this client still holds locks from a previous
                acquire (other than a retry of the same ``request_id``).
                Release them first.
            GrantLost: a retry's grant is no longer held as granted.
            OwnershipLost: the owner's claim is gone.
        """
        if not locks:
            return Grant(
                holder=self._robot, run_id=self._run_id, revisions={}, request_id=request_id
            )
        async with self._acquire_lock:
            return await self._acquire(
                locks,
                timeout=timeout,
                label=label,
                poll_interval=poll_interval,
                request_id=request_id,
            )

    async def _acquire(
        self,
        locks: Sequence[LockId],
        *,
        timeout: float,
        label: str,
        poll_interval: float,
        request_id: str | None,
    ) -> Grant:
        by_key = {lock.key: lock for lock in locks}
        await self._owner.verify()
        if self._held:
            grant = self._grant
            if (
                request_id is not None
                and grant is not None
                and grant.request_id == request_id
                and set(grant.revisions) == set(by_key)
                and self._held == grant.revisions
            ):
                return await self._confirm_retry(grant)
            raise AlreadyHeldError(self._robot, sorted(self._held), sorted(by_key))

        kv = await self._bucket()
        ordered = sorted(by_key)
        deadline = asyncio.get_running_loop().time() + timeout
        attempt = 0

        while True:
            taken: dict[str, int] = {}
            blocked_key: str | None = None

            key = ordered[0]
            try:
                for key in ordered:
                    record = LockRecord(
                        holder=self._robot,
                        run_id=self._run_id,
                        slot=by_key[key].slot,
                        label=label,
                        owner=self._owner.session,
                    )
                    payload = record.model_dump_json().encode()
                    try:
                        taken[key] = await kv.create(key, payload)
                    except Exception as exc:
                        if not _is_wrong_last_sequence(exc):
                            raise
                        existing, revision = await self._read(kv, key)
                        if (
                            existing is not None
                            and existing.holder == self._robot
                            and existing.run_id == self._run_id
                        ):
                            # Our own lock from a previous partial attempt — adopt it.
                            taken[key] = revision
                            continue
                        blocked_key = key
                        break
            except BaseException:
                # A create failed for another reason (transport error, bucket full) or
                # the task was cancelled.  The keys created so far exist in the bucket
                # but nowhere else: undo them before propagating, or the partner waits
                # on locks this robot does not know it holds.  The original error wins
                # over one from the cleanup.
                with contextlib.suppress(Exception):
                    await self._abandon_attempt(kv, taken, in_flight=key)
                raise

            if blocked_key is None:
                self._held.update(taken)
                logger.info(
                    "[%s] interlock acquired %s%s",
                    self._robot,
                    ordered,
                    f" ({label})" if label else "",
                )
                self._grant = Grant(
                    holder=self._robot, run_id=self._run_id, revisions=taken, request_id=request_id
                )
                return self._grant

            # Roll back completely.  Safe: the robot has not moved.  Shielded like
            # the error path: a cancellation here must not orphan the keys.
            await self._abandon_attempt(kv, taken, in_flight=None)

            if asyncio.get_running_loop().time() >= deadline:
                blocked: dict[str, LockRecord | None] = {}
                for key in ordered:
                    record, _ = await self._read(kv, key)
                    if record is not None and record.holder != self._robot:
                        blocked[key] = record
                raise InterlockTimeout(self._robot, blocked, timeout)

            attempt += 1
            if attempt == 1 or attempt % 50 == 0:
                record, _ = await self._read(kv, blocked_key)
                logger.info(
                    "[%s] waiting for %s (held by %s)",
                    self._robot,
                    blocked_key,
                    record.holder if record else "<unknown>",
                )
            remaining = deadline - asyncio.get_running_loop().time()
            await self._wait_for_change(
                kv,
                blocked_key,
                max_wait=min(remaining, _WATCH_WAIT_CAP),
                poll_interval=poll_interval,
            )
            # Jitter breaks livelock between two robots contending for the same set.
            await asyncio.sleep(random.random() * poll_interval)
            # A long wait must not outlive the claim: a successor may have taken over.
            await self._owner.verify()

    async def _confirm_retry(self, grant: Grant) -> Grant:
        """Return *grant* for a retried request, after checking the bucket still agrees."""
        kv = await self._bucket()
        lost: dict[str, LockRecord | None] = {}
        for key, rev in sorted(grant.revisions.items()):
            record, current_rev = await self._read(kv, key)
            if (
                record is None
                or (record.holder, record.run_id) != (self._robot, self._run_id)
                or current_rev != rev
            ):
                lost[key] = record
        if lost:
            # Stop tracking what is no longer ours, or the next acquire would refuse
            # with AlreadyHeldError over locks this client does not hold.  Keys of the
            # grant that are still held stay tracked: they are still ours.
            for key in lost:
                self._held.pop(key, None)
            self._grant = None
            raise GrantLost(self._robot, lost)
        logger.info(
            "[%s] interlock retry of request %s: already holding %s",
            self._robot,
            grant.request_id,
            grant.keys,
        )
        return grant

    async def _wait_for_change(
        self, kv: KeyValue, key: str, *, max_wait: float, poll_interval: float
    ) -> None:
        """Block until *key* changes, best-effort, at most *max_wait* seconds.

        Uses a KV watch when the bucket supports it, so a release wakes waiters
        immediately instead of on the next poll tick — contended hand-overs are
        on the cycle-time critical path.  Correctness never depends on the
        wake-up: on any watch failure this degrades to a jittered sleep, and the
        caller re-attempts the full acquire either way.
        """
        if max_wait <= 0:
            return
        fallback = min(poll_interval * (1.0 + random.random()), max_wait)
        watch = getattr(kv, "watch", None)
        if watch is None:
            await asyncio.sleep(fallback)
            return
        try:
            watcher = await watch(key)
        except Exception:
            await asyncio.sleep(fallback)
            return
        try:
            loop = asyncio.get_running_loop()
            deadline = loop.time() + max_wait
            while True:
                remaining = deadline - loop.time()
                if remaining <= 0:
                    return
                try:
                    entry = await watcher.updates(timeout=remaining)
                except Exception:
                    return  # timed out — re-attempt from the acquire loop
                if entry is None:
                    # End of the initial replay.  The key may have been freed
                    # before the watch started — re-check instead of waiting
                    # for an update that will never come.
                    record, _ = await self._read(kv, key)
                    if record is None:
                        return
                    continue
                if getattr(entry, "operation", None) in (KV_DEL, KV_PURGE):
                    return
        finally:
            with contextlib.suppress(Exception):
                await watcher.stop()

    async def _rollback(self, kv: KeyValue, taken: dict[str, int]) -> dict[str, int]:
        """Delete the keys of an abandoned attempt.  Returns those still in the bucket.

        Guarded on the revision we created: if the entry changed hands in the
        meantime (operator force_release + partner acquire) it is not ours to
        delete, and the guard makes the delete a no-op instead of a clobber.
        """
        leftovers: dict[str, int] = {}
        for key, revision in taken.items():
            try:
                await kv.delete(key, last=revision)
            except Exception as exc:
                if not _is_wrong_last_sequence(exc):
                    leftovers[key] = revision
        return leftovers

    async def _abandon_attempt(
        self, kv: KeyValue, taken: dict[str, int], *, in_flight: str | None
    ) -> None:
        """Roll back the keys of an acquire attempt that is being abandoned.

        Shielded: a cancellation arriving meanwhile is held back until the rollback
        has finished, then re-raised, so cancelling a waiting acquire neither
        orphans keys nor leaves phantom ones in ``held``.  A create that failed
        (*in_flight*) may still have reached the server — a timeout on the reply —
        so that key is checked too.  Anything that cannot be deleted stays in
        ``held`` for :meth:`release_all`.
        """

        async def undo() -> dict[str, int]:
            if in_flight is not None and in_flight not in taken:
                record, revision = await self._read(kv, in_flight)
                if record is not None and (record.holder, record.run_id) == (
                    self._robot,
                    self._run_id,
                ):
                    taken[in_flight] = revision
            return await self._rollback(kv, taken)

        task = asyncio.ensure_future(undo())
        try:
            leftovers = await asyncio.shield(task)
        except asyncio.CancelledError:
            try:
                leftovers = await task  # a second cancellation aborts the wait
            except BaseException:
                leftovers = dict(taken)
            self._track_leftovers(leftovers)
            raise
        except Exception:
            leftovers = dict(taken)  # no answer from the bucket: assume nothing was undone
        self._track_leftovers(leftovers)

    def _track_leftovers(self, leftovers: dict[str, int]) -> None:
        if not leftovers:
            return
        logger.error(
            "[%s] could not roll back %s; keeping them tracked — release_all() once "
            "NATS is reachable (the robot has not moved)",
            self._robot,
            sorted(leftovers),
        )
        self._held.update(leftovers)

    # ------------------------------------------------------------------ release

    async def release(self, grant: Grant, *, slots: Iterable[int] | None = None) -> None:
        """Release locks held under *grant*.

        The equivalent of setting the PLC release bits after the robot has
        retreated clear of the zone.
        **Call it only once the robot is physically out**, and as an awaited call,
        never as an ``io_write`` embedded in an action list.

        Args:
            slots: release only these of the holder's own slot numbers.  Omit to
                release everything in the grant.  Mirrors a robot program that
                releases one zone early, before the rest.
                Note that a partial release keeps the client "holding", so a
                further :meth:`acquire` is still refused until the rest is
                released too.  Slots already released under this grant are
                skipped by later calls, even if a partner has taken them since.

        Raises:
            ForeignRelease: some lock in the grant is now held by someone else,
                or — for a grant that was already fully released — by a newer
                grant of this same client.
                Everything that was still legitimately ours has been released;
                the foreign locks were left untouched.  Treat as a program
                abort — this robot's view of the cell has diverged.
        """
        kv = await self._bucket()
        wanted = set(slots) if slots is not None else None
        foreign: dict[str, LockRecord] = {}

        # A grant is live while any of its keys is still held at the revision it
        # took.  Keys of a live grant that are no longer held were released
        # earlier under it (a partial release) — a partner may legitimately hold
        # them by now, so they are skipped.  A spent grant is re-examined in
        # full: releasing it again is a stale handle, loud if anyone took over.
        live = self._is_live(grant)

        for key, rev in sorted(grant.revisions.items()):
            if live and self._held.get(key) != rev:
                continue
            record, current_rev = await self._read(kv, key)
            if record is None:
                self._held.pop(key, None)
                continue
            if (
                record.holder != grant.holder
                or record.run_id != grant.run_id
                or current_rev != rev  # fencing: our own newer lock is not this grant's
            ):
                logger.error(
                    "[%s] refusing to release %s: held by %s/%s",
                    self._robot,
                    key,
                    record.holder,
                    record.run_id,
                )
                foreign[key] = record
                continue
            if wanted is not None and record.slot not in wanted:
                continue
            try:
                await kv.delete(key, last=current_rev)
            except Exception as exc:
                if not _is_wrong_last_sequence(exc):
                    raise
                # Changed hands between read and delete — re-classify.
                current, _ = await self._read(kv, key)
                if current is not None:
                    foreign[key] = current
                    continue
            self._held.pop(key, None)
            logger.info("[%s] interlock released %s", self._robot, key)

        if foreign:
            raise ForeignRelease(grant.holder, foreign)

    def _is_live(self, grant: Grant) -> bool:
        """A grant is live while any of its keys is still held at the revision it took."""
        return any(self._held.get(key) == rev for key, rev in grant.revisions.items())

    async def release_all(self, *, include_previous_runs: bool = False) -> list[str]:
        """Release everything this robot holds.  Returns the released keys.

        Mirrors the block of release bits a robot program sets at its start.
        **Call it only when the robot is physically clear of every zone** — at
        home is the canonical case, which is where a robot program typically
        releases everything at its start.
        Do *not* call it blindly from a ``finally:`` after an aborted motion: the
        robot may have stopped inside a zone, and releasing then is the collision
        scenario the no-TTL rule exists to prevent.  On abnormal exits, leave the
        locks held (see :meth:`hold`) and release from a known-clear position.

        Args:
            include_previous_runs: also release locks left behind by an earlier
                run of this robot's process (a crashed or restarted holder gets
                a fresh ``run_id``, so by default its locks are untouchable).
                This is the programmatic recovery for the routine restart case:
                by calling it the program asserts the robot is physically clear.
                Cross-robot cleanup remains an operator
                :meth:`InterlockOperator.force_release`.  Safe because every
                lock is taken under a claim: the process that owns the robot id
                knows no other live process for the same robot is standing in a
                zone under these locks.  Locks without an owner session (taken by
                an SDK from before claims were required) are left held and logged:
                clear them with :meth:`InterlockOperator.force_release`.

        Raises:
            OwnershipLost: the owner's claim is gone.
        """
        if include_previous_runs:
            await self._owner.verify()
        kv = await self._bucket()
        keys = set(self._held)
        if include_previous_runs:
            keys.update(await self._keys())

        released: list[str] = []
        for key in sorted(keys):
            record, revision = await self._read(kv, key)
            if record is None:
                self._held.pop(key, None)
                continue
            if record.holder != self._robot:
                continue
            if not include_previous_runs and record.run_id != self._run_id:
                continue
            if record.run_id != self._run_id and not record.owner:
                # Taken by an SDK from before claims were required: nothing says that
                # process is gone, and it may be standing in the zone.  Waiting is the
                # safe side; an operator clears it once the robot is confirmed clear.
                logger.warning(
                    "[%s] release_all left %s held: taken without an ownership claim "
                    "(run %s); InterlockOperator.force_release it once the robot is clear",
                    self._robot,
                    key,
                    record.run_id,
                )
                continue
            try:
                await kv.delete(key, last=revision)
            except Exception as exc:
                if _is_wrong_last_sequence(exc):
                    current, _ = await self._read(kv, key)
                    if current is None or current.holder != self._robot:
                        # Changed hands since the read: no longer ours to release.
                        self._held.pop(key, None)
                        logger.warning(
                            "[%s] release_all skipped %s: it changed hands", self._robot, key
                        )
                        continue
                logger.error(
                    "[%s] release_all could not release %s (%s) — still held", self._robot, key, exc
                )
                continue
            self._held.pop(key, None)
            released.append(key)
            logger.info("[%s] interlock released %s (release_all)", self._robot, key)
        return released

    # ------------------------------------------------------------- context mgr

    @contextlib.asynccontextmanager
    async def hold(
        self,
        locks: Sequence[LockId],
        *,
        timeout: float = 120.0,
        label: str = "",
        request_id: str | None = None,
    ) -> AsyncGenerator[Grant, None]:
        """``async with`` wrapper around :meth:`acquire` / :meth:`release`.

        Releases **only on a clean exit** of the block.  On an exception or a
        cancellation the locks are kept: a cancelled trajectory decelerates the
        robot over roughly a second and it may come to rest *inside* the shared
        zone, so releasing on the error path is exactly the "release a zone the
        robot is still in" hazard this design forbids.  The lock outliving a
        failed program is the safe direction — the partner waits.

        Recovery after an abnormal exit: move/confirm the robot clear (e.g. at
        home), then :meth:`release_all` — or ``release_all(include_previous_runs=True)``
        from the restarted process — or an operator :meth:`InterlockOperator.force_release`.

        Args:
            request_id: names the step, as for :meth:`acquire`.  A step that failed
                inside the block keeps its locks; entering ``hold`` again with the
                same id and the same slot set continues with that grant instead of
                raising :class:`AlreadyHeldError`.
        """
        grant = await self.acquire(locks, timeout=timeout, label=label, request_id=request_id)
        try:
            yield grant
        except BaseException:
            logger.warning(
                "[%s] abnormal exit of interlocked block %s — keeping %s held; "
                "release_all() once the robot is confirmed clear",
                self._robot,
                f"({label})" if label else "",
                grant.keys,
            )
            raise
        else:
            # The block may already have released everything early (a robot that
            # frees the zone as soon as it has retreated); the partner may hold it
            # by now, so a spent grant must not be re-examined as foreign.
            if self._is_live(grant):
                await self.release(grant)


__all__ = [
    "CORRUPT_HOLDER",
    "AlreadyHeldError",
    "ForeignRelease",
    "Grant",
    "InterlockClient",
    "InterlockOperator",
    "InterlockTimeout",
    "LockId",
    "LockRecord",
]
