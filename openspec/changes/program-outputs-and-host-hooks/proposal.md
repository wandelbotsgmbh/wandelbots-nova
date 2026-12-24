# Proposal

Ticket: [NDX-1012](https://wandelbots.atlassian.net/browse/NDX-1012) · ADR: [DEC-0002 — Programs become typed NovaFlow nodes through a bridge per cell](https://github.com/wb-int/ndx/blob/main/content/decisions/DEC-0002-programs-become-typed-novaflow-nodes-through-a-b.md)

## Why

DEC-0002 decides that a program written once runs in NOVA and as a typed NovaFlow node, through a bridge app per cell. The SDK has to publish what the bridge needs: a program's output schema and its return value, pause points and progress, and different programs of one app running in parallel. Today the SDK discards a program's return value.

## What Changes

- A program publishes an output schema derived from its return type, and its validated return value on the terminal run event (`output`, max 128 KiB).
- The program store and the NOVAx endpoints carry `output_schema`.
- Different programs of one app can run at the same time; the same program is still rejected while it runs.
- `ctx.checkpoint()` and `ctx.report_progress()` send pause and progress messages a host can act on; under plain NOVA they return at once.
- `novax serve` starts an app from its `programs/` folder, so the scaffold needs no app-specific entry point.

All changes are additive. The SDK gets no NovaFlow dependency. NOVA's Program API, the bridge and NovaFlow's `RunProgram` are specified in their own repos or PRs (see the ADR's Implementation section).

## Capabilities

### New Capabilities

- `program-output`: a program's output schema, return value capture and validation, and their publication in the store, the APIs and the run event.
- `program-concurrency`: which program runs of one app may run at the same time.
- `program-host-hooks`: pause points and progress reports inside a program, with and without a host.
- `novax-serve`: starting a NOVAx app from the command line without an app-specific entry point.

### Modified Capabilities

None.

## Impact

- `nova/program/` (function, runner, context, store), `novax/` (program manager, API, new CLI), `examples/your-nova-app/`, `docs/programs.md`.
- The pause and progress subjects and the run event's `output` become a contract that NOVA documents in its AsyncAPI.
