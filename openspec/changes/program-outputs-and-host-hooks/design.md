# Design

## Context

Derived from [DEC-0002](https://github.com/wb-int/ndx/blob/main/content/decisions/DEC-0002-programs-become-typed-novaflow-nodes-through-a-b.md) (NDX-1012). The ADR holds the requirements between repos and why a bridge per cell was chosen over a plugin in every app; this design covers only the SDK's part. Checked on 2026-11-27 against `main` (6.1.0).

| Concern | Today |
|---|---|
| Program return value | `PythonProgramRunner._run` returns it, `_run_program` drops it. `ProgramRun.output_data` holds Wandelscript's variable store. |
| Run event | `ProgramStatus` on `nova.v2.cells.{cell}.programs`: run, program, app, state, error, times. No output. Documented in service-manager `api/v2/program-discovery/components/schemas/ProgramStatus.yaml`. |
| Program store | NATS KV `nova_cells_{cell}_programs`, key `{app}.{program}`, value `api.models.Program` (program, name, description, app, input_schema, preconditions). |
| Concurrency | `ProgramManager` holds one `_runner`; a second start of any program raises "A program is already running". |

## Goals / Non-Goals

**Goals:** additive contract changes only; no NovaFlow dependency in `wandelbots-nova`; older consumers of the store and the run event keep working.

**Non-Goals:** two runs of the same program at once (NOVA's stop endpoint has no run id); hold-before-motion inside a program; image-less deploy.

## Decisions

### D1. SDK output contract
`Program.output_json_schema` (new) next to the unchanged `output_schema`;
`Program.serialize_output(value)` shares the wrapping rules; new
`ProgramRun.output` (not `output_data`); `ProgramStatus.output` filled only on
COMPLETED, after a 128 KiB size check; a store entry model
`ProgramDescriptor(api.models.Program)` with `output_schema`. A pydantic
schema hook on `nova.types.Pose` publishes its wire format (position and
orientation as arrays, like the api `Pose`) in input and output schemas;
the former `{x, y, z}` input schema did not validate with `Pose`.

### D2. Parallel programs in `ProgramManager`
Replace the single `_runner` with `dict[program_id, runner]`; drop finished
runners; shutdown stops all. `running_program` stays as a deprecated alias
for the first running program.

### D3. Pause points and progress over NATS, keyed by app and program
- `ctx.checkpoint()` sends a NATS request to
  `nova.v2.cells.{cell}.programs.{app}.{program}.checkpoint` with a 30 s
  timeout. No responders → return at once (plain NOVA). Timeout → send again.
  A reply → return.
- A host (the bridge) answers the request once its run no longer rests.
- `ctx.report_progress(i, msg)` publishes to
  `nova.v2.cells.{cell}.programs.{app}.{program}.progress`.
  Publish errors are logged, never raised.
- Correlation by app and program is safe because one program runs at most
  once at a time (spec: program-concurrency). A host subscribes before
  starting the run, so it never misses the first checkpoint.
- If the bridge dies mid-pause, the next request finds no responder and the
  program continues: the "bounded time" in the spec is ≤ 30 s.
- Both subjects are a public contract: documented in NOVA's AsyncAPI
  (`service-manager` `api/v2/program-discovery`, next to the run event) and
  in the SDK's `docs/programs.md`. Decided in review, so any host can rely on
  them and they are versioned with NOVA.
- *Alternative:* an SDK extension hook with injected host implementations
  (the first draft of this change). Rejected together with the plugin.

### D4. `novax serve`
A console script `novax = "novax.cli:main"` using `argparse` (no new dependency): `novax serve [--programs-dir programs] [--host] [--port 3000] [--static-dir static]`, `root_path` from `BASE_PATH`, calling `Novax(programs_dir=…).serve(...)`. The example app drops `__main__.py` and `register_programs.py` and ends its Dockerfile in `novax serve`.

## Risks / Trade-offs

- [A program only pauses at its checkpoints] → documented in `docs/programs.md`; programs without checkpoints behave as today.
- [Oversized outputs] → the run fails with a message asking for an object-store reference instead of publishing more than 128 KiB.
- [`running_program` callers] → kept as a deprecated alias that returns the first running program.
