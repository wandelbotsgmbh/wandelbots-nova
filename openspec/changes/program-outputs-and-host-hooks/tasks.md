# Tasks

One PR per group, test-first; each passes `uv run ruff format && uv run ruff check . && uv run ty check` and the named `PYTHONPATH=. uv run pytest` files.

## 1. Program output contract

PR: wandelbotsgmbh/wandelbots-nova#588

- [x] 1.1 Add `Program.output_json_schema` (model → its schema, scalar → `{"result": T}`, none → `None`), keeping `output_schema` unchanged; verify with new cases in `tests/program/test_function.py`, including the existing `{"type": "number"}` assertion
- [x] 1.2 Publish `nova.types.Pose` in its wire format (arrays, like the api `Pose`) in input and output schemas (scalar and `list[Pose]`); verify in `tests/program/test_function.py` that a schema-conforming value validates as `Pose` and its output validates as api `Pose`
- [x] 1.3 Capture the return value into the new `ProgramRun.output` via `Program.serialize_output`, failing the run on validation errors; verify in `tests/program/test_runner.py` (model, scalar, `None`, wrong type, Wandelscript leaves `output` unset)
- [x] 1.4 Add `ProgramStatus.output`, set only on COMPLETED, with the 128 KiB check before the transition; verify in `tests/novax/api/test_program_run.py` (COMPLETED carries output, other states null, oversized fails without publishing, event without `output` still parses)
- [x] 1.5 Add `ProgramDescriptor` with `output_schema`, use it in `ProgramManager`, `ProgramStore` and the NOVAx `response_model`s; verify in `tests/novax/api/test_program_registry.py` (round-trip, `GET /programs/{id}`, entry still parses as `api.models.Program`)
- [x] 1.6 Document "Program outputs" (return types, `result` wrapping, size limit) in `docs/programs.md` and make an example program return a typed result; verify the example runs with `PYTHONPATH=. uv run pytest` on its test

## 2. Parallel programs

PR: wandelbotsgmbh/wandelbots-nova#589

- [x] 2.1 Replace `ProgramManager._runner` with runners per program id, reject a second start of the same program, keep `running_program` as a deprecated alias; verify in `tests/novax/test_program_manager.py` (two programs complete in parallel, same program rejected, stop one leaves the other, shutdown stops all)
- [x] 2.2 Update the NOVAx API and `docs/programs.md` for parallel runs; verify the API tests in `tests/novax/api/` pass

## 3. Pause points and progress

PR: wandelbotsgmbh/wandelbots-nova#590

- [x] 3.1 Add `ctx.checkpoint()` (NATS request on `...programs.{app}.{program}.checkpoint`, 30 s timeout, resend on timeout, return on no responders) and verify in `tests/program/test_context.py` against a NATS testcontainer: no responder returns < 1 s, held reply blocks, responder gone resumes
- [x] 3.2 Add `ctx.report_progress(index, message)` (publish on `...progress`, never raises); verify in `tests/program/test_context.py` that a subscriber receives index and message and that a closed connection does not raise
- [x] 3.3 Verify stopping a program blocked in `ctx.checkpoint()` ends the run STOPPED, with a test in `tests/program/test_runner.py`
- [x] 3.4 Document "Pause points and progress", including both subjects, payloads and the 30 s bound, in `docs/programs.md`; verify the subjects and payloads match NOVA's AsyncAPI channels (DEC-0002, requirement 6) — documented in `docs/programs.md`; the AsyncAPI channels are added by service-manager from that contract

## 4. `novax serve` and slim scaffold

PRs: wandelbotsgmbh/wandelbots-nova#591 (`novax serve`), #596 (slim scaffold, merges after the release that ships `novax serve`) · generator issue: wandelbotsgmbh/nova-cli#104

- [x] 4.1 Add `novax/cli.py` with `novax serve [--programs-dir] [--host] [--port] [--static-dir]` reading `NOVA_API`, `CELL_NAME`, `BASE_PATH`, and the `[project.scripts]` entry; verify argument → `Novax.serve` kwargs in `tests/novax/test_cli.py`
- [ ] 4.2 Slim `examples/your-nova-app` to `programs/`, `pyproject.toml`, `uv.lock`, `.nova`, a Dockerfile ending in `novax serve`; remove `__main__.py` and `register_programs.py`; update its README and `docs/programs.md`; verify the image builds and lists its program locally with `novax serve`
- [x] 4.3 Open an issue in `nova-cli` for the `python_app` generator to mirror the slim scaffold; verify the issue link is in the SDK PR

## Workflow follow-up

- Release the SDK; the bridge (nova-developer-tools `program-bridge`) and NOVA's Program API build on it.
- Archive this change with `openspec archive program-outputs-and-host-hooks` once all groups are merged.
