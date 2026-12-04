---
name: nova-ci
description: "wandelbots-nova's CI map: which local command reproduces each GitHub Actions workflow and job, the environment CI uses, and this repo's usual failure causes and fixes (ruff, ty, pytest, examples on a live NOVA instance, yamllint, uv audit, PR title). Use together with the shared `ci` skill whenever CI on a wandelbots-nova branch is red or a fix needs the exact CI command."
---

# wandelbots-nova — CI map

The process (read pipeline → reproduce → fix → verify → re-check) lives in the
shared `ci` skill. This skill only holds what is specific to this repo. Code
style, async conventions and the dev commands are in the root `AGENTS.md` and
`CLAUDE.md`.

Workflow files live in `.github/workflows/`. Most run on `pull_request` to
`main`.

## Setup for local repro

CI installs with `uv` and these extras; match it before reproducing:

```bash
uv sync --extra "nova-rerun-bridge" --extra "wandelscript" --extra "novax"
```

Python is pinned to **3.12** in the workflows (SDK requires `>=3.12`). Tests and
examples run with `PYTHONPATH=.`.

## Workflows → local commands

| Workflow file         | Job(s)                                                     | Local repro                                         |
| --------------------- | ---------------------------------------------------------- | --------------------------------------------------- |
| `nova-dev.yaml`       | `test` (format, import order, lint, typecheck, unit tests) | see the step table below                            |
| `yamllint.yaml`       | `yamllint`                                                 | `yamllint .` (config `.yamllint`)                   |
| `pr-title-check.yaml` | `validate-title`                                           | retitle the PR to Conventional Commits              |
| `uv-audit.yaml`       | `uv audit`                                                 | `uv audit --preview-features audit-command`         |
| `nova-run-examples.yaml` | integration tests and examples on a live NOVA instance  | only with instance credentials, see below           |

### `nova-dev.yaml` steps (fix in this order, cheapest first)

| CI step                    | Local command                                                              | Fixer                                  |
| -------------------------- | -------------------------------------------------------------------------- | -------------------------------------- |
| Check formatting with ruff | `uv run ruff format --check .`                                             | `uv run ruff format .`                 |
| Check import order         | `uv run ruff check --select I`                                             | `uv run ruff check --select I --fix`   |
| Check ruff for linting     | `uv run ruff check .`                                                      | fix the reported rule; no blanket `# noqa` |
| Typecheck                  | `uv run ty check`                                                          | fix types (`list[T]` syntax); no `# type: ignore` for real issues |
| Run tests                  | `PYTHONPATH=. LOG_LEVEL=WARNING uv run pytest -rs -v -m "not integration"` | fix code or test; keep `await`/`async with` correct |

## Integration tests and examples (live NOVA instance)

`nova-run-examples.yaml` spins up a temporary NOVA instance, runs the
integration tests and the examples as matrix entries of the `test-integration`
job, then tears the instance down. Each entry's `run_cmd` is the command to
reproduce (read the matrix there; it changes often). They need `NOVA_API` and
`NOVA_ACCESS_TOKEN`, so they are usually only reproducible against a real
instance:

```bash
export NOVA_API="https://<your-instance-host>"
export NOVA_ACCESS_TOKEN="<token>"
export CELL_NAME=cell
export BASE_PATH="/cell/novax"
PYTHONPATH=. uv run pytest -rfEs -v -m integration
PYTHONPATH=. uv run python examples/start_here.py
```

If an example fails after an SDK change, update the example to the current API
(see `docs/programs.md` and `examples/`) or fix the regression. A failing
`setup-instance` step is infrastructure (secrets, portal), not the branch.

## Security and docs

- `uv-audit.yaml` (PRs, pushes to `main`, weekly): bump the vulnerable
  dependency in `pyproject.toml`; escalate if no patched version exists.
- `codeql.yaml`, `dependency-review.yaml`: GitHub-native scans; read the alert,
  usually a dependency bump or a code fix.
- `autodocs.yaml` (push to `main` only) builds the API docs with `pdoc`; keep
  public docstrings valid:
  `uv run pdoc --docformat google nova nova_rerun_bridge -o ./docs`.

## Env vars used in CI

| Var                 | Where                   | Purpose                        |
| ------------------- | ----------------------- | ------------------------------ |
| `CELL_NAME`         | unit + integration jobs | cell name (`cell`)             |
| `NOVA_API`          | integration / examples  | base URL of the NOVA instance  |
| `NOVA_ACCESS_TOKEN` | integration / examples  | auth token                     |
| `BASE_PATH`         | examples                | NOVAx base path (`/cell/novax`) |
| `PYTHONPATH=.`      | tests / examples        | import the workspace packages  |
