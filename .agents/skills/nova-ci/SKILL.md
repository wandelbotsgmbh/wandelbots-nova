---
name: nova-ci
description: "wandelbots-nova's CI map: which local command reproduces each GitHub Actions workflow and job, the environment CI uses, and this repo's CI quirks (motion-group-models bot commit, PR title types, audit ignores, live NOVA instance for integration tests). Use together with the shared `ci` skill whenever CI on a wandelbots-nova branch is red or a fix needs the exact CI command."
---

# wandelbots-nova — CI map

The process (read pipeline → reproduce → fix → verify → re-check) lives in the
shared `ci` skill; this skill only holds what is specific to this repo. Code
style, async conventions and dev commands are in the root `AGENTS.md` and
`CLAUDE.md`.

**The workflows in `.github/workflows/` are the source of truth.** The commands
below are copied from them; if a workflow step differs, run the step's `run:`
line exactly and fix this file.

## `nova-dev.yaml` — required check `test` (fix in this order)

Python 3.12. Setup:

```bash
uv sync --extra "nova-rerun-bridge" --extra "novapolicy-gr00t" --extra "novapolicy-leapp" --extra "wandelscript" --extra "novax"
```

| Step                       | Command                                                                    | Fixer                                                      |
| -------------------------- | -------------------------------------------------------------------------- | ---------------------------------------------------------- |
| Check formatting with ruff | `uv run ruff format --check .`                                             | `uv run ruff format .`                                     |
| Check import order         | `uv run ruff check --select I`                                             | `uv run ruff check --select I --fix`                       |
| Check ruff for linting     | `uv run ruff check .`                                                      | fix the rule; no blanket `# noqa`                          |
| Typecheck                  | `uv run ty check --exclude "novapolicy/providers/lerobot/**"`              | fix types (`list[T]`); no `# type: ignore` for real issues |
| Run tests                  | `PYTHONPATH=. LOG_LEVEL=WARNING uv run pytest -rs -v -m "not integration"` | fix code or test; keep `await`/`async with` correct        |

Job `test-novapolicy-lerobot` needs its own environment (`uv sync --extra "novapolicy-lerobot"`),
then `uv run ty check novapolicy/providers/lerobot` and the three
`novapolicy/tests/.../test_lerobot_*.py` files listed in the job. Plain
`uv run ty check` without the exclude reports LeRobot imports CI never checks
in the main job; don't "fix" those.

## `nova-run-examples.yaml` — required check `integration-summary`

Creates a temporary NOVA instance, runs the integration tests and the examples
as matrix entries of `test-integration` (each entry's `run_cmd` is the command),
and deletes the instance. Whether it runs on draft PRs: see the workflow's `on:`
and the `if:` of `setup-instance`. Local repro only with instance credentials:

```bash
export NOVA_API="https://<your-instance-host>" NOVA_ACCESS_TOKEN="<token>"
export CELL_NAME=cell BASE_PATH="/cell/novax"
PYTHONPATH=. uv run pytest -rfEs -v -m integration
PYTHONPATH=. uv run python examples/start_here.py
```

A failing `setup-instance` is infrastructure (secrets, portal), not the branch.
If an example fails after an SDK change, update the example (see
`docs/programs.md`) or fix the regression.

**Bot commit.** Job `create_motion_group_models` may push
`chore: update motion group models` (by `github-actions[bot]`) to the PR branch.
Then:

- your next `git push` is rejected: `git pull --rebase`, then push (never force);
- that commit starts no workflows (`GITHUB_TOKEN`), so the required checks are
  missing on the new head and `wait-ci.sh` exits 4. Push your next commit, or
  ask the user to re-run CI.

## Other checks

| Workflow                                | Job              | Local repro / fix                                                                                                                                                              |
| --------------------------------------- | ---------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `pr-title-check.yaml`                   | `validate-title` | Only `chore`, `feat` or `fix` are allowed: `chore\|feat\|fix[(NDX-123)][!]: Description`. Other Conventional Commits types (`ci`, `docs`, `refactor`, …) fail; retitle the PR. |
| `yamllint.yaml`                         | `yamllint`       | `yamllint .` (config `.yamllint`)                                                                                                                                              |
| `uv-audit.yaml`                         | `uv-audit`       | see below                                                                                                                                                                      |
| `codeql.yaml`, `dependency-review.yaml` | GitHub scans     | read the alert; usually a dependency bump or a code fix                                                                                                                        |

`uv-audit` runs with `UV_PYTHON=3.12` and only the `nova-rerun-bridge`,
`wandelscript` and `novax` extras:

```bash
UV_PYTHON=3.12 uv sync --extra "nova-rerun-bridge" --extra "wandelscript" --extra "novax"
uv audit --preview-features audit-command \
  --ignore GHSA-rrmf-rvhw-rf47 --ignore PYSEC-2026-3447 --ignore GHSA-xmj3-9gf7-h52w
```

The `--ignore` list is intentional (LeRobot caps torch and setuptools below the
fixed versions); it changes only when LeRobot lifts those caps. For a new
advisory, bump the dependency in `pyproject.toml`; escalate if no fix exists.

`autodocs.yaml` (push to `main` only) builds the API docs; keep public
docstrings valid: `uv run pdoc --docformat google nova nova_rerun_bridge -o ./docs`.

## Env vars used in CI

| Var                 | Where                   | Purpose                         |
| ------------------- | ----------------------- | ------------------------------- |
| `CELL_NAME`         | unit + integration jobs | cell name (`cell`)              |
| `NOVA_API`          | integration / examples  | base URL of the NOVA instance   |
| `NOVA_ACCESS_TOKEN` | integration / examples  | auth token                      |
| `BASE_PATH`         | examples                | NOVAx base path (`/cell/novax`) |
| `PYTHONPATH=.`      | tests / examples        | import the workspace packages   |
