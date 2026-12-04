---
description: Review the current branch's changes with a strict maintainability standard and produce a prioritized, actionable findings list without fixing anything. Hunts for "code judo" simplifications, spaghetti growth, wrong-layer logic, file-size explosions and muddy type boundaries, plus any language or framework standards the project names for the files the diff touches. Use when the user asks for a code review, to review the branch or PR, "review my changes", "what's wrong with this diff", a deep or harsh code quality audit, or a findings list before a fix pass.
metadata:
    github-path: skills/code-review
    github-ref: refs/tags/v4.8.0
    github-repo: https://github.com/wb-int/ndx-skills
    github-tree-sha: 16b7ce3ad1a60f396f2d68a76b85a5117d7e9612
name: code-review
---
# Code review

Produce findings. Do **not** fix them. The fix belongs to a separate agent with
a clean context, started after the user reads the findings.

## Non-negotiables

- **Read-only on source.** Never edit, refactor, format, stage, commit, or push
  application code. The only file you write is the findings file.
- **Ground every finding in the diff.** Cite `path#Lstart-Lend`. Never invent a
  problem, a line number, or a fix you have not read the surrounding code for.
- **No fix-it-while-I'm-here.** If a fix is one character, it still goes in the
  findings list.
- **Do not approve because it works.** Correct behaviour is the floor, not the
  bar (see [Approval bar](#approval-bar)).

## 1. Scope the review

```bash
git branch --show-current
GH_PAGER=cat gh repo view --json defaultBranchRef --jq '.defaultBranchRef.name' 2>/dev/null || echo main
git diff <default-branch>...HEAD --stat
git diff <default-branch>...HEAD
git status --porcelain
```

Review `<default-branch>...HEAD` **plus** uncommitted work — the user is usually
mid-change. If the branch is the default branch, review the uncommitted diff and
say so. If the diff is empty, stop and say there is nothing to review.

Read whole files, not just hunks, for anything you intend to flag structurally.
A finding about abstraction quality is not credible from a hunk alone. For
every touched file, compare its line count before and after the branch.

## 2. Load the project's contracts and extra standards

Read the local contracts before judging: the repo `AGENTS.md`, the target
package's `AGENTS.md`, and `docs/`. A "finding" that contradicts a documented
convention is your bug, not the author's.

Then load the extra standards the diff earns. The project names them in its
steering documents, e.g. "`.tsx` under `apps/mobile` →
`typescript-best-practices` and `react-native-best-practices`". Check the
changed file list, not the whole repo. Without such a mapping, use an installed
skill only when its description clearly covers the changed files' language or
framework. When a standard carries per-rule files (`rules/`, `references/`),
load the specific rule file before citing it; do not cite a rule from its
filename.

## 3. Review against the standard

Be **ambitious** about structure. Don't stop at local cleanups: look for the
**code judo** move — a restructuring that keeps behaviour but makes whole
branches, helpers, modes, flags, or layers disappear, so the code feels
inevitable in hindsight. Prefer deleting complexity over rearranging it, and a
much simpler idea over a cleaner version of the same messy one.

### Rules

| #   | Rule                                     | Flag when the diff…                                                                                                                                                                     |
| --- | ---------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| R1  | **Simplify structurally**                | keeps incidental complexity a visible reframing would delete; moves complexity around without reducing the concepts a reader must hold                                                  |
| R2  | **No file past 1k lines**                | pushes a file from under 1000 to over 1000 lines; ask whether to decompose first unless the file stays clearly organized for a compelling reason                                        |
| R3  | **No spaghetti growth**                  | bolts ad-hoc conditionals, one-off booleans, nullable modes, or special cases onto existing or unrelated flows; handles narrow edge cases in the middle of a busy function              |
| R4  | **Direct over magic**                    | adds generic "magic" handling hiding a simple data shape, thin or identity wrappers, pass-through helpers, or "temporary" branches likely to become permanent                           |
| R5  | **Explicit types and boundaries**        | adds unnecessary casts, `any`/`unknown`, optional parameters, loosely-shaped objects, or silent fallbacks that paper over an unclear invariant                                          |
| R6  | **Canonical layer, canonical helpers**   | leaks feature logic into shared paths or implementation details through APIs; puts logic in the wrong package or layer; duplicates a helper the codebase already has; copy-pastes logic |
| R7  | **Simple orchestration, atomic updates** | serializes obviously independent work, or lets related updates leave state half-applied — when the cleaner structure is obvious; no micro-optimization nits                             |

For every meaningful change ask: Is there a code-judo move? Could fewer
concepts, branches, or layers do it? Does it improve or worsen the local
architecture? Did a cohesive module become more coupled, stateful, or harder to
scan? Do repeated conditionals signal a missing model or helper? Does each
abstraction earn its keep?

### Preferred remedies

Delete a layer of indirection rather than polishing it · reframe the state
model so conditionals disappear instead of getting centralized · move ownership
so the feature becomes a natural extension of an existing abstraction · turn
special cases into a simpler default flow · replace condition chains with a
typed model or explicit dispatcher · split a large file into focused modules ·
separate orchestration from business logic · reuse the canonical helper · move
logic to the layer that owns the concept.

Never settle for "maybe rename this" when the real issue is structural.

### Approval bar

Treat these as **blockers** unless the author clearly justifies them:

- a plausible code-judo move would delete a lot of incidental complexity (R1)
- a file goes from below to above 1000 lines (R2)
- ad-hoc branching tangles an existing flow, or feature checks are scattered
  across shared code (R3)
- an unnecessary abstraction, wrapper, or cast-heavy contract makes the design
  more indirect (R4, R5)
- an existing helper is duplicated or logic lands in the wrong layer while a
  clear canonical home exists (R6)

## 4. Write the findings

Order: structural regressions → missed code-judo simplifications → spaghetti
and branching growth → boundary, abstraction, and type-contract problems →
file size and decomposition → modularity → legibility. A short list of
high-conviction findings beats a long list of nits; don't pad it with cosmetics
while a structural problem stands.

Write to `code-review-findings.md` in the repo root, overwriting any previous
run. It is a working file: never commit it.

```markdown
# Code review — <branch>

**Scope:** `<base>...HEAD` (+ uncommitted) · <n> files · +<adds> / -<dels>
**Standards applied:** code-review R1–R7, <extra standards>
**Verdict:** blocked | changes requested | approve with notes | approve

## Findings

### [1] <one-line problem statement>

- **Severity:** blocker | major | minor
- **Where:** `path/to/file#L42-L88`
- **Problem:** what is wrong and why it hurts maintainability.
- **Remedy:** the concrete restructuring. Prefer deleting complexity over
  rearranging it.
- **Standard:** R1–R7, or the extra standard's rule.

### [2] …

## Checked and clean

- <thing you actively verified and found fine — keep to a few lines>
```

Severity: **blocker** — an item from the approval bar; **major** — real
maintainability damage, not a merge blocker on its own; **minor** — worth doing,
cheap, no structural consequence. Drop anything below minor.

Tone: direct, serious, demanding — never rude, never softened. Say plainly when
a change makes the code messier or misses a dramatic simplification, e.g. "this
works, but adds another special case to a busy flow — can we move it behind its
own abstraction?" or "this moves the complexity around without deleting it — can
the model itself get simpler?"

## 5. Hand off — always end here

Post the findings summary in chat (counts by severity + the top two or three),
then **ask** whether to start the fix pass. Do not start fixing, and do not
assume consent from a prior message.

End with exactly this offer, filled in:

> Findings written to `code-review-findings.md` — **N blocker / N major / N minor**.
>
> I have not changed any code. Fixes belong in a fresh agent so the review
> context does not bias the implementation.
>
> **Start a new agent to fix these findings?** Open a new chat and paste:
>
> ```text
> Read code-review-findings.md and fix the findings in order, highest severity
> first. Work one finding per commit. After each, run the affected package's
> typecheck, lint, and tests. Skip any finding you disagree with and say why —
> do not silently drop it.
> ```
>
> Or tell me which findings to drop and I will re-scope the list.

If the user answers "yes" in this same session, still open a fresh agent rather
than fixing inline; if that is not possible in their client, say so and let them
choose.
