# Proposal 0018 — The guard asks about gain and limit edits instead of refusing them

- **Status:** Done 2026-12-24. The owner asked for this change in chat and applied the patch, because an agent does not
  loosen its own guard. Still to check: step 2 of the test, that the prompt appears.
- **Gate:** guardrail
- **Raised:** 2026-12-24, built on `bf4f696`, run journal:
  [2026-12-24 apply the lean clamp](../journal/2026-12-24-apply-lean-clamp.md)

## The change

All of it is in [`0018-gain-edits-ask.patch`](0018-gain-edits-ask.patch). From the repo root on the laptop:

```bash
git checkout -- .claude/hooks/guard_protected_files.py && git apply docs/proposals/0018-gain-edits-ask.patch
```

The `git checkout` drops the one-word edit (and the editor's reformatting) made to the guard by hand on 2026-12-24;
the patch contains that change. Do not save the guard from an editor that reformats Python: the mutation check looks
for exact text in it.

| File | What changes |
| --- | --- |
| `.claude/hooks/guard_protected_files.py` | an edit to a gain, clamp, velocity limit, `update_rate` or `cmd_vel_timeout` returns **ask**, not **deny**; comments and the message say so |
| `.claude/hooks/test-guard-protected-files.sh` | the 25 gain cases expect `gain-ask`: an "ask" *with the gain rule's reason*. A crashed guard also answers "ask", so checking the word alone would let a broken guard pass |
| `.claude/hooks/mutation-check-guard.py` | two new breakages for the gain rule; and a repair: it had not run since 2026-11-24, because its copy left out `.git`, which the tests need |
| `.claude/settings.json` | `ask` rules for the two hardware YAML files (below) |
| `CLAUDE.md`, ADR 0005, `docs/proposals/README.md`, two skills | the rules described as they then are |

**Unchanged:** version pins and removing a safety behavior are still refused. The guardrail files still ask.

**Why the `ask` rules.** In `bypassPermissions` mode a hook's "ask" may not stop an edit: Claude Code's
[list of prompts that mode keeps](https://code.claude.com/docs/en/permission-modes#actions-no-mode-auto-approves)
names explicit `ask` rules, not hooks. With the rules, the two files prompt in every mode. The cost: they match the
file, so an edit to a comment in it prompts too.

## Why

Once the owner has accepted exact values, having to paste them by hand adds a step and no safety. A prompt that shows
the diff keeps the decision with the owner.

## Evidence

In a scratch copy of the repo, nothing applied here: the guard's tests pass (81 cases); the mutation check catches
30 of 30 breakages. **Not verified:** that the prompt appears in the desktop app, in any permission mode.

## Risk

- A prompt can be approved by habit; a refusal could not. The changed rules tell an agent to attempt a gain edit only
  after a human agreed to the exact values.
- An unattended run that attempts one is refused (`claude -p`) or stalls on the prompt (an open session nobody is
  watching). The rules say not to attempt it there.

## Test for a human

1. Apply the patch; run `.claude/hooks/test-guard-protected-files.sh` (last line: `81 cases`, no `FAIL`).
2. In a new session, ask the agent to change a comment in `rocko_controllers.yaml`. A prompt must appear; refuse it.
3. Commit the changed files, or ask the agent to.

## Decision

- 2026-12-24, the owner: **applied**. Afterwards the guard's tests passed (81 cases) and the mutation check caught 30
  of 30 breakages in the repo itself.
