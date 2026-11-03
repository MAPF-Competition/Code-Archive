# Archive Synthesis: Feedback Rules

## Raw Sources

- `feedback_no_hybrid_planner.md`
- `feedback_no_shortcut_capitulation.md`
- `feedback_no_silent_rollback.md`
- `feedback_no_warm_start.md`

## Status

Historical rule redirects that preserve project-memory constraints.

## Maintained Rules

- Do not implement map-type-specific planner dispatch unless explicitly
  authorized.
- Do not use a shortcut fallback to avoid solving the root cause without
  recording the policy change.
- Do not silently roll back a losing experiment; document the result.
- Do not add warm-start behavior where project memory says it is incompatible
  without fresh evidence and a reversible gate.

## Maintained Links

- [AGENTS.md](../../AGENTS.md)
- [solution/CLAUDE.md](../../solution/CLAUDE.md)
- [experiments/loop_ideas_history.md](../experiments/loop_ideas_history.md)

## Next Check

When a new rule appears in user feedback, add it to repo-level instructions or
the maintained wiki rather than leaving it only in chat memory.
