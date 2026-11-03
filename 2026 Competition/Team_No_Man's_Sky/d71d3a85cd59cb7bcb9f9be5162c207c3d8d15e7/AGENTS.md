# AGENTS.md

Repository-level guide for AI agents working in `LORR26_Straple`.

## Start Here

1. Read [solution/CLAUDE.md](solution/CLAUDE.md) for project rules, coding
   style, benchmark restrictions, and communication expectations.
2. For research or experiment-memory work, read
   [wiki/README.md](wiki/README.md) and [wiki/PROTOCOL.md](wiki/PROTOCOL.md).
3. For autonomous experiment loops, read
   [autoresearch/program.md](autoresearch/program.md).
4. For older solution documentation, use
   [solution/readme/AGENTS.md](solution/readme/AGENTS.md).

## Hard Rules

- Do not compile or run `lifelong` locally in this project.
- Use `./scripts/run_remote.sh` for builds, tests, and benchmarks, following
  `solution/CLAUDE.md`.
- Treat code as the source of truth. Research notes can be stale.
- Do not implement map-type-specific planner dispatch unless the user
  explicitly authorizes a policy change.

## Research Branches & PRs

One research effort — a single hypothesis or improvement iteration — lives in one
branch and closes with one PR (**one branch = one research**). Canonical rule and
PR-status values: [solution/CLAUDE.md](solution/CLAUDE.md) §«Ветки и PR для ресёрча».

- Branch name: `<type>-<N>/<what-is-done>`, e.g. `execution-1/async-step-persistent-instances`,
  `scheduling-13/topk-lookahead-task-steal-fix`, `combined-2/pepibtx-lns-portfolio`.
  Types map to `wiki/` subsystems: `execution`, `planning`, `scheduling`, `combined`
  (open list). `<N>` is a per-type incrementing counter, never reused.
- PR description: what was tried + results across ALL maps **after the run** (per-map
  finished tasks vs baseline and % delta), led by a `Статус:` line of `положительный`
  / `отрицательный` / `сабмит`. A negative PR must record what was learned and which
  directions to drop — negative results are knowledge, not silent dead ends.

## Research Wiki

When adding or changing research docs:

1. Put raw artifacts under `wiki/sources/` when needed.
2. Update maintained synthesis under `wiki/`.
3. Add a short entry to `wiki/log.md`.
4. Run:

```bash
python3 scripts/wiki_lint.py
```

Keep claims source-backed with date, commit when available, evidence, and next
check.
