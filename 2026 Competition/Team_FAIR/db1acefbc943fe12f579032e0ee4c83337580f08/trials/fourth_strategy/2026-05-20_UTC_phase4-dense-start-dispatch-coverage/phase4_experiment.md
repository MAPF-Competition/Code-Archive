# Phase 4 Dense-Start Dispatch Coverage Probe

Date: 2026-05-20

## Hypothesis

Phase 3 diagnostics showed that `fulfill`-like dense starts leave many free
agents unassigned early even when hard scheduler errors are zero. The suspected
issue is dispatch coverage and pacing, not the lack of a stronger auction.

Phase 4 tests a narrow coverage-first scan profile for dense starts. It keeps
the existing local, adjacent, and global fallback order, but reduces per-agent
candidate scan caps when observable bucket-density signals say the scheduler is
spending too much budget on too few agents.

## Guardrails

- Do not branch on public map names, input filenames, or benchmark labels.
- Do not add global auction, all-agent matching, or global edge sorting.
- Do not mutate shared environment, task pool, planner state, executor state, or
  robot state.
- Return only `proposed_schedule[agent] = task_id` or `-1`.
- Revert if guard maps regress by more than expected run-to-run noise.

## Dense-Start Signal

The source probe may activate only when all of these observable signals are
true:

- region buckets are available
- `time_limit >= 500`
- `1000 <= teamSize < 5000`
- at least `1000` free agents
- available tasks are at least free agents
- sampled average local bucket size is at least `6`
- sampled average adjacent bucket size is at least `24`

The bucket-density signal samples at most `256` free agents.

## Result

Phase 4 is kept as a candidate.

- Primary total improved from `2564` to `2663`.
- `fulfill_1000` improved from `505` to `605`.
- Hard-fail fields stayed zero.
- Dense-start activation remains based only on runtime observable signals.
- The next phase should harden guard behavior and communication sensitivity
  before adding any auction or matching layer.
