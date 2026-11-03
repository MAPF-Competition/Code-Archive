# Fourth Strategy Trial Plan

This directory records the fourth strategy line for the LoRR 2026 Scheduling
Track.

The fourth strategy should not restart from scratch. It should combine the
surviving lessons from the first, second, and third strategy lines:

- first strategy: schedule sanitizer and safety guardrails
- second strategy: preprocessed region-flow scheduler and large-map runtime
  tuning
- third strategy: bounded auction improves dense middle-band assignment, but
  broad stabilization and small additive penalties were not robust

Primary plan:

- `fourth_strategy_plan.md`

Implementation should branch from `second_strategy` commit `0860b38`, not from
the current `third_strategy_scheduling` worktree.

Milestones:

- `2026-05-20_UTC_phase0-baseline-reproduction`: reproduced the second Phase 5
  code base on `fourth_strategy`; acceptance baseline is `2564` primary tasks
  with all hard-fail fields zero. Trend-output runs are diagnostic only.
- `2026-05-20_UTC_phase2-bucket-local-auction`: rejected. Safety stayed clean,
  but primary total dropped to `2475` and `fulfill_1000` dropped to `412`; source
  was reverted.
- `2026-05-20_UTC_phase3-throughput-bottleneck-audit`: diagnostics milestone.
  Best-supported bottleneck is dense-start dispatch coverage/pacing; next probe
  should be narrow and `fulfill_500` first.
- `2026-05-20_UTC_phase4-dense-start-dispatch-coverage`: kept candidate.
  Dense-start scan profile improved primary total from `2564` to `2663` and
  `fulfill_1000` from `505` to `605`, with all hard-fail fields zero. Next
  phase should harden communication and guard behavior before adding auction.
- `2026-05-20_UTC_phase5-guard-hardening`: complete. Communication guards and
  sentinel repeats stayed safety-clean, dense-start activation stayed inactive
  on `room`, `random`, `maze_t250`, and `iron_t250`; freeze Phase 4 as the
  fourth-strategy base and move to final submission validation.
- `2026-05-20_UTC_phase6-final-submission-validation`: complete. Fresh
  `./compile.sh` produced `./build/lifelong`; final primary total was `2676`
  with all hard-fail fields zero; communication guards were safety-clean.
