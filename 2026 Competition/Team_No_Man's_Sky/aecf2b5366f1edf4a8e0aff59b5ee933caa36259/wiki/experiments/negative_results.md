# Negative Results And Rejected Hypotheses

This page is the maintained "do not repeat" index for autoresearch. It stores
distinct rejected hypotheses, not every raw failed run. Full operational logs
belong under `autoresearch/runs/<tag>/`; source benchmark artifacts belong
under `wiki/sources/bench/` when they are worth preserving.

Before proposing a new experiment, check this page and avoid repeating a
rejected hypothesis unless its `Recheck only if` condition is satisfied.

## H-EPIBTX-OPSHAPE-001 - Op-Shape Scoring Knobs

- Status: rejected/default-off
- As of: 2026-06-07 wiki ingest of loop history.
- Scope: EPIBTX scoring.
- Hypothesis: early-hit bonus, idle-tail penalty, or F-streak bonus can improve
  dense behavior without damaging EPIBTX crown maps.
- Evidence: pruned `loop_ideas/iter1_results.md`,
  [loop_ideas_history.md](loop_ideas_history.md).
- Result: no clean win; tunnel/simple controls mostly stayed in noise or
  regressed.
- Reason: the knobs reshape action ordering on maps where EPIBTX is already
  strong, while the dense signal was not decisive.
- Recheck only if: the EPIBTX operation scoring stack changes materially.
- Next check: require a paired remote benchmark with simple/tunnel regression
  guards before considering nonzero defaults.

## H-EPIBTX-MULTICONFLICT-RANDOM-001 - Random-Gated Multi-Conflict

- Status: rejected
- As of: 2026-06-07 wiki ingest of loop history.
- Scope: EPIBTX backtracking/reservation on RANDOM maps.
- Hypothesis: enabling dormant multi-conflict joint replan only on `MapType::RANDOM`
  improves rand maps while leaving controls untouched.
- Evidence: pruned `loop_ideas/iter2_results.md`.
- Result: rand regressed `-4.5%` with random-only gating and `-9.7%` with
  all-map activation.
- Reason: joint replan consumed backtracking budget without payoff in the
  current EPIBTX stack.
- Recheck only if: the reservation or backtracking core changes materially.
- Next check: do not repeat the same random-only toggle as an autoresearch idea.

## H-EPIBTX-CONGESTION-EMA-001 - Cell Congestion EMA

- Status: rejected/default-off
- As of: 2026-06-07 wiki ingest of loop history.
- Scope: EPIBTX cross-tick congestion scoring.
- Hypothesis: a cell congestion EMA can steer agents away from hot cells and
  improve dense maze/room maps.
- Evidence: pruned `loop_ideas/congestion_ema_results.md`,
  [loop_ideas_history.md](loop_ideas_history.md).
- Result: mixed A/B behavior; not shippable as a shared map-family default.
- Reason: per-scenario density variance inside the same map family defeated one
  shared parameter.
- Recheck only if: the feature becomes per-scenario calibrated by an allowed
  policy, or the congestion signal is normalized differently and validated.
- Next check: use paired A/B family runs, not a single dense aggregate.

## H-EPIBTX-FWD-OVERLAP-001 - Forward-Overlap Soft Mutex

- Status: rejected
- As of: 2026-06-07 wiki ingest of loop history.
- Scope: EPIBT27 mechanism port into EPIBTX.
- Hypothesis: soft forward-overlap reservation can transfer from EPIBT27 into
  the current EPIBTX stack.
- Evidence: pruned `loop_ideas/iter5_results.md`,
  [loop_ideas_history.md](loop_ideas_history.md).
- Result: did not transfer cleanly; reverted.
- Reason: EPIBTX already has stronger directed-edge/stuck handling, so the port
  added constraint cost without a reliable win.
- Recheck only if: EPIBTX reservation ownership or seed-loop behavior changes.
- Next check: require a focused collision/reservation trace before another port.

## H-EPIBTX-COMPRESS-FLOOR-001 - Maze/Room Compression Floor

- Status: rejected
- As of: 2026-06-07 wiki ingest of loop history.
- Scope: EPIBTX distance compression outside RANDOM maps.
- Hypothesis: adding a piecewise compression floor can keep the rand
  compression win while fixing maze/room corridor regressions.
- Evidence: pruned `loop_ideas/iter6_results.md`,
  [loop_ideas_history.md](loop_ideas_history.md).
- Result: did not fix corridor regressions; reverted.
- Reason: maze/room failures appeared structural rather than near-goal-band
  compression artifacts.
- Recheck only if: the smart-distance formula or corridor handling changes
  materially.
- Next check: keep RANDOM-only compression gating unless fresh paired evidence
  says otherwise.

## H-EPIBTX-DIR-CONGESTION-001 - Directed Head-On Congestion EMA

- Status: rejected
- As of: 2026-06-07 wiki ingest of loop history.
- Scope: EPIBTX corridor head-on standoff handling.
- Hypothesis: directed-edge accumulation plus against-flow penalties can solve
  maze/room corridor standoffs.
- Evidence: pruned `loop_ideas/iter7_results.md`.
- Result: maze-A/room-A/rand-A improved in the recorded screen, but
  maze-B/room-B regressed; reverted.
- Reason: A/B density variance inside the same map class made a shared lambda
  unsafe.
- Recheck only if: the signal is made adaptive by evidence-backed local density
  logic, or the reservation core changes.
- Next check: do not repeat a plain lambda sweep without a new normalization
  argument.

## H-EPIBTX-SOLVE-PASSES-NARROW-001 - Extra Solve Passes On Narrow Maps

- Status: rejected
- As of: 2026-06-07 wiki ingest of loop history.
- Scope: EPIBTX narrow map effort tuning.
- Hypothesis: narrow maps are under-solved, so increasing `solve_passes` beyond
  2 improves maze/tunnel with acceptable cost.
- Evidence: pruned `loop_ideas/depth_map_gate.md`.
- Result: `solve_passes > 2` was inconsistent across maze/tunnel scenarios and
  not shipped.
- Reason: more effort helped some scenarios and hurt others; it was not
  gateable by the existing family split.
- Recheck only if: a new cheap effort gate predicts which narrow scenarios
  benefit.
- Next check: keep `solve_passes = 2` as the baseline for narrow experiments.

## H-EPIBTX-WARMSTART-TAIL-001 - Warm-Start Tail Seed

- Status: rejected
- As of: 2026-06-07 wiki ingest of loop history.
- Scope: EPIBTX variant warm-starting.
- Hypothesis: warm-starting from previous tail state improves continuity.
- Evidence: pruned `loop_ideas/variant_leaderboard.md`,
  [loop_ideas_history.md](loop_ideas_history.md).
- Result: caused large losses and was rejected.
- Reason: stale or over-constraining tail state damaged current planning more
  than it helped continuity.
- Recheck only if: the executor/planner handoff changes and a trace proves tail
  state is valid under the new invariant.
- Next check: avoid warm-start tail-seed ports in autoresearch by default.

## H-EPIBTX-TICK-MICRO-001 - Per-Tick Reservation Transfer To MICRO

- Status: contradicted/current handoff
- As of: 2026-06-07 wiki ingest of handoff claims.
- Scope: EPIBTX_TICK and micro-planner integration.
- Hypothesis: standalone per-tick reservation gains transfer directly to
  `EPIBTX_TICK_MICRO`.
- Evidence: [epibtx_tick.md](epibtx_tick.md),
  [benchmark_evidence.md](benchmark_evidence.md).
- Result: handoff says standalone looked strong, while MICRO integration
  regressed in measured submission micro mode.
- Reason: inheritance/micro interaction was not equivalent to standalone
  per-tick reservation.
- Recheck only if: current code is inspected and a fresh paired remote benchmark
  is run against the current `kDefaults`.
- Next check: treat this as open engineering work, not a ready transfer.
