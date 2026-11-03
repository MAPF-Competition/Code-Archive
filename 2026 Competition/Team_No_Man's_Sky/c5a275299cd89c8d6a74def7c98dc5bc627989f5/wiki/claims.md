# Claims Registry

This page tracks high-impact claims that can affect implementation or
submission choices.

## C001 - Current Default Planner Is EPIBTX STEP

- Status: current
- As of: `2026-06-08`, HEAD `f8a697f`
- Evidence: `solution/src/utils/config.hpp`, `kDefaults.planner.type =
  PlannerType::EPIBTX`, `kDefaults.planner.mode = PlannerMode::STEP`
- Why it matters: many May research notes describe `PMSEPIBTX_LNS` as current
  flagship. That is historical now.
- Next check: re-open `solution/src/utils/config.hpp` before any statement
  about the active submission config.

## C002 - May Master Research Is Historical, Not Current Config Truth

- Status: current
- As of: `2026-06-06`
- Evidence: `solution/research/MASTER_RESEARCH.md` references submission #20
  and `PMSEPIBTX_LNS`; code now defaults to `EPIBTX`.
- Why it matters: it remains useful for problem decomposition, but its
  priorities need re-ranking against the current EPIBTX track.
- Next check: create planner/scheduler/executor/map wiki pages that reclassify May claims as
  current, stale, or still-open.

## C003 - TFLOW June 4 Fulfill-B Screen Was Inconclusive

- Status: current
- As of: `2026-06-04`
- Evidence: `research_20260604_tflow_fulfill.md` pruned source, maintained in
  [experiments/tflow_fulfill_20260604.md](experiments/tflow_fulfill_20260604.md)
- Summary: baseline spread on fulfill-B was about `38341..43723`, larger than
  the expected TFLOW effect. The screen was paused for methodology, not because
  TFLOW was proven good or bad.
- Next check: use paired baseline/variant runs or a lower-noise plain EPIBTX
  setup before drawing conclusions.

## C004 - EPIBTX_TICK Standalone Win Did Not Transfer To MICRO

- Status: current handoff
- As of: `prompt_next_session.md`, HEAD noted there as `7ad2a95`
- Evidence: `prompt_next_session.md` pruned handoff, maintained in
  [experiments/epibtx_tick.md](experiments/epibtx_tick.md)
- Summary: standalone per-tick reservation looked strong, while
  `EPIBTX_TICK_MICRO` regressed in the measured submission micro mode.
- Next check: inspect current code and rerun remote benchmark before changing
  `kDefaults`.

## C005 - Link Rot From Archive Refactor Was Repaired

- Status: current, repaired
- As of: `2026-06-06`
- Evidence: `python3 scripts/wiki_lint.py`
- Summary: initial lint found `538` broken local markdown links. Redirect pages
  for archived research plus archive-relative path fixes reduced this to `0`.
- Why it matters: agents following stale links lose source evidence and may
  reconstruct claims from memory.
- Next check: run the lint after any research file move or new wiki ingest.

## C006 - Prompt Handoff Is Stale On Current Default Config

- Status: current contradiction
- As of: `2026-06-08`, HEAD `f8a697f`
- Evidence: `prompt_next_session.md` pruned handoff,
  [solution/src/utils/config.hpp](../solution/src/utils/config.hpp)
- Summary: the handoff says current submission default is `EPIBTX_MICRO`;
  current code default is `EPIBTX + STEP`.
- Next check: re-open `config.hpp` before using handoff config claims.

## C007 - Planner Mode Winners Are Map-Family Dependent

- Status: current evidence
- Evidence: [planner_mode_matrix_report.md](../solution/readme/tooling/planner_mode_matrix_report.md),
  [experiments/planner_mode_matrix.md](experiments/planner_mode_matrix.md)
- Summary: simple favored `EPIBTX TICK`, tunnel favored `EPIBTX SYNC_STEP`,
  dense matrix max was `EPIBT27 SYNC_STEP`. Current `EPIBTX STEP` is not a
  universal matrix winner.
- Next check: rerun relevant family matrix after planner/default changes.

## C008 - Dense Capstone Gains Were Positive But Gated

- Status: current evidence
- Evidence: `loop_ideas/CAPSTONE_ablation.md` (pruned, in git history),
  [experiments/capstone_dense_ablation.md](experiments/capstone_dense_ablation.md)
- Summary: compression plus robot power exponent improved dense by `+4.7%`
  in a 3-run median, with gates protecting other map families.
- Next check: revalidate gates when changing planner mode or dense defaults.

## C009 - Maintained Wiki Is Split By Planner Scheduler Executor

- Status: current
- As of: `2026-06-08`, HEAD `f8a697f`
- Evidence: [planner/README.md](planner/README.md),
  [scheduler/README.md](scheduler/README.md),
  [executor/README.md](executor/README.md),
  [coverage.md](coverage.md)
- Summary: maintained component synthesis is now organized by planner,
  scheduler, and executor rather than the older `components/` directory.
- Next check: run `python3 scripts/wiki_lint.py` after any wiki move.

## C010 - Archive Deep Dives Have Source-Specific Synthesis Pages

- Status: current
- As of: `2026-06-08`, HEAD `f8a697f`
- Evidence: [archive/README.md](archive/README.md),
  [archive/review_gg_tfog.md](archive/review_gg_tfog.md),
  [archive/review_iron_consensus.md](archive/review_iron_consensus.md),
  [archive/review_perf_arch.md](archive/review_perf_arch.md),
  [archive/review_sched_exec.md](archive/review_sched_exec.md),
  [archive/review_warehouse_consensus.md](archive/review_warehouse_consensus.md)
- Summary: each archived May deep dive/review now has a maintained wiki page
  that states raw source, status, key claims, current caveats, and next check.
- Next check: when an archive claim drives code, re-open current code and update
  the relevant synthesis page with the result.

## C011 - Benchmark Claims Are Separated By Evidence Strength

- Status: current
- As of: `2026-06-08`, HEAD `f8a697f`
- Evidence: [experiments/benchmark_evidence.md](experiments/benchmark_evidence.md),
  [sources/bench/README.md](sources/bench/README.md)
- Summary: benchmark claims with raw artifacts are separated from handoff claims
  that still need fresh paired remote runs.
- Next check: every new benchmark artifact should update both the source index
  and a maintained experiment page.
