# Contradictions And Stale Notes

This page records disagreements between research notes, current code, and
benchmark evidence. Do not delete old notes just because they are stale; mark
the conflict here and point to the source.

## KDefaults: PMSEPIBTX_LNS vs EPIBTX STEP

- Status: resolved by code
- Older claim: May research repeatedly calls
  `PMSEPIBTX_LNS(3) + TOPK_HUNGARIAN_GREEDY + GG=ENABLE + PRIORITY_TPG` the
  current flagship.
- Current code: HEAD `f8a697f` has `PlannerType::EPIBTX` and
  `PlannerMode::STEP` in `solution/src/utils/config.hpp`.
- Resolution: use May notes as historical evidence. For current config, read
  code.

## TFLOW: Earlier Winner Notes vs June 4 Methodology Pause

- Status: open
- Older claim: `solution/research/ideas/tflow_handoff.md` records TFLOW v5 as
  useful on fulfill-B and main maps, but not fulfill-A.
- Newer evidence: pruned source `research_20260604_tflow_fulfill.md` shows a
  fulfill-B screen whose noise floor was larger than expected TFLOW effects.
- Resolution: do not treat TFLOW as submission-ready from these notes alone.
  Re-benchmark with paired or lower-noise methodology.

## Research Links After `_archive/` Move

- Status: resolved on `2026-06-06`
- Symptom: `solution/research/ideas/*.md` still contains many links like
  `../REVIEW_warehouse_consensus.md`, but the targets are under
  `solution/research/_archive/`.
- Resolution: added redirect pages at the old paths and fixed archive-relative
  links. `python3 scripts/wiki_lint.py` now reports OK.

## Prompt Handoff: EPIBTX_MICRO vs Code Default

- Status: resolved by code
- Handoff claim: pruned source `prompt_next_session.md` says
  `planner = EPIBTX_MICRO` and `micro_planner = ENABLE`.
- Current code: [solution/src/utils/config.hpp](../solution/src/utils/config.hpp)
  sets `PlannerType::EPIBTX` and `PlannerMode::STEP`.
- Resolution: treat the handoff's implementation and benchmark notes as useful,
  but do not trust its config snapshot without code recheck.

## Mode Matrix vs Current Default

- Status: open strategic tension
- Matrix evidence: [planner_mode_matrix_report.md](../solution/readme/tooling/planner_mode_matrix_report.md)
  (consolidates the pruned root `TESTING_REPORT.md` + `ALL_ALGOS_RESULTS.md`) shows
  different best modes by family.
- Current code: `EPIBTX + STEP`.
- Resolution: current default may be a pragmatic compromise or based on newer
  evidence not yet ingested. Do not use the mode matrix alone to switch
  defaults.
