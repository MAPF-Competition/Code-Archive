# Phase 2 — hard-commit → scheduler: RESULTS & VERDICT (orchestrator)

Date 2026-07-16. Task 59, Phase 2. **Status: WALL (negative result) — flag kept default-off, committed as documented instrument.**

## Loop executed
- Ideas (3 parallel: snapshot-correction design / coherence+alternative / measurement+redundancy) → `phase2_ideas_{A,B,C}.md`
- Orchestrator verified the decisive premise against code → `phase2_decision.md`
- Implement (idea A, minimal idx-correction, default-off) → `phase2_impl_notes.md`
- Review-code (adversarial, A–G) → **GO, no blocker** → `phase2_code_review.md`
- A/B test (fulfill-A/B p2×t16 + dense p16×t1, env-sweep 0,1) → `phase2_test_results.md`

## The wall (code-verified)
Phase 2's goal — scheduler skips reassign of hard-committed (idx>0) agents — is **already guaranteed by the unmodifiable harness**: `src/TaskManager.cpp:46-50` (`validate_task_assignment`) force-reverts any reassignment of an agent whose current task has `idx_next_loc>0`, using the harness's TRUE live idx (incremented at `:137-140` the tick a waypoint is reached). The apply-pass (`scheduler_dispatch.cpp:1114-1116`) also keeps idx>0 on live idx. So correcting the BACKGROUND worker's stale-snapshot idx cannot change the committed schedule. Only a second-order worker-solve-efficiency residual was testable.

## A/B result (kDefaults flagship, 10k, real delay)
| scenario | OFF finished | ON finished | Δ% |
|---|---:|---:|---:|
| fulfill-A | 22412 | 22527 | **+0.513%** |
| fulfill-B | 36612 | 36561 | **−0.139%** |

Mixed-sign, both <0.6% — deep inside fulfill noise (~1-3%), far below the ≥2% KEEP threshold. All `metrics.scheduler.reassign.*` counters OFF≈ON (ON marginally lower) → near-no-op. dense regression clean (aggregate ex two bimodal tunnel outliers = −0.247%). World sanity on fulfill: ON `hard_commit_total`=31999/41210, `done_total`≈`numTaskFinished`, OFF cells carry no `metrics.world`.

## Verdict & disposition
**WALL — leave `scheduler.continuous_hard_commit` default-off.** No out-of-noise gain; committed effect is harness-redundant. Kept in-tree (byte-identical off) as a reversible instrument + it exercises the World read-side API (`commit_view`) that later consumers may reuse.

## Learned (closes a direction)
- The "hard-commit → scheduler anti-thrash" lever is **pre-empted by the harness** (`validate_task_assignment`). Do not re-pursue scheduler-side committed-agent protection. The genuine anti-thrash lever for NOT-yet-committed (idx==0) agents is task-47's domain (already shipped).
- The World substrate's throughput value therefore lives DOWNSTREAM where there is NO harness protection: Phase 3 (fresh task-channel → planner pre-positioning) and Phase 4 (predictor).

## → Phase 3 (World fresh task-state → planner).
