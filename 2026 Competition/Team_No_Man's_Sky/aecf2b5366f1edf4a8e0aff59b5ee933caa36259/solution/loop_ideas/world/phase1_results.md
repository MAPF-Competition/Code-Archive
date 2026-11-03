# Phase 1 — World observe-only tracker: RESULTS & VERDICT (orchestrator)

Date 2026-07-16. Task 59, Phase 1. **Status: DONE — validated, committed, default-off.**

## Loop executed
- Ideas (3 parallel; lenses: data-model/hook, event-detection/validation, minimal-reversible-port) → `phase1_ideas_{A,B,C}.md`
- Review-ideas (3 parallel; correctness / cleanliness / perf) → `phase1_review_{1,2,3}.md`; resolved tensions T1–T4 → `phase1_decision.md`
- Implement → `world.{hpp,cpp}` + 4 edits + CMake line; `phase1_impl_notes.md`
- Review-code (adversarial, 6 flags) → **GO, no blocker**; `phase1_code_review.md`
- Test (dense A/B) → `phase1_test_results.md`

## Decisions (traceable to reviews)
- **Hook:** `Executor::next_command:4646`, after the delay-age loop, gated on `system_timestep` (heatmap re-entry) + `world.observe`. (T1 → review 1: mode-agnostic single per-tick entry; B's STEP-only hook rejected.)
- **Singleton:** `bridge/world.{hpp,cpp}`, `get_world()` magic-static mirroring `TaskDataCache`. (T2 → review 2: cohesion + 1 CMake line.)
- **Storage:** per-agent fixed-N vectors, re-seeded on binding change — reconciles "per-task monotone idx" (review 1) × "no growing map" (review 3).
- **Detection:** replays `TaskManager` `idx_next_loc` rule; hard-commit 0→1, done idx==size, per-binding dedup.
- **Validation sink:** `out.json metrics.world` (drain survives `_exit` via `driver.cpp:330`) + offline diff vs harness `js["events"]` on `(task_id, seq)`. (T3 → review 3: B's atexit concern was a conflation.)
- **Flag:** `world.observe` / `LORR_WORLD_OBSERVE`, default-off.

## Test verdict (dense 50 scenarios × {off,on}, p16×t1, 10k, real delay)
- Build clean 31.5s, **0 crashes** across 100 cells.
- **Byte-identity OFF:** `metrics.world` absent in all OFF cells, present in all 50 ON cells.
- **Observe-only:** Σ finished flat (total +0.31%, rand −0.02% — within dense noise). Per-cell maze swings (max 40% @ maze-120) are known run-to-run nondeterminism + maze bimodality (mixed-sign, aggregate flat; an OFF-vs-OFF control would show the same spread), NOT observer perturbation — and moot for submission (ships OFF).
- **Detection vs harness ground truth:** `done_total` vs `numTaskFinished` residual mean **0.017%** (max 0.4%); event-join `(task_id,seq)` **99.99–100%**, FP≈0, FN≤staleness (0–9) = the acknowledged 30-tick cache residual (Phase 3 removes it).

## Deferred nits (fold into Phase 2, which edits these same files)
- Gate the `motion_metrics.cpp` drain block on `world.observe` (avoid constructing the empty singleton at shutdown when off) — cosmetic; byte-identity of results already holds.
- Code-review NITs — see `phase1_code_review.md`.

## GO → Phase 2 (hard-commit set → scheduler skips reassign/steal of committed agents).
