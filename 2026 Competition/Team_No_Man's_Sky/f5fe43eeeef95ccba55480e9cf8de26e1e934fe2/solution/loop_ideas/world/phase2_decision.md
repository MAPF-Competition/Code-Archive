# Phase 2 — hard-commit → scheduler: DECISION (orchestrator, 2026-07-16)

## Finding: the primary mechanism is a WALL (committed effect provably zero)

Phase 2's stated goal — "scheduler skips reassign/steal of hard-committed (idx>0) agents"
— is **already guaranteed by the unmodifiable harness**, verified against code (not docs):

- **`src/TaskManager.cpp:46-50` (`validate_task_assignment`, UNMODIFIABLE):** any proposed
  reassignment of an agent whose current task has `idx_next_loc > 0` is force-reverted
  (`assignment[i_agent] = current_assignment[i_agent]`). The harness `idx_next_loc` is the
  **true live** value, incremented at `:137-140` the tick an agent reaches a waypoint. ⇒ a
  hard-committed agent is protected the instant it commits — our scheduler cannot reassign it.
- **`schedule_impl` apply-pass (`scheduler_dispatch.cpp:1114-1116`, `:1224-1228`)** runs on the
  harness-live `env` and *also* force-keeps `idx>0` (`must_keep = task->idx_next_loc > 0`).

So Phase 2's exact target (idx>0) is **double-protected on live idx** (harness + apply-pass).
Correcting the BACKGROUND worker's stale snapshot idx (the proposed design) changes what the
**worker proposes**, but both the apply-pass and the harness revert any committed-agent
reassignment regardless. **Committed-schedule effect = 0** (this is the ROLE's named wall:
"task-assignment commit is harness-fixed... gains from planner pre-positioning, NOT per-tick
assignment credit"). `switch_after_open` ≈ 0 in baseline by construction.

Idea-agent convergence confirming this: C (redundancy trace), B/K2 (harness force-pin), A
(flagged apply-time idx freshness as the gating open question). All three + my harness read agree.

## The only testable residual: worker-solve efficiency
Correcting the worker's stale snapshot could still (a) reduce Hungarian instability from the
worker considering invalid committed-reassignments, (b) free `reassign_cap` slots on fulfill
(cap=3000; committed-but-stale agents currently consume cap). This is second-order and, per
`readme/executor/baselines.md` (fresher scheduler doesn't move fulfill-A), **expected within
fulfill noise (~1-3% 1-run)**. Not provable zero → worth ONE cheap A/B.

## Decision
1. **Implement idea A's minimal, reversible design** (default-off) purely to A/B-measure the
   residual — NOT because a committed win is expected. Design (A, coherence-vetted by B):
   - New gated block in `executor_dispatch.cpp` inside `if(ready)`, AFTER `continuous_releases`
     (`:3731`), BEFORE `async_scheduler_submit_fresh` (`:3733`). For each agent where World's
     binding == `curr_task_schedule[a]` and World's `crossed_idx (last_idx_) ∈ [1, waypoint_count)`:
     `env->task_pool[tid].idx_next_loc = max(existing, crossed_idx)`. The existing
     `idx>0→is_taken` guard (`scheduler_dispatch.cpp:130,259`) then protects it in both worker
     build sites — **zero scheduler edits**.
   - Getter on `world.{hpp,cpp}`: `WorldCommitView commit_view()` — one locked copy of
     `bound_task_id_` + `last_idx_` (only these two; `last_idx_>=1 ⟺ hard_commit_emitted_`).
   - Flag: `scheduler.continuous_hard_commit` / `LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT`, default
     **off**. Resolve the World dependency in config post-parse:
     `if (cfg.scheduler.continuous_hard_commit) cfg.world.observe = true;` (so the Phase-1 hook
     stays byte-identical unchanged and turns on only when needed). Off → correction block not
     entered, World hook not called → **byte-identical flagship**.
   - Edges (B): skip agents with `curr_task_schedule[a] < 0` (continuous_releases already freed
     done agents); skip if tid not in pool; skip `crossed_idx >= waypoint_count` (that's done,
     don't pin). Order: this block runs AFTER continuous_releases so a done agent (schedule=-1)
     is already excluded.
2. **A/B threshold (declared up front):** keep ON only if fulfill-A shows a **consistent
   out-of-noise gain (≥~2%, 2-run)**. Otherwise leave **default-off** and close Phase 2 as a
   documented wall (redundant with harness). Watch `metrics.scheduler.reassign.*`
   (`switch_after_open` ≈0 expected) + `metrics.world` + numTaskFinished.
3. **Skip the separate 3-reviewer review-ideas round** — the 3 idea agents already
   cross-verified against code (A design / B coherence / C redundancy) and I verified the
   decisive harness proof. The mandatory **REVIEW-CODE on the diff is kept**.
4. **Expected outcome: within-noise wall → pivot to Phase 3** (feed the World fresh task-state
   to the PLANNER for pre-positioning — no harness protection there; this is where rule-4 says
   the real gain is) and/or Phase 4 (predictor). Phase 2's negative result closes the
   "hard-commit → scheduler" direction with a code-cited reason.

## Test commands (serial, real delay, 10k)
- Primary: `./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --env-sweep LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT=0,1 --parallel 2 --threads 16 --steps 10000 --build-jobs 32`
- Regression: `./scripts/run_remote.sh --scenario dense --env-sweep LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT=0,1 --parallel 16 --threads 1 --steps 10000 --build-jobs 32`
