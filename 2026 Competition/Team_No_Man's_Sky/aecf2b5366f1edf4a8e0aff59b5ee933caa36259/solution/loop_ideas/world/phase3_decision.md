# Phase 3 — fresh goals → planner: DECISION (orchestrator, 2026-07-16)

## Finding (synthesis of ideas A/B/C — all code-verified)
- **Design (A):** on the flagship EPIBTX/PEPIBTX_LNS path the planner reads targets ONLY from
  `task_pool[tid].idx_next_loc` via `fill_robots_from_roll` (`bridge_state_convert.cpp:180-237`)
  — it does NOT read `env->goal_locations`. So the fix = the SAME correction as Phase 2
  (`idx_next_loc = max(idx, crossed)`), applied at the two PLANNER cache-swap sites, not the
  scheduler one. This consumer has no harness `validate` wall (unlike Phase 2).
- **Masking (B) — the key caveat:** the common "agent heading to pickup" case is ALREADY handled
  — `fill_robots_from_roll` hands the planner the FULL remaining chain (`robot.targets =
  locations[idx..]`) and MSEPIBTX auto-advances `concept_target` across waypoints within one
  horizon (`msepibtx.cpp:944-966`). The genuine residual Phase 3 fixes is only the narrower
  **"already-crossed-pickup, still-stale-snapshot → backward-pull/stall near the pickup"** case.
  Magnitude ≈**0.5–2%** on fulfill (at the 1-run noise floor). **WALL-risk HIGH-MEDIUM.**
- **Predictor (C):** fresh goals are ORTHOGONAL to `predict_advance_one_tick` (reads only staged
  actions/delay, never goals) → cannot destabilize the predictor / X=7 / LEAD_STEP. Safe for P4/P5.

## Decision — lean, decisive cycle (not a full review-ideas round; the 3 idea agents cross-verified)
1. **Implement A's design + a ceiling-proxy counter** (B's recommendation folded in):
   - **Shared helper** `apply_world_fresh_idx(env) -> bump_count`: the `idx_next_loc = max(idx, crossed)`
     loop over `world_commit_view()` with the Phase-2 guards (skip `tid<0` / binding-mismatch /
     `crossed<1` / not-in-pool / `crossed>=waypoint_count`), counting how many agent-ticks it
     actually bumped idx. **DRY:** refactor Phase 2's committed `continuous_hard_commit` block
     (`executor_dispatch.cpp:3745-3773`) to call the same helper (keep it gated on
     `continuous_hard_commit`, byte-identical). Phase 3 calls it at the TWO planner swap sites
     (`next_command_micro_planner ~:1346`, `launch_async_step_solve_after_guard ~:3439`), after the
     cache swap, before `fill_robots_from_roll`, gated on the new flag. `EnvTaskRestorer` restores
     originals → planner-view-only mutation.
   - **Ceiling metric:** accumulate the bump count into `World` → drain to `metrics.world`
     (e.g. `fresh_goal_idx_bumps`). This is B's ceiling proxy: if tiny, the effect is provably
     within-noise (no 2nd run needed).
   - **Flag:** `planner.fresh_goals` / `LORR_PLANNER_FRESH_GOALS`, default-off; config post-parse
     dependency `if (fresh_goals) world.observe = true;`. Both flags off → helper not called →
     **byte-identical flagship**.
2. **Review-code (mandatory)** on the diff — especially the DRY refactor's byte-identity for
   Phase 2, the `robot.task_opened = idx>0` side effect of bumping idx (semantically correct: the
   agent HAS opened the task — verify no bad interaction), and the two-site coverage.
3. **A/B (STEP flagship first):**
   - `./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --env-sweep LORR_PLANNER_FRESH_GOALS=0,1 --parallel 2 --threads 16 --steps 10000 --build-jobs 32`
   - regression: `--scenario dense --env-sweep LORR_PLANNER_FRESH_GOALS=0,1 --parallel 16 --threads 1 --steps 10000 --build-jobs 32`
   - **Declared threshold:** KEEP only if a **consistent ≥2%** `numTaskFinished` gain on fulfill
     (2-run if borderline). Read the ceiling metric first: if `fresh_goal_idx_bumps` is tiny →
     within-noise by construction → WALL. Watch `metrics.scheduler.reassign.*` (thrash), world
     sanity, `w_intended_pct` (EXEC_DIAG) if present.
4. **Expected outcome:** near-noise (partial mask). If within-noise → default-off + documented
   (partial-residual masked by MSEPIBTX intra-horizon advance) → **pivot to Phase 4** (predictor
   bugs — the concrete submittable payoff). If out-of-noise → keep + run a SEPARATE LEAD_STEP ×
   fresh-goals sweep (fresh goals may help LEAD_STEP more than STEP).
5. Keep Phase 2 (`continuous_hard_commit`) and `continuous_releases` OFF during the A/B for isolation.
