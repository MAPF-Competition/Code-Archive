# iter1 — Scheduler-channel diagnostic metrics (additions + removals)

Lens: **SCHEDULER-CHANNEL ADDITIONS**. All claims verified against code +
`logs/out/out_rand-A_00_CONFIG_CONFIG_CONFIG_CONFIG.json` (1000-tick rand-A flagship:
EPIBTX_LNS/STEP + TOPK_HUNGARIAN_GREEDY + PRIORITY_TPG). The "200-tick snapshot" named
in the brief does not exist on disk; this is the available flagship run (1002 scheduler
runs, mode_used==1 on 1001 of them).

Pipeline recap (source of truth):
- per-run diag is filled in `scheduler_dispatch.cpp:359-375` from `last_diag_stats()`.
- `SchedulerDiagStats` carrier: `scheduler.hpp:31-41`. TOPK override: `topk_hungarian_greedy_scheduler.hpp:47-53`.
- DpScheduler base diag: `dp_scheduler.hpp:113-120` (only free_*/fixed_taken/solve_budget).
- aggregate fold: `scheduler_series.hpp:94-142`; serialize: `motion_metrics.cpp:603-656` (agg)
  + `:817-853` (series); CSV whitelist: `benchmark.py:317-337`.

The central finding: **TOPK computes a rich `Stats` struct
(`topk_hungarian_greedy_scheduler.hpp:57-74`) every solve, but `last_diag_stats()` only
lifts 3 of its 14 fields** (mode_used, refine_churn, topk_unique_tasks). The Hungarian
real/dummy split, the topk-build vs hungarian time split, refine_passes, and the whole
lookahead/queue family are computed-and-discarded. Same for DpScheduler's `rdp_*`
rebuild-deadline counters (`dp_scheduler.cpp:172-178`) — computed every tick, never surfaced.

---

## Removals (redundant / always-constant on flagship)

| json_path | reason | evidence | conf |
|---|---|---|---|
| `metrics.scheduler.active.*` (whole mirror) | duplicate | `motion_metrics.cpp:654` `metrics["scheduler"]["active"] = sa;` byte-copies the `topk_hungarian_greedy` block. Snapshot: `active.*` == `topk_hungarian_greedy.*` field-for-field. Kept only for stable CSV column names — keep the CSV mirror but it is pure JSON duplication for a human reading out.json. | 10 |
| `metrics.scheduler.active.refine_churn_avg` (and series `refine_churn`) | always_constant | gated by `mode_known_runs>0` (`motion_metrics.cpp:640`), NOT by refine activity. `refine_iters` default 0 (`topk_…hpp:86`) ⇒ `refine()` never called (`topk_…cpp:937`). Snapshot `refine_churn_avg=0.0`, series all 0. Emits a constant-0 column on every flagship run. Re-gate by `refine_churn_sum>0` instead of dropping (it IS diagnostic when refine is ON). | 9 |
| `metrics.scheduler.active.hungarian_share` | non_diagnostic (on flagship; keep for other maps) | snapshot `hungarian_share=1.0`; `mode_used` series = {1:1001, -1:1}. `threshold=2000` (`topk_…hpp:78`) ≫ `free_robots_avg≈95`, so Hungarian fires every real run on rand-A. Constant here; genuinely diagnostic only on maps where N≥threshold flips to greedy. Do NOT remove (map-dependent) — annotate. | 8 |
| `metrics.scheduler.active.solve_budget_remaining_us_min` | non_diagnostic (artifact) | snapshot `=0` but min over real TOPK runs is **76944µs**. The 0 comes solely from tick0 DEFAULT-scheduler run (mode_used=-1, base diag returns 0, `dp_scheduler.hpp` default). I.e. the "tight budget" signal is a tick0/DEFAULT artifact, not starvation. Fix: skip mode_used<0 runs when folding `solve_budget_remaining_us_min` (and free_*/fixed) in `scheduler_series.hpp:123`, OR gate the whole budget block by mode_used>=0. | 9 |
| `metrics.scheduler.dispatch.assigned_agents_avg` | duplicate | `motion_metrics.cpp:752` ≈ `scheduler.active.assigned_agents_avg` (`:624`); both count `proposed_schedule != -1`. dispatch=1500.0 vs active=1498.5 differ only because dispatch counts the tick0 DEFAULT run (all 1500 assigned) into a separate slot. Redundant pair; keep one. | 7 |

Note (NOT a removal): `scheduler.dispatch.{update,rebuild_dp,solve_phase}_ms_avg` vs
`scheduler.active.solve_ms_avg`. Verified they measure different layers:
`dispatch.solve_ms_avg`=1.958 is the `Scheduler::get()` wall (`scheduler_dispatch.cpp:333`)
incl. proposed_schedule scan + RMW; `topk.solve_ms_avg`=1.268 is also wrapper-level but a
different slot; phases sum=1.39. The phase decomposition is the ONLY way to see whether
time went to update vs rebuild_dp vs solve — **keep the phase breakdown**, it is the
load-attribution story.

---

## Additions (each binds to an already-computed counter)

| name | json_path | source file:line | getter status | overhead | is_series | why diagnostic | conf |
|---|---|---|---|---|---|---|---|
| rdp_exit_deadline (rebuild starved) | `scheduler.<type>.rdp_exit_deadline_sum` / series `rdp_exit_deadline` | `dp_scheduler.cpp:174` `stats_.rdp_exit_deadline = exit_deadline...` (computed EVERY rebuild) | NEW getter: add `rdp_exit_deadline` + `rdp_robots_processed` to `SchedulerDiagStats`, fill in `base_diag_stats()` (`dp_scheduler.hpp:113`) from `stats_.rdp_*`. Then fold in `scheduler_series.hpp` + serialize. | OFF=no-op (StatCounter path / LORR_STATS gate). ON O(1) per run. | yes | THE scheduler-starvation signal the brief asks for: >0 means a rebuild_dp worker exited via `now>=rebuild_deadline` before finishing all robots ⇒ dp[r] rows are STALE ⇒ assignments computed on outdated distances = silent quality degradation. Currently invisible. Pair with rdp_robots_processed/free_robots to get "% of fleet whose dp was actually rebuilt this tick". | 9 |
| rdp_robots_processed | `scheduler.<type>.rdp_robots_processed_avg` | `dp_scheduler.cpp:173` | same plumbing as above | O(1) | optional series | denominator for "rebuild coverage" = rdp_robots_processed / free_robots. <1 with rdp_exit_deadline>0 tells you exactly when/how badly the scheduler ran on stale dp. | 8 |
| hungarian real/dummy split | `scheduler.topk_hungarian_greedy.hungarian_assigned_{real,dummy}_avg` | computed `topk_…cpp:614,619,624,628,633` (`topk_.hungarian_assigned_real/dummy++`) | NEW: add 2 longs to `SchedulerDiagStats`, lift in TOPK `last_diag_stats()` (`topk_…hpp:47`) from `topk_.hungarian_assigned_real/dummy`; fold sums in series/agg. | O(1) per run | aggregate (or series) | dummy = robots the Hungarian matcher could NOT pair to a real top-K task (fell through to greedy step-4). Rising dummy share = sparse cost matrix is too sparse (k too small for the task density) ⇒ Hungarian degrades into greedy silently while mode_used still reads "1". This is the hidden-degradation story mode_used cannot tell. | 9 |
| topk_build vs hungarian time split | `scheduler.topk_hungarian_greedy.{topk_build_ms_avg,hungarian_ms_avg}` | `topk_…cpp:573` (`topk_.topk_build_ms`), `:606` (`topk_.hungarian_ms`) | NEW: 2 doubles in `SchedulerDiagStats` (or reuse a small struct), lift in TOPK override; fold as sums→avg. | O(1) | aggregate | splits the existing `solve_phase_ms` (0.40ms) into matrix-build vs JV-solve. When solve_ms spikes (snapshot solve_ms_max=70ms) this says whether the cost was union/topk construction (scales with N·k) or the Hungarian JV inner loop (scales with M'^2). Today solve_phase_ms is a black box. | 8 |
| solve_budget_remaining_us_min (FIXED) | (existing path, corrected) | fold guard at `scheduler_series.hpp:123` | MODIFY existing fold: only update min when `s.mode_used >= 0` (skip DEFAULT tick0). | O(1) | n/a | turns a misleading "0 = tight" artifact into the real worst-case budget headroom (76944µs on flagship). Directly the "did the run hit the deadline / starve" signal — currently broken by the tick0 DEFAULT run. | 9 |
| refine_passes (refine effort) | `scheduler.topk_hungarian_greedy.refine_passes_avg` | `topk_…cpp:865` `topk_.refine_passes++` | NEW long in diag, lift in TOPK override | O(1) | aggregate | when refine_iters>0, passes<refine_iters means refine converged early (no_improvement break, `topk_…cpp:870`) vs aborted on deadline (`:867`). Distinguishes "refine done" from "refine ran out of time". Default-0 today so gate by refine_passes_sum>0. | 7 |
| lookahead pool / claimed / queued | `scheduler.topk_hungarian_greedy.lookahead_{pool,claimed,queued}_avg` | `topk_…cpp:293` (pool), `:908` (claimed), `:320` (queued) | NEW 3 longs in diag, lift in TOPK override; gate emit by sum>0 | O(1) | aggregate | when lookahead_k>0, surfaces how many busy robots were folded into the match (pool), how many actually won a future task (claimed), how many chains pre-claimed (queued). Currently DEBUG-log only (`after_solve_log` `topk_…cpp:75-78`), invisible in metrics. Default-0 ⇒ per-field gate keeps it silent on flagship. | 6 |

### Lower-confidence / speculative (<6)

| name | json_path | source | why | conf |
|---|---|---|---|---|
| stale-dp share derived | `scheduler.<type>.dp_stale_share` = 1 - rdp_robots_processed/free_robots | derived from the two rdp_* adds above | nice single-number "how degraded was scheduling this tick" but it is a pure ratio of the two raw adds — better computed in viewer/CSV from the raw fields than stored. Flag as derived_redundant if raw fields land. | 5 |
| solve_heap pushed/popped/skipped | `scheduler.<type>.solve_heap_*` | `dp_scheduler.cpp:312,319,325` | only populated in GREEDY mode (mode_used=0); on flagship mode is always Hungarian so these stay 0. Diagnostic only on big maps / greedy-fallback. Gate by sum>0. | 5 |

---

## Structure notes

1. **Re-gate constant-0 fields instead of always-emitting.** `refine_churn_avg`,
   `solve_budget_remaining_us_min`, and any new lookahead/refine fields should gate on
   `<their own>_sum > 0` (mirroring the existing `free_tasks_max>0` and `lns_iters_sum>0`
   patterns at `motion_metrics.cpp:628,646`). This keeps the flagship out.json clean while
   the fields light up automatically when the feature is enabled. The current `mode_known_runs>0`
   gate on the refine/hungarian block is too coarse.

2. **Skip DEFAULT (mode_used<0) runs in the diag fold.** tick0 routes through
   `DefaultScheduler` (`scheduler_dispatch.cpp:384`) whose `last_diag_stats()` returns the
   base zeros, polluting min/avg of free_*/budget. Either fold only when `s.mode_used >= 0`
   OR when `s.free_tasks>0 || s.free_robots>0`. Fixes the `solve_budget_remaining_us_min=0`
   artifact at the root.

3. **Collapse the `.active` mirror in out.json (keep CSV).** The mirror exists purely for
   stable CSV column names. Consider emitting `.active` ONLY into the CSV walk, not into
   out.json, to halve the scheduler block a human reads. (Low priority — it is harmless
   duplication, but it is the single biggest noise source in the scheduler JSON.)

4. **rdp_* is the missing "rebuild starvation" dimension** and is the highest-value add:
   it is the only signal that tells you the scheduler silently assigned on stale distances.
   It needs the smallest plumbing (2 longs into base_diag_stats, already computed every tick).

5. **hungarian dummy split is the "silently degraded to greedy" signal** the lens asks for —
   more precise than mode_used (which stays 1 even when the matcher matches nothing real and
   step-4 greedy does all the work).
