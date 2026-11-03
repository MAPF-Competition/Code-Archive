# iter1 — Removal / Dedup Hunter (diagnostic metrics)

Lens: REMOVAL / DEDUP. Verified every field in `metrics.*` against `src/motion_metrics.cpp`,
the four sink headers, and the REAL snapshot `logs/out/out_rand-A_00_CONFIG_CONFIG_CONFIG_CONFIG.json`
(3000-tick, 1500-agent rand-A flagship: EPIBTX_LNS/STEP + TOPK_HUNGARIAN_GREEDY + PRIORITY_TPG).
NOTE: the prompt's `logs/analysis/snapshot_rand-A_flagship.json` does NOT exist; used the real
out.json above instead. Values below are from that file.

## Method / threshold
Field is a removal candidate only if BOTH (a) code shows it is a duplicate / derivable / structurally
constant, AND (b) snapshot confirms. "Round on this short run" (e.g. `agents_stuck=0`, `build_timeout=0`,
`refine_churn=0`) is NOT a removal — those are real signals that are zero only because nothing went
wrong here; kept.

---

## Removals / merges (verified)

| json_path | verdict | code evidence | snapshot evidence | conf |
|---|---|---|---|---|
| `metrics.environment.occupied_cells_avg` / `_max` + `series.occupied_cells` | always_constant | `environment_series.hpp:118-122` counts `distinct location>=0` over all agents; every agent always on a distinct cell (no vertex collisions in this model) → == n_agents | avg=1500.0, max=1500, series distinct={1500}; n_agents=1500 | 9 |
| `metrics.environment.agents_waiting_avg` / `_max` + `series.agents_waiting` | derived_redundant | `environment_series.hpp:110-117` partitions every agent into moving XOR waiting → `waiting = n_agents - moving` exactly | series `moving[i]+waiting[i]` distinct sums = {1500} for all 3000 ticks (one is fully derivable) | 9 |
| `metrics.executor.active.agents_stop_avg` / `_max` (+ `priority_tpg.*` mirror, `series.agents_stop`) | derived_redundant | `executor_dispatch.cpp:4697-4702` every command is GO xor non-GO → `agents_stop = n_agents - agents_go` exactly | `go_avg+stop_avg = 1499.11+0.887 = 1500.0 = n`; series `go[i]` and `n[i]` give stop directly | 8 |
| `metrics.executor.active.go_share` (+ mirror) | derived_redundant | `motion_metrics.cpp:683` `go_share = go/(go+stop)` and `go+stop==n` (above) → `go_share = go_avg/n` | go_share=0.99941 = 1499.11/1500 exactly | 8 |
| `metrics.scheduler.active.solve_ms_avg` / `_max` (+ `topk_hungarian_greedy.*`) | duplicate (lossy) of `scheduler.dispatch.solve_ms_*` | both derive from the SAME `solve_ms` measured at `scheduler_dispatch.cpp:333` (the `Scheduler::get()` wrapper). dispatch keeps the double (`metrics.solve_ms_sum += solve_ms`, line 348); active goes through `stat.solve_ms = static_cast<long>(solve_ms)` (line 361) → INT-TRUNCATED. NOT "different layers" (the seed claim is wrong — there is no separate get_impl timing). | active solve_ms_avg=1.268 (truncated) vs dispatch solve_ms_avg=1.958; active max=70 vs dispatch max=70.391 — active is strictly the worse-precision copy | 8 |
| `metrics.*.series.n_agents` (planner/scheduler/executor) + `*.n_agents_max` aggregates | always_constant | team size fixed for a run; sinks just copy `env->num_of_agents` / `proposed_schedule.size()` every tick | all three `n_agents` series distinct={1500}; every `n_agents_max`=1500 | 8 |
| `metrics.scheduler.active.assigned_agents_max` | always_constant (== n_agents on full fleet) | `scheduler_dispatch.cpp:335-340` counts task_id!=-1; with a saturated fleet hits n every run | assigned_max=1500 == n_max=1500 (avg 1498.5 still carries signal — KEEP the avg, drop only max) | 6 |

### MERGE (overlap, not delete)

| json_path | verdict | code evidence | snapshot evidence | conf |
|---|---|---|---|---|
| `metrics.executor.active.headguard_rewrites_*` vs `agents_stop_*` | overlap_merge (conditional dup) | `executor_dispatch.cpp:4689` headguard = guard's GO→STOP rewrites only; `agents_stop` (4701) = ALL non-GO commands. In PRIORITY_TPG/STEP the guard is the only STOP source → equal HERE, but they diverge under backends that emit their own STOPs. Keep BOTH but document; do NOT silently delete either. | headguard_avg=0.8873 == stop_avg=0.8873; headguard_max=6==stop_max=6 (identical on this run) | 7 |
| `metrics.scheduler.dispatch.*` vs `scheduler.active.*` (whole blocks) | overlap_merge | dispatch (`active_scheduler_metrics`, motion_metrics.cpp:746-762) and active (`scheduler_aggregate`) both count `Scheduler::get()` runs; dispatch adds phase breakdown (update/rebuild_dp/solve_phase), active adds dp-common/topk fields. solve_ms/assigned overlap (see above). Consolidate to ONE scheduler timing source (prefer dispatch's double-precision solve_ms) + keep the non-overlapping diagnostic fields. | dispatch calls=1001 vs active calls=1002 (≈same); solve_ms overlaps | 7 |

---

## Structure notes (NOT JSON removals — would break CSV)

- `metrics.<comp>.active.*` is a BYTE-FOR-BYTE duplicate of `metrics.<comp>.<exact_type>.*`
  (verified: planner.active==epibtx_lns, scheduler.active==topk_hungarian_greedy,
  executor.active==priority_tpg, all `==True`). This is INTENTIONAL: CSV columns
  (`scheduler.active.*`) must be stable regardless of which algorithm ran (MOTION_METRIC_FIELDS
  whitelists only `.active.*`, never `.<type>.*`). DO NOT delete `.active` — it is the only thing
  feeding CSV. The `.<type>.*` copy is the JSON-only redundancy; it could in principle be dropped
  from JSON to halve the per-comp block, but it is the human-readable "which algo" label, so net it
  is cheap. Recommendation: KEEP both, but stop double-emitting fields that are themselves derivable
  (apply the per-field removals above to BOTH the `.active` and `.<type>` copy together).
- `throughput.q4_q1_ratio`: on this 3000-tick run = 0.933 (meaningful, slight late-run slowdown).
  The seed's "18 on 200-tick = warmup artifact" risk is real on short runs (q1≈0). Recommend
  annotating/guarding when q1 is tiny rather than removing.

## Explicitly KEPT (looked like removals, are NOT)

- `executor.agents_stuck`, `planner.build_timeout_*`, `scheduler.refine_churn_avg` = 0 here ONLY
  because nothing degraded; they are the primary "things went wrong" signals. KEEP.
- `scheduler.assignments_per_agent` (6.44) vs `tasks_per_agent_avg` (3.69): DIFFERENT — assignments
  counts every real-task transition (incl. churn/preempt), tasks_per_agent counts FINISHED tasks. Not dup.
- `motion.motion_ratio` (0.532) vs `planner.motion_ratio` (0.544), `motion.wait_total_ticks` (794584)
  vs `planner.wait_total` (738523): planned-vs-actual divergence is itself the diagnostic. KEEP.
- `scheduler.active.solve_budget_remaining_us_min`=0: min budget hit zero at least once (a real
  near-timeout signal), avg=997127. KEEP both.
