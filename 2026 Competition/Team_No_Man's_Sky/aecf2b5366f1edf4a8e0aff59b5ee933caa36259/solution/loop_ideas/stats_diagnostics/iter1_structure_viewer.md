# iter1 — STRUCTURE / VIEWER / CSV HYGIENE lens

Snapshot used: `logs/out/out_rand-A_00_CONFIG_CONFIG_CONFIG_CONFIG.json` (rand-A flagship,
makespan=3000, numTaskFinished=5539, EPIBTX_LNS/STEP + TOPK_HUNGARIAN_GREEDY + PRIORITY_TPG).
Every claim below re-verified against code + this snapshot.

Headline decisions:
1. `.active` JSON mirror is NOT necessary as JSON; benchmark.py can resolve the active type
   namespace from a stable field and drop ~52 duplicate scalars from out.json (no CSV change).
2. `metrics_viewer.html` should be KEPT (not deleted) — it has a real unique capability
   (top-level `predict*` / `*Times` arrays viewer.html cannot show). Instead, mirror the
   predict arrays into `metrics.planner.series.*` so the primary viewer.html gains them too.
3. Several CSV whitelist entries are config-conditional (mt_*, lns_*) — KEEP (multi-config),
   but trim the always-constant ones (`environment.occupied_cells_*`, `*.n_agents_max` dups).

---

## (1) Is the `.active` JSON mirror necessary? — NO (as JSON). Quantify.

Verified facts (snapshot + code):
- `planner.active` == `planner.epibtx_lns`, `scheduler.active` == `scheduler.topk_hungarian_greedy`,
  `executor.active` == `executor.priority_tpg` — byte-for-byte (json.dumps sort_keys equal).
- The mirror is written explicitly: `metrics["planner"]["active"] = ep;` (motion_metrics.cpp:599),
  `...["scheduler"]["active"] = sa;` (:654), `...["executor"]["active"] = ex;` (:696).
- CSV columns reference the mirror by dot-path: `planner.active.*` (benchmark.py:266-294),
  `scheduler.active.*` (:317-337), `executor.active.*` (:354-367). `_walk` (benchmark.py:2161)
  flattens dot-paths, so the column name is literally `planner.active.solve_ms_avg`.
- Duplication size: 23 (planner) + 16 (scheduler) + 13 (executor) = **52 scalar fields** mirrored,
  out of **145 total scalar metrics** in the tree → **~36% of the metrics-tree scalars are pure
  byte-for-byte duplication** (plus, in the future, `planner.series` etc. are NOT mirrored, only
  the aggregate). On a 3000-tick run the series arrays dwarf this in bytes, but the scalar
  duplication is what bloats the *human-readable* part of out.json and doubles the dot-path count.

Why the mirror exists: CSV column names must be STABLE regardless of which algorithm ran
(`planner.active.solve_ms_avg` works whether epibtx_lns or pibt ran). The C++ writer doesn't know
what benchmark.py wants, so it duplicates under a fixed `active` key.

Proposal (config-runtime, no compile flag): drop the JSON `["active"] = ...` writes in C++; have
benchmark.py find the active type name and rewrite `planner.active.*` → `planner.<type>.*` at
read time. The active type is recoverable from a STABLE field WITHOUT the mirror:
- Cleanest: emit one tiny string field per component, e.g. `metrics.planner.active_type =
  "epibtx_lns"`, `metrics.scheduler.active_type`, `metrics.executor.active_type` (the lowercase
  ns string already computed at motion_metrics.cpp:537-540 / :614-617 / :671-674 — just store it
  instead of duplicating the whole block). benchmark.py: read `<comp>.active_type`, then map the
  whitelist's `<comp>.active.<field>` → `cpp_metrics["<comp>.<active_type>.<field>"]`.
- This removes 52 duplicate scalars, adds 3 strings. CSV output is byte-identical.

Confidence 8/10. The only subtlety: `_walk` currently skips non-numeric values
(benchmark.py:2166 gates on `isinstance(v,(int,float))`), so a string `active_type` is silently
ignored by the flattener and won't pollute columns — but benchmark.py needs a small explicit read
of that string before the whitelist loop. Low risk, ~10 lines. RECOMMEND but flag as a coordinated
C++/python change (both must land together or CSV columns go empty).

---

## (2) Delete metrics_viewer.html and fold into viewer.html? — NO. Keep, but close the gap.

`metrics_viewer.html` (278 lines) `collectArrays` (metrics_viewer.html:87-117) recurses the ENTIRE
json and picks up EVERY numeric array ≥2 long, including TOP-LEVEL arrays that live OUTSIDE
`metrics.*.series`:
- `predictPosMiss`/`predictNodeMiss`/`predictOriMiss`/`predictManhattanAvg`/`predictManhattanMax`/
  `predictWorstAgent`/`predictCompared`/`predictAgentsTotal` (each len 1000 on snapshot, X-axis =
  `predictSystemTimestep`, step 3, last 2997).
- `plannerTimes`/`schedulerTimes`/`executorTimes` (raw per-tick wall-time arrays).
- `stepPlanner[]` array-of-objects transpose (metrics_viewer.html:102-114).

`viewer.html`'s `collectMetricSeries` (viewer.html:758) ONLY reads `metrics.<comp>.series.<key>`
(viewer.html:765 `node.series`). It CANNOT show any of the above. So deleting metrics_viewer.html
WOULD LOSE: predict-miss curves, raw *Times arrays, and stepPlanner per-boundary fields — none of
which are in any `metrics.*.series`.

Better plan than "fold all of collectArrays into viewer.html" (which would also pull noise like
`tasks`/`events`/`start` arrays — collectArrays is deliberately greedy and only safe in the
dedicated chart tool): **mirror the genuinely-useful per-tick arrays INTO `metrics.planner.series`
so BOTH viewers get them, synced to ticks** (see additions table). Then metrics_viewer.html stays
as the "show me literally every array" power tool, and viewer.html (the movement-synced one) gains
predict-miss without becoming a junk-array dumper.

Doc-drift note: `metrics_viewer.md:99-121` already says viewer.html shows `metrics.*.series`
synced to playback — correct. But the doc nowhere states that predict*/*Times are
metrics_viewer-ONLY; a reader assumes viewer.html shows them too. Fix doc.

Confidence 9/10 on "keep metrics_viewer". Confidence 7/10 that mirroring predict into a series is
the right fold (alternative: teach viewer.html's collectMetricSeries to also scan top-level
`predict*` with `predictSystemTimestep` as X — but that's viewer.html-specific JS and predict
arrays aren't gated by LORR_STATS, so they'd show even in submission builds where the metrics
panel is hidden; mirroring into a LORR_STATS series keeps the gate consistent).

---

## (3) CSV whitelist hygiene

Always-constant / always-empty on flagship — verdicts:

| Field(s) | Snapshot value | Verdict |
|---|---|---|
| `environment.occupied_cells_avg` / `_max` | both 1500 == n_agents (distinct agent locations; series flat == 1500) | REMOVE — constant, non-diagnostic (occupied==n_agents whenever all agents on map & no vertex collision; true for every non-degenerate run). |
| `scheduler.active.n_agents_max` / `executor.active.n_agents_max` | 1500 | REMOVE from CSV (dup of `teamSize` / `agents num` column already present at benchmark.py:404). Keep one if any, but two more copies of n_agents is noise. |
| `planner.active.mt_*` (3 cols) | absent on flagship (epibtx_lns); only PEPIBTX_LNS2 emits | KEEP — multi-config (per-field gate `agg.mt_iterations_sum>0` at motion_metrics.cpp:590; column just blank on flagship). |
| `scheduler.active.lns_iters_avg`/`lns_accepted_avg` | absent on flagship (topk); only LNS/LNS2 | KEEP — multi-config (gate `agg.lns_iters_sum>0` :646). |
| `planner.dispatch.*` (5 cols) | absent on flagship (STEP mode → pm.calls==0, block skipped :725) | KEEP — populated in PlannerMode::DEFAULT bench configs. |
| `planner.active.build_timeout_share` | 0.0 (flagship pure-deadline, no per-build timeout) | KEEP — diagnostic when >0 (solver hitting deadline); not always-const across maps. |
| `scheduler.active.refine_churn_avg` | 0.0 on snapshot | KEEP — TOPK churn is map-dependent (>0 under contention). |

Net: REMOVE 4 CSV columns (`environment.occupied_cells_avg`, `environment.occupied_cells_max`,
`scheduler.active.n_agents_max`, `executor.active.n_agents_max`). Keep all config-conditional ones
(the whole point of the per-field gate is multi-config reuse).

---

## (4) Naming / consistency / doc drift

- **headguard_rewrites vs agents_stop coincidence (NOT a true dup).** On flagship STEP+priority_tpg
  `agents_stop == headguard_rewrites` every tick (snapshot: diff=0/3000) AND
  `agents_stop_avg == headguard_rewrites_avg` (0.887). Code: `agents_stop` counts
  `agent_command[i] != GO` AFTER guard (executor_dispatch.cpp:4701); `headguard_rewrites` is the
  guard's GO→STOP rewrite count (:4689). They coincide ONLY because in STEP the planner horizon
  has every agent GO, so the guard is the sole STOP source. Under non-STEP executors (planner
  emits native WAIT) `agents_stop` would exceed `headguard_rewrites`. → KEEP BOTH, but the
  divergence is itself the diagnostic (guard-pressure vs total-stop). Add a note; do NOT merge.
- **scheduler.dispatch vs scheduler.active solve_ms overlap.** dispatch.solve_ms_avg=1.958 (bridge
  wrapper) vs active.solve_ms_avg=1.268 (get_impl). dispatch breakdown
  update(0.145)+rebuild_dp(0.846)+solve_phase(0.401)=1.392 ≈ active 1.268, the ~0.69ms gap is the
  bridge overhead outside get_impl. → KEEP both (different layers, the gap is diagnostic), but
  RENAME for clarity: `scheduler.dispatch.solve_ms_*` measures the whole `get()` wrapper while
  `scheduler.active.solve_ms_*` is just `get_impl` — doc should say "wrapper vs impl" explicitly.
- **scheduler.dispatch.assigned_agents_avg=1500 vs scheduler.active.assigned_agents_avg=1498.5** —
  dispatch counts at a layer where all agents are assigned; active is the real per-run assigned
  count. dispatch.assigned_agents is effectively n_agents → REMOVE `scheduler.dispatch.assigned_agents_avg`
  from CSV (constant == teamSize; the meaningful one is active). Confidence 7/10 (verify it's
  truly always n_agents across maps; on this snapshot it's exactly 1500.0).
- **Doc drift `metrics_viewer.md`:** (a) line 99-121 implies viewer.html shows the same curves —
  true for `metrics.*.series` but NOT for predict*/*Times (those are metrics_viewer-only); state
  it. (b) line 47/52 lists `agents_stuck` "soft-deadlock ≥100 ticks" — matches code
  (`kStuckTicksThreshold=100`, executor_dispatch.cpp:4684), OK. (c) Throughput off-by-one note
  (line 54) matches the current `== li->second` code (motion_metrics.cpp:480), OK. (d) The doc
  must be updated if `.active` JSON mirror is dropped (line 48/50/52 describe it as a JSON block).

---

## (5) Cleanest final metrics.* tree shape

Goal: one type-namespaced block per component (no JSON `active` dup), a stable `active_type`
string for CSV resolution, dynamic story in `.series`, aggregate in `.<type>`.

```
metrics
├─ motion.{motion_ratio, rotation_overhead, dead_tick_fraction, util_std,
│          stuck_agent_pct_500t, congestion_share_of_wait, wait_total_ticks,
│          forward_total, rotate_total}          # actual-execution aggregate
├─ planner
│   ├─ active_type = "epibtx_lns"                # NEW string; replaces .active dup
│   ├─ motion_ratio / wait_share / f_reject_rate / forward_total / wait_total   # planned vs actual
│   ├─ <type>.{calls, solve_ms_*, op_*, recursion_*, lns_*, build_*, push_chain_*,
│   │          phase_*, agents_wait_final_share, mt_* (PEPIBTX_LNS2)}
│   ├─ dispatch.{calls, solve_ms_*, horizon_cells_avg, empty_share}   # DEFAULT mode only
│   └─ series.{tick, recursion, chain_depth, lns_sweeps, planned_forward, planned_wait,
│              n_agents, solve_ms, build_rejected, build_timeout, op_considered,
│              op_accepted, agents_wait_final, phase_solve_loop_us,
│              predict_pos_miss, predict_node_miss, predict_manhattan_avg}  # NEW predict curves
├─ scheduler
│   ├─ active_type = "topk_hungarian_greedy"
│   ├─ {idle_agent_share, assignments_per_agent, reassignment_rate, zero_task_pct,
│   │   tasks_per_agent_avg/std, avg_service_ticks, unfinished_task_pct}   # from-events aggregate
│   ├─ <type>.{calls, solve_ms_*, assigned_agents_*, free_*, fixed_taken_avg,
│   │          solve_budget_remaining_us_*, hungarian_share, refine_churn_avg,
│   │          topk_unique_tasks_avg, lns_* (LNS/LNS2)}   # drop n_agents_max (dup teamSize)
│   ├─ dispatch.{calls, solve_ms_* (wrapper), update_ms_avg, rebuild_dp_ms_avg,
│   │            solve_phase_ms_avg}   # drop assigned_agents_avg (== teamSize)
│   └─ series.{tick, solve_ms, assigned_agents, n_agents, mode_used, refine_churn,
│              free_tasks, solve_budget_remaining_us}
├─ executor
│   ├─ active_type = "priority_tpg"
│   ├─ avg_ms / max_ms                            # universal wall-time (from executorTimes)
│   ├─ <type>.{calls, agents_go_*, agents_stop_*, go_share, headguard_rewrites_*,
│   │          agents_in_delay_*, agents_stuck_*}   # drop n_agents_max (dup)
│   └─ series.{tick, agents_go, agents_stop, n_agents, headguard_rewrites,
│              agents_in_delay, agents_stuck}
├─ environment
│   ├─ {agents_moving_avg/max, agents_waiting_avg/max}   # DROP occupied_cells_* (== n_agents const)
│   └─ series.{tick, agents_moving, agents_waiting}       # DROP occupied_cells (flat == n_agents)
└─ throughput.{finished, q4_q1_ratio, window_ticks,
               series.{tick, finished, cumulative}}
```

Changes vs current: (a) `.active` block → `active_type` string ×3 (−52 scalar dups, +3 strings);
(b) drop `environment.occupied_cells_*` + its series (always == n_agents); (c) drop
`scheduler.active.n_agents_max` / `executor.active.n_agents_max` / `scheduler.dispatch.assigned_agents_avg`
from CSV (dups of teamSize); (d) add predict-miss curves to `planner.series`; (e) rename clarity in
doc for dispatch (wrapper) vs active (impl) solve_ms. Behavior unchanged (all under LORR_STATS,
no behavior-affecting counters touched).
