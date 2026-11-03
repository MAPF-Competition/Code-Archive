# Scheduler Inventory — code-verified (S-track competitive analysis)

Eval S-track forces `planner=DEFAULT` + `executor=DEFAULT`; **only the scheduler is the variable**.
All claims below are verified against function bodies (not comments/readme). file:line cited.
Source root: `solution/src/scheduler/`. Enum `SchedulerType`: `solution/src/environment/info.hpp:151`.
Defaults (`kDefaults.scheduler`): `solution/src/utils/config.hpp:1279-1429`. Env parse: `solution/src/utils/config.cpp:294-407`.

> **Doc-vs-code drift found (code is truth):** the per-scheduler `.hpp` member-initializers and
> some class doc-comments carry STALE defaults (e.g. LNS hpp says `source_weight=3, swap_fraction=70,
> initial_solver=0, objective=0`; LNS2 hpp says `source_weight=3`). The runtime values are always
> re-read from `get_config().scheduler.*` inside each scheduler's `update()` — so the **config.hpp
> struct values are the real defaults**, listed below. Verified: LNS `update()` reads config at
> `lns_scheduler.cpp:264-273`; LNS2 at `lns2_scheduler.cpp:594-608`.

---

## 0. How a scheduler is invoked (cross-cutting)

- **Entry point:** `src/TaskScheduler.cpp::plan(time_limit, proposed_schedule)` (`TaskScheduler.cpp:51`).
  If `use_straple_scheduler(env)` → `straple::schedule_from_shared_env(clamped_limit, …)`
  (`TaskScheduler.cpp:72-73`) → `bridge::detail::schedule_impl` (`shared_env_bridge.cpp:548`).
  Else → stock `DefaultPlanner::schedule_plan`.
- **Budget given to us:** `clamped_limit = max(0, time_limit/2 - SCHEDULER_TIMELIMIT_TOLERANCE)`
  (`TaskScheduler.cpp:55`), `SCHEDULER_TIMELIMIT_TOLERANCE = 10` (`default_planner/const.h:25`).
  So the scheduler gets ~half of the per-call scheduler time budget.
- **Per-tick / budget-sharing:** the scheduler is its own LoRR call (`TaskScheduler::plan`), separate
  from the planner's `MAPFPlanner::plan`. On S-track it runs **every scheduler-tick**
  (`scheduler_metrics.hpp:11-12`). In `SchedulerMode::DEFAULT` it runs **synchronously in the call**;
  in `BACKGROUND` a worker thread runs it off the critical path (details §A).
- **Fresh instance per call:** `make_scheduler()` builds a brand-new object every call
  (`scheduler_dispatch.cpp:368`), so intra-tick caches (greedy dp, Hungarian) start cold. The ONLY
  cross-tick state is the LNS/LNS2 `static persistent_assignment` (warm-start matching).
- **First-tick skip:** the very first process call returns base schedule like DEFAULT
  (`scheduler_dispatch.cpp:541-543`) to avoid the multi-second HM build blowing the initial-plan
  deadline (would crash executor via `tpg[-1]`).
- **Final safety guard:** every emitted entry is forced to be `-1` or a live task with a remaining
  waypoint (`scheduler_dispatch.cpp:705-727`) — root-cause fix for the BACKGROUND `.at(0) on size 0`
  crash (`Entry::update_goal_locations` does `task_pool[t].locations.at(idx)` → out_of_range on a
  dead/absent id).

### Shared "Greedy-family" contract (all 8 custom schedulers)
Every custom scheduler's `get_impl` does the same skeleton (e.g. `greedy_scheduler.cpp:187-195`):
`prepare_robots_and_task_pool(env,…)` → `update(timestep)` → `rebuild_dp(end_time)` → `solve(end_time)`
→ `get_schedule()`.

- **Cost metric (identical formula in ALL of them):**
  `dist(r,t) = source_weight · hm(robot_node → t.targets[0]) + Σ_{i>0} hm(Position(t.targets[i-1],dir=0) → t.targets[i])`.
  Verified: `greedy_scheduler.cpp:43-60` (`get_dist`) and `update()` `task_metric` accumulation
  `greedy_scheduler.cpp:306-314`. `source_weight` multiplies ONLY the robot→first-waypoint leg;
  inter-waypoint legs are summed unweighted with `dir=0` approximation. HM source = `get_hm()` (the
  shared heuristic matrix; congestion-aware only in `CONGESTION_GREEDY`). Same `get_dist` body
  copy-pasted in greedy/congestion/hungarian/topk/ssp/lns/lns2 (only Topk adds lookahead offset +
  stability bonus; Congestion adds a zone penalty).
- **`update()`** rebuilds `free_robots`/`free_tasks` and the `task_target`/`task_metric` caches.
- **`rebuild_dp(end_time)`** builds, per free robot, a `vector<(dist,task_id)>` over all free tasks,
  sorted ascending; parallelised across `get_config().threads` via a work-stealing atomic index, with
  a deadline check (`greedy_scheduler.cpp:117-181`). Stale rows (smallest `timestep_updated`) go first.
- **`solve()`** baseline = **edge-first min-heap**: push each robot's best `(dist,r,idx)`, pop global
  min, assign if task still free else advance that robot's pointer (`greedy_scheduler.cpp:386-414`).
  This is global-greedy (best pair across ALL robots), not agent-by-agent. Then a tail **fallback**
  hands any leftover free task to any still-unassigned robot (`greedy_scheduler.cpp:423-436`).
- **Reassignment policy (built into the family):** in `update()`, a task with `agent_assigned != none`
  but `is_taken == false` is freed and offered to `solve()` (`greedy_scheduler.cpp:261-273`). Whether
  a not-yet-opened owned task is `is_taken` is decided upstream in `prepare_robots_and_task_pool`
  per the runtime `enable_reassign` flag (§B).

---

## 1. Per-scheduler inventory

### `DEFAULT` (enum 0) — baseline, OUTSIDE our tree
- **Dispatch:** `make_scheduler(DEFAULT)` → in-tree `DefaultScheduler` (`scheduler_dispatch.cpp:378`),
  which simply copies `env->curr_task_schedule` and drops ids no longer in `task_pool`
  (`scheduler_dispatch.cpp:342-363`). BUT on the eval S-track, `use_straple_scheduler` returns false
  for `type==DEFAULT` (`shared_env_bridge.cpp:610`), so the **stock** `DefaultPlanner::schedule_plan`
  (`default_planner/scheduler.cpp`) runs instead — agent-first greedy over a hash-ordered pool.
- This is the competitor baseline / what we must beat.

### `GREEDY` (enum 1) — weak baseline
- **Dispatch:** `make_scheduler(GREEDY)` → `straple::GreedyScheduler` (`scheduler_dispatch.cpp:370`).
- **Algorithm:** exactly the shared contract above; edge-first heap, no gating, no Hungarian.
- **Cost:** shared formula. **Param:** `source_weight` (env `LORR_GREEDY_SOURCE_WEIGHT`), **default 1**
  (`config.hpp:1328`).
- **Scalability:** O(N·M) dp build + O((N+heap)·logN) solve; safe at N=10000 (pure heap). 
- **Status:** reference point, not submitted.

### `MULTI_GREEDY` (enum 2) — queue lookahead
- **Dispatch:** `MultiTaskGreedyScheduler` (`scheduler_dispatch.cpp:371`).
- **Algorithm:** round-by-round greedy. Each round, active robots (queue length == round) get one more
  task from `tail_node[r]` (node after executing their queued tasks). dp[r] recomputed from updated
  `tail_node` each round>0 (`multi_task_greedy_scheduler.cpp:340-422`). `get_schedule()` returns only
  the **head** of each queue (`…:454-462`); the tail is pure lookahead.
- **Cost:** shared formula but measured from `tail_node[r]` (`…:92-101`).
- **Params (defaults):** `queue_depth=1`, `source_weight=5` (`config.hpp:1340-1341`; env
  `LORR_MULTI_GREEDY_QUEUE_DEPTH`/`_SOURCE_WEIGHT`). At `qd=1` ≈ "GREEDY with sw=5" but via a safer
  codepath (note config comment: qd=1 sw=5 is NOT identical to GREEDY sw=5 on maze-B — 133% vs 44%).
- **Scalability:** **no threshold-gate** → at N=10000 with qd≥2 risks budget overrun. Keep qd=1 on iron.
- **Status:** not submitted; hypothesised win on warehouse dock-zones / fulfill.

### `CONGESTION_GREEDY` (enum 3) — zone penalties
- **Dispatch:** `CongestionGreedyScheduler` (`scheduler_dispatch.cpp:372`).
- **Algorithm:** GREEDY + congestion. Map split into a coarse `zone_size×zone_size` grid; `zone_load[z]`
  incremented along the rasterised path of every assigned/taken task (`stamp_path`,
  `congestion_greedy_scheduler.cpp:189-206`). Candidate effective cost = base dist +
  `congestion_weight · Σ zone_load[z over path]` (`get_dist` `…:178-186`, penalty `…:151-175`). Solve
  heap uses **lazy revalidation**: if a popped entry's penalty changed (zone_load grew since push), it
  is re-pushed with the fresh cost (`…:496-528`).
- **Cost:** congestion-aware (the only scheduler that is). dp[r] stores penalty-free dist; penalty
  applied dynamically in solve.
- **Params (defaults):** `source_weight=1`, `congestion_weight=4`, `zone_size=16`
  (`config.hpp:1344-1346`; envs `LORR_CONGESTION_GREEDY_{SOURCE_WEIGHT,WEIGHT,ZONE_SIZE}`; weight=0 ≡
  GREEDY).
- **Scalability:** **no gate**; path rasterisation per candidate adds cost; risk at N=10000.
- **Status:** not submitted; potential on long crossing corridors (orz/fulfill).

### `HUNGARIAN_GREEDY` (enum 4) — exact min-sum on full matrix
- **Dispatch:** `HungarianGreedyScheduler` (`scheduler_dispatch.cpp:373`).
- **Algorithm:** in `solve()`, if `free_robots < threshold` → `solve_hungarian` builds a **full N×max(N,M)
  dense cost matrix** (dummy cols = `kDummyCost=2^40` when M<N) and runs rectangular
  **Jonker–Volgenant min-sum** assignment (`hungarian_min_sum`, `hungarian_greedy_scheduler.cpp:321-386`).
  Else → `solve_greedy_heap` (the shared edge-first heap). Tail fallback after either
  (`…:526-565`). Optional `stability_bonus` subtracts from `cost(r, prev_task[r])` to discourage churn
  (`…:425-440`) — but JV here has **no anytime cutoff** (unlike TOPK).
- **Cost:** shared formula.
- **Params (defaults):** `source_weight=1`, `threshold=300`, `stability_bonus=0` (`config.hpp:1357-1359`;
  envs `LORR_HUNGARIAN_GREEDY_{SOURCE_WEIGHT,THRESHOLD,STABILITY_BONUS}`).
- **Scalability:** JV is O(N²·M) → only runs for N<300; iron/fulfill (N≥300) fall to heap, so the only
  effect there is `sw`. Full matrix is O(N·M) memory.
- **Status:** submission #13. Strong on closed/small-N (maze/room) via exact min-sum.

### `TOPK_HUNGARIAN_GREEDY` (enum 5) — ★ FLAGSHIP (`kDefaults.scheduler.type`)
- **Dispatch:** `TopkHungarianGreedyScheduler` (`scheduler_dispatch.cpp:374`). `kDefaults.scheduler.type`
  = this (`config.hpp:1308`).
- **Algorithm (`solve_topk_hungarian`, `topk_hungarian_greedy_scheduler.cpp:561-680`):**
  1. For each free robot take its **top-K** tasks from the already-sorted `dp[r]`; union them into
     `col_to_task` → sparse columns M′ = |union| (`…:573-592`).
  2. Build **N×max(N,M′)** cost matrix; pairs outside top-K = `kDummyCost`; real pairs = their dist
     (`…:607-616`).
  3. Solve **JV min-sum** with an **anytime cutoff** — breaks on a row boundary when deadline hit
     (checked every 8 rows), already-assigned rows stay valid (`hungarian_min_sum` `…:489-558`,
     toggle `LORR_SCHED_ANYTIME_HUNGARIAN`, default ON).
  4. Apply real assignments; rows that got dummy or stale → **greedy heap fallback** over `dp[r]`
     (`…:633-679`).
  If `free_robots ≥ threshold` → pure `solve_greedy_heap` (`…:744-750`).
- **Lookahead machinery (DEFAULT OFF):** `build_lookahead_pool` can pull the top-K soonest-to-finish
  busy robots into the matching, measured from their task endpoint with a remaining-path offset
  (`…:147-217`); queue-mode (`lookahead_queue_depth≥2`) preclaims task chains
  (`preclaim_queue_chains` `…:220-251`). All gated by `lookahead_k`/`lookahead_pct` — both **0 by
  default**, so this is a no-op. Lookahead robots never take a fallback task and are restored to their
  current task at the end (`…:757-776`).
- **Cost:** shared formula + (when lookahead on) `lookahead_offset_weight·remaining`; + optional
  `stability_bonus` subtracted from the robot's own current task (`get_dist` `…:100-128`).
- **Params (defaults):** `source_weight=5`, `threshold=2000`, `k=100`, `lookahead_k=0`,
  `lookahead_pct=0`, `lookahead_base=0`, `lookahead_queue_depth=1`, `lookahead_offset_weight=1`,
  `stability_bonus=0` (`config.hpp:1370-1378`; envs `LORR_TOPK_HUNGARIAN_{SOURCE_WEIGHT,THRESHOLD,K,…}`).
- **Scalability:** sparse matrix is N×M′ (M′ ≤ N·K but deduped); JV is anytime-bounded. **At N≥2000
  (iron/fulfill-A/B) it falls to the pure greedy heap** — so on those maps the win comes from `sw=5`,
  not from Hungarian.
- **Status:** **FLAGSHIP**, submission #14 (S-track best total, +11.2% vs GREEDY, +9.1% vs HUNGARIAN).
  Wins open medium-N (rand-A/C, room-A); known degradation on maze-A (~-35%, small abs).

### `SSP_GREEDY` (enum 6) — min-cost-flow
- **Dispatch:** `SspGreedyScheduler` (`scheduler_dispatch.cpp:375`).
- **Algorithm (`solve_ssp`, `ssp_greedy_scheduler.cpp:292-432`):** bipartite min-cost-flow on
  `source→robots→tasks→sink`. source→robot and task→sink edges cap1 cost0; robot→task edges only for
  **top-K** tasks, cost=dist, cap1 (`…:333-345`). **Successive Shortest Path** with Dijkstra +
  Johnson potentials, augmenting **1 unit per iteration** until no augmenting path or deadline
  (`…:353-409`). Assignments read off saturated forward edges (`…:413-429`). If `free_robots ≥
  threshold` → greedy heap (`…:480-486`).
- **Cost:** shared formula (edge cost).
- **Params (defaults):** `source_weight=1`, `threshold=2000`, `k=20` (`config.hpp:1381-1383`; envs
  `LORR_SSP_GREEDY_{SOURCE_WEIGHT,THRESHOLD,K}`).
- **Scalability:** SSP augments 1 unit/iter → up to N Dijkstra runs; gated to N<2000. Same optimum
  class as TOPK_HUNGARIAN but slower; low info-value.
- **Status:** not submitted.

### `LNS` (enum 7) — anytime improver, persistent warm-start
- **Dispatch:** `LnsScheduler` (`scheduler_dispatch.cpp:376`).
- **Algorithm (`solve`, `lns_scheduler.cpp:1184-1252`):**
  1. **warm_start** from `static persistent_assignment` (task_id→robot_id from last tick); keeps a
     pair only if both robot and task still free (`…:369-403`).
  2. **initial fill** — Hungarian (JV) if `initial_solver==1 && N<initial_hungarian_threshold`, else
     greedy heap (`…:1201-1208`, `initial_fill_hungarian` `…:1331-1377`).
  3. **LNS loop** — each pass takes the **top-K worst (dist) assigned pairs**; for each tries best
     **replacement** (vs all unassigned) and best **2-opt swap** (vs all other assigned), applies if
     objective delta < 0; loops to local optimum or deadline (`lns_loop` `…:461-622`). `swap_fraction`
     is reused as **K-worst-per-pass**.
  4. Optional **destroy+repair** (random K pairs → Hungarian re-match, accept if total improves),
     **off by default** (`destroy_max_iters=0`).
  - **Parallel island mode** when `threads>1` (`lns_loop_parallel` `…:643-1051`): per-thread local
    copies, shuffled top-K, push/pull a shared best via mutex+version.
  5. Saves new matching back into `persistent_assignment` (`…:1238-1243`).
- **Objective (`objective_kind`):** 0=SUM, 1=SUM_SQ, 2=P95_SUM (sum of top-5% by dist, attacks the
  tail). Deltas O(1) per move (`obj_delta_swap/repl` `…:1382-1418`); P95 threshold fixed per pass.
- **Cost:** shared formula.
- **Params (real defaults from config.hpp:1394-1400):** `source_weight=1`, `max_iters=100000`,
  `swap_fraction=10`, `initial_solver=1` (HUNGARIAN), `initial_hungarian_threshold=300`,
  `objective_kind=2` (P95_SUM), `destroy_max_iters=0`. (hpp member-inits say 3/70/0/0 — **stale**.)
- **Scalability:** initial fill gated at N<300 for Hungarian; LNS loop is anytime so degrades
  gracefully at N=10000 (fewer passes). Persistent map is **never reset** between independent runs in
  a process (no `reset_persistent_state` caller exists) — restart is heuristically detected via
  `timestep < persistent_last_timestep` (`…:283-287`).
- **Status:** submission #15/#16. Note: LNS persistent matching is NOT planner warm-start (it solves a
  static assignment), so it does not violate the no-warm-start rule.

### `LNS2` (enum 8) — multi-mode + extended objective
- **Dispatch:** `Lns2Scheduler` (`scheduler_dispatch.cpp:377`).
- **Algorithm (`solve`, `lns2_scheduler.cpp:1447-1558`):** two modes.
  - **SINGLE** = mirror of LnsScheduler: warm_start_single → initial fill (Hungarian if
    `initial_solver==1 && N<threshold`, else greedy) → `lns_loop_single` (swap+replacement) → fallback
    → persist (`…:1455-1502`).
  - **MULTI** = distributes **all** free tasks into per-robot queues `queue[r]` (variable length):
    warm_start_multi → `initial_fill_multi` (heap-greedy, lazy rebuild from `tail_node`) →
    `lns_loop_multi` (insertion + cross-swap moves) → fallback (`…:1503-1554`). `get_schedule()`
    returns the queue **head** (`…:1563-1573`) — needs a queue-aware planner we don't have, so MULTI
    is a lab feature.
- **Objective (`Lns2Objective`, `lns2_scheduler.hpp:67-79`):** SUM, SUM_SQ, P95_SUM,
  SUM_COMPLETION_TIMES, MAKESPAN, **SOFT_MAKESPAN** (Σ_r L_r², smooth makespan approx with O(1) delta).
- **Cost:** shared formula (`get_dist_from` `…:151-157`).
- **Params (real defaults from config.hpp:1410-1417):** `source_weight=1`, `max_iters=100000`,
  `swap_fraction=20`, `initial_solver=1`, `initial_hungarian_threshold=300`, `objective_kind=5`
  (SOFT_MAKESPAN), `mode=0` (SINGLE), `destroy_max_iters=0`. (hpp says sw=3 — **stale**.) Envs
  `LORR_LNS2_*`, mode `LORR_LNS2_MODE`.
- **Scalability:** **no threshold-gate to a pure heap for large N** (only the inner `initial_solver`
  Hungarian is gated). At N=10000 the LNS loop is anytime but the full per-pass scans are heavier than
  the gated families → budget risk. Same persistent-state (never reset).
- **Status:** not submitted; `SINGLE + SOFT_MAKESPAN` ≈ `LNS P95_SUM`.

---

## 2. Comparison table (verified)

| Scheduler | enum | Solve core | Threshold→heap gate | Cost | Persistent | Default params | Submission |
|---|---|---|---|---|---|---|---|
| DEFAULT | 0 | stock agent-first greedy (out of tree) | — | — | — | — | baseline |
| GREEDY | 1 | edge-first global heap | — | shared | — | sw=1 | weak baseline |
| MULTI_GREEDY | 2 | round-by-round heap (queue head) | **none** | shared from tail | — | qd=1, sw=5 | no |
| CONGESTION_GREEDY | 3 | heap + lazy zone penalty | **none** | shared + zone_load | — | sw=1, cw=4, zone=16 | no |
| HUNGARIAN_GREEDY | 4 | full N×M JV min-sum (no anytime) | N≥300 | shared | — | sw=1, thr=300, stab=0 | #13 |
| **TOPK_HUNGARIAN_GREEDY** | 5 | sparse top-K JV (anytime)+heap tail | N≥2000 | shared (+lookahead off) | — | **sw=5, thr=2000, k=100** | **#14 ★flagship** |
| SSP_GREEDY | 6 | min-cost-flow (SSP/Dijkstra+pot.) | N≥2000 | shared | — | sw=1, thr=2000, k=20 | no |
| LNS | 7 | warm+initial+LNS(swap/repl)+opt DR | N≥300 (initial only) | shared | yes | sw=1, mi=1e5, sf=10, init=HUN, obj=P95_SUM | #15/#16 |
| LNS2 | 8 | SINGLE(=LNS) / MULTI(queues, insert/swap) | **none** | shared | yes | sw=1, sf=20, init=HUN, obj=SOFT_MAKESPAN, SINGLE | no |

Gating hole (real, code-confirmed): `MULTI_GREEDY`, `CONGESTION_GREEDY`, `LNS2` have **no
large-N fallback to a plain heap** → budget risk on iron/fulfill (N≈10000). The 4 gated families
(HUNGARIAN/TOPK/SSP/LNS) drop to a heap at their threshold.

---

## 3. Cross-cutting machinery

### A. `SchedulerMode` (`info.hpp:266`; default `BACKGROUND`, `config.hpp:1314`)
Only two values: `DEFAULT` and `BACKGROUND`. Selected via `LORR_SCHEDULER_MODE`.
- **DEFAULT (synchronous):** `schedule_impl` spends ~half the budget on `sync_hm_targets` then runs the
  scheduler inline; **selective write-back** writes only entries that differ from the input
  `curr_task_schedule` (so it can't resurrect a task the main thread just finished)
  (`scheduler_dispatch.cpp:661-685`).
- **BACKGROUND (flagship default):** a singleton `AsyncScheduler` worker thread continuously
  re-solves on a **full snapshot copy** of `SharedEnvironment`, **not sharing the planner's budget**
  (budget = `background_time_limit_ms`, default 1000; 0 ⇒ ~1h) (`scheduler_dispatch.cpp:404-509`).
  `submit()` coalesces: it copies a new snapshot only when the worker is idle (`…:411-435`).
  - The top level publishes the snapshot and **applies the worker's last finished schedule against
    the LIVE env**, in two passes (`…:547-658`):
    - **pass 1** pins each agent's current task that must NOT move: opened tasks (`idx_next_loc>0`)
      always, and (if reassign OFF) ALL current tasks; plus the **about-to-open guard** (§B).
    - **pass 2 (delta):** only where the worker consciously changed an agent
      (`latest_out[i] != latest_in[i]`) does it apply `latest_out`; otherwise it keeps the live
      current (no stale churn). Every applied entry must be a live, free task.
  - Until the worker has its first result, BACKGROUND falls through to the synchronous seed path
    (`…:661`). BACKGROUND requires Precomputed (read-only) HM/graph to be race-safe — true on
    warehouse/simple/tunel/dense.
  - Config comment claims BACKGROUND gives dense +17% / fulfill-B +28% / fulfill-A +63%
    (`config.hpp:1311-1312`) — the enabler for reassign without budget-blowup.

### B. Reassignment — `LORR_SCHEDULER_REASSIGN` (default **true**, `config.hpp:1424`)
Decided in `prepare_robots_and_task_pool` (`scheduler_dispatch.cpp:201-288`) and mirrored in
`build_straple_task_pool` (`…:127-161`):
- An owned task (`agent_assigned != -1`) with `idx_next_loc == 0` is **reassignable** (`is_taken=false`)
  iff the owner is far from the first waypoint: **Manhattan(owner, wp0) > 2**. Within Manhattan ≤ 2 it
  is pinned (`is_taken=true`) to avoid a race where the owner opens it between compute and validate
  (`…:251-270`). Threshold 2 is benchmark-tuned (≤1 too narrow → race, ≥3 too wide).
- With reassign **OFF**, every owned task is hard-pinned to its owner (historical behaviour;
  reassignment effectively disabled).
- **`reassign_cap`** (default **3000**, `config.hpp:1428`): if more than `cap` tasks are reassignable,
  the ones whose owners are **closest** to their waypoint (least benefit) are pinned back, keeping only
  the `cap` farthest reassignable (`…:278-287`). Purpose: cap `rebuild_dp` work on huge maps —
  uncapped reassign on fulfill-A (~10k agents) caused −80% throughput collapse.
- **`bg_reassign_guard`** (default **6**, `config.hpp:1425`): BACKGROUND-only about-to-open guard
  (used in apply pass 1, `…:617-629`). A task whose owner is within Manhattan ≤ guard of its first
  waypoint (by LIVE positions) is force-kept (not moved), suppressing "task opened by other" lag
  errors from the stale snapshot.

### C. Metrics
`SchedulerDispatchMetrics` (`scheduler_metrics.hpp:16`) accumulates per `SchedulerType` in
`Scheduler::get()` (`scheduler_dispatch.cpp:319-336`): `calls`, `solve_ms_sum`, `solve_ms_max`,
`assigned_agents_sum`. Surfaced as `scheduler.dispatch.*` CSV columns. Unlike planner metrics (0 in
flagship STEP), scheduler metrics are populated every scheduler-tick on S-track.

---

## 4. S-track takeaways (for competitive analysis)
- The variable is the **assignment quality + reassign churn-control + budget placement**, since
  planner/executor are fixed DEFAULT.
- Flagship config = **TOPK_HUNGARIAN_GREEDY, sw=5, k=100, threshold=2000, mode=BACKGROUND,
  reassign ON, reassign_cap=3000, bg_reassign_guard=6**. BACKGROUND moves the solve off the critical
  path so the (default) planner keeps its full budget while reassignment stays cheap.
- At eval scale, large maps (iron, fulfill-A/B; N≥2000) **fall to the greedy heap** inside the gated
  schedulers — the Hungarian/SSP/LNS machinery is medium-N only; there only `source_weight` and the
  reassign/BACKGROUND machinery move the needle.
- Genuinely congestion-aware option = `CONGESTION_GREEDY` (only one using `zone_load`), but it lacks a
  large-N gate.
