# Scheduler track — idea draft (idea campaign 2026-07-02)

Track: **Scheduler** (task assignment, BACKGROUND thread, reassign).
Date: 2026-07-02. Frame: combined flagship (planner PEPIBTX_LNS / EPIBT-family, scheduler
TOPK_HUNGARIAN_GREEDY mode=BACKGROUND + reassign(cap=3000, guard=6), executor policy, GG ENABLE),
metric = numTaskFinished, 10000 ticks, real pDelay.

Files actually read this session (code = source of truth):
- `solution/src/scheduler/scheduler_dispatch.cpp` (full: build_straple_task_pool,
  prepare_robots_and_task_pool, AsyncScheduler, schedule_impl delta-apply, safety guard)
- `solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp` + `.hpp` (full)
- `solution/src/scheduler/dp_scheduler.cpp` + `.hpp`, `solution/src/scheduler/dp_reuse.hpp`
- `solution/src/scheduler/scheduler.hpp` (Request/Result), `solution/src/scheduler/greedy/multi_task_greedy_scheduler.cpp`
- `solution/src/scheduler/lns/lns_scheduler.cpp` (head: objective, persistent state)
- `solution/src/utils/config.hpp` (TopkHungarianGreedyConfig 1257-1380, SchedulerConfig 1416-1512,
  defaults 2445-2637), `solution/src/environment/task.hpp`, `solution/src/environment/heuristic_matrix.hpp` (head + kInvalidDist)
- `solution/src/bridge/bridge_state_convert.cpp` (planning_state), `inc/SharedEnv.h`, `src/TaskScheduler.cpp` (grep)
- `solution/src/planner/epibtx/epibtx.cpp:728-860` (recompute_order_and_power, priority_field/heat_priority multipliers)

History checked (to avoid repeats): `solution/readme/scheduler/results.md`,
`solution/readme/scheduler/baselines.md`, `loop_ideas/scheduler_dhm/`, `loop_ideas/scheduler_regret/`,
`loop_ideas/scheduler_throughput_2026-06-19/` (iter0-9: DHM λ reject, refine no-win, sw within-noise,
guard_random=3 adopted-then-reverted-to-default-off, persist-dp dead), `loop_ideas/scheduler_strack/`
(S-track inventory + warehouse gap), `solution/readme/scheduler/strack_improvement_ideas.md` (headers),
`loop_ideas/campaign_2026-07/22_strack_log.md` (5 fresh S-track knobs exist in main, UNVERIFIED,
being tested only in the S-track frame planner=DEFAULT).

Key ground truths used: BACKGROUND+reassign is the dominant scheduler lever (+10..+57%);
assignment *quality* on fulfill is NOT a lever (regret neutral, refine no-win, capped rebuild always
loses); scheduler compute is NOT budget-bound on fulfill (solve ~14-190 ms << 1000 ms worker budget);
dense Σ8 is 83% rand-volume; lookahead inside BG is harmful; per-tick reservation dead.
Baselines for A/B: dense Σ8 ≈ 52.3k (p64t1), fulfill-A ≈ 20.5k / fulfill-B ≈ 30.5k (p4t16, scheduling-14 run).

---

## Sub-theme A — BACKGROUND delta-apply loop: staleness control at the apply boundary

The worker computes on a snapshot that is one-to-several windows old; `schedule_impl`
(scheduler_dispatch.cpp:707-848) re-derives a valid schedule from the stale result. History tuned
*inside-the-matcher* knobs (stability_bonus, guard values); the **apply boundary itself** has
never been instrumented or gated beyond the Manhattan guard. That is where staleness damage
actually materializes.

### SCHEDULER-01. Gate worker deltas on input-match (kill staleness flip-flops)
- **Hypothesis**: a measurable share of applied worker deltas are computed against an ownership
  state that no longer holds (`latest_in[agent] != live curr_task_schedule[agent]`); skipping those
  deltas removes pure-staleness re-targeting and raises throughput on high-churn maps.
- **Mechanism**: in pass 2 of the delta-apply (scheduler_dispatch.cpp:812-845), `desired = w_out`
  is taken whenever `w_out != w_in` (:816-819) — with **no check that the worker's input assumption
  `w_in` still equals the live `env->curr_task_schedule[agent]`**. Add a default-off flag
  `scheduler.bg_delta_input_match` (env `LORR_SCHEDULER_BG_DELTA_INPUT_MATCH`, config.hpp
  SchedulerConfig block :1416-1512): when on, apply the delta only if
  `live_cur == w_in`; otherwise keep the live current (the else-branch logic :824-829). Add a
  counter (applied vs skipped-stale deltas) to SchedulerInfo (scheduler_series.hpp) first, so the
  A/B is explainable.
- **Expected effect**: dense rand (fast windows, worker one round behind) + fulfill (large fleets,
  1s worker rounds): fewer planner-visible goal flips → EPIBT horizon not wasted on retargeting.
  Magnitude ~0.5-1.5% dense if stale-delta share is >5%; near-zero if share is small (telemetry
  will tell before the full bench).
- **Effort**: S. **Risk**: on fulfill most reassign deltas legitimately change ownership
  (w_in was freed by reassign in the *snapshot* while live still holds the old owner) — a naive
  gate could suppress exactly the useful reassignments; must exempt deltas whose live current
  agent is the same agent the worker reassigned *from* (or gate only `real→real` changes, not
  `-1→real` grants). Might be neutral if delta-apply churn is already small.
- **Verify plan**: 1) telemetry-only run (flag off) to log stale-delta share on dense + fulfill-A;
  2) A/B `--env-sweep LORR_SCHEDULER_BG_DELTA_INPUT_MATCH=0,1`, dense group p64t1 and
  fulfill-A/B p4t16, 10k ticks, CONFIG flagship; compare finished vs baseline, plus
  scheduler-error counts.

### SCHEDULER-02. Live-cost re-validation margin for reassign deltas
- **Hypothesis**: some worker reassignments are no longer beneficial by the time they are applied
  (both agents moved for several ticks); re-checking the HM cost against LIVE positions at apply
  time and dropping non-improving deltas converts staleness churn into kept progress.
- **Mechanism**: pass 2 (scheduler_dispatch.cpp:812-845) has the live env in hand. For a delta
  that *moves a task between owners* (live current of some agent == desired of another), compute
  live `get_hm().get(node(new_agent), wp0)` vs `get_hm().get(node(old_owner), wp0)` (HM is
  process-global, read-only on Precomputed maps — same access pattern the guard already uses with
  Manhattan at :798-806). Apply the delta only if `new_cost + margin < old_cost`. Flag
  `scheduler.bg_delta_improve_margin` (env `LORR_SCHEDULER_BG_DELTA_IMPROVE_MARGIN`, 0 = off,
  value = margin in HM units). `-1→real` grants (assignments to task-less agents) are never gated.
- **Expected effect**: fulfill-A/B where the snapshot is oldest and hauls longest: each avoided
  bad swap saves a planner re-route. Small but same-sign with guard=6's win (guard removed errors;
  this removes silent cost-negative swaps). ~0.3-1% fulfill.
- **Effort**: M (careful pairing of old-owner/new-owner within the rebuilt schedule). **Risk**:
  min-SUM optimality of the worker is global — pairwise live check can veto moves that are part of
  a beneficial chain (A→B's task, B→C's task); veto only strictly-worse moves (margin ≥ 0) to keep
  chains mostly intact. Two extra HM lookups per delta — negligible.
- **Verify plan**: A/B `LORR_SCHEDULER_BG_DELTA_IMPROVE_MARGIN=0,0,4,16` (repeat 0 for within-run
  noise), fulfill-A/B p4t16 + dense p64t1, 10k; also compare `task opened/finished` sched errors.

### SCHEDULER-03. Fallback-to-current on pass-2 claim collision (micro-fix)
- **Hypothesis**: agents whose desired task loses the `claimed` race are currently left with `-1`
  even when their own live task was valid — a transient goal-less window that costs planner
  progress; restoring the current task instead removes it.
- **Mechanism**: scheduler_dispatch.cpp:842-845 — `if (acceptable && claimed.insert(desired).second)`
  sets `rebuilt`, otherwise the agent stays `-1` for this window (the safety guard :901-923 then
  passes `-1` through). Collisions happen when a stale `w_out` targets a task pinned in pass 1 or
  already claimed by a smaller agent index. Fix: on collision, retry with the agent's live
  `cur` (if live, unopened-or-owned, unclaimed) before giving up. Flag
  `scheduler.bg_delta_collision_keep` default-off, though this is arguably a plain bugfix
  (could ship default-on after a clean A/B).
- **Expected effect**: all maps in BACKGROUND mode; magnitude proportional to collision frequency
  (unknown — add a counter). Likely small (0-0.5%) but strictly-safe direction: a valid goal
  instead of no goal.
- **Effort**: S. **Risk**: near-zero mechanically (the retry re-uses existing validity checks);
  if collisions are rare, the A/B will be flat — then keep as robustness.
- **Verify plan**: counter first (collisions per window on dense + fulfill-A); if >0.1% of agents
  per window, A/B flag=0,1 on dense p64t1 + fulfill-A p4t16, 10k.

### SCHEDULER-04. Wall-aware (HM) proximity gates: about-to-open guard + reassign eligibility + cap ranking
- **Hypothesis**: Manhattan is the wrong metric on maps with walls — the about-to-open guard pins
  tasks whose owner is 6 Manhattan away but 25+ HM away (over-pinning kills useful reassigns on
  warehouse/maze), and the reassign cap keeps "farthest by Manhattan" instead of "farthest by real
  travel"; switching these three sites to HM distance makes the guard fire only when opening is
  actually imminent.
- **Mechanism**: three Manhattan sites, one semantic: (a) about-to-open guard in the delta-apply
  (scheduler_dispatch.cpp:795-807, `manh <= reassign_guard`); (b) reassign eligibility
  `Manhattan <= 2 → taken` in build_straple_task_pool (:152-158) and prepare_robots_and_task_pool
  (:262-269); (c) reassign_cap ranking `sort by Manhattan ascending, pin closest` (:279-291).
  HM lookup is already used per-agent in this file family; the live agent orientation is in
  `env->curr_states[i]` → node via `get_graph().get_node(Position(loc+1, dir))` (pattern
  from topk_hungarian_greedy_scheduler.cpp:118-131). New flags
  `LORR_SCHEDULER_GUARD_METRIC=0|1` (0=Manhattan, 1=HM) + HM thresholds
  `LORR_SCHEDULER_BG_REASSIGN_GUARD_HM=<d>` (guard=6 Manhattan ≈ 9-15 HM incl. turns; sweep).
  Keep iron on Manhattan (HM there is ALT lower-bound, heuristic_matrix.hpp:36-44 — close enough,
  but gate defensively).
- **Expected effect**: fulfill + maze/room (wall-heavy): unpins blocked-by-shelf tasks that were
  wrongly considered "about to open" → more useful reassignments without new errors (opening truly
  requires traversing HM distance, not crow-fly). ~0.5-1.5% fulfill; rand mostly unchanged
  (few walls → Manhattan ≈ HM).
- **Effort**: S-M. **Risk**: HM includes turn costs → threshold needs a sweep, wrong threshold
  reproduces iter8's error explosion (guard too *low* in effective terms). ALT-mode HM on iron
  underestimates → keep global Manhattan fallback there.
- **Verify plan**: sweep `LORR_SCHEDULER_BG_REASSIGN_GUARD_HM=0,8,12,18` (0=off/Manhattan) on
  fulfill-A/B p4t16 + dense p64t1, 10k; track sched-errors (must not exceed baseline ~200 on
  fulfill-A) and finished.

### SCHEDULER-05. Closed-loop guard controller (self-tuning instead of map-type gate)
- **Hypothesis**: the optimal about-to-open guard is load-dependent, not map-type-dependent
  (iter6-9: dense wants 3, fulfill wants ≥6); a feedback controller driven by an observable
  rejected-proposal rate can hold each map at its own optimum without `*_RANDOM_ONLY` gating.
- **Mechanism**: our code never sees the LoRR validator verdicts directly, but a cheap proxy
  exists inside schedule_impl: keep a static `prev_proposed` snapshot; at the next call, an agent
  whose previous proposal `P != -1` is still a live unopened task yet `curr_task_schedule[agent]`
  reverted to something else ⇒ proposal was rejected/refused. Maintain an EMA of this rate; every
  K windows adjust an internal guard within [3, 12]: rate above `hi` → guard+1, below `lo` for K
  windows → guard−1. Flag `scheduler.bg_guard_adaptive` (env `LORR_SCHEDULER_BG_GUARD_ADAPTIVE`,
  default off; keeps bg_reassign_guard=6 as the starting point). Code sits next to the guard
  selection at scheduler_dispatch.cpp:757-761.
- **Expected effect**: recovers the parked guard=3 rand win (+0.8-0.9% Σrand4, iter9 — sub-noise
  single-run but monotone in iter6) *and* holds guard high on fulfill automatically; net ~+0.5-1%
  dense with zero fulfill downside — and removes one map-gate from the config surface.
- **Effort**: M. **Risk**: the proxy conflates rejection with legitimate main-thread supersession
  (finished tasks) — must exclude agents whose task left the pool; controller oscillation if EMA
  window too short. If the guard=3 rand effect was pure noise, the controller converges to 6 and
  the A/B is flat (harmless).
- **Verify plan**: A/B `LORR_SCHEDULER_BG_GUARD_ADAPTIVE=0,1` on dense p64t1 (two runs, report
  spread) + fulfill-A/B p4t16, 10k; log the guard trajectory per map (expect ~3 on rand, ~6-9 on
  fulfill); compare against static `LORR_SCHEDULER_BG_REASSIGN_GUARD_RANDOM=3` as the reference arm.

### SCHEDULER-06. Freshest-pending snapshot overwrite in AsyncScheduler::submit
- **Hypothesis**: when worker rounds are slower than submit cadence, the worker starts on the
  OLDEST queued snapshot (pending is written once per round and then frozen); always overwriting
  the pending snapshot with the newest env cuts effective staleness by up to one full worker round.
- **Mechanism**: AsyncScheduler::submit (scheduler_dispatch.cpp:492-526) copies the env only when
  `!has_pending_` (:507-521); while a pending snapshot sits un-taken, newer submits are dropped —
  so the snapshot the worker eventually grabs is the *first* submit of the round, not the last.
  Change under flag `scheduler.bg_freshest_snapshot` (env `LORR_SCHEDULER_BG_FRESHEST_SNAPSHOT`):
  overwrite `pending_snapshot_` (and `pending_heatmap_` when active) on every submit. Refresh
  `refresh_signal_` semantics stay as-is.
- **Expected effect**: only matters where round time ≥ 2 windows — fulfill-A (solve_ms_avg ~190
  under load) and any budget-bound scheduler (LNS full_budget). Small: ~0-0.5% fulfill; dense
  unchanged (solve 30-50 ms ≪ window).
- **Effort**: S. **Risk**: extra full-env copies on the main thread (each ~ms on big maps) —
  costs planner budget; pair with SCHEDULER-15 (slim snapshot) to make copies cheap, or gate on
  `busy_` duration. Neutral if worker is never the slow party.
- **Verify plan**: A/B flag=0,1 on fulfill-A/B p4t16, 10k; watch `scheduler.dispatch.solve_ms`
  and snapshot-age telemetry (add `system_timestep` delta of applied result to SchedulerInfo).

---

## Sub-theme B — Reassign policy (what gets freed, how much, in which order)

### SCHEDULER-07. Re-sweep reassign_cap upward on fulfill (stale tuning suspicion)
- **Hypothesis**: cap=3000 was chosen when worker rebuild_dp blew the 1s budget under
  oversubscribed measurement (p2×t16 on ~16 cores); under the current 96-core protocol the
  scheduler runs at 14-190 ms/call — the cap now binds far below the real budget ceiling, and a
  higher cap converts directly into more of the proven +57% reassign win on fulfill.
- **Mechanism**: pure env sweep of the existing `scheduler.reassign_cap`
  (config.hpp:1462-1470, default 3000 at :2630; pin-closest logic
  scheduler_dispatch.cpp:279-291). No code change. Optionally add a companion telemetry field:
  worker round time + share of windows where `rdp_exit_deadline > 0` (already in
  DpStatsCommon, dp_scheduler.hpp:39) to verify headroom claims from data.
- **Expected effect**: fulfill-A/B (+0.5-2% if the marginal 3000→6000 reassignables still carry
  gain; the OFF→ON table shows the mechanism is far from saturated at small caps). dense untouched
  (≤1500 agents, cap never binds).
- **Effort**: S (sweep-only). **Risk**: more reassignables → `n ≥ threshold` → still greedy path
  (no matcher regression possible), but rebuild_dp grows linearly with freed robots — watch
  `rdp_exit_deadline`; churn may rise (guard untouched). If flat, confirms cap is not binding and
  closes the axis.
- **Verify plan**: `--env-sweep LORR_SCHEDULER_REASSIGN_CAP=3000,5000,8000,0` (0=uncapped as the
  bound), fulfill-A/B p4t16, 10k, CONFIG flagship; acceptance = finished outside ~1-3% 1-run noise
  and no error blow-up; two runs for the winner.

### SCHEDULER-08. Rotating/stratified reassign window (spread reassign attention)
- **Hypothesis**: pinning always the closest and freeing always the farthest 3000
  (scheduler_dispatch.cpp:282-291) locks reassign attention on the same stable far-set window
  after window, while mid-distance misassignments are never reconsidered; rotating the freed
  subset across windows covers the whole distance distribution and finds wins the static rule
  misses.
- **Mechanism**: after the ascending-Manhattan sort (:283), instead of freeing the tail
  `[size-cap, size)`, free a deterministic rotating slice: offset = `(window_counter * cap/2) %
  (size - cap)` → free `[offset, offset+cap)` ∪ always-include the top ~cap/4 farthest (keep the
  worst-assigned always eligible). Flag `scheduler.reassign_cap_rotate`
  (env `LORR_SCHEDULER_REASSIGN_CAP_ROTATE`, 0=off).
- **Expected effect**: fulfill only (cap binds only there). Speculative: +0-1%; the causal story
  is coverage — with 10k agents and cap 3000, 70% of reassignable-by-policy tasks are permanently
  pinned by the cap today.
- **Effort**: S. **Risk**: freeing mid-distance owners yields smaller per-swap gains by
  construction (they are closer to their waypoints) → could be pure churn; the always-keep-farthest
  stratum hedges this. Neutral outcome likely; cheap to falsify.
- **Verify plan**: A/B rotate=0,1 at cap=3000 on fulfill-A/B p4t16, 10k, plus one arm rotate=1
  cap=5000 (interaction with SCHEDULER-07).

### SCHEDULER-09. Split matcher: Hungarian for truly-free robots, greedy for reassign-freed
- **Hypothesis**: reassign-freed robots flood `free_robots` past threshold=2000 on fulfill, so the
  *truly-free* minority (~tens of robots that actually need a fresh task) silently loses the
  Hungarian matcher exactly on the biggest maps; matching them optimally first (tiny n → cheap
  Hungarian) recovers matcher quality where it is cheap, keeping greedy for the reassign bulk.
- **Mechanism**: solve() gate at topk_hungarian_greedy_scheduler.cpp:1101-1107 switches on total
  `free_robots.size()`. Split under flag `scheduler.topk_hungarian_greedy.split_matcher`
  (env `LORR_TOPK_HUNGARIAN_SPLIT_MATCHER`): partition free_robots into `truly_free`
  (`robot_prev_task[r] == kNoTask`, snapshot taken in update() :367-370) and `reassign_freed`
  (rest). If `truly_free.size() < threshold`, run solve_topk_hungarian on the truly-free subset
  first (dp rows already built), then solve_greedy_heap for the rest over remaining tasks.
- **Expected effect**: fulfill-A/B: honest expectation is SMALL (+0-0.5%) — scheduling-14 showed
  assignment quality is not the fulfill lever because reassign self-corrects; the differential
  here is that *newly-free* agents currently get first-come greedy picks that reassign then has to
  fix over several windows. Also removes a regime discontinuity (mode flip 1↔0 between windows).
- **Effort**: M. **Risk**: high probability of within-noise per the regret precedent; interaction
  with lookahead/queue paths must keep byte-identical when flag off. Cost matrix stays small
  (n=|truly_free|).
- **Verify plan**: A/B flag=0,1 on fulfill-A/B p4t16 + dense p64t1 (dense should be byte-similar —
  n<threshold already), 10k; check `mode_used`/`hungarian_assigned_real` telemetry to confirm the
  Hungarian actually fires on fulfill windows.

---

## Sub-theme C — Cost shaping, task mix, distance profile (beyond matcher quality)

### SCHEDULER-10. Agent-occupancy zone field with threshold gate (reactive load balancing)
- **Hypothesis**: penalizing candidate tasks whose first waypoint lies in a zone currently
  *crowded with robots* (live occupancy, not endpoint bookkeeping) prevents piling assignments
  into already-jammed regions; per arXiv 2502.07332 the win appears only above an occupancy
  threshold, so a gated penalty beats the linear endpoint-load field.
- **Mechanism**: extend the fresh endpoint-load field (build_sched_cong_field,
  topk_hungarian_greedy_scheduler.cpp:488-516; penalty in get_dist :104-106): add a second
  per-zone counter filled from live robot cells (`robots[r].node → pos`, robots available in
  update() :352-434), normalize by passable cells per zone (precompute once from `get_map()` —
  preprocess is free), and apply penalty **only when occupancy ratio > α**
  (`penalty = w · max(0, ratio − α)`). Flags `LORR_TOPK_HUNGARIAN_AGENT_CONG_{WEIGHT,ALPHA,ZONE}`
  default-off. Works in both Hungarian and greedy branches (same get_dist), unlike greedy_zone
  which is greedy-only.
- **Expected effect**: fulfill (dense aisles, 10k agents — the paper's regime) +0.5-2%; rand-C
  (highest-density rand) possibly +; low-density maps no-op via the α gate. Causal story: the
  scheduler is the only component choosing *where* demand lands; the planner can only dissolve
  what it is given.
- **Effort**: M. **Risk**: double-counting with GG/heatmap effects on the planner side; sign flips
  if penalty pushes tasks so far that travel loss > congestion gain (α gate + small w hedge);
  endpoint-load field (untested) may already capture most of this — bench against it, not only
  against baseline.
- **Verify plan**: sweep `AGENT_CONG_WEIGHT={0,2,8} × ALPHA={0.15,0.3}` on fulfill-A/B p4t16 +
  rand-only dense p64t1, 10k; include one arm of the existing `SCHED_CONG_WEIGHT=2` to compare
  signals; two runs for any winner.

### SCHEDULER-11. Assignment deferral: max-cost gate instead of garbage fallback (contrarian)
- **Hypothesis**: assigning a robot to a very expensive task now (long empty haul, or the
  arbitrary hash-ordered fallback pick) is worse for 10k-tick throughput than leaving it
  unassigned for a few windows until task churn reveals a nearby task — the option value of
  waiting is positive when the pool refreshes continuously (reveal keeps pool at 1.5N).
- **Mechanism**: two sites in TOPK solve(): (a) final fallback loop
  (topk_hungarian_greedy_scheduler.cpp:1121-1141) hands leftover robots *arbitrary* tasks in
  unordered_map hash order (distance ignored entirely); (b) greedy heap tail assigns pairs at any
  cost. Add `scheduler.topk_hungarian_greedy.assign_max_cost` (env
  `LORR_TOPK_HUNGARIAN_ASSIGN_MAX_COST`, 0=off, units = get_dist cost): in both sites skip pairs
  with `get_dist(r,t) > max_cost` and leave the robot at `-1` (planner parks it; flagship planner
  handles task-less agents — same path active_fraction relies on, config.hpp:1496-1502).
  Report `deferred_count` in stats.
- **Expected effect**: fulfill (continuous reveal, longest hauls): converts worst-percentile
  assignments into short waits; distance-profile shaping without touching the matcher. +0.5-1.5%
  if the assignment cost distribution has a heavy tail; measurable change in avg task distance
  telemetry even if finished is flat.
- **Effort**: M (threshold needs map-scale normalization — express as multiple of map diagonal HM
  or of the window's median assignment cost). **Risk**: contrarian — every finished task counts,
  and a parked robot yields zero; if reveal churn is too slow the deferral just idles robots
  (fulfill-B budget 900 ms, short windows — safer). Interaction with reassign: deferred robots are
  scooped next window anyway, capping the loss at one window.
- **Verify plan**: sweep max_cost = {off, 3×, 5× median-assignment-cost} on fulfill-A/B p4t16 and
  rand dense p64t1, 10k; track deferred_count/window and finished; abort the axis if deferral>2%
  of assignments with flat finished.

### SCHEDULER-12. Reachability filter: never assign cross-component (bos) pairs
- **Hypothesis**: on disconnected maps (bos = 28 components) robots are currently assigned tasks
  whose first waypoint is unreachable — HM returns kInvalidDist=65535 which is weighted into a
  large-but-finite cost (5·65535+metric), sorted last but still assignable by the greedy-heap tail
  and by the distance-blind fallback (:1121-1141); each such assignment permanently wastes a robot
  and pins a real task; filtering unreachable pairs recovers those robots.
- **Mechanism**: HeuristicMatrix::kInvalidDist = uint16 max (heuristic_matrix.hpp:104); get_dist
  (topk_hungarian_greedy_scheduler.cpp:91-115) and build_task_caches chain
  (dp_scheduler.cpp:188-208) never sentinel-check it. Add: in `get_dist`, if the raw
  `dyn_or_hm(...)` segment == kInvalidDist → return UINT32_MAX sentinel; skip sentinel pairs in
  solve_greedy_heap add-path (:883-906), Hungarian step-3/4 apply (:741-797), fallback loops
  (:1121-1141, dp_scheduler.cpp:338-353); robots with no reachable candidate get `-1`. Same check
  for task_metric chains (unreachable inner segment ⇒ task impossible ⇒ exclude task). Flag
  `LORR_SCHEDULER_REACHABILITY_FILTER` default-off (no-op on connected maps by construction).
- **Expected effect**: bos only (all standard maps are connected → byte-identical): isolated-
  component agents stop claiming mainland tasks (each claim blocks a real task every window), and
  mainland robots never chase isolate tasks. Small absolute (dozens of tasks over 10k ticks) but
  strictly positive, plus removes a whole failure mode for future disconnected eval maps.
- **Effort**: S. **Risk**: minimal; must keep ALT-mode HM (iron) semantics intact — ALT never
  returns kInvalidDist for reachable pairs (it is a lower bound), gate the filter off on
  IRON_HARVEST defensively like recompute_congestion does (:177-179).
- **Verify plan**: bos scenario A/B flag=0,1 (p4t16 per large-map convention), 10k; assert zero
  diff on rand-C/fulfill-A smoke (connected maps). Also count filtered pairs (expect >0 only on bos).

### SCHEDULER-13. Bench the fresh cost-shaping knobs under the COMBINED flagship (not just S-track)
- **Hypothesis**: the 2026-07-02 S-track package (endpoint-load `SCHED_CONG_WEIGHT`, within-solve
  `GREEDY_ZONE_WEIGHT`, `TASK_METRIC_MIN_DIRS`) also moves the combined flagship — the S-track
  campaign (task 22) tests them only with planner=DEFAULT, and congestion-shaping interacts
  differently with EPIBT's re-planning (which absorbs retargeting) than with stock PIBT.
- **Mechanism**: no new code — the knobs exist and are default-off (config.hpp:2563-2570; field
  build topk_hungarian_greedy_scheduler.cpp:488-516, stamp/reprice :801-906, min-dirs branch
  :451-456). This idea is the *combined-frame* experiment matrix the current campaign will not
  produce. min_dirs is a metric-accuracy fix (removes dir=0 chain bias for multi-waypoint fulfill
  tasks) and should be benched separately from the congestion knobs to avoid confounds.
- **Expected effect**: fulfill (multi-stop tasks + aisles): min_dirs ±0.5% (bias fix, sign
  uncertain); sched_cong/greedy_zone +0-1.5% (their whole premise is warehouse congestion).
  dense: greedy_zone inert in Hungarian windows; sched_cong may help rand-C.
- **Effort**: S (sweep-only). **Risk**: task-22 may find S-track values that do NOT transfer
  (different planner absorbs churn differently — the BG+reassign story already proved
  frame-dependence both ways); pure benching may find all-flat, which still closes the axis for
  the combined frame.
- **Verify plan**: three separate sweeps (no combos first), CONFIG flagship, 10k:
  `TASK_METRIC_MIN_DIRS=0,1` fulfill-A/B p4t16; `SCHED_CONG_WEIGHT=0,1,4` fulfill-A/B +
  dense p64t1; `GREEDY_ZONE_WEIGHT=0,2,8` fulfill-A/B (greedy branch active there).

### SCHEDULER-14. Fleet-throttle (active_fraction) RANDOM-gated on the combined flagship
- **Hypothesis**: on saturated rand maps a small parked fraction (5-15%) reduces congestion more
  than it loses hands (Pikachu/WPPL "disabling agents"), and the dense-rand plateau (83% of dense
  volume, uniform_power finding shows congestion-lock pathology) is the right habitat; the
  existing global `active_fraction` knob has never been benched anywhere.
- **Mechanism**: knob exists: `scheduler.active_fraction` (config.hpp:1496-1502, default 1.0),
  enforced via `assign_budget` in TOPK solve() (topk_hungarian_greedy_scheduler.cpp:1080-1090,
  checks in all three assign paths :741/:863/:1123). Add the sanctioned map gate:
  `LORR_SCHEDULER_ACTIVE_FRACTION_RANDOM_ONLY` (pattern of dhm_random_only, :181-183) so
  fulfill/iron are untouched. One detail to verify in-code first: which robots end up parked —
  assign_budget cuts *new* assignments after the cheapest ones are made, so the parked set is the
  most-expensive tail (the desired semantics: park agents far from any task).
- **Expected effect**: rand-A/C/D (highest density): +0-2% if congestion-bound; the uniform_power
  RANDOM_ONLY win (+4.86%) proves rand responds to fleet-level pressure relief. Fulfill untouched
  by the gate.
- **Effort**: S (gate + sweep). **Risk**: parked agents still occupy cells (they are obstacles the
  planner must route around — parking ≠ removal); EPIBT may already de-prioritize task-less agents
  making the throttle redundant; known-negative interaction risk with reassign (throttle competes
  with reassign for the "who is idle" budget).
- **Verify plan**: sweep `LORR_SCHEDULER_ACTIVE_FRACTION=1.0,0.95,0.9,0.8` with RANDOM gate on,
  dense p64t1, 10k, two runs for any winner; confirm fulfill byte-similarity with gate on.

---

## Sub-theme D — Pipeline and perf on the critical path (planner budget is the scarce resource)

### SCHEDULER-15. Slim scheduler snapshot: stop copying map/goal_locations/staged_actions every submit
- **Hypothesis**: `pending_snapshot_ = env` (scheduler_dispatch.cpp:508) copies the ENTIRE
  SharedEnvironment on the main/planner thread every window — including `map` (a full R×C int
  vector: MBs on orz/iron), `goal_locations`, `staged_actions`, and a 30k-node `task_pool`
  unordered_map (≈30k allocations on fulfill-A) — while the scheduler family only reads
  `num_of_agents/cols/rows/curr_states/system_states/task_pool/curr_task_schedule/
  system_timestep` (verified: prepare_robots_and_task_pool :205-292, planning_state
  bridge_state_convert.cpp:82-98, clamp uses map.size() only); replacing the full copy with a
  purpose-built snapshot returns real milliseconds of planner budget per window on large maps.
- **Mechanism**: introduce `SchedulerSnapshot` (the 8 fields above; task_pool copied into a
  flat `std::vector<straple-side task rows>` with reused capacity — persistent member of
  AsyncScheduler, so steady-state copies are allocation-free). Worker-side
  prepare_robots_and_task_pool gets an overload taking the snapshot. `sync_hm_targets(&snapshot,…)`
  is a no-op on Precomputed maps (comment :604) — for Lazy-HM maps (orz) pass target list
  explicitly. Flag `LORR_SCHEDULER_SLIM_SNAPSHOT` default-off; old path kept.
- **Expected effect**: orz (map vector alone is huge; serial p1×t16 makes main-thread ms precious)
  and fulfill-A/B (task_pool alloc storm): est. 3-15 ms/window returned to the planner. Throughput
  via planner budget: +0-1% fulfill, possibly more on orz. Even if finished is flat, this reduces
  submit-under-mutex time (less worker starvation).
- **Effort**: M. **Risk**: prepare/rebuild code touches env fields I did not enumerate (grep all
  `env->` uses in the scheduler family first); divergence between the two paths is a
  correctness hazard — keep A/B byte-comparison on dense as the acceptance gate.
- **Verify plan**: byte-similarity A/B flag=0,1 on dense p64t1 (finished within noise, sched
  metrics equal-ish), then fulfill-A/B p4t16 + orz p1×t16 (serial, RAM rule), 10k; compare
  finished + planner solve_ms/window.

### SCHEDULER-16. Partial-sort dp rows: exact top-K prefix, lazy tail
- **Hypothesis**: `rebuild_dp_row_default` fully sorts all M free tasks per robot
  (O(M log M), dp_scheduler.cpp:107-116) while consumers need only an ordered prefix (Hungarian
  takes top-k=100, topk:687-701; the greedy heap rarely advances deep — `solve_task_skipped`
  tells how deep); `nth_element` top-P + sort-prefix cuts the dominant rebuild_dp phase (78 ms of
  216 ms on fulfill-A) several-fold with IDENTICAL assignment results when P covers consumption.
- **Mechanism**: in rebuild_dp_row_default: `nth_element(row, row+P, row.end())` +
  `sort(row, row+P)` with P = max(k_topk·2, 256); store `sorted_prefix[r] = P`; on heap
  advance past the prefix (rare), lazily extend (nth_element next chunk). Flag
  `LORR_SCHEDULER_DP_PARTIAL_SORT` (0=off). NOT the dead capped-rebuild axis: rows stay FRESH and
  exact in the consumed range — only the never-consumed tail is unsorted.
- **Expected effect**: honest: throughput on fulfill-A likely FLAT (capped-rebuild proved
  scheduler compute is not the bottleneck there); the value targets (a) the sync-seed windows
  (DEFAULT-mode path :851-881 shares the planner budget — faster rebuild = more budget left),
  (b) orz serial (huge M), (c) headroom that makes SCHEDULER-07's higher caps safe. +0-0.5%.
- **Effort**: S-M. **Risk**: heap walking past P on high-contention windows (many robots chasing
  few tasks) → lazy-extension code path must be correct; if solve_task_skipped shows deep walks,
  raise P. Perf-neutral outcome plausible — frame it as an enabler, not a win.
- **Verify plan**: telemetry first (max heap index consumed per window, dense + fulfill-A); then
  A/B flag=0,1 fulfill-A/B p4t16, 10k — acceptance: identical-ish finished (within noise) +
  rebuild_dp_ms cut ≥3×.

### SCHEDULER-17. Persistent task_metric cache across worker rounds
- **Hypothesis**: `task_metric[t]` (the intra-task waypoint chain cost) is recomputed for every
  free task on every worker round (topk update() :437-461, dp base :188-208) although task target
  chains are immutable per task_id and HM is static when congestion is off — caching by task_id
  in the build-once instance (worker reuses the instance, scheduler_dispatch.cpp:610-614) removes
  a per-round O(free_tasks × chain × HM-lookup) recompute.
- **Mechanism**: add `task_metric_valid` bitmap keyed by task_id, invalidated only when
  `congestion_active` (dyn distances change per recompute) or on task disappearance; compute
  lazily on first touch. Flag `LORR_SCHEDULER_TASK_METRIC_CACHE` default-off. Interaction:
  `task_metric_min_dirs` changes the formula but not the immutability.
- **Expected effect**: fulfill (20k+ free tasks, multi-stop chains): update_ms 7-9 ms → ~1 ms;
  same honest caveat as SCHEDULER-16 (compute not the proven bottleneck) — the win is worker
  freshness + sync-seed budget. +0-0.3%. Cheap and strictly correct when congestion off.
- **Effort**: S. **Risk**: staleness bug class if invalidation misses an edge (task_id reuse
  across the run? LoRR task ids are monotonically new — verify in TaskManager before trusting);
  with congestion on, must bypass the cache entirely.
- **Verify plan**: A/B flag=0,1 fulfill-A p4t16, 10k: assert finished within noise AND
  update_ms drop; dense smoke for id-reuse regressions (sched errors must stay ~baseline).

---

## Sub-theme E — Matcher structure and churn (k-choice, Hungarian role)

### SCHEDULER-18. CONTRARIAN: threshold=0 — greedy-only flagship A/B (does Hungarian earn its keep under reassign?)
- **Hypothesis**: under BACKGROUND+reassign the Hungarian branch adds nothing (with reassign ON
  all schedulers converged to ~51-52k on dense; GREEDY 51749 vs TOPK 51895) and may even cost
  throughput through optimal-solution instability (global re-opt flips assignments between
  equal-cost optima window-over-window — the exact churn stability_bonus was invented for,
  config.hpp:1296-1302), so nearest-first greedy everywhere is equal or better AND simpler.
- **Mechanism**: sweep-only: `LORR_TOPK_HUNGARIAN_THRESHOLD=0` forces solve_greedy_heap always
  (gate topk_hungarian_greedy_scheduler.cpp:1101-1107; threshold read :375). No code.
- **Expected effect**: dense (Hungarian active there: rand-A n=1500, maze/room small n): expected
  within noise, possibly +0.3-0.8% from removed flip-flop churn. If confirmed equal → future
  scheduler work can drop the Hungarian complexity (k, threshold, anytime-JV, dummy handling) from
  consideration; if Hungarian wins → first direct evidence that matcher quality matters under
  reassign, re-opening the quality axis that scheduling-14 closed on greedy-order evidence only.
  Either outcome is information — that is the point of the experiment.
- **Effort**: S. **Risk**: none (env-only). The maze-A −35%-style historical greedy losses were
  measured *without* reassign — this test settles whether they persist with it.
- **Verify plan**: `--env-sweep LORR_TOPK_HUNGARIAN_THRESHOLD=0,2000` dense p64t1, 10k, two runs
  (report spread; maze-B async-noise ±7% — judge on Σ8 and Σrand4 only); fulfill arm optional
  (greedy already active there — expect byte-similar).

### SCHEDULER-19. Churn telemetry + stability_bonus=1 as a pure tie-break
- **Hypothesis**: part of the window-over-window assignment churn consists of *zero-gain* flips
  between equal-cost optima (Hungarian is degenerate on grid distances — many integer ties);
  a stability bonus of exactly 1 cost unit breaks ties toward the incumbent with no trade-off
  (unlike large bonuses, which demonstrably trade throughput), removing free churn.
- **Mechanism**: stability_bonus already implemented (get_dist
  topk_hungarian_greedy_scheduler.cpp:107-112, robot_prev_task snapshot :367-370; env
  `LORR_TOPK_HUNGARIAN_STABILITY_BONUS`, default 0 :2545). Two steps: (1) add a churn metric to
  SchedulerInfo (scheduler_series.hpp) — count of agents whose applied assignment changed
  real→real vs the previous window, measured in schedule_impl where both live and rebuilt
  schedules exist (scheduler_dispatch.cpp:846); (2) A/B bonus=1 (pure tie-break; distances are
  integers so 1 unit cannot outweigh any real 1-step difference... except through sw=5 scaling —
  1 raw unit < sw·1, still tie-only).
- **Expected effect**: dense rand (fast re-plan cadence) + fulfill: churn metric drop is the
  primary readout; finished +0-0.5%. Even a null result yields the churn instrument that
  SCHEDULER-01/02/05 need for their telemetry-first steps.
- **Effort**: S. **Risk**: prior sweeps (hungarian_greedy sb, MSEPIBTX era) showed "bonus does not
  help" — but those tested large bonuses under no-reassign; bonus=1-with-reassign is an untested
  point. Honest floor: pure noise.
- **Verify plan**: telemetry run first (bonus=0) to size real→real churn share; A/B
  `LORR_TOPK_HUNGARIAN_STABILITY_BONUS=0,1` dense p64t1 + fulfill-A/B p4t16, 10k.

---

## Sub-theme F — Cross-boundary influence (what else the scheduler can move)

### SCHEDULER-20. UNCONVENTIONAL: scheduler-driven carrier-boost in planner robot_power
- **Hypothesis**: agents *carrying* an opened task (idx_next_loc>0 — cannot be reassigned, every
  tick of their delay is pure loss) and agents within a few steps of a delivery should win
  resource conflicts against re-assignable roamers; multiplying their planner priority
  (robot_power) finishes tasks sooner and releases pool slots faster — a scheduler-semantics
  signal the planner cannot infer from distance alone.
- **Mechanism**: precedent exists end-to-end: EPIBTX::recompute_order_and_power applies
  per-agent multipliers AFTER power computation — PriorityField (`robot_power[r] *=
  priority_field.get(pos)`, epibtx.cpp:826-836) and heat_priority (:840-860). Add a third,
  scheduler-semantics multiplier: planner-side bridge already has env
  (curr_task_schedule + task_pool with idx_next_loc); compute per-robot flag
  `carrying = task assigned && idx_next_loc > 0` and multiply `robot_power[r] *= carrier_boost`
  (flag `LORR_EPIBTX_CARRIER_BOOST`, default 1.0 = byte-identical; optional second knob for
  near-delivery HM<d). Scheduler track owns the *signal definition* (this is exactly "what the
  scheduler can influence besides assignment"): reassignable agents are deprioritized, pinned
  carriers prioritized — aligning planner conflict resolution with task-lifecycle value.
- **Expected effect**: fulfill (long carry legs, dense conflicts): carriers stop yielding to
  roamers → task completion latency drops → +0.5-2%. dense rand: weaker (short tasks) — gate-able
  per map family if needed (sanctioned pattern).
- **Effort**: M (planner-side read of task lifecycle via bridge; power multiplier itself is ~10
  lines in the existing multiplier block). **Risk**: cross-subsystem (planner objective change)
  — power-shaping history is treacherous (robot_power_exponent regressed fulfill −12.7% until
  map-gated; obj_path_progress reward was NEGATIVE); boost value needs a narrow sweep; must not
  disturb the exp3/uniform_power gates (apply after them, like priority_field does).
- **Verify plan**: sweep `LORR_EPIBTX_CARRIER_BOOST=1.0,1.5,2.5` fulfill-A/B p4t16 + dense p64t1,
  10k, CONFIG flagship; watch per-map deltas for the known power-shaping regression pattern
  (warehouse vs maze/room signs), two runs for any winner.

---

## Coverage checklist
- Sub-themes: A apply-boundary staleness (6), B reassign policy (3), C cost/task-mix/distance
  profile (5), D pipeline perf (3), E matcher structure/churn (2), F cross-boundary (1) → 6 themes.
- Contrarian/unconventional: SCHEDULER-11 (defer assignments), SCHEDULER-18 (drop Hungarian),
  SCHEDULER-20 (cross-subsystem priority channel), SCHEDULER-05 (self-tuning controller).
- S-effort quick wins: SCHEDULER-01, -03, -06, -07, -08, -12, -13, -14, -17, -18, -19.
- Dead-axes audit: no per-tick reservation, no candidate-order resorting, no one-step score gates,
  no warm-start grafting, no per-map backends, no DHM-λ re-tuning, no rebuild staleness caps
  (SCHEDULER-16 keeps rows exact-fresh in the consumed range — distinct from the dead capped
  rebuild), no plain lookahead-in-BG, no large stability bonuses, no regret re-order.
