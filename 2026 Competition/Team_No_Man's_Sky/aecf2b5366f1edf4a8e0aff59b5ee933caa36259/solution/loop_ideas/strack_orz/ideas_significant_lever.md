# S-track orz — search for a SIGNIFICANT (>25%) scheduler-only lever (scheduling-2x)

Goal restated: on orz S-track the stock planner routes, we only pick robot→task.
Competitor = **9915** with the SAME stock planner; our ceiling ≈ **3900 local / 5884 eval**
(throttle F=0.4 + spread=48). That gap is 2.5× and is **the entire S-track deficit**
(submission #65/#66: orz = 76% of the −0.19..−0.25 gap to competitor; everything except
orz we are already ahead). So the lever is 100% in the assignment — proven achievable,
because the competitor extracts 2.5× from the identical router.

## VERDICT (brutally honest, code-grounded): NOT proven capped

The prior journal (`results.md` R9 "Анализ M1/M2/M3", `ideas_new_mechanics.md` UBITO)
concluded orz is capped at "+10% spread" and that head-on / corridor-capacity levers
"require route/timing control the scheduler lacks (stock planner routes)". **That
dismissal is factually wrong on the route part** and was reached by reasoning, NOT by
benchmark. Verified against code:

- **The scheduler DOES have an exact proxy router on unavoidable corridors.**
  `stamp_route_zones()` (`topk_hungarian_greedy_scheduler.cpp:676`) is an HM-gradient
  descent: from a cell, step to the neighbour with strictly smaller `hm_from_cell(n,to)`.
  On a single-lane corridor exactly ONE neighbour decreases HM → it follows the corridor
  cell-for-cell. In open pockets it may diverge from the stock planner's path, but pockets
  are not the bottleneck, and any unavoidable corridor MUST be crossed to reach the far
  side regardless of pocket path → **the set of unavoidable corridors a route crosses, and
  the direction, is router-independent-exact.** (confidence 8/10; the corridor *sequence*
  is exact, only *timing* is unknown.)
- **Single-lane corridors are already identified for free.** `topology::bridge_edges(map)`
  (`environment/map_topology.hpp:28`, Tarjan, O(V+E), preprocess-only) returns a per-cell
  bitmask of bridge edges (removing them fragments the component) = exactly the unavoidable
  single-lane edges. Direction convention 0=E,1=S,2=W,3=N matches `Position`. Already used
  by GG passes → mature, no new topology code needed.
- **Per-corridor flow direction is derivable WITHOUT the noisy movement signal.** Every
  active agent's assigned goal is known → its forced corridor traversal directions are
  computable from its proxy route. So "corridor C currently carries net-eastbound flow"
  comes from the assignment itself, not from stagnation deltas.
- Parked (-1) agents are pulled OUT of congestion: stock planner routes them to their
  tick-0 START cell (`config.hpp:2502`, `shared_env_bridge.cpp:295` "уводит -1 к
  dummy_goals"). So admission control (park a route-conflicting agent) is a clean lever —
  parking evacuates, it does not clog.

Why the prior kill of `sched_cong` does NOT refute route-based admission: `sched_cong`
(R4, dead) repriced **cost** by **destination-zone** load. It failed for two reasons that
route-admission avoids: (1) it changed COST, and the stock planner ignores our cost for
routing (no bypass) → repricing can't move `congestion_share`; (2) it keyed on the
endpoint ZONE, not the traversed corridor SEQUENCE. Route-based admission does not reprice
— it **removes** (parks) an agent so it never enters the corridor — and it keys on the
actual bridge cells crossed. Different mechanism; `sched_cong`'s failure is not evidence
against it.

**Conclusion:** the two levers below are feasible by the data model and genuinely
UNTESTED. Neither is guaranteed >25% (risks below are real), but both directly attack the
mechanism separating us from the competitor — keeping more agents flowing without gridlock
(idea 1) and avoiding the head-on deadlock that kills long single-lane corridors (idea 2).
The "+10% capped" verdict is premature: it rests on a dismissal that misstated route
observability. These must be benchmarked before declaring orz capped.

Blocked-honesty note: I did NOT run anything (project rule: benches only via run_remote,
with confirmation). Everything below is code-verified feasibility, not a measured result.

---

## IDEA 1 (rank #1) — Corridor-capacity route-load admission (`LORR_SCHEDULER_CORRIDOR_CAP`)

**(a) Mechanism / why >25% is plausible.** Global ANF throttle is BLUNT: it parks agents
by a single fraction regardless of WHERE congestion is. But congestion on orz is LOCAL —
a handful of trunk corridors jam while parallel ones sit empty (this is exactly why
spatial-spread gave +10%: it dispersed SOURCES). Spread disperses by source zone, but two
agents in different source zones can still be forced through the SAME trunk bridge — spread
keeps both active, the trunk deadlocks. **Corridor-capacity admission caps each unavoidable
corridor by its physical throughput**: walk each newcomer's proxy route, accumulate
projected load per bridge-corridor, and keep activating newcomers only while every corridor
on their route still has residual capacity `cap_s − projected_s − observed_stuck_s > 0`;
otherwise park (assign -1). Net effect: keep the MAXIMUM number of agents active subject to
no corridor being over-subscribed — i.e. exactly the competitor's apparent edge ("more
robots productive without gridlock", Pikachu/WPPL "disabling agents" done per-corridor
instead of globally). The blunt F=0.4 leaves whole regions under-utilised to protect a few
trunks; per-corridor capping can raise the active count substantially where corridors are
free → the >25% path.

**(b) Data — all present, verified.**
- Unavoidable corridors + capacity: `topology::bridge_edges(map)` → group contiguous bridge
  cells into segments; `cap_s ≈ floor(len_s / spacing)` (one-lane corridor of length L holds
  ~L/spacing agents in one direction). Static, computed once.
- Per-newcomer forced route: `stamp_route_zones`-style HM-gradient walk (pattern already in
  file, `topk:676`), exact on the corridors that matter.
- Observed live congestion: `stuck_zone_count_` / `stagnation_ticks_` (own persistent
  stagnation, `topk:531-593`) — NOT heatmap (heatmap is data-starved on S-track,
  `ideas_new_mechanics.md`). Optional refinement.
- Projected load from already-active agents: their assigned goals are known → their routes
  contribute to `projected_s` before newcomers are considered.

**(c) Sketch (default-off, reversible).** New `SchedulerConfig` field
`uint32_t corridor_cap` (+ `corridor_cap_spacing`, `corridor_cap_step` mirroring
`greedy_zone_*`), env `LORR_SCHEDULER_CORRIDOR_CAP` (0 = off, byte-identical). Anchor:
`apply_active_nearest_throttle()` (`topk:741`), inside the
`allowed_newcomers < newcomers.size()` branch, **as a post-filter AFTER the spread
selection** (spread picks the dispersed candidate order; corridor-cap then trims those whose
route over-subscribes a corridor). Build `corridor_id[cell]` + `cap[seg]` once in the first
`update()` (cache guarded by map size, like `stuck_map_cols_`). Per solve: init a
`std::vector<uint32_t> corridor_load` from active/owner/lookahead agents' routes, then walk
each spread-ordered newcomer's route; if any corridor on it is full, set
`active_eligible_[r]=0`, else commit its load. Reuse the `active_eligible_` /
`filtered_free` machinery already at `topk:909-918`.

**(d) Feasibility / risk (honest).**
- Cost: route-walk over ~2000 newcomers × step_cap. At ANF 0.4 / 4000 agents, ≈2000 walks ×
  ~300 cells × O(1) HM = ~0.6M lookups/solve; solve_ms is currently ~180ms and this runs in
  BACKGROUND (budget up to `background_time_limit_ms`, no hard planner TL) → affordable.
  Mitigate with `corridor_cap_step` cap (like `greedy_zone_step_cap`).
- Interaction with spread: BOTH write `active_eligible_`. Must run cap AFTER spread as a
  pure post-filter, never re-park spread's kept set from scratch, or you get the R2 "double
  throttle" collapse (−6.5%). Strict ordering required.
- **Plateau risk (the real one):** if after spread the congestion is already near-uniform
  across corridors, per-corridor capping adds little over global F. Also `cap_s` calibration
  (spacing) is a guess — mis-tuned cap either under-throttles (gridlock returns) or
  over-throttles (= worse global F). Needs a spacing sweep. This is genuinely uncertain —
  but it is the single most direct scheduler-side analog of the competitor's advantage and
  has never been benchmarked.

---

## IDEA 2 (rank #2) — Head-on / directional admission (`LORR_SCHEDULER_CORRIDOR_ONEWAY`)

**(a) Mechanism / why >25% is plausible.** In a long single-lane corridor with no pockets,
two agents entering from opposite ends = full deadlock; the stock PIBT-planner must back one
out over dozens of cells, cascading. Head-on is THE killer of single-lane throughput — same
following-direction agents just queue (fine), opposing agents lock (fatal). The scheduler
cannot route, but it CAN decline to assign a task whose forced route would push an agent
into a corridor **against that corridor's currently-dominant flow**. Make each contested
corridor *soft one-way at each instant* by admission: prefer/keep newcomers whose route
reinforces the dominant direction; park (or, milder, prefer an alternative candidate task in
`dp[r]`) those that oppose it. Over the episode the dominant direction flips as demand
shifts (exogenous tasks force both-way flow on average — you canNOT make a corridor
permanently one-way), but at each instant it is mostly one-way → far fewer simultaneous
head-ons → many more agents flow. Highest theoretical ceiling because it hits the deadlock
mechanism itself, not a symptom.

**(b) Data — present, verified.**
- Dominant direction of corridor C: tally active agents whose proxy route crosses C, by
  direction (0=E/1=S/2=W/3=N from consecutive-cell delta). Clean signal from assignments —
  no need for the noisy `stagnation_prev_loc_` movement delta (though that is available as a
  cross-check, `topk:551-561`).
- Candidate's forced direction through C: from its proxy route (same walk as idea 1).
- Optional epoch metering: flip the "allowed" direction every K ticks — scheduler is
  persistent, holds an epoch timer on `snapshot_system_timestep_` (`before_solve:50`).
- Corridor id: `topology::bridge_edges` (shared with idea 1).

**(c) Sketch (default-off).** Builds ON idea 1's corridor map. New field
`uint32_t corridor_oneway` (+ `_oneway_epoch`), env `LORR_SCHEDULER_CORRIDOR_ONEWAY`.
Anchor: same `apply_active_nearest_throttle()` post-filter. In `track_stagnation` (already
loops all robots) or a new per-solve pass, compute `corridor_dir_flow[seg][4]` from active
agents' routes → `dominant_dir[seg]`. Then for each newcomer, if its route enters any
contested corridor against `dominant_dir` → `active_eligible_[r]=0` (mild variant: instead
scan `dp[r]` for a next candidate task whose route does not oppose, before parking).

**(d) Feasibility / risk (honest — higher than idea 1).**
- **Temporal proxy is weak.** "Concurrently active" ≠ "concurrently inside corridor C".
  Agent A crosses C at ticks 1-20, B at 200-220 — no real head-on, but the flow tally counts
  both → over-counts contention, dilutes the signal. This is the core reason I rank it #2.
- Parking an about-to-enter agent does NOT remove agents already deadlocked inside a
  corridor (taken tasks can't be revoked) — only prevents NEW opposing entries. Cures the
  inflow, not the standing lock.
- The stock planner can still route an already-activated agent into a head-on we didn't
  foresee (we pick endpoints, it picks the moment of entry). We reduce the RATE, not
  eliminate.
- Combinatorial coupling: a route crosses many corridors; enforcing directionality on one
  may conflict with another. A greedy admission heuristic captures only part of the gain.
- Mis-tune → starve one side of a corridor → throughput drop. Needs care + the epoch knob.

Despite the risk, it is the only lever that targets head-on directly, the data supports it,
and it is untested. Test AFTER idea 1 (reuses its corridor map).

---

## IDEA 3 (rank #3, cheap fallback) — Chokepoint-crossing penalty in get_dist (`LORR_SCHEDULER_CHOKE_CROSS_PENALTY`)

**(a)** Region-decompose free space (drop bridge cells → connected regions via
`bridge_edges`), `region_id[cell]`. In `get_dist` (`topk:114`, the Hungarian path — unlike
dead `greedy_zone`), add `+penalty` when `region_id[agent_cell] != region_id[task_target]`.
Hungarian then prefers same-region agent↔task pairs when it has the freedom → fewer TOTAL
corridor crossings at the root. **(b)** Pure static (region_id O(1) lookup — safe inside the
N×M `get_dist`). **(c)** New double field, env flag, region_id built once. **(d)** Low risk,
low-medium upside; the prior "most tasks are cross-region → uniform penalty → no-op" worry
is real but only bites if there is little same-region assignment freedom, which with 4000
agents is unlikely to be total. Cheapest to try; unlikely alone to reach >25% but stacks
with ideas 1/2 (it lowers demand; they cap/serialize supply).

---

## Confirmed dead — do NOT retry on orz S-track
reroute/DHM `dhm_lambda` (−61%, no bypass, heatmap-starved); `sched_cong` destination-cost
reprice (no `congestion_share` shift); SJF/`task_metric` (orz tasks single-waypoint →
metric=0); `greedy_zone` (Hungarian path, hungarian_share 0.994); `throttle_stuck_zone`
(double-throttle, worse at every ANF); higher ANF (R7: 0.5/0.6 worse); spread zone/key/
capacity/ANF (all plateaued, +10% total). ANF axis + spatial-spread axis are EXHAUSTED —
ideas 1/2/3 are the untested ROUTE/FLOW axis, enabled by the proxy router the prior journal
wrongly assumed the scheduler lacked.
