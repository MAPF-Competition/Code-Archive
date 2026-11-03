# Iter1 ideas — lens: assignment OBJECTIVE & DISTANCE heuristic (TOPK get_impl)

Agent: objective/distance lens. All claims verified against code + rand-C task file.

## Verified facts (code is source of truth)

- `get_dist(r,t)` (`topk_hungarian_greedy_scheduler.cpp:109-137`):
  `dist = base_offset*offset_weight + dyn_or_hm(robot.node, targets[0])*source_weight + task_metric[t]`
  minus `stability_bonus` if `t==robot_prev_task[r]`. For a FREE (non-lookahead) robot,
  `base_offset=0` → `dist = sw·hm(robot→targets[0]) + task_metric[t]`.
- `task_metric[t]` (`update()` :585-596) = `Σ_{i} dyn_or_hm(node(targets[i]), targets[i+1])`
  over the task's internal waypoint chain. **Verified rand-C task file**
  (`example_problems/random64.domain/tasks/random-example_1500.tasks`): every task has
  exactly **2 waypoints** (one comma per line). So `task_metric[t] = hm(pickup→dropoff)` —
  a SINGLE segment, identical regardless of which robot takes the task (task-intrinsic).
- Therefore the objective is `Σ_r [ sw·hm(robot_r→pickup_{t(r)}) + hm(pickup→dropoff)_{t(r)} ]`.
  - The `hm(pickup→dropoff)` term is a per-COLUMN (per-task) constant. In a 1-to-1 assignment
    of N robots to N distinct tasks it would be a fixed additive constant (doesn't change the
    argmin). But here M (tasks) ≫ N (free robots) and reassign churns the set, so this term
    **does** bias WHICH tasks get served: tasks with large pickup→dropoff are systematically
    deprioritized (Hungarian prefers cheaper columns). That can be good (short tasks finish
    faster → higher count) or bad (long tasks starve → never finished → count plateaus).
- `source_weight` default **5** (`config.hpp:1623`) — confirmed inherited from a pre-EPIBTX
  MSEPIBTX/no-reassign sweep (REPORT.md §3; raw_findings.json:612 lists the live-stack sweep as
  an OPEN, never-executed recommendation). With sw=5, robot→pickup leg is weighted 5× the
  pickup→dropoff distance. On rand-C, hm(robot→pickup) and hm(pickup→dropoff) are the same order
  of magnitude (random uniform), so sw=5 means assignment is ~83% driven by "who is closest to
  the pickup", ~17% by task length.
- DHM congestion (`dhm_lambda`, default 0 = off). Plumbing fully verified: heatmap snapshot is
  frozen in `submit()` (`scheduler_dispatch.cpp:453-457`) ONLY when
  `type==TOPK && dhm_lambda>0`, passed to worker (`:556-558`), read by `recompute_congestion`
  (`topk:259-264`) via `heatmap_snapshot_` (no live-heatmap race in BACKGROUND). Heatmap IS
  populated under frozen config (published by `epibtx.cpp:3290` in STEP). `dyn_or_hm` replaces
  raw `hm` in BOTH `get_dist` (robot→pickup leg) AND `task_metric` (pickup→dropoff leg) when
  `congestion_active`. Prior 1-run A/B (`scheduler_dhm/`): rand-C **+6.45%** (λ=6), rand-A/B/D
  in noise, overhead solve_ms 16→59ms. Never got a 3-run median, never λ-swept, never tuned
  recompute_every/budget. This is the SINGLE highest-anchored open lever for rand-C.

## Ideas (default-off / reversible OR pure knob sweep)

### IDEA 1 (knob sweep, no code) — source_weight under live EPIBTX+reassign+BG stack
`LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT={2,3,5,7,9}` on dense Σ8. sw=5 is stale (pre-EPIBTX,
no-reassign). With reassign ON, robots re-home to nearby pickups every window, so the
robot→pickup leg matters less per-window (it shrinks as the robot approaches) and the
pickup→dropoff bias (task selection) may want more or less weight. rand-C=20103 is 38% of
dense Σ8 — a 2-3% move here is the biggest single-knob lever. Zero risk (env only).
Hypothesis: higher sw → assignment ignores task length → serves more short tasks → rand-C/A
rise; OR lower sw recovers the documented maze-A −35%/room-A −7% sw=5 penalty (but those are
tiny absolute volume). Optimum likely differs from 5 because the cost-balance shifted.

### IDEA 2 (knob sweep, no code) — re-activate + tune scheduler-DHM congestion on RANDOM
`LORR_TOPK_HUNGARIAN_DHM_LAMBDA={4,8,12}` × `LORR_TOPK_HUNGARIAN_DHM_RECOMPUTE_EVERY={1,3}`
(RANDOM_ONLY stays true). Code complete, owner-invariant correct in BACKGROUND, plumbing
verified. Anchored rand-C +6.45% (1-run). recompute_every>1 amortizes the 40ms recompute
(prior diag: overhead is the only downside, and on dense BG the worker has 1000ms budget so
59ms is fine — fulfill-A is where it stalled, but RANDOM_ONLY excludes fulfill). Hypothesis:
λ-sweep finds a better scale than the EPIBTX-inherited λ=6; recompute_every=3 keeps coverage
while cutting overhead. Needs 3-run median (rand-C ~2.5% between-run). Risk: medium — bug-#1
(heatmap `published_` data-race) is AVOIDED here because BACKGROUND snapshots the heatmap
privately (`submit():457`), so the documented UB does NOT trigger in this config (it triggers
in DEFAULT-mode). Eval-OOM: RANDOM maps are tiny (64×64), no OOM risk.

### IDEA 3 (code, default-off flag) — drop the task-intrinsic dropoff term from the objective
New flag `LORR_TOPK_HUNGARIAN_TASK_METRIC_WEIGHT` (default **256** = current behavior in
fixed-point, or just a double default 1.0; 0 = drop `task_metric` from `get_dist`). In
`get_dist` replace `+ task_metric[t]` with `+ (task_metric[t]*task_metric_weight)/SCALE`.
Rationale: with 2-waypoint rand tasks, `task_metric` = pickup→dropoff = task-intrinsic. In a
THROUGHPUT objective (maximize count, NOT minimize travel), there is no reason to prefer short
tasks — every task counts equally toward `numTaskFinished`. The dropoff term makes Hungarian
systematically skip long-haul tasks, which then linger in the pool and inflate
`avg_service_ticks` (CSV rand-C `avg_service_ticks=13.4`). Setting weight=0 makes assignment
purely "nearest free robot to each pickup" — a cleaner throughput proxy. Hypothesis: if the
dropoff term is starving long tasks, weight=0 raises finished on rand-C/A/D (the high-volume
random maps where task length varies). Default = current → byte-identical. Risk: low (one
multiply, reversible). Counter-risk: dropping it might over-assign long tasks and lower count —
that's exactly what the sweep {0, 1.0} measures. NOT in dead-ends (no prior task_metric sweep).

### IDEA 4 (code, default-off flag) — congestion ONLY on the robot→pickup leg (cheap DHM)
New flag `LORR_TOPK_HUNGARIAN_DHM_FIRST_LEG_ONLY` (default false). When true + dhm_lambda>0,
`task_metric` uses plain `get_hm()` (NOT `dyn_or_hm`), and only the robot→pickup leg in
`get_dist` uses congestion. Rationale: for 2-waypoint tasks the dropoff leg is task-intrinsic
(same for all robots) so congestion-weighting it is wasted DHM rows AND wasted recompute —
the congestion signal that actually steers ASSIGNMENT is on the robot→pickup leg (the only
robot-dependent term). This halves the meaningful DHM target set conceptually (dropoff cells
no longer need congestion-accurate rows for cross-robot comparison) and lets DHM rebuild the
pickup-cell rows more often within budget → fresher congestion on the leg that matters.
Hypothesis: same/better rand-C gain as IDEA 2 at lower overhead → net-positive where plain DHM
was overhead-bound. Default false → no-op. Risk: low. Pairs with IDEA 2 (enable DHM first).
Note: this only changes which term consults DHM; `recompute_congestion` still builds all
waypoint rows (it doesn't know leg roles) — to fully realize the overhead cut you'd also gate
the dropoff cells out of the target set, but the cost-side change alone is a valid first test.
