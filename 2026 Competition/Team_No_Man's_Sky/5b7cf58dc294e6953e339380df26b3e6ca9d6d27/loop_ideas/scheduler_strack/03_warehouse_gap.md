# S-track warehouse gap (fulfill-A/B/C) — code-level explanation + fixes

Date: 2026-06-11. Scope: **Scheduling Track only** (eval forces `planner=DEFAULT`,
`executor=DEFAULT`, `guidance=DISABLE`; only our scheduler competes). Source of
truth = code, verified file:line below. Where I did not run a counter-experiment
I say so explicitly.

## TL;DR

The warehouse gap is **NOT primarily a Hungarian-quality problem**. On the S-track
the path planner is the stock `DefaultPlanner` (TrajLNS-flow + PIBT, window-based),
and warehouse throughput is **movement-bound, not assignment-bound** (task pool =
1.5·N, so the scheduler always has ≥0.5·N spare tasks — `test_system.md:55-61`).
Our flagship scheduler does three things that are *fine on the strong EPIBTX
planner but actively harmful with the DEFAULT planner on warehouse*:

1. **BACKGROUND + reassign churns assignments** under a planner that cannot absorb
   the churn → goal flapping → wasted PIBT windows → the regression vs plain
   TOPK_HUN observed on all three fulfill maps.
2. **TOPK_HUN's per-(r,t) cost is congestion-blind** (`get_dist` = `sw·hm + task_metric`),
   so on dense warehouse aisles it piles many agents onto the same endpoint
   rows / aisles. The competitor's warehouse advantage (+25..+36% on window_size∈{3,4}
   maps) is almost certainly a **load-balancing / spreading** scheduler, not a
   better matcher.
3. On **fulfill-B (5000 agents, 900 ms)** we run in **greedy-heap mode** (N≥threshold=2000),
   so we are not even doing Hungarian there — the matcher upgrade can't help B;
   the lever is the *metric* and *churn*, not the solver.

Confidence on the diagnosis: **8/10** for "BG+reassign churn is the regressor"
(strongly supported by the iteration log + the fact that the warehouse wins were
all measured under EPIBTX), **7/10** for "congestion-blind metric is the residual
gap vs competitor" (consistent with code + window_size pattern, but not directly
measured on warehouse with DEFAULT planner).

---

## 0. Map facts (verified, `test_system.md:21-23`, `submission.md:266-278`)

| map        | N      | pool (1.5·N) | action_cost | plan budget | window_size | sim_ticks |
|------------|-------:|-------------:|------------:|------------:|------------:|----------:|
| fulfill-B  |  5000  | 20000        | 3           | **900 ms**  | 4           | ~18k      |
| fulfill-C  | 10000  | 25000        | 10          | 3000 ms     | 4           | 25000     |
| fulfill-A  | 10000  | 30000        | 5           | 5000 ms     | 11          | 30000     |

Note the prompt's "fulfill-B = cost3/900ms, fulfill-A = cost5/5000ms, fulfill-C =
cost10/3000ms" matches the code table. All three have **task surplus ≥0.5·N**
(`test_system.md:55-61`): the scheduler is never task-starved on warehouse, so
the bottleneck is *which* tasks it picks (spatial distribution) and *how stable*
the picks are — not raw assignment count.

S-track scores (from prompt / `submission.md:66-68`, #14 plain TOPK_HUN vs #35 BG+reassign vs competitor):

| map       | #14 plain | #35 BG+reassign | competitor | gap (#14 vs comp) |
|-----------|----------:|----------------:|-----------:|------------------:|
| fulfill-A | 0.432     | 0.370 (−0.062)  | 0.625      | −0.19             |
| fulfill-B | 0.320     | 0.235 (−0.085)  | 0.398      | −0.08             |
| fulfill-C | 0.266     | 0.211 (−0.055)  | 0.362      | −0.10             |

**BG+reassign regresses on ALL THREE warehouse maps** vs plain TOPK_HUN under the
DEFAULT planner. Confirmed in `submission.md:132`.

---

## 1. TopkHungarianGreedyScheduler — assignment + metric

File: `solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp`,
header `.hpp`. Defaults: `sw=5, threshold=2000, k=100` (`config.hpp:1361-1379`).

### 1a. Cost metric is congestion-blind — `get_dist` cpp:100-128
```
dist(r,t) = base_offset·offset_w            (0 for free robots)
          + hm(robot.node → t.targets[0])·source_weight
          + task_metric[t]                  (Σ hm between waypoints, cpp:449-457)
```
`task_metric[t]` (cpp:449-457, and identically `task_end_node` chain) is the
**pickup→dropoff intra-task distance**, so the multi-stop nature of warehouse
tasks *is* modeled in the cost (good). BUT there is **no congestion term**: every
(r,t) pair is scored independently of every other assignment. On a warehouse with
narrow aisles and shared endpoint rows, the K=100 nearest tasks for many robots
are the **same hot endpoint cluster**; Hungarian/greedy will happily route a crowd
into one aisle because each individual pick looks cheap. This is the classic
"5 robots all assigned to the same zone, only 2 fit" failure (described as
direction B in `improve.md:148-159`).

### 1b. Mode switch — `solve` cpp:743-750
```
if (n > 0 && n < threshold(=2000))  → solve_topk_hungarian
else                                → solve_greedy_heap
```
`n` = number of **free** robots this tick (`free_robots`). On warehouse with
surplus tasks and the DEFAULT planner, most robots are busy most of the time, so
`n` (newly-free robots per tick) is usually small → **Hungarian mode is active**
on fulfill-A/C in steady state. **Exception: cold start and any tick where a large
fraction is free.** And critically, **with reassign ON**, `prepare_robots_and_task_pool`
frees up to `reassign_cap=3000` robots (see §3), pushing `n` toward/over 2000 →
**greedy-heap fallback** at exactly the moments reassign is supposed to help.

### 1c. Anytime Hungarian degrades silently — `hungarian_min_sum` cpp:489-558, called cpp:629
JV is interrupted on a row boundary when the deadline hits (cpp:508). Rows
`i..n` then stay `kNoTask` and fall to the greedy fallback (cpp:662-679). On a
tight budget with large M' this means the "Hungarian" result is partly greedy
anyway — another reason the matcher quality has limited headroom on warehouse.

### 1d. Complexity (verified by reading the JV double-loop cpp:503-548)
Sparse Hungarian is `O(n · m' · (n+m'))` worst case where `m' = |union top-K|`
≤ `n·k`. With `n≈2000, k=100`, `m'` can be ~tens of thousands → the inner
`for j in 1..m` (cpp:520) dominates. The anytime cutoff exists precisely because
this overruns. So pushing `threshold` *up* to force Hungarian on warehouse would
just trigger more anytime-truncation, not better matching.

---

## 2. CongestionGreedyScheduler — has the load model, but is not flagship

File: `solution/src/scheduler/greedy/congestion_greedy_scheduler.cpp`.
Defaults `sw=1, congestion_weight=4, zone_size=16` (`config.hpp:1343-1347`).

### 2a. What it does (this is the right *idea* for warehouse)
- `pos_to_zone` (cpp:85-95): 16×16 cell zones over the map.
- `path_zones_between` (cpp:98-136): Bresenham-style zone list along the straight
  line between two waypoints (an **approximation** — not the real A* path).
- `get_dist = base + congestion_weight·Σ zone_load[z over path]` (cpp:178-186).
- `stamp_path` (cpp:189-206) increments `zone_load[z]` for each assigned path;
  the solve heap **re-prices lazily** after each assignment (cpp:496-528) so later
  picks see the congestion the earlier picks created. This is exactly the
  "spread the load" mechanism the warehouse gap calls for.

### 2b. Why it is probably not winning as-is (honest, partly unverified)
1. **Path approximation is a straight line through zones** (cpp:126-135). In a
   warehouse the real path snakes around shelf blocks; the straight line crosses
   shelf zones the agent never enters → the congestion signal is **mis-aimed**.
   The header comment even admits it is "an approximation" (`.hpp:38-41`).
2. **zone_size=16 is coarse**: warehouse aisles are ~1-2 cells wide; a 16×16 zone
   lumps a whole shelf block + its aisles into one bucket → cannot distinguish the
   congested aisle from the free one next to it.
3. **It is plain greedy + penalty (no Hungarian)** — loses the global-matching
   wins that made TOPK_HUN flagship on rand/room/maze. Per `improve.md:79-84` it
   was implemented but **never benchmarked on the S-track sweep**; the doc lists
   exactly this as an open task (`improve.md:229-231`).
4. **Reassign/BACKGROUND interaction unknown** — `make_scheduler` (cpp:372) wires
   it, but it has never been run in BG mode at warehouse scale.

**This is the single highest-value untested lever** — see Fix #2.

---

## 3. WHY BG+reassign regresses on warehouse + DEFAULT planner specifically

This is the crux. Three code mechanisms compound, and the decisive fact is that
**every warehouse win attributed to BG+reassign was measured with the EPIBTX
planner, not DEFAULT.**

### 3a. The reassign churn machinery
`prepare_robots_and_task_pool` (`scheduler_dispatch.cpp:201-288`):
- When `enable_reassign` (cpp:233), any owned task whose owner is *not* about to
  reach its first waypoint (`idx_next_loc==0 && Manhattan>2`, cpp:255-265) is
  marked **reassignable** (`is_taken=false`, cpp:270) → it re-enters `free_tasks`.
- On a 10000-agent warehouse, agents are *far* from their (often distant) pickup
  endpoints most of the time, so **almost the whole fleet becomes reassignable
  every tick** (the iter log measured 9900-10000/10000 free, `background_iter_results.md:219`).
- `reassign_cap=3000` (cpp:278-287) pins back all but the 3000 worst (largest
  Manhattan) → still 3000 robots re-matched every BG window.

### 3b. The DEFAULT planner cannot absorb goal flapping
`schedule_impl` BACKGROUND apply path (`scheduler_dispatch.cpp:547-659`): the
worker optimizes a **stale snapshot** and the delta-apply (cpp:634-655) hands the
DEFAULT planner a **different goal set every window**. The DEFAULT planner
(`default_planner/planner.cpp`) is window-based PIBT + TrajLNS flow: it commits a
multi-step rollout toward each agent's *current* goal. If the goal changes mid-flight:
- the partial progress toward the old endpoint is wasted,
- PIBT must re-route from scratch toward the new endpoint through the same
  congested aisles,
- TrajLNS guide-path heuristics built for the old goal are stale.
EPIBTX re-plans cheaply and aggressively every step (STEP mode) and *absorbs*
re-targeting; the DEFAULT planner does not. So the **same delta-apply that gives
+62.9% under EPIBTX gives a net loss under DEFAULT** — the churn cost exceeds the
"shorter travel to nearer task" benefit.

### 3c. The measurement provenance (decisive)
- `background_iter_results.md:165-260`: the headline fulfill numbers
  (fulfill-A BG+reassign+cap=3000 → **+62.9%**, fulfill-B → **+28.2%**) were run
  with `--schedulers TOPK_HUNGARIAN_GREEDY` and **no `--planners DEFAULT`** →
  i.e. the flagman default planner = **EPIBTX STEP** (`config.hpp:1308`,
  `.type=TOPK_HUNGARIAN_GREEDY` but planner default is EPIBTX/STEP).
- `reassign_on_off.csv` likewise has `planner type = config` (EPIBTX), not DEFAULT.
  It shows the **synchronous** reassign collapse on rand-A (8312→3085 finished,
  assignments-per-agent exploding) — the budget-bloat that motivated BACKGROUND.
- `submission.md:132` states the conclusion explicitly: *"BG+reassign on the
  DEFAULT planner (5.295) regresses on warehouse vs #14 plain TOPK_HUN → the huge
  #34 boost is **EPIBTX+BG+reassign synergy**, not the scheduler alone."*

### 3d. Budget angle (secondary, fulfill-B)
On fulfill-B (900 ms, 5000 agents) reassign pushes `n` toward 3000+ → TOPK_HUN
drops to greedy-heap (§1b) and the BG worker's `rebuild_dp` on 3000+ robots
eats the window (the iter log saw `rdp=995 ms` upper-bounding the BG budget at
`background_time_limit_ms=1000`, `config.hpp:1315`). Stale schedules + greedy
fallback compound the churn loss.

**Conclusion:** BG+reassign is correct to keep **default-off for the S-track
submission**. It is an EPIBTX enabler, not a DEFAULT-planner scheduler.

---

## 4. Multi-stop tasks — how pickup→dropoff is handled

`build_straple_task_pool` (`scheduler_dispatch.cpp:71-199`): a LoRR `::Task` with
multiple `locations` becomes a straple `Task.targets = locations[idx_next_loc..]`
(cpp:93-100), i.e. **the full remaining pickup→dropoff chain**. So multi-location
tasks are represented end-to-end.

How each scheduler uses the chain:
- **TOPK_HUN / GREEDY / CONGESTION**: `task_metric[t]` = Σ hm between consecutive
  waypoints (TOPK cpp:449-457; CONGESTION cpp:259-265). Cost = `sw·hm(robot→targets[0])
  + task_metric`. So total service time (travel-to-pickup + pickup-to-dropoff) is
  in the score. The **endpoint where the robot finishes** (`targets.back()`) is
  *not* used to influence the *next* assignment except via the lookahead pool.
- **MultiTaskGreedyScheduler** (`multi_task_greedy_scheduler.cpp`): the only
  scheduler that explicitly chains **task→task** — it builds a queue of up to
  `queue_depth` tasks per robot, re-pricing `dp[r]` from `tail_node[r] =
  task_end_node[prev]` (cpp:240-249, 363-376). But:
  - **default queue_depth=1** (`config.hpp:1340`) → it degenerates to plain greedy
    sw=5, **no lookahead** (header `.hpp:24-28`).
  - it emits **only the head** of the queue (`get_schedule` cpp:454-462) — the
    tail is throwaway lookahead, not committed.
  - it is **greedy, no congestion, no Hungarian** → on warehouse it has the same
    crowding problem as TOPK_HUN plus loses global matching.
- **TOPK_HUN lookahead pool** (`build_lookahead_pool` cpp:147-217, default
  `lookahead_k=0` → **off**): models "soon-free busy robot claims its next task
  from its completion cell". The HANDOFF (`HANDOFF.md`) notes lookahead **hurts in
  BG mode** (`background_iter_results.md:106`) and is unmeasured on warehouse with
  DEFAULT planner.

So: **no scheduler models the warehouse-specific structure** "pickup endpoints and
dropoff endpoints are shared global hotspots; balance load across them." The
multi-stop *task* is modeled; the multi-stop *system congestion* is not (except
CONGESTION's coarse zone model).

---

## 5. fulfill-B timing — are we too slow at 5000 agents / 900 ms?

Partly, but it's a **mode** issue, not a raw Hungarian-O(n³) issue:
- `threshold=2000` (`config.hpp:1371`). With 5000 agents, even a moderate free
  fraction puts `n≥2000` → **greedy-heap mode** (`solve` cpp:747-750), which is
  `O(Σ|dp[r]|·log)` and fast. So plain TOPK_HUN on fulfill-B is **not** doing the
  expensive Hungarian — it is greedy. The O(n³) concern does **not** bite #14 on B.
- The slowness appears **only with reassign ON** (BG worker `rebuild_dp` on 3000+
  freed robots hits the 1000 ms BG budget, §3d). With reassign OFF (the S-track
  submission default), the synchronous path uses `time_limit/2` for HM sync and the
  rest for solve (`scheduler_dispatch.cpp:665-669`); HM on warehouse is Precomputed
  so sync is a no-op (`AsyncScheduler` comment cpp:485) → solve gets ~the full 900 ms,
  greedy heap finishes easily.
- **Real risk on B:** `rebuild_dp` builds `dp[r]` = sorted list over **all
  free_tasks** for every free robot (cpp:294-303). free_tasks on B is up to ~15000
  (pool 20000 − taken). That's `n_free · |free_tasks| · log` — if a churn event
  makes n_free large this is the cost, not JV. Mitigation = cap `dp[r]` to a
  spatial candidate set (Fix #4).

Confidence: **8/10** that #14 (reassign-off) is fast enough on B; the gap on B is
metric/spreading, not solver speed.

---

## 6. Ranked mechanism hypotheses (each tied to code)

| # | hypothesis | evidence | confidence |
|---|------------|----------|-----------:|
| H1 | **BG+reassign churns goals the DEFAULT planner can't absorb** → regression on all 3 fulfill maps | `scheduler_dispatch.cpp:201-288` (mass-free), `:547-659` (per-window delta-apply); `submission.md:132`; wins measured only under EPIBTX (`background_iter_results.md:165-260`, `reassign_on_off.csv` planner=config) | 9/10 |
| H2 | **TOPK_HUN cost is congestion-blind** → crowds agents onto shared endpoint rows / narrow aisles; competitor likely load-balances | `get_dist` cpp:100-128 (no congestion term); warehouse layout; competitor +25..+36% only on window_size∈{3,4} maps (`submission.md:280-299`) | 7/10 |
| H3 | **reassign forces greedy-heap fallback** on fulfill (frees ≥threshold robots) exactly when it should help; BG worker rebuild_dp blows the 1 s budget | `solve` cpp:743-750; `prepare...` cap=3000 cpp:278-287; `background_iter_results.md:212-228` | 8/10 |
| H4 | **No scheduler models task→task chaining at the system level** (MULTI default qd=1, lookahead default off) → poor "where do I finish / what's next" placement on uniform warehouse flow | `multi_task...:340-376`, `config.hpp:1340`; `build_lookahead_pool` default off `config.hpp:1373` | 6/10 |
| H5 | **CONGESTION's straight-line zone path + 16-cell zones mis-aim the congestion signal** in shelf-block warehouses → load model exists but is wrong-grained | `path_zones_between` cpp:98-136, `.hpp:38-41`; `config.hpp:1346` zone_size=16 | 6/10 |
| H6 | Anytime-Hungarian truncation degrades matching under tight budget → "Hungarian" is partly greedy on warehouse | cpp:508, 625-630, 662-679 | 7/10 |

---

## 7. Concrete scheduler improvements for warehouse (S-track, DEFAULT planner)

All must be **one scheduler class, no map_type dispatch** (`improve.md:255`,
memory `feedback_no_hybrid_planner`). Submission default-off where reversible.

### Fix #1 — Keep BG+reassign OFF on the S-track submission (do now, zero risk)
The S-track flagship should be **plain TOPK_HUN, synchronous, reassign-off**
(== #14 settings), since BG+reassign is a measured net loss on warehouse under
DEFAULT planner (H1). It is already default-off in spirit but `config.hpp:1314`
sets `.mode=BACKGROUND` and `:1424` `.enable_reassign=true` as the *combined-track*
default. **For an S-track submission build, force `LORR_SCHEDULER_MODE=DEFAULT
LORR_SCHEDULER_REASSIGN=0`** (or a dedicated default). This alone recovers
fulfill-A 0.370→0.432, B 0.235→0.320, C 0.211→0.266 (i.e. closes the *self-inflicted*
part of the gap, ≈ +0.18 score across the three). Confidence 9/10 — it is just
reverting to the #14 numbers the prompt already cites.

### Fix #2 — Make CONGESTION_GREEDY warehouse-correct and benchmark it (highest upside)
The load model is the right tool for the residual gap vs competitor (H2). Three
code changes, then run the `improve.md:103-113` sweep on fulfill-A/B/C with
`--planners DEFAULT`:
- **Finer zones**: `zone_size` 16 → 4 (aisle-scale) — `config.cpp` env already
  wired (`LORR_CONGESTION_GREEDY_ZONE_SIZE`). Counter-experiment first: sweep
  {2,4,8,16}. (cpp:300-302 computes zone grid from this.)
- **Real path zones instead of straight line**: replace `path_zones_between`
  (cpp:98-136) with a cheap **HM-gradient walk** (step toward the target along
  decreasing `hm`) so the stamped zones are the actual route, not a line through
  shelves. This is the single biggest correctness fix (H5).
- **Endpoint-row weighting**: add the *first waypoint* (pickup) and *last waypoint*
  (dropoff) cells' zones with extra weight so the hot endpoint rows dominate the
  penalty (warehouse congestion is concentrated at endpoints, `improve.md:163-170`).
Expectation: this is the candidate most likely to be "what the competitor does"
(`improve.md:83-84`). Confidence it *helps* warehouse: 6/10; that it's worth a
benchmark: 9/10 — it has literally never been run on the S-track sweep.

### Fix #3 — Add a congestion term to TOPK_HUN itself (keep global matching)
Rather than abandon Hungarian, fold a **light zone-load penalty into `task_metric`
/ `get_dist`** (cpp:117-118) so the matcher still runs but prefers spread targets.
Implementation: precompute `endpoint_load[zone]` = count of currently-assigned
tasks whose pickup/dropoff falls in each zone; add `cong_w·endpoint_load[zone(t.targets[0])]`
to the cost. This is O(zones) per tick, no per-pair path tracing. Default `cong_w=0`
(byte-identical off). Gives the best of both: global assignment + spreading.
Confidence 6/10, but cheap and reversible.

### Fix #4 — Spatial candidate cap in rebuild_dp (defensive, helps B speed)
`rebuild_dp` (cpp:294-303) sorts **all** free_tasks per robot. On fulfill
(|free_tasks| up to ~15k) this is wasteful since only the nearest ~k matter.
Cap `dp[r]` to the K nearest tasks via a coarse zone bucket lookup before sorting.
Reduces per-tick cost and lets the budget go to more robots. Pure speed/robustness,
no quality change for the top-K. Confidence 7/10 it helps B headroom.

### Fix #5 — If you must keep reassign for combined-track: cap by *travel saved*, not Manhattan
The current cap keeps the **farthest-from-waypoint** robots reassignable
(cpp:278-287). On warehouse that maximizes churn (those agents are mid-flight).
Better: only reassign when the *new* task is meaningfully closer than the current
one (a min-improvement gate, like the stability_bonus but as a hard threshold).
This is the warehouse-safe version of reassign. Only relevant for the EPIBTX
combined-track flagship, **not** the S-track submission. Confidence 5/10.

### What NOT to do
- Do **not** raise `threshold` to force Hungarian on warehouse — anytime-truncation
  (H6) means it degrades to greedy anyway, and JV cost explodes (§1d).
- Do **not** ship MULTI_GREEDY as-is for warehouse — qd=1 default = plain greedy,
  loses TOPK_HUN's matching wins elsewhere (H4).
- Do **not** dispatch a different scheduler per map_type (project rule).

---

## 8. Open verification (be honest)

- The "congestion-blind metric crowds aisles" claim (H2) is **inferred from code +
  the window_size pattern**, not directly instrumented on warehouse with the
  DEFAULT planner. To confirm: run plain TOPK_HUN on fulfill-A/B/C `--planners
  DEFAULT` with `motion.congestion_share_of_wait` / `scheduler.zero_task_pct`
  logged, and compare against CONGESTION_GREEDY.
- The competitor's actual scheduler is unknown; "load-balancing" is the best
  hypothesis from the window_size signature (`submission.md:280-299`) and the fact
  that warehouse is movement-bound with task surplus. Not proven.
- CONGESTION_GREEDY has **zero S-track benchmark data** (`improve.md:229-231`) —
  every claim about it is code-reading only until the sweep runs.
