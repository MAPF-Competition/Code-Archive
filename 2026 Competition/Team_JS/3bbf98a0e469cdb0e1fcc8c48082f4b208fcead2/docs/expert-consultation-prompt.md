# Expert consultation: how to definitively reach the top tier of the League of Robot Runners 2026 **Scheduler track**

You are a world-class expert in multi-agent path finding (MAPF), lifelong MAPF (LMAPF), combinatorial
optimization, and online task assignment / vehicle routing under congestion. I need concrete, technical,
actionable advice. Below is an exhaustive, deliberately unbiased description of the competition, our
system, every experiment we have run (successes AND failures, with numbers), and our current
hypotheses. Please read all of it, then advise. Where you disagree with our diagnosis, say so. Where we
are missing a technique the leaders almost certainly use, name it and describe how to implement it.

The single question I need answered: **what algorithmic direction will reliably move us from ~4.97 to a
top-tier (~5.4–5.9) total on the Scheduler track, given we may modify ONLY the task scheduler and the
path planner is fixed?**

---

## 1. The competition

**League of Robot Runners (LoRR) 2026**, a lifelong-MAPF competition. A 2D 4-connected grid; many agents;
each agent has a current location and an orientation (0/1/2/3 = E/S/W/N). Actions per timestep: move
forward (1 cell, if the target is free of obstacles and not collided), rotate ±90°, or wait. **Lifelong**:
when an agent reaches its assigned task's goal, that task is "finished" and a new task is revealed and
must be (re)assigned; the simulation runs for a fixed number of timesteps. **Objective: maximize the
total number of tasks finished** within the time horizon.

A "task" can be a multi-errand chain (a sequence of locations the assigned agent must visit in order);
in practice the maps here use 1- or 2-location tasks (e.g., warehouse: go to pickup, then to dropoff).

There are **three separate tracks / leaderboards**, each fixing two of the three components and letting you
optimize the third:
- **Scheduler track** (THIS one): you implement ONLY `TaskScheduler::plan` (which agent gets which task).
  The path **Planner** and the **Executor** are the organizers' fixed default.
- **Execution track**: you implement only the path planner/executor; the scheduler is the default.
- **Combined track**: you implement both.

We are committed to the **Scheduler track only**. We cannot touch the planner.

## 2. The fixed default planner (what consumes our assignment)

The fixed planner is a **windowed PIBT-based planner with a "traffic-flow"/guide-path layer** (it
precomputes guide paths and runs a Frank-Wolfe-style flow assignment to bias routing, then PIBT for the
single-step moves, with a deadline). It is a strong, congestion-aware planner. Crucially, **all teams on
the Scheduler track share this exact planner**, so any score difference between teams is *purely* due to
the task assignment.

### 2.1 The time-budget coupling (important and non-obvious)

Per timestep "communication", the harness calls `compute(time_limit)` which runs, **sequentially in one
thread**: `scheduler->plan(time_limit)` THEN `planner->plan(time_limit)`. The harness runs `compute()`
asynchronously and waits up to a per-step communication budget (`min_comm_time`, set by the
`planCommTimeLimit` flag); if `compute()` exceeds it, the agents keep executing the **previous** plan's
staged actions (they are NOT frozen, but the updated assignment/plan arrives late). The planner measures
its own deadline from its own call start and is given the full `time_limit`.

Consequence we verified empirically: the scheduler and planner **share the per-step wall-clock window**.
If the scheduler is slow, it delays the planner's fresh plan. Measured: our scheduler takes ~440 ms on
the warehouse map (roughly constant, dominated by the matching work), which is fine at a generous budget
(17% of a 2490 ms window) but is an overrun at a tight budget (160% of a 240 ms window). So the scheduler
must be **both high-quality and fast**. (We confirmed there is NO "free speedup" lever: the planner gets
a fixed budget from its own start, so a faster scheduler does not give the planner more time; and our
distance function is already cached. Reducing scheduler time means computing fewer matching edges, which
changes the assignment.)

## 3. The evaluation (and why it is hard to optimize against)

- There are **7 map families**, each with **multiple official instances** (suffixed A/B/C), for **11
  scored instances total**: `bos`, `fulfill-A`, `fulfill-B`, `fulfill-C`, `iron`, `maze-A`, `maze-B`,
  `orz`, `rand-A`, `room-A`, `room-B`.
- **The official instances are HIDDEN.** We are given one *example* per family (`example_problems/`) with a
  specific team size and horizon. The official A/B/C use the **same map file** as the example but with
  **different team sizes, horizons, and per-step time budgets**. We can never see the official instances.
- **Scoring**: each instance's score = (our tasks finished) / (best-known tasks finished for that
  instance), clamped to [0,1]. **Total = sum over the 11 instances** (so max possible ≈ 11.0; in practice
  the field is 4.2–5.9). The normalizer ("vbest") drifts upward as teams improve. The leaderboard keeps
  each team's **maximum** total across submissions (a worse submission costs nothing).
- **The evaluation is HIGH-VARIANCE.** The same byte-identical code, re-submitted, swings significantly.
  Example we observed: `maze-B` scored 0.813, then 0.671, then 0.602 across three submissions whose code
  never touches the maze logic. Per-map swings of ±0.1–0.2 and total swings of ±0.2–0.3 are normal. This
  means **any improvement smaller than ~±0.15 on the total is invisible / unverifiable from a single
  submission.** (The stochasticity comes from the planner/executor's randomized tie-breaking and from
  Poisson task-arrival / agent-delay models in the instances.)

## 4. The maps (free cells, character, our read on the bottleneck)

| family | map file | size (rows×cols) | character | our bottleneck read |
|---|---|---|---|---|
| bos (city) | Boston_0_256 | 256×256 = 65,536 | open city streets | matching quality; we're ~competitive |
| fulfill (warehouse) | warehouse_long_corridor_large | 140×500 = 70,000 | long parallel aisles + cross-aisles | aisle/station congestion (dense flow) |
| iron | iron_harvest scene | 1912×1800 = 3.44M | huge, sparse | warmup/planner-limited; we already lead the scheduler field |
| maze | maze-32-32-2 | 32×32 = 1,024 | tight maze corridors | tiny; high-variance; matching |
| orz (game) | orz900d | 656×1491 = 978,096 | 90% walls, free space mostly OPEN pockets | congestion / agent density (see §6) |
| rand | random-64-64-10 | 64×64 = 4,096 | 10% random obstacles | uniform congestion, open |
| room | room-64-64-16 | 64×64 = 4,096 | 16 rooms joined by doorways | doorway congestion |

Map-size detail that matters for our distance function: the fixed planner's `get_h(source,target)`
heuristic returns a **true obstacle-aware BFS distance** when `rows*cols ≤ 90,000` (lazy per-target BFS,
cached across calls), but **falls back to wall-blind Manhattan when `rows*cols > 90,000`** (i.e., on orz
and iron). So on orz/iron the planner's own heuristic is wall-blind.

## 5. Our current scheduler (the thing we may change), in detail

Persistent state across calls (we mimic the default scheduler's discipline): a set of currently-free
agents and a set of revealed-but-unassigned tasks, updated incrementally — we never re-scan the whole
task pool (this avoids stale-snapshot "task already finished" rejections at high churn).

Each `plan()` call:

1. **Candidate generation.** For each free agent, the candidate tasks are either ALL free tasks
   (`full_scan`, used when `free_agents × free_tasks ≤ 1.5M`) or the **k=32 nearest** free tasks by an
   8×8-region bucket grid (used on large problems).

2. **Edge cost** for an (agent, task) pair:
   - **base distance** = chained shortest-path distance over the task's errand chain: agent→first errand
     (the "deadhead"), plus errand→errand legs (the "haul"). On small maps (≤90k) this uses the planner's
     true-BFS `get_h`. On large maps (orz/iron) `get_h` is wall-blind Manhattan, so we built our own
     **ALT landmark distance oracle** (16 landmarks via farthest-point sampling, offline BFS from each;
     `alt_dist(a,b) = max_l |d(l,a) − d(l,b)|`, an admissible, wall-aware lower bound) and use it instead.
   - **+ turn cost** (weight 0.6): `get_h` ignores orientation, but PIBT spends a timestep per 90°
     rotation, so we add the rotations needed to face the first errand. (Measured +3.8% fulfilment.)
   - **+ congestion penalty** (capped): see §5.1.
   - (optional anti-starvation age bonus; currently off.)

3. **Global matching.** We push all (agent, task) edges into a list, **sort by cost ascending**, and
   greedily assign cheapest-first (skip an edge if its agent or task is already taken). This is a greedy
   global min-cost matching (NOT Hungarian/optimal, and NOT min-cost-flow — we tried a LEMON min-cost-flow
   solver early and it was a correctness/latency liability; greedy global matching consumes the same edge
   costs and is robust). It beats the default per-agent nearest-task greedy by ~7% on warehouse.

4. **Dynamic reassignment** (a big lever, +14–44% locally on some maps): agents that have been assigned a
   task but **have not yet started moving toward it** (errand index 0) are **re-pooled** each call (their
   held task released back to the free set) and re-matched, so a better agent can take the task. This is
   gated by (a) an **anti-race distance guard** — skip agents within ~`time_limit/50 + 8` cells of their
   task, because the scheduler runs while agents are still moving, so a near agent will "open" its task by
   validation time and cause a firewall rejection; and (b) a **fleet-size gate** — only reassign if the
   combined pool ≤ `time_limit × 12`, else fall back to the fast free-only path (a scale guard). Ungated
   dynamic reassignment **catastrophically thrashes** at long horizons (we measured −0.667 on the total
   once; the released-task re-match doesn't converge before the time guard on big fleets, leaving agents
   idle), so the gating is essential.

5. **WIP cap (our main congestion lever).** On maps flagged as **corridor** (orz: `rows*cols>90,000` AND
   obstacle-density>0.6) or **room** (small, low corridor-fraction, congested), we cap the number of
   simultaneously **active** agents at `wip_frac × num_agents`; **surplus free agents are left un-tasked**,
   so the fixed planner "parks" them out of the way, reducing how many agents simultaneously contend for
   space. `wip_frac = 0.67` for orz (corridor), `0.40` for room. Cheapest (closest) free agents are
   assigned first (edges are cost-sorted), so the cap keeps the best matches. **This is by far our biggest
   single win** (see §7). It is the scheduler-side analogue of the winning solutions' "disabling agents".

### 5.1 Congestion-aware cost (the part that has NOT delivered)

Signal: per 8×8 region, the **stall fraction** = (working agents in the region that did NOT move since
the previous call) / (working agents in the region), EWMA-smoothed (this is density-immune: a productive
station has high occupancy but agents keep cycling, so its stall fraction ≈ 0; only a genuine jam reads
high). We add this penalty **along the route** (region-grid Bresenham over the errand chain), **capped at
0.5 × base distance** so geometric distance always dominates (an uncapped congestion term once caused a
catastrophic mis-assignment: a city instance collapsed from 329 to 5 tasks). With the cap, the congestion
term is, empirically, almost a no-op on the maps where we most need help (see §7 failures).

## 6. orz topology (we measured it; it overturned our mental model)

We had assumed orz (our single biggest gap) was a maze of width-1 corridors with contraflow deadlock. We
decomposed the actual map. Of 96,603 free cells: **degree-1 (dead-ends) 0.3%, degree-2 (true corridor)
3.5%, degree-3 9.5%, degree-4 (fully open) 86.7%.** Corridor segments are almost all length 1–2 (max 11).
**So orz is NOT a corridor maze; it is large OPEN pockets (90% of the map is solid wall, but the free 10%
is locally open) connected by sparse 1–2-cell pinch points.** This means the congestion is **density-
induced jamming in open areas + at sparse pinch points**, not directional corridor contraflow. (This is
consistent with: our WIP density cap helps a lot, while every *directional* congestion technique we tried
failed — see §7.)

## 7. Every experiment we ran (UNBIASED: successes and failures, with numbers)

**Translated to official score (worked):**
- **orz WIP cap** (0.67): local +74.7% → official orz 0.244 → 0.342 (+0.098). First lever that translated.
- **room WIP cap** (then 0.67): official room-B 0.504 → 0.654 (+0.150). Our two WIP wins took the total
  from ~4.65 to **4.972** (our locked best).
- **room WIP decoupled to 0.40** (most recent): we discovered the official room-A/B share the example's
  map and differ only in team size, so we swept the example at team sizes 150/200/250 and found room's
  optimal `wip_frac` is 0.30–0.50 (NOT the 0.67 it had inherited from orz), and that **the optimal
  fraction shifts with team size** (more aggressive capping is better at low n). Shipping room=0.40 gave
  official room-A 0.418 → 0.443 (+0.025) and room-B 0.654 → 0.668 (+0.014) — a clean, predicted, validated
  gain. (The submission's *total* still came out 4.813 because maze-B drew 0.602 that run — pure variance.)

**Did NOT translate / regressed (this is the important part):**
- **Ungated dynamic reassignment**: −0.667 (thrashes at long horizon). Fixed by gating.
- **Region-grid directional contraflow** (penalize routing against net regional traffic flow) on orz:
  −0.4% to −4%. We believe the 8×8 region grid is too coarse, AND (per §6) orz has no real directional
  corridors for a flow field to exploit.
- **Geometric CIATAG** (the 2024/2025 "Verstand" winner's congestion idea: congestion of a candidate
  agent→pickup assignment = number of geometric intersections between its straight-line vector and the
  in-flight agents' vectors; with an online self-calibrating weight γ): on orz, −9% to −12% *on top of*
  the WIP cap, and −34% when used *instead of* the WIP cap. We think straight-line vector crossings don't
  represent actual path conflicts in orz's winding 90%-wall geometry.
- **Strengthening / uncapping the stall-fraction congestion cost**: no reliable gain; risks the
  catastrophic mis-assignment the 0.5× cap prevents.
- **"fulfill-C collapse fix"**: we saw our local warehouse example collapse from ~10000 to ~3300 tasks at
  a tight time budget, traced it to the `full_scan` matching doing too many BFS distance queries and
  overrunning the budget, and "fixed" it by forcing the bounded bucketed path on warehouse. It **regressed
  officially** (fulfill-A 0.441→0.338, B 0.301→0.260, C 0.198→0.177): the official warehouse instances run
  at a generous budget where `full_scan` is fine, so the "fix" only degraded the matching quality. Lesson:
  the local example's tight-budget collapse was a local artifact, not the official mechanism.
- **room absolute cap (38) / room fraction 0.25 / "haul-weight" tuning**: all overfit the single example
  and regressed (e.g., room frac 0.25 helped room-A +0.128 but starved room-B −0.061; an absolute cap of
  38 starved room-B because the example team size << official).

## 8. Where we stand vs the leaderboard (Scheduler track, ALL same fixed planner)

| instance | us (best) | leader (≈#1) | gap | our read |
|---|---|---|---|---|
| bos | 0.61–0.64 | 0.64 | ~0 | competitive |
| fulfill-A | 0.44 | 0.52 | −0.08 | warehouse aisle congestion |
| fulfill-B | 0.30 | 0.39 | −0.09 | warehouse aisle congestion |
| fulfill-C | 0.20 | 0.47 | **−0.27** | warehouse congestion at a tighter regime |
| iron | 0.18 | 0.16 | **+0.02 (we lead)** | planner/warmup limited |
| maze-A | 0.66 | 0.66 | ~0 | tiny, high variance |
| maze-B | 0.60–0.81 | 0.90 | −0.1–0.3 | tiny, high variance |
| orz | 0.35–0.39 | 0.72 | **−0.36** | density congestion (our biggest gap) |
| rand-A | 0.34–0.35 | 0.55 | **−0.20** | uniform open-map congestion |
| room-A | 0.44 | 0.52 | −0.08 | doorway congestion |
| room-B | 0.67 | 0.64 | **+0.03 (we lead)** | doorway congestion |
| **Total** | **4.81–4.97** | **5.4–5.9** | **−0.5 to −1.0** | |

So our deficit is concentrated in the **congestion-limited maps: orz (−0.36), fulfill-C (−0.27),
rand-A (−0.20), fulfill-A/B (−0.09 each)**. The leaders achieve ~2× our throughput on orz **with the same
fixed planner**, so it is provably scheduler-reachable — we just haven't found how.

## 9. What we learned about the field's techniques (from public 2023 writeups)

The 2023 LoRR overall winner (team "Pikachu"/DiligentPanda, WPPL = windowed PIBT + LNS + RHCR) and other
writeups attribute their congestion handling to: **guidance graphs** (edge-weight fields that bias
routing), **one-way/direction-limited movement rules**, **"disabling agents"** (set a surplus agent's goal
to its current cell + lowest priority so it stops contending), **move-waiting** (let a stuck agent step
aside), and better conflict resolution. The listed key future direction was **"determining the optimal
number of active agents"**. **Critically, almost all of these are PLANNER-side techniques** (guidance
graphs, one-way rules, conflict resolution) — unavailable to us on the Scheduler track. The only clearly
scheduler-reachable one is **"disabling agents" / optimal agent quantity**, which is exactly our WIP cap.

## 10. Our current hypotheses (clearly labeled — please confirm or refute)

- **H1**: Because LoRR congestion is handled mostly by the planner (guidance graphs etc.), and we cannot
  touch the planner, the scheduler-reachable congestion lever is essentially "how many agents are active
  and which tasks they get" — i.e., agent-quantity control (WIP) + which-task-to-which-agent matching. We
  have largely tapped WIP; we suspect the remaining headroom needs a *traffic-shaping assignment* we
  haven't cracked.
- **H2**: A **self-calibrating / adaptive WIP** (online-optimize the number of active agents per instance,
  since the optimum shifts with team size and the official A/B/C have different team sizes) is the most
  defensible next lever, but it is probably a *moderate* gain (helps across the A/B/C variants, reduces
  variance), not the ~+0.36 needed on orz.
- **H3**: The leaders' ~2× orz throughput likely comes from an assignment strategy that **shapes the
  spatial/temporal traffic pattern** (e.g., balancing agents across regions to avoid hotspots, or
  staggering task release, or assigning to keep flows compatible) — but our two attempts at spatial
  congestion shaping (region-contraflow, geometric CIATAG) both failed, possibly due to wrong granularity
  or wrong signal, OR because assignment-level shaping cannot overcome a movement-level (planner) limit.
- **H4** (uncomfortable possibility): some of the headroom we attribute to "scheduler-reachable" is
  actually planner-limited — the per-map normalizer (vbest) may be inflated by Combined-track entries that
  use guidance graphs — so a portion of the orz/fulfill gap may NOT be closable by any pure scheduler.

## 11. What we need from you

1. **Is H1/H3/H4 right?** With a *fixed* PIBT+flow planner, how much of the orz / fulfill-C / rand-A gap
   is genuinely closable by the **task scheduler alone**, and through what mechanism? The leaders prove a
   lot of it is — what is the most likely technique they use?
2. **Concrete assignment-side techniques** for throughput under congestion that we have NOT tried, that
   are robust to a high-variance evaluator and that do not depend on touching the planner. Specifically:
   - Is there a principled **spatial load-balancing** or **demand-shaping** assignment that works where
     our capped stall-fraction cost and CIATAG failed? How would you formulate the cost / constraint?
   - Is there a known **optimal-active-agent (WIP) control law** for LMAPF (the "optimal agent quantity"
     problem)? Online estimator? What target signal (throughput hill-climb vs. a stall/occupancy
     set-point)?
   - Would a genuinely **optimal** matching (min-cost bipartite / min-cost-flow / auction) over a
     congestion-aware cost matrix plausibly beat our greedy global matching enough to matter, given the
     tight per-step time budget? Or is greedy already good enough and the lever is the *cost function*?
   - Are there **task-selection / deferral / batching** strategies (choose WHICH revealed tasks to assign
     now vs. hold, or in what order) that reduce congestion, distinct from agent-quantity capping?
3. **For the warehouse (fulfill)** specifically — aisle/cross-aisle congestion with the same fixed planner:
   what assignment policy (e.g., aisle-balancing, pickup/dropoff pairing, directional lane assignment via
   task choice) closes a −0.27 gap?
4. **Validation under high variance**: how should we run local experiments (we only have the public example
   per family, and the official instances are hidden, same map but different team size/horizon/budget) to
   get a *reliable* signal that a change will translate? Our current rule is "validate on the official
   example at a generous budget and long horizon, and only trust changes bigger than the variance," plus
   "sweep the example's team size to emulate the hidden A/B/C." Is there a better protocol?
5. **Prioritization**: given finite effort and a high-variance evaluator, which ONE direction has the
   best expected return to move us from 4.97 toward 5.4+? Be specific and, if possible, sketch the
   algorithm and the cost/constraint formulation.

Please be concrete and technical. Cite specific LMAPF / online-assignment / congestion-routing methods
where relevant. If you believe scheduler-only top-tier is infeasible against this fixed planner, say so
plainly and explain why.
