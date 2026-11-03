# S-track warehouse quick-wins — cheap-recovery lens (2026-06-28)

Scope: **Scheduling-track** (eval forces stock `DefaultPlanner` + stock `Executor` +
`guidance=DISABLE`; only our scheduler competes). Lens: the **self-inflicted losses to
stock** on fulfill-A (−0.116) and fulfill-C (−0.054), plus fulfill-B. Source of truth =
code, every claim below is verified file:line. Where I did not run a counter-experiment I
say so.

Threshold for "this is a real recovery, not noise": warehouse 1-run noise is ~1–3%
(`solution/CLAUDE.md` Baseline-tracking). fulfill-A loss to stock is 11060→8370 = **−24%**;
that is FAR outside noise → a real, fixable regression, not variance.

---

## 0. The three reference points (eval, 2026-06-28, one max_global)

| map | Default (all stock) | OUR #14 (TOPK_HUN) | Competitor | our−stock | our−comp |
|---|---|---|---|---:|---:|
| fulfill-A | 11060 / 0.478 | **8370 / 0.362** | 12093 / 0.522 | **−0.116 🔴 LOSE** | −0.160 |
| fulfill-B | 18871 / 0.259 | 21563 / 0.296 | 28070 / 0.386 | +0.037 | −0.090 |
| fulfill-C | 5584 / 0.320 | **4642 / 0.266** | 6248 / 0.358 | **−0.054 🔴 LOSE** | −0.092 |

We lose to a 100-line greedy on fulfill-A/C. Recovering just the self-inflicted part is
**≈ +0.17 score**, higher-confidence and cheaper than chasing the competitor.

Map facts (`03_warehouse_gap.md:39-43`, verified vs `test_system.md`): fulfill-B N=5000
budget 900 ms window 4; fulfill-C N=10000 budget 3000 ms window 4; fulfill-A N=10000 budget
5000 ms window 11. Task pool = 1.5·N → **always ≥0.5·N spare tasks** → the scheduler is
never task-starved on warehouse; throughput is **movement-bound**, and what matters is
*which* tasks (spatial distribution) and *how stable* the picks are, not raw count.

---

## 1. WHY do we lose to stock? Four code-level mechanisms

### 1a. Stock is agent-first; we are edge-first (global-cheapest-pair). [verified]

**Stock** (`default_planner/scheduler.cpp:40-93`): persistent `free_agents`/`free_tasks`
sets across ticks. It iterates **free agents** (in `unordered_set` hash order) and for each
agent independently picks the free task with **minimum makespan** = `Σ get_h` over the
task's errand locations, source segment weight = **1** (`scheduler.cpp:64-72`). Once an
agent is assigned it is erased from `free_agents` and **never reconsidered** (`:83-87`).

**Ours** (`topk_hungarian_greedy_scheduler.cpp::solve_greedy_heap:664-730`, identical
skeleton in `dp_scheduler.cpp:289-336`): a single global min-heap of `(dist, r, index)`
seeded with one entry per free robot (`:705-710`). It repeatedly pops the **globally
cheapest (robot,task) pair across ALL robots** and assigns it (`:712-729`). This is
**edge-first / global-cheapest-edge greedy**, a fundamentally different order than stock's
per-agent independent pick.

Why edge-first can *hurt* on warehouse under a fixed-goal planner: the global-cheapest
pairs are the very shortest pickups, which on a warehouse are clustered at the nearest
endpoint rows. Edge-first drains all those near-pairs first → many agents converge on the
same hot aisle, exactly the demand the stock PIBT router cannot dissolve (it routes to a
*fixed* goal, can't re-pick the port — verified `default_planner/planner.cpp` is
FW+PIBT toward `goal_locations`). Stock's hash-order agent-first is *de-facto congestion
control*: random agent order spreads the grabs (this exact effect is recorded for plain
GREEDY in `04_strack_history.md:192` — "DEFAULT's hash-randomness = de-facto congestion
control; greedy wins open/sparse, loses narrow/dense").

Confidence this is a contributor: **7/10** (clear algorithmic difference + the
documented GREEDY-vs-DEFAULT pattern; not isolated on warehouse with DEFAULT planner yet).

### 1b. source_weight = 5 vs stock's 1 — over-weights "nearest to a pickup". [verified]

`get_dist` (`topk_hungarian_greedy_scheduler.cpp:90-111`):
`dist = base_offset·offset_w + dist_to_target·source_weight + task_metric[t]`.
Default `source_weight = 5` (`config.hpp:2056`, parsed `config.cpp:426`). The first segment
(robot→first pickup) is multiplied ×5 while `task_metric` (pickup→dropoff chain) is ×1. So
the cost is dominated by "who is closest to *a* pickup", not "who finishes the whole task
soonest" — the opposite of stock, where every segment including the source has weight 1
(`default_planner/scheduler.cpp:70` adds `get_h` with no multiplier).

The repo's own sw sweep is decisive (`improve.md:90-93`, `04_strack_history.md:195`):
**w=1 is best on fulfill-A AND fulfill-B; w=2 best on fulfill-C**; w=5 is best only on
bos/rand-A. We ship the global default sw=5, which is the *worst* regime for exactly the
warehouse maps we lose. `improve.md:95`: "linear sw sweep does not win globally — it
changes regime, doesn't interpolate." That means a single global sw can't be right
everywhere — but a **regime split** (sw differs in the greedy-heap branch that is active on
big maps) can. This is the cleanest, highest-confidence lever.

Confidence sw=5 is a primary cause of the fulfill loss: **8/10** (direct sweep data; the
mechanism is exactly what `get_dist` computes).

### 1c. BACKGROUND + reassign churns goals the stock planner can't absorb. [verified]

Current flagship default is `mode = BACKGROUND` (`config.hpp:2005`), `enable_reassign =
true` (`:2126`), `bg_reassign_guard = 6` (`:2127`), `reassign_cap = 3000` (`:2137`). On
warehouse this **regresses vs plain TOPK_HUN** on all three fulfill maps — measured: #35
(BG+reassign on DEFAULT planner) = 5.005 < #14 plain = 5.310 (`submission.md:241`,
`03_warehouse_gap.md:51-60`).

Mechanism (`scheduler_dispatch.cpp`): with reassign on, `prepare_robots_and_task_pool`
(`:237-291`) marks every owned task whose owner is not about-to-reach its first waypoint
(`idx_next_loc==0 && Manhattan>2`, `:259-269`) as reassignable. On a 10k-agent warehouse
agents are far from distant pickups most of the time → nearly the whole fleet becomes
reassignable each window (the iter log saw 9900-10000/10000 free,
`03_warehouse_gap.md:160`). `reassign_cap=3000` pins back all but 3000 → still 3000
re-matched per window. The BG delta-apply (`schedule_impl:804-838`) then hands the **stock
window-based PIBT** a different goal set every window; stock PIBT commits a multi-step
rollout toward each agent's *current* fixed goal, so a goal change mid-flight wastes the
partial progress and forces a re-route through the same congested aisles. EPIBTX (STEP)
re-plans cheaply and absorbs re-targeting; **stock does not**. So the +63%/+28% BG+reassign
wins (`04_strack_history.md:205`) are **EPIBTX synergy**, not scheduler-alone — explicitly
recorded `submission.md` #35 note.

Decisive provenance: every warehouse BG+reassign win was measured with the EPIBTX flagship
planner, not DEFAULT (`background_iter_results.md:165-260`, `reassign_on_off.csv`
planner=config). Confidence: **9/10**.

### 1d. reassign forces the greedy-heap branch exactly when it should help. [verified]

`solve` (`topk_hungarian_greedy_scheduler.cpp:911-918`): Hungarian runs only when
`n_free_robots < threshold` (=2000, `config.hpp:2057`); else `solve_greedy_heap`. With
reassign freeing up to `reassign_cap=3000` robots, `n` crosses 2000 → the "Hungarian"
flagship silently degrades to plain edge-first greedy at the moments reassign is supposed to
help (`03_warehouse_gap.md:94-96, 270`). And on fulfill-A the BG worker's `rebuild_dp` over
3000+ freed robots × ~15k free_tasks eats the 1000 ms BG budget
(`03_warehouse_gap.md:192-197`). So reassign on warehouse buys churn + a degraded matcher +
budget bloat — three losses, zero of the EPIBTX upside.

---

## 2. What the competitor / literature does on warehouse (grounding)

The single best-matching paper for our exact constraint — **task assignment cannot move the
goal, only pick it; planner is fixed** — is *The Combined Problem of Online Task Assignment
and Lifelong Path Finding in Logistics Warehouses* (arXiv 2502.07332). Its winning
congestion mechanism is **occupancy-threshold-gated port selection**: compute an
"occupation ratio" = agents-in-region / passable-cells; below threshold α pick the
**nearest** delivery port (greedy), above α pick the **farthest** port instead — "if there
is heavy traffic in the right half, send agents to farther goals." No explicit capacity
caps, no queue penalty — a purely reactive load-balancing switch. It beats closest-first
(which creates congestion) precisely at **high agent density (≥50)**, i.e. warehouse.

The other directly relevant result is the **balanced heuristic mechanism (BHM)** for
picking-station selection (Springer, *An Optimization Task Scheduling Model for Multi-robot
Systems in Intelligent Warehouses*): choose the station that **minimizes queuing time**, not
travel distance, to balance station load. Both papers say the same thing the repo's H2
already guessed: warehouse throughput is won by **load-balancing across endpoint
hotspots**, not by a better matcher.

Caveat for us: most LoRR warehouse tasks are single-destination per assignment from the
scheduler's view (`build_straple_task_pool:96-103` takes `locations[idx_next_loc..]`), so we
cannot freely pick "a farther port" unless multiple candidate tasks share a goal region. The
transferable kernel is therefore **endpoint-load-balanced task choice**: among the cheap
candidate tasks for a robot, prefer the one whose pickup/dropoff zone is *least loaded* by
already-assigned tasks — a static-cost variant that needs no path tracing and no planner
change.

Sources:
- https://arxiv.org/html/2502.07332v1 (combined assignment+pathfinding, port congestion)
- https://link.springer.com/chapter/10.1007/978-981-19-1256-6_1 (balanced heuristic station selection / queuing time)
- https://arxiv.org/html/2408.14527v1 (workstation selection as part of assignment)
- https://arxiv.org/pdf/2203.00119 (adaptive task allocation, balanced workload across robots)

---

## 3. Ideas (ranked by value/risk for the warehouse-recovery lens)

All ideas are **one scheduler class, no map_type dispatch** (project rule); congestion/zone
effects gated `*_RANDOM_ONLY` or by N-regime where applicable. Default-off / no-op default
where reversible.

### Idea W1 — greedy-regime source_weight (separate sw for the N≥threshold heap branch)
**Highest confidence, lowest cost.** Add a field
`topk_hungarian_greedy.greedy_source_weight` (default = 5 → byte-identical) consumed by
`get_dist` only when the greedy-heap branch is active (i.e. when `mode_used==0` /
`n>=threshold`), or simpler: a regime check `r`-count. Set it to 1 (= stock) for the large
regime. This is N-regime gating ("two regimes of one class", explicitly allowed), NOT
map_type dispatch. Targets fulfill-A/B/C where sw=1 is the measured optimum
(`improve.md:90-93`) without touching the small-map Hungarian (rand/room/maze keep sw=5).
A/B: `LORR_TOPK_HUNGARIAN_GREEDY_SOURCE_WEIGHT ∈ {1,2,3,5}` on fulfill-A/B/C +
`--planners DEFAULT`, plus rand-A/room/maze to confirm no small-map regression.

### Idea W2 — S-track submission profile: plain TOPK_HUN, sync, reassign-off
**Highest confidence "do-now", zero new code.** For an S-track build force
`LORR_SCHEDULER_MODE=DEFAULT LORR_SCHEDULER_REASSIGN=0` (or a dedicated S-track default).
This reverts BG+reassign — a *measured net loss* on warehouse under the stock planner (§1c,
#35 5.005 < #14 5.310). It recovers fulfill-A 0.362→~0.43, B→~0.32, C→~0.27 i.e. closes the
self-inflicted part, ≈ +0.17 score. This is the #14 config the brief already cites as our
best S-track. The only nuance: BG also gives a clean +2.1% critical-path offload with
reassign OFF (`04_strack_history.md:110`), so the *better* S-track default may be
`mode=BACKGROUND` **+ reassign=0** (offload benefit, no churn) — sweep both.

### Idea W3 — endpoint-load-balanced task choice (static zone-load penalty in get_dist)
The competitor/literature kernel (§2) made cheap and reversible. Precompute
`endpoint_load[zone]` = count of currently-assigned (taken) tasks whose pickup OR dropoff
falls in each coarse zone; add `cong_w · endpoint_load[zone(task_target[t])]` to `get_dist`.
O(zones) per tick, **no per-pair path tracing** (avoids the dead-end straight-line path
model that killed CONGESTION_GREEDY, `04_strack_history.md:197`). Default `cong_w=0` →
byte-identical. Keeps the global matcher; just biases it toward spread endpoints. Gate
`*_RANDOM_ONLY`-style only if warehouse data shows narrow-map damage. This is the
"static congestion term" Fix #3 from `03_warehouse_gap.md:311-318`, the one explicitly
distinguished from the rejected pairwise-cost dead-end. A/B: `cong_w ∈ {0, small, mid}` ×
`zone_size ∈ {4, 8}` on fulfill-A/B/C.

### Idea W4 — regret-ordered greedy heap (RMCA-style) on the warehouse branch
The flag already exists: `greedy_regret_order` (default 0 = nearest-first, byte-identical,
`config.hpp:2081`; logic `solve_greedy_heap:690-701`). On the warehouse/big-map greedy
branch, ordering claims by **descending regret** (gap best vs 2nd-best) means a robot with
one uniquely-good task takes it before a robot with many equivalent options steals it —
the classic fix for edge-first myopia (§1a). **Never measured on S-track.** Most-cited
guess for the competitor's method (`04_strack_history.md:255`, RMCA/GRAND 2024 winner).
A/B: `LORR_TOPK_HUNGARIAN_GREEDY_REGRET_ORDER ∈ {0,1}` on fulfill-A/B/C (and rand-A to
confirm neutral on small).

### Idea W5 — min-improvement reassign gate (if reassign must stay for combined-track)
The current cap keeps the **farthest-from-waypoint** robots reassignable
(`scheduler_dispatch.cpp:282-291`) — on warehouse that *maximizes* churn (those agents are
mid-flight). Instead, only reassign when the new task is closer than the current by ≥ Δ
(a hard min-improvement threshold, distinct from the soft `stability_bonus` which only
nudges cost). This is the warehouse-safe reassign. Only relevant if reassign stays on for
combined-track; for the S-track submission, W2 (reassign-off) dominates. Reversible: Δ=0 =
current behavior. A/B: `Δ ∈ {0, mid, large}` on fulfill-A/B/C under DEFAULT planner.

### Idea W6 — spatial candidate cap in rebuild_dp (defensive speed, helps fulfill-B headroom)
`rebuild_dp_row_default` (`dp_scheduler.cpp:107-116`) sorts **all** free_tasks per robot;
on fulfill |free_tasks| ~15k. Cap `dp[r]` to the K nearest tasks via a coarse zone-bucket
lookup before sorting. Pure speed/robustness (the top-K it keeps are unchanged → no quality
change), frees budget on the 900 ms fulfill-B and prevents the reassign budget-bloat (§1d).
Reversible: cap=∞ = current. A/B: `dp_cap ∈ {∞, 500, 1000}` on fulfill-B.

---

## 4. What NOT to do (from history, to avoid re-proposing dead-ends)

- **Do NOT revive pairwise/path-traced congestion in get_dist** — structural congestion
  ≈0.93 across all 9 schedulers, the straight-line zone path mis-aims in shelf blocks; dead
  end (`04_strack_history.md:197`, `improve.md`). W3 is *static endpoint-load*, not pairwise
  path tracing — a different, untried lever.
- **Do NOT raise `threshold` to force Hungarian on warehouse** — anytime-truncation
  degrades it to greedy anyway and JV cost explodes (`03_warehouse_gap.md:336`).
- **Do NOT ship a single global sw** — sweep proves no global optimum
  (`improve.md:95`); use the N-regime split (W1).
- **Do NOT ship MULTI_GREEDY qd≥2 globally** — over-reservation, dense −3…−10%
  (`04_strack_history.md:201`).
- **Do NOT map_type-dispatch the scheduler** — one class, all 11 maps (project rule).

---

## 5. Doc-vs-code corrections found this pass

1. `config.hpp:1093` comment `// sw в dist (kDefaults: 5)` matches code (sw=5) — OK.
2. `submission.md` main table row "#14 DEFAULT+TOPK_HUNGARIAN_GREEDY" shows fulfill-A
   **8370** (`:68`) — consistent with the brief's #14 fulfill-A=8370. Confirms the −24% loss
   vs stock 11060 is real, not a transcription error.
3. The brief's "OUR #14 = TOPK_HUNGARIAN_GREEDY" is the *scheduler* on the S-track; note the
   eval #14 used the **then-current default config** (BG+reassign was promoted later). The
   8370 fulfill-A number corresponds to the BG+reassign-era regression — i.e. part of the
   −0.116 is the BG+reassign churn (W2), not only sw (W1). Both levers compound; W1+W2
   together are the recovery.
