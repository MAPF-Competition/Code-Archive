# Scheduler — algorithmic improvement ideas (post-lookahead)

Lens: **algorithmic improvement**. Grounded in `topk_hungarian_greedy_scheduler.{cpp,hpp}`,
`scheduler_dispatch.cpp`, `config.{hpp,cpp}`, the loop CSVs, and MAPD literature
(RMCA regret, 2024 LoRR winner, GRAND).

---

## 0. What we actually know (re-derived from code + data, not from FINAL.md prose)

### 0.1 The mechanism, precisely

- `cost(r,t)` is computed in `get_dist` (cpp:93-110):
  `dist = base_offset·offset_weight + HM(source, task_target[t])·source_weight + task_metric[t]`.
  For a **free** robot `source = robots[r].node` (direction-encoded), `base_offset = 0`.
  For a **lookahead** robot `source = lookahead_source_node[r]`, `base_offset = remaining path to finish current task`.
- A lookahead robot is a busy robot, ranked by **remaining path to completion** (`build_lookahead_pool`,
  cpp:136-160), repositioned at its task endpoint and dropped into `free_robots`.
- After the match, `solve()` (cpp:727-732) **restores** the lookahead robot's `desires[r]` to its
  current task. `get_schedule()` returns `desires` only (cpp:738-740); `task_to_robot` is internal
  scratch and is discarded. The write-back (`schedule_impl`, dispatch.cpp:399-408) only writes
  *changed* entries.
- **Net effect of a claim**: the claimed task `t` ends the tick with **no free robot assigned** (the
  fallback loop at cpp:711-720 explicitly `continue`s on `is_lookahead[r]`, and skips tasks whose
  `task_to_robot[t]` is set). So a claim **removes `t` from the free pool for exactly this scheduler
  tick** and re-offers it next tick. It is a *hard claim for one tick*, not a soft preference.

This is the load-bearing insight for almost every idea below: **a claim costs one tick of `t` being
unassignable to any free robot.** It pays off only if the claimer is genuinely both (a) about to free
and (b) closer than the best available free robot. Otherwise it is pure throughput loss — which is
exactly why high pct collapses and why a *margin gate* is the obvious next lever.

### 0.2 The metric that moves (and the one that doesn't)

From `baseline_9sched_fulfillA.csv` (all 9 schedulers, single run, fulfill-A):

| sched | finished | idle_share | congestion_share | avg_service_ticks |
|---|--:|--:|--:|--:|
| DEFAULT | 9792 | 0.382 | 0.948 | 4918 |
| GREEDY | 9585 | 0.0086 | 0.930 | 4431 |
| **TOPK_HUNGARIAN_GREEDY** | **9835** | 0.0085 | 0.931 | **4390** |
| HUNGARIAN_GREEDY | 9565 | 0.0085 | 0.931 | 4426 |
| LNS / LNS2 | 9502 / 9392 | 0.0084 | 0.931 | 4417 / 4413 |

Two hard facts:

1. **`congestion_share_of_wait` ≈ 0.93 for every scheduler, including DEFAULT.** The assignment cost
   function cannot move it — congestion is a *planner/executor* property, set by where robots physically
   are, not by which task they hold. The earlier "congestion-aware cost" experiment correctly washed out
   (FINAL.md). **Stop trying to move congestion_share from the scheduler.** (See idea A6 for the only
   variant that has a chance, and even it is low-confidence.)
2. **`idle_agent_share` is already ~0.008** (0.8 %). There is *no idle slack to recover*. We are not
   leaving robots unassigned. The win has to come from **giving each robot a better task**, which shows
   up as **lower `avg_service_ticks`** (reveal→finish latency). By Little's Law throughput ≈
   in-flight / service_ticks, so service_ticks is the right objective proxy.

The lookahead win confirms this channel: where pct=20 helps, `avg_service_ticks` drops
(`lookahead_confirm_medians.csv`, medians of 3):

| scenario | finished pct0→20 | service_ticks pct0→20 |
|---|--:|--:|
| rand-A | 7975 → 8381 (+5.1 %) | 1735 → **1636** |
| rand-C | 10955 → 12394 (+13.1 %) | 1191 → **1112** |
| tunnel-16 | 349 → 448 (+28.4 %) | 625 → **518** |
| tunnel-20 | 370 → 413 (+11.6 %) | 754 → **677** |
| maze-B | 608 → 717 (+17.9 %) | 785 → 788 (flat — maze-B win is via churn, not latency) |

**Mechanism of the win**: a soon-to-free robot near a fresh task "reserves" it, so a far free robot is
*not* dispatched on a long detour to grab it. The far robot instead takes a task near *itself*. Both
tasks get served by a near agent ⇒ lower mean latency. Every idea below is judged on whether it
sharpens this near-agent / near-task pairing without the over-claiming that sinks high pct.

### 0.3 Variance warning (affects how we read every sweep)

Single-run dense numbers swing wildly: in `lookahead_highpct_freetasks.csv`, rand-C ranges
11683↔13676 and rand-D 7549↔9298 across pct with no monotone trend. The `queue_depth_x_pct.csv` sweep
even has **pct=10 (43510) > pct=20 (42667)** at depth=1, contradicting the adaptive_pct sweep where
pct=20 dominates (45146 vs 41881). **Any idea claiming <~3 % aggregate must be confirmed at 3-run median**
or it is inside the noise floor. The confirmed +5.6 % winner used 3-run medians; new ideas must clear the
same bar.

### 0.4 Literature anchors

- **RMCA** (Xu et al. 2022, arXiv 2110.14891): couple assignment with cost via a **regret heuristic**
  ρ(θ) = Δ₂(θ) − Δ₁(θ) — insert the task whose *best-vs-second-best* gap is largest first. Crucially,
  **relative regret (Δ₂/Δ₁) beats absolute regret**; absolute regret over-loads already-busy agents.
- **2024 LoRR winning scheduler** (Ausdroid/unimelb): "task allocation accounting for both unassigned
  tasks **and those already allocated but not yet initiated**, with dynamic reallocation **whenever an
  alternative agent can complete a task with reduced makespan**, iterating until all agents are uniquely
  assigned." This is *literally our lookahead*, and the "reduced-makespan reallocation" framing is the
  literature blessing for idea **A1 (margin-gated claim)**.
- **GRAND** (arXiv 2512.03194, 2025): +10 % over the 2024 winner via GNN→min-cost-flow **region
  rebalancing** + local assignment. Pure-optimization analogue grounds idea **A6 (free-agent
  rebalancing)**, the only legitimate anti-congestion lever for a scheduler.

---

## Ranked ideas

Ranking = expected aggregate impact ÷ implementation cost, weighted by confidence.
All ideas are flag-gated, default-off (no-op), per the project's reversibility rule.

| # | idea | exp. impact | cost | conf | target maps |
|---|---|---|---|---|---|
| **A1** | Margin-gated claim ("limit") | **high** | low | 8 | rand, tunnel, fulfill |
| **A2** | Per-map-size adaptive pct (fulfill-safe) | med-high | low | 8 | fulfill + cross-map |
| **A3** | Direction-correct lookahead head (bugfix) | low-med | very low | 9 | all (esp. tunnel/maze) |
| **A4** | Regret-ordered claim selection (RMCA-relative) | med | med | 6 | rand, tunnel |
| **A5** | Stability bonus / anti-churn in cost | med | low | 7 | maze-B, tunnel fast-replan |
| **A6** | Free-agent rebalancing tasks (anti-congestion) | high-var | high | 4 | dense/rand |
| **A7** | Claim-budget cap (absolute ceiling on K) | low-med | very low | 7 | fulfill guard |
| **A8** | Two-pass marginal re-solve (drop dummy slack) | low | med | 5 | rand |

---

### A1 — Margin-gated claim ("only claim if you beat the best free robot by Δ")  ★ top pick

**Problem.** Today a lookahead robot wins a task purely by total cost in the Hungarian. But winning by
1 HM-unit over the best free robot is *worse* than not claiming: the task sits idle a full tick (§0.1)
to save a near-zero detour. High pct collapses (room-A 1424→1125 at pct100,
`lookahead_highpct_freetasks.csv`) precisely because marginal claims pile up. The 2024 winner only
reallocates "**when an alternative agent reduces makespan**" — i.e. a *strict improvement gate*.

**Idea.** After the match, before restoring `desires` (cpp:727), for each lookahead robot `r` that
claimed task `t`, compute the best **free** robot's cost to the same `t` and keep the claim **only if**
the lookahead robot beats it by a margin:

```
keep_claim  ⇔  cost_free_best(t) − cost_lookahead(r,t)  ≥  claim_margin
```

Released claims (`task_to_robot[t] = kNoRobot`, then a short greedy re-pass over just the freed tasks)
hand `t` back to free robots this tick — no wasted tick. `claim_margin = 0` ⇒ today's behaviour
(byte-identical). Sweep `claim_margin ∈ {hm-equiv of 5, 10, 20, 50}`.

**Why it should win.** It directly removes the "marginal claim" failure mode that sinks high pct,
*decoupling K from quality*: you can raise pct (more candidates ⇒ more chances to find a *strongly*
better claimer) without the over-claim penalty, because weak claims self-release. This is the cleanest
way to push past +5.6 %.

**Cost.** Low. We already have `dp[free_robot]` sorted by cost; the best free robot per claimed task is a
single scan or a `task→best_free` map built during the match. ~30 lines in `solve()`.

**Expected effect.** Recovers the room-A/high-pct losses (claims that were net-negative get released) and
should let pct=30-40 turn *positive* on rand. Plausibly +1-3 % over the pct=20 baseline; fixes the
fulfill-A −1.4 % regression (there almost every claim is marginal because K=1000 is huge).

**Confidence 8** — mechanism is exact (verified the one-tick-cost in §0.1), and it is the published
winning design.

---

### A2 — Per-map-size adaptive pct, fulfill-safe  ★ easy + closes a known hole

**Problem.** FINAL.md §"Нюанс fulfill-A": one global pct is wrong. pct=20 → K=1000 on fulfill
(free_tasks≈5000) and was **−1.4 %**; cross-map maze/rand want pct≈20. The base is `free_tasks`
(cpp:124), which is ~5000 on fulfill but ~50-200 on dense — so the *same* pct produces wildly different
K. Confirmed: `queue_depth_x_pct` shows pct=10 (43510) ≥ pct=20 (42667) at depth=1 on the cross-map set,
while `adaptive_pct` shows pct=20 ≫ pct=10 on a different run — i.e. the optimum is genuinely K-dependent
and noisy around the current operating point.

**Idea.** Make eff_K piecewise in the map's free_task scale, *capped*:

```
eff_K = clamp( round(pct% · free_tasks),  k_min,  k_max )
```

with a hard `k_max` (~50-100) so fulfill never explodes to K=1000. This is a 1-line change to
`build_lookahead_pool` (cpp:122-128) plus two config knobs. Equivalent reframing: switch the **base to
`free_robots`** (`lookahead_base=1`, already implemented!) — K = pct%·free_robots scales with *fleet
free slots*, which is ~40-50 everywhere and naturally caps fulfill. **`lookahead_base=1` was never swept
in the CSVs** — that is a free, already-coded experiment.

**Why.** The win is a near-agent reservation; you need *enough* candidates to find the soon-to-free
robot nearest each fresh task, but past that point extra claims only add marginal (net-negative, see A1)
reservations. A cap captures the knee.

**Cost.** Very low (1 `std::clamp` + 2 knobs already half-present). The `lookahead_base=1` sweep is zero
code.

**Expected effect.** Removes fulfill-A regression (turns −1.4 % → ~0/+), keeps cross-map +5.6 %. On the
combined submission metric (sum throughput) this is strictly safer than a single global pct.

**Confidence 8** for the fulfill fix; **7** that base=1 or a cap also lifts cross-map.

---

### A3 — Direction-correct lookahead head (latent bug)  ★ cheapest, correctness

**Bug.** The head positions the soon-to-free robot at its endpoint with **hardcoded direction 0**:
`lookahead_source_node[r] = get_graph().get_node(Position(endpoint_cell, 0))` (cpp:169). But HM
`get(source_node, target_pos)` is **direction-aware** — `source_node` indexes `pos_to_node[pos][dir]`
(graph.cpp:182-186) and the returned distance includes rotation cost. So the head's cost to the next
task assumes the robot finishes facing dir 0, which is generally false. Error is up to ~2-3 ticks
(a full rotation) per claim — small per claim, but it is a *systematic bias* in exactly the comparison
A1 will gate on, and it is larger relative to the tight margins on tunnel/maze where rotation cost
dominates short paths.

**Idea.** Derive the true arrival direction at the endpoint. The robot's last waypoint-to-endpoint leg
has a direction; or take `min over dir` of `HM(get_node(endpoint, dir), next_target)` as an admissible
lower bound (the robot will rotate optimally anyway). The `min-over-4-dirs` is 4 HM lookups (cheap) and
removes the bias without needing to track the actual arrival heading.

**Cost.** Very low — change one line in `build_lookahead_pool`, optionally a 4-way min in `get_dist`'s
lookahead branch.

**Expected effect.** Small in isolation (rotation is a few ticks vs HM of 50-200 on rand), but
**materially improves A1's margin comparison** and should help tunnel/maze where path lengths are short
and rotation is a big fraction. Worth bundling with A1.

**Confidence 9** that it's a real modeling error (verified `get_node(pos,dir)` indexing and that the head
passes dir=0); **6** that it independently moves throughput >noise.

---

### A4 — Regret-ordered claim selection (RMCA, relative regret)

**Problem.** The Hungarian minimizes *total* cost. It will happily place a robot on a task that any of
three robots could serve almost as well, while a task that **only one** robot can serve cheaply gets
crowded out. RMCA's regret heuristic fixes exactly this: serve the *most contested* / *least
substitutable* task first.

**Idea.** Replace the pure-min-sum claim ordering with a regret pass *for the lookahead claims only*
(keep free-robot Hungarian as is). For each fresh task `t`, over the candidate robots (free + lookahead)
compute Δ₁ = best cost, Δ₂ = second-best, and process tasks in **descending relative regret**
ρ(t) = Δ₂/Δ₁ (literature: relative ≫ absolute — absolute over-loads busy agents, which here means
over-claiming, the exact failure mode we fight). Assign each to its best robot; a lookahead robot that
wins a high-regret task is a *high-value* reservation (no free robot can replace it cheaply) — these are
the claims most worth the one-tick cost. Pairs naturally with A1: regret picks *which* tasks to claim,
A1's margin decides *whether* to keep each.

**Cost.** Medium. A regret pass is O(M·K) with the sorted `dp` rows we already have; needs a small
priority structure. ~60-80 lines, but self-contained and flag-gated.

**Expected effect.** Should sharpen rand/tunnel where many tasks are mutually substitutable (open maps)
— regret steers reservations to the genuinely bottlenecked tasks. Plausibly +1-2 % on rand on top of
A1. Risk: on uniform-density maps regret ≈ flat and it degenerates to greedy.

**Confidence 6** — strong literature backing, but the win over an already-optimal Hungarian total-cost
match is uncertain (regret's advantage is mainly in the *online/insertion* setting; our per-tick match
is already globally optimal on the sparse matrix). Test as an ablation.

---

### A5 — Stability bonus / anti-churn in cost (port from HUNGARIAN_GREEDY)

**Observation.** `HungarianGreedyConfig` already documents `stability_bonus` (config.hpp:580-597) with a
detailed rationale: on **fast-replan maps (maze-B, ticks_per_call=5)** the Hungarian reshuffles pairs
every 5 ticks, robots never reach their waypoint, throughput drops. **`TopkHungarianGreedyConfig` has no
such knob.** Yet maze-B is our single biggest lookahead driver (+17.9 %) *and* its win is via churn, not
latency (service_ticks flat 785→788, §0.2) — strongly suggesting maze-B is churn-bound and a stability
term would compound the gain. `reassignment_rate` is a tracked metric (`motion_metrics`,
scheduler.reassignment_rate) to confirm.

**Idea.** Port `stability_bonus`: in `get_dist` (or as a cost adjustment in the matrix), subtract a bonus
when `t == robots[r].task_id` (the robot's previous desire), so the match prefers to keep an assignment
unless a clearly better one exists. For **free** robots this directly cuts churn; it is orthogonal to the
lookahead claim logic.

**Cost.** Low — `stability_bonus` is a known pattern; add the field + env parse + one branch in
`get_dist`. ~15 lines.

**Expected effect.** Targets maze-B and fast-replan tunnel scenarios (tunnel-2/4/8 have short paths,
frequent replans). Should reduce reassignment_rate and lift the fast-replan tail. +0.5-2 % on the
churn-bound subset.

**Confidence 7** — the mechanism is documented and shipped for the sibling scheduler; the open question
is interaction with lookahead claims (a claimed task changing hands looks like churn too — gate the
bonus to free robots first).

---

### A6 — Free-agent rebalancing tasks (the only honest anti-congestion lever)

**Why congestion-aware cost failed (and will keep failing).** §0.2: congestion_share is ~0.93 for
*every* scheduler because the cost function only chooses *which task*, and the resulting paths are the
planner's. Penalizing a task because its straight-line corridor is congested just makes the robot pick a
*different* task — the corridor is still congested by everyone else. GRAND's +10 % does **not** come from
penalizing task cost; it comes from **rebalancing free agents toward under-served regions** via min-cost
flow, then assigning locally.

**Idea (scheduler-side, light).** The scheduler can only assign *tasks*, but it can use task assignment
as a rebalancing tool: when a robot is in an over-dense region and the nearest tasks are all in the same
jam, bias it toward a (slightly farther) task whose *target* is in an under-occupied region — pulling
flow out of the jam. Concretely add a small term to `get_dist`:
`+ λ · region_occupancy[target_region(t)] − μ · region_occupancy[source_region(r)]`
over a coarse region grid (reuse `CongestionGreedyConfig::zone_size` machinery, config.hpp:558-561, which
already builds a zone grid). This is *destination-density* steering, not *path-congestion* steering — the
distinction is why it has a chance where the earlier attempt didn't.

**Cost.** High — needs a per-tick region-occupancy map (cheap: bucket robot positions) and careful tuning;
risk of fighting the planner's own guidance.

**Expected effect.** High variance. Could move the structural congestion that nothing else touches on
dense/rand, or could wash out like every prior congestion attempt. This is the highest-ceiling,
lowest-confidence idea.

**Confidence 4** — only because GRAND proves *rebalancing* (not cost-penalty) is the right frame; our
scheduler-only version is a weak proxy for their flow formulation. Treat as research, not a quick win.

---

### A7 — Absolute claim-budget cap (fulfill guard, subset of A2)

Standalone minimal version of A2's cap: hard `k_max` on eff_K regardless of pct
(`eff_K = min(eff_K, k_max)`), default 0 = unlimited (no-op). One line in cpp:127. Sole purpose: stop
fulfill's K=1000 explosion without touching the cross-map pct. Lower ceiling than A2 (no per-size shape)
but zero risk. **Confidence 7**, very low cost — ship alongside A2 as the conservative fallback.

---

### A8 — Two-pass marginal re-solve to reclaim dummy slack

**Observation.** The sparse Hungarian fills non-top-K pairs with `kDummyCost` (cpp:568). A robot whose
entire top-K is taken gets a dummy and falls to greedy fallback (cpp:621-638), which takes the *first
available* task in its `dp` row — not necessarily a globally good repair. `hungarian_assigned_dummy` is
tracked (stats) to size this.

**Idea.** For robots that ended on dummy/greedy, run one more sparse Hungarian over (those robots ×
still-free tasks) instead of independent greedy — a localized re-match that respects mutual constraints
among the leftover robots. Equivalent to a single LNS-style destroy/repair on the dummy set.

**Cost.** Medium (~50 lines), and the gain is bounded by how often top-K is exhausted — likely small on
rand (K=20, tasks plentiful), larger on dense small maps.

**Expected effect.** Small, +0.5-1 % on maps where dummy_share is high. Check the stat first; if
`hungarian_assigned_dummy / assigned` is <5 % the idea is dead.

**Confidence 5** — depends entirely on dummy_share, which I have not measured (no per-scenario stat in
the CSVs).

---

## Recommended sequence

1. **A3 + A1 together** (A3 fixes the cost the A1 margin compares on). This is the clean push past
   +5.6 %, lowest risk, highest confidence. One bench: pct=20 with `claim_margin ∈ {0,10,20,50}`,
   direction-correct head on.
2. **A2 (with `lookahead_base=1` first — zero code)** — confirm fulfill-safe and re-check cross-map.
   Fold A7 in as the cap.
3. **A5** — independent, cheap, targets the maze-B/fast-replan tail. Gate bonus to free robots.
4. **A4** — only after A1 lands; it reorders *which* claims, A1 decides *whether*.
5. **A6** — research track, separate from the throughput sprint.

## Adversarial notes / what could break these

- **A1 release re-pass**: releasing a claim mid-`solve` and re-greedy-assigning must not double-assign
  (the `validate()` invariant at cpp:245-258 must hold). Release ⇒ `task_to_robot[t]=kNoRobot` *before*
  the re-pass, and re-run the existing fallback guard. Empty case: if every claim is released, behaviour
  must equal pct=0 — assert that.
- **Variance**: A4/A8 claim ~1 %; that is *inside the noise floor* (§0.3). Do not accept on a single run.
- **A2 base switch**: `free_robots` at the moment `build_lookahead_pool` runs already includes... no — it
  is called before lookahead robots are appended (cpp:386 vs 178-179), and the comment at cpp:120-121
  confirms `free_robots`/`free_tasks` are the pre-lookahead counts. So base=1 = true free-slot count.
  Verified — safe.
- **Congestion (A6)**: highest risk of fighting the planner's TFLOW/guidance; could regress warehouse.
  Keep RANDOM_ONLY-gated per project convention.

## Sources

- RMCA / regret marginal cost: [Xu et al. 2022, arXiv 2110.14891](https://ar5iv.labs.arxiv.org/html/2110.14891),
  [Multi-Goal MAPD, arXiv 2208.01223](https://arxiv.org/pdf/2208.01223).
- 2024 LoRR winning scheduler (lookahead + reduced-makespan reallocation):
  [Ausdroid/unimelb, LoRR expo25](https://expo25.leagueofrobotrunners.org/resources/Ausdroid-unimelb.pdf).
- GRAND (rebalancing + min-cost flow, +10 % over 2024 winner):
  [arXiv 2512.03194](https://www.arxiv.org/pdf/2512.03194).
- Lifelong MAPD foundations (Token Passing): [Ma et al. 2017, arXiv 1705.10868](https://arxiv.org/abs/1705.10868).
