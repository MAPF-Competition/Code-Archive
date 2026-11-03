# S-track competitor reverse-engineering (lens: "what algorithm class is the competitor running?")

Research date: 2026-06-28. Author: competitor-RE agent (research-only, no code changes).
Source of truth = code (file:line verified) + LoRR public writeups (fetched PDFs).
Every code claim below was opened and read this pass.

---

## 0. The single most important discovery (changes the whole framing)

**The GRAND paper's "LoRR WINNER" baseline IS our own 2024 entry.** The 2024 LoRR
task-scheduling winner is team **"No Man's Sky" = Yukhnevich & Andreychuk, "Enhancing
PIBT via multi-action operations"** (expo25.leagueofrobotrunners.org/resources/No-Man-Sky.pdf).
This is the same authors as this repo (Straple; user egorvyukhnevich@gmail.com). GRAND
(arXiv 2512.03194) cites it as ref [14] and calls it *"the winning 2024 scheduler
leveraging refined greedy priorities."*

Their scheduler, quoted verbatim from the writeup:

> "For each agent r, we maintain Pool(r) = {⟨distance(r, task), task⟩ | task ∈ Tasks} —
> an array of (distance, task) pairs, sorted by the distance from agent r to each task.
> Each agent r prefers to take the first task from its array Pool(r). ... we insert the
> first element from each agent's pool into a heap and assign tasks by prioritizing
> agents with the shortest distance to their chosen task. If an agent cannot take its
> preferred task because it has already been assigned to another agent, the next most
> preferred task from its pool is added to the heap. This process continues until all
> agents have been assigned tasks."

**This is byte-for-byte our `solve_greedy_heap`** (`topk_hungarian_greedy_scheduler.cpp:664-730`
and `dp_scheduler.cpp:289-336`): push `(dp[r][0], r, 0)` per free robot, pop global-min,
assign, advance pointer. The 2024-winning scheduler is *edge-first nearest greedy with
`source_weight=1`* — i.e. **exactly what we already ship** (modulo sw). Their key sentence:

> "all our attempts to implement a more complex solver, such as a parallelized version of
> the classical Hungarian method, were unsuccessful. ... We believe that the lack of
> improvement from more complex procedures is due to the imperfect estimation of actual costs."

**Implication:** the scheduler is NOT where the 2024 grand-prize win came from. The win came
from the **EPIBT planner + LNS + graph guidance + the "disabling agents" trick** — all of
which are *forbidden on S-track* (stock planner/executor forced) EXCEPT the disabling-agents
idea, which is implementable scheduler-side (see Idea `idle-throttle`).

So the **current eval competitor that beats us 3x on orz is NOT the 2024 winner** (= us).
It is a **different, newer entrant** on the present S-track epoch. We must infer *their*
class from the per-map signature, not from our own old writeup.

---

## 1. The competitor's per-map signature (from the brief, eval 2026-06-28)

| Map | stock | our #14 | competitor | comp−stock | comp−ours | what it tells us |
|---|---|---|---|---|---|---|
| orz | 2947 | 2825 | **8586** | +5639 (2.9×) | +5761 | competitor does something **stock cannot** → not just "greedy tuned" |
| maze-B | 143 | 161 | 212 | +69 | +51 | exact small-N matching (Hungarian/optimal) |
| room-A | 287 | 315 | 434 | +147 | +119 | small-N matching |
| room-B | 358 | 538 | 607 | +249 | +69 | small-N matching |
| fulfill-A | 11060 | 8370 | 12093 | +1033 | +3723 | beats stock modestly; we self-harm |
| fulfill-B | 18871 | 21563 | 28070 | +9199 | +6507 | big warehouse gain |
| fulfill-C | 5584 | 4642 | 6248 | +664 | +1606 | beats stock; we self-harm |
| rand-A | 5609 | 6817 | 7720 | +2111 | +903 | matching + reassign |
| iron | 15490 | 17171 | **14692** | −798 | −2479 | **competitor LOSES to stock** here; we win |
| maze-A | 83 | 137 | 114 | +31 | −23 | **we beat them** |
| bos | 6535 | 7599 | 7378 | +843 | −221 | **we beat them** |

Two diagnostic facts that constrain the hypothesis space hard:

1. **The competitor LOSES to stock on iron (14692 < 15490) and loses to us on iron/maze-A/bos.**
   This rules out a *uniformly dominant* method (a perfect global matcher would not regress on
   iron). It points to a method that is **strong on chokepoint/warehouse congestion but pays a
   cost on the biggest/loosest map (iron, N=10000, low density)** — consistent with a
   congestion-/flow-aware assignment whose overhead or spreading *hurts* when there is no
   congestion to fight (iron is the one map where spreading is wasted).

2. **orz is 2.9× while stock≈ours.** Both stock (`default_planner/scheduler.cpp`, sw=1
   agent-first) and ours (`solve_greedy_heap`, sw=5 edge-first) are **congestion-blind** and
   both land ~2900. The competitor reaches 8586 *with the same fixed-goal stock planner*. The
   stock planner takes `goal_locations.front()` as a hard goal and only congestion-routes
   (Frank-Wolfe + PIBT, `default_planner/planner.cpp`); it **cannot re-pick destinations**
   (verified: `02_orz_gap.md` §4). Therefore the only lever that can 3× orz under a fixed-goal
   planner is **the assignment choosing less-congested goals / spreading demand across
   chokepoints / withholding agents from the chokepoint** — i.e. a *congestion-aware or
   load-balancing scheduler*, OR *aggressive reassignment*, OR *agent throttling*.

---

## 2. Public LoRR scheduler approaches (cross-check) — what actually exists

### 2a. 2024 TS winner "No Man's Sky" (= us): nearest-greedy heap, sw≈1, NO congestion.
Already dissected above. **We already have this** (`solve_greedy_heap`). Not the competitor.

### 2b. GRAND's three baselines (arXiv 2512.03194, Sec VII) — direct numbers on LoRR warehouse.
- **GREEDY** (LoRR default) — agent-first nearest, no reassign. = `default_planner/scheduler.cpp`.
- **LoRR WINNER** [14] — "refined greedy priorities" = our heap. **= us.**
- **G-OPT** — *"a global minimum-cost matching between all free agents and available tasks,
  where edge costs are shortest-path distances ... solved via the Hungarian method."*
  This is **exactly our `solve_topk_hungarian` / `HungarianGreedyScheduler`** (full bipartite
  min-sum). **Key data point (Table I, 200 agents):** with reassignment G-OPT=19781 vs
  WINNER=18752 vs GREEDY=16952; **without reassignment** G-OPT=16554 < WINNER=12990... wait,
  re-reading: *without* reassign GREEDY=12372, WINNER=12990, G-OPT=16554; *with* reassign
  GREEDY=16952, WINNER=18752, G-OPT=19781. So **G-OPT (global Hungarian) does help over greedy
  (16554 vs 12372 = +34% without reassign)**, and **reassignment is worth +30–37% on top for
  ALL methods.** GRAND itself = 17916/20752 (best), via learned guidance + min-cost-flow
  rebalancing + local ILP.
- **Critical GRAND finding (Table II):** higher throughput "does not arise from merely
  dispatching the nearest free agents. Instead, agents complete assigned tasks faster under
  our TS policy, pointing to reduced congestion." GRAND/WINNER cut planner conflicts by 20–23%
  vs greedy. **So the scheduler's job, to win, is to reduce downstream congestion — even a
  pure-heuristic scheduler's edge over greedy is a congestion effect.**

### 2c. Melbourne runner-up "Ausdroid" (expo25 .../Ausdroid-unimelb.pdf) — the smoking gun for orz/warehouse.
Their scheduler (Algorithm 1, quoted): greedy nearest-makespan **+ iterative reassignment**:

> "Our approach supports dynamic task reallocation whenever an alternative agent can complete
> a task with a reduced makespan. This iterative process continues until all agents are
> assigned unique tasks or a predefined time limit is reached."

Their scheduler is greedy with `is_taken`-aware reallocation: `free agents = agents without
assigned tasks AND agents with UNOPENED tasks` (idx_next_loc==0). **Their ablation Table 1,
on the DEFAULT PIBT planner (= S-track conditions):**

| map | default greedy (no reassign) | + Reallocation | + turn-cost heuristic |
|---|---|---|---|
| random | 8405 | **10035 (+19.4%)** | 10029 |
| city | 3556 | **4188 (+17.8%)** | 4309 |
| **game (brc202d, chokepoint)** | 3613 | **4679 (+29.5%)** | 4786 |

**This is the single best public evidence for the competitor's orz gain.** On the *Game*
chokepoint map under the *DEFAULT planner*, pure reassignment (greedy→reallocate-if-closer)
buys **+29.5%**. They also note: *"using a more accurate heuristic that considers turning
actions does not lead to a significant performance improvement ... actual map distance alone
is already a sufficiently effective heuristic."* → the cost metric is NOT the lever;
**reassignment is.**

Note: +29.5% would take our 2825 → ~3658, NOT to 8586. So reassignment alone is necessary
but not sufficient for the 3× on orz; the competitor likely **stacks reassignment +
congestion-spreading + (probably) agent throttling on the Game map**, exactly the No-Man's-Sky
"disabling agents on the Game map" trick but driven by the scheduler.

### 2d. Congestion-prediction runner-up (GRAND ref [13]) — "Adaptive Congestion-Based
Algorithms for Multi-Goal Task Assignment and Path Finding," Gao, Ding et al., LoRR Expo 2025.
GRAND describes it as *"a runner-up based on congestion prediction."* I could not fetch the
full PDF (non-archival expo paper, not indexed), but its existence confirms the strongest
public S-track competitor explicitly **predicts congestion and assigns tasks to avoid it.**
This is the most likely class of the current eval competitor that 3×'s orz.

---

## 3. Ranked hypotheses for the CURRENT eval competitor (most → least probable)

### H1 (most probable) — Greedy + AGGRESSIVE REASSIGNMENT, congestion-spread tie-break.
Evidence: Ausdroid +29.5% on Game/DEFAULT-planner from reassignment alone; GRAND +30–37%
from reassignment across all methods; reassignment is the one lever proven to work *under the
fixed-goal stock planner*. The competitor likely reassigns every tick to the closest-makespan
free agent (continuously re-matching the whole free pool), which under a fixed-goal planner
means agents constantly retarget to the *currently* cheapest task — and on a chokepoint map
this naturally pulls agents off congested goals onto reachable ones. **We have reassign
infra** (`scheduler_dispatch.cpp:205-292`, `enable_reassign`, `reassign_cap`) but it is tuned
for the EPIBTX combined-track and **measured as a net LOSS on warehouse under DEFAULT planner**
(`03_warehouse_gap.md` §3; #35=5.295 < #14=5.310). The gap: our reassign churns goals the
stock planner can't absorb; the competitor's is either gentler (margin-gated) or paired with
spreading. **This is the highest-value direction: make reassign *help* under the stock planner.**

### H2 (probable, the orz elephant) — Congestion-/flow-aware assignment (spreading).
Evidence: GRAND ref [13] is literally "congestion prediction" scheduling; GRAND's own thesis
is that scheduler wins = congestion reduction; orz 3× under fixed-goal planner is only
explicable by demand-spreading. Mechanism: cost(r,t) += penalty for sending a robot through /
toward already-loaded cells/corridors, so the heap stops piling agents behind one chokepoint.
**The competitor's iron REGRESSION (−798 vs stock) is the tell:** a spreading penalty that
helps orz/warehouse *hurts* on iron (N=10000, low density, no congestion to fight) — exactly
the failure mode of a congestion term with no N/density gate. We had a `CongestionGreedyScheduler`
(deleted 2026-06-19, straight-line zones ignored walls) and a **scheduler-DHM still in the
tree** (`recompute_congestion` in `topk_hungarian_greedy_scheduler.cpp:160-229`,
`DynamicHeuristicMatrix::recompute` `dynamic_heuristic_matrix.cpp:167+`) — a movement-heatmap-
weighted Dijkstra distance, currently **gated RANDOM-only and default-off** (`dhm_lambda=0`,
`dhm_random_only=true`, config.hpp:2069-2074).

### H3 (probable, small maps) — Exact Hungarian / global min-cost matching (G-OPT).
Evidence: competitor wins maze-B/room-A/room-B (small N), the regime where exact min-sum
beats greedy (GRAND: G-OPT 16554 vs greedy 12372 without reassign). **We already run Hungarian
for N<threshold=2000** (`solve():911-918`), so on room/maze (N≤200) we *are* doing top-K
Hungarian. The competitor's small-map edge is then likely *Hungarian + reassignment* (we have
Hungarian but reassign is off on the S-track submission). Closing small maps ≈ enabling a
warehouse-safe reassign that also fires on small maps.

### H4 (plausible, orz-specific) — Agent throttling / "disabling agents."
Evidence: No-Man's-Sky writeup explicitly disabled all but n=2500 closest-to-target agents on
the Game map to cut chokepoint crowding (+throughput). A scheduler can replicate this *without
touching the planner*: assign tasks to only the k agents best-positioned to serve them and
leave the rest task-less (-1 → stock planner parks them). On orz this directly relieves the
chokepoint the same way. **No precedent in our scheduler code** (grep: no idle/disable/withhold
logic in `solution/src/scheduler/`). Cheap to add, reversible (cap = N → no-op).

### H5 (less likely) — Learning-based (GNN/RL) guidance like GRAND.
GRAND itself is +10% over the 2024 winner but needs 24h training + per-instance policy + GPU;
unlikely for a competition S-track entry and out of scope (no map_type dispatch, no learned
component infra here). Rule out as a *replication target*; its *mechanism* (push free-agent
mass toward task-rich/low-congestion regions) is captured by H2.

---

## 4. Why our flagship under-performs on exactly the maps the competitor wins (code-verified)

1. **On all 6 big maps (bos/orz/fulfill-A/B/C/iron) the "Hungarian" never runs.**
   `solve():911-918` gates Hungarian behind `n_free_robots < threshold=2000` (config.hpp:2057).
   N≥2000 every tick on big maps → `solve_greedy_heap` (edge-first, sw=5) only. The
   Jonker-Volgenant code (`hungarian_min_sum:471-539`) and sparse top-K (`solve_topk_hungarian
   :542-661`) are **dead code on every map where we have the gap.** Verified.

2. **`get_dist` is congestion-blind** (`topk_hungarian_greedy_scheduler.cpp:90-111`):
   `dist = source_weight·dist(robot→wp0) + task_metric[t]`, static HM, each (r,t) scored in
   isolation. No path-overlap / corridor-load term. Verified.

3. **`source_weight=5` in the greedy regime** (config.hpp:2056) over-weights "nearest to a
   pickup" vs "who finishes the whole task soonest." Stock + the 2024 winner both use sw=1.
   This is plausibly *why we LOSE to stock on fulfill-A (−2690) and fulfill-C (−942)* — our
   greedy regime is a worse greedy than stock's. Verified config; A/B never run on S-track.

4. **Our reassign is a net loss under the stock planner** (`03_warehouse_gap.md`, #35<#14).
   Verified by submission history. The mechanism (`scheduler_dispatch.cpp:745-840`): BG worker
   optimizes a stale snapshot and delta-applies a different goal set each window; stock PIBT
   can't absorb the churn. The competitor's reassign must be gentler/margin-gated.

---

## 5. Concrete "replicate it" plans (per hypothesis) → see structured ideas

For each leading hypothesis I give a build + A/B. All are single-scheduler-class, no map_type
if/else (N-regime and RANDOM-only env-gate are allowed), reversible/default-off.

- **H1 reassign-that-helps-stock** → `reassign-margin-gate` + `reassign-sync-stock`:
  add a hard min-improvement margin (only reassign if new task is ≥Δ closer than current),
  and make the S-track default a *synchronous, reassign-on-with-margin* config instead of the
  combined-track BG+reassign that regresses. A/B: `LORR_SCHEDULER_REASSIGN=1` +
  `LORR_SCHEDULER_MODE=DEFAULT` + new `claim_margin` sweep on orz/fulfill/rand vs #14.

- **H2 congestion-spread** → `dhm-strack-on` (revive the existing scheduler-DHM for S-track,
  ungate from RANDOM-only, N-gate it so iron is excluded) + `endpoint-load-penalty` (a cheap
  O(zones) per-tick endpoint-load term folded into `get_dist`, default weight 0). A/B:
  `LORR_TOPK_HUNGARIAN_DHM_LAMBDA` sweep on orz/fulfill with `MODE=DEFAULT`.

- **H3 Hungarian-on-big-maps** → `regret-greedy-strack` (turn on the existing
  `greedy_regret_order` flag, never benched on S-track) as a cheap proxy for global matching;
  and/or `zone-hungarian` (decompose big-N into spatial zones each < threshold, run honest
  Hungarian per zone). A/B: `LORR_TOPK_HUNGARIAN_GREEDY_REGRET_ORDER=1` on all maps vs #14.

- **H4 throttling** → `idle-throttle` (assign tasks to only the k best-positioned agents on
  chokepoint/dense maps via an N/occupancy gate, leave the rest -1). A/B: sweep active-agent
  cap on orz.

- **H1+sw** → `greedy-regime-sw1` (separate `source_weight` for the N≥threshold greedy branch,
  default 5, large-regime→1 to match stock + the 2024 winner). Cheapest, highest-confidence
  recovery of the fulfill-A/C self-inflicted loss.

---

## 6. Honest confidence / what I did NOT verify

- **Verified in code (file:line read this pass):** `solve_greedy_heap` == the 2024 winner's
  heap; threshold gate ⇒ greedy-only on big maps; `get_dist` has no congestion term; sw=5
  default; reassign infra + cap + BG delta-apply; scheduler-DHM `recompute` exists and is
  movement-heatmap-weighted, gated RANDOM-only/default-off; movement-heatmap is filled
  *execution-side* (`movement_heatmap.hpp:9-26`) — **caveat: on S-track the stock executor
  runs, so whether the heatmap gets populated at all under the stock executor is UNVERIFIED**
  (it may be empty → DHM no-op on S-track; this is a real feasibility risk for H2 ideas and
  must be checked before relying on the existing DHM).
- **Verified in literature (PDFs fetched):** 2024 TS winner = our own greedy heap (No-Man's-Sky
  writeup); Ausdroid reassignment +29.5% on Game under DEFAULT planner; GRAND's reassignment
  +30–37% and "scheduler win = congestion reduction"; congestion-prediction runner-up exists.
- **NOT verified:** the *current* eval competitor's actual algorithm (inferred from per-map
  signature + public LoRR approaches, not from their code); that the 8586 orz figure is the
  same competitor across maps; the exact magnitude any single idea yields on our eval maps.
- **Correction to prior docs:** `improve.md:83-84` guesses the competitor is "MULTI_GREEDY or
  CONGESTION_GREEDY." Refined: the *2024 winner* is plain nearest-greedy (= us); the *current*
  competitor is most-probably **greedy + aggressive reassignment + congestion-spreading**
  (H1+H2), with agent-throttling (H4) likely on orz specifically. RMCA/regret (`04_strack_history.md`
  PART F #4) is a *cheap proxy* worth testing but the literature points to reassignment +
  congestion as the dominant levers, not regret ordering per se.

---

## 7. Sources

- GRAND: Guidance, Rebalancing, and Assignment for Networked Dispatch in MAPF (Gaber, Alharbi,
  Gammelli, Zardini), arXiv 2512.03194 — characterizes 2024 TS winner [14], G-OPT, GREEDY;
  Tables I/II reassignment + congestion data.
- No Man's Sky (2024 LoRR winner, = this team): Yukhnevich & Andreychuk, "Enhancing PIBT via
  multi-action operations," expo25.leagueofrobotrunners.org/resources/No-Man-Sky.pdf (also
  arXiv 2511.09193) — verbatim scheduler = nearest-greedy heap; "disabling agents" on Game map.
- Ausdroid/Melbourne runner-up: Shen, Guo, Ip, Hu, Xu, Zhang, "Scalable Online MAPF: Hybrid
  with Adaptive Scheduling and Conflict-Minimizing CBS," expo25.leagueofrobotrunners.org/
  resources/Ausdroid-unimelb.pdf — reassignment ablation +29.5% on Game/DEFAULT planner.
- Congestion runner-up: Gao, Ding et al., "Adaptive Congestion-Based Algorithms for Multi-Goal
  Task Assignment and Path Finding," LoRR Virtual Expo 2025 (GRAND ref [13]).
- Code: `solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.{cpp,hpp}`,
  `dp_scheduler.cpp`, `scheduler_dispatch.cpp`, `greedy/{greedy,multi_task_greedy}_scheduler.cpp`,
  `environment/{dynamic_heuristic_matrix,movement_heatmap}.{cpp,hpp}`, `utils/config.hpp:2047-2141`,
  `default_planner/scheduler.cpp`.
