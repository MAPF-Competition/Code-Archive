# S-track scheduler — web research (MRTA + adjacent fields) → portable ideas

Lens: web research on multi-robot task allocation (MRTA) and adjacent fields
(online bipartite matching, min-cost flow, auctions, ride-hailing dispatch,
warehouse fleet management). Date 2026-06-28. RESEARCH ONLY — no code edited.

Grounded against our scheduler code, verified file:line:
- `solution/src/scheduler/dp_scheduler.cpp` (base pipeline: get_impl → before_solve →
  update → rebuild_dp → solve → finalize; `solve_greedy_heap` :289-336; `fallback_fill`
  :338-353; `rebuild_dp` parallel per-robot row sort :122-182).
- `solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.{hpp,cpp}` (flagship):
  `get_dist` cpp:90-111, `solve` cpp:895-960 (threshold gate cpp:911-918),
  `solve_greedy_heap` cpp:664-730 (incl. `greedy_regret_order` heap_key cpp:690-701),
  `solve_topk_hungarian` cpp:542-661, `hungarian_min_sum` JV cpp:471-539,
  `recompute_congestion` (scheduler-DHM, RANDOM-only gate) cpp:160-229, `refine` cpp:736-892.
- `default_planner/scheduler.cpp` (stock baseline we must beat): agent-first, sw=1,
  min-makespan over errand chain, never reassigns, hash-order iteration (:40-93).
- `solution/src/utils/config.hpp` kDefaults (lines ~2056-2137): topk `source_weight=5`,
  `threshold=2000`, `k=100`, lookahead off, `dhm_lambda=0`, `refine_iters=0`,
  `greedy_regret_order=0`, scheduler `mode=BACKGROUND`, `enable_reassign=true`,
  `reassign_cap=3000`, `bg_reassign_guard=6`.
- `solution/src/scheduler/scheduler_dispatch.cpp` reassign cap (sorts reassignable by
  ascending Manhattan, pins the CLOSEST `to_pin`, keeps the FARTHEST reassignable :83-89).

## The single most important external finding

**GRAND** — "Guidance, Rebalancing, and Assignment for Networked Dispatch" (arXiv
2512.03194, Dec 2025) — explicitly reports **"+up to 10% throughput over the 2024
League-of-Robot-Runners winning scheduler"** on the LoRR benchmark, within the 1 s
budget. This is almost certainly the algorithm class our competitor is using (or a
direct descendant). Its pipeline is a **three-stage decomposition**:

1. **Guidance** — a GNN policy (trained by RL) outputs a *desired distribution of free
   agents over an aggregated (region-coarsened) warehouse graph*. I.e. "how many idle
   robots SHOULD be in each region" given current demand/topology.
2. **Rebalancing** — that desired distribution is turned into *region-to-region agent
   movement via a minimum-cost flow* (optimal-transport between current and desired
   region occupancy).
3. **Assignment** — *small, decoupled local assignment problems (min-cost flow /
   bipartite matching) per region*, kept consistent with the rebalancing flow.

The crucial transferable insight (independent of the RL part, which we cannot train /
ship): **the competitor does NOT score each (robot,task) in isolation. It first
decides a spatial TARGET distribution of agents, then assigns locally to realize it.**
This is the mechanism our `get_dist` (cpp:90-111) structurally lacks — every pair is
scored against a static HM with no notion of "is this region over-subscribed / behind a
chokepoint." On orz (chokepoint game map) and warehouse (shared endpoint rows) that
blindness is exactly the gap (our `02_orz_gap.md` H1, `03_warehouse_gap.md` H2).

The good news: **the assignment stage of GRAND is off-the-shelf min-cost flow /
bipartite matching** — we already have a JV Hungarian (cpp:471-539). The RL guidance is
the hard part, but a **training-free, demand-driven desired distribution** plus a flow /
load-balancing penalty captures most of the structural benefit (see ideas A, B, F).

Sources:
- GRAND, arXiv 2512.03194 — https://www.arxiv.org/pdf/2512.03194 (abstract confirms
  3-stage GNN-guidance → min-cost-flow rebalance → local ILP, +10% over 2024 winner,
  ≤500-agent LoRR benchmark, 1 s budget).
- Flow-Based Integrated Assignment & Path-Finding for Mobile Robot Sorting Systems,
  arXiv 2303.04070 — min-cost flow assignment with delay function gives **+10–20%
  throughput vs zoning/random** in a warehouse. Confirms flow-balanced assignment is the
  warehouse win.

---

## Literature → mechanism map (what each field offers, and our gap it hits)

### 1. Online bipartite matching: Balance / Water-Filling (1−1/e optimal, training-free)
Kalyanasundaram & Pruhs "Balance" (a.k.a. Water-Filling / Water-Level): when matching a
stream of online vertices to offline vertices, **always match to the LEAST-loaded
eligible offline vertex**; this gives the optimal 1−1/e competitive ratio for online
(fractional / b-)matching, strictly beating greedy's 1/2.
- Sources: "Fully Online Matching II: Beating Ranking and Water-filling" arXiv 2005.06311;
  Vazirani online-matching notes https://ics.uci.edu/~vazirani/Ch4.pdf;
  edge-weighted survey https://ics.uci.edu/~ttrbst/edge_weighted_online_matching.pdf.
- **Map to us:** our `solve_greedy_heap` (cpp:664-730) is *pure greedy* (edge-first
  nearest, the 1/2-competitive baseline). The Water-Filling principle = penalize
  assigning yet another robot into an already-crowded *region/endpoint*. This is the
  principled, **no-training** version of GRAND-style load balancing, implementable as a
  load term in `get_dist` / a re-priced heap. Directly hits orz + warehouse. NOTE the
  edge-weighted caveat: "no constant-competitive online edge-weighted matching exists" —
  so use the load penalty as a *regularizer on top of distance*, not a replacement.

### 2. Sequential single-item (SSI) auctions — marginal-cost / regret bidding (Koenig)
SSI (Koenig, Tovey, Zheng 2006-07): assign tasks one at a time; each robot bids the
**marginal cost** of adding the task to its current bundle; winner = lowest bid. Regret
clearing = assign the task with the largest (2nd-best − best) bid gap first.
- Sources: "The power of sequential single-item auctions" (AAAI 2006); "Evaluating SSI
  for Dynamic Task Allocation" Springer 10.1007/978-3-642-17432-2_51; SSI improvements
  ScienceDirect S0921889018306663.
- **Map to us:** the regret-clearing order is *exactly* our existing-but-untested
  `greedy_regret_order` flag (cpp:690-701, default 0). The literature says regret order
  beats nearest-first when tasks are contested (few good robots per task) — the warehouse
  endpoint-cluster case. This is the most-cited guess for the competitor's *assignment*
  layer and is a ~free A/B for us (idea C).

### 3. Regret-based Marginal Cost Assignment (RMCA) — coupled MAPD
Liu/Ma et al. "Integrated Task Assignment and Path Planning for Capacitated MAPD"
(arXiv 2110.14891): RMCA picks the next task by **max regret** (best−2nd-best marginal
insertion cost) and assigns to lowest-marginal-cost robot, with an **anytime improvement
loop** (random reassign / remove-poor / redistribute) refining the matching.
- **Map to us:** (a) regret order → our `greedy_regret_order`. (b) the anytime
  improvement loop ≈ our `refine` (cpp:736-892, REPLACEMENT+SWAP, default off). RMCA's
  evidence: anytime refine "improves solutions substantially." We have refine but never
  ran it on S-track (idea D). NB scalability caveat from the literature: RMCA times out
  ≥500 agents → on our N=4000-10000 maps only the *order* (O(1) regret) transfers, not
  the full per-task insertion re-solve.

### 4. Ride-hailing / order-dispatch — batched matching + spatial balance
The closest *operational* analog to "assign N robots ↔ M tasks each tick under a budget."
- Batched bipartite matching over short windows + Hungarian/auction beats myopic
  nearest-driver (matching-time-interval RL, TR-Part-C S0968090X21002527).
- **Bipartite splitting theorem** (SplitMatch / "Combinatorial Optimization Meets RL",
  ResearchGate 356114376): *global bipartite matching = union of independent
  sub-bipartite matchings when a spatial-separation condition holds.* This is the
  theoretical license for **zone-decomposed Hungarian** — run exact matching inside
  spatial cells in parallel instead of one greedy heap (idea E).
- BMG-Q (arXiv 2501.13448): localized bipartite-match graph + global ILP coordinator —
  same "local matching, global consistency" shape as GRAND.
- Spatial repositioning of idle vehicles toward demand reduces wait (rebalancing LP,
  AMoD city-scale arXiv 1902.10676; constraint matrix is totally unimodular → integral).
- **Map to us:** batched-matching-beats-greedy validates that on the big maps where we
  *degrade to greedy heap* (orz/fulfill/iron, N≥threshold) we are leaving matching
  quality on the table; the splitting theorem says we can recover it cheaply by zones.

### 5. Min-cost flow assignment + idle-robot rebalancing (warehouse fleet)
- Flow-based warehouse sorting (arXiv 2303.04070): model the warehouse as a flow network
  with an approximate *delay function* on edges (congestion!), solve min-cost flow →
  **+10–20% throughput vs zoning/random**, robust to demand-estimate error.
- Pod-repositioning / deadhead-reduction (arXiv 1810.05514): the cost of a fleet is
  dominated by *empty return trips*; assigning the next task to minimize where the robot
  *ends up empty* matters.
- **Map to us:** (a) the delay function = a congestion term we lack. (b) deadhead =
  endpoint-aware assignment → our lookahead pool (cpp:232-294) / a finishing-position
  term. Both hit warehouse + iron.

---

## Why these attack OUR specific gaps (from the 2026-06-28 eval data)

- **orz −0.480 (biggest)** and **warehouse**: both are congestion/flow problems the
  stock planner cannot fix (it routes fixed goals, `default_planner/planner.cpp` takes
  `goal_locations.front()` and only FW+PIBT-routes). The competitor's GRAND-style
  region rebalancing + load-balanced local assignment is the mechanism. Our levers:
  load/flow-balanced cost (A/F), zone-decomposed Hungarian (E).
- **fulfill-A −0.116 / fulfill-C −0.054 (we LOSE to stock)**: stock is agent-first sw=1,
  no reassign; we are edge-first sw=5 in greedy regime + BG/reassign churn the stock
  planner can't absorb (`03_warehouse_gap.md` H1). Cheap recovery: greedy-regime sw,
  S-track reassign-off (idea G, the cheapest highest-confidence win).
- maze-B / room-A / room-B (we lose to competitor): small-N → Hungarian *does* run;
  here matching quality + refine + regret help (C/D), and Water-Filling on corridors.

---

## Ideas (ranked, each tied to code + a map + a literature source)

### A. Water-Filling / load-balanced cost penalty in the greedy regime (default-off)
The principled, training-free core of GRAND's load balancing. Maintain a coarse
`region_load[zone]` over the map (e.g. the partition-graph we already have for the
PartitionDynamicHeuristicMatrix, or a simple WxH/cellsize grid built once). As the
greedy heap (`solve_greedy_heap` cpp:664-730) assigns robots, *increment* the load of
the zone(s) of the assigned task's pickup/dropoff, and add
`load_weight · region_load[zone(target)]` to `get_dist` for subsequent candidates, with
**lazy re-push of the heap entry when its zone load changed** (the same stale-key
re-push pattern already in the heap loop cpp:719-724). `load_weight=0` → byte-identical.
Unlike the deleted straight-line CongestionGreedyScheduler (zones-by-Bresenham ignored
walls — that's why it was killed 2026-06-19), this counts load at the *endpoint cells*
(pickup/dropoff), which are real graph cells, not interpolated — sidesteps the
wall-ignoring bug. Gate to large maps via N≥threshold (allowed regime split) so small-N
Hungarian is untouched. Targets: orz, fulfill-A/B/C, iron. Literature: Balance/
Water-Filling 1−1/e (arXiv 2005.06311), GRAND rebalance, flow-warehouse +10-20%
(2303.04070).

### B. Demand-aware desired-occupancy bias (training-free GRAND guidance proxy)
GRAND's RL guidance just answers "where should idle robots be?" A training-free proxy:
compute, per region, `task_density[zone]` = count of free-task endpoints in that zone
(we already iterate task endpoints in `recompute_congestion` cpp:181-196 and
`build_task_caches`). Bias assignment so a robot finishing in / passing through a
task-dense region is preferred (subtract a small `density_bonus·task_density[zone(end)]`
from cost), pulling the fleet toward where future work is — the deadhead-reduction
lever (pod-repositioning arXiv 1810.05514). Default weight 0. This is cheaper than A
(no per-assignment re-push; static per-tick field) and complements it. Targets:
warehouse (endpoint clustering), iron. Honest risk: orz task spatial clustering
unverified (`02_orz_gap.md` H6 open).

### C. Regret-ordered greedy on S-track — test the existing flag (≈free)
`greedy_regret_order` (cpp:690-701) already implements SSI/RMCA regret clearing: a
robot whose best task is much better than its 2nd-best is served first so a robot with
many equivalent options doesn't steal it. It is the most-cited literature guess for the
competitor's assignment order (SSI Koenig 2006; RMCA 2110.14891) and has **never been
benchmarked on S-track** (`04_strack_history.md` Part F #4). Pure A/B
`LORR_TOPK_HUNGARIAN_GREEDY_REGRET_ORDER=0/1` on all large maps (orz/fulfill/iron/bos).
Zero new code. Targets: all greedy-regime maps; literature says biggest where tasks are
contested (warehouse endpoints).

### D. Run the existing bounded refine on S-track (RMCA anytime improvement)
`refine` (cpp:736-892) is exactly RMCA's anytime-improvement loop (REPLACEMENT + SWAP,
strictly SUM-decreasing). RMCA reports anytime refine "improves solutions
substantially." Default `refine_iters=0` → never tested on S-track. Sweep
`LORR_TOPK_HUNGARIAN_REFINE_ITERS={1,2,4}`, `_REFINE_K`. On the stock planner the
scheduler has slack budget on small/medium maps (returns fast → planner gets the rest,
but refine is cheap), so this is low-risk. Targets: maze-B, room-A/B (small-N where
matching quality matters most). Literature: RMCA 2110.14891 anytime loop.

### E. Zone-decomposed Hungarian for N≥threshold (bipartite splitting theorem)
Today on orz/fulfill/iron (N≥2000) we drop to pure greedy heap — the Hungarian is dead
code there (`02_orz_gap.md` §1). The bipartite-splitting theorem (SplitMatch,
ResearchGate 356114376) says global matching = union of independent local matchings when
robots/tasks separate spatially. Partition free robots+tasks into spatial cells (each
N_cell ≪ threshold), run our existing `hungarian_min_sum` (cpp:471-539) inside each cell
**in parallel** (we already have `launch_threads`, used in `rebuild_dp` cpp:150). Gives
near-optimal *local* matching AND naturally localizes assignment so cross-chokepoint
demand drops out — both the matching-quality and the congestion win in one. Higher
effort; new code. Default-off (flag → falls back to current greedy heap). Targets:
orz, fulfill, iron. Literature: SplitMatch bipartite-splitting; GRAND "small local
assignment problems"; batched-matching-beats-greedy (TR-C S0968090X21002527).

### F. Region-rebalancing min-cost-flow layer (closest GRAND port, no RL)
The most faithful (and heaviest) port: build the aggregated region graph; set desired
region occupancy = proportional to `task_density[zone]` (training-free proxy for the GNN
output, idea B); solve one **min-cost flow** from current free-robot region occupancy to
desired occupancy (totally-unimodular → integral, AMoD arXiv 1902.10676); the flow tells
each region how many robots to "send" where; then do local assignment (our Hungarian /
greedy) biased to realize those flows. This is GRAND minus the learned guidance. Default
off. Highest ceiling (it is literally the competitor's structure) but highest risk /
effort and must fit the 1 s budget at 10000 agents (GRAND itself only validated ≤500
agents — scaling to fulfill/iron is the open question). Targets: orz, all warehouse.
Literature: GRAND 2512.03194; flow-warehouse 2303.04070; rebalancing LP 1902.10676.

### G. (Confirmed-by-literature, but a tuning idea not new web tech) greedy-regime sw + S-track reassign-off
Not a new web method — but the SSI/marginal-cost literature confirms *why* it matters:
sw=5 over-weights "nearest to a pickup" over "who finishes the whole task soonest"
(marginal completion cost), which SSI bids on. Stock uses sw=1 agent-first and beats us
on fulfill-A/C. Cheapest highest-confidence recovery (covered in our own docs; included
here only because the literature lens explains the mechanism). Targets: fulfill-A/C
regress. Already in `strack_gap_analysis.md` §6 — defer to the code-lens agents.

---

## Explicit dead-ends to NOT re-propose (from history)
- **Pairwise congestion cost in get_dist via straight-line zones** — deleted 2026-06-19,
  zones-by-Bresenham ignored walls (`04_strack_history.md` PART D CONGESTION_GREEDY row;
  `02_orz_gap.md` §7). Idea A explicitly avoids this by counting load at real endpoint
  cells, not interpolated path zones.
- **Global queue_depth≥2 pre-claim** — data-rejected (over-reservation; one-task-per-agent
  framework constraint). Dead as default.
- **Global offset_weight>1** — net negative (map-family tradeoff only).
- **Synchronous reassign on DEFAULT planner** — budget collapse; only viable in BG.
- **Raising threshold to force full Hungarian on warehouse** — anytime-truncation
  degrades it to greedy anyway + JV cost explodes (`03_warehouse_gap.md` §1d). Idea E
  (zone-decomposed) is the correct way to get Hungarian on big N, NOT a higher threshold.
- **RL / GNN guidance (GRAND's stage 1 as-is)** — we cannot train or ship a learned
  policy on eval. Ideas B/F use a training-free demand-density proxy instead.

## Honest confidence / what I did not verify
- GRAND = our competitor: inferred (it explicitly beats the 2024 winner by 10% with the
  exact "spread agents across regions then assign locally" structure the competitor's orz
  3× advantage implies). Not proven; the competitor could use a simpler load-balanced
  greedy (which is idea A anyway).
- GRAND PDF body was zlib-compressed/unextractable; details (region granularity, exact OT
  formula) are from the abstract + the flow-warehouse companion paper. Region size for our
  maps is unknown — would need tuning.
- Water-Filling's 1−1/e is for the abstract online model; the edge-weighted caveat (no
  constant-competitive algo) means the load term must be a *regularizer*, not the whole
  objective. I treat it as such in idea A.
- Whether orz tasks cluster spatially (idea B/F payoff) is unverified (`02_orz_gap.md` H6).
