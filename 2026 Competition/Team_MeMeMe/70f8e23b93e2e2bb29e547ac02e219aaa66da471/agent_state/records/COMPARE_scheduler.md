# COMPARE_scheduler.md — Scheduling-track mechanism source (RUN 8)

Purpose: the academic + competition grounding for the LoRR **Scheduling track**, mapped
onto our current scheduler so RUN 8 cycles have a concrete import queue. Analogous to
`COMPARE_lacam-ltm.md` for the planner. Compiled 9 Jul 2026 from 4 parallel verified
literature pulls (every paper checked against ≥2 primary sources; unverified items flagged).

Our scheduler today (`Start-Kit/default_planner/scheduler.cpp`), the 5-stage auction:
  1. k-visit multi-source BFS from tasks' first errands → candidate (agent,task) pairs
  2. errand-chain cost (hand-summed distances over 2-5 errands, cached/task)
  3. congestion penalty from planner flow field (penalize busy first-errand cells)
  4. global sort + greedy cheapest-first accept
  5. bounded 2-opt swap improvement  →  6. bounded fallback scan
Env knobs: LORR_SCHED_K(8) / CONG(2) / 2OPT(on) / HBOUND(on) / MAX_CELLS(2M).
Gaps (self-identified): no optimal-matching guarantee; single-task-per-agent (no
lookahead); pure spatial cost (no rotation / action-duration / delay awareness).

Benchmark = RUN 8 charter in LOOP.md: T0 (stock sched) vs T1 (ours) on the competition
REFERENCE planner+executor. Smoke: CITY-13 +103%, WAREHOUSE-02 +124%.

═══════════════════════════════════════════════════════════════════════════════════
## PART A — THE COMPETITION ANCHOR: 2024 winner's scheduler (highest priority)
═══════════════════════════════════════════════════════════════════════════════════

Framing (verified, organizer ICAPS-24 paper idm-lab.org/bib/abstracts/papers/icaps24e.pdf):
**2023 round had NO scheduling track** — tasks were single-goal and the SIMULATOR assigned
them; teams only planned. **Team-controlled scheduling + the dedicated Scheduling track
were introduced in the 2024 round** (ran Nov 2024–Feb 2025; results at the June-2025 expo;
no separate 2025 main round). So the 2024 round is the ONLY prior art for this track.
The 2023 winner (Team Pikachu / WPPL, arXiv:2404.16162) is a PLANNER — irrelevant here.

2024 Combined final leaderboard (github.com/MAPF-Competition/Code-Archive → 2024 Competition):
  1. No_Man's_Sky  9.842  (scheduler-track 6.876)
  2. Kitty_Knight  9.039
  3. SYSU-LCIS     8.527  (scheduler-track 5.922)
  4. RAPID         7.946  (scheduler-track 5.096)
(Combined ranking solid; exact per-track prize placements not independently confirmed.)

### Winner No_Man's_Sky scheduler — READ FROM SOURCE (Code-Archive, permissive license)
Path: `2024 Competition/Team_No_Man's_Sky/44950d1…/Solution/Scheduler/`. Three pieces:

(a) **Hungarian bipartite matching** (`hungarian.cpp/.hpp`) — true optimal min-cost
    assignment on a candidate submatrix, with FORBID/UNWANTED sentinel costs to block
    illegal pairs. NOT greedy.
(b) **JourneyGraph task-chaining w/ lookahead** (`journey_graph.cpp/.hpp`) — splits each
    task into start-node & end-node, edge weight = get_to_path_size + task_path_size (true
    get_dist over the errand chain); Hungarian-matches END of one task to START of nearby
    tasks to **chain multiple tasks into one robot "journey"** — assigns a SEQUENCE, not a
    single nearest task. Constants: CLOSEST_AMOUNT=15 (candidate pruning), MAX_PATH_SIZE=2
    (~2 tasks lookahead). Incremental re-opt via optimization_q.
(c) **Simulated annealing / Metropolis local search** (`scheduler_solver.cpp/.hpp`) —
    desires[r]=task, per-robot sorted dp of (dist,task), temperature temp, compare()/
    consider()/rollback() Metropolis loop that ACCEPTS worsening swaps w.p. set by temp →
    escapes local minima pure hill-climb (our 2-opt) cannot. Models **phantom agents**
    (phantom_agent_dist) to reposition idle robots toward future work. Modes: solver
    (SA) / greedy / artem.

### Ours vs winner — the gap table (THE roadmap)
| Dimension     | Ours                        | Winner No_Man's_Sky      | Action |
|---------------|-----------------------------|--------------------------|--------|
| Matching      | global greedy accept        | **Hungarian (optimal)**  | ADOPT — replace stage-4 greedy w/ optimal matching on our k-visit candidate matrix |
| Local search  | 2-opt hill-climb (≤4 sweeps)| **Simulated annealing**  | ADOPT — SA escapes local minima our 2-opt is stuck in (stage-5) |
| Lookahead     | single nearest task/agent   | **chain ~2 (JourneyGraph)** | ADOPT — **BIGGEST GAP**: we assign one task, they plan a journey |
| Idle robots   | none explicit               | **phantom repositioning**| ADOPT — steer idle robots toward anticipated demand |
| Congestion    | **explicit flow penalty**   | none (rely on planner)   | **OUR EDGE — keep it; winner lacks it, possibly unique among top entries** |
| Pruning       | k-visit BFS wavefront       | 15-nearest by heuristic  | comparable — no change |

Bottom line: winner beats us on matching (Hungarian>greedy), search (SA>2-opt), and
especially **multi-task lookahead** (highest-value add). Our congestion-awareness is a
genuine differentiator to KEEP and extend.

═══════════════════════════════════════════════════════════════════════════════════
## PART B — ACADEMIC LITERATURE, mapped to our pipeline
═══════════════════════════════════════════════════════════════════════════════════

### B1. Regret clearing — cheapest high-ROI upgrade (stage-4)
"Agent Coordination with Regret Clearing" — Koenig, Zheng, Tovey, Borie, Kilby, Markakis,
Keskinocak. AAAI-08, pp.101-107. https://cdn.aaai.org/AAAI/2008/AAAI08-016.pdf
  Standard SSI clears the SMALLEST-bid task each round; regret clearing clears the task with
  the LARGEST regret = (2nd-best − best) team cost — award first what hurts most if deferred.
  Beats plain SSI in 3/4 objective×capacity combos, real-time.
  → MAP: change stage-4 selection key from "min cost" to "max (2nd-best − best)". Few lines,
    same O(candidates) budget, no new structures. **EASY — prototype first.**

### B2. SSI auctions — the marginal-cost-rebid idea (stage-4)
"Auction-Based Multi-Robot Routing" — Lagoudakis, Markakis, Kempe, Keskinocak, Kleywegt,
Koenig, Tovey, Meyerson, Jain. RSS 2005. roboticsproceedings.org/rss01/p45.pdf
(2-approx theory: Koenig et al., "Simple Auctions with Performance Guarantees…", IROS 2004.)
  Auction tasks in rounds; each robot bids = MARGINAL cost of adding the task to its route;
  clear single best task globally; robots re-plan; repeat. Per-round re-pricing after each
  award is what makes it stronger than our static up-front greedy.
  → MAP: our greedy fixes all costs once; SSI re-prices the winner's neighborhood each round.
    Batch-award non-conflicting tasks to stay in budget. **EASY–MEDIUM.**

### B3. RMCA — regret marginal-cost + LNS (stages 4-5)
"Integrated Task Assignment and Path Planning for Capacitated MAPD" — Chen, Alonso-Mora,
Bai, Harabor, Stuckey. IEEE RA-L 2021, 6(3):5816-5823. arXiv:2110.14891.
Code: github.com/nobodyczcz/MCA-RMCA
  Cost = ACTUAL marginal insertion into an agent's planned route (capacity-aware); select by
  MAX regret (best vs 2nd-best marginal); anytime **Large Neighborhood Search** destroys a
  subset of assignments & reinserts by the same rule within budget. Beats decoupled greedy/
  Hungarian baselines.
  → MAP: our 2-opt is a baby LNS — generalize stage-5 to destroy-and-repair; adopt marginal-
    cost + regret. **MEDIUM.** (See also LNS-PBS: Xu, Li, Koenig, Ma, "Multi-Goal MAPD",
    2022, arXiv:2208.01223 — confirms "Hungarian-then-LNS" as current best practice.)

### B4. Optimal one-shot matching — Hungarian / auction (stage-4)
Hungarian/Kuhn-Munkres: Kuhn, Naval Research Logistics Quarterly 2(1-2):83-97, 1955. O(n³).
Canonical MAPD use = CENTRAL in Ma et al. 2017 (Hungarian + CBS). **Bertsekas auction
algorithm** = the anytime, ε-scaled, parallelizable optimal cousin of our "auction-style"
matcher — name it as the principled upgrade.
  → MAP: replace stages 4-5 with provably-optimal matching over the SAME sparse candidate
    edges + costs we already build; congestion(stage-3) & chain(stage-2) become edge weights.
    LAPJV/auction ~few hundred lines, comfy at n≈500-2000 in time_limit/2; sparsify to k-visit
    candidates & WARM-START incrementally across windows beyond that. **MEDIUM.**

### B5. Errand-chain as exact TSP (stage-2)
"Task and Path Planning for MAPD" (TA-Hybrid) — Liu, Ma, Li, Koenig. AAMAS 2019, pp.1152-1160.
ifaamas.org/Proceedings/aamas2019/pdfs/p1152.pdf  (NOTE: no Kumar on this one)
  Phase-1 assigns each agent an ordered task SEQUENCE by solving a TSP; phase-2 routes via
  time-extended min-cost max-flow / ICBS.
  → MAP: replace stage-2's hand-summed errand cost with an EXACT TSP over the 2-5 errands
    (Held-Karp / brute force — trivial at ≤5). Removes an approximation at near-zero risk.
    **EASY.**

### B6. Flow-based assignment — the real "Monash flow" we approximate (whole pipeline)
"Flow-Based Task Assignment for Large-Scale Online MAPD" — Yue Zhang, Zhe Chen, Harabor,
Le Bodic, Stuckey. 2025, arXiv:2508.05890. (AAMAS-2026 acceptance rumored, UNVERIFIED.)
  Formulates assignment as **min-cost flow over the environment graph** — matches agents→tasks
  AND routes them simultaneously, NO pairwise agent×task distance matrix. Two **congestion-
  aware edge-cost models** fold in real-time traffic; flow also yields guide paths for the
  planner. Scales to **>20,000 agents / 30,000 tasks in 1 s**; beats greedy by 0.6-11%, matches
  Hungarian quality without the cost-matrix blowup. NOT anytime (full solve/window).
  → MAP: this is EXACTLY the paper our stage-3 congestion penalty is a scalar approximation
    of. It makes congestion a first-class edge cost inside a global flow, killing our
    O(agents×tasks) stage-1. **HARD (needs min-cost-flow engine + graph build) but HIGHEST
    CEILING** — purpose-built for our 50-10k-agent / 1-s regime, and unifies with the planner
    flow field we already maintain. Read closely before committing to a plain Hungarian upgrade.

### B7. Framing — why heuristics, not one-shot Hungarian
Gerkey & Matarić, "A Formal Analysis and Taxonomy of Task Allocation in Multi-Robot Systems",
IJRR 23(9):939-954, 2004. LoRR = **ST-SR-TA** (single-task robots, single-robot tasks, TIME-
EXTENDED) → NP-hard, unlike instantaneous ST-SR-IA (= optimal assignment / Hungarian). This
is WHY regret/auction/LNS heuristics are the right family over a per-window optimal solve.

### B8. Foundational + related (context, lower direct portability)
- Ma, Li, Kumar, Koenig, "Lifelong MAPF for Online Pickup & Delivery", AAMAS 2017,
  pp.837-845 — DEFINES MAPD; TP (greedy nearest claim ≈ our stage 1+4), TPTS (task-stealing
  ≈ our 2-opt), CENTRAL (Hungarian+CBS). Borrow: well-formed / deadlock-free liveness notion.
- GRAND, "Guidance, Rebalancing, and Assignment for Networked Dispatch" — Gaber, Alharbi,
  Gammelli, Zardini (MIT/Stanford). arXiv:2512.03194. Min-cost flow assignment + RL (SAC)
  demand prediction + proactive idle-agent REBALANCING + GNN encoder. LoRR linkage PROBABLE
  (a Team_johannesGG is in the 2024 archive) but NOT confirmed. Reinforces: flow + rebalancing.
- Guided-PIBT / "Traffic Flow Optimisation for Lifelong MAPF" — Chen, Harabor, Li, Stuckey,
  AAAI 2024, arXiv:2308.11234, code github.com/nobodyczcz/Guided-PIBT. PATH GUIDANCE only
  (the source of our flow field), NOT assignment. Confirms congestion-cost instinct.
- Guidance Graph Optimization — Zhang, Jiang, Bhatt, Nikolaidis, Li (CMU/USC, NOT Monash),
  IJCAI 2024, arXiv:2402.01446 (offline). Online GGO — Zang, Zhang, Jiang, Chen, Harabor,
  Stuckey, Li, AAAI 2025, arXiv:2411.16506. Both = path guidance; consume output, don't
  re-implement (learned/offline, HARD).
- Meituan case study — Zhu, Lin, Xu, Guo, 2025, arXiv:2502.07332. RL delivery-port selection
  + shift agents to farther ports under local congestion. Validates "steer assignment away
  from busy regions" but small scale (30-70 agents), RL — motivation not drop-in.

═══════════════════════════════════════════════════════════════════════════════════
## PART C — OUR UNCLAIMED EDGE: rotation / action-duration-aware assignment
═══════════════════════════════════════════════════════════════════════════════════

VERIFIED GAP: across ALL papers pulled, **no work bakes turning cost, orientation, or multi-
tick action durations into the ASSIGNMENT cost.** Assignment everywhere uses distance /
shortest-path / free-flow cost. Orientation & action-duration are handled only at the PLANNER
level (e.g. LoRR "Scaling Lifelong MAPF to More Realistic Settings", arXiv:2404.16162).
  LoRR agents have N/S/E/W orientation and 3-10 tick action durations. An agent facing away
  from its task pays 1-2 turns before moving — invisible to our current spatial cost. Making
  assignment cost **rotation-aware / time-to-execute** (turn penalty + per-action ticks, +
  delay-awareness) is an UNCLAIMED improvement, and a natural substitution into the flow
  edge-costs of B6 or, cheaply, a turn term in stages 2-3. **This is our potential novelty —
  our congestion-awareness (winner lacks) + rotation-aware cost (literature lacks) = two
  differentiators no top entry combines.**

═══════════════════════════════════════════════════════════════════════════════════
## PART D — RUN 8 IMPORT QUEUE (priority order; research may re-rank w/ justification)
═══════════════════════════════════════════════════════════════════════════════════

TIER 1 (EASY, low risk, prototype first — validate the harness + get early wins):
  Q1. Regret clearing (B1) — flip stage-4 selection key min-cost → max-regret. Few lines.
  Q2. Exact errand-TSP Held-Karp ≤5 (B5) — replace stage-2 hand-summed chain cost.
  Q3. Sweep existing knobs on the REFERENCE-planner base (K/CONG/2OPT) — old tuning was on
      OUR LaCAM base; sweet spots may differ on the reference planner. Cheap, informative.

TIER 2 (MEDIUM, the winner's proven levers — biggest expected gains):
  Q4. Multi-task lookahead / journey chaining (Part A JourneyGraph + B5 TA-Hybrid) — assign a
      SEQUENCE, not one task. **Winner's biggest edge over us; highest-value single add.**
  Q5. Optimal matching (Hungarian/LAPJV/Bertsekas auction, B4) — replace stage-4 greedy;
      winner uses Hungarian. Warm-start incrementally across windows.
  Q6. Simulated annealing (Part A) — replace stage-5 2-opt; escapes local minima.
  Q7. RMCA marginal-cost + LNS (B3) — generalize 2-opt to destroy-and-repair.
  Q8. Idle-robot / phantom repositioning (Part A, GRAND rebalancing) — steer idle agents.

TIER 3 (HARD, highest ceiling — the scale answer):
  Q9. Flow-based assignment on map graph, congestion as first-class edge cost (B6) — the real
      version of what we approximate; the 20k-agent-in-1s answer; unifies w/ planner flow.

OUR-EDGE (novelty, layer onto any tier):
  Q10. Rotation / action-duration / delay-aware assignment cost (Part C) — unclaimed in the
       literature; combine with our congestion edge (which the winner lacks).

PROCESS (inherit from planner loop): same-day T0/T1 pairing; mechanism gate before outcome;
2-draw-min links; non-regression gate on psched suite; structural-zero law; kill-resilient
skip-existing drivers; solo sequential. Every port validated as Δ on the REFERENCE-planner
base (T1 vs T0), NOT on our LaCAM. Pre-submission: re-verify against pristine binary (9bc75d9).
