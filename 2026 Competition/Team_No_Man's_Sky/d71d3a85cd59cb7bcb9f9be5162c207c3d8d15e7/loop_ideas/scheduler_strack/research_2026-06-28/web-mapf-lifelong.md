# Web research — Lifelong MAPF task assignment / scheduling + League of Robot Runners

**Lens:** web research (literature + competition writeups), mapped onto our S-track scheduler.
**Date:** 2026-06-28. **Scope:** Scheduling-track only (eval forces stock `DefaultPlanner` +
stock `Executor`; only our scheduler differs). Goal: find concrete assignment methods that
close the gap to the competitor (orz −0.480, warehouse, room/maze), tied to our `get_dist` /
`solve` code and the fixed-goal planner constraint.

> Code is the source of truth. Every "our code does X" below was read from the actual function
> (file:line). Literature claims are attributed to paper+author+year. Where a paper PDF was
> only partially extractable I say so.

---

## 0. The single most important framing correction (verified)

GRAND (Gaber, Alharbi, Gammelli, Zardini, **arXiv:2512.03194**, "Guidance, Rebalancing, and
Assignment for Networked Dispatch in MAPF", 4 Mar 2026) explicitly benchmarks the **League of
Robot Runners** scheduling baselines and names them. Its reference **[14]** is
**"E. Yukhnevich and A. Andreychuk, Enhancing PIBT via Multi-Action Operations, arXiv:2511.09193,
2025"** — and GRAND calls this team **"No Man's Sky"**, "the winning TS entry by team No Man's
Sky [14], **a heuristic that ranks agent–task pairs using a customized cost metric**" (GRAND §VII.B).

**That winning TS entry is OUR team's prior submission.** A "heuristic that ranks agent–task
pairs using a customized cost metric" is exactly our `TOPK_HUNGARIAN_GREEDY`
(`dist = sw·hm(r→wp0) + Σ hm(wp_{i-1}→wp_i)`, ranked greedily). So:

- We are not chasing a mysterious published champion. We **were** the 2024 TS champion. The
  competitor now beating us on the 2026 eval epoch is a *stronger newcomer* (consistent with the
  history docs: a new entrant appeared 2026-05-10).
- The literature that beats "LoRR WINNER" (GRAND, the congestion-runner-up [13], flow-assignment)
  is therefore the **direct menu of what the new competitor likely does** and what we should port.
- This reframes orz: our scheduler is congestion-blind by the *same* metric that won in 2024;
  the new competitor added a congestion/spreading layer on top.

---

## 1. The three LoRR scheduling baselines GRAND reports (directly comparable to us)

GRAND §VII.B defines three baselines on the LoRR warehouse env (4-neighbour grid, rotations,
MAPD multi-errand tasks, reassignment allowed before first errand starts — **identical model to
ours**):

1. **GREEDY** — LoRR's default greedy assignment (≈ stock `DefaultPlanner::schedule_plan`,
   `default_planner/scheduler.cpp:69-72`: per free agent, min-makespan free task, no reassign).
2. **LoRR WINNER** — "ranks agent–task pairs using a customized cost metric" = us (TOPK_HUN family).
3. **G-OPT** — "a **global minimum-cost matching** between all free agents and available tasks,
   where edge costs are shortest-path distances. Although the problem is posed as an ILP, we solve
   its linear relaxation, which is tight … equivalently solvable by the Hungarian method."
   = a full global Hungarian / min-cost matching, no top-K sparsification, no congestion.

**Table I (200 agents, |V_tile|=975, the key result):**

| Method | No reassignment | With reassignment |
|---|---:|---:|
| GREEDY | 12372 | 16952 |
| LoRR WINNER (us) | 12990 | 18752 |
| **GRAND** | **17916** | **20752** |
| G-OPT (global Hungarian) | 16554 | 19781 |

Three load-bearing reads from this table:

- **Global Hungarian (G-OPT) beats the greedy ranking heuristic by a lot**: 16554 vs 12990 no-reassign
  (+27 %), 19781 vs 18752 with-reassign (+5.5 %). **This is the most important single finding
  for us**: on a *medium* map (200 agents) where a true global matching is computable, it
  decisively beats the customized-cost greedy ranking. Our flagship gates Hungarian off at
  N≥2000 and runs greedy on *every big map*, so on bos/orz/fulfill/iron we are running the WEAK
  baseline (greedy ranking), not even the G-OPT level. **The N≥2000 → greedy fallback is leaving
  ~5–27 % on the table on exactly the maps where the gap lives.**
- **Reassignment is a large, universal win**: GREEDY +37 %, WINNER +44 %, G-OPT +20 %, GRAND +16 %
  (Table I columns). Reassignment is allowed in LoRR ("agents may be reassigned to a different
  task provided they have not yet started the first errand", GRAND §VII.A — matches our
  `enable_reassign` Manhattan>2 unpin, `scheduler_dispatch.cpp:251-270`). **BUT** our history
  shows BG+reassign *regresses* on the DEFAULT planner on warehouse (#35=5.295 < #14=5.310,
  `03_warehouse_gap.md` H1) — the literature reassign win was measured with *their* planner;
  ours doesn't transfer under stock PIBT. So reassign is a known trap on S-track warehouse, not
  a free win.
- **GRAND beats G-OPT** by adding the rebalancing/spreading layer (17916 vs 16554) → the residual
  gap above "perfect global matching" is **congestion-spreading**, the orz/warehouse elephant.

GRAND also reports topology generalization (Table III): Room (200 agents) GREEDY 10993, WINNER
12561, GRAND 14912, G-OPT 13801; Maze (400 agents) GREEDY 1508, WINNER 2013, GRAND 2417, G-OPT
2062. **G-OPT > WINNER on Room and Maze too** — reinforcing "global matching > greedy ranking"
on our small/medium maps (room-A/B, maze-A/B), which is where we already win vs stock but lose to
the competitor (room-A −0.125, room-B −0.071, maze-B −0.202).

---

## 2. GRAND's method in detail (the spreading recipe), and what's portable

GRAND is a 3-stage hierarchical scheduler (its Fig. 1, §V):

1. **Global Guidance (RL, GNN+SAC)** — outputs a *desired distribution* `δ_t^d` of free agents over
   aggregated regions, NOT a direct assignment. Trained offline, transformer-style graph encoder.
   **Not portable** (needs training, GPU, per-map policy; GRAND trains a separate policy per
   (|A|,|V|)). Skip.
2. **Rebalancing (optimal transport / min-cost flow)** — given desired vs current free-agent
   distribution over regions, solve a **balanced transportation problem** (min-cost flow between
   region seeds, costs = inter-region shortest-path distance) to decide how many free agents move
   region i→j (GRAND §V.B, Eq. 2-5). "totally unimodular ⇒ LP relaxation is integral; solved as
   min-cost flow or Hungarian after dummies." **This is the spreading mechanism.**
3. **Local Assignment (decoupled ILP/Hungarian per region)** — within each region solve a small
   min-cost bipartite matching consistent with the rebalancing flow; cross-region demand is
   represented by *placeholder* artificial tasks/agents at region seeds (GRAND §V.C, Eq. 6-11).
   **Fully parallelizable across regions**; wall-clock dominated by the largest region:
   `O(|V_agg|³ + max_i n_i³)` parallel.

**Region aggregation** (GRAND §VI.A): seeds = (i) all aisle intersections (routing
hubs/bottlenecks) + (ii) perimeter pick/pack stations (sinks/sources); every cell mapped to its
nearest seed by **shortest-path Voronoi** (geodesic, respects walls — NOT straight-line). Reduces
|V|→|V_agg| by >90 %. This is the antidote to the deleted `CongestionGreedyScheduler`'s fatal flaw
(`02_orz_gap.md` §7: straight-line zones ignored walls). **Geodesic Voronoi regions are the
correct, wall-aware version of zones.**

**Portable distillation of GRAND** (drop the RL): a **zone-decomposed Hungarian with a
spreading/transport prior** —
(a) precompute geodesic Voronoi regions over seeds = chokepoints (low-degree cut cells) + task
hotspots (cells with high task-generation), once at preprocess;
(b) within each region run honest Hungarian (N_zone ≪ threshold, so it actually runs even on
N=10000 maps — unlike our flat threshold gate);
(c) bias cross-region assignment by current per-region free-agent load (a cheap min-cost
transport / soft penalty), so agents don't all pile into the region behind a chokepoint.
This attacks BOTH "Hungarian never runs on big maps" (§1) AND "no spreading" (orz). It is the
single highest-ceiling idea, matches `improve.md §D` (proposed, never built), and is one
scheduler class with N-regime gating (allowed).

---

## 3. Flow-Based Task Assignment (Zhang, Chen, Harabor, Le Bodic, Stuckey, Monash, arXiv:2508.05890, Aug 2025) — THE most directly comparable paper

This paper tests on the **exact maps we use** (Orz900d N=10000/20000; Iron-harvest mp_2p_01
N=10000/20000), under the LoRR model, and isolates the *assignment* subproblem. Findings (verbatim
from its Tables, read from the PDF):

- **Core idea**: embed the *map itself* as a flow network (each free cell = node; dummy
  source→agent-cells cap 1; task-pickup-cells→dummy sink cap 1; map edges cap ∞ unit/traffic
  cost), solve **one min-cost flow** → assignments + guide paths fall out of the flow
  (Algorithm 1). **Avoids the all-pairs distance matrix** ("n=10000, m=15000 ⇒ 150M edges" for
  bipartite; flow is `O(|V|² log² |V|)`, scales with map size not agent count).
- **Table 3 (orz900d & iron, Manhattan-heuristic PIBT planner, re-solve every k steps):**

  | Map | n | Greedy | Flow | Flow runtime |
  |---|---:|---:|---:|---:|
  | Orz | 10000 | 1031 | **1042** | 0.37 s |
  | Orz | 20000 | 2031 | **2139** | 4.14 s |
  | IH | 10000 | 2624 | **2646** | 19.8 s |
  | IH | 20000 | 5698 | **5902** | 18.2 s |

  Flow beats greedy on orz/iron but **only by ~1–5 %**. **Critical caveat for our orz elephant:**
  even a congestion-aware flow assignment, with a *strong online planner*, gets orz to ~1042–2139
  tasks — nowhere near the competitor's 8586. So **assignment alone does NOT explain the orz
  gap** — it confirms `02_orz_gap.md §4`: the competitor's orz win is mostly *planner-side*
  (guidance / disabling agents), which on S-track is the FIXED stock planner. Tempers any "fix the
  scheduler and orz jumps to 8 k" expectation. (Their absolute numbers also differ from ours
  because they use Manhattan PIBT + their own reveal, not our stock TFOG-PIBT — not directly
  comparable in level, only in *ranking* and *mechanism*.)
- **Two congestion-aware edge costs that DID help** (their §"Alternative Edge Costs", and Table 1
  shows Flow-Traffic / Flow-Avg-Waiting consistently > Flow-Unit-Cost in congested settings):
  - **Traffic cost (planner estimate):** `FCost(e) = 1 + p_v + c_e`, where
    `p_v = ceil((n_v − 1)/2)` = vertex congestion (number of agents whose current guide path
    enters v), `c_e = f_{v1,v2}·f_{v2,v1}` = contraflow (product of opposing flows on edge).
  - **Avg-waiting cost (execution-measured):** `PCost(e) = 1 + W_e/N_e`, where `W_e` = total wait
    time accumulated on edge e, `N_e` = traversals, with a **decay γ=0.9** per planning window
    (recent congestion weighted more). "This helps the model emphasize more recent congestion
    observations while discounting older traffic conditions."
- **Re-solve frequency matters at scale:** "Since we currently reschedule tasks every timestep,
  this indicates that **less frequent scheduling may be needed in large-scale scenarios**." They
  use **k=10 for orz, k=30 for iron** (re-solve assignment once per k steps; assignments fixed for
  the window). Frequent re-solve = churn + overhead.

**Mapping to our code:**
- We already have a *target-side* congestion distance: `recompute_congestion` +
  `dyn_or_hm` (`topk_hungarian_greedy_scheduler.cpp:130-229`) inflate the heuristic distance
  through movement-heatmap-hot cells, blended by `dhm_lambda`. **This is morally PCost/Traffic
  applied to the (r,t) cost, and it already exists** — but it is (a) default-off (`dhm_lambda=0`),
  (b) **hard-excluded on IRON_HARVEST** (line 174-176), (c) gated `dhm_random_only`. The Flow
  paper is strong evidence this congestion-edge idea is *correct*; the open work is **enabling and
  tuning it on the chokepoint maps (orz, game) rather than RANDOM-only**, with the right λ.
- Our `MovementHeatmap` is movement *density*; the Flow paper's PCost is *wait-time* per edge,
  which is a sharper congestion signal (a cell can be high-traffic but free-flowing). If the stock
  executor's wait actions are observable to our scheduler, an **edge-wait heatmap** would be a
  better congestion field than movement density (this is a code-feasibility question — see idea
  `exec-wait-congestion-field`).
- The "re-solve every k steps" finding is a concrete, cheap, reversible knob we do **not** have as
  a scheduler-side throttle (BACKGROUND coalesces but still re-solves continuously). A
  `solve_every_k` (skip re-solve, keep last assignment for free robots that are still mid-travel)
  directly tests their warehouse/large-map churn claim under the stock planner.

---

## 4. RMCA — regret-based marginal-cost assignment (Chen, Alonso-Mora, Bai, Harabor, Stuckey, RA-L 2021; repo nobodyczcz/MCA-RMCA)

The classic LMAPD assignment method, repeatedly cited as "what the competitor might do"
(`04_strack_history.md §F.4`). Mechanism (from the survey hits + repo README):

- **Marginal cost** `Δ(r,t)` = increase in robot r's route cost from *inserting* task t into r's
  ordered errand sequence (capacitated; r may already carry tasks). For us, single-task-per-agent
  framework, this collapses to `Δ(r,t) = dist(r,t)` from r's current finishing cell — i.e. exactly
  our `get_dist` for a free robot, or our **lookahead** cost for a soon-free busy robot
  (`get_dist` from `lookahead_source_cell`, lines 96-100).
- **Regret ordering**: assign the task whose **(best − second-best) marginal cost across robots**
  is largest first ("prioritize tasks where the cost difference between best and second-best robot
  is highest"), then give it to its best robot. Intuition: tasks that *one* robot is far better at
  must be claimed early or they get stolen.
- **Anytime LNS improvement**: destroy strategies **DR (destroy random), DW (destroy worst), DM
  (destroy multiple)** → re-insert by regret; loop to budget.

**Mapping to our code (precise novelty):** our `greedy_regret_order` flag
(`topk_hungarian_greedy_scheduler.cpp:690-701`) computes regret as the gap to the **robot's own
next dp option** (`dp[r][index+1] − dp[r][index]`), keyed into the heap. **That is NOT classic
RMCA regret.** RMCA regret is *per-task across robots* (best robot vs 2nd-best robot for that
task); ours is *per-robot across that robot's tasks* (best task vs 2nd-best task for that robot).
They prioritize different things: RMCA protects tasks with a uniquely-good server; ours protects
robots with a uniquely-good task. **A faithful task-side regret order is a distinct, untested
variant** (idea `task-side-regret`). Our LNS scheduler (#15/#16) already has destroy+repair but
defaults `destroy_max_iters=0` (off) and lost on S-track (churn under stock planner). So
RMCA-the-LNS is largely covered/dead; RMCA-the-regret-*order* (cheap, no churn, fallback-safe) is
the live piece.

---

## 5. Pikachu / DiligentPanda (WPPL, 2023 LoRR overall winner) — the "disabling agents" idea (planner-side, but instructive for an N-regime scheduler trick)

He Jiang, Yulun Zhang, Rishi Veerapaneni, Jiaoyang Li (CMU), "Scaling Lifelong MAPF to More
Realistic Settings" (AAAI/expo, repo DiligentPanda/MAPF-LRR2023). Their TS is *external* ("assigns
exactly one new goal to an agent when it reaches its current one") — i.e. they competed on the
planner, not the scheduler. But two ideas matter:

- **"Disabling agents"** (their §4.2): on congested maps they *deliberately idle a fraction of
  agents* to reduce congestion. Concrete: **Game 4000 — best throughput at ~2500 active agents,
  disabling 1500** (their Fig. 7); Random 600/800 they disable agents at deadends. "when blocking
  other higher-priority agents that are not disabled, these disabled agents will be pushed away …
  throughput drops 15.7 %/51.8 %/47.0 % without disabling on Random 600/800/Game 4000."
  **Game 4000 ≈ our orz (game map, N=4000).** On S-track we cannot disable agents in the planner,
  BUT the **scheduler can emulate disabling by NOT assigning a task to some free robots** (leave
  them `-1`), keeping the active fleet below the congestion knee on chokepoint maps. This is a
  legal, scheduler-only lever (N-regime: only throttle when free-robot density is high). It is the
  single most promising *new* orz idea grounded in a winner's writeup — and it is unattempted in
  our history (history only ever tried to assign *more/better*, never *fewer*).
- **Guidance graphs / highways** (Chen et al. 2024 TFOG, which IS the stock S-track planner): the
  planner already does congestion routing. So on S-track the planner's spreading is fixed; the
  scheduler must avoid *manufacturing* demand the fixed planner can't dissolve (`02_orz_gap.md §4`)
  — again pointing at congestion-aware assignment + fleet throttling, not better routing.

---

## 6. Other literature scanned (lower priority, why)

- **Guidance Graph Optimization** (Zhang, Li et al., arXiv:2402.01446) & **Mixed
  directed/weighted guidance** (arXiv:2602.23468): edge-weight heatmaps to spread agents. This is
  *planner-side* (fixed on S-track). Confirms the congestion-edge intuition but not directly
  portable to the scheduler. The transferable nugget: their congestion heatmaps look like our
  `MovementHeatmap` — validates using a movement/wait heatmap as a congestion proxy in `get_dist`.
- **FICO: Finite-Horizon Closed-Loop Factorization** (Li, Zanardi, Zhang, Zardini, arXiv:2511.13961,
  2025): system-level unified scheduling+planning factorization. Too tightly coupled to a custom
  planner to port to a fixed-planner S-track; conceptual only.
- **RTAW** (attention RL for warehouse task allocation, arXiv:2209.05738): learned allocator;
  important takeaway = "many auction/optimization approaches boil down to greedy or modifications
  of them, which form our baselines" → greedy-with-good-cost is a strong baseline (consistent with
  us being the 2024 winner with a greedy ranking). RL not portable (training).
- **MAA — marginal-cost auction** (Bai et al. 2019, distributed): regret-for-not-assigning auction,
  same regret intuition as RMCA but decentralized. No new portable mechanism beyond §4.
- **RHCR** (Li et al. 2021, rolling-horizon collision resolution): the receding-horizon framing;
  it is the *planner* re-plan cadence, not the scheduler. The scheduler analogue is the
  "re-solve every k" throttle (§3). Note the stock planner already is windowed.
- **Multi-Goal MAPD** (Xu, Li, Koenig, Ma, IROS 2022): the multi-errand task model; our
  `task_metric` already sums the full errand chain (`topk_…:440`), so multi-goal is handled.

---

## 7. Synthesis — ranked menu for the S-track scheduler (literature → our code → our gaps)

The competitor (post-2024 newcomer) beats our 2024-winning greedy-ranking heuristic. The
literature says the wins above a greedy ranking come from, in order of evidence strength:

1. **Global matching instead of greedy on the big maps** (G-OPT > WINNER by 5–27 % in GRAND
   Table I/III, on the medium/small maps; our flat N≥2000 gate forces greedy on every big map).
   → idea `zone-decomp-hungarian` (zone Hungarian so it actually runs at N=10k) and/or
   `raise-threshold-anytime`.
2. **Congestion-aware / spreading assignment** (GRAND rebalancing > G-OPT; Flow Traffic/Avg-Wait
   costs > unit cost; runner-up [13] is congestion-prediction). We have the machinery
   (`dyn_or_hm`/DHM) but default-off, iron-excluded, RANDOM-only. → ideas
   `congestion-cost-on-game-maps`, `exec-wait-congestion-field`, and the spreading prior inside
   `zone-decomp-hungarian`.
3. **Fleet throttling on chokepoint maps** (Pikachu disabling agents: Game4000 peaks at 2500/4000).
   Scheduler-only on S-track. → idea `fleet-throttle-chokepoint`. Novel for us.
4. **Re-solve cadence at scale** (Flow paper: k=10 orz / k=30 iron; "less frequent scheduling
   needed"). → idea `solve-every-k`. Cheap, reversible, untested as a scheduler throttle.
5. **Task-side regret order** (RMCA: best-vs-2nd-best *per task*, not per robot). Our existing
   regret flag is the per-robot variant. → idea `task-side-regret`. Cheap, fallback-safe.

**Honest tempering (so the loop doesn't over-claim):**
- The Flow paper proves congestion-aware assignment moves orz only ~1–5 % even with a good
  planner. On S-track (fixed stock planner) the orz ceiling for *scheduler* changes is likely
  modest; the competitor's 8586 is substantially planner-driven (which we can't touch on S-track).
  The realistic scheduler prize on orz is "don't manufacture demand" + fleet-throttle, not a 3×.
- Reassignment is a literature-wide win but a *measured S-track regression* on our stack
  (stock planner can't absorb churn). Do not resurrect reassign as the headline; any reassign-like
  idea must be churn-bounded and validated under `--planners DEFAULT`.
- The cheapest, highest-confidence recovery is unrelated to the literature elephant: we *lose to
  stock* on fulfill-A/C because N≥threshold forces greedy with `sw=5` (vs stock's honest `sw=1`).
  That ~+0.17 is in `02_orz_gap.md`/`03_warehouse_gap.md`, not here — but the literature (G-OPT
  uses honest shortest-path = sw 1; greedy ranking with sw 5 is *our* idiosyncrasy) corroborates
  that sw=5 in the greedy regime is the anomaly.

---

## 8. Sources

- GRAND: Gaber, Alharbi, Gammelli, Zardini, "Guidance, Rebalancing, and Assignment for Networked
  Dispatch in MAPF", arXiv:2512.03194, 2026. (Names LoRR baselines GREEDY / LoRR WINNER=No Man's
  Sky [14] / G-OPT; Table I, III.)
- Flow-Based Task Assignment: Zhang, Chen, Harabor, Le Bodic, Stuckey, "Flow-Based Task Assignment
  for Large-Scale Online MAPD", arXiv:2508.05890, 2025. (orz/iron Table 3; FCost/PCost edge costs;
  re-solve every k.)
- RMCA: Chen, Alonso-Mora, Bai, Harabor, Stuckey, "Integrated Task Assignment and Path Planning for
  Capacitated Multi-Agent Pickup and Delivery", IEEE RA-L 6(3):5816-5823, 2021. Repo
  github.com/nobodyczcz/MCA-RMCA.
- Pikachu/WPPL: Jiang, Zhang, Veerapaneni, Li, "Scaling Lifelong MAPF to More Realistic Settings",
  AAAI/LoRR Expo; repo github.com/DiligentPanda/MAPF-LRR2023. (Disabling agents §4.2, Fig.7.)
- Congestion runner-up: Gao, Ding, Wang, Zhang, Sun, Zhang, Huang, Luo, Su, Ding et al.,
  "Adaptive Congestion-Based Algorithms for Multi-Goal Task Assignment and Path Finding in
  Large-Scale Multi-Agent Systems", LoRR Expo 2025.
- TFOG (stock S-track planner): Chen, Harabor, Li, Stuckey, "Traffic Flow Optimisation for Lifelong
  MAPF", AAAI 2024, 20674-20682.
- Guidance Graph Optimization: Zhang et al., arXiv:2402.01446, 2024.
- RTAW: arXiv:2209.05738. RHCR: Li et al. 2021. Multi-Goal MAPD: Xu, Li, Koenig, Ma, IROS 2022.
- LoRR competition: Chan, Chen, Guo, Zhang, Zhang, Harabor, Koenig, Wu, Yu, "The League of Robot
  Runners Competition: Goals, Designs, and Implementation", ICAPS 2024 Demo track.

**Our-code anchors verified this pass:** `default_planner/scheduler.cpp:69-72` (stock greedy);
`topk_hungarian_greedy_scheduler.cpp:90-111` (get_dist), `:130-229` (dyn_or_hm + recompute_congestion,
iron-excluded :174, RANDOM-only :177), `:690-701` (per-robot regret order), `:96-100` (lookahead
source cell); `scheduler_dispatch.cpp:251-270` (reassign Manhattan>2); `config.cpp:440,443`
(dhm_random_only, greedy_regret_order env). N≥2000 greedy gate: `topk_…:744-750`.
