# 논문 노트: novelty 포지셔닝 · 아이디어 · 골격

# Novelty Check: LoRR 2026 Dual-Timescale Executor Mechanisms

## 1. "Executor-induced replanning" (unilateral queue truncation + stuck-position-as-predicted-start-state, unmodified planner)

**Verdict: PARTIALLY PUBLISHED — the ingredients exist separately; the specific mechanism (executor-side unilateral truncation of only the delayed robot's committed prefix, feeding its stuck position as the predicted start state so an *unmodified* centralized planner spatially reroutes everyone else) appears unpublished. This is your most exposed claim; differentiate carefully.**

Closest prior art:

1. **Planning and Execution in Multi-Agent Path Finding: Models and Algorithms** (PIE) — Zhang, Harabor, Le Bodic, Stuckey, ICAPS 2024. [PDF](https://people.eng.unimelb.edu.au/pstuckey/papers/ICAPS24.pdf), [OpenReview](https://openreview.net/forum?id=uzLS2zz3er). Formalizes commitment horizon X: commit X actions, replan/improve from the committed configuration during execution; falls back to committing X waits. *Differentiation: PIE is delay-free and planner-driven — commitment depth is a planner parameter chosen a priori; your truncation is an executor-side reaction to observed stochastic delays, shortening an already-committed queue.*
2. **A Holistic Architecture for Monitoring and Optimization of Robust MAPF Plan Execution** — Zahrádka et al., arXiv Sep 2025. [arXiv 2509.10284](https://arxiv.org/abs/2509.10284) (see also the SCITEPRESS predecessor ["Towards Holistic Approach to Robust Execution of MAPF Plans"](https://www.scitepress.org/Papers/2025/133197/133197.pdf), ICAART 2025). ADG-monitored execution, duration-estimate-based replanning trigger, replans with the *same unmodified solver* from agents' current/completed-action locations. **Closest single paper.** *Differentiation: it stops assigning actions globally and waits for all agents to finish their assigned actions before a synchronous global replan; it never unilaterally truncates one delayed robot's committed queue mid-stream, and it is one-shot MAPF, not lifelong dual-timescale.*
3. **Should I Replan? Learning to Spot the Right Time in Robust MAPF Execution** — arXiv Apr 2026. [arXiv 2604.25567](https://arxiv.org/abs/2604.25567). Learned (NN over ADG features: total delay, max delay, slack increase) trigger for when replanning pays off. *Differentiation: decides WHEN to replan; says nothing about truncating commitments or predicted-start-state feedback — cite it as complementary trigger machinery.*
4. **Lifelong MAPF in Large-Scale Warehouses (RHCR)** — Li et al., AAAI 2021. [PDF](https://cdn.aaai.org/ojs/17344/17344-13-20838-1-2-20210518.pdf). Windowed replanning from *predicted future states* at the commit boundary. *Differentiation: predicted-state feedback exists here, but under perfect execution — the predicted state is exact, never a delay-induced stuck position revised by the executor.*
5. **MAPF with Delay Probabilities (MAPF-DP)** — Ma, Kumar, Koenig, AAAI 2017. [arXiv 1612.05309](https://arxiv.org/abs/1612.05309); plus **Solving Robust Execution of MAPF Plans** (PlanRob@ICAPS 2023, [PDF](https://icaps23.icaps-conference.org/program/workshops/planrob/PlanRob-23_paper_14.pdf)) which uses an explicit "commit cut" and builds the planner start state from the post-cut configuration. *Differentiation: MAPF-DP execution policies preserve ordering and never truncate; the commit-cut work replans from the cut but the cut is planner/coordinator-chosen, not an executor's unilateral prefix truncation of one delayed agent.*

Also check (execution-aware planning, not truncation): **From Discrete Plans to Real-World Execution (ExecTimeNet/REMAP/ESADG)**, [arXiv 2511.21886](https://arxiv.org/abs/2511.21886), Nov 2025/rev. Jun 2026 — predicts execution durations to bias planning; no commitment truncation or state feedback loop.

## 2. Online residual-delay estimation (empirical E[remaining | elapsed] with distribution-family priors) driving freeze/truncation depth

**Verdict: OPEN as a mechanism in MAPF execution control. The statistical tool (mean-residual-life / hazard-rate estimation) is textbook survival analysis; its use to set commitment/truncation depth in MAPF execution appears unpublished.**

Closest prior art:

1. **STT-CBS: CBS for MAPF with Stochastic Travel Times** — Peltzer et al., ICRA 2020. [arXiv 2004.08025](https://arxiv.org/abs/2004.08025). Gamma-distributed per-edge delays used at *planning* time. *Differentiation: distribution-family delay modeling exists, but consumed by the planner for conflict probability, not by an executor estimating conditional residual delay online.*
2. **MAPF with Delay Probabilities** — Ma et al., AAAI 2017 ([arXiv 1612.05309](https://arxiv.org/abs/1612.05309)). Memoryless (Bernoulli) delay model. *Differentiation: memoryless model has constant residual delay by construction — your elapsed-conditioned estimator is precisely what MAPF-DP's model cannot express.*
3. **Should I Replan?** ([arXiv 2604.25567](https://arxiv.org/abs/2604.25567)) — learns replanning benefit from delay features. *Differentiation: black-box learned trigger vs. your interpretable conditional-mean residual estimator with explicit freeze-depth decision rule.*
4. **ExecTimeNet** ([arXiv 2511.21886](https://arxiv.org/abs/2511.21886)) — learned per-action execution-time world model. *Differentiation: predicts durations a priori for planning; does not condition on elapsed stall time at runtime.*
5. General mean-residual-life/hazard-rate scheduling literature (e.g., machine-scheduling and straggler-mitigation uses) — cite as the statistical foundation, e.g. [Wiley/AAA 2015 fuzzy MRL estimation](https://onlinelibrary.wiley.com/doi/10.1155/2015/164795); nothing found applying it to multi-robot plan-commitment control.

## 3. Event-triggered runtime overtaking via a path-disjointness sufficient condition (construction-free, per-tick, bounded)

**Verdict: PARTIALLY — runtime reordering under delays is a crowded space, but every published method either precomputes a switchable structure (BTPG/SADG), solves a search/optimization at replan time (SES/GSES, MILP), or works in continuous coordination space. A construction-free per-tick disjointness test for a swapped pair appears unpublished; the safety argument is close to folklore, so claim the *mechanism*, not the lemma.**

Closest prior art:

1. **Bidirectional Temporal Plan Graph** — Su, Veerapaneni, Li, AAAI 2024. [arXiv 2401.00315](https://arxiv.org/abs/2401.00315). Offline BTPG construction; runtime FCFS choice at bidirectional pairs. *Differentiation: your rule needs no offline BTPG construction — the switchable set is decided on demand per tick.*
2. **BTPG-max** — arXiv Aug 2025. [arXiv 2508.04849](https://arxiv.org/abs/2508.04849). Locally maximal bidirectional pairs, still offline. *Same differentiation; also cite* **Speedup Techniques for Switchable TPG Optimization** ([arXiv 2412.15908](https://arxiv.org/abs/2412.15908), AAAI 2025).
3. **A Real-Time Rescheduling Algorithm for Multi-robot Plan Execution (SES/GSES)** — Feng, Paul, Chen, Li, ICAPS 2024. [arXiv 2403.18145](https://arxiv.org/abs/2403.18145). Optimal passing-order rescheduling on delay, via A*-style search. *Differentiation: SES runs a search per delay event (up to ~1s); yours is a constant-time sufficient-condition check, sound but incomplete by design.*
4. **Receding Horizon Re-ordering of Multi-Agent Execution Schedules (SADG)** — Berndt et al., T-RO 2024. [arXiv 2312.04190](https://arxiv.org/abs/2312.04190); plus the original **Switchable-ADG feedback scheme** ([ResearchGate](https://www.researchgate.net/publication/344622085_A_Feedback_Scheme_to_Reorder_a_Multi-Agent_Execution_Schedule_by_Persistently_Optimizing_a_Switchable_Action_Dependency_Graph), 2020). MILP-based online reordering over a precomputed SADG. *Differentiation: precomputed switchable structure + MILP vs. construction-free O(remaining-path) test.*
5. **Deadlock-Free Online Plan Repair in Multi-robot Coordination with Disturbances** — Coskun, O'Kane, Valtorta, FLAIRS-34 2021. [Link](https://journals.flvc.org/FLAIRS/article/view/128371) — on-the-fly swap of the order a robot pair passes a mutual collision region, deadlock-free by construction. **Adversarially, this is the closest in spirit** — a runtime pairwise order swap without offline switchable-graph construction. *Differentiation: coordination-space (continuous trajectories) pairwise obstacle analysis, not a grid/TPG path-disjointness-of-remaining-paths condition inside a committed-queue executor; also not event-triggered by stochastic delay magnitude.* Also cite **RMTRACK** (Gregoire, Čáp, Frazzoli, [arXiv 1603.08582](https://arxiv.org/abs/1603.08582)) as the fixed-order (no-overtake) baseline your rule relaxes.

## 4. "Truncation helps iff the map affords alternate routes" — formal reroutability predicting execution-policy effectiveness

**Verdict: OPEN. Map-feature → *planner* performance prediction is published; no found work formalizes map route-redundancy as a predictor of *execution-policy* (truncation/replan) effectiveness under delays. This empirical law is likely your safest novelty claim, but position it against the map-feature literature.**

Closest prior art:

1. **Betweenness Centrality in Multi-Agent Path Finding** — Ewing et al., AAMAS 2022. [PDF](https://www.ifaamas.org/Proceedings/aamas2022/pdfs/p400.pdf). Std-dev of betweenness centrality predicts congestion/hardness. *Differentiation: predicts planning difficulty, not whether an execution-time truncation policy pays off; your claim is a conditional about policy effectiveness, not instance hardness.*
2. **Empirical Hardness in Multi-Agent Pathfinding: Research Challenges and Opportunities** — arXiv Dec 2025. [arXiv 2512.10078](https://arxiv.org/abs/2512.10078). Survey of instance features vs. hardness. *Differentiation: same axis (hardness) — explicitly does not treat execution robustness.*
3. **No Panacea in Planning: Algorithm Selection for Suboptimal MAPF** — arXiv 2024. [arXiv 2404.03554](https://arxiv.org/abs/2404.03554); and Sigurdson & Bulitko, [Automatic Algorithm Selection in MAPF](https://www.semanticscholar.org/paper/ec1393b702c9b530a5edb2959851f65bcd467e3f). *Differentiation: selects among planners from map features (incl. CNN-on-map); nobody selects among execution policies.*
4. **A Quality Diversity Approach to Automatically Generate MAPF Benchmark Maps** — arXiv 2024. [arXiv 2409.06888](https://arxiv.org/abs/2409.06888). Generates maps varied along feature axes. *Differentiation: useful tooling to test your law across a reroutability spectrum; does not state or test the law.*
5. Corridor-topology observations appear anecdotally (e.g., [Anytime Lifelong MAPF in Topological Maps](https://ksp.etri.re.kr/ksp/article/file/66769.pdf), ETRI; Flatland 2020 rail-replanning reports) — corridors limit bypasses and make replanning less effective — but as remarks, never as a formalized reroutability metric with a predictive claim.

## Cross-cutting caveats (adversarial notes)

- The **Zahrádka et al. line (2509.10284 + ICAART 2025 + 2604.25567)** is an active 2025–2026 group converging on your claim-1 territory (unmodified solver, delay-triggered replanning from current positions). Expect a near-future paper closing the gap; differentiate on *unilateral per-robot prefix truncation*, *lifelong* setting, *dual asynchronous timescales*, and *induced rerouting through guided PIBT* rather than synchronous global replans.
- For claim 3, the safety lemma (disjoint remaining paths ⇒ no wait-for cycle for the swapped pair) is implied by TPG acyclicity arguments in the BTPG/SES papers; a reviewer may call it a special case. Frame the contribution as the *construction-free, bounded, event-triggered* deployment, with Coskun-O'Kane-Valtorta 2021 and BTPG's FCFS rule as the two nearest neighbors.
- LoRR-specific: no 2026-edition entries or system papers describing executor-side mechanisms under the new stochastic-delay model were found ([leagueofrobotrunners.org](https://www.leagueofrobotrunners.org/), [ICAPS-24 demo paper](https://harabor.net/data/papers/lorr-demo-icaps24.pdf), [AAMAS 2026 competitions page](https://cyprusconferences.org/aamas2026/competitions/)); prior-edition winner code (e.g., [Pikachu/MAPF-LRR2023](https://github.com/DiligentPanda/MAPF-LRR2023)) predates delays.

Sources: [arXiv 2604.25567](https://arxiv.org/abs/2604.25567), [arXiv 2509.10284](https://arxiv.org/abs/2509.10284), [PlanRob-23 paper 14](https://icaps23.icaps-conference.org/program/workshops/planrob/PlanRob-23_paper_14.pdf), [PIE ICAPS-24](https://people.eng.unimelb.edu.au/pstuckey/papers/ICAPS24.pdf), [arXiv 2401.00315](https://arxiv.org/abs/2401.00315), [arXiv 2508.04849](https://arxiv.org/abs/2508.04849), [arXiv 2412.15908](https://arxiv.org/abs/2412.15908), [arXiv 2403.18145](https://arxiv.org/abs/2403.18145), [arXiv 2312.04190](https://arxiv.org/abs/2312.04190), [FLAIRS-34 Coskun et al.](https://journals.flvc.org/FLAIRS/article/view/128371), [arXiv 1603.08582](https://arxiv.org/abs/1603.08582), [arXiv 1612.05309](https://arxiv.org/abs/1612.05309), [arXiv 2004.08025](https://arxiv.org/abs/2004.08025), [arXiv 2511.21886](https://arxiv.org/abs/2511.21886), [RHCR AAAI-21](https://cdn.aaai.org/ojs/17344/17344-13-20838-1-2-20210518.pdf), [Ewing AAMAS-22](https://www.ifaamas.org/Proceedings/aamas2022/pdfs/p400.pdf), [arXiv 2512.10078](https://arxiv.org/abs/2512.10078), [arXiv 2404.03554](https://arxiv.org/abs/2404.03554), [arXiv 2409.06888](https://arxiv.org/abs/2409.06888), [SADG feedback scheme](https://www.researchgate.net/publication/344622085_A_Feedback_Scheme_to_Reorder_a_Multi-Agent_Execution_Schedule_by_Persistently_Optimizing_a_Switchable_Action_Dependency_Graph), [Zahrádka ICAART-25](https://www.scitepress.org/Papers/2025/133197/133197.pdf), [leagueofrobotrunners.org](https://www.leagueofrobotrunners.org/)

---

# Research Brief: Grounding Literature + Formalization Proposals (LoRR 2026 paper)

---

## A. Reroutability-Adaptive Execution (gated plan truncation)

### Grounding literature
1. **Guidance Graph Optimization for Lifelong Multi-Agent Path Finding** — Zhang et al., IJCAI 2024 — [arxiv.org/abs/2402.01446](https://arxiv.org/abs/2402.01446). Edge-weighted guidance graphs to redistribute traffic; establishes that per-location traffic structure (not map-family labels) is the right granularity.
2. **Online Guidance Graph Optimization for Lifelong MAPF** — Zhang et al., 2024/25 — [arxiv.org/abs/2411.16506](https://arxiv.org/html/2411.16506v1). Online (time-varying) guidance updated from observed traffic — the precedent for *online* per-region measures driving executor behavior.
3. **Betweenness Centrality in Multi-Agent Path Finding** — Aguilera et al. (AAMAS extended abstract) — [par.nsf.gov/biblio/10394919](https://par.nsf.gov/biblio/10394919); plus **Empirical Hardness in MAPF: Research Challenges and Opportunities**, AAMAS 2025 — [arxiv.org/abs/2512.10078](https://arxiv.org/pdf/2512.10078). High cell betweenness = choke points; hardness correlates with betweenness dispersion. Direct justification for a betweenness-based reroutability score.
4. **Pairwise Symmetry Reasoning for MAPF Search** — Li et al., AIJ/IJCAI — [arxiv.org/abs/2103.07116](https://arxiv.org/pdf/2103.07116). Gives the *formal corridor definition* used community-wide: a maximal chain of degree-2 vertices. Free corridor detector.
5. **G²VD Planner: Efficient Motion Planning with Grid-based Generalized Voronoi Diagrams** — [arxiv.org/abs/2201.12981](https://arxiv.org/abs/2201.12981). Distance-transform GVD gives per-cell clearance/corridor width in O(cells).
6. **Traffic Flow Optimisation for Lifelong MAPF** — Chen et al., AAAI 2024 — [arxiv.org/abs/2308.11234](https://arxiv.org/html/2308.11234v4). Congestion-spreading via alternative routes; evidence that alternative-path availability is the operative map property.

### Concrete proposal (cheapest sound formulation)
Precompute a **corridor-contraction graph** H: contract maximal degree-2 chains (Li et al.'s corridor definition) into single edges; junctions become nodes. Then:
- Run **bridge/biconnected-component detection** (Tarjan, O(V+E)) on H. A cell whose corridor edge is a **bridge** has *zero* local rerouting alternatives; a cell in a 2-edge-connected block has ≥1 vertex-disjoint alternative.
- Per-cell score `R(c) = [not on bridge] × min(clearance(c), w_max) / (1 + corridorLen(c)/L₀)` — clearance from one distance-transform pass, corridor length from the contraction. Store as a byte map → **O(1) lookup, seconds of preprocessing** (far under the 30-min budget).
- Optional refinement: detour ratio `δ(u,v)` between staged waypoints via 8–16 **landmark distances (ALT/differential heuristics)** — still precomputable, O(#landmarks) per query.
- **Gate**: truncate a delayed agent's plan only if mean R over its next d committed cells ≥ θ (one global threshold, tuned once — replaces per-map-family hardcoding).

### Experimental story
Ablation with three executors: never-truncate, always-truncate, R-gated. Claim proved if R-gated ≥ max(both fixed policies) on *every* map family (recovers maze +19% while eliminating warehouse −16%). Add: (i) θ-sensitivity curve; (ii) per-event regret analysis — bin individual truncation events by local R, show measured benefit of truncation is monotone in R (mechanism evidence, not just endpoint win).

---

## B. Commitment-Depth Theory (hazard-rate optimal commit horizon)

### Grounding literature
1. **Multi-Agent Path Finding with Delay Probabilities** — Ma, Kumar & Koenig, AAAI 2017 — [researchgate link](https://www.researchgate.net/publication/311715074_Multi-Agent_Path_Finding_with_Delay_Probabilities). The canonical delay-hazard model for MAPF agents.
2. **Robust Multi-Agent Path Finding and Executing** — Atzmon et al., JAIR 2020 — [jair.org/index.php/jair/article/view/11734](https://jair.org/index.php/jair/article/view/11734). k-robust plans: k is a *static* commitment-robustness depth; we make it adaptive.
3. **Should I Replan? Learning to Spot the Right Time in Robust MAPF Execution** — 2026 — [arxiv.org/abs/2604.25567](https://arxiv.org/pdf/2604.25567). Closest recent work (learned replan-timing); our closed-form rule is the analytic counterpart/baseline they lack.
4. **Checkpointing à la Young/Daly: An Overview** — Benoit et al., IC3 2022 — [dl.acm.org/doi/10.1145/3549206.3549328](https://dl.acm.org/doi/10.1145/3549206.3549328). The √(2·cost/rate) optimal-interval formula and its robustness analysis — direct structural analog (commit interval vs failure rate).
5. **Ski-rental competitive analysis** — e.g., multislope ski rental, Lotker et al. — [arxiv.org/abs/0802.2832](https://arxiv.org/pdf/0802.2832); learning-augmented variants (NeurIPS 2025) — [openreview.net](https://openreview.net/forum?id=cSuPEKNyAo&noteId=PiqUb83hhk). Distribution-free guarantees for commit-vs-replan when λ is unknown.
6. **Age-replacement / hazard-rate maintenance theory** (Barlow–Hunter lineage; finite optimum iff increasing hazard) — [overview](https://metricgate.com/docs/optimal-age-replacement-policy/), [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0951832019307483).

### Concrete proposal
Per-agent delay process ≈ Poisson with empirical rate λᵢ (EWMA over observed delay events — you already estimate residual delay). Commit depth d costs: replan/patch overhead `c_r` amortized as `c_r/d` per step, plus stale-plan waste — a delay arriving mid-suffix invalidates on average half the remaining committed actions: `λᵢ·(d−1)/2·c_s`. Minimizing `f(d) = c_r/d + λᵢ c_s (d−1)/2` gives the **Young/Daly-form closed rule**:

  **d\*ᵢ = √(2 c_r / (λᵢ c_s))**, clipped to [1, d_max].

Provable properties to state in the paper: (i) f is strictly convex ⇒ unique minimizer; (ii) comparative statics: d\* ↓ in hazard, ↑ in replan cost (matches intuition and data); (iii) if hazard is *decreasing* (bursty delays) no finite optimum below d_max exists — commit long (age-replacement theorem analog); (iv) with unknown λ, doubling-trick on d is 2-competitive vs. best fixed d (ski-rental). Implementation: one EWMA counter and one sqrt per agent per window — hours of work.

### Experimental story
Sweep fixed d ∈ {1,2,4,8,16,∞} under injected delay rates λ ∈ {0.002,…,0.1}; show (a) measured throughput-vs-d is U-shaped with minimum where the formula predicts (model validation plot — the money figure), (b) adaptive d\*ᵢ matches or beats the best *oracle-tuned* fixed d in every regime without tuning, (c) per-agent heterogeneous λᵢ case where no fixed d can win.

---

## C. Matching-Optimality vs Throughput Paradox (congestion-internalizing assignment)

### Grounding literature
1. **Selfish Routing and the Price of Anarchy** — Roughgarden (MIT Press 2005) / Roughgarden & Tardos, JACM 2002 — [slides](https://www.cs.cornell.edu/timr/slides/mitorc.pdf). Formalizes exactly your phenomenon: individually-min-cost route choice ignores the congestion externality; PoA bounds quantify the ramp-up loss.
2. **Pigouvian marginal-cost tolls** — marginal-cost pricing makes equilibrium = social optimum; worst-case analysis in **Beyond Pigouvian Taxes** — [arxiv.org/abs/2107.12023](https://arxiv.org/pdf/2107.12023). The theoretical license for the toll term below.
3. **Flow-Based Task Assignment for Large-Scale Online MAPD** — 2025 — [arxiv.org/abs/2508.05890](https://arxiv.org/html/2508.05890v1). Congestion-aware edge costs in assignment at 20k+ agents; the strongest recent baseline to cite/compare (the "beyond-CATS" state of the art).
4. **Lifelong MAPF for Online Pickup and Delivery Tasks** — Ma et al., AAMAS 2017 — [dl.acm.org](https://dl.acm.org/doi/abs/10.5555/3091125.3091243); and **Task and Path Planning for MAPD** — Liu et al., AAMAS 2019 — [pdf](https://idm-lab.org/bib/abstracts/papers/aamas19a.pdf). The greedy/Hungarian assignment baselines whose ranking you observed inverting.
5. **Congestion-Aware Path Coordination Game with MDP Dynamics** — RA-L 2023 — [researchgate](https://www.researchgate.net/publication/366760968_Congestion-Aware_Path_Coordination_Game_With_Markov_Decision_Process_Dynamics). Game-theoretic congestion costs in warehouse robot coordination.
6. **Traffic Flow Optimisation for Lifelong MAPF** — Chen et al., AAAI 2024 — [pdf](https://ojs.aaai.org/index.php/AAAI/article/download/30054/31856). Congestion-cost route guidance; complements assignment-level tolls.

### Concrete proposal
**Pigouvian toll term in the heap-greedy objective.** Assignment cost becomes
`c(a,τ) = dist(a,τ) + β · Σ_{s ∈ P(a,τ)} α·t_s·x_s(ETA)`
where P is the cached static shortest path, segments s are **corridor-graph edges reused from Proposal A**, `x_s(ETA)` is a load counter of already-committed assignments predicted to occupy s in coarse ETA bins (e.g., 16-step bins), and `α·t_s·x_s` is the marginal-cost (Pigou) toll under affine latency `ℓ_s(x)=t_s(1+αx)`. Heap-greedy stays intact via standard **lazy re-evaluation**: on pop, recompute the toll with current counters; re-push if stale; after committing, add the path's load to the bins. All pieces (cached distances, corridor segments, counters) are O(1) per lookup — well under a day.

This *explains* the paradox in one sentence for the paper: min-cost greedy is a selfish-routing equilibrium that ignores the externality, so at ramp-up it floods the globally-cheap region (arbitrary order is accidental load-spreading); at steady state loads diffuse, tolls → 0, and the toll-augmented objective smoothly reduces to min-cost — predicting exactly the observed inversion.

### Experimental story
Three-way ablation (arbitrary-order greedy / min-cost greedy / toll-augmented) with throughput reported **separately for ramp-up and steady-state windows**: claim proved if toll-augmented ≥ both in *both* phases (resolves the inversion rather than picking a side). Sweep β from 0 (recovers min-cost) upward; plot per-segment **peak occupancy vs throughput** to show the mechanism (tolls flatten ramp-up load peaks); report wall-clock overhead of lazy re-evaluation to establish "free" cost.

---

## Cross-cutting note for the paper
All three contributions share one artifact — the **corridor-contraction graph + per-cell clearance/betweenness table** — so a single preprocessing section feeds A (gating), C (toll segments), and optionally B (location-dependent hazard λ(c)). That is a clean unifying narrative: *structure-aware execution and assignment from one cheap precomputed map abstraction*.

Sources: [GGO IJCAI'24](https://arxiv.org/abs/2402.01446), [Online GGO](https://arxiv.org/html/2411.16506v1), [Traffic Flow Optimisation AAAI'24](https://arxiv.org/html/2308.11234v4), [Betweenness in MAPF](https://par.nsf.gov/biblio/10394919), [Empirical Hardness in MAPF](https://arxiv.org/pdf/2512.10078), [Pairwise Symmetry Reasoning](https://arxiv.org/pdf/2103.07116), [G²VD Planner](https://arxiv.org/abs/2201.12981), [MAPF with Delay Probabilities](https://www.researchgate.net/publication/311715074_Multi-Agent_Path_Finding_with_Delay_Probabilities), [Robust MAPF & Executing JAIR](https://jair.org/index.php/jair/article/view/11734), [Should I Replan?](https://arxiv.org/pdf/2604.25567), [Young/Daly overview](https://dl.acm.org/doi/10.1145/3549206.3549328), [Multislope ski rental](https://arxiv.org/pdf/0802.2832), [Age-replacement policy](https://metricgate.com/docs/optimal-age-replacement-policy/), [Roughgarden slides](https://www.cs.cornell.edu/timr/slides/mitorc.pdf), [Beyond Pigouvian Taxes](https://arxiv.org/pdf/2107.12023), [Flow-Based Task Assignment](https://arxiv.org/html/2508.05890v1), [MAPD AAMAS'17](https://dl.acm.org/doi/abs/10.5555/3091125.3091243), [TA-Prioritized AAMAS'19](https://idm-lab.org/bib/abstracts/papers/aamas19a.pdf), [Congestion-Aware Coordination Game](https://www.researchgate.net/publication/366760968_Congestion-Aware_Path_Coordination_Game_With_Markov_Decision_Process_Dynamics)

---

# Paper Plan: LoRR 2026 Competition-System Paper

## 1. What prior LoRR papers look like, and what reviewers rewarded

### Jiang, Zhang, Veerapaneni, Li — "Scaling Lifelong MAPF to More Realistic Settings" (SoCS 2024, 9 pp., 2023 grand-prize winners, [arXiv 2404.16162](https://arxiv.org/abs/2404.16162))
The template to copy. Structure: Intro → Problem Definition → **Challenge 1: Limited planning time** → **Challenge 2: Congestion/myopia** → **Challenge 3: Model-reality gaps** → Conclusion. Each "challenge" section = (a) named technique they built (WPPL = windowed parallel PIBT+LNS; guidance graphs; agent disabling), (b) a focused ablation, (c) open research questions. Ablations covered 5 map classes (random 100–800, city 1k–3k, game 4k, warehouse 8k, sortation 10k agents; 12.2–97.7% density), metrics = throughput + planning time, with window-size, anytime, parallelization, guidance, and disabling ablations. Code + experiment settings public ([MAPF-LRR2023](https://github.com/DiligentPanda/MAPF-LRR2023)). Key move: framed the winning entry not as a system dump but as *evidence about what matters*, with 1–2 named algorithms per challenge.

### Yukhnevich & Andreychuk — "Enhancing PIBT via Multi-Action Operations" (EPIBT, [arXiv 2511.09193](https://arxiv.org/abs/2511.09193), LoRR-2024-era report)
One **named** contribution (EPIBT = PIBT with multi-action/rotation-aware operations), positioned against the LMAPF-T (turn-action) setting, plus composition with guidance graphs and LNS to claim SOTA in online LMAPF-T. Lesson: even a competition report gets traction when a single reusable primitive is named and isolated.

### Organizers' demo paper — Chan et al., "The LoRR: Competition Goals, Designs, and Implementation" (ICAPS 2024 demo, 3 pp., [PDF](https://harabor.net/data/papers/lorr-demo-icaps24.pdf))
Defines what the organizers consider publishable value: identifying "disconnection" challenges (turn actions, online lifelong operation), standardized benchmarks, reproducible open-sourced entries, best-known-solution archives. Explicitly: all entries and best solutions are open-sourced "to foster further research." A paper that quantifies a *disconnection* (planned vs. executed) speaks the organizers'/reviewers' language directly.

### Verstand / other LoRR-2024 winner papers
No indexed archival "Verstand" report surfaced in web search (likely only an Expo talk — check the [2024/2025 Virtual Expo playlists](https://www.youtube.com/playlist?list=PLlLnPGrmVZcPLf_TqnMqzzWrzTCQ-106m) and [leagueofrobotrunners.org/news](https://www.leagueofrobotrunners.org/news) for slides). Adjacent LoRR-derived papers that did land at top venues: Okumura-lab "Local Guidance for Configuration-Based MAPF" (AAAI-26), "Deploying Ten Thousand Robots: Scalable Imitation Learning" (arXiv 2410.21415), Anytime PIBT (arXiv 2504.07841). JAIR ran a **MAPF Special Track** (eds. Harabor & Koenig) — now closed, but it proves journal appetite; papers there accepted "extended versions of conference papers" and valued industrial-setting evaluations.

**Reviewer value signature (consistent across all of the above):**
1. One or two *named* algorithmic contributions, each isolable and reusable outside the competition.
2. Ablations on the official benchmark suite with throughput + compute-time, multiple densities/maps.
3. Open code + exact experiment configs (the field expects it; LoRR archives it anyway).
4. Framing around a *challenge/gap* rather than "here is our entry" — system-description-only papers land as demos/reports, not full papers.
5. Placement evidence (winner/track results) buys credibility but is not the contribution.

## 2. Venues with deadlines after 2026-07-22

| Venue | Deadline (verify when CFP posts) | Page limit | Fit |
|---|---|---|---|
| **ICRA 2027** | **Sep 15, 2026** (confirmed, [icra 2027](https://2027.ieee-icra.org/contribute/)) | 8 pp. incl. figures (6+2 typical RA-L-style) | Execution/delay angle fits; MAPF-at-scale less so |
| **AAMAS 2027** (Hanoi, May 3–7, 2027; a Warwick page also exists — verify) | Abstract ~**Oct 1, 2026**, paper ~Oct 8, 2026 (projected from AAMAS 2026 cycle; CFP not yet posted) | 8 pp. + refs (AAMAS format) | Strong fit: multi-agent coordination, scheduling×planning interaction |
| **ICAPS 2027** (Columbia, SC, summer 2027) | Abstract ~**early Dec 2026**, paper ~Dec 8, 2026 (projected from ICAPS 2026: Dec 2/8, 2025) | 8 pp. long / 4 pp. short + refs | Strong fit; LoRR organizers' home venue; also has demo + novel-applications tracks |
| **SoCS 2027** (20th) | ~**March 2027** (projected from SoCS 2026: abstract Mar 9 / paper Mar 16, 2026) | 8 pp. long / 4 pp. short (SoCS norm) | Best precedent fit — the Jiang et al. template venue; friendly to competition papers |
| **IROS 2027** | **Mar 1, 2027** (confirmed, [ieee-ras listing](https://www.ieee-ras.org/event/call-for-papers-paper-submission-deadline-iros-2027-ieee-rsj-international-conference-on-intelligent-robots-and-systems-iros-27403-0/)) | 8 pp. | Executor/delay-robustness angle |
| **JAIR** (regular track; MAPF special track is **closed**) | Rolling | No hard limit (~30–50 pp. typical) | Extended version after a SoCS/ICAPS paper |
| **AIJ** | Rolling; no active MAPF special issue found | No hard limit | Same extended-version path |

**Recommended path:** SoCS 2027 (~Mar 2027) or ICAPS 2027 (Dec 2026) full paper as primary; AAMAS 2027 (Oct 2026) only if the paper is ready 2.5 months post-freeze; JAIR regular-track extended version afterward. ICRA Sep 15, 2026 is feasible only for a narrow executor-robustness cut.

## 3. Paper skeleton

**Headline: (i) executor-induced replanning via predicted-state feedback + residual-delay estimation.** Rationale: it directly targets the organizers' stated "disconnection between computed solutions and execution environments" (G1 of the demo paper), it is the most novel relative to WPPL/EPIBT/guidance-graph prior art (which saturate the pure-planning story), and it generalizes beyond LoRR. Candidates (ii) reroutability-gated commitment and (iii) construction-free runtime overtaking are natural *children* of the headline — both are mechanisms for acting under execution uncertainty. (iv) dual-timescale scheduling race + guards is the secondary named contribution (scheduling track). (v) warehouse matching paradox is a finding/observation, not a contribution — use it as a punchy analysis subsection and open problem.

**Working title:** "Planning Against Your Own Executor: Predicted-State Feedback for Lifelong MAPF Under Delay" (LoRR 2026 winning/placed entry).

1. **Introduction** — the planning-execution disconnection; LoRR 2026 as testbed; placement result; contributions list (2 named systems + 1 finding).
2. **Problem setting** — LoRR 2026 model (execution/delay semantics, tracks), notation.
3. **Challenge 1 — Executing under delay** *(headline)*
   - 3.1 Predicted-state feedback loop + **residual-delay estimator** (name it, e.g. "RD-PSF").
   - 3.2 **Reroutability-gated commitment** (ii): commit horizon gated by an online reroutability test.
   - 3.3 **Construction-free runtime overtaking** (iii).
   - Ablation block A (below).
4. **Challenge 2 — Scheduling at two timescales** *(secondary)*
   - **Dual-timescale scheduling race + guards** (iv). Ablation block B.
5. **Analysis: the warehouse matching paradox** (v) — when better matching hurts throughput; controlled demonstration + hypothesis. Frame as open research question (Jiang-style).
6. **Competition results** — final leaderboard, per-domain breakdown, compute profile.
7. **Related work** — WPPL, EPIBT, guidance graphs, LaCAM/PIBT line, execution-robust MAPF (MAPF-DP, robust execution policies).
8. **Conclusion + open challenges**; code release statement.

Short-paper cuts: SoCS 4-pager = Sections 3 + 6 only; ICRA/IROS cut = Sections 3 + 6 with executor emphasis.

## 4. Ablation matrix to log DURING the competition (before 2026-07-22 freeze)

All runs into `experiments/log.md` conventions; every cell = official simulator, official time limits, output JSON archived (planned *and* executed actions — PlanViz-compatible), plus git SHA + config hash.

**Common protocol**
- Instances: full official LoRR 2026 evaluation set, plus the classic 5-domain spread (random / city / game / warehouse / sortation) at ≥3 team sizes each (low / competition / stress density).
- Seeds: **5 seeds minimum per cell** (delay realizations make variance real; 5 is the floor for error bars reviewers accept).
- Metrics per run: throughput (tasks finished), per-step planning time (mean/p95), replans triggered, executed-vs-planned divergence (delay steps absorbed), collisions/timeouts, and for scheduling: task latency distribution + matching cost.
- Baselines to run under identical harness: (a) plain PIBT, (b) WPPL/MAPF-LRR2023 (2023 winner, open source), (c) EPIBT if code available, (d) your own system with each contribution disabled.

**Block A — headline (executor feedback), factorial where cheap, one-factor-off otherwise**

| ID | Configuration | vs. |
|---|---|---|
| A0 | Full system | — |
| A1 | − residual-delay estimator (assume zero residual / naive last-observed delay) | A0 |
| A2 | − predicted-state feedback (plan from commanded state) | A0 |
| A3 | − reroutability gate (fixed commit horizon; sweep horizon ∈ {1, 2, 5, 10}) | A0 |
| A4 | − runtime overtaking | A0 |
| A5 | A2+A1 together (classic open-loop baseline) | A0 |
| A6 | Delay-severity sweep: run A0 and A5 across the delay regimes the simulator exposes (or induced via time-limit throttling) | curve, not point |

**Block B — scheduling**

| ID | Configuration |
|---|---|
| B0 | Full dual-timescale race + guards |
| B1 | Slow timescale only |
| B2 | Fast timescale only |
| B3 | Race without guards (must log guard-trigger counts + any failures guards prevented) |
| B4 | Greedy nearest-task baseline; B5 optimal one-shot matching (Hungarian) — B4/B5 also feed Section 5's paradox |

**Block C — matching paradox evidence (Section 5)**
- Warehouse maps only: sweep matching quality knob (greedy → k-suboptimal → optimal) × 3 densities × 5 seeds; log throughput AND congestion proxies (edge occupancy, wait fraction, corridor contention) so the *mechanism* is arguable, not just the anomaly.

**Checklist (do before freeze)**
- [ ] Freeze baseline binaries (PIBT, WPPL, EPIBT-if-available) and record versions/SHAs.
- [ ] Script the full A/B/C matrix as reproducible configs (one YAML/JSON per cell) checked into the repo.
- [ ] 5 seeds × every cell above on the official instance set; archive raw output JSONs (planned+executed), not just summary numbers.
- [ ] Log per-step timing and guard/gate/overtake trigger counts (instrumentation you cannot re-add post-freeze).
- [ ] Capture at least one PlanViz-ready trace per domain showing delay absorption and an overtake event (paper figures).
- [ ] Snapshot leaderboard standing + best-known-solution counts at freeze.
- [ ] Tag the exact submitted commit; prepare public repo (LoRR open-sources entries regardless — get ahead of it with a README + configs).
- [ ] Record hardware spec of eval machine for the compute-profile table.
- [ ] Cross-index every `experiments/log.md` A/B entry with the A/B/C IDs above; fill any missing cell before 2026-07-22.

**Deadline-driven writing plan:** ICRA cut due Sep 15, 2026 (optional); AAMAS abstract ~Oct 1, 2026 (stretch); **ICAPS 2027 full paper ~Dec 2026 (primary)**; SoCS 2027 ~Mar 2027 (fallback/second paper for the scheduling story); JAIR regular-track extension mid-2027.

Sources: [SoCS 2024 paper](https://ojs.aaai.org/index.php/SOCS/article/view/31565) / [arXiv 2404.16162](https://arxiv.org/abs/2404.16162), [MAPF-LRR2023 code](https://github.com/DiligentPanda/MAPF-LRR2023), [EPIBT arXiv 2511.09193](https://arxiv.org/abs/2511.09193), [LoRR demo paper PDF](https://harabor.net/data/papers/lorr-demo-icaps24.pdf) / [OpenReview](https://openreview.net/forum?id=mPmCnEHTvJ), [LoRR site](https://www.leagueofrobotrunners.org/), [Expo 2025](https://expo25.leagueofrobotrunners.org/), [MAPF-Competition GitHub](https://github.com/MAPF-Competition), [SoCS 2026 CFP](https://socs26.search-conference.org/), [ICAPS 2026 CFP](https://icaps26.icaps-conference.org/calls/cfp/), [AAMAS 2026 CFP](https://cyprusconferences.org/aamas2026/call-for-papers-main-track/), [AAMAS 2027 (Warwick page)](https://warwick.ac.uk/fac/sci/dcs/aamas2027/), [ICRA 2027 contribute](https://2027.ieee-icra.org/contribute/), [IROS 2027 deadline](https://www.ieee-ras.org/event/call-for-papers-paper-submission-deadline-iros-2027-ieee-rsj-international-conference-on-intelligent-robots-and-systems-iros-27403-0/), [JAIR MAPF special track](https://jair.org/index.php/jair/SpecialTrack-MAPF), [Local Guidance arXiv 2510.19072](https://arxiv.org/abs/2510.19072), [LoRR Expo videos](https://www.youtube.com/playlist?list=PLlLnPGrmVZcPLf_TqnMqzzWrzTCQ-106m).