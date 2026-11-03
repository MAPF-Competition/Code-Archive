# Literature lens: SOTA task assignment for lifelong/online MAPF, mapped to TopkHungarianGreedyScheduler

Scope: the scheduler `TOPK_HUNGARIAN_GREEDY` and our `lookahead` extension (top-K
soon-to-finish busy robots added to the matching at their completion endpoint, with a
remaining-path cost offset; their claim steers free robots away but is not written
back). Files of record:
`solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp`,
`solution/src/scheduler/scheduler_dispatch.cpp`,
`solution/src/utils/config.{hpp,cpp}`,
`solution/readme/scheduler/loop/lookahead_FINAL.md`,
`solution/readme/scheduler/loop/*.csv`.

Web access: AVAILABLE (WebSearch/WebFetch). Several arXiv PDFs would not decompress
through WebFetch (binary streams); for those I relied on the HTML/ar5iv mirror or the
abstract page and marked confidence accordingly.

---

## TL;DR — where our scheduler sits in the literature

1. **Our base scheduler = "G-OPT" in the literature.** GRAND (Gaber et al., 2025,
   arXiv:2512.03194) names the standard baseline `G-OPT` = *min-cost bipartite matching
   between **free** agents and **open** tasks, edge cost = shortest-path distance,
   solved via Hungarian / min-cost flow with dummies to square the matrix.* That is
   exactly `TopkHungarianGreedyScheduler` with `lookahead_pct=0`
   (`get_dist` = `source_weight*HM(robot.node→target) + task_metric`,
   topk_hungarian_greedy_scheduler.cpp:93-110; JV-Hungarian + greedy fallback,
   :448-639). So the baseline is squarely SOTA-standard; our top-K sparsification is
   the recognized scaling trick (full O(N²M) Hungarian is intractable at N≈1500+).

2. **The LoRR-24 Task-Scheduling-track WINNER beat G-OPT with a *heuristic* cost
   ranking, not optimal matching.** Multiple 2025 papers describe "LRR WINNER" as
   "a heuristic that ranks agent-task pairs using a customized cost metric", and use
   G-OPT (optimal min-cost matching) as the *baseline it beats*. Lesson: on these maps,
   **the cost metric matters more than matching optimality.** Our `source_weight`
   knob (cfg default 3, config.hpp:607) is exactly that kind of metric customization —
   and the project's own data shows it is map-dependent (w=1 best on fulfill-A/B, w=5
   best on bos/maze-B/orz, config.hpp:509-516). This is the single highest-leverage
   literature signal for our scheduler.

3. **Our lookahead extension IS a known idea ("availability anticipation" /
   "pre-scheduling"), and it is genuinely NOVEL relative to the LoRR-grade competition
   schedulers** (G-OPT, LRR WINNER, GRAND all assign **free agents only**). Two papers
   match our mechanism almost line-for-line and both report large gains from
   anticipating soon-to-free agents instead of waiting for them to idle:
   - **Online Proactive Multi-Task Assignment with Resource Availability Anticipation**
     (arXiv:2310.02353): "if `t_R_{τ,a} < τ + H` then append a to A_τ(H)" — include an
     agent in the assignable set iff its last-task completion time falls inside horizon
     H, and use its *predicted final position* as the source for the cost. This is
     identical in spirit to our `is_lookahead`, `lookahead_source_node` (endpoint),
     `lookahead_offset` (remaining path), build_lookahead_pool :113-184.
   - **Foresee and Act Ahead** (arXiv:2412.06425): Hungarian (Hybrid-KM) with predictive
     pre-scheduling; idle robots pre-scheduled, *working* robots re-assigned when a
     predicted task has smaller cost. Reports Empty-Running-Rate 36.6%→20.6% (−43.7%)
     and mean pickup time −43.8% vs a non-anticipatory baseline.

4. **Multi-task chains (our queue_depth≥2) = capacitated MAPD / sequence assignment.**
   The literature uses this for *capacitated* agents (carry many items). Our agents are
   single-task, so chain-reservation just blocks tasks the chained agent may never
   reach — which is why our data killed it (net −3..−8%, queue_depth_x_pct.csv). The
   correct literature analogue of "reassign mid-flight" is **regret/marginal-cost
   reallocation (RMCA)**, not pre-claimed chains.

5. **Congestion-aware cost is SOTA for *flow-based* assignment**, but our own past
   attempt was washout-grade. Flow-Based TA (arXiv:2508.05890) bakes congestion into
   *edge* cost of a spatial flow network (`FCost(e)=1+p_v+c_e`, vertex + contraflow);
   this works because the flow model has per-cell edges to load. Our pairwise HM cost
   has nowhere natural to attach per-cell load, matching the FINAL.md note that
   congestion-aware cost was "= шум". Lower priority for us.

---

## The methods, with concrete mappings

### A. G-OPT / min-cost bipartite matching of FREE agents → tasks  (our exact baseline)

- **Source.** GRAND, Gaber, Alharbi, Gammelli, Zardini, 2025, arXiv:2512.03194
  ("min-cost bipartite matching … totally unimodular … solved as min-cost flow or
  Hungarian after adding dummies"). Also the classic optimal-assignment formulation in
  *Optimal Target Assignment and Path Finding for Teams of Agents* (Ma & Koenig, 2016,
  arXiv:1612.05693).
- **Mapping.** `TopkHungarianGreedyScheduler` is G-OPT plus two scaling tricks: (i)
  top-K column sparsification (M' = union of each robot's K nearest tasks,
  :532-551) and (ii) anytime row-bounded JV with greedy fallback (:462-507, 621-638).
  These are correct and standard. No change recommended to the core.
- **Benefit / effort.** None new — confirms the base is sound. Effort: 0.

### B. "LRR WINNER" — heuristic cost ranking beats optimal matching  (HIGHEST LEVERAGE)

- **Source.** Described as the LoRR-24 TS-track winner in benchmark/related work
  ("a heuristic that ranks agent-task pairs using a customized cost metric"; baseline
  `G-OPT` is the optimal min-cost matching it outperforms). The LoRR-24 winning *team*
  is "No Man's Sky" (E. Yukhnevich & A. Andreychuk), whose combined-track method is
  published as *Enhancing PIBT via Multi-Action Operations* (arXiv:2511.09193). NOTE for
  reviewer: this is very likely **this project's own prior competition entry** (project
  owner = egorvyukhnevich@gmail.com) — so the "customized cost metric" is plausibly an
  ancestor of the current `source_weight`/`task_metric` formula. Treat the published
  text as design intent, verify against our code (confidence on the *identity* link: 6).
- **Concrete takeaway for us.** Optimality of the matching is *second-order*; the cost
  metric is first-order. We already expose `source_weight`; the literature says the next
  wins come from **smarter per-pair cost**, e.g. service-time / idle-time terms (see C, F)
  rather than from a better solver. Our top-K + Hungarian is already past the point of
  diminishing returns on matching quality at these N.
- **Effort.** Metric tweaks are cheap (cost lives in one function, get_dist :93-110).

### C. Idle-Time Optimization (ITO) — min-cost flow with an *availability* bias  (DIRECT)

- **Source.** *Idle Time Optimization for Target Assignment and Path Finding in
  Sortation Centers*, Kou, Peng, Ma, Kumar, Koenig, AAAI-20, arXiv:1912.00253. Min-cost
  **max-flow** assignment using *estimated arrival time* as the path cost to minimize
  total station idle time; an explicit tie-break penalty "bias[es] agents toward earlier
  working slots … making themselves available sooner for new tasks in the lifelong
  version". Reported +10–11% throughput/capacity (up to 350 agents).
- **Mapping.** This is the formal sibling of two of our knobs at once:
  (i) "estimated arrival time as cost" ≈ our `lookahead_offset` (remaining path to
  completion) feeding the cost; (ii) "bias toward earlier availability" ≈ our
  `lookahead_offset_weight` (penalize the completion-wait, get_dist :106-107). The
  difference: ITO optimizes *station idle time* globally; we optimize *task pickup
  distance*. The principle "let near-free agents pre-commit, weighted by how soon they
  free" is exactly validated here.
- **Benefit.** Strong theoretical backing for the lookahead direction; suggests the
  *offset weight* should not be neutralized away — our FINAL.md found offset_weight
  "neutral / убивает rand", but ITO implies a **map-gated** offset weight (heavier on
  congested maps where late availability really hurts) may recover the maze/room cases
  without the rand penalty. Worth a gated re-sweep (see Recommendations).
- **Effort.** Low — `lookahead_offset_weight` already exists (config.hpp:642); only the
  gating (`*_RANDOM_ONLY`-style) is new.

### D. Availability anticipation / receding-horizon pre-scheduling  (OUR EXTENSION, named)

- **Sources.**
  - *Online Proactive Multi-Task Assignment with Resource Availability Anticipation*,
    arXiv:2310.02353. Rule: agent a is assignable at horizon H iff `t_R_{τ,a} < τ + H`;
    use a's predicted final position as the new source. Result: with more tasks than
    agents, anticipation H(1..5) sharply cuts idle time and raises task-allocation %
    vs reactive H(0); variable-horizon H(v) best.
  - *Foresee and Act Ahead*, arXiv:2412.06425 (Hybrid-KM, Hungarian + prediction):
    pre-schedule idle robots, re-assign working robots to predicted tasks with smaller
    cost; false-prediction trips kept <1% (MTR); Empty-Running-Rate −43.7%.
  - *Dynamic MRTA under Uncertainty* (SCoBA), Choudhury et al., RSS 2020, for the
    uncertainty-aware "complete lookahead" variant.
- **Mapping.** build_lookahead_pool (:113-184) is precisely the "append soon-free agents,
  positioned at predicted endpoint" mechanism. Differences worth noting vs the papers:
  - **They predict on a fixed time horizon H; we select a fixed *count* K (or pct of
    free_tasks).** arXiv:2310.02353's H(v) "variable horizon" result suggests a
    **horizon-gated** selection (include busy robot iff `remaining ≤ H`) could beat a raw
    count — it self-adapts to map speed and avoids the fulfill K=1000 blow-up
    (bigK CSV: fulfill-A K=1000 → 9599 vs 9737 base, −1.4%, and scheduler solve time
    39ms→217ms). A remaining-path threshold is cheap: we already compute `remaining`
    (:147-152) and `by_remaining` is sorted (:160).
  - **They allow re-assigning a *working* robot to a better predicted task; we never
    write the lookahead assignment back** (solve restore, :727-732). That is the safe,
    framework-correct choice given LoRR's `validate_task_assignment` race
    (scheduler_dispatch.cpp:100-160 documents the Manhattan≤2 race guard). Do not adopt
    Foresee's write-back blindly — it would re-introduce the reassign race the dispatch
    layer is carefully avoiding.
- **Benefit (our data confirms).** adaptive-pct, median-of-repeats summed by map type:
  pct=0 TOTAL 41603 → pct=20 TOTAL **45146 (+8.5%)**, driven by RANDOM 33136→37039
  (+11.8%); MAZE 1136→1017 and ROOM 2299→2178 regress slightly
  (lookahead_adaptive_pct_freetasks.csv). Consistent with FINAL.md's +5.6% headline on a
  different aggregation. This is a real, literature-backed effect.
- **Effort.** Horizon-gating: low. Anything touching write-back: high + risky.

### E. RHCR — rolling-horizon decomposition  (architecture context, not assignment)

- **Source.** *Lifelong MAPF in Large-Scale Warehouses* (RHCR), Li, Tinka, Kiesel,
  Durham, Kumar, Koenig, AAAI-21, arXiv:2005.07371; code github.com/Jiaoyang-Li/RHCR.
  RHCR replans a Windowed-MAPF every h steps over a w-step window; **task assignment is
  an external module** ("new goal locations are assigned by the task assigner for agents
  that did [finish]").
- **Mapping.** RHCR's "assign new goals only to agents that finished" = assign FREE
  robots only = our base loop. Our scheduler is the *task assigner* RHCR leaves abstract.
  RHCR's contribution (pliable windowed planning) is orthogonal to us — relevant to the
  planner/executor, not the scheduler. No direct port.
- **Benefit/effort.** None for the scheduler. Listed to bound scope.

### F. Regret / marginal-cost reallocation (RMCA)  (the *correct* "reassign" analogue)

- **Source.** *Integrated Task Assignment and Path Planning for Capacitated MAPD*
  (RMCA), arXiv:2110.14891. Assign the task with **maximum regret** (cost gap between
  best and 2nd-best agent) first; anytime improvement randomly de-allocates and
  reallocates poor assignments. SOTA warehouse dispatch "uses a greedy solution … based
  on marginal cost or regret on marginal cost."
- **Mapping.** Two usable ideas without touching write-back safety:
  - **Regret-ordered greedy fallback.** Our fallback (:621-638, and solve_greedy_heap
    :642-679) is nearest-first per robot. A regret ordering — process the *task* whose
    (best − 2nd-best robot) cost gap is largest first — is a well-known quality bump over
    plain greedy and is exactly the "LRR WINNER beats G-OPT via better ranking" lesson
    (B). It only changes the *order* of greedy assignment, not the matching contract.
  - **Marginal-cost lookahead selection.** Instead of choosing lookahead robots purely by
    smallest `remaining` (:160), choose by *marginal benefit* (how much a soon-free robot
    lowers the assignment cost of the task it would claim vs the best free robot). Targets
    the same "claim only when it actually helps" intuition the offset weight tries to.
- **Benefit.** Medium; regret ordering is a classic few-percent win on assignment quality.
- **Effort.** Regret fallback: medium (needs 2nd-best per task; top-K rows already give
  it cheaply). Marginal-cost selection: medium.

### G. Flow-based assignment with congestion-aware edge cost  (scaling + congestion)

- **Source.** *Flow-Based Task Assignment for Large-Scale Online MAPD*, arXiv:2508.05890.
  Embeds agents+tasks in a spatial min-cost-flow network (no pairwise distances); edge
  cost `FCost(e)=1+p_v+c_e` (vertex congestion + contraflow), solved with LEMON (faster
  than Gurobi). Crucially: **greedy is only ~1–15% behind optimal flow**
  (Warehouse-Small 600 agents: flow 5836 vs greedy 5585, +4.49%; Sortation-Large 20k:
  +11.4% unconstrained, +15.9% under 1s). **No lookahead / no busy-agent reservation.**
- **Mapping.** (i) Confirms that at our N our top-K-Hungarian (near-optimal) is already
  within a few % of any matching, so matching effort is capped (reinforces B). (ii) Their
  congestion lives in *graph edges*; our pairwise HM cost cannot host per-cell load
  cleanly — matching FINAL.md's "congestion-share не двигался, эффект = шум". (iii) Their
  scalability story (flow stays <0.01s vs Hungarian timing out at 16–20k agents) is the
  argument for our greedy-heap branch above `threshold` (solve :699-706) — keep it.
- **Benefit.** Low-direct; mostly a "don't bother re-trying pairwise congestion cost"
  signal and validation of the greedy fallback at scale.
- **Effort.** A true spatial-flow rewrite is high and changes the whole scheduler; not
  worth it given greedy is within a few % and our N is mid-range.

### H. GRAND — learned guidance + min-cost-flow rebalancing + local assignment  (frontier)

- **Source.** GRAND, arXiv:2512.03194. GNN (RL-trained) emits a desired distribution of
  **free** agents over an aggregated graph → min-cost-flow region rebalancing → small
  local assignment problems, all under 1s. Beats LRR WINNER by ~10% (medium) / 4.3%
  (largest), up to 500 agents.
- **Mapping.** GRAND's win is *spatial rebalancing of where free agents are*, not better
  per-pair matching — orthogonal-ish to lookahead. The lightweight, non-learned piece we
  could borrow: **demand-supply rebalancing** — bias assignment to pull free robots
  toward task-dense regions (a region-level prior added to `task_metric`), echoed by
  *very-large-scale MRTA via robot redistribution* (ScienceDirect 2025). This is a
  congestion/locality idea, not a matching idea.
- **Benefit.** Potentially large but high-variance; the learned core is out of scope
  (submission is a single non-learned flagship). A hand-crafted region prior is a
  separate research line, not a tweak.
- **Effort.** High.

---

## Mapping table (method → adaptation → benefit → effort → confidence)

| # | Method (source) | Adapt to TopkHungarianGreedy | Expected benefit | Effort | Conf |
|---|---|---|---|---|---|
| A | G-OPT min-cost matching (GRAND'25; Ma&Koenig'16) | already = base (pct=0) | confirms base is SOTA-standard | 0 | 9 |
| B | LRR-WINNER heuristic ranking beats optimal matching | invest in cost metric, not solver; map-gate `source_weight` | medium-high (metric is first-order) | low | 7 |
| C | Idle-Time-Optimization flow w/ availability bias (Kou'20) | map-gated `lookahead_offset_weight` (heavier on congested) | +recover maze/room w/o rand loss | low | 7 |
| D | Availability anticipation / pre-scheduling (2310.02353, 2412.06425) | **horizon-gated** lookahead select (`remaining≤H`) instead of count/pct | self-adapts; fixes fulfill K-blowup; keeps +8.5% rand | low | 8 |
| E | RHCR windowed replanning (Li'21) | n/a (planner-side, not assignment) | none for scheduler | n/a | 9 |
| F | Regret / marginal-cost reallocation (RMCA, 2110.14891) | regret-ordered greedy fallback; marginal-cost lookahead pick | medium (classic few-%) | medium | 7 |
| G | Flow-based TA, congestion edge cost (2508.05890) | keep greedy>threshold; don't retry pairwise congestion | low (validation) | n/a | 8 |
| H | GRAND learned guidance + flow rebalance (2512.03194) | optional hand-crafted region demand-supply prior | high/variance | high | 5 |

---

## Concrete recommendations for the next iterations (ranked)

1. **Horizon-gated lookahead selection (D, C).** Replace/augment the count/pct selection
   with "include busy robot iff `remaining ≤ H`" (we already compute `remaining`,
   :147-152). This is what arXiv:2310.02353 actually does, self-adapts to map speed, and
   directly addresses the fulfill K=1000 pathology (bigK CSV) and the scheduler-time
   blow-up (39→217ms). Flag-gated, default-off. Confidence 8.
2. **Map-gated offset weight (C).** Re-sweep `lookahead_offset_weight>1` but only on
   congested map types (the `*_RANDOM_ONLY`-style gate the project already uses).
   ITO's "earlier-availability bias" predicts this recovers maze/room (the two groups
   that regress at pct=20, adaptive_pct CSV) without the rand penalty FINAL.md saw.
   Confidence 7.
3. **Regret-ordered greedy fallback (F, B).** Order the greedy fallback by per-task regret
   (best−2nd-best, cheaply available from the sorted top-K rows). Pure ordering change,
   no write-back risk; embodies the "ranking beats optimal matching" competition lesson.
   Confidence 7.
4. **Do NOT** (a) write lookahead assignments back to the framework (re-introduces the
   reassign race scheduler_dispatch.cpp:100-160 guards), (b) re-pursue pairwise
   congestion cost (G + FINAL.md both say washout), or (c) revive queue_depth≥2 chains
   (capacitated-MAPD idea; our agents are single-task; data −3..−8%).

---

## Sources

- GRAND: Guidance, Rebalancing, and Assignment for Networked Dispatch in MAPF — Gaber,
  Alharbi, Gammelli, Zardini, 2025. https://arxiv.org/abs/2512.03194
- Flow-Based Task Assignment for Large-Scale Online MAPD, 2025.
  https://arxiv.org/html/2508.05890
- Idle Time Optimization for Target Assignment and Path Finding in Sortation Centers —
  Kou, Peng, Ma, Kumar, Koenig, AAAI-20. https://arxiv.org/abs/1912.00253
- Online Proactive Multi-Task Assignment with Resource Availability Anticipation, 2023.
  https://arxiv.org/abs/2310.02353  (ar5iv: https://ar5iv.labs.arxiv.org/html/2310.02353)
- Foresee and Act Ahead: Task Prediction and Pre-Scheduling Enabled Efficient Robotic
  Warehousing, 2024. https://arxiv.org/abs/2412.06425
- Integrated Task Assignment and Path Planning for Capacitated MAPD (RMCA), 2021.
  https://arxiv.org/abs/2110.14891
- Lifelong MAPF in Large-Scale Warehouses (RHCR) — Li, Tinka, Kiesel, Durham, Kumar,
  Koenig, AAAI-21. https://arxiv.org/abs/2005.07371 — code https://github.com/Jiaoyang-Li/RHCR
- Optimal Target Assignment and Path Finding for Teams of Agents — Ma & Koenig, 2016.
  https://arxiv.org/abs/1612.05693
- Dynamic Multi-Robot Task Allocation under Uncertainty and Temporal Constraints (SCoBA)
  — Choudhury et al., RSS 2020. https://www.roboticsproceedings.org/rss16/p068.pdf
- Enhancing PIBT via Multi-Action Operations — Yukhnevich & Andreychuk (LoRR-24 winner),
  2025. https://arxiv.org/abs/2511.09193
- The League of Robot Runners Competition: Goals, Designs, and Implementation —
  Chan et al., ICAPS 2024. https://idm-lab.org/bib/abstracts/papers/icaps24e.pdf
- Scaling Lifelong MAPF to More Realistic Settings (WPPL / team Pikachu), SoCS 2024.
  https://arxiv.org/abs/2404.16162 — code https://github.com/DiligentPanda/MAPF-LRR2023
