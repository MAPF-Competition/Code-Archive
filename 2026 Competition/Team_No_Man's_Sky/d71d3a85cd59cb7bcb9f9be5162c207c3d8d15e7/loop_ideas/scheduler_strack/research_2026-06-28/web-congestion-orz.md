# orz elephant — congestion/flow-aware assignment for chokepoint maps (S-track)

**Lens:** the orz gap (−0.480 vs competitor, ~43% of total S-track gap). Competitor
gets ~3× our orz throughput (8586 vs 2825) with the **same fixed-goal stock
planner**. The router cannot re-pick goals (verified below), so the only lever is
the SCHEDULER spreading demand across chokepoints.

**Date:** 2026-06-28. **Method:** code read (file:line) + web/literature. Source of
truth = code; where inferred/unmeasured I say so. RESEARCH ONLY — no edits/builds.

---

## 0. The decisive structural fact I verified (changes the whole picture)

The project already has a *correct, wall-aware* congestion mechanism — the
`DynamicHeuristicMatrix` (scheduler-DHM) — and the deleted `CONGESTION_GREEDY`
was removed precisely because "congestion-aware distances live in TOPK via DHM"
(commit `6a3c778`, 2026-06-19). **BUT the scheduler-DHM is a silent no-op on the
S-track**, because its only heat source lives in OUR executor, which the S-track
forces to stock. Chain of evidence:

1. The DHM congestion field is built from `get_movement_heatmap()`
   (`topk_hungarian_greedy_scheduler.cpp:218-223`, `recompute_congestion`).
2. The movement-heatmap is populated **only** by
   `collect_movement_heatmap_from_execution(env)`, called from our
   `solution/src/executor/executor_dispatch.cpp:4347` (`Executor::next_command`).
3. On S-track the executor is the STOCK `src/Executor.cpp` (unmodifiable). Its
   `next_command` (`src/Executor.cpp:17-20`) is literally just
   `DefaultPlanner::execute_next_command(...)`. It NEVER calls
   `collect_movement_heatmap_from_execution`. I grepped `default_planner/` and
   `src/Executor.cpp` for `movement_heatmap` → **zero hits**.
4. Therefore on S-track `get_movement_heatmap().read_max()==0` forever →
   `recompute` early-returns / penalty=0 → `get_scheduler_dynamic_hm().ready()`
   stays false → `dyn_or_hm` falls back to plain `get_hm().get` (`:130-138`).
   The congestion path is dead even if you set `dhm_lambda>0`.
5. Secondary gate: even with heat, `recompute_congestion` is gated
   `dhm_random_only && map_type != RANDOM → return` (`:177-179`) and
   `IRON_HARVEST → return` (`:174`). orz is `MapType::GAME`
   (`shared_env_bridge.cpp:138`), so it's blocked twice.

**Implication:** the highest-leverage move is NOT to invent a new congestion model —
it is to **give the existing wall-aware DHM a heat source that exists on S-track**.
The scheduler already receives a full `SharedEnvironment` snapshot every tick
(BACKGROUND: `pending_snapshot_ = env`, a full copy, `scheduler_dispatch.cpp:500`;
sync: `schedule_impl(env)` directly). From `env->curr_states[i].location` for all
agents the scheduler can build its OWN instantaneous **presence/traffic heatmap**
(no executor needed). That feeds the same wall-aware Dijkstra. This is the bridge
that makes the whole orz idea feasible on S-track. (Robot positions reach the
scheduler via `prepare_robots_and_task_pool` → `planning_state(env,i)` →
`fill_robots_from_roll`, `scheduler_dispatch.cpp:205-216`; `robots[r].node` is the
live cell. The raw `env->curr_states` is also right there.)

---

## 1. Why the stock planner cannot fix bad assignment (re-verified)

`default_planner/planner.cpp`:
- `setup_multistep_episode_state` takes `env->goal_locations[i].front().first` as
  the agent's goal (`:130`) and builds a per-goal heuristic `init_heuristic(...,
  goal_loc)` (`:117-119`).
- `update_guide_paths_once_for_multistep` runs one Frank-Wolfe traffic-flow pass
  (`frank_wolfe(trajLNS, updated, flow_end_time)`, `:190`).
- `run_multistep_pibt_once` runs PIBT over those fixed goals (`:227-271`),
  repeated for `num_steps` (`:387-398`).

The planner congestion-routes **to whatever goal the scheduler set** — it has no
code path to re-pick a destination. FW spreads *paths*, not *demand*. So when the
scheduler funnels K agents to goals behind one chokepoint, FW+PIBT must push all K
through it. **A congestion-blind scheduler manufactures demand collisions no
downstream router can undo within budget.** This is the orz paradox and it is fully
the scheduler's to fix on S-track. (Confidence 9 — read the functions.)

## 2. Why our scheduler is congestion-blind on orz (re-verified)

- `solve()` gate `n < threshold(2000)` is false on orz (N=4000) →
  `solve_greedy_heap` always (`topk_…:911-918`). The Hungarian is dead code there
  (matches `02_orz_gap.md`).
- `get_dist` (`:90-111`) = `source_weight·dyn_or_hm(robot→wp0) + task_metric[t]`
  with `dyn_or_hm == get_hm().get` on S-track (DHM off). No path-overlap / no
  corridor-load term. Each (r,t) scored in isolation against a STATIC heuristic.
- `task_metric[t]` (`update`, `:434-443`) = Σ static-HM between waypoints — also
  congestion-blind.
- `source_weight=5` (config.hpp:2056) over-weights "nearest to a pickup". The
  stock scheduler uses sw=1 honest makespan (`default_planner/scheduler.cpp:69-72`).

## 3. orz topology supports detours (so spreading CAN help)

`example_problems/game.domain/maps/orz900d.map`: octile, 656×1491, ~96 603 free
cells, N=4000 ⇒ ~4% density. Eyeballing mid-map rows shows rooms separated by `T`
and `@` blocks with multiple `....` corridor gaps between them — a structured game
map with **alternative routes**, not a single dead-end funnel. This matters:
GGO research (Zhang et al., IJCAI-2024) shows congestion penalties help *only where
detours exist*; "deadends and narrow corridors remain hard." orz has detours, so a
spreading penalty has somewhere to send the overflow. (Confidence 7 — visual +
density; not a graph-connectivity proof.)

---

## 4. Literature → concrete, code-fittable mechanisms

### 4a. Flow-Based Task Assignment for MAPD (Monash, arXiv 2508.05890, 2025)
THE most on-point paper. Formulates assignment as **min-cost flow on the
environment graph** (cell=node, source→agent-cells cap 1, task-cells→sink cap 1,
push min(n,m) units), extracting assignment AND a guide path by following positive
flow. Crucially:
- **Congestion is in edge COSTS, not capacities** (they explicitly do NOT enforce
  edge capacity; collisions left to the planner). Two congestion-aware costs:
  - **Flow-Traffic:** `FCost(e)=1 + p_v + c_e`, with vertex congestion
    `p_v=⌈(n_v−1)/2⌉` (n_v = agents accumulating at v) and contraflow
    `c_e=f_{v1,v2}·f_{v2,v1}`.
  - **Flow-Avg-Waiting:** `PCost(e)=1 + W_e/N_e` (historical waiting per edge),
    **decay γ=0.9 per step** to emphasize recent traffic.
- **Gains scale with congestion:** +0.67%…+15.91% over greedy; biggest at scale
  (20 000 agents on Sortation-Large = +15.91%). This is exactly the regime where
  WE lose (orz N=4000, fulfill N=10000).
- No zone decomposition — global on the full graph.

**Mapping to our code:** Flow-Avg-Waiting's `1+W_e/N_e` (decayed) ≈ our
movement-heatmap WAIT signal; Flow-Traffic's `p_v` ≈ a presence/traffic heatmap.
The DHM already turns a per-cell penalty field into a congestion-weighted *distance*
(`build_row`: `cost(forward into c)=graph_w + round(λ·norm·scale)`). So we don't
need to build a flow solver — feeding a traffic/wait field into the DHM gives the
SAME demand-spreading effect through the cost metric. (Their guide-path extraction
is a planner concern, fixed on S-track.)

### 4b. RMCA — regret-based marginal-cost assignment (Chen et al., arXiv 2110.14891)
Cited in-repo as the likely competitor approach (GRAND, LoRR-2024 winner family).
Assigns the task with **maximum regret** (best vs 2nd-best robot marginal cost)
first, to the lowest-marginal-cost robot; then anytime-LNS (destroy
random/worst/multiple) refines on actual path costs. We ALREADY have the regret
ordering as a flag (`greedy_regret_order`, `topk_…:690-701`) and a bounded
LNS-refine (`refine`, `:736-892`) — **both untested on S-track**. RMCA's "actual
delivery cost" ≈ feeding congestion-cost into the regret/refine objective (so the
regret reflects real corridor cost, not free-flow HM).

### 4c. Guidance-Graph Optimization (Zhang et al., IJCAI-2024, arXiv 2402.01446)
Confirms the core principle: **optimal single-instance shortest paths ≠ best
throughput** ("myopic"); raising the cost of congested edges spreads agents and
raises throughput; tested on game maps incl. game-194-194. Validates the DHM
approach (a guidance field) and warns deadends stay hard. Their guidance is on the
*planner's* edge costs — we cannot touch the stock planner, but we CAN bake an
analogous guidance field into the *scheduler's* assignment distances (the DHM).

### 4d. TFOG (Chen et al., AAAI-2024) — what the stock planner already does
The stock planner IS Traffic-Flow-Optimised Guided PIBT (`planner.cpp` header).
It congestion-routes but to fixed goals. So scheduler congestion-spreading is
**complementary, not redundant**: planner spreads paths to a goal, scheduler
spreads which goals exist. (Avoids double-counting only if scheduler penalty is on
demand placement, which it is.)

---

## 5. Why the deleted CONGESTION_GREEDY died, and why the DHM is the right vehicle

`git show 6a3c778^:…/congestion_greedy_scheduler.cpp`: its `path_zones_between`
(`:75-115`) is **straight-line Bresenham interpolation through 16×16 zones** — it
crosses walls/shelves the real path never enters → mis-aimed signal (`.hpp`
admits "approximation"). zone_size=16 also lumps a corridor and its wall into one
bucket. Deletion msg: removed because congestion "lives in TOPK via DHM". The DHM
fixes BOTH flaws: its `build_row` (`dynamic_heuristic_matrix.cpp:52-165`) is a real
backward-Dijkstra over the rotation-aware graph (respects `get_to_node`/walls,
`:128`), so the penalty is along the ACTUAL route, per-cell not per-zone. The DHM
is the correct vehicle — it just needs an S-track heat source (§0) and a map gate
that includes GAME (§7).

---

## 6. Adversarial review of my own ideas (what could break them)

- **Heat source from scheduler snapshot:** presence (instantaneous positions) is
  noisier than executor-side WAIT (which knows who's actually stuck). Mitigate with
  EMA decay across ticks (the heatmap already supports decay via `begin_commit`),
  and prefer accumulating over many ticks. Cost: O(N) per tick to stamp + DHM
  Dijkstra per target — DHM is deadline-bounded & parallel (`launch_threads`,
  `dhm_budget_ms`), but on orz targets≈6000 unique waypoints → must cap
  `dhm_max_targets` and amortize (`dhm_recompute_every`). Risk: budget. The DHM was
  built/tuned for RANDOM (1500 targets); orz is 4×. Needs a real run to confirm it
  fits 3000 ms (BACKGROUND off-critical-path helps).
- **GAME gate:** must NOT regress maze/room/tunnel (narrow → no detour → penalty
  hurts; GGO confirms). So gate to GAME (orz) [+ maybe CITY (bos)] only, NOT a
  blanket non-random. This is the sanctioned map-type gate (mirror of
  `dhm_random_only`).
- **Penalty inflation breaking admissibility:** the DHM is a SEPARATE field
  (`get_scheduler_dynamic_hm`), HM untouched (`:130-138` fallback), so iron/orz
  planner heuristics are safe. Good.
- **N-regime:** Hungarian is dead on orz anyway; all ideas must land in
  `solve_greedy_heap` (the live path), or in regret/refine which run after it.

---

## 7. Ranked, code-fittable proposals (detail; structured list returned separately)

1. **DHM heat from the scheduler's own snapshot + GAME gate** (the big one). Add a
   scheduler-side presence/traffic heatmap built from `env->curr_states` (with EMA
   decay), feed it to the existing DHM, and extend the map gate to include
   `MapType::GAME` (and trial CITY). Reversible: new env flag default-off; when off,
   byte-identical. This is the ONLY change that makes the existing wall-aware
   congestion mechanism actually run on S-track orz. Targets orz; likely fulfill too.
   Effort high (new heat source + gate), impact potentially the −0.480 prize.
   Sources: §0, `dynamic_heuristic_matrix.cpp:52-165`, `executor_dispatch.cpp:437`,
   `src/Executor.cpp:17`, arXiv 2508.05890 (Flow-Avg-Waiting `1+W_e/N_e`).

2. **Lightweight per-cell traffic penalty folded directly into `get_dist`/`task_metric`**
   (cheaper alternative to #1). Skip the Dijkstra: precompute `cell_load[cell]` from
   `env->curr_states`, blur over free neighbors (BFS, wall-aware), and add
   `cong_w · Σ cell_load[c for c on a HM-gradient walk robot→wp0→…]` to the cost,
   re-priced lazily as assignments stamp load (the CongestionGreedy lazy re-push
   trick, but with a wall-aware HM-gradient walk instead of straight line). Default
   `cong_w=0`. GAME-gated. Lower ceiling than #1 (approx path) but far cheaper /
   lower-risk. Targets orz, fulfill. Sources: §5, deleted
   `congestion_greedy_scheduler.cpp:117-186`, Flow-Traffic `p_v`.

3. **A/B greedy-regime `source_weight=1` on GAME/large-N** (free, do first as a
   control). Separate `sw` for the `solve_greedy_heap` branch (N≥threshold), default
   5, large/GAME → 1 (= stock). Cheap, high-confidence partial recovery; isolates how
   much of orz is just sw=5 vs true congestion. Sources: `get_dist:90-111`,
   `default_planner/scheduler.cpp:69-72`, improve.md sw sweep (w=2 best orz).

4. **Turn on `greedy_regret_order` on S-track + measure** (RMCA-style, already
   coded, never benched on S-track). Orthogonal to congestion; the most-cited guess
   for the competitor. Combine with #1/#2 so regret reflects congestion cost.
   Sources: `topk_…:690-701`, arXiv 2110.14891.

5. **Round-robin / capacity-balanced chokepoint assignment (zone demand cap).**
   Partition tasks by which "region" their goal sits in (regions = connected
   components after removing the K busiest corridor cells, computed once from the
   static map — NOT straight-line zones). Cap how many *new* assignments per tick
   route into each region's entry corridor; overflow waits or takes a task in a less
   loaded region. Localizes demand without a per-pair Dijkstra. Higher design effort;
   region detection must be wall-aware (label-propagation BFS), but it's static
   (computed once). Targets orz specifically. Sources: GGO deadend/corridor analysis,
   §3 topology; mechanism analogous to flow edge-capacity but applied to *demand*.

6. **Anticipatory demand field: penalize a target by how many already-assigned
   agents will traverse near it.** During the greedy/regret pass, maintain
   `assigned_endpoint_load[cell]` (stamp each assigned task's wp0 and dropoff,
   wall-blurred); add `w · assigned_endpoint_load[zone(wp0(t))]` to later picks so
   the crowd self-disperses *within one solve* even without historical heat. Default
   `w=0`. Cheap (no Dijkstra, no history), works tick-1 (cold-start), GAME-gated.
   Complements #1 (history) with within-solve spreading. Sources:
   `congestion_greedy_scheduler.cpp:189-206` stamp_path idea (fixed to wall-aware
   blur), Flow-Traffic `p_v` (accumulation penalty).

**Order to try:** #3 (free control) → #4 (free, coded) → #2 or #6 (cheap
within-solve spreading, tick-1, no heat-source dependency) → #1 (the real prize,
highest effort/ceiling, needs the new heat source). #5 is the highest-design-risk
moonshot.

---

## 8. Honest confidence / not verified
- **Verified in code:** DHM heat source is executor-only and stock executor
  bypasses it (§0.1-0.4); orz=GAME and double-gated off (§0.5); stock planner uses
  fixed goals (§1); greedy-only on orz + congestion-blind cost (§2);
  regret/refine/DHM all present but default-off; scheduler gets full env snapshot
  with live positions (§0).
- **NOT verified (needs a run / deeper read):** that a scheduler-built presence
  heatmap is a good-enough proxy for executor WAIT on orz; that the DHM Dijkstra
  fits budget at 6000 orz targets; exact orz region connectivity (detours assumed
  from visual+density); whether the competitor uses flow/regret/guidance (inferred
  from literature + the fact a congestion-blind scheduler structurally cannot
  dissolve fixed-goal chokepoint demand). The 8586 figure is within our recorded
  competitor band (7678–9479) and doesn't change conclusions.

## Sources
- arXiv 2508.05890 — Flow-Based Task Assignment for Large-Scale Online MAPD (Flow-Traffic, Flow-Avg-Waiting). https://arxiv.org/html/2508.05890v1
- arXiv 2110.14891 — Integrated Task Assignment & Path Planning (MCA-RMCA, regret). https://ar5iv.labs.arxiv.org/html/2110.14891 ; code https://github.com/nobodyczcz/MCA-RMCA
- arXiv 2402.01446 — Guidance Graph Optimization for Lifelong MAPF (IJCAI-2024). https://arxiv.org/abs/2402.01446
- arXiv 2411.16506 — Online Guidance Graph Optimization for Lifelong MAPF. https://arxiv.org/pdf/2411.16506
- Chen et al. AAAI-2024 — Traffic Flow Optimisation for Lifelong MAPF (the stock planner). https://harabor.net/data/papers/chls-aaai24-tfoflmapf.pdf
- Code: topk_hungarian_greedy_scheduler.cpp, dynamic_heuristic_matrix.{hpp,cpp}, movement_heatmap.hpp, executor_dispatch.cpp:437/4347, src/Executor.cpp:17, default_planner/planner.cpp:130/190, scheduler_dispatch.cpp:205/500/854, config.hpp:1092-1186/2047-2082.
