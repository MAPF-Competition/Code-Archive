# Deep Optimization Roadmap

This document records the current high-value optimization roadmap for the
`track-combined` branch. It is intentionally focused on structural gains rather
than threshold tuning.

The guiding assumption is:

- the dominant cost still comes from expensive fallback into the protected
  default planner
- small acceptance-rule tweaks have diminishing returns
- the next meaningful gains require replacing global fallback with stronger
  allowed-layer planning structure

Update:

- A fresh 2026-04-15 web scan and current-problem definition is recorded in
  [lorr_current_problem_research_20260415.md](./lorr_current_problem_research_20260415.md).
  Treat that note as the current source inventory and use this roadmap as the
  implementation-history companion.

## Inputs

This roadmap is based on:

- [search_and_cuda_profile.md](./search_and_cuda_profile.md)
- [guidance_graph_implementation_plan.md](./guidance_graph_implementation_plan.md)
- public reference code and reports under
  `local/research_refs/lorr_external/`

The most relevant external references are:

- `local/research_refs/lorr_external/repos/MAPF-LRR2023`
- `local/research_refs/lorr_external/repos/Guided-PIBT`
- `local/research_refs/lorr_external/repos/RHCR`
- `local/research_refs/lorr_external/repos/MAPF-LNS2`
- `local/research_refs/lorr_external/repos/ggo_public`
- `local/research_refs/lorr_external/repos/SILLM`
- `local/research_refs/lorr_external/repos/LORR24`
- `local/research_refs/lorr_external/repos/Code-Archive`

## External Scan: 2026-04-14

This scan was run after the `iron_harvest` evaluation failure was fixed and the
active branches were pushed. It intentionally focuses on structural directions
for the current competition shape: one-second decisions, up to 10k agents,
rotation actions, task assignment, stochastic delays, and map-family-specific
throughput.

### Sources Checked

Primary papers and official project pages:

- RHCR:
  `https://arxiv.org/abs/2005.07371`
  Lifelong MAPF is decomposed into repeated Windowed MAPF instances. The useful
  transfer for this repo is not copying the solver; it is controlling the
  replanning window, replanning frequency, and selected agent subset.
- PIBT:
  `https://www.sciencedirect.com/science/article/pii/S0004370222000923`
  PIBT remains the practical base primitive for fast iterative MAPF because it
  gives plausible actions quickly under predictable time.
- Traffic Flow Optimization:
  `https://arxiv.org/abs/2308.11234`
  The central diagnosis matches our current symptoms: shortest/free-flow paths
  cause congestion, so traffic-aware guidance can improve lifelong throughput.
- GGO:
  `https://arxiv.org/abs/2402.01446`
  `https://www.ijcai.org/proceedings/2024/35`
  Guidance graphs are a direct fit for our existing CUDA path service and
  scheduler-cost pipeline.
- Online GGO:
  `https://yulunzhang.net/publication/zang2024online_ggo/`
  Static guidance should be the first target, but recent congestion can be
  layered as a bounded online delta after static guidance proves useful.
- MGGO:
  `https://arxiv.org/abs/2602.23468`
  The 2026 update generalizes guidance from soft edge weights to mixed edge
  directions plus weights. This is important for city/warehouse maps where
  discouraging traffic is weaker than enforcing lanes.
- MAPF-LNS2:
  `https://github.com/Jiaoyang-Li/MAPF-LNS2`
  `https://par.nsf.gov/servlets/purl/10350621`
  Destroy-and-repair remains the cleanest way to improve an existing quick plan
  without replanning every agent.
- ADDRESS / adaptive delay-based LNS:
  `https://arxiv.org/abs/2408.02960`
  Agent delay is a better neighborhood seed than broad conflict volume when
  repair time is limited.
- SILLM:
  `https://arxiv.org/abs/2410.21415`
  `https://diligentpanda.github.io/SILLM/`
  Learning is not the next low-risk implementation step, but SILLM reinforces
  the winning pattern: GPU-friendly local observations, global guidance, and a
  fast single-step collision safeguard.

Competition reports, blogs, and community references:

- LoRR Virtual Expo 2025 schedule:
  `https://expo25.leagueofrobotrunners.org/schedule/`
  The strongest 2025 reports cluster around enhanced PIBT, task assignment,
  adaptive online planning, CUDA scaling, and warehouse RL.
- Team No Man's Sky report:
  `https://expo25.leagueofrobotrunners.org/resources/No-Man-Sky.pdf`
  Their winning solver centers on Enhanced PIBT with multi-action operations,
  graph guidance, parallelized LNS, and a simple efficient scheduler.
- HSE write-up:
  `https://www.hse.ru/en/news/edu/1027107039.html`
  Confirms the practical competition constraints: one-second decisions, up to
  10k robots, forward/turn/wait action model, and EPIBT as the decisive
  improvement path.
- MAPF.info publication feed:
  `https://mapf.info/index.php/Main/GSart25a`
  The 2025 LNS2+RL entry is another signal that LNS-style repair remains a
  productive backbone, with learning used only where it improves low-level
  repair quality.

### Updated Engineering Read

The literature and competition reports point away from selector-threshold
tuning and toward four structural layers:

1. Fast single-step or short-macro collision control.
   EPIBT-style multi-action operations are the closest match to the current
   action model because rotation delays make one-step local repairs too myopic.

2. Map-specific traffic organization.
   GGO/MGGO suggests we should compile directional and weighted guidance per
   map family, then feed those costs into scheduler and planner services.

3. Bounded destroy-and-repair over delayed agents.
   MAPF-LNS2 and ADDRESS suggest replacing broad rejected-episode repair with a
   top-K delayed/blocked-agent neighborhood that is repaired repeatedly until
   the time budget is nearly spent.

4. Scalable task assignment for 10k-agent maps.
   The `iron_harvest` guard currently prevents crashes but scores zero
   throughput. The next structural fix is region-limited task assignment and
   bounded planning, not trying to revive an all-pairs scheduler matrix.

### Re-ranked Optimization Tracks

The previous roadmap still holds at the theme level, but the implementation
order should be updated:

1. **EPIBT-like short macro controller**
   Build a separate local controller that proposes 3-5 step macro operations
   for contested forward/rotation blockers. It should compete against the
   existing base-window/local-cluster proposals in the same planner invocation.

2. **Scalable `iron` task-assignment lane**
   Replace safe-wait with a survival-scoring path:
   region index, per-region free-agent queues, local task candidate caps, and
   no global `agents x tasks` or `targets x cells` allocation. First goal is
   nonzero throughput without timeouts.

3. **Guidance graph compiler v0**
   Generate per-map transition costs from topology plus repeated-run traffic
   counts. Start with soft weights; add strict one-way/mixed directions only
   after a replay benchmark proves the weight-only version is too weak.

4. **Delay-seeded LNS repair**
   Convert current structured repair into a true destroy-and-repair loop seeded
   by accepted-forward loss, blocked-forward chains, and per-agent delay. This
   should replace broad fallback episodes rather than add another gate.

5. **Scheduler/planner co-design**
   Task assignment should score tasks using guidance-aware travel cost,
   endpoint congestion, and region balance. This matters more than micro-tuning
   path choice once `iron` and warehouse-like domains are included.

6. **Learning-assisted policy only as a later distillation track**
   SILLM is attractive but too large for the next short iteration. If pursued,
   use it first to imitate our best search policy offline and keep the runtime
   model behind an opt-in branch flag.

### First Benchmark Matrix For The New Tracks

Each structural change should run in this order before promotion:

1. `iron_harvest.domain/iron-example_10000.json`
   - `s=1`, `s=20`, then `s=200`
   - required: no abort, no timeout, then nonzero task completion

2. `random.domain/random-example_400.json`
   - 8-10 repeated runs
   - required: accepted-forward and finished-task no-regression

3. `maze.domain/maze-example_40.json`
   - 5 repeated runs
   - required: no sparse-map regression from extra repair traffic

4. public city/warehouse cases when available
   - `paris_1_256_250`
   - `warehouse_small_200`
   - required: throughput no-regression before default enable

5. branch guards
   - always set `CUDA_VISIBLE_DEVICES` per job when parallelizing
   - keep opt-in env flags until repeated evidence is stable
   - run `scripts/check_submission_guardrails.sh --strict` before pushing a
     submission branch

## Competition Code Study: 2026-04-14

The follow-up source-code scan cloned or refreshed the strongest public
competition-style repositories under `local/research_refs/lorr_external/repos/`.
Those clones are intentionally local-only and are not part of the submission.

### Local References

| Repository | Local path | Commit | Most useful mechanism |
| --- | --- | --- | --- |
| `DiligentPanda/MAPF-LRR2023` | `local/research_refs/lorr_external/repos/MAPF-LRR2023` | `c051515` | WPPL: PIBT plus rolling-horizon LNS, guidance graph, parallel repair, explicit disabled agents |
| `nobodyczcz/Guided-PIBT` | `local/research_refs/lorr_external/repos/Guided-PIBT` | `7f4b91e` | Traffic-flow guidance, relaxed top-K guided-agent mode, incremental guide paths |
| `Jiaoyang-Li/MAPF-LNS2` | `local/research_refs/lorr_external/repos/MAPF-LNS2` | `1369823` | Adaptive destroy strategies, conflict path table, repeated improvement under time budget |
| `Jiaoyang-Li/RHCR` | `local/research_refs/lorr_external/repos/RHCR` | `d009a3b` | Explicit `planning_window` / `simulation_window` lifecycle |
| `lunjohnzhang/ggo_public` | `local/research_refs/lorr_external/repos/ggo_public` | `d8de695` | Guidance graph asset formats and optimized traffic maps |
| `DiligentPanda/SILLM` | `local/research_refs/lorr_external/repos/SILLM` | `392c955` | Learned action proposal wrapped by collision-shield PIBT |
| `Straple/LORR24` | `local/research_refs/lorr_external/repos/LORR24` | `2507b1c` | EPIBT operation search, operation footprint cache, simple graph guidance, lazy scheduler |
| `MAPF-Competition/Code-Archive` | `local/research_refs/lorr_external/repos/Code-Archive` | `59e340d` | Historical submitted implementations for cross-checking tactics |

### Main Lessons

1. The highest-value search abstraction is multi-action operation planning, not
   another one-step selector. `LORR24` models each robot choice as a depth-3/4/5
   operation, precomputes every operation's node and edge footprint, then runs
   priority inheritance over operations.

2. Strong entries keep several proposals alive in the same planner invocation.
   A base plan, EPIBT-style macro plan, LNS repair, and local fallback should
   compete through one evaluator instead of replacing each other by gate order.

3. Guidance is simple before it is clever. `LORR24` uses map-family directional
   weights and `ggo_public` provides optimized assets. The first useful version
   can be a static transition-cost table consumed by scheduler and planner
   scoring, before implementing full GGO/MGGO optimization.

4. Scheduler scalability comes from bounded candidate generation and local
   swaps, not global all-pairs assignment. This is the structural route for
   `iron_harvest`, where the current safe-wait guard prevents crashes but
   cannot score.

5. LNS should be delay/conflict seeded and iterative. `MAPF-LNS2` and WPPL both
   keep repairing neighborhoods until the budget is consumed; our current
   one-shot repair candidates are too weak to copy that behavior.

6. Disabled or parked agents are a first-class control decision in winning
   code. Treating every low-value blocker as a normal active robot produces
   unnecessary churn and makes local repair look worse than it is.

7. Learning remains a later track. SILLM is useful as an architecture reference:
   learned proposals are shielded by PIBT-like collision control, not trusted
   directly in the simulator loop.

### Updated Implementation Priority

1. **EPIBT(4)-style operation planner**
   Build an operation catalog for depth 3 and depth 4 first. Precompute each
   operation's per-start node sequence, edge sequence, endpoint, rotation
   footprint, and validity mask. The first landing should be diagnostic-only:
   valid operation counts, best macro score, footprint conflict count, and
   evaluator deltas against the base window.

2. **Same-cycle proposal tournament**
   Keep the base window, local-cluster fallback, subset-primary repair, and the
   new operation macro plan as proposals inside one invocation. Commit only
   when the common evaluator proves accepted-forward/actionful no-regression
   and blocked-forward improvement or downstream value.

3. **Lazy bounded scheduler for `iron`**
   Add a region-limited free-agent and task candidate lane. Use top-K local task
   candidates, guided distance estimates, endpoint congestion, and local
   swap-LNS. Do not allocate global `agents x tasks`, `targets x cells`, or
   orientation-wide matrices on huge maps.

4. **Static guidance bridge**
   Implement a small transition-cost loader that can consume hand-authored
   map-family rules and GGO-style assets. Feed it into scheduler candidate
   ranking first, then planner macro scoring.

5. **Delay/collision-seeded LNS repair**
   Once macro operations exist, repair the worst delayed or blocking agents by
   repeated destroy-and-repair under a tight budget. Use random-walk,
   intersection, and conflict-path neighborhoods rather than widening current
   selector buckets.

6. **Parking and disable controller**
   Promote low-value blockers and free agents into explicit parked/disabled
   states for a short window. This should be evaluated as a control proposal,
   not hidden as a wait-action side effect.

7. **Shielded learning track**
   Only after the search/guidance baseline stabilizes, train or distill a policy
   that proposes actions or operations. Runtime use must stay shielded by
   PIBT/EPIBT collision handling and remain opt-in until repeated evidence is
   strong.

### First Implementation Slice

Step A should be diagnostic-only and broad enough to de-risk the architecture:

- add `OperationCatalog` with depth-3 and depth-4 operation strings
- add an operation-footprint cache for valid starts and transition conflicts
- expose `epibt_macro_candidate_count`, `epibt_macro_valid_ops`,
  `epibt_macro_best_score`, and `epibt_macro_base_conflict_count`
- run without behavior change on `random`, `maze`, `paris` if present, and
  `iron` guard cases

Step B should make the macro planner opt-in:

- `LORR_EPIBT_MACRO_ENABLE=1`
- cap active macro agents initially, for example 64 or lower when the one-second
  budget is tight
- score operations by accepted-forward potential, target-distance reduction,
  guidance cost, and blocked-forward reduction
- return a proposal only through the same evaluator used by local-cluster and
  structured-shadow repair

Step C should start the scheduler lane in parallel:

- implement region-limited candidate extraction for `iron`
- benchmark `s=1`, `s=20`, and `s=200` for no abort and nonzero throughput
- keep this lane independent from EPIBT macro work so one does not block the
  other

## Current Diagnosis

1. The main bottleneck is still planner-side heavy fallback, not scheduler CUDA.
2. Successful facade episodes are cheap; failed episodes are expensive.
3. Map-specific and structure-specific policies matter more than global
   thresholds.
4. Guidance is useful, but hand-tuned online penalties are not enough.
5. The strongest public solutions all rely on some combination of:
   - rolling-horizon planning
   - subset repair
   - local conflict handling
   - map-specific traffic organization

## Execution Order

The remaining optimization work should proceed in this order.

### Phase 1: Windowed Subset Repair Planner

Goal:
- turn the current facade into a true short-horizon primary planner
- reduce how often the full active frontier falls back to the protected planner

Design direction:
- plan only a short window `w` at a time
- identify high-risk subsets instead of sending the whole frontier into one
  fallback path
- run cheap planning for the majority of agents and reserve expensive fallback
  only for the unresolved subset

Why first:
- this attacks the dominant runtime source directly
- it matches RHCR and WPPL style structure better than current gatekeeping

Success criteria:
- fewer slow fallback episodes
- lower planner total time on open and semi-open maps
- no protected-file changes

### Phase 2: Destroy/Repair Local Replanner

Goal:
- replace ad hoc cluster patches with a formal subset repair loop

Design direction:
- generate a cheap global short plan
- detect bad subsets:
  - blocking chains
  - congested intersections
  - shared corridor contention
  - near-goal contention
- destroy and repair only those subsets

Why second:
- once Phase 1 creates a short-horizon primary plan, subset repair becomes the
  right refinement tool
- this follows the strongest pattern from WPPL and MAPF-LNS2

Success criteria:
- local repair improves throughput without broad regressions
- repair triggers are explainable and benchmarkable by bucket

### Phase 3: Corridor-Level Guidance Compiler

Goal:
- upgrade guidance from runtime bias to a map-specific traffic organization
  layer

Design direction:
- optimize corridor groups instead of single edges
- compile lane direction, merge penalties, and corridor risk from replay data
- keep assets map-specific and offline-optimized

Why third:
- stronger guidance becomes much more useful once the planner can consume it as
  a structural prior instead of a soft hint
- this is the path supported by GGO and current repo constraints

Success criteria:
- stable host and container gains on selected maps
- assets survive repeat-based validation before being kept

### Phase 4: Temporary Disable / Parking / Yield Controller

Goal:
- reduce congestion by intentionally idling low-value blockers instead of trying
  to move every agent every step

Design direction:
- detect blocker agents around:
  - near-goal choke points
  - intersections
  - long blocking chains
- temporarily park or demote those agents for a small window

Why fourth:
- this is a control-layer complement to subset repair
- it is especially useful when local repair is still too expensive or unstable

Success criteria:
- fewer conflict cascades
- fewer slow fallback episodes caused by avoidable local congestion

### Phase 5: Near-Goal Terminal Resolver

Goal:
- move terminal behavior into a dedicated subsystem rather than scattered bypass
  logic

Design direction:
- explicitly handle the last `1-3` steps
- support:
  - yield and re-enter
  - controlled hold
  - small local swap-like resolution
  - leaving critical corridors before final arrival

Why fifth:
- terminal control is useful, but it should sit on top of a stronger planning
  core
- earlier attempts showed that isolated terminal patches easily become noisy
  if the main planning structure is still weak

Success criteria:
- reduced near-goal fallback cost
- stable gains on maps where `goal_close_stagnation` is a real bucket

### Phase 6: Multi-Policy Runtime Dispatcher

Goal:
- choose planner behavior by map structure and congestion regime instead of
  global defaults

Design direction:
- separate at least these classes:
  - open/random
  - sparse-open
  - arena/game
  - warehouse/sortation
  - city/paris
- dispatch different combinations of:
  - short-horizon planner cadence
  - subset repair policy
  - terminal controller
  - guidance asset family

Why sixth:
- the repo already shows clear map-dependent behavior
- a single planning policy is no longer credible

Success criteria:
- better portability of gains across public maps
- fewer cases where one optimization helps one map and harms another

### Phase 7: Batched Weighted Path Service

Goal:
- build the reusable weighted path primitive needed by the earlier phases

Design direction:
- extend the current GPU path layer to support:
  - weighted next-hop extraction
  - distance-to-path queries
  - corridor-aware cost fields
- keep it as a shared service for scheduler, planner, and guidance consumers

Why seventh:
- this is important infrastructure, but it is not the first lever on current
  end-to-end score
- earlier phases define the exact service requirements more clearly

Success criteria:
- lower CPU-side path-query overhead
- clean integration with weighted guidance assets

## What Not To Do First

The following are explicitly deprioritized until the phases above are explored:

- threshold sweeps over `blocked/actionful/horizon`
- one-off bypass patches
- globalizing `generic_open` heuristics to unrelated map classes
- more `turn_setup_low_actionful` runtime logic
- isolated CUDA micro-optimizations without planner-structure changes

## Validation Policy

For each phase:

1. validate on host first
2. require repeat-based evidence, not one-off gains
3. promote only promising changes to container validation
4. keep protected files untouched

When a change improves planner time but loses too much throughput, it should be
treated as a rejected branch, not a partial success.

## Immediate Next Step

The sparse-open structural closeout is complete:

- keep `pure_unresolved_low_forward_mass` as a diagnostic bucket only
- keep `singleton_fragmented` as a diagnostic bucket only
- keep `carry-over` frozen
- keep the `two-cluster resolver` line frozen after
  `sparse_open_two_cluster_shadow_v3` showed zero same-step probes and
  confirmed that the old `pure_unresolved_low_cluster_count` bucket was a
  `carry_over` aggregate artifact

Phase 1 sparse-open structural work is now closed. Do not spend more time on
new sparse-open skip gates, wider `windowed_subset` rules, or revived carry-over
variants unless new repeated evidence reopens one of those lines.

The next implementation target is a broad primary-planning pipeline, not another
selector-threshold sweep:

1. keep `PrimaryPlannerFrame` / `primary_pipeline_lane` as the lifecycle anchor
   for every external-planner invocation
2. move existing facade paths behind explicit lanes:
   `base_window_commit`, `base_window_reject`, `city_strict_subset_primary`,
   `windowed_subset_repair`, `local_cluster_terminal`, and
   `default_planner_fallback`
3. promote the first true replacement path as a separate lane before changing
   behavior:
   `windowed_primary_subset_repair`
4. validate lane-level impact first:
   total invocations, build success rate, structural commits, default fallbacks,
   and throughput by map family

After the competition-code study, the first scoring-oriented structural
experiment should be an EPIBT-style operation macro lane rather than another
windowed selector expansion. Start with a no-behavior diagnostic pass, then make
the macro lane opt-in and let it compete with base-window, local-cluster, and
structured-shadow repair proposals through the existing evaluator. The windowed
primary subset planner remains useful as a repair layer, but it should not be
the next broad architectural bet.
