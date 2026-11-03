# Optimization Retrospective and Replan 2026-04-24

This note compresses the current branch experience into one actionable plan.
The detailed probe log remains in
`docs/official_repo_gap_analysis_20260419.md`; this file only keeps the
conclusions that are still worth acting on.

## Scope

The optimization target remains the hidden best score (`1.0`) rather than the
public official repository. The current visible priority order is still:

1. `maze` family
2. `iron`
3. `fulfill`, especially `fulfill-B`
4. `room`
5. `bos`

However, the work should now be split by mechanism, not by individual probe.

## Retained Lessons

### 1. Scene routing and classification were worth the refactor

The current branch now has a unified `SceneClassification` / `ScenePolicy`
layer plus a cache. This was not cosmetic work:

- repeated scene classification had become expensive after topology extraction
- caching `SceneClassification` restored the public `maze` baseline materially
- centralizing map-family decisions reduced duplicate string-matching logic and
  made profile-specific probes easier to isolate

Implication: future large changes should continue to enter through the router,
not through new scattered `map_name.find(...)` checks.

### 2. `maze` does not want another global default lane

What consistently failed:

- sorted default scheduler lane
- planner-default attempts
- topology-routed maze scheduler through the current source-default gate

What consistently held:

- official executor restore is valuable
- isolated scheduler-only signals can be positive
- public `maze` runs have high variance and should not drive one-off decisions

Implication: `maze` needs topology-aware traffic treatment, not another global
scheduler/planner toggle.

### 3. `room` gains are real, but narrow gates keep failing long horizon

What held:

- default `scheduler + executor` remains the best current `room` default

What failed:

- team-size guards
- low-reveal guards
- assignment-congestion defaulting
- planner-frontier defaulting
- high-delay large-team planner gate at `5000`

Implication: `room` still looks like a topology split problem, not a scalar
threshold problem.

### 4. `bos/city` responds to traffic guidance more than planner pressure

Stable positive directions so far:

- city default scheduler
- city CUDA target costs

Negative or weak directions:

- planner-only city changes
- extra small scheduler toggles without stronger traffic structure

Implication: city-like maps should be treated as guidance / traffic-flow
problems before they are treated as heavy planner problems.

### 5. `warehouse/fulfill` bottleneck is inside the first bounded episode

What failed:

- warehouse scheduler-wide defaulting
- short-window defaulting by itself
- `stop1000`
- fixed quota handoff balancing
- progress-gated handoff
- carryover-only gating
- continuation-priority ordering
- phase-rank ordering after generation
- single-agent fresh middle-leg gates (`opened-only`, `ETA-only`, `final-leg`)
- default-opening the huge warehouse planner entry in clean-default

What held:

- phase-policy abstraction for huge instances is useful as an experiment shell
- trim-only deferred handoff admission improved the huge warehouse proxy
- builder-level dynamic fresh-handoff admission improved `1000/2000/5000`

Current interpretation: the remaining warehouse gap is not a late trim problem
and not a budget problem. The diagnostic counters show that by `@2000` the
builder is already proposal-starved; most generated proposals are admitted.
That means the next gain has to come from better proposal generation or better
cross-agent frontier context, not from tighter admission caps.

### 6. `iron` should stay conservative until it has a better regression gate

The local public proxy liked aggressive huge bounded defaults, but the hidden
official result rejected them. The branch has already backed off to a
conservative huge bounded window and disabled quality fallback by default.

Implication: do not treat local public `iron` wins as enough evidence for large
default moves. `iron` needs a stronger regression gate before the next
aggressive planner change.

## External References and What They Mean Here

These references were re-checked on 2026-04-24 because the next tasks should be
driven by larger algorithmic structure, not by more micro-tuning.

1. The League of Robot Runners paper says the two main challenge axes are turn
   actions and the online lifelong setting with frequent replanning.
   Source: OpenReview, "The League of Robot Runners: Competition: Goals,
   Designs, and Implementation", https://openreview.net/pdf?id=mPmCnEHTvJ

   Implication for this repo: evaluating only short public checkpoints or only
   single-episode local gains is structurally insufficient. The planner must be
   optimized for repeated bounded replanning under execution pressure.

2. RHCR decomposes lifelong MAPF into repeated windowed MAPF instances and is
   specifically motivated by large warehouse settings.
   Source: arXiv, "Lifelong Multi-Agent Path Finding in Large-Scale Warehouses",
   https://arxiv.org/abs/2005.07371

   Implication for this repo: the current warehouse work should stay focused on
   first-episode and window-transition policy, not on global always-on planner
   defaults.

3. PIBT is strong for iterative online MAPF and comes with guarantees on
   suitable graph structure such as biconnected/simple-cycle neighborhoods.
   Source: Artificial Intelligence, "Priority Inheritance with Backtracking for
   Iterative Multi-Agent Path Finding",
   https://www.sciencedirect.com/science/article/pii/S0004370222000923

   Implication for this repo: city-like and open/cyclic layouts are still good
   candidates for scheduler / local-priority improvements, while brittle maze
   layouts are not.

4. The 2023 winning LoRR solution explicitly combines PIBT, LNS, RHCR, guidance
   graphs, and selective agent disabling.
   Source: GitHub README, `DiligentPanda/MAPF-LRR2023`,
   https://github.com/DiligentPanda/MAPF-LRR2023

   Implication for this repo: the next big gain is more likely to come from a
   stronger guidance / traffic layer or selective frontier throttling than from
   another isolated scheduler scalar.

5. Recent traffic-flow and highway papers both argue that congestion-avoiding
   paths and directional movement rules reduce rerouting and deadlocks in
   lifelong MAPF, especially for warehouses.
   Sources:
   - arXiv, "Traffic Flow Optimisation for Lifelong Multi-Agent Path Finding",
     https://arxiv.org/abs/2308.11234
   - arXiv, "The Study of Highway for Lifelong Multi-Agent Path Finding",
     https://arxiv.org/abs/2304.04217

   Implication for this repo: `warehouse`, `maze`, and `room` should next be
   attacked with directional traffic / guidance structure, not with more caps
   and booleans.

6. The SoCS 2024 paper from the 2023 winning team explicitly highlights three
   challenge buckets: limited planning time at very large scale, congestion and
   myopic behavior, and the gap between competition models and deployed
   systems.
   Source: arXiv, "Scaling Lifelong Multi-Agent Path Finding to More Realistic
   Settings: Research Challenges and Opportunities",
   https://arxiv.org/abs/2404.16162

   Implication for this repo: the backlog should prioritize anti-myopia and
   anti-congestion structure over new local tie-breakers.

## Next Tasks

### P0. Warehouse: rewrite the first bounded episode builder

This is the highest-value structural task still supported by both local probes
and external literature.

Do:

- split first bounded episode handoff generation into stages instead of
  generating fresh middle-leg handoffs opportunistically inside one pass
- generate candidate pools separately for:
  - optimistic carryover
  - direct bypass
  - opened-task fresh handoff
  - unopened middle-leg fresh handoff
- add cross-agent frontier context before admission, for example requester
  concentration near the same downstream cells / corridor mouths
- keep current dynamic fresh-handoff diagnostics and add pool-level counters

Do not do:

- another scalar budget sweep
- another post-generation sort key
- another single-agent binary gate

Exit criterion:

- repeated huge proxy validation at `1000/2000/5000`
- non-negative mean result against the current retained warehouse builder

### P1. Maze + Room: build a topology-aware traffic layer

The right next large change is shared across `maze` and `room`, not separate
small toggles.

Do:

- extend `SceneClassification` from coarse tags to reusable routing signals:
  corridor-mouth count, dead-end depth proxy, junction clustering, turn density
- introduce a topology-routed traffic layer that can:
  - prefer directional flows in narrow corridors
  - damp head-on contention near corridor mouths
  - leave official executor restore untouched on brittle maze layouts
- evaluate on synthetic topology proxies first, then on public source-default

Do not do:

- another maze-wide scheduler default
- another room planner enable gate based on only team size / delay / reveal

Exit criterion:

- a topology gate that is positive on both maze-like and room-like proxies
  without changing unaffected families

### P2. Iron: add a regression gate before more planner aggression

`iron` is still a large hidden-score gap, but local public evidence has already
misled the branch once.

Do:

- add a dedicated `iron` regression benchmark harness with repeated checkpoints
- record combo-level ablations (`planner+scheduler`, not just single toggles)
- treat hidden-risky changes as opt-in until the gate is stable

Do not do:

- resume sweeping bounded window values without a stronger gate
- keep trusting one public case as a hidden proxy

Exit criterion:

- a stable local gate that predicts whether an `iron` default change is safe
  enough to ship

### P3. Bos/City: shift from scheduler flags to guidance generation

`city scheduler + CUDA target costs` is now a stable positive default. The next
city-like gain should come from better directional guidance, not more small
scheduler booleans.

Do:

- inspect whether city target costs can be upgraded into a lightweight guidance
  graph or directional highway generator
- reuse the same traffic-layer abstractions planned for `maze/room` where
  possible

Do not do:

- keep sweeping isolated city scheduler sub-flags

### P4. Preserve current assets

Before any larger merge, rerun regression checks for:

- `rand-A`
- `room-B`
- `fulfill-C`
- `bos`

These are no longer the main gap, but they are current branch assets and should
not be traded away casually.

## Immediate Execution Order

1. implement warehouse first-episode staged builder diagnostics
2. prototype topology-aware traffic signals shared by `maze` and `room`
3. add an `iron` regression gate harness
4. only then revisit new default behavior changes

This ordering keeps the next round on structural changes and avoids falling back
into another week of scalar threshold probes.
