# LoRR Current Problem And Optimization Research - 2026-04-15

This note is the current research anchor for optimizing this repository after
the official Start-Kit v3.1.0 baseline was preserved in
`baselines/official_startkit_v310_default_5000_20260415`.

It is based on a fresh online scan on 2026-04-15 plus a local read of the active
`track-combined` implementation. It separates official facts, literature
claims, prior competition methods, and repo-specific engineering inferences.

## Current Official Problem

The active official round is now `Main`, not the earlier `Test` round recorded
in the local April 2 constraints snapshot.

Source:
`https://www.leagueofrobotrunners.org/api/get_all_competitions`

```json
[
  {
    "_id": "69ddc7598fc62aa3a2f634ad",
    "tags": ["Combined", "Scheduler", "Execution"],
    "name": "Main",
    "start_time": "2026-04-14T04:00:00.000Z",
    "end_time": "2026-07-23T12:00:00.000Z",
    "daily_limit": 5,
    "active": true
  },
  {
    "_id": "69ba14f822347525792c0743",
    "tags": ["Combined", "Scheduler", "Execution"],
    "name": "Test",
    "start_time": "2026-03-17T10:55:00.000Z",
    "end_time": "2026-04-10T20:00:00.000Z",
    "daily_limit": 5,
    "active": false
  }
]
```

Asia/Shanghai window:

- start: `2026-04-14 12:00:00 +08:00`
- end: `2026-07-23 20:00:00 +08:00`
- daily evaluation limit: `5`

The official website defines the problem as an online multi-robot coordination
problem where robots repeatedly complete ordered errand sequences called tasks.
The objective is to finish as many tasks as possible before time runs out.
Tasks become open after at least one errand is completed, and open tasks cannot
be reassigned.

Official problem and evaluation pages:

- `https://www.leagueofrobotrunners.org/external_page/Competition%20Setup.md`
- `https://www.leagueofrobotrunners.org/external_page/evaluation.md`
- `https://github.com/MAPF-Competition/Start-Kit`

The current evaluation page says the benchmark has:

- `12` hidden instances
- `7` maps
- domains: maze, rooms, random, city, fulfilment, game, iron harvest
- team size: `50-10000`
- max counter: `3-10` ticks per action
- delay magnitude: `1-200` ticks
- delay probability: `0.0005-0.02` per agent per tick
- simulation length: `3000-60000` ticks
- min planner communication time: `250-5000 ms`
- errands per task: `2-5`
- task distribution: random or distance-based

The official public Start-Kit examples still use 5000 ticks in our baseline.
That baseline is useful as a stable local comparison set, but it is not the full
hidden Main-round distribution.

## Problem Model

The most accurate local name for the current problem is:

`online multi-goal task assignment and path finding with lifelong arrivals,
orientation, multi-tick actions, stochastic delays, and temporal execution
control`.

Shorter aliases used in papers:

- MG-TAPF: multi-goal task assignment and path finding
- LMAPF: lifelong multi-agent path finding
- MAPD: multi-agent pickup and delivery, when tasks have pickup/delivery style
  goal sequences

The implementation has three coupled decisions:

- scheduler: assign each free robot at most one revealed unassigned task
- planner: output grid-level multi-step actions over `FW`, `CR`, `CCR`, `W`
- executor: convert staged actions to per-tick `GO` or `STOP`

The two-rate architecture is central. Planning updates happen periodically,
while execution ticks continue even if planning is still running. Slow planning
therefore reduces update frequency instead of freezing the simulation. The
executor can retime motions with `GO/STOP`, but it must not spatially reroute
agents away from the staged plan.

Safety is not classic vertex/edge MAPF. The simulator checks continuous overlap
of square robot safety bubbles during multi-tick forward and rotation actions.
Grid-level collision freedom is necessary but not sufficient.

The scoring formula is normalized by instance against a virtual best:

`score = sum_i(our_finished_tasks_i / virtual_best_finished_tasks_i)`

This means optimization should avoid average-only tuning. A small total gain on
one easy instance may be less valuable than a line-honours gain or a hidden
domain where the virtual best is much higher.

## Core Difficulties

### 1. Coupled Scheduling And Planning

The scheduler cannot be treated as a cheap nearest-task wrapper. Verstand's
2025 report frames LoRR as MG-TAPF and shows that congestion around the first
goal can dominate the real completion time, especially in warehouse and
sortation-like maps.

Repo implication:

- `src/combined_track_scheduler.cpp` already has guided task suffix costs and a
  CUDA lower-bound matrix.
- The next scheduler improvement should add congestion and region-balance terms
  before increasing assignment complexity.

### 2. Extremely Tight Online Budget

The 2025 No Man's Sky report emphasizes the practical constraint: about one
second to decide next actions for up to 10,000 agents, with rotations. The
official page now allows min communication times down to `250 ms`, so hidden
cases may be stricter than the public 5000-tick examples.

Repo implication:

- Full all-agent all-task planning is too expensive on large maps.
- Any heavy repair loop must be bounded by explicit candidate caps and early
  accept criteria.

### 3. Rotations And Multi-Tick Commitment

Classic one-step PIBT assumes an agent can vacate a cell in one action. In LoRR,
turning may take several execution ticks and forward progress can be paused by
delays. EPIBT-style operations of length `3-5` directly target this mismatch.

Repo implication:

- Current local-cluster and macro code in `src/combined_track_planner.cpp`
  should be promoted from threshold experiments into a real operation-footprint
  controller.

### 4. Congestion, Not Just Distance

TFO, GGO, Online GGO, MGGO, and competition reports all point to the same
failure mode: shortest or free-flow paths concentrate traffic, causing
throughput loss. Guidance should encode traffic organization, not only
heuristic distance.

Repo implication:

- `assets/guidance/*` and `CombinedTrackGuidance` are the right integration
  surface.
- Start with static map-family guidance, then add recent-congestion deltas only
  after static guidance improves repeated baselines.

### 5. Delay Robustness

Delays force `STOP`, break planned temporal assumptions, and can cascade through
dependency chains. Executor improvements should focus on keeping useful motion
alive under delay rather than only accepting/rejecting plans.

Repo implication:

- `src/combined_track_executor.cpp` already maintains TPG-style state.
- The next executor work should expose cheap metrics: blocked forward chains,
  delay-propagated wait chains, and bottleneck queue lengths.

### 6. Hidden Instance Diversity

The public default baseline has seven examples and 5000 ticks. The Main round
has hidden agent counts, task distributions, delays, communication intervals,
and simulation lengths. Single-run public gains are weak evidence.

Repo implication:

- Use the preserved official baseline for initial comparison.
- Promote changes only after repeated host/container runs across public-like
  and official-default cases.

## Source Inventory

### Official And Community Sources

| Source | Link | Use |
|---|---|---|
| Current competition API | `https://www.leagueofrobotrunners.org/api/get_all_competitions` | Current round, daily limit, active status |
| Problem setup | `https://www.leagueofrobotrunners.org/external_page/Competition%20Setup.md` | Tasks, dual timescale, staged action queue, delays |
| Evaluation | `https://www.leagueofrobotrunners.org/external_page/evaluation.md` | Hidden benchmark shape, resource limits, scoring |
| Start-Kit | `https://github.com/MAPF-Competition/Start-Kit` | API and default implementation |
| Code Archive | `https://github.com/MAPF-Competition/Code-Archive` | Public 2023/2024 submissions and score tables |
| Benchmark Archive | `https://github.com/MAPF-Competition/Benchmark-Archive` | Public and historical benchmark instances |
| LoRR Expo 2024 | `https://expo24.leagueofrobotrunners.org/schedule/` | 2023 team reports, recordings, source links |
| LoRR Expo 2025 | `https://expo25.leagueofrobotrunners.org/schedule/` | 2024 team reports and method descriptions |
| Google Groups announcement | `https://groups.google.com/g/search-list/c/JkqPyJolZ_0` | Competition framing and official Discord pointer |
| Discord | `https://discord.gg/CEYT4g4raR` | Community discussion, lower reliability than papers |

### Papers And Methods

| Area | Source | Main takeaway for this repo |
|---|---|---|
| PIBT | `https://www.ijcai.org/Proceedings/2019/76` | Still the base fast iterative repair primitive |
| TFO / Guided PIBT | `https://arxiv.org/abs/2308.11234` | Congestion-aware traffic guidance improves throughput |
| RHCR | `https://arxiv.org/abs/2005.07371` | Receding-horizon decomposition fits lifelong arrivals |
| GGO | `https://www.ijcai.org/proceedings/2024/35` | Optimize edge weights as guidance graphs |
| Online GGO | `https://arxiv.org/abs/2411.16506` | Dynamic guidance can adapt to real-time traffic patterns |
| MGGO | `https://arxiv.org/abs/2602.23468` | Directions plus weights may beat soft weights alone |
| MAPF-LNS | `https://www.ijcai.org/proceedings/2021/568` | Destroy-and-repair is the main anytime improvement loop |
| Adaptive delay LNS | `https://arxiv.org/abs/2408.02960` | Delay can seed better neighborhoods than random conflict picks |
| SILLM | `https://arxiv.org/abs/2410.21415` | GPU-friendly local policy plus guidance and collision shield |
| No Man's Sky 2025 | `https://expo25.leagueofrobotrunners.org/resources/No-Man-Sky.pdf` | EPIBT operations, graph guidance, parallel LNS, fast scheduler |
| Verstand 2025 | `https://expo25.leagueofrobotrunners.org/resources/Verstand.pdf` | Congestion-aware task assignment for MG-TAPF |
| Ausdroid 2025 | `https://expo25.leagueofrobotrunners.org/resources/Ausdroid-unimelb.pdf` | Online CBS variants, adaptive scheduling, centrality heuristics |
| AIRLAB 2024 | `https://expo24.leagueofrobotrunners.org/resources/AIRLAB.pdf` | Puzzle heuristics plus RHCR/MAPF-LNS2 and randomized deadlock escape |
| Shadoks 2024 | `https://expo24.leagueofrobotrunners.org/resources/shadoks.pdf` | Instance-specific planner families and conflict-aware path repair |

## Current Repo Read

The active branch already contains useful scaffolding:

- `src/combined_track_scheduler.cpp`
  - guided task suffix costs
  - CUDA frontier scoring
  - warehouse active-task cap
  - `huge_instance_safe_mode`
- `src/combined_track_planner.cpp`
  - local cluster repair machinery
  - EPIBT macro admission diagnostics
  - structured rollout and shadow metrics
- `src/combined_track_executor.cpp`
  - TPG-like queueing
  - staged action processing
  - per-tick `GO/STOP` command path
- `scripts/optimize_guidance_from_replays.py`
  - replay-driven guidance generation
- preserved official baseline:
  - `baselines/official_startkit_v310_default_5000_20260415/stage_summary.csv`
  - `baselines/official_startkit_v310_default_5000_20260415/summary.csv`

The biggest repo-specific risk is `huge_instance_safe_mode` in the scheduler.
It returns no assignments for instances with at least 5000 agents and very
large maps. That is safe for avoiding timeouts, but it is incompatible with
throughput on the public `iron` example unless a different large-instance lane
feeds bounded assignments. The official Start-Kit baseline completed `960`
tasks on public `iron` over 5000 ticks, so a current-branch result near zero
would be a structural regression, not tuning noise.

## Optimization Tracks

### Track A: Large-Instance Survival Scheduler

Goal:

- replace `huge_instance_safe_mode` with bounded local assignment that produces
  nonzero `iron` throughput without timeouts.

Design:

- partition map into regions or connected components of free cells
- maintain free-agent queues per region
- cap candidate tasks per region and per agent
- score with `distance + task_suffix + first-goal congestion + region imbalance`
- avoid all-pairs matrices on 10k-agent hidden cases

Gate:

- public `iron-example_10000`, `s=200`, then `s=5000`
- must beat safe-wait and approach or exceed official public baseline stage
  shape: `early=424`, `mid=80`, `late=456`

### Track B: EPIBT-Style Multi-Action Operation Controller

Goal:

- make the planner resolve rotation-heavy local conflicts with operations
  rather than one-step detours.

Design:

- precompute operation footprints of length `3`, `4`, and `5`
- discard dominated rotations and invalid static footprints
- rank operations by guided endpoint cost, forward progress, congestion, and
  footprint conflicts
- allow recursive repair only for one collided agent at first
- use current macro admission diagnostics as the rollout gate

Gate:

- `maze`, `room`, and `rand` official defaults
- improve accepted-forward and task completion without increasing planner
  timeout count

### Track C: Guidance Graph Compiler v1-v3

Goal:

- turn guidance from ad hoc replay assets into a map-family compiler.

v1:

- topology-only: corridor direction bias, bottleneck penalties, room doorway
  balancing, city arterial lanes

v2:

- replay-informed: use official baseline and our repeated runs to estimate
  edge load, blocked-forward zones, and task completion routes

v3:

- online delta: bounded recent congestion table layered over static guidance

Later:

- mixed direction plus weight guidance inspired by MGGO

Gate:

- repeated `rand` and `room` before any broad default enable
- no city/warehouse regression against existing local baselines

### Track D: Delay-Seeded LNS Repair

Goal:

- use remaining time after a fast valid plan to improve the most harmful
  blocked or delayed neighborhoods.

Design:

- seed neighborhoods from delayed agents, blocked-forward chains, and high
  bottleneck queue length
- repair only top-K agents with strict budget
- run independent repair workers across CPU threads and accept best safe result
- use simulated annealing only after a deterministic improvement version works

Gate:

- profiler must show bounded repair time
- `numEntryTimeouts` stays zero
- repeated public defaults show net total and stage gains

### Track E: Congestion-Aware Scheduler

Goal:

- make task assignment cost closer to realized completion time.

Design:

- implement Verstand-style first-goal congestion features:
  task square density, task-agent circle count, and adaptive congestion
  coefficient from completed tasks
- blend with existing guided suffix cost
- expose env flags to compare pure distance, static congestion, and adaptive
  congestion

Gate:

- warehouse/fulfilment and random repeated runs first
- promotion requires no early-stage starvation

### Track F: Executor Metrics And Delay Shielding

Goal:

- make executor state actionable to planner and scheduler.

Design:

- export per-tick counters:
  blocked forward, delay-active agents, bottleneck queue lengths,
  TPG head wait age, staged queue exhaustion
- add local `GO` ordering tweaks only where they preserve staged spatial paths
- feed metrics into Tracks C, D, and E

Gate:

- zero planner/schedule/action errors
- no staged-action validation violations

## Suggested Implementation Order

1. Measure current branch against the preserved official baseline on all seven
   public defaults.
2. Implement Track A first if `iron` is zero or near zero.
3. Implement Track E as the lowest-risk scheduler improvement.
4. Implement Track B in shadow mode, then promote only where rollout metrics
   predict real task gains.
5. Build Track C v1 topology guidance, then use official baseline JSON and our
   repeated outputs for v2.
6. Add Track D repair after the fast valid plan is stable.
7. Treat SILLM/RL as a later distillation path, not the next implementation
   step.

## Benchmark Protocol

Primary comparison:

- `baselines/official_startkit_v310_default_5000_20260415/stage_summary.csv`

Minimum matrix for each structural change:

| Case | Horizon | Purpose |
|---|---:|---|
| `iron` | `200`, `5000` | large-instance survival and memory guard |
| `rand` | `5000` repeated | stochastic throughput and congestion check |
| `room` | `5000` repeated | doorway bottleneck and late-stage starvation |
| `maze` | `5000` repeated | narrow-corridor deadlock regression |
| `fulfill` | `5000` | warehouse-like assignment and congestion |
| `bos` | `5000` | city topology and long-distance routing |
| `orz` | `5000` | game-map choke points and disable/active-agent policy |

Promotion rules:

- no increase in `numEntryTimeouts`, `numPlannerErrors`, or
  `numScheduleErrors`
- compare early/mid/late, not just total
- use repeated runs before accepting small single-run gains
- keep env-gated features until they beat the official baseline and the current
  best local branch on the same matrix

## Open Questions

- Which hidden Main-round maps reuse public example maps exactly, and which use
  only the same domain family?
- How variable are hidden communication intervals, and do short intervals make
  multi-action planning less valuable than executor shielding?
- Does disabling agents help the current 2026 continuous-overlap model as much
  as it helped 2024 reports?
- Can replay-derived guidance from public defaults transfer to hidden task
  distributions, or does online guidance need to be enabled per domain?
- What is the smallest set of executor metrics that predicts future task
  completion gain without adding meaningful per-tick overhead?

## Immediate Next Actions

1. Add a current-branch benchmark run against the preserved official baseline.
2. If `iron` is zero, replace `huge_instance_safe_mode` with region-limited
   assignment before planner work.
3. Add scheduler congestion features behind an env flag.
4. Add EPIBT operation-footprint precompute and run it in shadow mode.
5. Generate topology-only guidance assets for the seven official maps and
   compare against current replay assets.
