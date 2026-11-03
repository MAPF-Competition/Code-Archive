# Atlas Maze Cluster Root-Cause Audit

Date: 2026-07-15

Status: CLOSED for the supplied PlanViz run. The run did not execute LLLG, so it
cannot support an effect claim about LLLG.

## 1. Question

The PlanViz image at tick 296 shows a dense group in the lower-left chamber of
`maze-32-32-2.map`. The requested questions were:

1. Did the scheduler fail to assign those robots?
2. If LLLG was enabled, why did local guidance not clear the group?
3. Was the visible wait caused by the planner, executor, delay simulator, or
   collision resolver?

This audit answers those questions from the exact log/JSON pair fetched by the
current `make atlas-viz-maze` target. It does not launch another run.

## 2. Exact Artifact

The current Makefile target writes to `results/atlas_viz`, not the older
`results/atlas_sweep` location.

| Item | Value |
|---|---|
| JSON | `results/atlas_viz/atlas_maze.json` |
| log | `results/atlas_viz/atlas_maze.log` |
| JSON sha256 | `391821ec64652216e5b49a3898b4bfc19d1dad58e6979f8e8191477f71811e44` |
| log sha256 | `d91afa2d44b93415d3ea639e6454df99bcbad3d5864d678d0851b3d615d9815d` |
| instance | `maze`, `maze-example_40.json` |
| map | `32x32`, 40 robots |
| seed | 0 |
| horizon | 3000 simulator ticks |
| source stamp | `8b6d360` |
| binary sha | `72510fc6308c`, unchanged after the run |
| result | 268 tasks |

The log's `json_sha` equals the JSON re-hash, and `bin_sha` equals
`bin_sha_after`. The two files are one run.

### Provenance limitation

The same `[PROV]` line says `src_dirty=11` and `src_tree=-`. Therefore this is
not clean-commit benchmark evidence. It is adequate to reconstruct what the
recorded binary did and to read its runtime banner, but it must not be used as a
clean-tree performance claim.

## 3. Decisive Finding: LLLG Was Off

The run banner says:

```text
atlas_small_lllg=off
atlas_small_lllg_active=0
atlas_small_lllg_reason=disabled
atlas_small_lllg_profile=h5_phi8_m1_mg
```

There is no `[ATLAS:LLLG]` record in the log. At the tick-300 heartbeat the
baseline joint solver also reports:

```text
[ATLAS:HOLD] ... guide_rankings=0 hold_src=solver
```

This is not a deadline fallback from LLLG. The LLLG dispatch was never entered.

### Why `make atlas-viz-maze` leaves it off

LLLG is deliberately default-OFF:

- `atlas/integration/controller_runtime.h` initializes `small_lllg = false`.
- `atlas/integration/framework_bridge_entry.cpp` resolves
  `LORR_ATLAS_SMALL_LLLG` with a false default.
- `atlas/integration/controller_runtime.cpp` maps a false request directly to
  `active=0, reason=disabled`.

The current PlanViz recipe in `Makefile` invokes:

```text
bash atlas/tools/run_instance.sh ... LORR_CONTROLLER=atlas
```

It does not append `LORR_ATLAS_SMALL_LLLG=1`. A local shell export is not
forwarded by this SSH command either. Consequently, the current visualization
target cannot visualize the opt-in LLLG arm as written.

The same banner also has `atlas_lanes=0`, `atlas_route_lanes=off`, and
`atlas_guide_all=off`. None of the three mechanisms expected from the image was
active.

## 4. The Teal Arrow Is Not Local Guidance

The selected robot is agent 24. At tick 296 it holds task 59 and its next errand
is map cell `(x=23, y=1)`, which is the orange cell at the top of the image.

PlanViz's `show_task_seq()` draws a straight teal `#4eb1a6` arrow from the agent
object to the next task object. It does not draw a route and does not read Atlas
guidance. The separate "Show selected agent path" checkbox is unchecked in the
image; when enabled, that path is drawn as a purple polyline from executed-path
data.

Therefore the wall-crossing teal segment is only a task pointer. It is not
evidence that Atlas planned a straight path through walls, and it cannot show
whether LLLG was engaged.

## 5. Tick-296 Reconstruction

The visually dense chamber is defined for this audit as screen coordinates
`x=3..10, y=20..27`. This fixed box contains the 14 robots visible in the image.
Coordinates in the JSON are `(row, col)`; the table below prints screen `(x,y)`.

All actions and positions were reconstructed with the repository's verified RLE
decoder from `atlas/tools/tick_ledger.py` and `path_accounting.py`. The first
`actualSchedule` stamp is a known uninitialized framework field. In this run it
happened to be the in-range value 131 for all 40 robots, so the first schedule
entry was explicitly pinned to its task reveal time, matching PlanViz's
`normalize_initial_assignments()`.

This is also a separate instrument finding. `tick_ledger.parse_schedule()` only
normalizes a first stamp when it is negative or greater than the makespan. The
value 131 passes that test even though token order proves it is garbage. Agent
25, for example, carries `131:56,110:-1,120:22`: sorting those raw timestamps
would resurrect superseded task 56 after task 22. In this audit that mistake
would falsely classify 85 chamber robot-ticks as idle in ticks 240..319. The
corrected count below uses the framework write order and the initial task's
reveal time. This parsing defect is not the cause of the queue, but raw ledger
ownership from this artifact must not be trusted without the correction.

| id | action at 296 | planner action | task | next errand `(x,y)` | chamber entry | chamber exit | dwell | W ticks while inside |
|---:|:---:|:---:|---:|:---:|---:|---:|---:|---:|
| 2 | W | W | 15 | (20,1) | 222 | 448 | 226 | 160 |
| 8 | R | R | 64 | (8,29) | 146 | 422 | 276 | 102 |
| 9 | W | W | 3 | (10,19) | 242 | 493 | 251 | 146 |
| 13 | W | W | 34 | (6,10) | 288 | 536 | 248 | 158 |
| 17 | F | F | 41 | (12,13) | 170 | 393 | 223 | 124 |
| 23 | R | R | 60 | (23,23) | 222 | 509 | 287 | 152 |
| 24 | C | C | 59 | (23,1) | 216 | 583 | 367 | 241 |
| 25 | W | W | 22 | (17,31) | 182 | 540 | 358 | 223 |
| 27 | W | W | 2 | (18,4) | 228 | 458 | 230 | 146 |
| 29 | W | W | 46 | (22,14) | 221 | 501 | 280 | 184 |
| 31 | W | W | 11 | (13,10) | 197 | 358 | 161 | 53 |
| 33 | W | W | 58 | (22,6) | 164 | 349 | 185 | 95 |
| 34 | F | F | 25 | (10,29) | 189 | 576 | 387 | 228 |
| 38 | W | W | 49 | (4,1) | 186 | 369 | 183 | 108 |

At tick 296:

- 14/14 robots in the chamber hold a task.
- 9 issue W, 2 issue F, and 3 rotate.
- No one is in a delay interval.
- Every W in the table is also W in `plannerPaths`.

Agent 24 is not stationary on tick 296; it is rotating counter-clockwise. It is
still severely queued: it spends 367 ticks in the chamber, 241 of them waiting,
and leaves through the north portal at tick 583.

## 6. The Group Is a Long Queue, Not a Livelock

### Occupancy

| tick | robots in chamber |
|---:|---:|
| 100 | 6 |
| 150 | 7 |
| 200 | 8 |
| 240 | 14 |
| 296 | 14 |
| 320 | 16 |
| 340 | 17 |
| 360 | 14 |
| 400 | 14 |
| 500 | 13 |
| 600 | 4 |

The queue builds until tick 340 and then drains. Every one of the 14 robots at
tick 296 eventually leaves the audit box. Their median dwell is 249.5 ticks
(range 161..387), and 57.9% of their combined dwell time is W. This is a severe
transient congestion episode, not a permanent livelock.

### Action ownership in the chamber

For ticks 240 through 319 there are 1,101 chamber robot-ticks:

| class | ticks | share |
|---|---:|---:|
| Atlas-commanded W (`actual=W`, `planner=W`) | 679 | 61.7% |
| forward | 161 | 14.6% |
| rotation | 261 | 23.7% |
| simulator delay | 0 | 0.0% |
| resolver demotion (`actual=W`, `planner=F/R/C`) | 0 | 0.0% |

Task ownership covers 1,096/1,101 robot-ticks (99.5%). The five idle ticks are
normal completion-to-next-assignment gaps, not the cluster's cause.

For ticks 296 through 320, W rises further to 244/362 robot-ticks (67.4%).

## 7. Pipeline Attribution

### 7.1 Scheduler: assignments exist, but assignment cost is congestion-blind

The answer to "were these robots not assigned?" is no. Every visible robot has
a task at tick 296, and ownership covers 99.5% of the surrounding interval.

The scheduler still contributes to the queue's formation. The clean source
contract for `GreedyScheduler` explicitly excludes matching, admission/parking,
and chain-cost congestion terms. It ranks a bounded candidate set by distance,
confirms an oriented first-leg route, and greedily claims the lowest completion
estimate. `chain_eta()` is exact first-leg cost plus Manhattan lower bounds for
remaining errands; it has no portal occupancy or time-bin price.

In this episode the 14 agents eventually leave through only two task-directed
portal groups:

- nine through the north openings at `(x=4/5, y=19)`;
- five through the east/south openings at `(x=11, y=25/26)`.

Before tick 296, arrivals into the box exceeded departures, so occupancy rose
from 6 at tick 100 to 14 at tick 240. The scheduler assigned work successfully,
but it did not price the shared exits those assignments would consume.

### 7.2 LLLG: not called

The LLLG dispatch is behind `lllg_active_`. The banner proves that value was
false. There is no search, warm start, guidance bank, successor generation, or
LLLG publication to diagnose in this run.

It is therefore invalid to attribute the cluster to:

- LLLG horizon 5 being too short;
- guidance horizon 8 being too short;
- warm-start invalidation;
- a guidance-search deadline cut;
- a LaCAM duplicate/configuration rejection;
- certificate demotion of an LLLG successor.

None of those code paths ran.

### 7.3 Baseline joint planner: distance descent plus depth-4 PIBT

The actual arm is the existing joint planner:

- `atlas_policy=joint`;
- `atlas_horizon=4`;
- `atlas_guide_all=off`;
- `guide_rankings=0`;
- exact small-map goal-distance fields;
- no lanes and no route price.

On an exact small map, baseline PIBT ranks candidate cells using distance to the
errand. With `guide_all=off`, it does not rank these robots against their
individual route guide. The distance field knows which portal is shortest, but
it does not encode the time-dependent queue already occupying that portal.

At the heartbeat immediately after the screenshot, the fleet-wide joint-layer
telemetry reports 398 held-contended outcomes. The contemporaneous contention
shadow decomposes these into 188 crossing, 90 same-direction queue, 62 opposing
edge, 43 blocker-held, 7 blocker-idle, 5 head-on, and 3 shared-goal cases (some
categories are separate projections; this is fleet-wide, not a per-box sum).

The planner resolves immediate conflicts, but a four-action horizon does not
alter the assignment-level source of the arrival pressure; it only chooses
near-term motions. It emits W for losers and tries again at the next window.
That is the observed queue.

### 7.4 Publication, executor, simulator, and resolver

The JSON distinguishes two possible authors of an executed W:

- `plannerPaths=W`: Atlas/executor asked the robot to stop;
- `plannerPaths=F/R/C`, `actualPaths=W`: the protected resolver demoted motion.

All 679 chamber waits in ticks 240..319 are the first kind. There are zero delay
ticks and zero resolver demotions in that box and interval. The framework did
not manufacture this cluster after planning; Atlas published the waits.

### 7.5 Runtime budget: not the cause

At 32 windows the log reports:

```text
budget_ms=1000
sched_ms_max=83.9
plan_ms_mean=0.4
window_ms_max=84.4
util_max=0.084
headroom_ms_mean=981.4
threads=1
PIBT budget_hits=0 deadline_hits=0
```

The baseline arm used under 8.5% of the one-second window at its maximum. The
cluster was not caused by a timeout. The expensive LLLG work was simply not
requested.

## 8. Hypothesis Verdicts

| Hypothesis | Verdict | Receipt |
|---|---|---|
| The scheduler left the 14 robots unassigned | REFUTED | 14/14 assigned at tick 296; 99.5% busy coverage in ticks 240..319 |
| Delay froze the chamber | REFUTED | zero chamber delay ticks |
| The protected resolver rejected Atlas motion | REFUTED | zero `planner motion -> actual W` demotions |
| LLLG ran but timed out/fell back | REFUTED | LLLG banner off/active=0; no `[ATLAS:LLLG]`; large budget headroom |
| The teal arrow is the local-guidance path | REFUTED | PlanViz draws it from agent to task; guidance is not read |
| Baseline distance-only joint planning queues at shared portals | SUPPORTED | two exit groups, 61.7% commanded W, guide_rankings=0, contemporaneous contention telemetry |
| Activated LLLG would or would not solve this queue | UNMEASURED | no LLLG maze run artifact exists in the inspected result set |

## 9. Root Cause

Primary configuration cause:

> `make atlas-viz-maze` runs the default-OFF Atlas arm. It does not pass
> `LORR_ATLAS_SMALL_LLLG=1`, so the image is not an LLLG image.

Runtime mechanism in the shown arm:

> Congestion-blind task assignment sends many task-bearing robots through two
> small exit groups. Exact-distance, depth-4 PIBT resolves only immediate
> conflicts, commands the losing robots to W, and retries. No traffic-aware
> guide, lane bias, or congestion price is active.

Visualization misunderstanding:

> The teal line is a straight task arrow, not a route and not local guidance.

## 10. Required Evidence for a Real LLLG Diagnosis

Do not change planner code based on this screenshot. First obtain a run whose
log proves all of the following:

1. `src_dirty=0` (or a recorded source-tree hash that closes).
2. `atlas_small_lllg=on`.
3. `atlas_small_lllg_active=1`.
4. `atlas_small_lllg_reason=eligible`.
5. Exactly one cumulative `[ATLAS:LLLG]` stream with `out_selected > 0`.
6. `succ_req`, `succ_cert`, `gpaths`, `grank`, and published slots are nonzero.
7. Deadline/continuity/refusal counts are reported, not inferred.

The PlanViz target needs an explicit opt-in environment seam (for example a
dedicated, validated Atlas-viz env list or a separate LLLG target) before it can
produce that receipt. Merely exporting the variable in the local shell is not
sufficient for the current remote SSH recipe.

After that receipt exists, repeat this same fixed-box reconstruction on a paired
OFF/ON run from the same binary. The first causal checks should be:

- chamber commanded-W share;
- median chamber dwell;
- arrivals versus departures at the two portal groups;
- LLLG selected/continuity/refusal counts;
- per-stage guidance and successor deadline cuts;
- warm-start state-deviation and seed-invalidation counts.

Any throughput effect claim remains an `lorrh ab` decision, not a conclusion
from PlanViz.

## 11. Final Answer

The visible robots were assigned. The wait was commanded by Atlas, not by delay
or the protected resolver. The shown run did not use LLLG at all, because the
default-OFF gate was not propagated by `make atlas-viz-maze`. The baseline
distance-only, depth-4 joint planner then formed a long but eventually draining
queue at two shared portal groups. This image cannot be used to say that local
guidance failed.
