# Huge PIBT Metrics Scene Compare: 2026-04-15

本记录用于解释当前 blocker 局部 PIBT / yield-chain 计数为什么没有继续转化为
`numTaskFinished` 增长，并作为下一轮优化的对照。

## Scope

- Current branch commit: `c031e9c` (`fix: expose huge-map PIBT diagnostics`)
- Branch state before this note: `track-combined` ahead of
  `origin/track-combined` by 5 commits
- Scenario set: public official default cases in `example_problems`
- Short-horizon diagnostic: `500` ticks
- Raw local artifacts:
  `local/benchmarks/huge_pibt_scene_compare_20260415`

The 500-tick run is a diagnostic for metrics linkage, not a replacement for the
5000-tick official baseline in `docs/baseline_results.md`.

## Commands

Seven-scene current-branch sweep:

```bash
CUDA_VISIBLE_DEVICES=${CUDA_VISIBLE_DEVICES:-2} \
LORR_BENCH_OUTPUT_SCREEN=2 \
LORR_BENCH_WALL_TIMEOUT_SEC=240 \
./scripts/run_benchmark_suite.sh \
  local/benchmarks/huge_pibt_scene_compare_20260415/cases_500.tsv \
  local/benchmarks/huge_pibt_scene_compare_20260415/default_500
```

Iron ablation variants:

```bash
# default
./build/lifelong --inputFile example_problems/iron_harvest.domain/iron-example_10000.json --simulationTime 500

# no yield/local reservation/active blocker yield
LORR_HUGE_BLOCKER_CHAIN_DEPTH=0 \
LORR_HUGE_BLOCKER_ROTATION_YIELD_ENABLE=0 \
LORR_HUGE_LOCAL_RESERVATION_ENABLE=0 \
LORR_HUGE_ACTIVE_BLOCKER_YIELD_ENABLE=0 \
./build/lifelong --inputFile example_problems/iron_harvest.domain/iron-example_10000.json --simulationTime 500

# reservation off
LORR_HUGE_LOCAL_RESERVATION_ENABLE=0 ./build/lifelong ...

# active blocker yield off
LORR_HUGE_ACTIVE_BLOCKER_YIELD_ENABLE=0 ./build/lifelong ...

# local PIBT priority on
LORR_HUGE_LOCAL_PIBT_PRIORITY_ENABLE=1 ./build/lifelong ...
```

## Seven-Scene Metrics

Only `iron` enters the huge bounded planner path in this public default set.
The other scenes have all huge PIBT counters at zero, so they are not evidence
for or against blocker local PIBT. `bos`, `fulfill`, and `orz` also show entry
timeouts in this short run; those are separate bottlenecks.

| Case | Finished | Planner mean s | Entry timeouts | Huge invocations | Yield successes | Yield success ratio | Local reservations | Pre-yield attempts |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `bos` | `107` | `1.464569` | `148` | `0` | `0` | `0.000000` | `0` | `0` |
| `fulfill` | `0` | `1.535823` | `118` | `0` | `0` | `0.000000` | `0` | `0` |
| `iron` | `10` | `0.020847` | `0` | `51` | `6583` | `0.816851` | `148` | `26` |
| `maze` | `43` | `0.887669` | `0` | `0` | `0` | `0.000000` | `0` | `0` |
| `orz` | `2` | `1.377624` | `4` | `0` | `0` | `0.000000` | `0` | `0` |
| `rand` | `299` | `0.898318` | `0` | `0` | `0` | `0.000000` | `0` | `0` |
| `room` | `99` | `0.925124` | `0` | `0` | `0` | `0.000000` | `0` | `0` |

## Iron Ablation

The current yield-chain logic is effective at removing immediate forward
blocks, but the extra motion mostly does not become task progress.

| Variant | Finished | Planner mean s | Actionful ratio | Blocked FW | Blocked FW ratio | Idle pushes | Idle rotations | Forced local moves | Active yields | Local reservations | Yield successes | Yield failures | Yield success ratio | Pre-yield attempts | Pre-yield successes | Local yield actions |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `iron_no_yield` | `8` | `0.021198` | `0.573137` | `27808` | `0.322554` | `0` | `0` | `0` | `0` | `0` | `0` | `27809` | `0.000000` | `1` | `0` | `0` |
| `iron_default` | `10` | `0.019770` | `0.874722` | `1464` | `0.017478` | `7234` | `139` | `108` | `199` | `148` | `6583` | `1476` | `0.816851` | `26` | `15` | `7481` |
| `iron_no_reservation` | `10` | `0.019733` | `0.878619` | `1457` | `0.017386` | `7709` | `132` | `0` | `253` | `0` | `7057` | `1469` | `0.827703` | `25` | `14` | `7841` |
| `iron_no_active_yield` | `10` | `0.021390` | `0.873459` | `1527` | `0.018205` | `7040` | `146` | `114` | `52` | `155` | `6390` | `1537` | `0.806106` | `24` | `15` | `7300` |
| `iron_priority_on` | `10` | `0.025058` | `0.889265` | `597` | `0.007165` | `7462` | `480` | `321` | `980` | `614` | `6811` | `910` | `0.882140` | `340` | `216` | `8263` |

Key deltas:

- `iron_default` vs `iron_no_yield`: blocked-forward ratio drops from
  `32.2554%` to `1.7478%`, but finished tasks only rise from `8` to `10`.
- `iron_priority_on` vs `iron_default`: blocked-forward ratio drops further to
  `0.7165%`, pre-yield attempts rise from `26` to `340`, active yields rise
  from `199` to `980`, and local reservations rise from `148` to `614`, but
  finished tasks remain exactly `10`.
- `iron_no_reservation` and `iron_no_active_yield` both finish `10`, so current
  local reservation and active-blocker-yield traffic are not on the
  task-completion critical path at this horizon.

## Event-Level Check

The output JSON `events` are task-location progress events, not generic robot
movement events. A task is finished when its event index reaches the number of
locations in that task.

| Variant | Task events | Finished events | Partial events | Finished task ids added vs `no_yield` |
| --- | ---: | ---: | ---: | --- |
| `iron_no_yield` | `522` | `8` | `514` | `[]` |
| `iron_default` | `525` | `10` | `515` | `[42, 486]` |
| `iron_no_reservation` | `525` | `10` | `515` | `[42, 486]` |
| `iron_no_active_yield` | `525` | `10` | `515` | `[42, 486]` |
| `iron_priority_on` | `525` | `10` | `515` | `[42, 486]` |

`iron_priority_on` and `iron_default` have the same task-event set. The extra
priority-driven yielding changes low-level movement counters, but it does not
advance any additional task waypoint in the 500-tick output.

Timed event diff from `iron_no_yield` to `iron_default`:

| Change | Event |
| --- | --- |
| added | `(326, 1630, 42, 2)` |
| added | `(361, 8096, 515, 1)` |
| added | `(406, 6029, 516, 1)` |
| added | `(449, 4037, 486, 2)` |
| added | `(450, 8465, 517, 1)` |
| added | `(459, 6275, 518, 1)` |
| added | `(480, 5655, 519, 1)` |
| lost | `(391, 8096, 515, 1)` |
| lost | `(426, 6029, 516, 1)` |
| lost | `(480, 8465, 517, 1)` |
| lost | `(489, 6275, 518, 1)` |

The real completion gain from yielding is therefore two finished tasks:
`42` at tick `326`, and `486` at tick `449`. Later yield-heavy variants do not
add any more finished task events.

## Root Cause

The blocker local PIBT mechanism is firing and is useful for local movement:
it converts a large share of blocked forward attempts into actionful local
motion. The failure is conversion from local motion to task throughput.

Current successful yield chains are mostly moving blockers or idle local agents
out of immediate conflict. They are not selected by task criticality, so many
successful chains clear local cells that do not shorten a near-term task
completion path. This explains the metric split:

- movement metrics improve sharply;
- task-event count barely changes;
- stronger priority/yield settings produce more local activity and lower
  blocked-forward ratios, but no new task progress events.

So the next blocker-level work should not increase scheduler caps or simply
increase yield volume. The missing link is choosing when and where to run local
PIBT based on the requester/task frontier, then measuring whether that local
repair creates task events shortly afterward.

## Next Optimization Direction

Prioritize blocker local PIBT by task-progress value:

- Trigger local PIBT/reservation only when the blocked requester is assigned,
  close to its next task location, or on the final task leg.
- Rank escape cells by whether they unblock the requester path, not only by
  local vacancy or short-term collision feasibility.
- Let active blockers join local reorder when they are on the requester path or
  are themselves close to a task event; otherwise keep them out to reduce
  non-critical traffic.
- Replace reservation-only escape with a short reservation toward the
  requester's next task waypoint for small congestion clusters.

Add conversion metrics before more algorithm tuning:

- `hugeBoundedPlannerYieldSuccessRequesterTaskEvent10`
- `hugeBoundedPlannerYieldSuccessRequesterTaskEvent50`
- `hugeBoundedPlannerYieldSuccessAnyTaskEvent10`
- `hugeBoundedPlannerYieldSuccessAnyTaskEvent50`
- `hugeBoundedPlannerCriticalRequesterAttempts`
- `hugeBoundedPlannerCriticalRequesterSuccesses`

These should make the next comparison answer whether a local yield chain
creates task progress within 10 or 50 ticks, instead of only saying that it
created a legal movement chain.

## Follow-Up: Task-Frontier Gate

After the initial analysis, the huge-map local PIBT path was changed to gate
blocker yielding by requester task frontier:

- requester must be near its next task location or on a final leg within the
  bounded local-repair distance;
- escape-cell scoring penalizes cells on the requester-to-next-task Manhattan
  corridor;
- local reservations are extended for a short lookahead toward the requester's
  next task waypoint;
- stdout/meta now include yield-success conversion probes for requester-task
  and any-task events within 10 and 50 ticks.

GPU `1`, `iron`, 500-tick diagnostic:

| Variant | Finished | Planner mean s | Blocked FW ratio | Critical attempts | Critical successes | Noncritical skips | Yield successes | Probes | Requester event 50 | Any event 50 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `default` | `10` | `0.028540` | `0.318743` | `5` | `5` | `27446` | `3` | `5` | `0` | `2` |
| `no_yield` | `8` | `0.029299` | `0.322542` | `362` | `0` | `27446` | `0` | `0` | `0` | `0` |

This keeps the 500-tick task gain over no-yield while reducing successful
yield-chain volume from thousands to single digits. The new conversion metrics
still show `0` requester-task events within 50 ticks, so the remaining gain is
indirect; the next target is to make requester-event conversion nonzero rather
than broadening yield volume again.

## Follow-Up: Requester-Owned Corridor

The next change keeps the intervention scoped to requesters that already had a
successful local yield. It does not expand the general local-yield trigger set.

- successful-yield requesters keep a sticky task-frontier corridor for 200
  ticks by default (`LORR_HUGE_REQUESTER_CORRIDOR_TTL`);
- active requester corridors use a deeper local chain depth of 5 by default
  (`LORR_HUGE_REQUESTER_CORRIDOR_CHAIN_DEPTH`) while the global blocker-chain
  default remains unchanged;
- close-task/task-event corridor broadening was removed from the default code
  path;
- yield conversion metrics now include requester-task and any-task windows at
  200 and 300 ticks, in addition to 10 and 50.

GPU `1`, `iron`, 500-tick diagnostic:

| Variant | Finished | Planner mean s | Critical attempts | Critical successes | Yield successes | Chain failures | Requester corridor agents | Requester corridor reservations | Probes | Req event 10 | Req event 50 | Req event 200 | Req event 300 | Any event 50 | Any event 200 | Any event 300 | Pending |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `iron_requester_chain` | `10` | `0.027929` | `4` | `4` | `4` | `2` | `184` | `409` | `4` | `0` | `0` | `1` | `2` | `2` | `4` | `4` | `2` |
| `iron_no_yield_chain_metrics` | `8` | `0.029246` | `362` | `0` | `0` | `362` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` |

The extra completed tasks versus no-yield remain task `42` and task `486`:

| Task | Requester | First event tick | Completion tick | Completion latency from traced yield |
| ---: | ---: | ---: | ---: | ---: |
| `42` | `1630` | `21` | `326` | about `196` ticks from the yield trace at tick `130` |
| `486` | `4037` | `6` | `449` | about `299` ticks from the yield trace at tick `150` |

This confirms the blocker/yield mechanism is reaching the right requesters, but
not soon enough for the 10/50-tick conversion target. The next optimization
should reduce requester post-yield travel/wait latency, not admit more generic
yield candidates.

## Follow-Up: ETA-Aware Requester Latency

The requester-latency pass keeps the same requester-owned trigger surface and
adds ETA-aware accounting:

- requester corridor TTL is extended up to the requester lower-bound ETA plus
  the 50-tick conversion window, capped at 300 ticks;
- requester-owned corridor reservations use a 6-step lookahead by default
  (`LORR_HUGE_REQUESTER_CORRIDOR_LOOKAHEAD`);
- active requester corridors get an extra final-approach priority boost when
  the lower-bound ETA is within the 50-tick window plus a planner-tick margin;
- metrics now include `hugeBoundedPlannerYieldSuccessRequesterEtaSlack50TaskEvent`,
  which counts requester events whose post-yield latency is within
  `min_eta + 50`.

GPU `1`, `iron`, 500-tick diagnostic:

| Variant | Finished | Planner mean s | Critical attempts | Critical successes | Yield successes | Requester corridor agents | Requester corridor reservations | Probes | Req event 50 | Req event 200 | Req event 300 | ETA-slack 50 | Reachable50 probes | Reachable50 event 50 | Pending |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `iron_eta_slack_default` | `10` | `0.028486` | `4` | `4` | `4` | `187` | `459` | `4` | `0` | `1` | `2` | `1` | `3` | `0` | `2` |
| `iron_eta_slack_no_yield` | `8` | `0.027452` | `362` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` |

The absolute 50-tick metric remains zero because the successful requester
probes start far from the task frontier. With `agentMaxCounter=3`, task `42`
has a lower-bound travel time of about `123` ticks from the yield trace, and
task `486` has a lower-bound travel time of about `258` ticks. Task `486`
finishes within the ETA plus 50 ticks; task `42` misses that tighter measure
because requester `1630` has exogenous delay intervals `[141, 158]` and
`[243, 269]` between yield and completion.

This means the remaining 10/50 gap is not primarily more local PIBT trigger
surface. The controllable target is now the residual above physical ETA and
known delay, especially for requesters that reach the ETA-ready zone but still
do not produce a task event.

## Follow-Up: ETA-Due Requester Conversion

The next pass narrows the metric and control target further. Instead of asking
for an absolute 50 ticks from the original yield point, it starts a requester
conversion clock at `yield_start + lower_bound_eta`. This separates three
cases that were previously conflated:

- requester task event within 10/50 ticks after ETA due;
- ETA-due requester still pending or expired without task event;
- ETA-due requester blocked by real simulator delay, using `system_states`
  rather than the planner prediction state.

The local behavior change is also limited to active requester corridors:
ETA-due requesters get the deeper local chain depth
(`LORR_HUGE_REQUESTER_READY_CHAIN_DEPTH`, default `8`), and local reservation
targets are ordered so active ETA-due requester corridors run before generic
local reservations. Scheduler caps and yield candidate admission were not
increased.

Raw local artifacts:
`local/benchmarks/huge_pibt_requester_eta_ready_20260415`.

GPU `1`, `iron`, 500-tick diagnostic:

| Variant | Finished | Planner mean s | Crit att | Crit succ | Yield succ | Corr agents | Corr res | Probes | Req50 | Req200 | Req300 | ETA-slack 50 | ETA-due probes | ETA-due 10 | ETA-due 50 | ETA-due expired | ETA-due delayed | Reach probes | Reach expired | Pending |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `iron_eta_slack_default` | `10` | `0.028486` | `4` | `4` | `4` | `187` | `459` | `4` | `0` | `1` | `2` | `1` | `n/a` | `n/a` | `n/a` | `n/a` | `n/a` | `3` | `n/a` | `2` |
| `iron_eta_ready_default` | `10` | `0.028839` | `4` | `4` | `4` | `187` | `459` | `4` | `0` | `1` | `2` | `1` | `n/a` | `n/a` | `n/a` | `n/a` | `n/a` | `3` | `3` | `2` |
| `iron_eta_due_delayaware` | `10` | `0.028928` | `4` | `4` | `4` | `187` | `459` | `4` | `0` | `1` | `2` | `1` | `3` | `0` | `1` | `1` | `1` | `3` | `3` | `2` |
| `iron_eta_due_no_yield` | `8` | `0.029084` | `362` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` |

Interpretation:

- The physically meaningful ETA-due metric is no longer zero:
  `1/3` ETA-due probes convert within 50 ticks after lower-bound ETA.
- One ETA-due probe expires and also sees real delay. This matches requester
  `1630` / task `42`, where delay interval `[243, 269]` overlaps the
  lower-bound due tick around `253`; the raw completion at tick `326` is
  outside ETA+50, but inside ETA+50 after discounting that delay.
- The remaining gap at 500 ticks is one ETA-due pending requester, not a lack
  of generic yield volume. The next optimization target should be delay-aware
  ETA slack accounting and the still-pending ETA-due requester corridor, not
  scheduler cap or broad yield admission.

## Follow-Up: Delay-Adjusted ETA-Due Corridor

This pass keeps the same yield trigger surface and targets the requester after
the yield has already succeeded:

- requester ETA slack now discounts observed simulator delay ticks from
  `curr_states` or `system_states`;
- ETA-due conversion now has both strict and delay-adjusted 50-tick counters;
- active requester corridors are retained through ETA plus the 50-tick window
  plus `LORR_HUGE_REQUESTER_ETA_DUE_CORRIDOR_EXTENSION` (default `100`, capped
  by a 450-tick TTL);
- active ETA-due and overdue requester corridors get stronger frontier and
  local-reservation priority, so the reservation target stays bound to the
  requester's task frontier.

GPU `1`, `iron`, 500-tick diagnostic:

| Variant | Finished | Planner mean s | Yield succ | Yield fail | Local res | Corridor res | Probes | ETA-slack 50 | Delay-adj ETA-slack 50 | ETA-due probes | ETA-due 50 | Delay-adj ETA-due 50 | ETA-due expired | Delay-adj expired | ETA-due delayed | ETA-due pending | Pending |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `iron_eta_due_delayaware` | `10` | `0.028928` | `4` | `2` | `463` | `459` | `4` | `1` | `n/a` | `3` | `1` | `n/a` | `1` | `n/a` | `1` | `n/a` | `2` |
| `iron_eta_delay_adjusted` | `10` | `0.028680` | `4` | `2` | `463` | `459` | `4` | `1` | `2` | `3` | `1` | `2` | `1` | `0` | `1` | `1` | `2` |
| `iron_eta_delay_adjusted_no_yield` | `8` | `0.027796` | `0` | `362` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` | `0` |

Interpretation:

- The strict ETA-due 50-tick conversion is unchanged at `1/3`, but the
  delay-adjusted conversion is `2/3`. The previous expired delayed case is now
  accounted as physically on-time after discounting observed delay.
- Delay-adjusted ETA-due expired is `0`. The new ETA-due pending gauge
  isolates one ETA-due requester, while the older overall pending gauge remains
  `2`; the remaining ETA-due case is structurally pending, not merely delayed
  by the simulator.
- The no-yield sanity run keeps every new conversion metric at `0`, so the
  counters are tied to actual blocker-yield probes and not generic planner
  motion.

Raw local artifacts:

- `local/benchmarks/huge_pibt_requester_eta_ready_20260415/gpu1_eta_delay_adjusted_500`
- `local/benchmarks/huge_pibt_requester_eta_ready_20260415/gpu1_eta_delay_adjusted_no_yield_500`

## Follow-Up: System-State ETA Readiness

The remaining `iron_eta_delay_adjusted` pending case was traced with
`LORR_HUGE_YIELD_TRACE_ENABLE=1`. The root cause was not a blocker that local
PIBT failed to clear. The requester ETA was computed from planner-predicted
`curr_states`, while task events are driven by actual simulator
`system_states`. For task `318`, requester `4649` at timestep `360`:

- system-state location `610517` was `67` cells from target `610450`
  (`min_eta_ticks=201`);
- planner-predicted location `610493` was only `43` cells away
  (`planner_min_eta_ticks=129`);
- the task event happened at timestep `561`, exactly system-state ETA, but
  outside the old predicted-state ETA+50 window.

This pass makes requester yield probes, requester corridor ETA-due, and
ETA-near readiness use `system_states` first and fall back to `curr_states`
only when actual state is unavailable. The trace now prints both actual and
predicted ETA inputs. A no-benefit future-blocker prefetch experiment was
dropped from the patch.

GPU `1`, `iron`, diagnostic comparison:

| Variant | Ticks | Finished | Planner mean s | Probes | ETA-due probes | ETA-due 10 | ETA-due 50 | Delay-adj ETA-due 50 | ETA-due expired | Delay-adj expired | ETA-due delayed | ETA-due pending | Reachable50 probes | Reachable50 margin 50 | Reachable50 expired |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `iron_eta_delay_adjusted` | `500` | `10` | `0.028680` | `4` | `3` | `0` | `1` | `2` | `1` | `0` | `1` | `1` | `3` | `0` | `3` |
| `iron_eta_system_state_500` | `500` | `10` | `0.027640` | `4` | `2` | `1` | `2` | `2` | `0` | `0` | `0` | `0` | `2` | `1` | `1` |
| `iron_eta_prefetch_600` | `600` | `13` | `0.027619` | `5` | `3` | `0` | `1` | `2` | `2` | `1` | `1` | `0` | `4` | `0` | `3` |
| `iron_eta_system_state_600` | `600` | `13` | `0.027018` | `5` | `3` | `2` | `3` | `3` | `0` | `0` | `0` | `0` | `3` | `2` | `1` |

Interpretation:

- ETA-due requester conversion is now `100%` on the ETA-due probes in both
  500 and 600 tick diagnostics. The old "yield success but no task event" case
  was a false ETA-ready classification caused by planner prediction lead.
- Task completion is unchanged (`10` at 500, `13` at 600), so this patch should
  be treated as fixing the trigger and metric baseline, not as increasing iron
  throughput by itself.
- The next real throughput target is not more yield candidates. It is reducing
  the actual system-state distance or executor backlog before the requester
  enters the ETA window.

Raw local artifacts:

- `local/benchmarks/huge_pibt_requester_eta_ready_20260415/gpu1_eta_system_state_500`
- `local/benchmarks/huge_pibt_requester_eta_ready_20260415/gpu1_eta_system_state_600`

## Follow-Up: Staged Action Backlog Cap

The next bottleneck was planner prediction lead: the planner could keep a
longer non-wait staged action backlog than the simulator had actually executed,
so requester ETA readiness was correct only after switching to `system_states`,
but the requester could still be physically far behind the predicted path.

This pass caps per-agent non-wait staged actions only on huge instances. It
does not change scheduler cap or yield candidate admission.

- default huge-instance cap: `6` non-wait staged actions;
- override: `LORR_HUGE_STAGED_ACTION_CAP`;
- disable: `LORR_HUGE_STAGED_ACTION_CAP_ENABLE=0`;
- stdout/meta fields: `executorStagedActionCap*`,
  `executorStagedActionThrottle*`, and staged initial/appended counts.

GPU `1`, `iron`, 500/600-tick diagnostics:

| Variant | Ticks | Finished | Planner mean s | Blocked FW ratio | Actionful ratio | Critical requester | Yield succ | ETA-due 50 | Pending | Staged cap | Throttle ratio |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `iron_eta_system_state_500` | `500` | `10` | `0.027640` | `0.319433` | `0.575741` | `4/4` | `4` | `2/2` | `2` | `n/a` | `n/a` |
| `iron_eta_staged_defaultcap6_500` | `500` | `10` | `0.027831` | `0.271652` | `0.628485` | `3/3` | `3` | `2/2` | `1` | `6` | `0.154430` |
| `iron_eta_system_state_600` | `600` | `13` | `0.027018` | `0.376121` | `0.521388` | `5/5` | `22` | `3/3` | `2` | `n/a` | `n/a` |
| `iron_eta_staged_defaultcap6_600` | `600` | `13` | `0.026591` | `0.323872` | `0.575868` | `4/4` | `4` | `3/3` | `1` | `6` | `0.157494` |

Cap sweep at 600 ticks:

| Variant | Finished | Planner mean s | Blocked FW ratio | Actionful ratio | Critical requester | Yield succ | Staged cap | Throttle ratio |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `system_state` | `13` | `0.027018` | `0.376121` | `0.521388` | `5/5` | `22` | `n/a` | `n/a` |
| `cap12` | `13` | `0.029087` | `0.343506` | `0.555224` | `4/4` | `4` | `12` | `0.113840` |
| `cap8` | `13` | `0.027316` | `0.330088` | `0.568880` | `4/4` | `4` | `8` | `0.143015` |
| `cap6` | `13` | `0.026591` | `0.323872` | `0.575868` | `4/4` | `4` | `6` | `0.157494` |
| `cap4` | `13` | `0.026064` | `0.315149` | `0.588699` | `4/5` | `4` | `4` | `0.180057` |

Interpretation:

- Capping staged backlog improves actual movement quality without increasing
  yield volume: at 600 ticks, blocked-forward ratio drops from `0.376121` to
  `0.323872`, and actionful ratio rises from `0.521388` to `0.575868`.
- A blunt planner horizon cut is not equivalent. `LORR_HUGE_PLANNER_HORIZON_CAP=3`
  finished only `9` tasks at 500 ticks, so the useful change is bounding
  executor backlog while keeping the planner's normal short horizon.
- `cap4` has the best low-level movement metrics, but it misses one critical
  requester success (`4/5`) in the 600-tick sweep. `cap6` is the conservative
  default because it preserves critical-requester success in both 500 and 600
  diagnostics while still removing most of the backlog effect.
- Task throughput is unchanged (`10` at 500, `13` at 600). The patch fixes
  physical/predicted backlog pressure and gives new metrics for it; the next
  throughput work still needs to make the requester itself generate the next
  task event, not broaden generic yield candidates.

Raw local artifacts:

- `local/benchmarks/huge_pibt_requester_eta_ready_20260415/gpu1_eta_staged_defaultcap6_500`
- `local/benchmarks/huge_pibt_requester_eta_ready_20260415/gpu1_eta_staged_defaultcap6_600`
- `local/benchmarks/huge_pibt_requester_eta_ready_20260415/gpu1_eta_staged_cap4_metrics_600`
- `local/benchmarks/huge_pibt_requester_eta_ready_20260415/gpu1_eta_staged_cap12_metrics_600`
