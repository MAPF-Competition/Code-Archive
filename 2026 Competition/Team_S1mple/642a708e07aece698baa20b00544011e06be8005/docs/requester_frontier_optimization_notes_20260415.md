# Requester Frontier Optimization Notes - 2026-04-15

## Default cap6 checkpoint

- Baseline reference: `local/benchmarks/huge_pibt_requester_eta_ready_20260415/gpu1_eta_staged_defaultcap6_600`.
- Cleanup verification: `local/benchmarks/huge_pibt_requester_eta_ready_20260415/gpu1_postcleanup_default_600`.
- Both finish `13` tasks at 600 ticks on `iron-example_10000` with GPU 1.
- The new proactive requester corridor metrics are wired through stdout/meta and stay at zero by default:
  - `hugeBoundedPlannerProactiveRequesterCandidates`
  - `hugeBoundedPlannerProactiveRequesterCorridors`
  - `hugeBoundedPlannerProactiveRequesterActiveLimitSkips`

## Proactive Corridor Probe

Command shape:

```bash
CUDA_VISIBLE_DEVICES=1 ./scripts/run_benchmark_case.sh \
  iron_proactive_corridor_600 \
  example_problems/iron_harvest.domain/iron-example_10000.json \
  600 \
  local/benchmarks/huge_pibt_requester_eta_ready_20260415/gpu1_proactive_corridor_600
```

Result:

- `numTaskFinished`: `13`, unchanged from defaultcap6.
- `hugeBoundedPlannerProactiveRequesterCandidates`: `20`.
- `hugeBoundedPlannerProactiveRequesterCorridors`: `20`.
- `hugeBoundedPlannerRequesterCorridorReservations`: `4374` versus `587` defaultcap6.
- Output task events were unchanged despite the extra reservations.

Conclusion: proactive corridor seeding can trigger, but broad early corridor reservation does not convert into earlier requester task events on this case. It is therefore left disabled by default behind `LORR_HUGE_PROACTIVE_REQUESTER_CORRIDOR_ENABLE`.

## Near-Miss Requester

At 700 ticks with proactive disabled:

- `task 480` completes at tick `660`.
- Agent `8023` reaches the first task location at tick `69`.
- Actual path contains an `empty_staged` gap after the first task event before the next planner-provided turn/forward sequence.

Trace command used:

```bash
CUDA_VISIBLE_DEVICES=1 LORR_EXECUTOR_TRACE_AGENT=8023 ./scripts/run_benchmark_case.sh \
  iron_trace8023_600 \
  example_problems/iron_harvest.domain/iron-example_10000.json \
  600 \
  local/benchmarks/huge_pibt_requester_eta_ready_20260415/gpu1_trace8023_600
```

Key trace segment:

```text
timestep=69..79 reason=empty_staged
timestep=80..85 reason=turn_or_wait_action
timestep=86.. reason=forward_go
```

Conclusion: this blocker is not solved by expanding local yield or by adding more reservation candidates. The next useful optimization should target planner/scheduler handoff at task frontier, so an agent that just consumed one task location can continue toward the next task location without waiting for the next regular planning batch.

## Task-Frontier Continuation Probe

This pass added an optional huge-instance planner probe behind
`LORR_HUGE_TASK_FRONTIER_CONTINUATION_ENABLE`. The probe simulates task-index
advancement inside the bounded planner horizon: when a simulated requester reaches
the current task location, later horizon steps may target the next location in
the same task. The metrics are wired through stdout/meta:

- `hugeBoundedPlannerTaskFrontierSimulatedAdvances`
- `hugeBoundedPlannerTaskFrontierContinuationActions`

GPU 1 results on `iron-example_10000`:

| Variant | Ticks | Finished | Continuation actions | Staged throttle skips | Notes |
| --- | ---: | ---: | ---: | ---: | --- |
| defaultcap6 cleanup | 600 | 13 | n/a | 11238 | Reference run. |
| broad continuation | 600 | 13 | 2295 | 13900 | Triggered widely but pushed many existing task events later. |
| broad continuation | 700 | 14 | 2300 | 14973 | Task `480` final event moved from `660` to `667`. |
| corridor-only continuation | 600 | 13 | 0 | 11238 | Too narrow; equivalent to baseline on this case. |
| staged-slack <= 2 | 600 | 13 | 1245 | 11337 | Many events moved earlier by 10 ticks, but no finish gain. |
| staged-slack <= 2 | 700 | 14 | 1249 | 12349 | Task `480` unchanged at `660`. |
| staged-slack == 0 | 600 | 13 | 37 | 11282 | Very narrow but still delayed two events by 10 ticks. |

Conclusion: naive task-frontier continuation is real and measurable, but it is
not yet a safe default. The broad variant fills staged queues and increases
throttling; narrow variants do not move the next completion boundary on this
case. The probe is left disabled by default and should only be re-enabled with a
stronger selector that predicts downstream task-event gain instead of merely
detecting simulated task-index advancement.

## ETA-Gated Optimistic Frontier Handoff

The broad continuation failure was a target binding problem at the task frontier:
after the predicted state reached the current task location, the next planner
cycle could still see the official `idx_next_loc` before the task manager caught
up. That pulled the agent back toward the old task location and caused short
oscillations such as `R6,F3,R6,F3` on task `480`.

The new default handoff keeps a short-lived optimistic frontier per agent:

- It is created only when the predicted candidate is at the official current
  task location.
- It survives across planner cycles until the official task index advances,
  the task changes, or the TTL expires.
- Creation is gated by actual `system_state`: the agent must not be in delay and
  the system ETA to the current task location must be within
  `LORR_HUGE_TASK_FRONTIER_HANDOFF_SYSTEM_ETA_TICKS` (`18` by default).
- Creation also requires the agent to have no more than
  `LORR_HUGE_TASK_FRONTIER_HANDOFF_MAX_STAGED_NONWAIT` non-wait staged actions
  (`5` by default). This keeps the handoff focused on requesters whose staged
  queue still has room for a near-frontier correction, without opening the broad
  continuation path again.
- `LORR_HUGE_TASK_FRONTIER_IDLE_CRITICAL_ENABLE` is left disabled by default
  because the idle-critical probe expanded requester corridors without moving
  task `480` or improving completions.

GPU 1 results on `iron-example_10000`:

| Variant | Ticks | Finished | Continuation actions | Staged throttle skips | Requester event <=50 | ETA-due requester event <=50 | Task `480` final | Notes |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| defaultcap6 cleanup | 600 | 13 | n/a | 11238 | 0 | 3 | n/a | Reference run. |
| idle-critical probe | 600 | 13 | 26 | 11465 | n/a | n/a | n/a | Corridor agents rose from `238` to `1161`; task `480` path unchanged. |
| broad optimistic handoff, no ETA gate | 600 | 13 | 4211 | 12287 | n/a | n/a | n/a | Fixed task `480` oscillation but delayed early delayed agents. |
| ETA-gated handoff, no staged limit | 600 | 13 | 3844 | 11957 | 2 | 4 | n/a | `25` common task events moved earlier, `0` moved later. |
| ETA-gated handoff, staged <=4 | 600 | 13 | 2736 | 11274 | 1 | 4 | n/a | Keeps task `480`, but loses one requester 50-tick conversion. |
| ETA-gated handoff, staged <=5 default | 600 | 13 | 3462 | 11667 | 2 | 4 | n/a | Same 50-tick requester conversion as no-limit, with fewer continuation actions and throttle skips. |
| baseline | 700 | 14 | n/a | 12274 | 0 | 3 | 660 | Task `480` reference completion. |
| broad continuation | 700 | 14 | 2300 | 14973 | n/a | n/a | 667 | Old continuation made task `480` worse. |
| ETA-gated handoff, no staged limit | 700 | 14 | 3848 | 12857 | 2 | 4 | 650 | Task `480` final event moved `10` ticks earlier than baseline. |
| ETA-gated handoff, staged <=5 default | 700 | 14 | 3466 | 12581 | 2 | 4 | 650 | Preserves task `480` gain while reducing throttle versus no-limit. |

Task `480` path improvement at 600 ticks:

- Baseline segment: `R3,F42,R3,F21,W11,R6,F14`.
- ETA-gated handoff segment: `R3,F42,R3,F21,W1,R6,F24`.

Conclusion: the useful lever is not more scheduler allocation or a wider yield
candidate set. The measured win comes from keeping the requester bound to its
next task frontier across the task-event boundary, while using actual system ETA
and delay state plus staged-queue headroom to avoid optimistic handoff for
agents that are still delayed, too far from the current task point, or already
carrying a full staged queue.

## Opened-Wait Local PIBT Probe

The next probe targeted requesters that already opened a task index
(`idx_next_loc > 0`) but then sat with an empty staged queue. The intent was to
avoid expanding scheduler caps and instead let a blocked requester clear its
immediate next cell through local PIBT.

Implementation details:

- Added opened-frontier wait tracking and stdout/meta metrics:
  `hugeBoundedPlannerOpenedFrontierWaitAgents`,
  `hugeBoundedPlannerOpenedFrontierWaitReadyAgents`,
  `hugeBoundedPlannerOpenedFrontierWaitSelected`, and
  `hugeBoundedPlannerOpenedFrontierWaitActions`.
- Added opt-in planner/executor single-agent traces through
  `LORR_PLANNER_TRACE_AGENT` and `LORR_EXECUTOR_TRACE_AGENT`.
- Kept opened-wait out of global `critical`; it only gates local PIBT at the
  exact blocked-forward site.
- Required the staged queue to be actually empty by default
  (`LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_REQUIRE_EMPTY_STAGED=1`).
- Added a local-yield ETA guard
  (`LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_LOCAL_YIELD_MAX_ETA_TICKS`, default
  `62`) and tightened the default opened-wait distance window to `64`. Wider
  windows remain available through
  `LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_PRIORITY_MAX_DISTANCE`.

Trace finding:

- Agent `5179` / task `266` was a real opened-wait requester. With a wide
  opened-wait window it became selected at `wait_age=30` and received `FW`
  actions, then advanced east after blocker `943` cleared.
- That validates the mechanism, but the target was still about `1150` map cells
  from the task frontier, so it is not an ETA-ready requester and should not be
  default local-yield traffic.

GPU 1 results on `iron-example_10000`:

| Variant | Ticks | Finished | Opened-wait agents | Opened-wait actions | Yield probes | Requester event <=50 | Pending probes | Throttle skips | Planner mean |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| staged<=5 handoff default | 600 | 13 | n/a | n/a | 6 | 2 | 1 | 11667 | 0.028152 |
| broad opened-wait critical, no persistent corridor | 600 | 13 | 6219 | 2189 | 1636 | 2 | 1254 | 14493 | 0.029814 |
| local-only opened-wait, distance 2048 | 600 | 13 | 6219 | 2212 | 1635 | 2 | 1253 | 14493 | 0.030404 |
| distance 256 probe | 600 | 13 | 397 | 86 | 82 | 2 | 68 | 11774 | 0.028547 |
| ETA-gated default | 600 | 13 | 0 | 0 | 6 | 2 | 1 | 11667 | 0.025972 |
| staged<=5 handoff default | 700 | 14 | n/a | n/a | 7 | 2 | 2 | 12581 | n/a |
| ETA-gated default | 700 | 14 | 0 | 0 | 7 | 2 | 2 | 12581 | 0.025840 |

Conclusion: broad opened-wait local PIBT can move individual stalled requesters,
but on this iron case it produces many yield successes that do not convert into
requester task events. The default therefore targets only ETA-near opened-wait
requesters and avoids the far-start yield traffic. Future optimization should
look at the small set of reachable/ETA-due probes that still miss requester
events, not at increasing scheduler caps or widening opened-wait candidates.

## Reachable ETA Slack And Probe De-Dup

The 800 tick trace showed that the raw `reachable50_task_event50` metric was
over-penalizing physically long final legs. Several requesters started their
yield probe far from the final task point, became reachable later, and then
finished within ETA slack:

| Requester / task | Yield tick | Start ETA | Event tick | Finding |
| --- | ---: | ---: | ---: | --- |
| `4037` / `486` | 150 | 282 | 435 | Needed far-start local yield; removing it drops this finish. |
| `4649` / `318` | 390 | 153 | 543 | Event is about 48 ticks after ETA <= 50. |
| `8169` / `505` | 510 | 201 | 726 | Delay-adjusted ETA slack explains the miss. |
| `4987` / `79` | 630 | 213 | n/a by 800 | True residual pending sample. |

Two probes at ticks `720` and `730` were duplicate records for the same
`4987` / task `79` / index `1` requester. Conversion tracking now de-duplicates
same requester/task/index probes while keeping a separate
`hugeBoundedPlannerYieldSuccessDuplicateSkips` metric.

GPU 1 results on `iron-example_10000`:

| Variant | Ticks | Finished | Yield probes | Duplicate skips | Pending probes | Reachable50 probes | Reachable50 delay-adjusted ETA slack | Planner mean |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| ETA-gated default before de-dup | 800 | 17 | 9 | n/a | 3 | 7 | 4 / 7 | 0.025436 |
| final distance 20 probe | 800 | 13 | 2 | n/a | 0 | 0 | 0 / 0 | 0.025953 |
| final local-yield ETA <= 62 probe | 800 | 13 | 2 | n/a | 0 | 0 | 0 / 0 | 0.029134 |
| final local-yield ETA <= 210 probe | 800 | 16 | 8 | n/a | 3 | 6 | 3 / 6 | 0.026977 |
| default with probe de-dup | 800 | 17 | 7 | 2 | 1 | 5 | 4 / 5 | 0.027024 |

Conclusion: the bad signal was mostly metric duplication and a physically
unreachable-in-window requester, not a broad class of ETA-ready blockers. Hard
gating final-leg local yield by short ETA loses real completions, so the default
keeps final-leg local PIBT behavior intact. The optional
`LORR_HUGE_TASK_FRONTIER_FINAL_LOCAL_YIELD_ETA_TICKS` probe remains off by
default (`-1`) and should only be used for controlled experiments. The
de-duplicated conversion metrics are the safer default tool for isolating the
remaining true residuals.

## Huge Scheduler Completion Candidate Selection

The 900/1000/1200 tick traces showed that the remaining requester conversion
misses were mostly not ETA-ready blockers. Several requesters were simply
assigned tasks whose post-pickup leg was physically too long to convert inside
the short window:

| Requester / task | Event pattern | Finding |
| --- | --- | --- |
| `6060` / `93` | first event at `48`, final event at `1058` | The final leg is near its physical ETA plus observed delay; local PIBT cannot pull it into 1000 ticks. |
| `4987` / `79` | yield at `630`, final event at `845` | The 800 tick pending sample was physically far, then completed normally. |

That moved the next optimization target from local blocker mechanics to the
huge-instance scheduler lane. The previous huge bounded scheduler selected the
first `LORR_HUGE_ASSIGNMENT_BATCH_CAP` tasks by reveal time / task id, then
assigned each selected task to the nearest available agent by pickup distance.
It ignored the task's remaining delivery distance when deciding which free tasks
should enter the active batch.

Two negative probes were useful:

| Variant | Ticks | Finished | Planner mean | Finding |
| --- | ---: | ---: | ---: | --- |
| suffix-only sort within current bounded batch | 1000 | 8 | 1.313835 | Bad: short suffix alone can choose remote pickups and overload scheduling. |
| `nearest pickup + suffix` sort within current bounded batch | 1000 | 20 | 0.027465 | No gain: still limited by the task-id truncated candidate set. |

The effective change is now default-on for huge instances:

- Build spatial bins over currently free agents.
- Score all currently free tasks by approximate nearest free-agent pickup
  distance plus remaining task Manhattan distance.
- Keep the same bounded assignment budget and active task cap; only replace the
  task-id truncation step with completion-ETA candidate selection.
- Preserve the old behavior with
  `LORR_HUGE_COMPLETION_CANDIDATE_SELECTION_ENABLE=0` if a scenario regresses.

GPU 1 results on `iron-example_10000`:

| Variant | Ticks | Finished | Local yield actions | Yield probes | Requester ETA-due event <=50 | Planner mean |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| default before completion candidate selection | 1000 | 20 | 432 | 7 | 6 / 6 | 0.026275 |
| completion candidate selection probe | 1000 | 245 | 5850 | 101 | 81 / 95 | 0.032838 |
| completion candidate selection default | 1000 | 245 | 5850 | 101 | 81 / 95 | 0.033029 |
| default before completion candidate selection | 1200 | 21 | 432 | 7 | 6 / 6 | 0.025913 |
| completion candidate selection probe | 1200 | 258 | 6457 | 106 | 86 / 100 | 0.032224 |

Conclusion: the largest blocker was not insufficient local PIBT trigger area or
scheduler cap size. The active set was full of long-completion tasks because the
huge lane truncated by task id. Completion candidate selection makes requester
task events much denser without increasing the cap, and the local blocker
machinery then has many more task-frontier requesters worth protecting.

## Opened-Wait Guided Follow-Through

After completion candidate selection, the remaining local blocker symptom was no
longer "not enough requester candidates"; it was requester escape steps that
did not persist long enough to become a task event. Agent `6175` / task `6256`
was the useful trace sample. It reached the post-pickup delivery frontier, then
`choose_large_instance_greedy_step` returned `W` at a local minimum. A one-shot
opened-wait guided step pushed it out, but then `distance_to_next` temporarily
increased, the old opened-wait priority dropped, and the greedy step pulled it
back into the same stall.

The default local fix is a narrow follow-through lease:

- `LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_ESCAPE_ENABLE=1` by default.
- Per planner invocation budget defaults to `4`.
- At most `2` active opened-wait guided follow leases are live by default.
- A lease is bound to requester `task_id`, `idx_next_loc`, and target location,
  and expires after `90` ticks or if the requester changes task frontier.
- Guided follow uses the same target as the requester, so it does not widen the
  yield candidate surface or raise scheduler caps.

The first implementation used repeated pairwise Dijkstra calls and was too
expensive (`planner mean` around `0.188s` on the 1000 tick iron run). Guidance
now builds reverse adjacency once and caches reverse goal-distance fields
(`LORR_GUIDANCE_GOAL_DISTANCE_CACHE_LIMIT`, default `4`). That keeps the follow
logic close to the cost of the earlier broad guided-step probe while preserving
the narrower trigger.

The benchmark parser also now reads `[LORR_HUGE_BOUNDED_PLANNER]` as generic
`key=value` fields. This avoids dropping the opened-wait metrics whenever a new
stdout field is inserted between existing fields.

GPU 1 results on `iron-example_10000`:

| Variant | Ticks | Finished | Opened-wait selected | Guided actions | Follow actions | ETA-due event <=50 | Planner mean |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| completion candidate selection default | 1000 | 245 | n/a | 0 | 0 | 81 / 95 | 0.033029 |
| guided follow, cached default | 1000 | 246 | 10198 | 344 | 341 | 82 / 97 | 0.067483 |
| completion candidate selection probe | 1200 | 258 | n/a | 0 | 0 | 86 / 100 | 0.032224 |
| guided follow, cached default | 1200 | 260 | 14070 | 420 | 416 | 87 / 103 | 0.068683 |

Conclusion: this is a small but consistent local-mechanism gain: `+1` at 1000
ticks and `+2` at 1200 ticks without increasing scheduler caps or broadening the
yield candidate set. The opened-wait trigger rate is now observable in both
stdout and benchmark meta. The remaining gap is still conversion quality:
`reachable50_task_event_50` remains low, while delay-adjusted ETA slack explains
most longer conversions. Further work should inspect the few ETA-due pending or
expired requesters instead of expanding the local yield surface.

## Map-Aware Requester ETA

The first ETA-ready traces after guided follow-through exposed a metric problem:
`large_instance_min_eta_ticks` was using Manhattan distance multiplied by
`max_counter`. That created false "ETA-due" samples behind map walls. Agent
`7138` / task `3270` looked close by Manhattan distance, but the actual grid
path around the wall was about 398 cells. Agent `8743` / task `8108` later
showed the same shape near the final task frontier: Manhattan distance was 10,
while the map-aware route from its local-minimum cell was about 98 cells.

The ETA probe path now uses bounded map-aware A* for requester ETA checks, with
a cached lower-bound fallback when the expansion cap is reached. Broad hot-path
priority still uses Manhattan ETA so frontier sorting stays cheap. The default
knobs are:

- `LORR_HUGE_REQUESTER_EXACT_ETA_ENABLE=1`
- `LORR_HUGE_REQUESTER_EXACT_ETA_MAX_MANHATTAN=160`
- `LORR_HUGE_REQUESTER_EXACT_ETA_MAX_EXPANSIONS=50000`
- `LORR_HUGE_REQUESTER_EXACT_ETA_CACHE_LIMIT=200000`

GPU 1 results on `iron-example_10000`:

| Variant | Ticks | Finished | ETA-due event <=50 | ETA-due expired | Planner mean |
| --- | ---: | ---: | ---: | ---: | ---: |
| guided follow, cached default | 1000 | 246 | 82 / 97 | n/a | 0.067483 |
| exact ETA scoped | 1000 | 246 | 82 / 87 | 0 | 0.074502 |
| guided follow, cached default | 1200 | 260 | 87 / 103 | n/a | 0.068683 |
| exact ETA scoped | 1200 | 259 | 87 / 93 | 5 | 0.070572 |

Conclusion: exact ETA did not directly improve task count, but it made the
conversion metrics more honest by removing wall-induced false ETA-due samples.
Disabling exact ETA with the later dead-end patch kept the same 1200 task count
but worsened ETA-due expiry/pending metrics, so the default remains enabled.

## Dead-End Guided Final-Leg Next-Hop

The `8743` trace showed a real requester-side failure after ETA cleanup. The
requester was on its final task leg and selected by opened-wait priority, but
the greedy next step returned `W` in a wall-induced local minimum. The fix is a
narrow dead-end branch inside the existing opened-wait guidance path:

- Trigger only when the selected requester is on the final task leg.
- Require `deadend_info.next_location == candidate.goal_location`.
- Require the final-leg Manhattan distance to be at most
  `LORR_HUGE_TASK_FRONTIER_DEADEND_GUIDED_MAX_DISTANCE` (default `16`).
- Use a separate per-invocation budget
  `LORR_HUGE_TASK_FRONTIER_DEADEND_GUIDED_BUDGET` (default `2`).
- Bind the step to the requester's task frontier and existing follow-through
  lease; do not widen scheduler caps or broad yield candidates.

A local A* next-hop probe removed cost but did not improve task count. The
task-positive variant uses the same guidance distance as opened-wait follow.
That initially caused cache churn because the reverse goal-distance cache held
only four goals. The default
`LORR_GUIDANCE_GOAL_DISTANCE_CACHE_LIMIT` is now `16`; cache `8` kept the same
task count but had worse planner mean on the 1200 tick run.

GPU 1 results on `iron-example_10000`:

| Variant | Ticks | Finished | Dead-end actions | Guided actions | Follow actions | ETA-due event <=50 | Entry timeouts | Planner mean | Max RSS KB |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| guided follow, cached default | 1000 | 246 | n/a | 344 | 341 | 82 / 97 | 0 | 0.067483 | 1173092 |
| dead-end guided, cache16 default | 1000 | 247 | 84 | 459 | 373 | 82 / 87 | 0 | 0.106227 | 1307300 |
| guided follow, cached default | 1200 | 260 | n/a | 420 | 416 | 87 / 103 | 0 | 0.068683 | 1189860 |
| dead-end guided, cache16 default | 1200 | 261 | 118 | 573 | 453 | 88 / 94 | 0 | 0.097412 | 1324064 |
| dead-end guided, cache8 probe | 1200 | 261 | 118 | 573 | 453 | 88 / 94 | 0 | 0.127011 | 1244704 |
| dead-end guided, exact ETA off | 1200 | 261 | 118 | 572 | 452 | 87 / 105 | 0 | 0.103664 | 1322012 |

Conclusion: the current default gives a narrow `+1` at both 1000 and 1200 ticks
by making requester final-leg local minima produce real task events. The cost is
extra guidance cache memory and planner time, but there are no entry timeouts in
the GPU 1 runs. The next optimization target should be reducing guidance cache
cold-start cost or making dead-end guidance cache-aware, not increasing scheduler
caps or broadening yield candidates.
