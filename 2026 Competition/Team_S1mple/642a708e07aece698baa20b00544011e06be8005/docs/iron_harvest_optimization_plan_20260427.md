# Iron Harvest Optimization Plan 2026-04-27

## Current State

Official Main refresh on 2026-04-27 shows:

| Instance | Latest S1mple | S1mple history best | Public virtual best |
|---|---:|---:|---:|
| `iron` | 15337 | 15344 | 55930 |

The short-term restore gap is only 7 tasks, but the public virtual-best gap is
the largest remaining algorithm gap. Current local notes show that `iron` is not
a planner-only or scheduler-only problem: disabling either side loses hundreds
of tasks on the public `iron-example_10000 @2000` proxy. Iron must therefore be
treated as a combined scheduler/planner congestion-control problem.

## Evidence From Current Repository

- Component ablation showed planner-only and scheduler-only both regress hard;
  the useful behavior is in their interaction.
- Broad mechanism toggles such as exact ETA, corridor contract, active blocker
  yield, guided-follow caps, and escape-budget changes produced short-window
  signals that did not survive long-window validation.
- The retained local signal is narrow:
  - early forward-aligned relaxed carryover,
  - iron-only soft carryover ordering through timestep 2000,
  - completion pickup-density penalty `weight=2,end=2000,free_count=2`.
- The latest completion pickup-density line works only when the combined
  iron scheduler/planner route is actually enabled; scheduler-only probes that
  did not hit combined counters are not valid evidence.

## External Ideas To Use

- Congestion-aware task assignment: fixed regions around task endpoints and
  density-aware task scores, as in LoRR Expo 2025 congestion-based scheduler
  reports.
- Guidance graph / traffic-flow optimization: dynamic edge or region costs to
  avoid repeatedly routing agents through saturated corridors.
- EPIBT-style multi-action operations: small operation catalogs for local
  blocker release under rotation/action constraints.

The immediate implementation should not jump to a full LNS or neural policy.
Those are too expensive and hard to gate. Start with diagnostics and a scoped
task-score candidate.

## P0 Diagnostics

Add iron-only diagnostics around completion task candidate selection:

- region/bin agent occupancy,
- active task-frontier occupancy,
- free-agent supply near candidate pickups,
- candidate pickup/finish congestion,
- selection score adjustment totals.

Required properties:

- scoped to `iron_harvest`,
- default off,
- printable via benchmark stdout when enabled,
- mirrored into `RuntimeProfile` counters/values for post-run comparison,
- no behavior change when disabled.

Initial env:

```bash
LORR_IRON_HARVEST_HUGE_COMPLETION_IRON_CONGESTION_DIAGNOSTICS_ENABLE=1
LORR_IRON_HARVEST_HUGE_COMPLETION_IRON_CONGESTION_DIAGNOSTICS_INTERVAL=50
```

## P1 Iron-Only Congestion Task Score

Add a default-off score adjustment inside huge completion candidate selection:

```text
score += pickup_agent_weight * pickup_agent_congestion
score += pickup_task_weight  * pickup_active_task_congestion
score += finish_agent_weight * finish_agent_congestion
score -= free_agent_credit_weight * nearby_free_agent_supply
score -= escape_credit_weight * max(0, pickup_agent_congestion - finish_agent_congestion)
score = clamp(score / divisor, max_penalty)
```

Interpretation:

- penalize sending new work into already saturated pickup regions,
- penalize pickup regions that already have many active task frontiers,
- optionally penalize congested finish regions,
- prefer pickups with nearby free-agent supply,
- prefer tasks that move work out of a denser pickup region into a less dense
  finish region.

Initial env:

```bash
LORR_IRON_HARVEST_HUGE_COMPLETION_IRON_CONGESTION_TASK_SCORE_ENABLE=1
LORR_IRON_HARVEST_HUGE_COMPLETION_IRON_CONGESTION_PICKUP_AGENT_WEIGHT=1
LORR_IRON_HARVEST_HUGE_COMPLETION_IRON_CONGESTION_PICKUP_TASK_WEIGHT=2
LORR_IRON_HARVEST_HUGE_COMPLETION_IRON_CONGESTION_FINISH_AGENT_WEIGHT=0
LORR_IRON_HARVEST_HUGE_COMPLETION_IRON_CONGESTION_FREE_AGENT_CREDIT_WEIGHT=1
LORR_IRON_HARVEST_HUGE_COMPLETION_IRON_CONGESTION_ESCAPE_CREDIT_WEIGHT=0
LORR_IRON_HARVEST_HUGE_COMPLETION_IRON_CONGESTION_DIVISOR=16
LORR_IRON_HARVEST_HUGE_COMPLETION_IRON_CONGESTION_MAX_ADJUSTMENT=256
LORR_IRON_HARVEST_HUGE_COMPLETION_IRON_CONGESTION_END_TIMESTEP=2000
```

Gate:

- first screen: `iron-example_10000 @1000` on GPU0,
- then `@2000`,
- then `@5000`,
- repeat any positive 5000-tick result before promotion,
- official promotion still requires `iron >= 15345`.

## P2 Dynamic Guidance

If P1 shows a stable positive signal, move from static region task score to
dynamic guidance:

- update wait/blocked/edge-use penalties every 50-100 ticks,
- make penalties slow-changing to avoid oscillation,
- apply only to iron guided costs,
- keep all knobs scoped and default-off until long-window gate passes.

## P3 EPIBT-Lite

Only after P1/P2 diagnostics identify specific local blocker classes:

- opened-wait with repeated blocking,
- forward-aligned carryover blocked by a local turn,
- high pickup-density areas where completion is close.

Implementation should use a tiny operation catalog first:

- depth 3 or 4 only,
- one affected blocker chain,
- require non-worsening or forward-progress operation,
- shadow-check before commit.

This is higher risk than P1/P2 and should not be the first iron default change.

## 2026-04-27 Implementation Status

Implemented P0 diagnostics and P1 iron-only congestion task score in
`src/combined_track_scheduler.cpp`.

Scope and safety:

- active only for `iron_harvest` profile,
- default-off unless the iron-specific env gates are enabled,
- no behavior change for non-iron instances,
- no behavior change for iron unless `*_IRON_CONGESTION_*` gates are enabled,
- diagnostics can be enabled independently from task-score changes.

GPU0 smoke checks:

| Case | Window | Finished | Planner errors | Schedule errors | Entry timeouts |
| --- | ---: | ---: | ---: | ---: | ---: |
| combined baseline | 200 | 19 | 0 | 0 | 0 |
| P0 diagnostics + P1 task score | 200 | 19 | 0 | 0 | 0 |

Representative diagnostic output from the 200-tick P1 smoke:

```text
[LORR_IRON_CONGESTION_SCHEDULER] timestep=100 tasks=9490 kept=2 free_agents=9490 score_enabled=1 pickup_agent_sum=450689 pickup_task_sum=23035 finish_agent_sum=449171 free_agent_supply_sum=428059 adjustment_sum=-21571 max_agent_bin=13 max_task_bin=4 max_free_agent_bin=13 divisor=16 max_adjustment=256
[LORR_IRON_CONGESTION_SCHEDULER] timestep=150 tasks=9491 kept=3 free_agents=9491 score_enabled=1 pickup_agent_sum=451150 pickup_task_sum=23040 finish_agent_sum=449260 free_agent_supply_sum=428066 adjustment_sum=-21584 max_agent_bin=13 max_task_bin=4 max_free_agent_bin=13 divisor=16 max_adjustment=256
```

Initial interpretation:

- instrumentation is working and does not introduce early errors,
- 200-tick smoke ties the current combined baseline,
- the default P1 weights produce a net negative adjustment because
  free-agent and escape credits dominate the pickup congestion penalties,
- next gate should compare `@1000` against the current combined baseline before
  any default promotion.

Next tuning branch:

- run `@2000` with the tuned P1 weight line,
- if unstable, repeat `@1000` before changing code defaults again,
- if the tuned line loses at `@2000`, soften score magnitude with
  `DIVISOR=32`,
- only advance to `@5000` after matching or beating the local `@2000`
  baseline.

## 2026-04-27 1000-Tick Gate

All runs used GPU0 only with the combined iron scheduler/planner route enabled.

| Case | Weight line | Finished | Delta vs baseline | Errors |
| --- | --- | ---: | ---: | ---: |
| baseline | no P1 task score | 460 | 0 | 0 |
| P1 original | `free_credit=2,escape_credit=1,divisor=16` | 458 | -2 | 0 |
| P1 reduced free credit | `free_credit=1,escape_credit=1,divisor=16` | 458 | -2 | 0 |
| P1 tuned credit | `free_credit=1,escape_credit=0,divisor=16` | 461 | +1 | 0 |

Decision:

- keep P1 globally default-off,
- update the P1 default weight line to the tuned `free_credit=1,
  escape_credit=0` configuration,
- do not test `DIVISOR=32` yet because the tuned line crossed the 1000-tick
  gate and no repeat-run volatility has been observed in this batch,
- next hard gate is `iron-example_10000 @2000` against the current combined
  baseline.

Diagnostics:

- the original P1 line had a strongly negative adjustment sum near timestep
  900 (`adjustment_sum=-21863`), confirming that credit terms dominated,
- `free_credit=1,escape_credit=1` remained slightly negative near timestep 900
  (`adjustment_sum=-593`) and did not recover score,
- `free_credit=1,escape_credit=0` moved the adjustment sum slightly positive
  near timestep 900 (`adjustment_sum=517`) and produced the current best local
  1000-tick result.

## 2026-04-27 5000-Tick Gate

Command scope:

- all runs used GPU0 only,
- combined iron scheduler/planner route enabled,
- P1 tuned line used `free_credit=1,escape_credit=0,divisor=16`,
- task score was active only before timestep 2000 by default
  (`end_timestep=2000`).

Full-run result:

| Case | Finished | Delta | Planner errors | Schedule errors | Entry timeouts |
| --- | ---: | ---: | ---: | ---: | ---: |
| baseline | 1733 | 0 | 0 | 0 | 0 |
| P1 tuned full @5000 | 1738 | +5 | 0 | 0 | 0 |

Full-run checkpoint counts from output events:

| Tick | Baseline | P1 tuned | Delta |
| ---: | ---: | ---: | ---: |
| 500 | 152 | 151 | -1 |
| 1000 | 459 | 461 | +2 |
| 1500 | 620 | 620 | 0 |
| 2000 | 823 | 826 | +3 |
| 2500 | 974 | 977 | +3 |
| 3000 | 1134 | 1138 | +4 |
| 3500 | 1302 | 1305 | +3 |
| 4000 | 1454 | 1449 | -5 |
| 4500 | 1586 | 1591 | +5 |
| 5000 | 1733 | 1738 | +5 |

Early-stop observations:

- separate checkpoint probes were `+1 @500`, `+3 @1000`, `-2 @1500`,
  `-3 @2000`, `+1 @2500`, `+4 @3000`;
- the temporary mid-window losses were small and recovered by 2500/3000, so
  the run was continued to full 5000;
- the full 5000 run confirms a small positive long-window signal despite a
  local dip around 4000.

Decision:

- P1 tuned task score is too small to justify promotion; treat `+5 @5000` as
  noise-level and keep it as diagnostics/opt-in only,
- do not spend more tuning cycles on this P1 line unless later evidence shows
  a much larger effect,
- move optimization effort to other mechanisms with a larger expected impact.

## 2026-04-27 Next Non-P1 Branches

Priority order after rejecting P1 tuned as too small:

1. Extend or reshape the existing pickup-density window. This is already part
   of the retained iron line, so test whether keeping it past timestep 2000
   helps the mid/late congestion phase.
2. Revisit planner carryover windows. The retained carryover signal is narrow;
   test small window shifts rather than adding a new handoff mechanism.
3. Add diagnostics before any EPIBT-lite implementation. EPIBT-style local
   operations are higher risk and should only target a blocker class visible in
   iron traces.

## 2026-04-27 Non-P1 Branch Results

### Pickup-density window extension

Experiment:

- interface: current baseline iron line plus
  `LORR_HUGE_COMPLETION_PICKUP_DENSITY_END_TIMESTEP=5000`;
- instance: `iron-example_10000.json @3000`;
- result: baseline `1134`, candidate `1136`, delta `+2`.

Decision:

- reject as noise-level;
- do not change the default pickup-density end timestep;
- continue with other mechanisms instead of tuning this branch further.

### Relaxed final-leg carryover soft-bias window

Experiment:

- interface: current baseline iron line plus
  `LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_FINAL_LEG_CARRYOVER_HEADING_SOFT_BIAS_UNTIL_TIMESTEP=3000`;
- instance: `iron-example_10000.json @3000`;
- result: baseline `1134`, candidate `1131`, delta `-3`.

Decision:

- reject;
- do not extend the soft-bias window beyond the current default;
- next try narrower carryover controls before adding a new repair mechanism.

### Relaxed final-leg carryover target-heading window

Experiment:

- interface: current baseline iron line plus
  `LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_FINAL_LEG_CARRYOVER_TARGET_HEADING_MODE_UNTIL_TIMESTEP=2000`;
- instance: `iron-example_10000.json @3000`;
- result: baseline `1134`, candidate `1133`, delta `-1`.

Decision:

- reject as noise-level negative;
- downgrade carryover-window tuning; the next branch should target a broader
  combined planner/scheduler control point.

### Bounded huge-planner window

Rationale:

- current source default uses `LORR_HUGE_BOUNDED_PLANNER_MAX_TIMESTEP=50` for
  `iron_harvest`;
- older iron containment notes discuss larger bounded windows, so this branch
  tests whether the current public-line bottleneck is over-short bounded
  planner coverage rather than local carryover ordering.

Experiment:

- interface: current baseline iron line plus
  `LORR_HUGE_BOUNDED_PLANNER_MAX_TIMESTEP=100`;
- instance: `iron-example_10000.json @3000`;
- result: baseline `1134`, candidate `1134`, delta `0`.

Observation:

- the wider window increased bounded-planner activity and local-yield counters,
  but did not increase completed tasks.

Decision:

- do not promote `100`;
- test one wider checkpoint before closing the bounded-window branch.

Experiment:

- interface: current baseline iron line plus
  `LORR_HUGE_BOUNDED_PLANNER_MAX_TIMESTEP=200`;
- instance: `iron-example_10000.json @3000`;
- result: baseline `1134`, candidate `1132`, delta `-2`.

Decision:

- reject;
- stop widening the bounded-planner window for now. The wider windows create
  much more local planner activity, but they do not convert that activity into
  task completions.

### Guided completion rejection

Rationale:

- full guided completion refinement was previously rejected because it directly
  rewrote the prefix ranking and caused severe instability;
- the existing guided-reject path is narrower: keep the current selector order,
  then demote only candidates whose guided pickup lower bound is much worse
  than their Manhattan pickup cost.

Experiment:

- interface: current baseline iron line plus
  `LORR_HUGE_COMPLETION_GUIDED_REJECT_ENABLE=1`;
- instance: `iron-example_10000.json @1000`;
- result: baseline about `459`, candidate `156`, with `291` entry timeouts.

Observation:

- the path found nonzero suspect candidates (`guidedRejectCount=99`), but the
  guided probe cost was too high (`guidedRelaxFallbackKernelLaunches=99304`);
- the failure is therefore primarily admission/cost-control, not proof that
  guided disagreement is useless.

Decision:

- reject the default guided-reject setting;
- allow only one heavily throttled probe before closing this branch.

Experiment:

- interface: current baseline iron line plus
  `LORR_HUGE_COMPLETION_GUIDED_REJECT_ENABLE=1`,
  `LORR_HUGE_COMPLETION_GUIDED_PROBE_MAX_AGENTS=16`,
  `LORR_HUGE_COMPLETION_GUIDED_PROBE_RADIUS_BINS=0`,
  `LORR_HUGE_COMPLETION_GUIDED_REJECT_ABS_DELTA=128`, and
  `LORR_HUGE_COMPLETION_GUIDED_REJECT_RATIO_PCT=250`;
- instance: `iron-example_10000.json @1000`;
- result: baseline about `459`, candidate `152`, with `298` entry timeouts.

Decision:

- reject;
- close the guided completion-cost branch for the current iron line. The path
  still creates too much guided fallback work even under strict probe-agent
  throttling.

## 2026-04-27 Branch Triage After Non-P1 Tests

Rejected or downgraded branches:

- P1 iron congestion task score: `+5 @5000`, too small to promote;
- pickup-density window extension: `+2 @3000`, too small to promote;
- carryover soft-bias / target-heading windows: `-3` and `-1 @3000`;
- bounded huge-planner window: `0 @3000` for `100`, `-2 @3000` for `200`;
- guided completion rejection: severe timeout regression at `@1000`.

Next optimization direction:

1. Do not stack more scalar/window tweaks on the current line.
2. Add a cheap scheduler-side diagnostic for accepted completion candidates:
   pickup bin, finish bin, selected rank, Manhattan pickup cost, remaining cost,
   and whether the same pickup bin is repeatedly selected.
3. Use that diagnostic to design a bounded, CPU-cheap structural filter:
   repeated-pickup suppression or finish-side diversity only when a bin is
   over-selected across consecutive scheduler invocations.
4. Keep P1 diagnostics available but default-off; do not promote any branch
   unless it clears the per-checkpoint best known gate by a non-noise margin.

## 2026-04-27 P0 Structural Diagnostics and P1/P2 Filters

Implementation:

- added iron-only completion-structure diagnostics in
  `src/combined_track_scheduler.cpp`;
- diagnostics track selected completion-candidate pickup bins, finish bins,
  selected-rank average, average selected pickup/remaining costs, hottest
  selected bin counts, and consecutive hotspot streaks;
- added default-off structural filters:
  - `LORR_HUGE_COMPLETION_STRUCTURAL_FILTER_ENABLE`;
  - `LORR_HUGE_COMPLETION_STRUCTURAL_PICKUP_FILTER_ENABLE`;
  - `LORR_HUGE_COMPLETION_STRUCTURAL_FINISH_FILTER_ENABLE`;
  - `LORR_HUGE_COMPLETION_STRUCTURAL_FILTER_STREAK_THRESHOLD`;
  - `LORR_HUGE_COMPLETION_STRUCTURAL_HOT_MIN_SELECTED`;
  - `LORR_HUGE_COMPLETION_STRUCTURAL_HOT_MIN_PCT`;
  - `LORR_HUGE_COMPLETION_STRUCTURAL_PICKUP_PENALTY_WEIGHT`;
  - `LORR_HUGE_COMPLETION_STRUCTURAL_FINISH_PENALTY_WEIGHT`;
  - `LORR_HUGE_COMPLETION_STRUCTURAL_MAX_PENALTY`.

Design:

- P0 diagnostics are observation-only and can be enabled with
  `LORR_HUGE_COMPLETION_STRUCTURAL_DIAGNOSTICS_ENABLE=1`;
- P1/P2 filters only use previously observed real hotspots. A pickup or finish
  bin must first satisfy the selected-count threshold across consecutive
  scheduler invocations before the next invocation receives a penalty;
- this avoids the previous failure mode where scalar/window tweaks applied to
  every candidate regardless of whether a local structural bottleneck existed.

Validation on `iron-example_10000.json`:

| Variant | Ticks | Tasks | Notes |
|---|---:|---:|---|
| P0 structural diagnostics | 1000 | 460 | no timeout; selected bins were dispersed |
| P0 structural diagnostics | 3000 | 1129 | no timeout; still no selected-bin hotspot |
| P1/P2 default-threshold filters + diagnostics | 1000 | 458 | no penalties fired |

Observed structural signal:

- after timestep 0, sampled selected pickup/finish hot counts were consistently
  `1`;
- `pickup_streak=0` and `finish_streak=0` throughout the sampled `@1000` and
  `@3000` runs;
- default-threshold filter smoke confirmed
  `pickup_penalty_candidates=0` and `finish_penalty_candidates=0`.

Decision:

- keep P0/P1/P2 interfaces default-off;
- do not promote structural pickup/finish filtering on the public iron example,
  because the real selected-candidate stream does not show repeated hotspot
  bins;
- this result redirects the next iron optimization away from selected-bin
  diversity and toward either assignment-time bottlenecks or planner-side
  blocked-forward/local repair diagnostics.

## 2026-04-27 Assignment-Time and Planner-Side Diagnosis

Implementation:

- added default-off iron assignment diagnostics in
  `src/combined_track_scheduler.cpp`;
- generic refined/fallback assignment path now has a diagnostic collector for
  selected edge lower bound, score, regret, task exclusivity, popularity, and
  residual unmatched agents/tasks;
- huge iron assignment fast path now emits
  `[LORR_IRON_HUGE_ASSIGNMENT_DIAGNOSTIC]` when
  `LORR_HUGE_ASSIGNMENT_DIAGNOSTICS_ENABLE=1`;
- huge-path diagnostics track selected tasks, assigned tasks, nearest-agent
  cost, second-best gap, far assignment counts, target/agent bin hotness, and
  full-scan volume.

Validation on `iron-example_10000.json`:

| Variant | Ticks | Tasks | Key Signal |
|---|---:|---:|---|
| assignment diag | 1000 | 460 | generic refined path unused by iron huge fast path |
| huge assignment diag | 1000 | 460 | selected tasks assigned 100%; avg nearest cost 5-11; max 25 |
| planner trace + yield trace | 1000 | 460 | bounded planner active only through timestep 50 |

Observed assignment signal:

- sampled huge-assignment batches all had `assigned == tasks_considered`;
- `unassigned_selected_tasks=0` throughout sampled batches;
- nearest-agent distances were small: sampled `avg_best_cost` ranged from `5`
  to `11`, sampled `best_cost_max` was at most `25`;
- spatial target and agent bins were dispersed: sampled `target_hot_count=1`
  and `agent_hot_count=1`;
- assignment-time bottleneck is therefore not the current primary iron loss.

Observed planner-side signal:

- bounded planner produced only seven bounded plans at timesteps `0`, `0`,
  `10`, `20`, `30`, `40`, and `50`;
- every bounded plan passed quality gating: `quality_rejected=0`;
- total bounded blocked-forward was tiny: `hugeBoundedPlannerBlockedForward=4`
  and sampled plan traces had `total_blocked_forward` only `0`, `1`, or `3`;
- local yield was active but small: `hugeBoundedPlannerYieldChainSuccesses=19`
  versus `hugeBoundedPlannerYieldChainFailures=4`;
- after timestep 50 the iron profile hit the configured bounded window cap:
  `hugeBoundedPlannerWindowExpired=93` and
  `hugeBoundedPlannerWindowDefaultFallbacks=93`.

Decision:

- do not pursue assignment-time filters or selected-bin diversity for the next
  iron branch;
- do not tune blocked-forward rejection thresholds first, because observed
  blocked-forward is too small and bounded quality was not rejected;
- next P1 should target the planner window boundary: test iron-only extension
  of `LORR_HUGE_BOUNDED_PLANNER_MAX_TIMESTEP` with hard gates at `@1000`,
  `@3000`, and `@5000`;
- if simple extension remains flat or negative, inspect why bounded planner
  actionful ratio declines from the early cycle rather than adding broader
  local repair.

## 2026-04-27 P1 Bounded Planner Window Hard Gate

Experiment:

- fixed all other scheduler/planner settings;
- used GPU0 only;
- tested only `LORR_HUGE_BOUNDED_PLANNER_MAX_TIMESTEP`;
- hard gate baseline was current iron `@1000 = 460`;
- no candidate may advance to `@3000` unless it beats the `@1000` gate.

Results on `iron-example_10000.json`:

| Variant | Ticks | Tasks | Bounded Invocations | Window Expired | Notes |
|---|---:|---:|---:|---:|---|
| current/default max 50 | 1000 | 460 | 7 | 93 | retained gate |
| max 60 | 1000 | 456 | 8 | 92 | failed gate |
| max 75 | 1000 | 458 | 9 | 91 | failed gate |
| max 100 | 1000 | 453 | 12 | 88 | failed gate |

Observed signal:

- extending the bounded window increases bounded planner activity and yield
  counters, but this does not translate into more completed tasks;
- `max 100` had much larger bounded activity
  (`hugeBoundedPlannerActionful=20639`,
  `hugeBoundedPlannerYieldChainSuccesses=94`) but still dropped to `453`;
- the failure is therefore not just that bounded planner stops too early.
  The extra bounded cycles appear to perturb early task completion ordering or
  consume useful default-planner behavior.

Decision:

- do not promote any `LORR_HUGE_BOUNDED_PLANNER_MAX_TIMESTEP` extension;
- do not run `@3000` or `@5000` for this single-variable branch;
- next branch should inspect bounded-cycle task conversion quality: compare the
  agents/tasks touched by the additional cycles (`60-100`) against task events,
  and only keep bounded continuation when it has local evidence of near-term
  completion instead of applying a global time window.

## 2026-04-27 P1 Conditional Bounded Window Extension

Implementation:

- added a default-off iron-only conditional extension interface in
  `src/combined_track_planner.cpp`;
- the original iron bounded window cap remains unchanged at timestep `50`;
- after the cap expires, bounded planner is attempted only when all of the
  following are true:
  - `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_ENABLE=1`;
  - current timestep is at or below
    `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_MAX_TIMESTEP`;
  - at least
    `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_MIN_FINAL_CLOSE_AGENTS`
    agents are on a final task leg and within
    `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_DISTANCE` cells of the next
    task location;
- the branch records profile counters for attempts, accepted use, rejected
  attempts, final-close agents, opened-wait agents, and best observed distance.

Results on `iron-example_10000.json`:

| Variant | Ticks | Tasks | Bounded Invocations | Window Default Fallbacks | Notes |
|---|---:|---:|---:|---:|---|
| current/default | 1000 | 460 | 7 | 93 | retained gate |
| conditional max100 final8 min1 | 1000 | 455 | 12 | 88 | failed gate |
| conditional max100 final1 min1 | 1000 | 454 | 11 | 89 | failed gate |
| conditional max60 final1 min1 | 1000 | 457 | 8 | 92 | failed gate |

Observed signal:

- narrowing the condition from final distance `8` to `1` reduced extra bounded
  attempts but did not recover the baseline;
- the narrowest tested branch (`max60 final1`) still lost `3` tasks against the
  gate;
- extra bounded cycles consistently increase bounded activity/yield counters
  without improving task completion.

Decision:

- keep the conditional extension implementation default-off for future
  diagnostics only;
- do not promote any bounded-window continuation branch without a stronger
  per-agent task-event admission rule;
- next iron optimization should stop extending bounded planner after timestep
  `50` and instead inspect scheduler/planner handoff ordering around completed
  tasks: the evidence suggests the bounded planner can create more local motion
  while delaying the exact agents that would finish tasks under the default
  fallback.

## 2026-04-27 Opened-Wait Final-Leg Distance Probe

Task-event comparison between the retained baseline and the best conditional
bounded-window probe showed the bounded branch lost `5` baseline-only tasks and
gained only `2` replacement tasks by `@1000`. All lost baseline-only tasks had
already reached their first task location in the candidate run
(`idx_next_loc=1` of `2`) but did not complete the final leg before the window
ended. This shifts the next target away from widening the early bounded window
and toward preserving final-leg progress for already-opened tasks.

Validated interface:

- combined iron scheduler/planner route enabled;
- GPU0 only;
- single change:
  `LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_PRIORITY_MAX_DISTANCE=128`.

Invalid probe note:

- an earlier opened-wait sweep without
  `LORR_COMBINED_PLANNER_ENABLE=1`,
  `LORR_COMBINED_SCHEDULER_ENABLE=1`, and the iron experimental gates fell
  back to the wrong interface and is not used for decisions.

Results on `iron-example_10000.json`:

| Variant | Ticks | Tasks | Delta | Entry timeouts | Planner mean |
|---|---:|---:|---:|---:|---:|
| baseline | 1000 | 461 | 0 | 0 | 0.676158 |
| opened-wait distance 128 | 1000 | 461 | 0 | 0 | 0.660900 |
| threshold 15 | 1000 | 460 | -1 | 0 | 0.671344 |
| stronger priority | 1000 | 461 | 0 | 0 | 0.665436 |
| baseline | 3000 | 1128 | 0 | 0 | 0.685983 |
| opened-wait distance 128 | 3000 | 1134 | +6 | 0 | 0.687724 |
| baseline | 5000 | 1728 | 0 | 0 | 0.699006 |
| opened-wait distance 128 | 5000 | 1739 | +11 | 0 | 0.699089 |

Decision:

- do not promote `opened-wait priority max distance = 128` yet;
- reject threshold `15` and stronger base/per-tick priority because they did
  not beat the `@1000` gate;
- keep the source default at `64` until the `128` branch reproduces the
  `@1000` gate after rebuild.

Post-build reproduction check:

| Variant | Ticks | Tasks | Delta vs explicit 64 | Entry timeouts | Planner mean |
|---|---:|---:|---:|---:|---:|
| explicit distance 64 | 1000 | 461 | 0 | 0 | 0.659866 |
| source default 128 | 1000 | 459 | -2 | 0 | 0.658245 |
| source default 128 repeat | 1000 | 458 | -3 | 0 | 0.658601 |
| explicit distance 128 | 1000 | 459 | -2 | 0 | 0.656876 |

Interpretation:

- the earlier `@3000`/`@5000` signal is real enough to keep as a candidate, but
  not stable enough to become the submitted default;
- the next opened-wait branch must add a late-window or final-leg-only
  condition around the larger distance instead of globally widening it.

## 2026-04-27 Late-Only Opened-Wait Distance Branch

Implementation:

- added a default-off iron-only gate in
  `src/combined_track_planner_huge_instance_route.cpp`;
- default behavior remains unchanged at opened-wait max distance `64`;
- when `LORR_IRON_OPENED_WAIT_LATE_DISTANCE_ENABLE=1`, iron can use a wider
  opened-wait distance only after
  `LORR_IRON_OPENED_WAIT_LATE_DISTANCE_START_TIMESTEP` (default `1000`);
- the wider value is controlled by
  `LORR_IRON_OPENED_WAIT_LATE_DISTANCE_MAX_DISTANCE` (default `128`).

Gate:

- first verify `@1000` does not lose versus explicit distance `64`;
- only then run `@3000`;
- only enter `@5000` if `@3000` is non-negative.

Results:

| Variant | Ticks | Tasks | Delta | Entry timeouts | Planner mean |
|---|---:|---:|---:|---:|---:|
| explicit distance 64 | 1000 | 460 | 0 | 0 | 0.660151 |
| late-only distance 128 from 1000 | 1000 | 459 | -1 | 0 | 0.661124 |
| explicit distance 64 | 3000 | 1127 | 0 | 0 | 0.689210 |
| late-only distance 128 from 1000 | 3000 | 1135 | +8 | 0 | 0.711303 |
| explicit distance 64 | 5000 | 1738 | 0 | 0 | 0.729225 |
| late-only distance 128 from 1000 | 5000 | 1736 | -2 | 0 | 0.719285 |

Decision:

- keep the late-only implementation default-off;
- do not promote it because it failed the final `@5000` gate;
- the `@3000` gain suggests the control point is still relevant, but the
  wider distance needs a stricter state predicate than timestep alone;
- next candidate should target agents already on final leg with a measured
  wait age and avoid changing the noncritical-yield evidence test globally.

## 2026-04-27 Final-Leg Opened-Wait Distance Predicate

Implementation:

- added a default-off iron-only candidate predicate for opened-wait distance;
- the new switch is
  `LORR_IRON_OPENED_WAIT_LATE_FINAL_LEG_DISTANCE_ENABLE`;
- it only widens the opened-wait max distance for final-leg candidates whose
  observed wait age is at least
  `LORR_IRON_OPENED_WAIT_LATE_FINAL_LEG_DISTANCE_MIN_WAIT_AGE`;
- the widened value is controlled by
  `LORR_IRON_OPENED_WAIT_LATE_FINAL_LEG_DISTANCE_MAX_DISTANCE`;
- a profile counter records actual trigger volume:
  `combined.planner.huge_instance_bounded_opened_frontier_wait_late_final_leg_extended_agents`.

Results on `iron-example_10000.json`, GPU0:

| Variant | Ticks | Tasks | Entry timeouts | Planner mean | Extended agents |
|---|---:|---:|---:|---:|---:|
| current baseline | 3000 | 1142 | 0 | 0.719935 | n/a |
| late final-leg distance, start 1000, age 10 | 1000 | 462 | 0 | 0.692642 | 0 |
| late final-leg distance, start 1000, age 10 | 3000 | 1133 | 0 | 0.688638 | 0 |
| early final-leg distance, start 0, age 30 | 1000 | 461 | 0 | 0.672640 | 0 |
| early final-leg distance, start 0, age 0 | 1000 | 463 | 0 | 0.672876 | 0 |

Decision:

- do not promote this branch;
- do not advance it to `@5000`;
- the branch did not actually fire in any tested shape, so score differences
  are not attributable to the new algorithm;
- the earlier `start=1000` design was also conceptually mis-scoped because
  iron's bounded planner expires after timestep `50`, so opened-wait distance
  changes inside the bounded planner cannot affect late fallback behavior.

Next direction:

- stop tuning opened-wait max distance unless a future diagnostic first shows
  nonzero final-leg candidates beyond the current distance `64`;
- move the next iron attempt to a real trigger surface:
  post-window `DefaultPlanner` fallback behavior, or scheduler-side selection
  and assignment churn after the bounded planner window expires.

## 2026-04-27 Pickup-Density End-Timestep Recheck

Reason:

- the opened-wait distance branch did not hit a real trigger surface;
- the retained pickup-density selector penalty is scheduler-side and remains
  active long after the bounded planner expires;
- tested whether extending the current iron default end timestep from `2000`
  could recover later `@3000` throughput.

Results on `iron-example_10000.json`, GPU0:

| Variant | Ticks | Tasks | Delta vs current 1142 | Entry timeouts | Planner mean |
|---|---:|---:|---:|---:|---:|
| current baseline | 3000 | 1142 | 0 | 0 | 0.719935 |
| pickup-density end 2500 | 3000 | 1135 | -7 | 0 | 0.714640 |
| pickup-density end 2200 | 3000 | 1134 | -8 | 0 | 0.706339 |

Decision:

- keep the current default end timestep at `2000`;
- do not test `@5000` for extended density windows;
- extending the density penalty lowers planner time slightly but hurts task
  count, so late scheduler selection likely needs a different signal than
  simply keeping the same pickup-density penalty alive longer.

Next direction:

- keep `weight=2,end=2000,free_count=2` as the protected iron scheduler line;
- focus the next scheduler-side experiment on late-phase task selection after
  density penalty expires, such as a weak post-2000 age/diversity tie-breaker
  or a diagnostic comparing selected-task finish/pickup bins before and after
  task completions.

## 2026-04-27 Late Age-Credit Tie-Breaker

Implementation:

- added a default-off iron-only completion selector credit:
  `LORR_HUGE_COMPLETION_LATE_AGE_CREDIT_ENABLE`;
- it is scoped by:
  `LORR_HUGE_COMPLETION_LATE_AGE_CREDIT_START_TIMESTEP`,
  `LORR_HUGE_COMPLETION_LATE_AGE_CREDIT_END_TIMESTEP`,
  `LORR_HUGE_COMPLETION_LATE_AGE_CREDIT_DIVISOR`, and
  `LORR_HUGE_COMPLETION_LATE_AGE_CREDIT_MAX`;
- default behavior is unchanged because the switch defaults to off;
- profile counters record trigger volume and total credit:
  `combined.scheduler.iron_completion_late_age_credit_*`.

Results on `iron-example_10000.json`, GPU0:

| Variant | Ticks | Tasks | Delta vs current 1142 | Entry timeouts | Planner mean |
|---|---:|---:|---:|---:|---:|
| current baseline | 3000 | 1142 | 0 | 0 | 0.719935 |
| late age credit, start 2000, divisor 24, max 64 | 3000 | 1130 | -12 | 0 | 0.708065 |
| late age credit, start 2000, divisor 64, max 32 | 3000 | 1126 | -16 | 0 | 0.691281 |

Observed signal:

- the stronger credit affected a large candidate surface:
  `881992` credited candidates and `54915139` total credit in the `@3000`
  profile;
- weakening the credit reduced planner time but made task count even worse;
- old-task priority is therefore not a useful post-2000 recovery signal under
  the current completion selector.

Decision:

- keep late age credit default-off;
- do not run `@5000`;
- do not continue scalar age-credit sweeps for iron.

Next direction:

- add a diagnostic that compares late selected-task pickup/finish bin
  concentration and selected-rank drift around task completions;
- only after that diagnostic identifies a specific post-2000 hotspot should
  we add a targeted diversity or penalty rule.

## 2026-04-27 Late Selection Diagnostic and Active-Task Cap Promotion

Implementation:

- added a default-off iron-only late selection diagnostic:
  `LORR_HUGE_COMPLETION_LATE_SELECTION_DIAGNOSTICS_ENABLE`;
- it is scoped by:
  `LORR_HUGE_COMPLETION_LATE_SELECTION_DIAGNOSTICS_START_TIMESTEP`,
  `LORR_HUGE_COMPLETION_LATE_SELECTION_DIAGNOSTICS_END_TIMESTEP`, and
  `LORR_HUGE_COMPLETION_LATE_SELECTION_DIAGNOSTICS_INTERVAL`;
- the diagnostic prints `[LORR_IRON_COMPLETION_LATE_SELECTION]` rows with
  selected/candidate pickup and finish bin concentration, selected rank,
  pickup/remaining cost, and age statistics;
- promoted iron-only huge scheduler active-task cap from a fixed `512` default
  to a staged short-horizon default: `704` before timestep `750`, then
  `2048`;
  non-iron huge profiles still default to `512`, and
  `LORR_HUGE_ACTIVE_TASK_CAP` / scene-scoped `ACTIVE_TASK_CAP` still override.
  The staged defaults can be tuned with
  `LORR_HUGE_ACTIVE_TASK_CAP_EARLY`,
  `LORR_HUGE_ACTIVE_TASK_CAP_STAGED_LATE`, and
  `LORR_HUGE_ACTIVE_TASK_CAP_SWITCH_TIMESTEP`.
  For exposed long horizons (`simulation_time_limit >= 4000`), iron uses the
  long-horizon cap from timestep 0, tuned with
  `LORR_HUGE_ACTIVE_TASK_CAP_LATE`. Very long horizons
  (`simulation_time_limit >= 5000`) are separated and tuned with
  `LORR_HUGE_ACTIVE_TASK_CAP_VERY_LONG`; the current protected default keeps
  `2048` until timestep `4000`, then raises the cap to `2176`, tunable with
  `LORR_HUGE_ACTIVE_TASK_CAP_VERY_LONG_TAIL_START_TIMESTEP` and
  `LORR_HUGE_ACTIVE_TASK_CAP_VERY_LONG_TAIL`.

Diagnostic result:

- late selected tasks were not concentrated: every sampled post-2000 row had
  `selected_pickup_max_count=1` and `selected_finish_max_count=1`;
- candidate hotspots were mild (`candidate_*_max_count` around `13-16` among
  roughly `9490` tasks);
- the true bottleneck was low late assignment budget: sampled `kept` was only
  `1-8`, while active assignments were effectively pinned near the old cap.

Results on `iron-example_10000.json`, GPU0:

| Variant | Ticks | Tasks | Delta vs current baseline | Entry timeouts | Planner mean |
|---|---:|---:|---:|---:|---:|
| current baseline | 3000 | 1142 | 0 | 0 | 0.719935 |
| late selection diagnostic only | 3000 | 1132 | n/a | 0 | 0.706670 |
| active-task cap 640, env override | 3000 | 1299 | +157 | 0 | 0.704648 |
| active-task cap 640, env override | 5000 | 1996 | +251 vs `1745` retained local gate | 0 | 0.710125 |
| active-task cap 640, source default | 1000 | 517 | +55 vs recent `462` gate | 0 | 0.678254 |
| active-task cap 640, source default | 3000 | 1304 | +162 | 0 | 0.715666 |
| active-task cap 640, source default repeat | 5000 | 1994 | +249 vs `1745` retained local gate | 0 | 0.715100 |
| active-task cap 704, env override | 3000 | 1387 | +245 | 0 | 0.707243 |
| active-task cap 768, env override | 3000 | 1468 | +326 | 0 | 0.711343 |
| active-task cap 832, env override | 3000 | 1544 | +402 | 0 | 0.712283 |
| active-task cap 896, env override | 3000 | 1626 | +484 | 0 | 0.723592 |
| active-task cap 1024, env override | 3000 | 1758 | +616 | 0 | 0.710345 |
| active-task cap 1280, env override | 3000 | 1936 | +794 | 0 | 0.719901 |
| active-task cap 1536, env override | 3000 | 2120 | +978 | 0 | 0.717799 |
| active-task cap 2048, env override | 3000 | 2479 | +1337 | 0 | 0.718765 |
| active-task cap 2048, env override | 5000 | 3772 | +1778 vs 640 source default repeat | 0 | 0.723381 |
| active-task cap 2048, source default | 1000 | 499 | -18 vs 640 source default | 0 | 0.698371 |
| active-task cap 640->2048, source default | 1000 | 515 | -2 vs 640 source default | 0 | 0.674598 |
| active-task cap 640->2048, source default | 3000 | 1826 | +522 | 0 | 0.732690 |
| active-task cap 704, env override | 1000 | 536 | +19 vs 640 source default | 0 | 0.681993 |
| active-task cap 704->2048, source default | 3000 | 1900 | +596 | 0 | 0.716036 |
| active-task cap 704->2048, source default | 5000 | 3486 | +1492 vs 640 source default repeat | 0 | 0.726005 |
| active-task cap 704->2048 @ switch500 | 1000 | 542 | +25 vs 640 source default | 0 | 0.700896 |
| active-task cap 704->2048 @ switch500 | 3000 | 2351 | +1047 | 0 | 0.719321 |
| active-task cap 704->2048 @ switch500 | 5000 | 2956 | -530 vs switch1000 source default | 0 | 0.735999 |
| active-task cap 704->2048 @ switch750 | 1000 | 539 | +22 vs 640 source default | 0 | 0.679107 |
| active-task cap 704->2048 @ switch750 | 3000 | 2203 | +899 | 0 | 0.723130 |
| active-task cap 704->2048 @ switch750 | 5000 | 3038 | -448 vs switch1000 source default | 0 | 0.725881 |
| active-task cap 704->1536 @ switch1000 | 3000 | 1892 | -8 vs switch1000 source default | 0 | 0.718871 |
| simulation-time split: short staged, 5000+ full 2048 | 1000 | 535 | -1 vs 704 cap / +36 vs full 2048 | 0 | 0.675782 |
| simulation-time split: short staged, 5000+ full 2048 | 5000 | 3720 | +234 vs switch1000 source default | 0 | 0.724914 |
| horizon split threshold 5000, source default | 4000 | 2874 | baseline for 4000-tick threshold test | 0 | 0.729758 |
| horizon split threshold 4000, env override | 4000 | 3200 | +326 vs threshold 5000 | 0 | 0.728047 |
| horizon split threshold 4000, source default | 4000 | 3202 | +328 vs threshold 5000 | 0 | 0.722465 |
| long-horizon late cap 1792 | 4000 | 3083 | -119 vs protected 2048 late cap | 0 | 0.724167 |
| long-horizon late cap 2304 | 4000 | 3280 | +78 vs protected 2048 late cap | 0 | 0.726309 |
| long-horizon late cap 2304 | 5000 | 3809 | +89 vs protected 2048 late cap | 0 | 0.727720 |
| long-horizon late cap 2304, source default repeat | 4000 | 3125 | -77 vs protected 2048 source default | 0 | 0.728571 |
| long-horizon late cap 2304, source default repeat2 | 4000 | 3301 | +99 vs protected 2048 source default | 0 | 0.723794 |
| long-horizon late cap 2304, source default | 5000 | 3762 | +42 vs protected 2048 source default | 0 | 0.725227 |
| long-horizon late cap 2560 | 4000 | 3160 | -141 vs 2304 source default repeat2 | 0 | 0.718822 |
| long-horizon late cap 2304 reused as staged late cap | 3000 | 1770 | -130 vs protected staged 2048 | 0 | 0.714025 |
| horizon split: staged 2048, long 2304, switch1000 | 3000 | 1880 | -20 vs protected staged 2048 | 0 | 0.726608 |
| horizon split: short switch750, long 2304 | 1000 | 538 | +3 vs switch1000 horizon split | 0 | 0.683169 |
| horizon split: short switch750, long 2304 | 3000 | 2199 | +299 vs protected staged 2048 / +319 vs switch1000 horizon split | 0 | 0.727335 |
| horizon split: short switch750, long 2304, source default | 4000 | 3300 | +98 vs protected 2048 source default | 0 | 0.723772 |
| horizon split: short switch750, long 2304, source default | 5000 | 3367 | -395 vs prior 2304 source default / -353 vs protected 2048 | 0 | 0.731634 |
| horizon split: short switch750, very-long 2048 | 5000 | 3514 | +147 vs current 2304 default, still -206 vs protected 2048 | 0 | 0.725211 |
| assignment tail diagnostic, very-long 2048 | 5000 | 3683 | +169 vs prior 2048 repeat, still -37 vs protected 2048 | 0 | 0.729835 |
| very-long 2048 -> 2304 @ timestep 4000 | 5000 | 3766 | +46 vs protected 2048 / +4 vs prior 2304 source default | 0 | 0.728609 |
| very-long 2048 -> 2304 @ timestep 3750 | 5000 | 3671 | -95 vs tail start 4000 / below 3720 gate | 0 | 0.729913 |
| very-long 2048 -> 2304 @ timestep 4250 | 5000 | 3761 | -5 vs tail start 4000 / +41 vs protected 2048 | 0 | 0.728653 |
| very-long 2048 -> 2176 @ timestep 4000 | 5000 | 3769 | +3 vs tail cap 2304 / +49 vs protected 2048 | 0 | 0.730609 |
| very-long 2048 -> 2176 @ timestep 4000 repeat | 5000 | 3832 | +66 vs tail cap 2304 / +63 vs first 2176 | 0 | 0.727270 |
| very-long 2048 -> 2112 @ timestep 4000 | 5000 | 3762 | -70 vs protected 2176 repeat / -4 vs tail cap 2304 | 0 | 0.727899 |
| very-long 2048 -> 2240 @ timestep 4000 | 5000 | 3681 | -151 vs protected 2176 repeat / below 3720 gate | 0 | 0.737832 |
| very-long 2048 -> 2432 @ timestep 4000 | 5000 | 3647 | -119 vs tail cap 2304 / below 3720 gate | 0 | 0.729186 |

Decision:

- promote iron staged active-task cap `704 -> 2048 @ timestep 750` as the
  protected default for short/unknown horizons;
- when the runtime exposes `simulation_time_limit >= 4000`, use the late cap
  from timestep 0 for iron. The local 5000-tick benchmark improves from `3486`
  to `3720` tasks while the 1000-tick benchmark stays protected (`535`, near
  the previous `536`); the 4000-tick check also improves from `2874` to
  `3202` after promoting the threshold into source defaults;
- reject `switch500`: it still loses clear margin at 5000 ticks in the
  non-split experiment, so it is not stable enough for the protected
  interface;
- reject `704->1536 @ switch1000` for now: it does not beat the current
  short-horizon staged default at 3000 ticks;
- reject long-horizon late cap `1792`: it loses the 4000-tick gate;
- promote long-horizon late cap `2304`: the env-override runs beat the
  protected `2048` cap on both required gates (`3280` vs `3202` at 4000 ticks,
  `3809` vs `3720` at 5000 ticks), and the source-default repeat2 recovered
  to `3301` at 4000 ticks; the source-default 5000-tick repeat also stays
  above the protected default (`3762` vs `3720`);
- do not reuse the long-horizon `2304` cap as the staged late cap for shorter
  horizons: the 3000-tick source-default check falls to `1770`, below the
  protected `704 -> 2048 @ timestep 1000` result of `1900`;
- now that long horizons bypass the staged switch entirely, promote the short
  switch point from `1000` to `750`: it keeps the 1000-tick gate above the
  protected line (`538` vs `535`) and improves the 3000-tick gate to `2199`;
- keep `simulation_time_limit >= 4000` on the long-horizon branch: the final
  source-default check reaches `3300` at 4000 ticks, matching the earlier
  `2304` repeat2 result within one task and staying above the protected
  `2048` source-default result of `3202`;
- split very long horizons away from the 4000-tick branch: the current
  `5000` source-default check with `2304` regresses to `3367`, while forcing
  `2048` recovers to `3514`;
- the `5000` regression is assignment-side first: comparing profile counters,
  the old `2304` source-default run (`3762`) and the current `2304` run
  (`3367`) have identical bounded-planner actionful/forward totals, but the
  current run keeps and assigns about `393` fewer tasks. The task-finished loss
  is almost the same size, so the next diagnostic should target scheduler
  assignment budget/kept-candidate timing rather than planner-side movement;
- tail diagnostics from `4000-5000` show assignment is budget-limited, not
  matching-limited: every sampled row has `assigned == selected == budget`,
  budget is only `1-8`, and target/agent hot bins stay at `1`. Promote the
  very-long tail cap `2048 -> 2304 @ timestep 4000`: it raises the 5000-tick
  run to `3766`, beating the `3720` protected 2048 source-default and slightly
  exceeding the earlier `3762` 2304 source-default;
- reject earlier very-long tail start `3750`: it falls to `3671`, below the
  `3720` gate. Keep `4250` as a valid but weaker fallback (`3761`), not the
  default, because it misses the `4000` start result by `5` tasks;
- promote very-long tail cap `2176`: the first run only beat `2304` by `+3`,
  but the repeat reaches `3832`, beating the `2304` tail-cap gate by `+66`
  and the first `2176` run by `+63`. Reject `2432`: it drops to `3647`,
  below the `3720` gate;
- reject nearby tail caps `2112` and `2240`: `2112` falls to `3762`, below
  both the `2304` gate (`3766`) and the protected `2176` repeat (`3832`);
  `2240` falls further to `3681` and misses the `3720` floor. The local
  optimum is currently narrow around `2176`, not a monotonic increase in
  tail capacity;
- benchmark control note: cap sweeps must include the iron combined-path env
  (`LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=iron_harvest`,
  `LORR_COMBINED_{PLANNER,SCHEDULER}_ENABLE=1`, and the iron experimental
  planner/scheduler enables). A `2112` run without those flags completed only
  `823` with `huge*` counters at zero, which is an invalid default-path sample;
- reject `2560`: the 4000-tick gate drops to `3160`, below both `2304`
  repeat2 and the protected `2048` source default;
- keep late selection diagnostic default-off;
- stop post-2000 scalar score sweeps for now: the useful lever is task-pool
  capacity, not age/density/finish-bin scoring.

Next direction:

- run the focused regression set before any submission;
- if the official suite still shows iron loss, the next search should refine
  the staged cap by agent-count bucket and horizon bucket. For `5000+`, keep
  the two-stage cap structure with `2048 -> 2176 @ timestep 4000`; do not
  continue the scalar tail-cap sweep unless a new agent-count bucket or
  official result shows this local proxy is misleading. The tail-start sweep
  currently favors `4000` over both `3750` and `4250`; avoid larger caps
  without a new diagnostic showing that the task pool is still
  capacity-limited rather than noise-limited;
  avoid another scalar task score term unless a new diagnostic points there.

## 2026-04-27 Horizon/Agent-Count Scoped Cap Interface

Implementation:

- active-task cap sub-parameters now support the same scene/agent scoped env
  prefix system as other scheduler knobs;
- global env names remain valid and keep their previous precedence as the
  fallback before source defaults;
- this is an interface-only change unless a scoped env is set, so the current
  protected source default remains:
  - short/unknown horizon: `704 -> 2048 @ timestep 750`;
  - `simulation_time_limit >= 4000`: `2304` from timestep `0`;
  - `simulation_time_limit >= 5000`: `2048 -> 2176 @ timestep 4000`.

New scoped examples:

```bash
LORR_IRON_HARVEST_A10000_HUGE_ACTIVE_TASK_CAP_VERY_LONG_TAIL=2176
LORR_IRON_HARVEST_HUGE_HUGE_ACTIVE_TASK_CAP_VERY_LONG_TAIL=2176
LORR_IRON_HARVEST_A10000_HUGE_ACTIVE_TASK_CAP_VERY_LONG_TAIL_START_TIMESTEP=4000
LORR_IRON_HARVEST_A10000_HUGE_ACTIVE_TASK_CAP_LATE=2304
LORR_IRON_HARVEST_A10000_HUGE_ACTIVE_TASK_CAP_SWITCH_TIMESTEP=750
```

Decision:

- keep all scoped overrides unset in the submitted default for now;
- use the scoped interface only when a hidden/official bucket shows a different
  agent-count or horizon response than the public `iron-example_10000` proxy;
- do not continue unscoped scalar cap sweeps after `2112/2240/2432` failed.

## 2026-04-27 Official Agent-Count Inference

Public evidence checked:

- the live official leaderboard exposes the `iron` instance result but not the
  hidden map, `teamSize`, task count, or horizon;
- the LoRR demo paper only states that benchmark sizes range from `100` to
  `10,000` agents, depending on challenge type;
- the public iron proxy bundled with the Start-Kit/repository is
  `iron-example_10000.json` on `scene_mp_2p_01.map`, with `10,000` agents and
  `25,000` pickups plus `25,000` deliveries;
- local public proxy scores at `@5000` are much smaller than official
  leaderboard totals, so official scoring is probably affected by hidden
  horizon/aggregation/task stream as well as any possible agent-count
  difference.

Current inference:

| Bucket | Probability | Reason |
|---|---:|---|
| `10,000` agents / 10k-scale | high, about `65-75%` | public iron example is explicitly 10k, iron is the huge-scale challenge, and current official metric scale fits a large hidden run better than a small-agent instance |
| `5,000-9,999` agents | medium, about `20-30%` | LoRR supports multiple team sizes, and hidden tests may vary count while staying in the huge bucket |
| `<5,000` agents | low, below `10%` | would conflict with the public iron 10k proxy and with the huge-instance tuning behavior, though it cannot be ruled out from public docs alone |

Risk:

- if official hidden iron uses a non-10k bucket, global active-task-cap tuning
  can overfit the local public proxy and lose transfer;
- even at 10k, hidden horizon/task-stream differences can make a local `@5000`
  gain disappear officially.

Action:

- add support for `LORR_IRON_HARVEST_A<num_agents>_*` scoped overrides, e.g.
  `LORR_IRON_HARVEST_A10000_HUGE_ACTIVE_TASK_CAP_VERY_LONG_TAIL=2176`;
- keep the source default aligned to the best validated public 10k proxy;
- when official results imply a different hidden bucket, tune via scoped
  `A5000/A7500/A10000` style env keys instead of changing the unscoped iron
  default.

## 2026-04-27 Local Agent-Count Calibration

Purpose:

- test the hypothesis that official iron uses a different agent count, making
  the local `iron-example_10000 @5000` proxy unable to reproduce official
  gains;
- use the current server, GPU0 only, and the current iron combined branch.

Setup:

```bash
CUDA_VISIBLE_DEVICES=0
LORR_BENCH_DEFAULT_VISIBLE_GPU=0
LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=iron_harvest
LORR_COMBINED_PLANNER_ENABLE=1
LORR_COMBINED_SCHEDULER_ENABLE=1
LORR_IRON_HARVEST_EXPERIMENTAL_PLANNER_ENABLE=1
LORR_IRON_HARVEST_EXPERIMENTAL_SCHEDULER_ENABLE=1
```

Inputs:

- generated under
  `local/benchmarks/iron_agent_count_sweep_20260427/inputs/`;
- all cases reuse `scene_mp_2p_01.map`, `iron-example_10000.agents`, and
  `iron-example_10000.tasks`;
- only `teamSize` changes;
- simulation horizon is fixed at `5000`.

Results:

| teamSize | status | numTaskFinished | wall sec | huge assignment assigned | huge bounded planner invocations |
|---:|---|---:|---:|---:|---:|
| `1000` | valid but low-density/non-huge path | `73` | `480.31` | `0` | `0` |
| `5000` | valid huge bucket | `2767` | `448.55` | `4938` | `7` |
| `7500` | valid huge bucket | `3629` | `416.77` | `5792` | `7` |
| `10000` | valid huge bucket | `3700` | `385.83` | `5870` | `7` |

Notes:

- the interrupted `2000/3000` exploratory runs are not valid comparison
  points and should be ignored;
- `1000` agents does not trigger the huge iron path and is nowhere near the
  official iron metric;
- among valid completed cases, `10000` is closest to the current official
  references:
  - live `S1mple` iron snapshot `11556`: local `10000` is `-7856`;
  - historical gate `15344`: local `10000` is `-11644`;
  - Default Entry `15490`: local `10000` is `-11790`;
  - virtual best `55930`: local `10000` is `-52230`.

Conclusion:

- current local evidence does not support the idea that simply reducing
  `teamSize` will reproduce official iron scores;
- the best local match is still the public `10,000`-agent bucket, so keep
  `A10000` as the primary tuning target;
- the remaining official/local mismatch is more likely caused by hidden horizon,
  task stream, scoring aggregation, or a different hidden map instance than by
  `teamSize` alone;
- do not optimize low-agent iron behavior before a real official signal shows
  that hidden iron is below `5000` agents, because that path bypasses the
  current huge iron mechanisms.

## 2026-04-27 Hidden Horizon and Long-Run Task Rhythm Probe

Purpose:

- test whether official iron's much higher task count is explained by a longer
  hidden horizon rather than a different `teamSize`;
- inspect whether current public `10,000`-agent throughput remains stable after
  `5000` ticks.

Public/official visibility:

- the live leaderboard exposes iron task counts but not hidden horizon, hidden
  map, hidden `teamSize`, or task-stream metadata;
- current public example uses `teamSize=10000`, `numTasksReveal=1.0`, and a
  cyclic task stream. `TaskManager::reveal_tasks()` uses
  `task_id % tasks.size()`, so the public `25,000` task file does not cap
  total completions on long horizons.

Official iron references from the local leaderboard snapshot:

| Reference | iron task count |
|---|---:|
| S1mple live snapshot | `11556` |
| S1mple historical gate | `15344` |
| Default Entry | `15490` |
| current public virtual best | `55930` |

New validation:

```bash
CUDA_VISIBLE_DEVICES=0
LORR_BENCH_DEFAULT_VISIBLE_GPU=0
LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=iron_harvest
LORR_COMBINED_PLANNER_ENABLE=1
LORR_COMBINED_SCHEDULER_ENABLE=1
LORR_IRON_HARVEST_EXPERIMENTAL_PLANNER_ENABLE=1
LORR_IRON_HARVEST_EXPERIMENTAL_SCHEDULER_ENABLE=1
```

Run artifact:

- `local/benchmarks/iron_hidden_horizon_probe_20260427/t10000/summary.md`

Results:

| teamSize | horizon | numTaskFinished | wall sec | planner mean sec | huge assignment assigned | bounded planner invocations |
|---:|---:|---:|---:|---:|---:|---:|
| `10000` | `5000` | `3700` | `385.83` | `0.731622` | `5870` | `7` |
| `10000` | `10000` | `4312` | `747.54` | `0.719025` | `6488` | `7` |

Completion rhythm by 1000-tick bin:

| Horizon run | 0-999 | 1000-1999 | 2000-2999 | 3000-3999 | 4000-4999 | 5000-5999 | 6000-6999 | 7000-7999 | 8000-8999 | 9000-9999 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `@5000` | `494` | `1276` | `697` | `748` | `485` | n/a | n/a | n/a | n/a | n/a |
| `@10000` | `493` | `1275` | `711` | `797` | `564` | `190` | `120` | `91` | `66` | `5` |

Derived observations:

- simple linear extrapolation from `@5000=3700` would predict about `7400` at
  `@10000`, but the measured result is only `4312`;
- after tick `5000`, throughput collapses from hundreds per 1000 ticks to
  `190 -> 120 -> 91 -> 66 -> 5`;
- bounded planner activity does not extend with horizon: both `@5000` and
  `@10000` report only `7` bounded planner invocations. This matches the iron
  default `LORR_HUGE_BOUNDED_PLANNER_MAX_TIMESTEP=50`; after the early window,
  long-run behavior is dominated by the default planner plus huge assignment;
- assignment also fades: `@10000` only assigns `6488` total tasks versus `5870`
  at `@5000`, so the extra 5000 ticks add only `618` assigned tasks and `612`
  finished tasks.

Conclusion:

- official iron scores are not explained by running the current public proxy
  for a moderately longer horizon;
- if hidden horizon is longer, the current algorithm fails to exploit it because
  task completion nearly stalls after tick `5000`;
- the local curve implies that official hidden evaluation must either use a
  materially easier/different hidden task stream/map, a much longer aggregated
  suite, or both;
- the next optimization target is long-run task rhythm after tick `4000/5000`,
  not agent-count selection and not final-leg repair.

Next probes:

1. Add a default-off long-run diagnostic that bins, every 1000 ticks:
   - finished tasks;
   - new assignments;
   - free agents;
   - active task pool size;
   - huge completion candidates kept;
   - planner selected/actionful counts.
2. Test post-5000 assignment supply separately from planner changes:
   - `LORR_IRON_HARVEST_A10000_HUGE_ACTIVE_TASK_CAP_VERY_LONG_TAIL=2304`;
   - `...=2560`;
   - compare only on `@10000`, because `@5000` rejected wider caps but
     `@10000` now shows a different late-horizon bottleneck.
3. Revisit bounded planner extension only as a conditional late-window probe,
   not as the old early-window scalar sweep:
   - keep source default `max_timestep=50`;
   - test a new opt-in window around `5000-8000` after the completion collapse
     starts;
   - hard reject if `@5000` regresses or if `@10000` does not recover late-bin
     completions.

## 2026-04-27 P0 Long-Run Rhythm Diagnostics

Implementation status:

- added `SharedEnvironment::num_task_finished`, synced from `TaskManager`, and
  exposed it to the Python binding;
- added default-off iron-only rhythm logging:
  `LORR_IRON_LONG_RUN_RHYTHM_DIAGNOSTICS_ENABLE=1`;
- added scoped/global interval control:
  `LORR_IRON_LONG_RUN_RHYTHM_DIAGNOSTICS_INTERVAL`, default `1000`;
- scheduler diagnostics emit task rhythm, active cap, assignment budget,
  free-agent/task counts, huge completion candidate counts, and assigned counts;
- planner diagnostics emit interval-aggregated plan calls, planned agents,
  max plan depth, actionful slots, forward slots, and step-0 actionful/forward
  slots;
- final partial windows are flushed from `CompetitionSystem` after the
  simulation loop, so `@5000` includes the `4000-5000` interval.

Validation:

```bash
CUDA_VISIBLE_DEVICES=0
LORR_BENCH_DEFAULT_VISIBLE_GPU=0
LORR_LOCAL_GPU_ID=0
LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=iron_harvest
LORR_COMBINED_PLANNER_ENABLE=1
LORR_COMBINED_SCHEDULER_ENABLE=1
LORR_IRON_HARVEST_EXPERIMENTAL_PLANNER_ENABLE=1
LORR_IRON_HARVEST_EXPERIMENTAL_SCHEDULER_ENABLE=1
LORR_IRON_LONG_RUN_RHYTHM_DIAGNOSTICS_ENABLE=1
```

Artifacts:

- short final-flush smoke:
  `local/benchmarks/iron_p0_final_flush_smoke_20260427/`;
- full public proxy diagnostic:
  `local/benchmarks/iron_p0_long_run_diag_20260427_t5000_final/`.

`iron a10000 @5000` P0 rhythm:

| Interval | finished | active cap | active assignments | assignment budget | assigned | planner calls | actionful slots | step0 actionful |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `0-1000` | `495` | `2048` | `2040` | `8` | `2543` | `103` | `781410` | `190554` |
| `1000-2000` | `1268` | `2048` | `2037` | `11` | `1268` | `100` | `790156` | `191877` |
| `2000-3000` | `682` | `2048` | `2038` | `10` | `682` | `100` | `563200` | `138769` |
| `3000-4000` | `636` | `2176` | `2041` | `135` | `764` | `100` | `323422` | `80247` |
| `4000-5000` | `340` | `2176` | `2174` | `2` | `340` | `98` | `170363` | `42278` |

P0 diagnosis:

- bounded planning is already expired throughout these windows
  (`bounded_max_timestep=50`, `bounded_window_expired=1`), so late iron behavior
  is effectively default-fallback planning plus huge assignment;
- task supply is not empty: `task_pool_size=10000` and completion candidate
  scans stay very large, about `0.75M-0.80M` candidate task observations per
  window before the final drop;
- active assignments are pinned close to the active cap. By `4000-5000`,
  `2174/2176` slots are occupied and assignment budget falls to `2`, so the
  scheduler cannot introduce meaningful new work even though thousands of
  agents/tasks remain in the free sets;
- planner movement also collapses: interval actionful slots fall from about
  `0.78M` in the first two windows to `0.17M` in `4000-5000`, and step-0
  actionful slots fall from about `190k` to `42k`;
- the bottleneck is therefore a coupled late-run problem: too many open
  assignments stop turning over, and default fallback produces steadily less
  useful movement after the bounded window ends. Static terrain filters remain
  unsupported by this signal.

Next optimization direction from P0:

1. Add iron-only open-assignment age/stall diagnostics:
   - active task age percentiles;
   - agents with no forward movement for `N` planner calls;
   - distance-to-goal trend for long-open tasks.
2. Test a late, narrow repair path only for stalled active assignments:
   - trigger after `timestep >= 3000`;
   - candidate set is active agents with stale progress, not all agents;
   - keep assignment interface unchanged unless the repair improves finished
     tasks in the same 1000-tick window.
3. Test controlled turnover instead of global cap growth:
   - do not raise the whole active cap first;
   - release or deprioritize very old open tasks only when movement diagnostics
     prove they are stuck;
   - gate by `@1000 -> @3000 -> @5000`, with hard rejection on any public
     horizon regression.

## 2026-04-28 P0 Stall Diagnostics and Short-Horizon Switch

Implementation update:

- extended the iron long-run planner rhythm line with default-off stall fields:
  - `active_assigned_agents`;
  - `opened_assigned_agents`;
  - `final_leg_assigned_agents`;
  - `task_age_p50/p90/max`;
  - `distance_p50/p90/max`;
  - `stalled_ge_10/20/50`;
  - `distance_improved/flat/worse`.
- these diagnostics are still gated by
  `LORR_IRON_LONG_RUN_RHYTHM_DIAGNOSTICS_ENABLE=1` and are not active in
  official/default runs.

Diagnostic artifacts:

- smoke: `local/benchmarks/iron_p0_stall_diag_smoke_20260428/`;
- `@3000`: `local/benchmarks/iron_p0_stall_diag_20260428_t3000/`.

`iron a10000 @3000` stall snapshot with diagnostics enabled:

| Interval | finished | opened assigned | final-leg assigned | distance p50 | distance p90 | stalled >=20 | stalled >=50 |
|---|---:|---:|---:|---:|---:|---:|---:|
| `0-1000` | `543` | `1852` | `1852` | `411` | `564` | `456` | `11` |
| `1000-2000` | `412` | `1914` | `1914` | `349` | `557` | `256` | `213` |
| `2000-3000` | `688` | `1555` | `1555` | `163` | `522` | `504` | `297` |

Interpretation:

- the late active set is dominated by opened final-leg assignments, but many are
  still hundreds of Manhattan steps away from the next target;
- a large stalled bucket exists by `@3000`, so final-leg progress is a real
  bottleneck;
- however, expanding opened-wait range directly is harmful, so the issue is not
  solved by simply prioritizing more far final-leg agents.

Rejected late final-leg opened-wait expansion:

| Variant | Horizon | numTaskFinished | Decision |
|---|---:|---:|---|
| default baseline | `1000` | `540` | gate |
| late final-leg distance, start `1000` | `1000` | `537` | reject |
| default baseline | `3000` | `2187` | gate |
| late final-leg distance, start `1500` | `3000` | `2099` | reject |
| late final-leg distance, start `2000` | `3000` | `1687` | reject |

Short-horizon active cap switch recheck:

| Variant | Horizon | numTaskFinished | Decision |
|---|---:|---:|---|
| default baseline before scoped switch | `1000` | `540` | gate |
| `LORR_HUGE_ACTIVE_TASK_CAP_SWITCH_TIMESTEP=500` | `1000` | `544` | positive |
| `LORR_HUGE_ACTIVE_TASK_CAP_SWITCH_TIMESTEP=400` | `1000` | `545` | similar |
| `LORR_HUGE_ACTIVE_TASK_CAP_SWITCH_TIMESTEP=500` | `3000` | `2176` | reject for medium horizon |
| source default with short-horizon switch `500` | `1000` | `542` | weak / not promoted |

Short-horizon early-cap recheck:

| Variant | Horizon | numTaskFinished | Decision |
|---|---:|---:|---|
| `LORR_HUGE_ACTIVE_TASK_CAP_EARLY=640` | `1000` | `528` | reject |
| `LORR_HUGE_ACTIVE_TASK_CAP_EARLY=768` | `1000` | `545` | neutral |
| `LORR_HUGE_ACTIVE_TASK_CAP_EARLY=832` | `1000` | `554` | positive short-horizon only |
| `LORR_HUGE_ACTIVE_TASK_CAP_EARLY=832` | `3000` | `2119` | reject globally |
| source default with short-horizon early cap `832` | `1000` | `551` | weak positive |
| source default with short-horizon early cap `832` | `3000` | `1453` | reject / unsafe |
| same source, explicit `LORR_HUGE_ACTIVE_TASK_CAP_EARLY=704` | `3000` | `2176` | recovers baseline band |

Final source decision:

- keep the submitted iron active-task defaults unchanged:
  `704 -> 2048 @ timestep 750`;
- do not promote short-horizon switch `500` or early cap `832` into the default
  path because the local short-horizon gain is small and the scheduler-side
  horizon signal is not a safe enough guard for official hidden buckets;
- retain the explicit env overrides for future isolated probes:
  `LORR_HUGE_ACTIVE_TASK_CAP_SWITCH_TIMESTEP` and
  `LORR_HUGE_ACTIVE_TASK_CAP_EARLY`.

Instrumentation update:

- added scheduler profile counters for every iron huge-instance active-cap
  decision:
  - `combined.scheduler.iron_active_task_cap_default`;
  - `combined.scheduler.iron_active_task_cap_stage`
    (`0=early`, `1=staged`, `2=long`, `3=very_long_tail`);
  - `combined.scheduler.iron_active_task_cap_observed_timestep`;
  - `combined.scheduler.iron_active_task_cap_simulation_time_limit`.
- purpose: quickly detect hidden/local horizon mismatches and cap-stage drift
  after official tests without parsing full scheduler stdout logs;
- these are `RuntimeProfile` metrics, so local verification should set
  `LORR_PROFILE_OUTPUT=<path>` when the cap-stage trace is needed.

Next candidate:

- do not continue opened-wait distance expansion;
- investigate a narrower stalled-final-leg repair that requires both:
  - recent no-distance-reduction evidence;
  - close local action candidate with immediate distance delta;
- keep it default-off until it beats `@1000` and `@3000` gates without hurting
  long-horizon tail behavior.

## 2026-04-28 Stalled Final-Leg Repair Gate

Implementation update:

- added a default-off stall gate to the existing final-leg GPU repair action
  path:
  - `LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_ACTION_REQUIRE_STALLED`;
  - `LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_ACTION_MIN_STALLED_CALLS`;
  - `LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_ACTION_MIN_STALLED_DISTANCE`.
- when enabled, final-leg repair candidates must be on the same task/index and
  must have failed to reduce Manhattan distance for the configured number of
  planner calls before GPU scoring/action can touch them;
- default behavior remains unchanged because scoring/action/stall gates are all
  opt-in.

Results on `iron-example_10000.json @1000`, GPU0:

| Variant | numTaskFinished | Decision |
|---|---:|---|
| current source default | `545` | gate |
| stalled repair, min calls `20`, budget `4` | `543` | reject |
| stalled repair, min calls `50`, budget `1` | `543` | reject |

Interpretation:

- even with a strict stalled-final-leg gate, one-step repair does not beat the
  current short-horizon source default;
- this reinforces the previous GPU repair conclusion: the useful bottleneck is
  not local final-leg action substitution alone;
- keep the stall-gated repair interface default-off for future diagnostics, but
  do not promote it as an official submission path.

## 2026-04-28 Unopened Stalled Assignment Release Probe

Implementation update:

- added a default-off iron-only scheduler probe for controlled turnover of
  unopened assignments:
  - `LORR_IRON_UNOPENED_STALLED_RELEASE_ENABLE`;
  - `LORR_IRON_UNOPENED_STALLED_RELEASE_START_TIMESTEP`;
  - `LORR_IRON_UNOPENED_STALLED_RELEASE_MIN_STALLED_CALLS`;
  - `LORR_IRON_UNOPENED_STALLED_RELEASE_MIN_DISTANCE`;
  - `LORR_IRON_UNOPENED_STALLED_RELEASE_MIN_AGE`;
  - `LORR_IRON_UNOPENED_STALLED_RELEASE_BUDGET_PER_CALL`.
- the probe only touches tasks with `idx_next_loc == 0`. Opened tasks are not
  released because the official task validator forces them to stay with the
  current agent;
- release decisions require the same agent/task pair to have non-improving
  Manhattan distance for the configured number of scheduler calls, plus minimum
  task age and distance gates;
- released agents/tasks are returned to the existing free pools before active
  assignment counting, so the normal huge-instance scheduler still decides the
  replacement assignment.

Diagnostics:

- `combined.scheduler.iron_unopened_stalled_release_candidates`;
- `combined.scheduler.iron_unopened_stalled_release_stalled_candidates`;
- `combined.scheduler.iron_unopened_stalled_release_released`;
- `combined.scheduler.iron_unopened_stalled_release_free_agents_after`;
- `combined.scheduler.iron_unopened_stalled_release_free_tasks_after`.

Decision rule:

- keep this path default-off until it beats the protected `@1000` and `@3000`
  gates;
- if `@1000` is neutral because the probe starts at or after timestep `1000`,
  require `@3000` to recover above the current protected band before entering
  `@5000`.

Results:

| Variant | Horizon | numTaskFinished | Release count | Decision |
|---|---:|---:|---:|---|
| source default, release disabled | `200` | `17` | `0` | smoke ok |
| stalled unopened release, start `750`, calls `20`, distance `128`, age `200`, budget `16` | `1000` | `540` | `4` | neutral |
| same stalled unopened release | `3000` | `1923` | `20` | reject |

Interpretation:

- the trigger surface is very small, but the negative impact is large;
- even unopened-task reassignment can break useful task continuity on iron;
- do not continue assignment release / turnover as a default-path optimizer
  unless a later diagnostic shows a much narrower, provably bad task class.

## 2026-04-28 Scoped Blocked-Forward Retry Probe

Implementation update:

- extended the existing default-off opened-wait guided blocked-forward retry
  with narrow planner-side gates:
  - `LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_START_TIMESTEP`;
  - `LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_FINAL_LEG_ONLY`;
  - `LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_MIN_DISTANCE`.
- the retry still only runs when
  `LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_ENABLE=1`; default
  official behavior is unchanged;
- purpose: avoid converting broad assignment turnover into churn, and instead
  try a local planner-side turn when an opened/follow/corridor requester wanted
  to move forward but that forward move was blocked.

Diagnostics:

- `combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_rejected_window`;
- `combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_rejected_final_leg`;
- `combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_rejected_distance`.

Initial experiment target:

- `@1000`: start `750`, final-leg-only, min distance `64`, budget `1`;
- if neutral/non-negative, test `@3000`;
- reject immediately if it behaves like release turnover and hurts `@3000`.

Results:

| Variant | Horizon | numTaskFinished | Retry actions | Decision |
|---|---:|---:|---:|---|
| scoped retry, start `750`, final-leg-only, min distance `64`, budget `1` | `1000` | `538` | `0` | no trigger |
| same scoped retry | `3000` | `2133` | `0` | no trigger / neutral |
| broad retry, start `0`, no final/min-distance gate, budget `4` | `1000` | `534` | `0` | no trigger |

Interpretation:

- the existing opened-wait blocked-forward retry condition has no useful
  trigger surface on the public iron proxy;
- bounded-window blocked-forward counts are tiny (`4` in the `@3000` profile),
  so the late bottleneck is not ordinary bounded-planner forward blockage;
- keep the new gates for future hidden diagnostics, but do not promote blocked
  retry or continue tuning this branch now.

## 2026-04-28 Default-Fallback Final-Leg Turn Repair Probe

Implementation update:

- added a default-off post-process after `DefaultPlanner` fallback:
  - `LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_TURN_REPAIR_ENABLE`;
  - `LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_TURN_REPAIR_BUDGET`;
  - `LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_TURN_REPAIR_MIN_DISTANCE`.
- it only touches agents whose fallback step-0 action is `W`, whose task is on
  the final leg, and whose target distance exceeds the configured minimum;
- it only rewrites `W` to an in-place turn (`CR`/`CCR`) toward a Manhattan
  improving neighbor. It never injects `FW`, so it cannot create a new location
  or edge conflict in the current tick.

Diagnostics:

- `combined.planner.iron_default_fallback_final_leg_turn_repair_candidates`;
- `combined.planner.iron_default_fallback_final_leg_turn_repair_applied`;
- `combined.planner.iron_default_fallback_final_leg_turn_repair_window_fallback_applied`;
- `combined.planner.iron_default_fallback_final_leg_turn_repair_quality_fallback_applied`.

Initial experiment target:

- `@1000`: budget `32`, min distance `32`;
- if the trigger surface is nonzero and the short gate is not worse than
  baseline noise, run `@3000`;
- reject if it behaves like broad churn or shows zero applied repairs.

Results:

| Variant | Horizon | numTaskFinished | Applied repairs | Decision |
|---|---:|---:|---:|---|
| final-leg turn repair, budget `32`, min distance `32` | `1000` | `537` | `690` | reject |
| final-leg turn repair, budget `4`, min distance `32` | `1000` | `536` | `102` | reject |

Interpretation:

- the trigger surface is large, but the score drops even with a small budget;
- fallback `W` actions are not simply missing orientation progress. They often
  represent useful waiting under the fallback planner's local conflict model;
- do not promote fallback turn repair, and do not continue W-to-turn rewrites
  unless a future diagnostic can separate harmful W from intentional W.

## 2026-04-28 Default-Fallback Wait Classification

Implementation update:

- added default-off, read-only classification after `DefaultPlanner` fallback:
  `LORR_IRON_DEFAULT_FALLBACK_WAIT_CLASSIFICATION_ENABLE=1`;
- no actions are changed. The classifier only inspects step-0 `W` actions and
  emits `RuntimeProfile` counters.

Counters:

- wait population:
  `wait_agents`, `assigned_wait`, `unassigned_wait`;
- task phase:
  `opened_wait`, `final_leg_wait`, `unopened_wait`, `at_target_wait`,
  `invalid_target_wait`;
- local geometry:
  `no_improving_neighbor_wait`, `improving_turn_wait`,
  `improving_forward_wait`, `improving_forward_occupied_wait`,
  `improving_forward_free_wait`;
- context:
  `staged_nonwait_wait`,
  `final_leg_distance_ge_64/128/256`.

Purpose:

- distinguish intentional fallback waits from repairable waits before trying
  another action rewrite;
- specifically check whether the harmful W-to-turn result came from a large
  `improving_turn_wait` bucket or from waits that were intentionally preserving
  conflict ordering.

Initial `@1000` read-only result:

| Counter | Total |
|---|---:|
| wait agents | `851723` |
| unassigned wait | `832381` |
| assigned wait | `19342` |
| opened/final-leg wait | `15721` |
| final-leg distance `>=64/128/256` | `15072 / 15040 / 14985` |
| improving-turn wait | `12223` |
| improving-forward wait | `4088` |
| improving-forward-free wait | `4053` |
| improving-forward-occupied wait | `35` |
| at-target wait | `3019` |
| no-improving-neighbor wait | `12` |

Interpretation:

- most fallback `W` actions are inactive/unassigned agents and are irrelevant;
- among assigned waits, final-leg dominates and most are far from target;
- the failed W-to-turn experiment likely attacked the large
  `improving-turn` bucket too broadly;
- the next safer candidate is not turning. It is a strictly conflict-checked
  `FW` injection for the smaller `improving-forward-free` bucket.

## 2026-04-28 Default-Fallback Final-Leg Safe-Forward Probe

Implementation update:

- added a default-off post-process after `DefaultPlanner` fallback:
  - `LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_SAFE_FORWARD_REPAIR_ENABLE`;
  - `LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_SAFE_FORWARD_REPAIR_START_TIMESTEP`;
  - `LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_SAFE_FORWARD_REPAIR_BUDGET`;
  - `LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_SAFE_FORWARD_REPAIR_MIN_DISTANCE`.
- it only touches step-0 `W` agents on final-leg tasks whose current heading is
  already a Manhattan-improving `FW`;
- before injecting `FW`, it rejects the candidate if:
  - the forward cell is currently occupied;
  - another existing action already plans to occupy that cell;
  - another existing action uses the reverse edge.

Diagnostics:

- `combined.planner.iron_default_fallback_final_leg_safe_forward_repair_candidates`;
- `combined.planner.iron_default_fallback_final_leg_safe_forward_repair_rejected_current_occupied`;
- `combined.planner.iron_default_fallback_final_leg_safe_forward_repair_rejected_planned_next`;
- `combined.planner.iron_default_fallback_final_leg_safe_forward_repair_rejected_reverse_edge`;
- `combined.planner.iron_default_fallback_final_leg_safe_forward_repair_applied`;
- `combined.planner.iron_default_fallback_final_leg_safe_forward_repair_start_gate_skipped`;
- `combined.planner.iron_default_fallback_final_leg_safe_forward_repair_window_fallback_applied`;
- `combined.planner.iron_default_fallback_final_leg_safe_forward_repair_quality_fallback_applied`.

Initial experiment target:

- `@1000`: budget `8`, min distance `32`;
- if non-negative, run `@3000`;
- reject if `@1000` shows the same waiting-order damage as W-to-turn.

Measured result:

| Run | Horizon | Score | Delta vs current default recovery | Candidates | Applied | Rejected occupied | Rejected planned-next |
|---|---:|---:|---:|---:|---:|---:|---:|
| default recovery | 1000 | `541` | baseline | n/a | n/a | n/a | n/a |
| safe-forward repair | 1000 | `540` | `-1` | `209` | `170` | `34` | `5` |
| default recovery | 3000 | `2131` | baseline | n/a | n/a | n/a | n/a |
| safe-forward repair | 3000 | `2177` | `+46` | `976` | `481` | `383` | `112` |
| source default, same build | 5000 | `3760` | baseline | n/a | n/a | n/a | n/a |
| safe-forward repair, full run | 5000 | `3735` | `-25` | `1129` | `338` | `631` | `160` |
| safe-forward repair, start `1000` | 1000 | `537` | `-4` vs `541` recovery | no applied actions | no applied actions | n/a | n/a |

Interpretation:

- `@1000` is neutral/slightly negative, so the probe is not safe enough for
  promotion by itself;
- `@3000` shows a real positive long-run signal and only rewrites a narrow
  subset of fallback waits;
- full-run `@5000` regresses despite the positive `@3000`, so this is not a
  promotable default path;
- because `@1000` is slightly negative while `@3000` is positive, the next
  strict gate is `START_TIMESTEP` so early rhythm is untouched and the repair
  only enters after long-run fallback waits accumulate;
- `START_TIMESTEP=1000` failed the `@1000` hard gate even with no applied repair
  actions, so the safe-forward branch must remain diagnostic-only and should
  not be promoted or tuned further unless a later profile shows a much narrower
  call site with no time-budget side effect.

## 2026-04-27 Map Topology Analysis and Next Optimization Plan

Generated artifacts:

- annotated map:
  `local/analysis/iron_scene_mp_2p_01_annotated.png`;
- machine-readable summary:
  `local/analysis/iron_scene_mp_2p_01_summary.json`.

Map statistics:

| Metric | Value |
|---|---:|
| map size | `1800 x 1912` |
| total cells | `3,441,600` |
| free cells | `2,217,759` |
| free ratio | `64.44%` |
| blocked cells | `1,223,841` |
| connected components | `47` |
| largest component | `2,109,360` cells |
| dead-end / isolated cells | `159` |
| degree-2 corridor cells | `6,060` |
| degree-3/4 junction-open cells | `2,211,540` |
| agents | `10,000` |
| pickup points | `25,000` |
| delivery points | `25,000` |

Interpretation:

- iron is not a narrow-corridor maze. Almost all traversable cells are
  high-degree open cells; fixed corridor/dead-end repair is therefore not the
  primary lever;
- obstacles are large, scattered islands and curved walls inside a broad open
  field. Congestion is dynamic and path-dependent rather than concentrated at
  one or two static chokepoints;
- 32x32 bin density is mild: the largest agent bin has `13` agents, while the
  largest pickup/delivery bins have about `25` locations. This explains why
  static pickup/finish hotspot penalties, structural filters, and scalar age
  credits did not survive long-window gates;
- the retained positive signal is task-pool rhythm: raising the active-task
  cap unlocked late assignment budget, while over-expanding the very-long tail
  cap (`2240+`) or shrinking it too much (`2112`) regressed.

Optimization plan:

1. Keep the submitted default on the protected active-task rhythm:
   - short/unknown horizon: `704 -> 2048 @ timestep 750`;
   - `simulation_time_limit >= 4000`: cap `2304` from timestep `0`;
   - `simulation_time_limit >= 5000`: `2048 -> 2176 @ timestep 4000`.
2. Stop broad static terrain penalties for iron:
   - no more global pickup/finish bin penalty sweeps;
   - no more global late age-credit sweeps;
   - no more final-leg one-step repair promotion unless diagnostics show a
     nonzero trigger surface on the relevant horizon.
3. Use the new scoped cap interface for targeted hidden/official recovery:
   - first split by agent-count prefix, for example
     `LORR_IRON_HARVEST_A10000_*` or `LORR_IRON_HARVEST_HUGE_*`;
   - only add a scoped override after it beats both local proxy gates and the
     official hard gate for that bucket.
4. Next local experiments, if more iron work is needed:
   - measure active assignment headroom by horizon bucket (`1000/3000/4000/5000`)
     with diagnostics enabled but no behavior change;
   - test scoped tail-start only if the bucket shows late budget starvation:
     `3750/4000/4250`, gated against the current `3832 @5000` protected repeat;
   - test cap only in a narrow local band around `2176` and reject any candidate
     below the `3766` tail-cap gate or the `3832` current repeat;
   - if official hidden iron differs by agent count, create an
     agent-count-scoped override rather than changing the global iron default.

## 2026-04-28 Ultra-Long Second Tail Cap Probe

Implementation update:

- added a default-off second tail cap stage for iron huge active-task rhythm:
  - `LORR_HUGE_ACTIVE_TASK_CAP_SECOND_TAIL_ENABLE`;
  - `LORR_HUGE_ACTIVE_TASK_CAP_SECOND_TAIL_THRESHOLD`;
  - `LORR_HUGE_ACTIVE_TASK_CAP_SECOND_TAIL_START_TIMESTEP`;
  - `LORR_HUGE_ACTIVE_TASK_CAP_SECOND_TAIL`.
- when disabled, the protected default remains unchanged:
  - short/unknown horizon: `704 -> 2048 @ timestep 750`;
  - `simulation_time_limit >= 4000`: cap `2304` from timestep `0`;
  - `simulation_time_limit >= 5000`: `2048 -> 2176 @ timestep 4000`.
- when enabled, the new stage is reported as
  `combined.scheduler.iron_active_task_cap_stage = 4`; existing stages stay:
  `0=early`, `1=staged`, `2=long/very-long-pre-tail`, `3=very-long-tail`.
- added an explicit activation counter:
  `combined.scheduler.iron_active_task_cap_second_tail_active`.

Probe rationale:

- `@5000` already rejected broad cap growth above `2176`, but the P0 hidden
  horizon analysis showed a possible post-5000 completion collapse;
- this interface tests a separate ultra-long bucket without changing current
  official/default behavior or the protected `@5000` tail gate;
- first candidate: enable only for `simulation_time_limit >= 10000`, start at
  `6000`, cap `2304`, then compare against source default on `@10000`.

Measured result:

| Variant | Horizon | Score | Reference | huge assigned | Decision |
|---|---:|---:|---:|---:|---|
| source default reference | `10000` | `4312` | baseline | `6488` | gate |
| second tail `2304 @6000` | `10000` | `4219` | `-93` | `6523` | reject |

Interpretation:

- second-tail cap growth increased assignment count slightly (`+35`) but reduced
  completed tasks by `93`, so the late collapse is not fixed by releasing more
  active slots;
- stop this cap-growth line unless a hidden agent-count bucket shows a
  different cap response;
- next long-horizon branch should test a late conditional planner window, not a
  larger task-pool cap.

## 2026-04-28 Late Conditional Bounded Planner Window

Implementation update:

- extended the existing default-off iron bounded conditional extension with a
  configurable start/end window:
  - `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_START_TIMESTEP`;
  - `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_MAX_TIMESTEP`;
  - `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_INTERVAL_TIMESTEP`;
  - `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_ACTIVE_CAP`;
  - `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_HORIZON_CAP`;
  - `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_FILTER_DISTANCE`;
  - `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_NEIGHBOR_RADIUS`;
  - `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_FILTER_MAX_KEPT`;
  - `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_DEPENDENCY_DEPTH`;
  - `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_PRIORITY_FIRST`;
  - `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_MIN_OPENED_WAIT_AGENTS`;
  - `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_SLOW_CALL_THRESHOLD_MS`;
  - `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_SLOW_CALL_COOLDOWN_CALLS`.
- the max timestep clamp now allows ultra-long windows up to `20000`; default
  remains `100`, so disabled/default behavior is unchanged;
- added rejection counters:
  - `combined.planner.iron_bounded_conditional_extension_rejected_start_window`;
  - `combined.planner.iron_bounded_conditional_extension_rejected_end_window`;
  - `combined.planner.iron_bounded_conditional_extension_rejected_interval`;
  - `combined.planner.iron_bounded_conditional_extension_rejected_opened_wait`;
  - `combined.planner.iron_bounded_conditional_extension_rejected_cooldown`.
- added slow-call diagnostics:
  - `combined.planner.iron_bounded_conditional_extension_elapsed_ms`;
  - `combined.planner.iron_bounded_conditional_extension_slow_call`;
  - `combined.planner.iron_bounded_conditional_extension_cooldown_set`;
  - `combined.planner.iron_bounded_conditional_extension_cooldown_remaining`.
- added final-close subset diagnostics:
  - `combined.planner.huge_instance_bounded_final_close_filter_distance`;
  - `combined.planner.huge_instance_bounded_final_close_filter_candidates`;
  - `combined.planner.huge_instance_bounded_final_close_filter_kept`;
  - `combined.planner.huge_instance_bounded_final_close_filter_requester_kept`;
  - `combined.planner.huge_instance_bounded_final_close_filter_neighbor_radius`;
  - `combined.planner.huge_instance_bounded_final_close_filter_neighbor_kept`;
  - `combined.planner.huge_instance_bounded_final_close_filter_dependency_depth`;
  - `combined.planner.huge_instance_bounded_final_close_filter_dependency_kept`;
  - `combined.planner.huge_instance_bounded_final_close_filter_max_kept`;
  - `combined.planner.huge_instance_bounded_final_close_filter_max_kept_dropped`;
  - `combined.planner.huge_instance_bounded_final_close_priority_first`;
  - `combined.planner.huge_instance_bounded_final_close_dynamic_blocked_final_leg`;
  - `combined.planner.huge_instance_bounded_final_close_dynamic_blocked_reserved`;
  - `combined.planner.huge_instance_bounded_final_close_dynamic_blocked_edge`;
  - `combined.planner.huge_instance_bounded_final_close_dynamic_blocked_occupied`;
  - `combined.planner.huge_instance_bounded_final_close_dynamic_blocked_action_assigned`;
  - `combined.planner.huge_instance_bounded_final_close_blocked_turn_retry_attempts`;
  - `combined.planner.huge_instance_bounded_final_close_blocked_turn_retry_applied`;
  - `combined.planner.huge_instance_bounded_final_close_blocked_turn_retry_no_turn`;
  - `combined.planner.huge_instance_bounded_final_close_filter_removed`;
  - `combined.planner.huge_instance_bounded_final_close_filter_rejected_empty`.

Probe rationale:

- @10000 second-tail cap growth increased assignments but reduced finished
  tasks, so the bottleneck is not just assignment supply;
- bounded planner activity currently ends near the early window, while late
  fallback actionful slots collapse after tick `5000`;
- first late planner candidate should be narrow: enable the conditional
  extension only around `6000-8000`, keep the existing final-close trigger, and
  reject if it fails to beat the `4312 @10000` default reference.

Measured result:

| Variant | Horizon | Score | Entry timeouts | Conditional used | huge assigned | Decision |
|---|---:|---:|---:|---:|---:|---|
| default reference | `10000` | `4312` | `0` | n/a | `6488` | gate |
| late bounded `6000-8000`, cap `512` | `10000` | `4348` | `228` | `164` | `6524` | positive score, unsafe timeout |
| late bounded `6000-8000`, cap `256` | `10000` | `2951` | `48` | `140` | `5127` | reject |
| late bounded `6000-8000`, interval `50` | `10000` | `4285` | `0` | `40` | `6460` | reject |
| late bounded `6000-8000`, interval `25` | `10000` | `4216` | `0` | `41` | `6392` | reject |
| late bounded `6000-8000`, conditional cap `384` | `10000` | `4350` | `151` | `174` | `6526` | positive score, unsafe timeout |
| late bounded `6000-8000`, conditional cap `320` | `10000` | `3962` | `121` | `165` | `6138` | reject |
| late bounded `6000-8000`, min opened-wait `2` | `10000` | `4041` | `0` | `0` | `6217` | reject |
| late bounded `6000-8000`, horizon `2` | `10000` | `3969` | `84` | `163` | `6145` | reject |
| late bounded `6000-8000`, slow cooldown `900ms x5` | `10000` | `4073` | `174` | `162` | `6249` | reject |
| late bounded `6000-8000`, final-close filter `8` | `10000` | `3946` | `333` | `117` | `6121` | reject |
| late bounded `6000-8000`, final-close `8`, radius `2` | partial | n/a | spike | n/a | n/a | aborted after `8.4s` planner spike |
| late bounded `6000-6500`, final-close `8`, radius `2`, max-kept `128`, cooldown `900ms x1000` | `10000` | `3758` | `2` | `3` | `5934` | reject |
| late bounded `6000-6500`, final-close `8`, dep `1`, max-kept `128`, cooldown `900ms x1000` | `10000` | `4048` | `31` | `1` | `6223` | reject |
| late bounded `6000-6500`, final-close `8`, dep `1`, max-kept `128`, priority-first, cooldown `900ms x1000` | `10000` | `4198` | `14` | `1` | `6374` | reject |
| same plus final-close blocked turn retry | `10000` | `3920` | `7` | `1` | `6096` | reject |
| same plus final-close blocked wait-defer | `10000` | `4259` | `34` | `2` | `6435` | reject |
| same plus wait-defer and conditional max-uses `1` | `10000` | `3945` | `9` | `1` | `6121` | reject |
| same plus wait-defer and conditional cap `384` | `10000` | `4286` | `13` | `5` | `6462` | reject |
| same plus wait-defer and conditional cap `352` | `10000` | `3939` | `4` | n/a | `6115` | reject |
| same plus wait-defer and conditional cap `400` | `10000` | `4272` | `19` | `2` | `6448` | reject |
| same plus wait-defer, cap `384`, min opened-wait `1` | `10000` | `4399` | `0` | `7` bounded invocations | `6575` | positive probe, requires repro |
| promoted-default repro, same branch without explicit env | `10000` | `4211` | `0` | `7` bounded invocations | `6387` | reject promotion |
| default path with late-selection fingerprint | `6500` | `3692` | `0` | n/a | `5868` | gate |
| explicit late bounded branch with fingerprint | `6500` | `4113` | `0` | `7` bounded invocations | `6288` | positive diagnostic |
| default path, base age-credit divisor `64` | `6500` | `3424` | `0` | n/a | `5599` | reject |
| default path, late old-long penalty `w192,max512` | `6500` | `3699` | `0` | n/a | `5875` | weak positive, reject promotion |
| default path, late-only guided reject `5900-6600` | `6500` | `3477` | `117` | n/a | `5653` | reject |

Interpretation:

- late bounded planning has a real score signal (`+36`) when it can use the
  full planner cap, but the current trigger is too expensive and causes entry
  timeouts;
- reducing active cap removes too much useful planning and is not viable;
- interval gating removes entry timeouts, but the reduced attempt surface also
  loses the score gain;
- added a per-conditional-call active-cap override so late bounded planning can
  be throttled without changing the early/default bounded planner behavior;
- conditional-only cap `384` preserved and slightly improved the score signal,
  but still caused too many entry timeouts;
- conditional-only cap `320` still timed out and lost the score, so active-cap
  throttling alone is not the right control surface;
- keep the interface default-off. The next viable branch needs a stronger
  predictor for which late calls deserve bounded planning, or a cheaper bounded
  subset implementation; do not continue scalar cap/interval sweeps without a
  new diagnostic.
- added an opened-wait minimum gate so the late bounded trigger can require
  visible opened/final-leg backlog in addition to close-to-finish agents. The
  first test kept cap `512`, window `6000-8000`, and required at least `2`
  opened-wait agents;
- min opened-wait `2` removed entry timeouts, but it also removed the useful
  bounded trigger surface (`rejected_opened_wait=177`, no conditional used) and
  scored only `4041`;
- this confirms that simple aggregate opened-wait count is not a sufficient
  predictor. The next branch should identify useful late calls from bounded
  output features or build a cheaper subset planner, not from scalar backlog
  gates.
- added a conditional-only horizon cap override so late bounded calls can use a
  shorter planning horizon without changing the early/default bounded planner.
- horizon `2` still timed out and lost the score, so shortening horizon is not
  the right cost control either;
- added a default-off slow-call cooldown gate. It measures each conditional
  bounded call, and when elapsed time exceeds
  `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_SLOW_CALL_THRESHOLD_MS`, it skips the
  next `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_SLOW_CALL_COOLDOWN_CALLS`
  otherwise-eligible calls. This is intended to keep the high-value late
  planner surface while backing off only after the local runtime shows timeout
  risk;
- slow cooldown `900ms x5` did not trigger any slow-call/cooldown counter in
  the profile; the conditional bounded elapsed sum was only `21520ms` over
  `162` used calls, but the run still dropped to `4073` and reported `174`
  timeout-like entry timing overages in the wrapper metrics. This means the
  problem is not a few isolated slow conditional calls;
- added a default-off final-close subset filter for the conditional branch. It
  temporarily filters huge bounded candidates to agents on a final leg within
  `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_FILTER_DISTANCE`;
- final-close filter `8` over-filtered the planner surface: it saw `1018368`
  candidate entries but kept only `568`, scored `3946`, and produced `333`
  timeout-like entry timing overages. It also reduced scheduler kept tasks to
  `6121`, below the default reference `6488`;
- added a local-neighborhood extension for the final-close filter. It can keep
  frontier agents within
  `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_NEIGHBOR_RADIUS` of a
  final-close requester or its target, and can cap the resulting subset with
  `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_FILTER_MAX_KEPT`;
- final-close `8` plus radius `2` without a cap was stopped early after the
  window produced `3.15s` and `8.44s` planner spikes. The neighborhood can grow
  into an unsafe bounded call;
- final-close `8`, radius `2`, max-kept `128`, window `6000-6500`, and slow
  cooldown `900ms x1000` controlled runtime (`plannerTimeMaxSec=1.16657`,
  timeout-like entry overages `2`) but scored only `3758`. The profile showed
  only `3` conditional bounded uses, `12` final-close requester kept, and `0`
  neighbor kept. This confirms the Manhattan radius proxy is not capturing the
  real blocker/yield neighborhood;
- added a dependency-depth filter that tries to keep the occupied next cell of
  each final-close requester. With `dependency_depth=1`, the run scored `4048`
  with `31` timeout-like entry overages. Profile still showed
  `dependency_kept=0`, so most useful blocking is created by dynamic reservation
  order, not static occupancy before the bounded pass;
- added a conditional priority-first ordering that executes final-close
  requesters before the rest of the bounded frontier. The same narrow window
  improved from `4048` to `4198` and raised scheduler kept from `6223` to
  `6374`, while reducing overages from `31` to `14`. This is a real signal, but
  it still misses the protected default reference `4312` and is not admissible;
- added dynamic final-close blocked diagnostics and a default-off blocked turn
  retry. The retry attempts a non-forward guided turn when a final-close
  forward action is blocked by a dynamic reservation. In the priority-first
  narrow-window run, diagnostics saw `23` final-close dynamic blocked events,
  all reserved/occupied, but retry `attempts=0` and `applied=0`; the remaining
  blocked cases were outside the configured retry start window, and most
  in-window blockers were already handled by existing yield logic. Score fell
  to `3920`, so this is not a viable fix;
- added a default-off final-close blocked wait-defer gate. It runs before local
  blocker-yield logic and can convert a small number of dynamically blocked
  final-close forward moves into waits, to avoid disrupting other agents for
  the last few cells. In the same narrow-window priority-first run it used `2`
  conditional bounded calls, applied `6` wait defers, and improved over the
  priority-only branch (`4259` vs `4198`). It still missed the default
  reference (`4312`) and increased timeout-like overages to `34`, with
  `plannerTimeMaxSec=4.36802`, so it remains default-off and below the hard
  gate;
- added `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_MAX_USES` as a default-off
  hard cap on successful conditional bounded calls. With wait-defer and
  `MAX_USES=1`, runtime improved (`9` overages, `plannerTimeMaxSec=1.8213`),
  but the score collapsed to `3945` and scheduler kept only `6121` tasks. The
  second conditional call is costly, but simply removing it also removes the
  useful assignment/planner rhythm; do not use max-uses as a standalone
  promotion gate;
- retested the wait-defer branch with conditional-only active-cap overrides.
  Cap `384` is the best local branch so far: score `4286`, `13` overages,
  `6462` assigned tasks, `5` conditional uses, and
  `plannerTimeMaxSec=2.23669`. It still misses the `4312` protected default
  and remains below the hard gate. Cap `352` reduces runtime (`4` overages,
  `plannerTimeMaxSec=1.36507`) but destroys the assignment surface
  (`6115` kept, score `3939`). Cap `400` also stays below cap `384`
  (`4272`, `19` overages, `6448` kept). Stop this scalar cap sweep: cap `384`
  is a useful diagnostic point, not a promotable default;
- min opened-wait `1` produced one strong positive probe when combined with
  cap `384`, final-close filter `8`, dependency depth `1`, max-kept `128`,
  priority-first, and wait-defer enabled: score `4399`, zero entry overages,
  `6575` assigned tasks, and planner max under `0.9s`. However, the promoted
  default repro on the same binary and same GPU policy scored only `4211` with
  zero entry overages, `6387` assigned tasks, and the same `7` bounded planner
  invocations. The branch is therefore not stable enough to become the unique
  submission path. Keep it explicit/default-off until repeated runs or a
  deterministic predictor explain the assignment-surface swing;
- after reverting the promotion, the submission path keeps
  `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_ENABLE` default-off. A GPU0 short
  guard run with the default path scored `540 @1000` with zero entry timeouts,
  confirming the rejected late branch is not accidentally active on short
  horizons;
- added deterministic late-selection fingerprints to the default-off
  `LORR_HUGE_COMPLETION_LATE_SELECTION_DIAGNOSTICS_ENABLE` path:
  candidate input fingerprint, selected task fingerprint, selected target
  fingerprint, and selected score fingerprint. This is for separating three
  failure modes in repeated `4399` vs `4211` probes: changed task candidate
  surface, changed selected task set, or unchanged selection followed by
  planner/executor divergence. Smoke artifact:
  `local/benchmarks/iron_late_selection_fp_smoke_20260428/`;
- a focused `@6500` fingerprint comparison shows the explicit late bounded
  branch is strongly positive at the cutoff (`4113` vs default `3692`) with zero
  entry overages and `+420` assigned tasks. The fingerprints diverge as early
  as timestep `5900`, before the `6000` conditional bounded window starts,
  which means the observed branch is sensitive to assignment/planner cadence,
  not just the bounded call itself. A default-path `AGE_CREDIT_DIVISOR=64`
  reverse probe scored only `3424`, so simply weakening old-task priority is
  not the fix;
- added a narrower default-off scheduler probe:
  `LORR_HUGE_COMPLETION_LATE_OLD_LONG_PENALTY_ENABLE`. It penalizes only
  late-stage iron completion candidates that are both old and still have high
  remaining Manhattan cost. With start `5900`, min age `4000`, min remaining
  `800`, weight `192`, and max `512`, it affected a large candidate surface
  (`305875` penalized candidates over `45` enabled selector calls) but scored
  only `3699 @6500`, just `+7` over the default fingerprint run. This is too
  weak/noisy to promote and confirms that the missing signal is not merely
  "avoid old long tasks";
- added start/end gates to the existing default-off GPU guided completion
  refine/reject path:
  `LORR_HUGE_COMPLETION_GUIDED_REFINE_START_TIMESTEP`,
  `LORR_HUGE_COMPLETION_GUIDED_REFINE_END_TIMESTEP`,
  `LORR_HUGE_COMPLETION_GUIDED_REJECT_START_TIMESTEP`, and
  `LORR_HUGE_COMPLETION_GUIDED_REJECT_END_TIMESTEP`. A late-only guided reject
  run over `5900-6600` rejected `94` candidates, but scored only `3477 @6500`
  and introduced `117` entry overages. This rejects scheduler-side guided
  reject as a direct replacement for the late bounded signal;
- current-code repro rejects mid-horizon conditional bounded as a default.
  After a temporary default-on probe scored `3881 @6500` with zero overages
  but one slow conditional bounded call (`4168ms`), exact explicit repro scored
  only `3763 @6500` with `9` overages. A dynamic final-close blocked-filter
  probe (`LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_REQUIRE_BLOCKED=1`)
  scored `3904 @6500`, but all `122` close candidates were rejected as not
  current-occupancy blocked and no conditional bounded call was used. The
  decisive control is `LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_ENABLE=0`,
  which scored `3996 @6500`, zero overages, `6171` assigned tasks, and
  `plannerTimeMaxSec=0.825637`. Keep conditional bounded default-off; preserve
  `FINAL_CLOSE_REQUIRE_BLOCKED` only as a diagnostic/default-off probe;
- artifacts:
  `local/benchmarks/iron_late_selection_fp_compare_20260428/`;
  `local/benchmarks/iron_late_old_long_penalty_20260428/`;
  `local/benchmarks/iron_late_guided_scheduler_20260428/`;
  `local/benchmarks/iron_mid_horizon_default_20260428/`;
  `local/benchmarks/iron_explicit_rerun_20260428/`;
  `local/benchmarks/iron_require_blocked_filter_20260428/`;
  `local/benchmarks/iron_disable_conditional_20260428/`;
- do not continue scalar cap/interval/horizon/opened-wait sweeps. The remaining
  viable path is not a simple final-close-only, Manhattan-neighborhood, or
  static-occupancy dependency subset. The next useful branch should use dynamic
  reservation-order information before actions are committed: either construct
  the final-close subset from predicted reservation conflicts before the pass
  starts, or add a post-run diagnostic that learns which of the `~160` late
  calls actually created downstream completions.

Hard gates:

- all local tests must use GPU0:
  `CUDA_VISIBLE_DEVICES=0 LORR_BENCH_DEFAULT_VISIBLE_GPU=0`;
- benchmark env must include the combined iron path when testing this branch:
  `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=iron_harvest`,
  `LORR_COMBINED_PLANNER_ENABLE=1`,
  `LORR_COMBINED_SCHEDULER_ENABLE=1`,
  `LORR_IRON_HARVEST_EXPERIMENTAL_PLANNER_ENABLE=1`, and
  `LORR_IRON_HARVEST_EXPERIMENTAL_SCHEDULER_ENABLE=1`;
- no candidate becomes default unless it clears the current protected local
  gates and improves or restores the official `iron` hard gate.

## Iron Guidance RHPP 架构 v0 2026-04-28

本次不再继续 scalar cap、interval、horizon、opened-wait 级别微调，先把
`iron` 默认入口切到一条可独立演进的架构线：

- 新增 runtime 架构门：
  `LORR_IRON_GUIDANCE_RHPP_ARCHITECTURE_ENABLE`，iron 默认开启，可显式置
  `0` 回退；
- planner 侧：架构入口默认允许 iron combined planner 通过官方 guard，并把
  huge safe-wait 的 bounded phase 作为 rolling-horizon PP v0 入口。
  默认 window 仍为 `50`，由
  `LORR_IRON_GUIDANCE_RHPP_ROLLING_HORIZON_WINDOW` 控制，避免在未验证前把
  官方路径变成新的窗口参数实验；
- scheduler 侧：架构入口默认允许 iron combined scheduler 通过官方 guard，并
  默认启用 congestion-aware assignment / iron completion congestion task
  score。权重由
  `LORR_IRON_GUIDANCE_RHPP_ASSIGNMENT_CONGESTION_WEIGHT` 控制，默认 `1`。
  completion-level 粗粒度 congestion 在
  `LORR_IRON_GUIDANCE_RHPP_COMPLETION_CONGESTION_START_TIMESTEP` 后启用，默认
  `0`。`1000` start gate 在 `@1000` 出现 `527` 且 `9` 个 entry timeout，
  未过门槛，只保留为显式候选；
- guidance graph 侧：新增 `scripts/architecture/iron_guidance_rhpp_plan.py`，
  统一生成 `local/architecture/iron_guidance_rhpp_v0/` 下的 topology-only
  guidance graph 和架构配置。该脚本先复用现有
  `scripts/build_guidance_graph.py`，后续 replay/leaderboard 学到的边流量或
  禁行偏置都落到同一目录，不再散落为单独脚本实验。topology-only iron
  guidance 全量 JSON 约 635MB，只作为本地可再生资产，不纳入提交。

验证顺序：

1. 先跑编译与 profile/guardrail 单测，确认默认 iron 能进入
   `iron_guidance_rhpp_v0` profile 计数；
2. GPU0 跑 `iron @1000`：架构默认 vs
   `LORR_IRON_GUIDANCE_RHPP_ARCHITECTURE_ENABLE=0` baseline；
3. 只有 @1000 不劣化，才跑 @3000/@5000；若任一节点劣于 baseline，先关闭
   架构默认，只保留脚本和 runtime profile 作为后续大改分支。

2026-04-28 GPU0 gate results:

| Case | Horizon | Finished | Timeout | Notes |
|---|---:|---:|---:|---|
| `architecture-off` | `1000` | `223` | `0` | default planner/scheduler guard path |
| `iron_guidance_rhpp_v0` | `1000` | `539` | `0` | new default route; combined scheduler/planner active |
| `architecture-off` | `3000` | `358` | `0` | default planner/scheduler guard path |
| `iron_guidance_rhpp_v0` | `3000` | `2157` | `0` | new default route; validates architecture entry |
| `ROLLING_HORIZON_WINDOW=1000` | `1000` | failed | `0` | exit `139`; do not promote full-window bounded |
| `BOUNDED_CONDITIONAL_EXTENSION_ENABLE=1` | `1000` | `517` | `0` | more bounded calls but worse than default |
| `IRON_CONGESTION_TASK_SCORE=0` | `1000` | `537` | `0` | iron task-score is slightly positive |
| `COMPLETION_CONGESTION_AWARE=0` | `1000` | `545` | `0` | short-horizon positive only |
| `COMPLETION_CONGESTION_AWARE=0` | `3000` | `2016` | `0` | mid-horizon regression; keep default on |
| `COMPLETION_CONGESTION_START=1000` | `1000` | `527` | `9` | rejected due entry timeouts |
| default regression after start-gate rollback | `1000` | `542` | `0` | stable; start default remains `0` |
| default before fallback repair gate | `1000` | `539` | `0` | commit `f5e05c2`, bounded fallback expires 93 times |
| safe-forward fallback repair probe | `1000` | `540` | `0` | `LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_SAFE_FORWARD_REPAIR_ENABLE=1`; signal is real but small |
| architecture fallback repair default-on probe | `1000` | `541` | `0` | memory OK, peak RSS about 1.2GiB |
| architecture fallback repair default-on probe | `3000` | `2037` | `0` | rejected; below protected architecture default `2157` |
| bounded-window subset repair H=3 | `1000` | `532` | `5` | rejected; extra local subset solver work causes planner timeouts |
| bounded-window subset repair H=1 | `1000` | `539` | `0` | not better than protected default; keep default-off diagnostic only |
| current default recheck | `1000` | `539` | `0` | GPU0, memory hard gate 128GiB, peak RSS about 1.1GiB |
| active cap switch timestep 500 | `1000` | `538` | `0` | historical `542` no longer reproduces on current architecture |
| completion turnover reserve default params | `1000` | `537` | `0` | rejected; short-task reserve disrupts continuity |
| completion turnover reserve narrow params | `1000` | `535` | `0` | rejected; lower reserve budget / tighter thresholds are still worse |
| chain continuity credit | `1000` | `541` | `0` | default-off; positive vs current default `539`, below hard best `542` |
| chain continuity credit | `3000` | `2174` | `0` | positive vs protected architecture default `2157`, but not enough to promote globally |
| chain continuity credit | `5000` | `2647` | `0` | rejected; severe long-horizon regression |
| chain continuity credit weight 16 | `1000` | `540` | `0` | rejected; stronger credit over-biases task selection |
| chain continuity start 0 | `1000` | `538` | `0` | rejected; early continuity disrupts initial spread |
| no completion congestion + chain continuity | `1000` | `548` | `0` | positive; exceeds prior short-window `545` no-congestion result |
| no completion congestion + chain continuity | `3000` | `2189` | `0` | positive vs architecture default `2157`; validates short/mid horizon candidate |
| no completion congestion + chain continuity | `5000` | `3495` | `0` | rejected for long horizon; below protected long-window results |
| staged no congestion/chain until 3000 | `5000` | `3412` | `0` | rejected; restoring congestion after 3000 does not recover tail |
| auto short/mid default, no congestion + chain for `simulation_time_limit <= 3000` | `1000` | `549` | `0` | initial replay looked strong |
| auto short/mid default, no congestion + chain for `simulation_time_limit <= 3000` | `3000` | `2004` | `0` | rejected; did not reproduce the explicit `2189` and loses to protected default |
| auto short-only default, no congestion + chain for `simulation_time_limit <= 1000` | `3000` | `2191` | `0` | protection restored; completion congestion stays enabled |
| auto short-only default, no congestion + chain for `simulation_time_limit <= 1000` | `1000` | `544` | `0` | promoted as narrow short-horizon default; peak RSS about 1.2GiB |
| active cap horizon bucket from `simulation_time_limit` | `3000` | `2135` | `0` | rejected; below `2191` gate despite intended no-op for 3000 bucket |
| active cap horizon bucket from `simulation_time_limit`, narrowed to `>=4000` only | `3000` | `2124` | `0` | rejected; still below gate, do not change cap phase selector |
| short-only early active-task cap `832` | `1000` | `544` | `0` | rejected; no gain over retained short-only default |
| finish diversity reserve | `1000` | `545` | `0` | weak short-horizon positive signal only |
| finish diversity reserve | `3000` | `1465` | `0` | rejected; severe mid-horizon regression, assigned/kept dropped to `3509` |
| region-limited assignment, explicit opt-in | `1000` | `549` | `0` | positive but not reproducible as an automatic default |
| region-limited assignment, explicit opt-in | `3000` | `2167` | `0` | rejected globally; below protected `2191`, peak RSS about 1.9GiB |
| region-limited assignment, attempted short-horizon automatic default | `1000` | `544` | `0` | rejected; did not reproduce explicit opt-in gain |
| region-limited assignment, attempted short-horizon automatic default | `3000` | `1759` | `0` | rejected; severe regression, default enable was reverted |
| default after region-limited revert | `1000` | `547` | `0` | region-limited inactive; short-horizon default remains healthy |
| default after region-limited revert | `3000` | `2056` | `0` | below protected `2191`; current worktree needs reproducibility recovery |
| no completion congestion + chain continuity rerun | `3000` | `1929` | `1` | failed to reproduce earlier `2189`; reject as unreliable |
| chain continuity credit rerun | `3000` | `2030` | `0` | failed to reproduce earlier `2174`; do not promote |
| clean-build source recovery | `1000` | `535` | `0` | clean `build_repro_clean`; short horizon still below prior short-only variants |
| clean-build source recovery | `3000` | `2204` | `0` | clean `build_repro_clean`; exceeds prior `2191` protected target, peak RSS about 1.9GiB |
| clean short-horizon congestion gate | `1000` | `546` | `0` | disables completion congestion until timestep `1000` only when `simulation_time_limit <= 1000`; peak RSS about 1.2GiB |
| clean short-horizon congestion gate | `3000` | `2215` | `0` | passes clean medium gate and stays above recovered `2204`; peak RSS about 1.9GiB |
| clean horizon-aware cap restore | `1000` | `544` | `0` | retains short congestion gate; no memory issue, peak RSS about 1.2GiB |
| clean horizon-aware cap restore | `3000` | `2200` | `0` | short/mid staged cap path should be behaviorally unchanged; slight local variance, still above `2191` historical protection |
| clean horizon-aware cap restore | `5000` | `3894` | `0` | restores true simulation-horizon cap bucket: very-long `2048 -> 2176 @4000`; beats prior `3832` protected long gate, peak RSS about 2.3GiB |
| horizon-aware cap + switch500 env override | `1000` | `549` | `0` | pure env probe `LORR_HUGE_ACTIVE_TASK_CAP_SWITCH_TIMESTEP=500`; peak RSS about 1.3GiB |
| horizon-aware cap + switch500 env override | `3000` | `2223` | `0` | positive vs horizon-aware default `2200`; peak RSS about 1.7GiB |
| horizon-aware cap + switch500 source default | `1000` | `545` | `0` | default repeat after changing source default to `500`; remains above horizon-aware `544`, peak RSS about 1.3GiB |
| horizon-aware cap + switch500 source default | `3000` | `2351` | `0` | default repeat; recovers the strong mid-horizon signal while `@5000` is protected by very-long horizon routing |
| horizon-aware cap + switch400 env override | `1000` | `547` | `0` | short-window acceptable but below best `early768` path |
| horizon-aware cap + switch400 env override | `3000` | `2212` | `0` | rejected; lower than switch500 source default `2351` |
| horizon-aware cap + early768 switch500 env override | `1000` | `550` | `0` | raises early staged cap from `704` to `768`; current short-window best |
| horizon-aware cap + early768 switch500 env override | `3000` | `2359` | `0` | positive vs switch500 source default `2351`; peak RSS about 2.0GiB |
| horizon-aware cap + early768 switch500 source default | `1000` | `549` | `0` | source repeat after promoting `early_cap=768`; peak RSS about 1.3GiB |
| horizon-aware cap + early832 switch500 env override | `1000` | `544` | `0` | rejected; higher early cap overfills short-window task pool |
| horizon-aware cap + early736 switch500 env override | `1000` | `547` | `0` | rejected; lower than retained `early768` default |
| horizon-aware cap + early768 staged2176 env override | `3000` | `2410` | `0` | strong medium signal, but requires short-window protection before defaulting |
| horizon-aware cap + early768 staged2176 env override | `1000` | `548` | `0` | below retained short source default `549/550`; do not globally promote |
| horizon-aware cap + early768 staged2112 env override | `3000` | `2367` | `0` | weaker than staged2176 and only slightly above retained 2048 default |
| attempted horizon-gated staged2176 source default | `1000` | `543` | `0` | rejected and reverted; source gate did not protect short-window reproducibly |
| current retained source default recheck | `3000` | `2378` | `0` | `early768/switch500/staged2048`; clean build, peak RSS about 1.9GiB |
| attempted explicit `simulationTime>=3000` staged2176 source default | `1000` | `547` | `0` | first short guard; below retained short best |
| attempted explicit `simulationTime>=3000` staged2176 source default repeat | `1000` | `546` | `0` | repeat confirms short guard does not clear hard threshold; reverted |
| attempted explicit `simulationTime>=3000` staged2176 source default | `3000` | `2411` | `0` | strong medium signal, but rejected because short guard failed |
| long-run threshold 3000 env override | `3000` | `2641` | `0` | very strong medium signal; switches `@3000` to long cap `2304` from timestep 0 |
| long-run threshold 3000 env override | `4000` | `3370` | `0` | protects 4000 proxy; peak RSS about 2.1GiB |
| long-run threshold 3000 source default | `3000` | `2642` | `0` | source repeat reproduces env signal, peak RSS about 1.9GiB |
| long-run threshold 3000 source default | `1000` | `547` | `0` | first short guard below retained short best |
| long-run threshold 3000 source default repeat | `1000` | `544` | `0` | rejected and reverted; short hard gate failed |
| switch450 env override | `1000` | `550` | `0` | positive env probe, but source default did not reproduce |
| switch450 env override | `3000` | `2381` | `0` | slightly above retained default recheck, but below stronger medium opt-ins |
| switch450 source default | `1000` | `544` | `0` | rejected and reverted; failed short hard gate |
| very-long second tail 2304 from 4500 | `5000` | `3838` | `0` | rejected; below retained very-long default `3894`, peak RSS about 2.3GiB |
| short congestion disable-until 500 | `1000` | `549` | `0` | ties retained short default; no promotion |
| short congestion disable-until 750 | `1000` | `547` | `0` | rejected; below retained short default |
| very-long tail cap 2160 | `5000` | `3785` | `0` | rejected; below retained `2176` tail default, peak RSS about 2.2GiB |
| very-long full cap 2176 | `5000` | `3868` | `0` | rejected; starting `2176` from timestep 0 is worse than retained `2048 -> 2176 @4000` |
| very-long cap 2080 then tail 2176 | `5000` | `3638` | `0` | rejected; worse than retained very-long base `2048`, peak RSS about 2.1GiB |
| very-long tail start 3900 | `5000` | `3480` | `0` | rejected; even 100 ticks earlier than `4000` over-opens the tail |
| very-long cap 2016 then tail 2176 | `5000` | `3713` | `0` | rejected; lower base cap also loses to retained `2048`, peak RSS about 2.1GiB |
| deterministic PIBT tie-break opt-in | `1000` | `547` | `0` | rejected as default; useful diagnostic for `rand()` tie-break sensitivity only |
| PIBT per-plan rand reset opt-in | `1000` | `551` | `0` | positive short proxy, but requires medium gate |
| PIBT per-plan rand reset opt-in | `3000` | `2330` | `0` | rejected as default; below retained `2359`, peak RSS about 1.8GiB |
| PIBT reset + long-run threshold 3000 env combo | `3000` | `2579` | `0` | strong medium signal, but needs short/long source gates |
| PIBT reset + long-run threshold 3000 env combo | `1000` | `548` | `0` | below retained short gate; do not global-enable |
| attempted source horizon split reset + threshold3000 | `1000` | `550` | `0` | short gate passes after reset is limited to short and medium horizons |
| attempted source horizon split reset + threshold3000 | `3000` | `2623` | `0` | strong medium source signal |
| attempted source horizon split reset + threshold3000 | `5000` | `3712` | `0` | rejected; below retained very-long gate `3894`, peak RSS about 2.1GiB |
| reset-all very-long check | `5000` | `3680` | `0` | rejected; per-plan reset also hurts very-long |
| very-long full cap 2176 on current branch | `5000` | `3099` | `0` | rejected; much worse than current/default tail shape |
| no very-long tail on current branch | `5000` | `3475` | `0` | rejected; disabling the `2176 @4000` tail is worse |
| current source after reverting failed planner defaults | `5000` | `3675` | `0` | still below retained `3894`; treat very-long recovery as next P0 |
| current second tail `2304 @4500` | `5000` | `3729` | `0` | improves current default but remains below retained `3894` |
| current tail cap `2304 @4000` | `5000` | `3779` | `0` | best simple tail-cap probe so far; still below retained hard gate |
| current tail cap `2368 @4000` | `5000` | `3704` | `0` | rejected; over-opens tail relative to `2304` |
| current tail `2304 @4000 -> 2176 @4500` | `5000` | `3792` | `0` | best current tail-shape probe, but still below retained hard gate |
| current tail `2304 @4000 -> 2048 @4500` | `5000` | `3510` | `0` | rejected; over-constricts final tail |
| current base `2112` + tail `2304 -> 2176` | `5000` | `3727` | `0` | rejected; mid-run cap increase weakens later rhythm |

Interpretation:

- the architecture switch is now justified by both `@1000` and `@3000`; the
  old guard path is no longer a competitive iron baseline on the public
  example;
- safe-forward default-fallback repair is not promoted to default despite the
  short-horizon gain. It regresses `@3000`, so it remains an explicit
  architecture candidate under
  `LORR_IRON_GUIDANCE_RHPP_DEFAULT_FALLBACK_SAFE_FORWARD_REPAIR=1` or the older
  `LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_SAFE_FORWARD_REPAIR_ENABLE=1` gate;
- bounded-window subset repair after `DefaultPlanner` fallback is also not
  promoted. `H=3` is too expensive and creates entry timeouts; `H=1` removes the
  timeout but only restores the default `@1000` score. The diagnostic hook stays
  default-off under `LORR_IRON_BOUNDED_WINDOW_SUBSET_REPAIR_ENABLE=1`;
- naive full rolling window is unsafe. The crash happens near the end of the
  run after 100 bounded invocations, so future RHPP work must use a bounded
  admission gate and not just raise max timestep;
- completion congestion is a useful medium-horizon signal. Keep it enabled from
  timestep `0` for `simulation_time_limit > 1000`; only the short public proxy
  (`<=1000`) now disables it by default, and the explicit start/disable gates
  remain diagnostic overrides;
- the historic `704->2048 @ switch500` active-cap result is not portable to the
  current architecture baseline. Do not restore it blindly; the current public
  `@1000` gate prefers the existing switch at `750`;
- scheduler-side "short completion turnover" reserve is also rejected. The
  wide and narrow variants both lose points, which means the bottleneck is not
  simply a shortage of short tasks entering the assignment pool. Future
  scheduler work should preserve useful task-chain continuity and agent
  alignment, not just bias toward low pickup/remaining costs;
- task-chain continuity is a real but narrow signal. It improves `@1000`, but
  chain-only collapses at `@5000`, and the first auto short/mid promotion
  (`simulation_time_limit <= 3000`) regressed `@3000` to `2004`. The retained
  default is therefore horizon-gated to `simulation_time_limit <= 1000` only:
  completion congestion is disabled until `1000`, chain continuity runs in its
  normal late window, and `@3000`/longer horizons stay on the protected
  congestion-aware path. The gate uses a compile-time compatibility probe for
  `SharedEnvironment::simulation_time_limit`; older official headers without
  the field fall back to the old default behavior;
- active-task cap phase selection must stay on the existing observed-timestep
  implementation for now. Replacing the phase selector with
  `simulation_time_limit` looked aligned with older notes, but it regressed the
  `@3000` public gate twice (`2135` and `2124`). Also reject short-only
  `early_cap=832`: under the current chain/no-congestion short path it only
  ties the retained `544 @1000` result and worsens bounded-planner actionful
  counters;
- finish diversity reserve is rejected despite a `+1` short-horizon signal.
  The `@3000` run collapsed to `1465` and reduced assignment kept/assigned to
  `3509`, so this mechanism starves the mid-horizon task pool instead of
  improving tail flow;
- region-limited assignment remains explicit-only. The opt-in run improved
  `@1000` to `549`, but global enablement loses the `@3000` gate
  (`2167 < 2191`) and the attempted short-horizon automatic default did not
  reproduce the gain (`544 @1000`) while also causing a severe `@3000`
  regression (`1759`). Do not default-enable this path until the trigger is
  made strictly local and passes both gates in no-env validation;
- the latest reruns show that several previously positive `@3000` scheduler
  candidates are not currently reproducible. The no-env default after reverting
  region-limited assignment is `2056`, no-congestion+chain reruns at `1929`
  with an entry timeout, and chain-only reruns at `2030`. Treat `2191` as a
  protected historical target, but do not stack new scheduler heuristics on
  this worktree until the exact historical interface is recovered and
  revalidated;
- after removing failed experiment code from the default source path and using
  a clean build directory, the same source recovers to `2204 @3000` with no
  timeouts. Existing incremental `build/` results around `2056` are therefore
  not a valid gate for official submissions. Future local gates should rebuild
  from a clean directory or prove that incremental artifacts reproduce the
  clean score before applying a hard reject;
- the clean short-horizon congestion gate is currently retained. It recovers
  most of the short-window loss (`535 -> 546 @1000`) while also passing the
  medium gate (`2204 -> 2215 @3000`) under GPU0 and the 128GiB memory hard
  limit. The change is deliberately narrower than the rejected chain/region
  branches: GPU/planner paths are untouched, and the extra behavior is limited
  to iron profiles whose horizon resolves to `<=1000`. Newer local headers use
  `SharedEnvironment::simulation_time_limit`; older official headers without
  that field fall back to parsing `--simulationTime`/`-s` from
  `/proc/self/cmdline`, avoiding the previous official compile failure mode;
- restore the long-horizon active-task-cap split to use the resolved
  simulation horizon for branch selection. The previous source path used the
  observed timestep for `long_run`/`very_long_run`, so `@5000` spent its first
  `4000` ticks on the short/mid staged cap instead of the protected very-long
  bucket. The restored logic keeps `@1000/@3000` on the staged path, but makes
  `simulationTime >= 5000` start at cap `2048` and switch to `2176` at timestep
  `4000`. The clean `@5000` gate improves to `3894`, exceeding the earlier
  `3832` protected long-horizon run while staying well below the 128GiB memory
  cap;
- after restoring horizon-aware cap routing, promote the short/mid staged
  switch from timestep `750` to `500`. This was previously rejected because the
  non-split `@5000` path regressed, but `simulationTime >= 5000` now bypasses
  the staged switch entirely and uses the protected very-long cap bucket. The
  source-default repeat reaches `545 @1000` and `2351 @3000` with no timeout,
  so the shorter staged window is now a net positive for public short/mid
  proxies without weakening the long-horizon interface;
- reject a further switch advance to timestep `400`: it keeps the short window
  reasonable (`547 @1000`) but loses the medium gate (`2212 @3000`). The
  current staged timing optimum is therefore around `500`, not a monotonic
  earlier switch;
- promote the iron early staged cap from `704` to `768`. With the `500`
  switch, the env probe reaches `550 @1000` and `2359 @3000`, both above the
  current source-default gates, and the source repeat confirms `549 @1000`.
  This cap is only used before the staged switch for `simulationTime < 4000`;
  `@5000+` remains on the very-long horizon bucket and does not read this
  early cap;
- reject nearby early caps `736` and `832`: `736` underuses the short initial
  task pool (`547 @1000`), while `832` overfills it and falls to `544 @1000`.
  The useful early-cap region is narrow around `768`;
- keep staged late cap `2176` as an opt-in diagnostic, not a source default.
  It improves the medium proxy to `2410 @3000`, but the short-window gate falls
  to `548 @1000`, and an attempted source-level horizon gate still reproduced
  only `543 @1000`. Until that short-window protection is deterministic, the
  unique submission interface keeps staged late at `2048`;
- a narrower source gate for staged late `2176` (`simulationTime>=3000 &&
  <4000`) reproduces the medium gain (`2411 @3000`) but still fails the short
  hard gate on two repeats (`547`, `546`). This means the medium gain is real,
  but the current runtime horizon signal / stochastic short proxy is not safe
  enough to promote it under the protected single default interface. Keep this
  as a future per-hidden-instance candidate only if official labels expose a
  reliable medium-horizon bucket;
- lowering the long-run threshold to `3000` is the strongest medium-horizon
  signal found in this round (`2641/2642 @3000`) and keeps the `@4000` proxy
  healthy (`3370`). It is still not promoted because the source-default short
  guard repeats at only `547` and `544 @1000`, below the retained short
  protection band. Keep it as the primary opt-in candidate for a confirmed
  medium-horizon iron instance, but do not use it in the single default
  interface;
- reject `switch450` despite a good env probe (`550 @1000`, `2381 @3000`).
  The source-default repeat falls to `544 @1000`, so it fails the same hard
  short gate as the stronger medium-horizon candidates. Keep the default
  switch at `500`;
- reject a very-late second-tail cap raise (`2304` from timestep `4500`) for
  very-long iron. It scores `3838 @5000`, below the retained
  `2048 -> 2176 @4000` default (`3894`). The late tail bottleneck is not fixed
  by adding more active-task capacity after `4500`; keep second-tail disabled;
- keep the short-horizon completion-congestion disable window at the retained
  `1000` default. Shorter windows do not improve the protected public proxy:
  `disable_until=500` only ties `549 @1000`, and `disable_until=750` falls to
  `547`. The short proxy still prefers full-window deactivation over partial
  reactivation;
- reject very-long tail cap `2160`: it scores `3785 @5000`, below the retained
  `2176` tail default. Together with earlier `2112/2240/2304/2432` tests, this
  keeps `2176 @ timestep 4000` as the narrow local optimum for the public
  very-long proxy;
- reject full-run very-long cap `2176`: it reaches `3868 @5000`, below the
  retained staged very-long default. The first `4000` ticks still benefit from
  the lower `2048` cap; only the final `4000-5000` interval should use `2176`;
- reject very-long base cap `2080` with the same `2176` tail: it drops to
  `3638 @5000`. Stop this cap axis; the retained very-long shape remains
  `2048` before timestep `4000`, then `2176`;
- reject very-long tail start `3900`: it drops sharply to `3480 @5000`. This
  confirms that the public proxy is sensitive to early tail release; keep the
  transition exactly at timestep `4000`;
- reject very-long base cap `2016`: it scores `3713 @5000`. With both `2016`
  and `2080` below the retained result, stop the very-long base-cap sweep and
  keep `2048` before timestep `4000`;
- reject the deterministic PIBT tie-break interface. It scored only
  `547 @1000`, and keeping a default-off branch in the PIBT successor loop adds
  risk without a protected default benefit. Future reproducibility work should
  avoid adding per-successor environment checks or branch-heavy diagnostics to
  the default planner hot path;
- reject standalone per-plan `rand()` reset as a global default. It improves
  the public short proxy to `551 @1000`, but fails the medium gate at
  `2330 @3000` versus the retained `2359`;
- the most promising medium-horizon structure is the combination of per-plan
  reset and `long_run_threshold=3000`: env mode reaches `2579 @3000`, and a
  source horizon split reaches `550 @1000` / `2623 @3000`. It is still not
  applied because the same source branch fails the long gate (`3712 @5000`
  versus retained `3894`). Do not promote this split until very-long protection
  is recovered, or until official labels expose a reliable separate medium-only
  iron instance;
- current very-long probes do not fix the regression: reset-all scores
  `3680 @5000`, full `VERY_LONG=2176` scores `3099`, and disabling the tail
  scores `3475`. The retained very-long policy should remain protected while
  the next work targets why current source no longer reproduces `3894`. After
  reverting the failed planner defaults, current source still scores only
  `3675 @5000`, so the long-horizon bottleneck is not explained by the
  medium-horizon split alone;
- current tail-shape recovery finds a local best at
  `tail=2304 @4000 -> 2176 @4500` (`3792 @5000`). This confirms the immediate
  deficit is late-horizon throughput, but it does not pass the retained hard
  gate (`3894`). Do not promote it by default unless official tests show the
  current branch is judged against the lower local proxy; otherwise continue
  P0 with scheduler/planner rhythm diagnostics rather than more cap sweeps;
- stop the simple very-long cap sweep for now. `2368`, `2048` final contraction,
  and base `2112` all regress relative to the best `2304 -> 2176` shape, so the
  remaining gap is not a scalar capacity problem. Next candidates should
  instrument and compare assignment continuity / completed-task source-dest
  distribution between the historical `3868/3894` runs and current `3675-3792`
  runs;
- the clean recovered source is not short-horizon optimal (`535 @1000`), so the
  next real optimization is a profile/horizon interface split: preserve the
  clean medium-horizon path for `@3000+`, and only admit a separate short proxy
  path if it beats the clean `@1000` gate without reducing the clean `@3000`
  result;
- next structural branch should not add more scalar task penalties, more
  post-fallback local search, or simple short-task reserve logic. Current
  evidence points toward horizon-/instance-specific assignment continuity:
  only very short horizons can disable completion congestion and use task-chain
  continuity by default, while mid/long horizons need a different tail policy
  that preserves high-cap throughput after timestep `3000`.

## 2026-04-28 Assignment-Recovery And Finishability Follow-Up

Setup:

- GPU0 only with the benchmark resource wrapper;
- memory hard gate: `LORR_BENCH_MEMORY_LIMIT_GIB=128`;
- public proxy: `iron-example_10000.json @5000`;
- combined iron scheduler/planner route enabled.

Offline diagnosis from existing JSON/logs:

| run | finished | assigned/kept | completion bins by 500 ticks |
|---|---:|---:|---|
| historical high `verylong2176_full` | `3868` | `6041/6042` | `131,373,601,720,384,366,378,402,266,247` |
| current default after reverting failed planner edits | `3675` | `5847/5847` | `130,368,597,676,363,331,384,356,280,190` |
| current best tail `2304@4000 -> 2176@4500` | `3792` | `5958/5964` | `131,367,596,665,383,342,380,402,323,203` |

Key signal:

- the historical/current score delta is almost exactly the assigned-task delta:
  `6041 - 5847 = 194` assignments versus `3868 - 3675 = 193` completed tasks;
- all finished tasks keep the same assigned/pickup/finish agent in the checked
  traces, so this is not a handoff bug;
- raising late capacity increases assignments but does not reliably convert
  them to completions. The best tail recovers `3500-4500` throughput but still
  misses `4500-5000` and remains below the protected `3894` gate.

New validation:

| branch | horizon | finished | assigned/kept | timeouts | peak RSS |
|---|---:|---:|---:|---:|---:|
| `2176` from start + `2304` tail | `5000` | `3791` | `6089/6091` | `0` | `2.17GiB` |
| `2304@4000 -> 2176@4500` + finishability penalty | `5000` | `3648` | `5821/5821` | `0` | `2.06GiB` |

Artifacts:

- `local/benchmarks/iron_assignment_recovery_20260428/json/iron_verylong2176_tail2304_5000.json`;
- `local/benchmarks/iron_assignment_recovery_20260428/json/iron_tail2304_2176_finishability_5000.json`.

Implementation:

- added a default-off iron-only
  `LORR_HUGE_COMPLETION_FINISHABILITY_PENALTY_*` interface in
  `src/combined_track_scheduler.cpp`;
- the penalty uses known `simulationTime`, current timestep, and
  `pickup_cost + remaining_cost` to penalize candidates that appear unlikely to
  finish before the horizon plus slack;
- default behavior is unchanged because the feature is disabled unless
  `LORR_HUGE_COMPLETION_FINISHABILITY_PENALTY_ENABLE=1`.

Decision:

- reject `2176` from start plus `2304` tail. It restores assignment volume but
  finishes one fewer task than the current best tail and remains far below
  `3894`;
- reject the static finishability penalty. It lowers assigned tasks to `5821`
  and drops score to `3648`, so the scheduler cannot solve this by simply
  preferring tasks whose Manhattan estimate fits the remaining horizon;
- keep the finishability interface default-off as a diagnostic hook only;
- next work should move from scalar scheduler scoring to reservation-order /
  planner-coupled assignment: compare candidate tasks against near-term path
  congestion and committed reservation pressure before admitting them, rather
  than filtering only by static distance or active-task capacity.

## 2026-04-29 Committed-Pressure Scheduler Probe

Goal:

- test a planner-coupled scheduler proxy without requiring the scheduler to own
  the planner reservation table;
- use the current `proposed_schedule`, active task next locations, active task
  finish locations, and current active agent locations as committed-pressure
  bins;
- keep the interface default-off and reject it unless it clears the existing
  `@3000/@5000` gates.

Implementation:

- added a default-off iron-only
  `LORR_HUGE_COMPLETION_COMMITTED_PRESSURE_*` interface in
  `src/combined_track_scheduler.cpp`;
- `select_huge_completion_candidates` now receives `proposed_schedule` and can
  build committed-pressure bins from tasks already in execution;
- when requested, diagnostics report active/opened committed tasks and
  candidate pickup/finish/agent pressure sums in
  `[LORR_HUGE_COMPLETION_SCHEDULER]`;
- default behavior is unchanged unless
  `LORR_HUGE_COMPLETION_COMMITTED_PRESSURE_ENABLE=1`.

Validation on `iron-example_10000.json`, GPU0, 128GiB memory gate:

| branch | horizon | finished | assigned/kept | timeouts | peak RSS |
|---|---:|---:|---:|---:|---:|
| committed-pressure diagnostic, zero weights | `3000` | `2307` | `4346/4346` | `0` | `1.92GiB` |
| committed-pressure soft penalty, start `1500` | `3000` | `2193` | `4236/4236` | `0` | `1.65GiB` |

Diagnostic signal:

- committed-pressure exists and grows sharply after the first large assignment
  waves. In the zero-weight diagnostic run, pressure per kept task rises from
  roughly `3.4k` in the first 50 scheduler samples to `35k-68k` in later
  samples;
- however, using that static pressure as a penalty reduces assigned tasks and
  directly loses score. The soft penalty drops `114` tasks against the
  diagnostic run (`2307 -> 2193`) and is well below the retained medium-horizon
  gates.

Decision:

- reject committed endpoint pressure as a scalar candidate score term;
- keep the committed-pressure interface default-off for diagnostics only;
- do not continue this axis by tuning pickup/finish/agent weights. The failure
  matches the finishability result: static scheduler-only proxies suppress too
  many useful assignments;
- next viable architecture step must use actual planner-side conflict evidence:
  sample/record short horizon blocked-forward causes or reservation-order
  conflicts after planner action selection, then feed only those recurring
  conflict locations back into scheduler scoring. A dense endpoint-pressure
  penalty is too coarse for iron.

## 2026-04-29 Planner-Side Blocked Hotspot Probe

Goal:

- verify whether the next iron branch should target actual short-horizon
  blocked-forward conflicts rather than scheduler-side proxy pressure;
- record only planner-side evidence after action selection: initial blocked
  forward attempts, whether local repair/yield resolved them, blocker status,
  final-leg/opened-wait classification, and coarse spatial bins;
- keep the probe default-off and non-behavioral.

Implementation:

- added a default-off iron-only
  `LORR_IRON_PLANNER_BLOCKED_HOTSPOT_DIAGNOSTICS_ENABLE` interface in
  `src/combined_track_planner_huge_instance_pipeline.cpp`;
- `LORR_IRON_PLANNER_BLOCKED_HOTSPOT_EMIT_EVERY` controls stdout cadence;
- `LORR_IRON_PLANNER_BLOCKED_HOTSPOT_BIN_SIZE` controls coarse map bins;
- when enabled, the planner emits `[LORR_IRON_BLOCKED_HOTSPOT]` rows and profile
  counters for initial blocked, unresolved, resolved-by-repair, reserved,
  reverse-edge, final-leg, and opened-wait counts.

Validation on `iron-example_10000.json @3000`, GPU0, 128GiB memory gate:

| branch | finished | bounded invocations | blocked forward | default fallbacks | timeouts | peak RSS |
|---|---:|---:|---:|---:|---:|---:|
| hotspot diagnostic, emit every 100 | `2317` | `7` | `6` | `293` | `1` | `1.82GiB` |
| hotspot diagnostic, emit every 1 | `2348` | `7` | `6` | `293` | `0` | `1.82GiB` |

Full hotspot summary from the emit-every-1 run:

| metric | count |
|---|---:|
| initial blocked forward attempts | `27` |
| unresolved after local repair/yield | `6` |
| resolved by repair/yield | `21` |
| reserved-location blocks | `27` |
| reverse-edge blocks | `0` |
| occupied target blocks | `27` |
| blocker already action-assigned | `3` |
| blocker unassigned | `24` |
| final-leg requesters | `27` |
| opened-wait requesters | `0` |
| distance to next `>32` | `27` |
| step-0 blocks | `2` |
| later-step blocks | `25` |

Per-cycle signal:

| cycle | timestep | forward | blocked forward | initial blocked | unresolved | resolved |
|---|---:|---:|---:|---:|---:|---:|
| 0 | `0` | `1472` | `0` | `0` | `0` | `0` |
| 1 | `0` | `1338` | `0` | `0` | `0` | `0` |
| 2 | `10` | `977` | `0` | `0` | `0` | `0` |
| 3 | `20` | `798` | `0` | `1` | `0` | `1` |
| 4 | `30` | `1153` | `0` | `7` | `0` | `7` |
| 5 | `40` | `1758` | `2` | `7` | `2` | `5` |
| 6 | `50` | `1923` | `4` | `12` | `4` | `8` |

Decision:

- do not implement a P1 based on blocked-forward/local-repair penalties now.
  The real unresolved blocked-forward count is only `6` by `@3000`, and local
  repair/yield already resolves `21/27` observed initial blocks;
- recurring spatial bins exist, but the event volume is too small to explain
  the large official-score gap;
- the more important planner fact is that bounded iron planning still runs only
  through timestep `50`, then falls back `293` times by `@3000`. Prior bounded
  window-extension tests were negative, so the next branch should not simply
  extend bounded planning;
- move the next optimization back to long-horizon task supply: recover
  historical assigned-task volume without static finishability or pressure
  penalties. Candidate branches should adjust iron-only active task capacity
  by remaining horizon / completion throughput, with hard gates against the
  protected best per-horizon results.

## 2026-04-29 Active-Cap Rhythm Gate

Goal:

- test whether the newly observed task-supply issue can be improved through
  the existing iron active-task cap stages before adding a new adaptive
  controller;
- use current dirty-tree `@1000` as the hard gate, because recent planner and
  scheduler changes shifted the local proxy upward from older documented
  baselines;
- reject any cap direction that fails `@1000`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | timeouts | peak RSS | decision |
|---|---:|---:|---:|---:|---|
| current baseline | `553` | `2589/2589` | `0` | `1.28GiB` | gate |
| `LORR_HUGE_ACTIVE_TASK_CAP_STAGED_LATE=2304` | `546` | `2842/2842` | `0` | `1.31GiB` | reject |
| `LORR_HUGE_ACTIVE_TASK_CAP_STAGED_LATE=1792` | `547` | `2329/2329` | `0` | `1.24GiB` | reject |

Interpretation:

- raising the staged cap increases assignments by `+253` but loses `7`
  finished tasks, so raw task supply still has poor conversion;
- lowering the staged cap removes `260` assignments and also loses `6` tasks,
  so the current cap is not simply too high;
- this rejects single-parameter active-cap tuning. The next architecture branch
  needs admission control based on near-term completion conversion, not a static
  cap.

Next branch:

- add an iron-only, default-off completion-conversion sampler around the
  scheduler: record each selected task's estimated pickup/finish distance,
  first/second leg state, and whether it actually finishes within a short
  horizon window;
- use that sampler to build a hard admission rule for late assignment waves:
  preserve assignment volume, but reserve a configurable slice for tasks whose
  sampled feature bucket has recently converted to completions;
- do not revisit blocked-forward/local-repair or scalar endpoint pressure until
  this conversion evidence is available.

## 2026-04-29 Completion-Conversion Sampler

Implementation:

- added a default-off iron-only sampler in
  `src/combined_track_scheduler.cpp`;
- enable with `LORR_IRON_COMPLETION_CONVERSION_DIAGNOSTICS_ENABLE=1`;
- `LORR_IRON_COMPLETION_CONVERSION_WINDOW` controls the completion window
  (tested at `200`);
- `LORR_IRON_COMPLETION_CONVERSION_EMIT_INTERVAL` controls stdout cadence
  (tested at `100`);
- the sampler records selected candidate task ids, total estimated
  `pickup_cost + remaining_cost`, and whether the task disappears/completes
  before the window expires. It does not alter selection.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | timeouts | peak RSS |
|---|---:|---:|---:|---:|
| conversion diagnostic, window `200` | `544` | `2582/2582` | `0` | `1.29GiB` |

Sampler summary across emitted intervals:

| metric | count |
|---|---:|
| selected samples | `2494` |
| completed within window | `18` |
| expired before completion | `2318` |
| completed bucket `0` (`<=32`) | `5` |
| completed bucket `1` (`<=64`) | `13` |
| expired bucket `2` (`<=128`) | `99` |
| expired bucket `3` (`<=256`) | `369` |
| expired bucket `4` (`<=512`) | `1278` |
| expired bucket `5` (`<=1024`) | `561` |

Interpretation:

- the current scheduler spends most selected-task volume in buckets `4/5`,
  but those buckets almost never convert within a 200-tick near-term window;
- the only short-window completions came from buckets `0/1`;
- this explains why raising active cap produced more assignments but fewer
  completions: the extra volume is not targeted at short-term conversion;
- this sampler is biased toward near-term completion, so it should not become a
  global hard filter. It is useful as a late-wave reserve signal only.

Next branch:

- implement an iron-only, default-off conversion-reserve selector:
  keep the existing global ranking for most of the budget, but after a late
  start timestep reserve a small percentage for tasks in recently converting
  buckets (`0/1` initially);
- hard gate: `@1000` must be at least the current `553` baseline before running
  `@3000`;
- do not reduce total `kept` count. The reserve should reorder selected tasks
  within the existing budget, not suppress assignment volume.

## 2026-04-29 Conversion-Reserve Selector

Implementation:

- added default-off iron-only reserve selector in
  `src/combined_track_scheduler.cpp`;
- enable with `LORR_IRON_COMPLETION_CONVERSION_RESERVE_ENABLE=1`;
- controls:
  - `LORR_IRON_COMPLETION_CONVERSION_RESERVE_START_TIMESTEP`;
  - `LORR_IRON_COMPLETION_CONVERSION_RESERVE_END_TIMESTEP`;
  - `LORR_IRON_COMPLETION_CONVERSION_RESERVE_PCT`;
  - `LORR_IRON_COMPLETION_CONVERSION_RESERVE_MAX_BUCKET`;
  - `LORR_IRON_COMPLETION_CONVERSION_RESERVE_STDOUT`;
- the selector preserves `kept` count and only replaces lower-priority selected
  tasks when enough low total-cost bucket candidates exist outside the initial
  selection.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | replacements | timeouts | peak RSS | decision |
|---|---:|---:|---:|---:|---:|---|
| current baseline | `553` | `2589/2589` | n/a | `0` | `1.28GiB` | gate |
| reserve bucket `<=1`, pct `10`, start `500` | `545` | `2585/2585` | `0` | `0` | `1.27GiB` | reject |
| reserve bucket `<=3`, pct `10`, start `500` | `545` | `2584/2584` | `0` | `0` | `1.28GiB` | reject |

Diagnostics:

- bucket `<=1` had no available candidates after the start gate:
  summed `available=0`, `replacements=0`;
- bucket `<=3` found only `3` available preferred candidates, and all were
  already inside the original selected set:
  summed `available=3`, `preferred_before=3`, `replacements=0`;
- the short-window completion sampler was therefore showing a real conversion
  property, but those useful buckets are not present in late free-task
  candidate pools. Reordering selected tasks cannot create missing near-term
  tasks.

Decision:

- keep conversion-reserve selector default-off as a diagnostic hook only;
- do not continue tuning `RESERVE_PCT` or `MAX_BUCKET`, because the failure is
  candidate availability, not reserve strength;
- next architecture step should be agent-coupled completion admission: instead
  of reserving from free-task candidates, generate/retain tasks from active
  agents' current frontier or recently opened final legs, where near-term
  completion buckets actually exist. This is a larger scheduler/planner handoff
  change and should be developed behind a hard gate.

## 2026-04-29 Agent-Coupled Completion Probe

Implementation:

- added a default-off iron-only active-frontier diagnostic in
  `src/combined_track_scheduler.cpp`;
- enable with
  `LORR_IRON_AGENT_COUPLED_COMPLETION_DIAGNOSTICS_ENABLE=1`;
- cadence controlled by
  `LORR_IRON_AGENT_COUPLED_COMPLETION_EMIT_INTERVAL`;
- emits `[LORR_IRON_AGENT_COUPLED_COMPLETION]` with active/opened/final-leg
  counts, total-cost buckets, and remaining-cost buckets for the free-task
  pool;
- no scheduling behavior changes.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | timeouts | peak RSS | decision |
|---|---:|---:|---:|---:|---|
| agent-coupled diagnostic only | `549` | `2588/2588` | `0` | `1.28GiB` | probe only |

Key diagnostic rows:

| timestep | active | opened | final-leg | total `<=128` | final `<=128` | final `<=256` | free remaining `<=128` |
|---:|---:|---:|---:|---:|---:|---:|---:|
| `100` | `766` | `539` | `539` | `179` | `141` | `443` | `0` |
| `300` | `764` | `747` | `747` | `281` | `281` | `692` | `0` |
| `500` | `764` | `732` | `732` | `352` | `352` | `614` | `0` |
| `700` | `2040` | `1929` | `1929` | `373` | `370` | `537` | `0` |
| `900` | `2036` | `1927` | `1927` | `267` | `266` | `458` | `0/1` sparse |

Interpretation:

- the late free-task pool has almost no low remaining-cost tasks after the
  initial wave, matching the failed conversion-reserve selector;
- active agents do contain hundreds of near-term final-leg opportunities every
  100 ticks, including `~266-370` final-leg tasks with total cost `<=128` in
  the late stage;
- therefore the bottleneck is not free-task candidate ordering. It is a
  scheduler/planner handoff problem: active final-leg work is present but not
  being converted fast enough before new assignments and local movement consume
  capacity.

Next branch:

- implement a default-off iron-only finish shield:
  when active final-leg `total<=128/256` opportunities exceed a threshold,
  temporarily reduce new assignment budget instead of injecting another batch
  of long free tasks;
- first gate: `@1000` must not fall below the current local baseline range
  (`553` reference, observed diagnostic-only `549`) before any `@3000` or
  `@5000`;
- if finish shield does not move completions, shift the same active-frontier
  signal into the planner: prioritize local repair / RHPP selection for
  final-leg active agents rather than changing assignment volume.

## 2026-04-29 Agent-Coupled Finish Shield Trial

Implementation:

- added a default-off iron-only finish shield in
  `src/combined_track_scheduler.cpp`;
- enable with `LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_ENABLE=1`;
- controls:
  - `LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_START_TIMESTEP`;
  - `LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_END_TIMESTEP`;
  - `LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_MAX_TOTAL_COST`;
  - `LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_MIN_FINAL_COUNT`;
  - `LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_RESERVE_PCT`;
  - `LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_MAX_REDUCTION`;
  - `LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_MIN_BUDGET`;
  - `LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_STDOUT`;
- when enabled, the shield reduces new assignment budget only if the current
  active schedule contains enough final-leg opportunities under the configured
  total-cost threshold.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | shield reduction | timeouts | peak RSS | decision |
|---|---:|---:|---:|---:|---:|---|
| diagnostic-only reference | `549` | `2588/2588` | `0` | `0` | `1.28GiB` | reference |
| finish shield default | `546` | `2584/2584` | `527` | `0` | `1.30GiB` | reject |

Shield trigger detail:

| timestep | budget before | budget after | reduction | final opportunities `<=128` |
|---:|---:|---:|---:|---:|
| `500` | `1286` | `1030` | `256` | `346` |
| `510` | `779` | `585` | `194` | `350` |
| `520` | `277` | `208` | `69` | `344` |
| `530` | `72` | `64` | `8` | `355` |

Decision:

- keep the finish shield default-off; do not promote it;
- the negative result is useful: active final-leg opportunities are real, but
  merely reducing new assignment volume does not convert them faster;
- the next branch should use the same active-frontier signal inside the planner
  selection/repair path:
  - prioritize final-leg agents in huge bounded planner selection;
  - or add a final-leg local repair band before default fallback;
  - keep a hard `@1000` gate before any long-horizon run.

## 2026-04-29 Direct Final-Close Planner Priority Trial

Implementation:

- added a default-off iron-only direct planner priority switch in
  `src/combined_track_planner_huge_instance_pipeline.cpp`;
- enable with `LORR_IRON_PLANNER_FINAL_CLOSE_PRIORITY_FIRST_ENABLE=1`;
- when enabled, normal huge bounded planner calls use the existing final-close
  priority-first ordering even outside the late conditional bounded branch;
- default behavior is unchanged.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | bounded invocations | entry timeouts | peak RSS | decision |
|---|---:|---:|---:|---:|---:|---|
| current reference | `553` | `2589/2589` | `7` | `0` | `1.28GiB` | gate |
| diagnostic-only reference | `549` | `2588/2588` | `7` | `0` | `1.28GiB` | noisy probe |
| direct final-close priority + diagnostic | `551` | `2587/2587` | `7` | `0` | `1.27GiB` | weak signal |
| direct final-close priority, no diagnostic | `549` | `2587/2587` | `7` | `0` | `1.29GiB` | reject |

Decision:

- keep direct final-close priority default-off;
- the weak `551` diagnostic run did not reproduce without diagnostic output,
  and both remain below the `553` local reference;
- simple frontier sorting is not enough. The useful signal is not "which active
  final-leg agent is first"; it is which local blocker/yield neighborhood can
  be repaired cheaply and repeatedly;
- next architecture branch should add a bounded, default-off final-leg local
  repair band before default fallback:
  - candidate set: final-leg active agents with total cost `<=128/256`;
  - include current blocker chain / immediate dependency cells, not just the
    requester;
  - use a small per-step cap and reject on `@1000` if it cannot beat `553`.

## 2026-04-29 Final-Leg Local Repair Band Trials

Implementation:

- added a default-off iron-only pre-loop final-leg local repair band in
  `src/combined_track_planner_huge_instance_pipeline.cpp`;
- enable with `LORR_IRON_PLANNER_FINAL_LEG_LOCAL_REPAIR_BAND_ENABLE=1`;
- controls:
  - `LORR_IRON_PLANNER_FINAL_LEG_LOCAL_REPAIR_BAND_START_TIMESTEP`;
  - `LORR_IRON_PLANNER_FINAL_LEG_LOCAL_REPAIR_BAND_BUDGET_PER_STEP`;
  - `LORR_IRON_PLANNER_FINAL_LEG_LOCAL_REPAIR_BAND_MAX_TOTAL_COST`;
  - `LORR_IRON_PLANNER_FINAL_LEG_LOCAL_REPAIR_BAND_CHAIN_DEPTH`;
  - `LORR_IRON_PLANNER_FINAL_LEG_LOCAL_REPAIR_BAND_GUIDED_STEP`;
  - `LORR_IRON_PLANNER_FINAL_LEG_LOCAL_REPAIR_BAND_REQUIRE_BLOCKED`;
  - `LORR_IRON_PLANNER_FINAL_LEG_LOCAL_REPAIR_BAND_STDOUT`.
- added a narrower default-off final-leg blocked-yield band:
  - `LORR_IRON_PLANNER_FINAL_LEG_BLOCKED_YIELD_BAND_ENABLE`;
  - `LORR_IRON_PLANNER_FINAL_LEG_BLOCKED_YIELD_BAND_START_TIMESTEP`;
  - `LORR_IRON_PLANNER_FINAL_LEG_BLOCKED_YIELD_BAND_BUDGET_PER_STEP`;
  - `LORR_IRON_PLANNER_FINAL_LEG_BLOCKED_YIELD_BAND_MAX_DISTANCE`;
  - `LORR_IRON_PLANNER_FINAL_LEG_BLOCKED_YIELD_BAND_CHAIN_DEPTH`;
  - `LORR_IRON_PLANNER_FINAL_LEG_BLOCKED_YIELD_BAND_STDOUT`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | band attempts | band successes/applied | timeouts | decision |
|---|---:|---:|---:|---:|---:|---|
| current reference | `553` | `2589/2589` | n/a | n/a | `0` | gate |
| pre-loop local repair band, max cost `128` | `542` | `2581/2581` | `266` | `266` | `0` | reject |
| blocked-yield band, max distance `128` | `551` | `2588/2588` | `1` | `1` | `0` | reject |
| blocked-yield band, max distance `256` | `547` | `2585/2585` | `14` | `13` | `0` | reject |

Diagnostics:

- pre-loop local repair applied aggressively but found `0` blocked candidates;
  it抢跑 normal movable final-leg agents and reduced the score sharply;
- blocked-yield `128` found `18` true blocked final-leg candidates, but only
  `1` was within the distance gate;
- blocked-yield `256` converted `13/14` attempted local yields, but score still
  dropped to `547`, so even successful local blocker repair is not the dominant
  missing completion mechanism.

Decision:

- keep both repair-band interfaces default-off;
- do not continue widening distance, budget, or chain depth. The data shows
  local blocker/yield repair is either too sparse (`<=128`) or harmful when
  broadened (`<=256`);
- next branch should move above local action repair:
  - inspect task generation/assignment cadence around the `500-900` tick band;
  - compare completed-task rhythm against active final-leg backlog;
  - search for cases where agents reach final targets but completion accounting
    waits on task-manager timing or next-task handoff, not path blockage.

## 2026-04-29 Task Handoff Rhythm Diagnostic

Implementation:

- added a default-off iron-only scheduler diagnostic:
  - `LORR_IRON_TASK_HANDOFF_DIAGNOSTICS_ENABLE`;
  - `LORR_IRON_TASK_HANDOFF_DIAGNOSTICS_INTERVAL`;
- the diagnostic emits `[LORR_IRON_TASK_HANDOFF]` rows with:
  - cumulative and interval finished-task counts;
  - active/opened/unopened/final-leg assignment counts;
  - agents already standing on next target and final target;
  - final-target reached age buckets;
  - `new_tasks`, `new_freeagents`, free pool sizes, and task-pool size.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | timeouts | peak RSS | decision |
|---|---:|---:|---:|---:|---|
| task handoff diagnostic only | `547` | `2585/2585` | `0` | `1.29GiB` | diagnostic only |

Key rows:

| timestep | cumulative finished | interval finished | active | final-leg | at next target | final target reached | max final-reached age | free agents/tasks |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `500` | `146` | `60` | `762` | `733` | `16` | `7` | `10` | `9238/9238` |
| `600` | `220` | `74` | `2033` | `1936` | `32` | `9` | `10` | `7967/7967` |
| `700` | `286` | `66` | `2043` | `1933` | `15` | `11` | `0` | `7957/7957` |
| `800` | `370` | `84` | `2038` | `1915` | `19` | `7` | `10` | `7962/7962` |
| `900` | `455` | `85` | `2039` | `1948` | `21` | `8` | `0` | `7961/7961` |

Conclusion:

- this is not a TaskManager completion/handoff accounting bug. Agents already
  standing on final targets are rare (`7-11` per 100-tick row after the cap
  switch), and their reached-age buckets are mostly `0` with only tiny tails;
- the dominant backlog is active final-leg work that has not reached its target,
  while roughly `7.9k` free agents/tasks remain outside the active cap after
  the staged switch;
- continue above local repair, but do not spend more time on completion-event
  timing. The next useful architecture work is route/flow-aware assignment and
  planner progress, not TaskManager synchronization.

## 2026-04-29 Weighted Completion Candidate Ordering Probe

Implementation:

- added a default-off iron-only candidate-ordering interface:
  - `LORR_IRON_COMPLETION_WEIGHTED_SCORE_ENABLE`;
  - `LORR_IRON_COMPLETION_WEIGHTED_SCORE_START_TIMESTEP`;
  - `LORR_IRON_COMPLETION_WEIGHTED_SCORE_END_TIMESTEP`;
- when enabled, iron completion candidate selection can use the existing
  weighted `pickup_cost * PICKUP_WEIGHT + remaining_cost * REMAINING_WEIGHT`
  score even when short-horizon congestion scoring is disabled;
- default behavior is unchanged.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | timeouts | peak RSS | decision |
|---|---:|---:|---:|---:|---:|
| current reference | `553` | `2589/2589` | `0` | `1.28GiB` | gate |
| weighted score, remaining weight `2` | `551` | `2587/2587` | `0` | `1.29GiB` | reject |
| weighted score, remaining weight `4` | `544` | `2584/2584` | `0` | `1.29GiB` | reject |

Decision:

- keep the weighted-score interface default-off;
- `remaining_weight=2` is close but still below the hard `553` gate, and
  `remaining_weight=4` over-penalizes long completion legs;
- a scalar completion-distance objective is insufficient. The signal points to
  a broader route/flow-aware assignment problem: the scheduler needs to select
  tasks whose pickup-to-finish direction and finish basin match current traffic,
  not just shorten the intrinsic remaining leg.

Next path:

- stop scalar cap/weight sweeps unless a new diagnostic shows a clear threshold;
- implement a default-off iron assignment diagnostic/selector that buckets
  candidate pickup->finish vectors by coarse direction and finish basin, then
  limits oversubscription into the same basin while preserving near-pickup
  matches;
- hard gate remains `@1000 >= 553` before any `@3000/@5000` run.

## 2026-04-29 Late Selection Basin Diagnostic

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | timeouts | peak RSS | note |
|---|---:|---:|---:|---:|---|
| late-selection diagnostic only | `554` | `2589/2589` | `0` | `1.30GiB` | diagnostic/timing noise; not a promotable strategy |

Representative `[LORR_IRON_COMPLETION_LATE_SELECTION]` rows:

| timestep | kept | selected pickup bins | pickup max count | selected finish bins | finish max count | avg selected pickup | avg selected remaining |
|---:|---:|---:|---:|---:|---:|---:|---:|
| `0` | `512` | `462` | `3` | `452` | `4` | `9` | `163` |
| `500` | `512` | `457` | `3` | `456` | `3` | `9` | `390` |
| `600` | `13` | `13` | `1` | `13` | `1` | `11` | `582` |
| `700` | `12` | `12` | `1` | `12` | `1` | `8` | `533` |
| `800` | `8` | `8` | `1` | `8` | `1` | `10` | `602` |
| `900` | `10` | `10` | `1` | `10` | `1` | `11` | `527` |

Conclusion:

- selected finish basins are already well distributed. The hot-bin count is only
  `3-4` during large admissions and `1` during late small admissions, so a
  finish-basin cap is not the next P1;
- this also explains why the old finish-diversity reserve failed badly at
  `@3000`: the selected set is not collapsing into a single finish region;
- the late bottleneck is that after the `500` tick cap switch, newly admitted
  tasks are few and have very large intrinsic remaining cost (`~500-600`).
  The active set is therefore dominated by long final legs, and the planner has
  to spend many cycles moving already-open tasks rather than converting short
  completion opportunities.

Updated next path:

- do not implement basin-only filtering now;
- investigate planner-side progress for long final legs:
  - whether guidance graph directions match the long final-leg flow;
  - whether bounded planner replans too sparsely for the active set;
  - whether long final-leg agents need route classes / lane bias instead of
    local repair or scalar task selection;
- if adding another assignment selector, it must be route-direction aware, not
  just finish-basin aware.

## 2026-04-29 Planner Final-Leg / Default-Fallback Diagnostics

Implementation:

- added a default-off bounded-planner final-leg flow diagnostic:
  - `LORR_IRON_PLANNER_FINAL_LEG_FLOW_DIAGNOSTICS_ENABLE`;
  - `LORR_IRON_PLANNER_FINAL_LEG_FLOW_DIAGNOSTICS_INTERVAL`;
  - emits `[LORR_IRON_FINAL_LEG_FLOW]`;
- added stdout emission to the existing default-fallback wait classifier:
  - `LORR_IRON_DEFAULT_FALLBACK_WAIT_CLASSIFICATION_ENABLE`;
  - `LORR_IRON_DEFAULT_FALLBACK_WAIT_CLASSIFICATION_INTERVAL`;
  - emits `[LORR_IRON_DEFAULT_FALLBACK_WAIT]`;
- both are default-off and do not change normal submission behavior.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | timeouts | peak RSS | decision |
|---|---:|---:|---:|---:|---|
| final-leg flow diag, interval `100` | `545` | `2585/2585` | `0` | `1.30GiB` | diagnostic only; interval too sparse |
| final-leg flow diag, interval `1` | `546` | `2586/2586` | `0` | `1.29GiB` | diagnostic only |
| default fallback wait emit | `538` | `2582/2582` | `0` | `1.32GiB` | diagnostic only |
| fallback final-leg progress repair | `550` | `2584/2584` | `0` | `1.28GiB` | rejected against `553` gate |
| fallback final-leg progress repair, long-distance first | `545` | `2589/2589` | `0` | `1.28GiB` | rejected; reverted candidate ordering |

Final-leg flow observations:

- bounded planner runs only during the early window: seven invocations, ending
  around timestep `50`, with `hugeBoundedPlannerWindowExpired=93` and
  `hugeBoundedPlannerWindowDefaultFallbacks=93` by `@1000`;
- early bounded final-leg flow is not the dominant blocker. At timestep `50`,
  long final-leg selected agents are mostly making progress:
  - `le512_selected=1459`;
  - `le512_actionful=1447`;
  - `le512_forward=1417`;
  - `le512_wait=12`;
  - `le512_blocked_forward=4`;
  - average `le512` distance is about `223`.

Default-fallback wait observations:

| timestep | wait agents | assigned wait | final-leg wait | improving turn | improving forward | forward free | final-leg dist >=256 |
|---:|---:|---:|---:|---:|---:|---:|---:|
| `100` | `9337` | `106` | `0` | `0` | `0` | `0` | `0` |
| `500` | `8739` | `14` | `5` | `0` | `0` | `0` | `0` |
| `600` | `8861` | `937` | `871` | `675` | `235` | `233` | `864` |
| `700` | `8508` | `582` | `514` | `408` | `149` | `149` | `501` |
| `800` | `8177` | `262` | `213` | `156` | `75` | `73` | `200` |
| `900` | `8049` | `128` | `96` | `72` | `28` | `28` | `83` |

Interpretation:

- the long-run bottleneck is not initial bounded-planner blocking. It is the
  post-window default-fallback phase: after the active-cap switch, hundreds of
  final-leg agents wait while simple distance-improving turn/forward actions
  exist;
- the waits are mostly not caused by occupied forward cells. At timestep `600`,
  `233 / 235` improving-forward waits have a free forward cell, and `675`
  waits are turn-improvable;
- a one-step repair that forces safe forward plus turn actions was still below
  the hard gate (`550 < 553`). Reordering that repair toward longer final-leg
  distances made the result worse (`545`), so the failed ordering change was
  reverted. The signal is real, but the fix must be persistent and flow-aware,
  not just a per-tick local patch.

Updated optimization path:

1. Keep the new diagnostics for future official-result correlation, but do not
   enable them for submissions.
2. Do not promote fallback final-leg progress repair unless a later variant
   exceeds `553 @1000`; current tested variant is rejected.
3. Next architecture work should replace the post-window DefaultPlanner-only
   final-leg behavior with persistent guidance/RHPP for the active final-leg
   set:
   - retain per-agent route intent across fallback ticks;
   - prefer distance-improving turns before waiting;
   - reserve free forward moves for long final-leg agents when no collision is
     introduced;
   - couple this with active-cap/assignment rhythm so long final-leg waves do
     not starve newly completable work.
4. The next P1 experiment should be a default-off `iron_guidance_rhpp`
   post-window lane, not another scalar assignment weight or finish-basin cap.

## 2026-04-29 Default-Fallback Guided Final-Leg Probe

Implementation:

- added a default-off iron-only post-window guided final-leg patch in
  `src/combined_track_planner.cpp`;
- it runs only after `DefaultPlanner` fallback returns a step-0 `W` action for
  a long-distance final-leg agent;
- forward actions are protected by current occupancy, planned next-location,
  and reverse-edge checks;
- after the first failed run, the patch was hardened with:
  - `LORR_IRON_DEFAULT_FALLBACK_GUIDED_FINAL_LEG_PROGRESS_MAX_CANDIDATES`;
  - `LORR_IRON_DEFAULT_FALLBACK_GUIDED_FINAL_LEG_PROGRESS_MAX_MS`;
  - `LORR_IRON_DEFAULT_FALLBACK_GUIDED_FINAL_LEG_PROGRESS_CACHE_ONLY`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | entry timeouts | planner max | peak RSS | decision |
|---|---:|---:|---:|---:|---|
| guided final-leg fallback, budget `512` | `181` | `450` | `29.16s` | `1.20GiB` | reject; live guidance queries destroy realtime |
| guided final-leg fallback, budget/candidates `64`, `4ms` gate | `280` | `340` | `3.61s` | `1.28GiB` | reject; one guidance query can still be too expensive |
| cache-only guided final-leg fallback, budget/candidates `64`, `4ms` gate | `550` | `0` | `0.82s` | `1.28GiB` | reject; stable but below `553` hard gate |

Conclusion:

- calling `CombinedTrackGuidance::cached_goal_distance` from the post-window
  fallback loop is not acceptable. Even a small candidate cap cannot interrupt
  the first expensive query inside a tick;
- cache-only reuse is realtime-safe, but the available cache is too sparse to
  recover the lost final-leg throughput;
- keep this interface default-off as an experimental probe only. It must not be
  promoted unless a future variant beats `553 @1000`;
- the next useful architecture change is still a persistent post-window RHPP /
  lane-intent layer that creates cheap reusable route intent before fallback,
  rather than trying to synthesize guidance lazily inside fallback.

## 2026-04-29 Post-Window Final-Leg Lane Intent Probe

Implementation:

- added a default-off iron-only persistent lane-intent state in
  `src/combined_track_planner.cpp`;
- it stores per-agent final-leg task, target, desired orientation, and stable
  tick count across post-window fallback calls;
- it does not call the guidance graph. Desired direction is computed from
  target geometry and validated with `DefaultPlanner::validateMove`;
- it only mutates fallback output when step-0 action is `W`, and forward actions
  keep the same current-occupancy / planned-next / reverse-edge checks used by
  earlier safe-forward probes;
- after the first run, a stricter turn gate was added:
  `LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_INTENT_REQUIRE_TURN_FORWARD_CLEAR`,
  requiring the cell in front after a turn to be clear in current and planned
  next reservations.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | entry timeouts | planner max | peak RSS | decision |
|---|---:|---:|---:|---:|---|
| lane intent, budget `128`, stable tick `1` | `549` | `0` | `0.81s` | `1.27GiB` | reject; below `553` hard gate |
| lane intent + turn-forward-clear gate | `540` | `0` | `0.81s` | `1.33GiB` | reject; stricter turn gate loses throughput |

Conclusion:

- the lane-intent layer is realtime-safe, unlike live guidance queries in the
  fallback loop;
- however, local direction persistence still does not recover the protected
  `553 @1000` reference. Making turns stricter worsens the result, which
  suggests the issue is not simply "turn only when the next forward cell is
  clear";
- do not promote lane intent. Keep the implementation default-off as a probe;
- next work should move from fallback action substitution to planner-side local
  RHPP: select a small final-leg/opened subset before fallback, plan a short
  two-to-four-step window with reservations, and only commit if it improves
  accepted forward/actionful slots without increasing blocked forward.

## 2026-04-29 Post-Window Local RHPP Probe

Implementation:

- added a default-off iron-only local RHPP probe in
  `src/combined_track_planner.cpp`;
- it runs after `DefaultPlanner` fallback emits step-0 `W` for long-distance
  final-leg agents;
- the first version selected a two-agent local cluster composed of the waiting
  requester and the blocker occupying the requester's desired next cell;
- it reuses the existing local joint-step solver and only commits a cluster
  when accepted-forward improves, blocked-forward does not worsen, and actionful
  slots do not decrease;
- after the first run, the probe was narrowed with
  `LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_REQUIRE_FORWARD_REQUEST=1`, so it
  only handles cases where the requester already wants a distance-improving
  forward move, instead of also trying turn-needed cases.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | entry timeouts | planner max | peak RSS | decision |
|---|---:|---:|---:|---:|---|
| local RHPP, budget `32`, candidates `128`, option limit `4` | `543` | `1` | `1.01s` | `1.29GiB` | reject; worse throughput and one timeout |
| local RHPP, forward-request only | `552` | `0` | `0.97s` | `1.28GiB` | reject; closest signal but below `553` hard gate |
| local RHPP, forward-request only, start timestep `600` | `546` | `0` | `0.80s` | `1.33GiB` | reject; delaying start loses the useful window |

Conclusion:

- local RHPP has a real but insufficient signal: the forward-only variant almost
  matches the protected `553 @1000` reference while staying realtime-safe;
- including turn-needed cases is harmful in this fallback-layer form. It adds
  solver work and can create timeout risk without improving final-leg flow;
- starting at timestep `600` is worse than `500`, so the useful opportunity is
  the immediate post-window transition, not only the later final-leg wait tail;
- keep the probe default-off and do not promote it. The next architecture step
  should move local RHPP earlier into the bounded/rolling planner selection
  path, where it can reserve multiple steps before fallback decisions collapse
  into one-step waits.

## 2026-04-29 Route-Direction Completion Reserve Probe

Implementation:

- added a default-off iron-only scheduler candidate selector in
  `src/combined_track_scheduler.cpp`;
- enable with `LORR_IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_ENABLE=1`;
- it classifies each free task by the coarse pickup-to-finish route direction
  (`8` bins) and reserves part of the completion-candidate budget for
  long-remaining tasks from underrepresented directions;
- controls:
  - `LORR_IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_START_TIMESTEP`;
  - `LORR_IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_END_TIMESTEP`;
  - `LORR_IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_PCT`;
  - `LORR_IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_MAX_PER_BIN`;
  - `LORR_IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_MIN_REMAINING`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | entry timeouts | planner max | peak RSS | decision |
|---|---:|---:|---:|---:|---:|---|
| route-direction reserve `25%`, max/bin `2`, min remaining `128` | `548` | `2588/2588` | `0` | `0.75s` | `1.30GiB` | reject; below `553` hard gate |
| route-direction reserve `10%`, max/bin `4`, min remaining `128` | `544` | `2587/2587` | `0` | `0.83s` | `1.28GiB` | reject; weaker reserve is worse |

Conclusion:

- direction balancing is realtime-safe, but it reduces completion throughput;
- together with the earlier finish-basin diagnostic, this suggests the selected
  task set is not failing mainly from spatial or route-direction concentration;
- keep the interface default-off as a diagnostic/probe only;
- do not continue reserve-percent or max-per-bin sweeps. The next architecture
  work should shift back to planner-side multi-step commitment for the active
  final-leg set, because scheduler-side reshuffling keeps trading away near
  completions without fixing post-window movement.

## 2026-04-29 Post-Window Turn-Forward Multi-Step Commitment Probe

Implementation:

- added a default-off iron-only post-window fallback repair in
  `src/combined_track_planner.cpp`;
- enable with
  `LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_COMMIT_ENABLE=1`;
- unlike earlier one-step fallback patches, this writes a two-step staged
  commitment for final-leg waiting agents: `turn -> FW`;
- the `FW` at step 1 is checked against baseline step-1 vertex reservations and
  reverse edges, and only distance-improving forward locations are accepted;
- controls:
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_COMMIT_START_TIMESTEP`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_COMMIT_BUDGET`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_COMMIT_MIN_DISTANCE`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_COMMIT_MAX_CANDIDATES`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | entry timeouts | planner max | peak RSS | decision |
|---|---:|---:|---:|---:|---:|---|
| turn-forward commit, budget `64`, min distance `64` | `552` | `2587/2587` | `0` | `0.79s` | `1.29GiB` | reject; close but below `553` hard gate |
| turn-forward commit, budget `16`, min distance `64` | `550` | `2587/2587` | `0` | `0.85s` | `1.28GiB` | reject; lower budget loses signal |
| turn-forward commit, budget `64`, min distance `128` | `549` | `2588/2588` | `0` | `0.79s` | `1.30GiB` | reject; narrower long-leg scope loses signal |

Conclusion:

- this is the strongest new planner-side signal in the latest batch, matching
  the previous local-RHPP forward-only result at `552 @1000`, but it still does
  not beat the protected `553` reference;
- reducing budget or restricting to longer final legs worsens throughput, so
  the useful surface is broad post-window turn waits, not a tiny long-distance
  tail;
- keep the interface default-off and do not promote it;
- the next step should not be another fallback patch. The repeated `552`
  ceiling suggests the missing gain requires planning these commitments before
  default fallback, with the bounded/rolling planner owning the reservations
  for several steps instead of appending two-step repairs after the fallback
  plan has already been formed.

## 2026-04-29 Turn-Forward Commit + Local RHPP Combination Check

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | entry timeouts | planner max | peak RSS | decision |
|---|---:|---:|---:|---:|---:|---|
| turn-forward commit + forward-only local RHPP | `550` | `2583/2583` | `0` | `0.87s` | `1.29GiB` | reject; below `553` hard gate |

Conclusion:

- the two closest fallback-layer signals do not stack. The combined branch is
  worse than either `turn-forward commit` alone or `local RHPP forward-only`
  alone, both of which previously reached `552`;
- this closes the current fallback-combination sweep. Further effort should
  target bounded/rolling planner internals, especially post-window ownership of
  multi-step reservations for final-leg waits, instead of adding more
  after-the-fact fallback repairs.

## 2026-04-29 Persistent Turn-Forward Memory Probe

Implementation:

- added a default-off iron-only post-window fallback memory in
  `src/combined_track_planner.cpp`;
- enable with
  `LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_MEMORY_ENABLE=1`;
- the probe records a final-leg turn intent when fallback emits `W`, commits
  only the turn in the current tick, then tries to commit the matching `FW` in
  a later fallback tick if the same task/target/location/orientation still
  match and the forward cell is conflict-free;
- controls:
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_MEMORY_START_TIMESTEP`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_MEMORY_TURN_BUDGET`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_MEMORY_FORWARD_BUDGET`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_MEMORY_MIN_DISTANCE`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_MEMORY_MAX_CANDIDATES`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_MEMORY_TTL`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | entry timeouts | planner max | peak RSS | decision |
|---|---:|---:|---:|---:|---:|---|
| persistent turn-forward memory, turn/forward budget `64`, ttl `2` | `549` | `2588/2588` | `1` in meta / `0` in simulator output | `0.87s` | `1.29GiB` | reject; below `553` hard gate |

Conclusion:

- persistent memory is worse than the earlier staged `turn -> FW` commit
  (`552`) and introduces an entry-timeout signal in benchmark metadata;
- this makes it unlikely that the main loss is executor staging being
  overwritten by the next replan. The repeated failures now cover one-step
  repair, staged two-step commit, persistent turn intent, local RHPP, and
  scheduler-side reshuffling;
- keep the memory interface default-off. The next meaningful branch must move
  beyond fallback-layer action substitution, either by replacing the post-window
  DefaultPlanner route for iron final legs or by recovering long-horizon
  assignment volume with planner-coupled evidence.

## 2026-04-29 Active-Cap Throughput Controller Probe

Implementation:

- added a default-off iron-only active-cap controller in
  `src/combined_track_scheduler.cpp`;
- enable with
  `LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_ENABLE=1`;
- unlike static cap sweeps, this controller tracks recent completion throughput
  using scheduler-visible `new_freeagents` events and adjusts active cap by a
  bounded offset after fixed intervals;
- the implementation avoids direct `SharedEnvironment::num_task_finished`
  access, because that field is not available in the official compile
  interface;
- controls:
  - `LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_MIN_HORIZON`;
  - `LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_START_TIMESTEP`;
  - `LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_END_TIMESTEP`;
  - `LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_INTERVAL`;
  - `LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_LOW_TARGET`;
  - `LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_HIGH_TARGET`;
  - `LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_STEP_UP`;
  - `LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_STEP_DOWN`;
  - `LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_MAX_BOOST`;
  - `LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_MAX_REDUCTION`;
  - `LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_SATURATION_SLACK`;
  - `LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_STDOUT`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | entry timeouts | planner max | peak RSS | decision |
|---|---:|---:|---:|---:|---:|---|
| controller enabled, default `MIN_HORIZON=2000` no-op for `@1000` | `547` | `2587/2587` | `0` | `0.80s` | `1.28GiB` | no-op check only; below current `553` reference due local variance |
| controller active from `500`, interval `100`, low/high `65/85`, step `64` | `545` | `2646/2646` | `0` | `0.80s` | `1.29GiB` | reject; below `553` hard gate |

Key controller rows from the active probe:

| timestep | base cap | adjusted cap | active assignments | interval finished | adjustment |
|---:|---:|---:|---:|---:|---:|
| `600` | `2048` | `2048` | `2036` | `70` | `0` |
| `700` | `2048` | `2048` | `2042` | `71` | `0` |
| `800` | `2048` | `2048` | `2043` | `79` | `0` |
| `900` | `2048` | `2112` | `2034` | `88` | `64` |

Conclusion:

- throughput-triggered cap expansion has the same failure mode as static cap
  increases: it admits more tasks (`+59` assignments in the active probe) but
  completes fewer tasks;
- do not promote this controller and do not enter `@3000/@5000` from this
  branch, because it failed the short hard gate;
- keep the interface default-off as a diagnostic/control hook only;
- the remaining architecture gap is not "how many active tasks to admit" but
  "which active tasks can actually be converted by the post-window planner."
  The next branch should focus on replacing the DefaultPlanner post-window
  action generator for iron active final-leg traffic, or on a scheduler/planner
  handshake that admits tasks only when there is an executable route slot.

## 2026-04-29 Post-Window Final-Leg Greedy Rollout Probe

Implementation:

- added a default-off iron-only post-window fallback replacement in
  `src/combined_track_planner.cpp`;
- enable with
  `LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_ENABLE=1`;
- when the bounded window expires or quality fallback would call
  `DefaultPlanner`, the probe can instead build a short rolling plan for
  long-distance final-leg agents only;
- each step reserves current locations, commits only conflict-free one-cell
  forward moves or single-turn setup actions, and leaves all other agents at
  `W`;
- controls:
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_START_TIMESTEP`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_HORIZON_CAP`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_MIN_DISTANCE`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_MAX_AGENTS`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_MAX_ACTIONS_PER_STEP`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_MAX_FORWARDS_PER_STEP`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_MAX_TURNS_PER_STEP`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_MIN_TOTAL_NONWAIT`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_MIN_TOTAL_FORWARD`;
  - `LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_LONG_FIRST`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | window fallbacks | entry timeouts | planner max | peak RSS | decision |
|---|---:|---:|---:|---:|---:|---:|---|
| final-leg-only greedy rollout from `t=500` | `156` | `2204/2204` | `94` | `0` | `0.82s` | `1.00GiB` | reject; far below `553` hard gate |

Conclusion:

- replacing post-window `DefaultPlanner` with a final-leg-only rollout is
  structurally unsafe. It preserves timing and memory but suppresses non-final
  traffic after the bounded window expires, causing task completion to collapse;
- this is not worth tuning by budgets or distance thresholds. The failure mode
  shows that final-leg progress must be planned together with feeder traffic,
  not as an isolated replacement stream;
- keep the interface default-off as a negative architecture probe;
- the next architecture branch should pass planner-side executability back into
  assignment: only admit or preserve tasks when the current planner can expose
  an executable route slot, while retaining the bounded planner/default traffic
  mix for agents outside that slot.

## 2026-04-29 Assignment Executability / Pressure Handshake Probe

Implementation:

- added a default-off iron-only assignment-stage executable-slot gate in
  `src/combined_track_scheduler.cpp`;
- enable with `LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_ENABLE=1`;
- the probe does not change active cap or task candidate count. It changes the
  final free-agent-to-task matching score by preferring agents whose current
  orientation and first forward cell can make immediate progress toward the
  task pickup, and by penalizing blocked first-step cells;
- controls:
  - `LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_START_TIMESTEP`;
  - `LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_END_TIMESTEP`;
  - `LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_BLOCKED_PENALTY`;
  - `LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_TURN_PENALTY`;
  - `LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_UTURN_PENALTY`;
  - `LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_NO_PROGRESS_PENALTY`;
  - `LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_FORWARD_CREDIT`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---|
| assignment executable-slot gate from `t=500` | `547` | `2586/2586` | `0` | `0.76s` | `1.32GiB` | `77.1s` | reject; below `553` hard gate |
| existing committed-pressure task score from `t=500` | `548` | `2588/2588` | `0` | `0.83s` | `1.27GiB` | `78.6s` | reject; below `553` hard gate |

Conclusion:

- changing only scheduler-side task/agent scoring does not recover the missing
  iron throughput. Both probes keep assignment volume around the baseline range
  but do not improve completions;
- the executable-slot gate also increases runtime because it evaluates many
  agent-task first-step combinations during full-scan assignment;
- do not promote these gates and do not enter `@3000/@5000` from them;
- this closes the current scheduler-handshake scoring branch. The next
  architecture branch should move the ownership into the planner: build a
  multi-traffic rolling horizon path generator that handles final-leg traffic
  and feeder traffic together, with default fallback used only for agents
  outside the planned subset.

## 2026-04-29 Post-Window Multi-Traffic Greedy Overlay Probe

Implementation:

- added a default-off iron-only post-window multi-traffic overlay in
  `src/combined_track_planner.cpp`;
- enable with
  `LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_ENABLE=1`;
- unlike the failed final-leg-only replacement, this probe keeps
  `DefaultPlanner` output as the baseline and only overlays a bounded set of
  currently waiting agents whose current task leg has a reachable pickup,
  intermediate, or final target;
- non-selected agents are simulated with the baseline plan while selected
  agents greedily reserve conflict-free forward/turn actions inside a local
  window, so the probe scores whether a small planner-side action overlay can
  unlock extra completion without suppressing feeder traffic;
- controls:
  - `LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_START_TIMESTEP`;
  - `LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_HORIZON_CAP`;
  - `LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_MAX_AGENTS`;
  - `LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_MAX_ACTIONS_PER_STEP`;
  - `LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_MIN_DISTANCE`;
  - `LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_MIN_TOTAL_NONWAIT`;
  - `LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_WAIT_ONLY`;
  - `LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_LONG_FIRST`;
  - `LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_ALLOW_TURNS`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---|
| wide overlay from `t=500`, horizon `3`, max agents `512`, min distance `16` | `543` | `2581/2581` | `0` | `0.79s` | `1.30GiB` | `78.1s` | reject; below `553` hard gate |
| conservative overlay from `t=500`, horizon `1`, max agents `128`, min distance `64` | `550` | `2585/2585` | `0` | `0.85s` | `1.30GiB` | `78.8s` | reject; below `553` hard gate |
| forward-only conservative overlay, `ALLOW_TURNS=0` | `548` | `2586/2586` | `0` | `0.81s` | `1.31GiB` | `77.1s` | reject; below `553` hard gate |

Conclusion:

- adding a small post-window overlay on top of `DefaultPlanner` is not enough
  to close the iron gap. The best multi-traffic variant reached `550`, still
  below the protected `553` threshold;
- disabling turns made the result worse (`548`), so the branch is not losing
  only because turn setup actions are noisy. The deeper issue is that the
  overlay lacks ownership of the rolling-window route choices and can only
  patch actions after `DefaultPlanner` has already selected a traffic pattern;
- do not promote this interface and do not enter `@3000/@5000` from this
  branch;
- the next architecture work should stop layering post-window substitutions
  over `DefaultPlanner`. The useful direction is to modify bounded planner
  internals directly: choose/commit the executable subset before fallback,
  carry reservations across the rolling horizon, and use scheduler assignment
  only as demand input rather than the main throughput controller.

## 2026-04-29 Bounded Planner Executable Commit-Order Probe

Implementation:

- added a default-off iron-only bounded-planner internal commit-order probe in
  `src/combined_track_planner_huge_instance_pipeline.cpp`;
- enable with
  `LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_ENABLE=1`;
- the probe runs inside `try_plan_huge_instance_bounded`, after the active
  frontier is trimmed and prioritized but before per-agent actions are
  committed into the local reservation table;
- it reorders the already-selected frontier by current-step executability:
  clear forward moves first, occupied forward moves later, turn setup after
  executable forward traffic, and wait/no-target candidates last. Final-leg,
  opened-wait, and two-leg handoff agents receive small credits;
- controls:
  - `LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_START_TIMESTEP`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_CLEAR_FORWARD_CREDIT`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_OCCUPIED_PENALTY`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_TURN_PENALTY`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_WAIT_PENALTY`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_FINAL_LEG_CREDIT`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_OPENED_WAIT_CREDIT`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_FINAL_LEG_ONLY`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | entry timeouts | bounded selected/actionful/forward/blocked FW | window fallbacks | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| executable commit-order from `t=500` | `547` | `2588/2588` | `0` | `14336/10805/9420/6` | `93` | `0.84s` | `1.30GiB` | `78.1s` | reject; below `553` hard gate |
| final-leg-only commit-order from `t=500` | `549` | `2585/2585` | `0` | `14336/10805/9420/6` | `93` | `0.79s` | `1.30GiB` | `77.1s` | reject; below `553` hard gate |

Conclusion:

- reordering the bounded planner commit sequence does not materially change
  the bounded action profile. Both probes keep the same selected/actionful/
  forward/blocked-forward counts as the recent baseline-like runs and remain
  below the protected `553` threshold;
- the final-leg-only variant is slightly less harmful than all-traffic
  ordering (`549` vs `547`), but still fails the short gate and does not justify
  `@3000/@5000`;
- this narrows the bottleneck further: the loss is not mainly caused by
  per-step commit order after the active frontier has already been selected.
  The next branch should move one level earlier, into active-frontier selection
  before `trim_large_instance_frontier`: choose which assigned tasks enter the
  bounded planner using rolling route executability and expected completion
  yield, then keep the default commit logic for the selected subset.

## 2026-04-29 Active Frontier Executability Selection Probe

Implementation:

- added a default-off iron-only active-frontier selector in
  `src/combined_track_planner_huge_instance_pipeline.cpp`;
- enable with
  `LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_ENABLE=1`;
- unlike commit-order sorting, this probe runs before
  `trim_large_instance_frontier`. It changes which assigned agents are allowed
  to enter the bounded planner, using current-step executability as a first
  approximation of route viability;
- scoring prefers clear forward moves, penalizes occupied forward moves and
  wait/no-target candidates, and gives small credits to final-leg,
  close-to-next, opened-wait, and two-leg handoff candidates;
- controls:
  - `LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_START_TIMESTEP`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_BUDGET`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_CLEAR_FORWARD_CREDIT`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_OCCUPIED_PENALTY`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_TURN_PENALTY`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_WAIT_PENALTY`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_FINAL_LEG_CREDIT`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_CLOSE_TO_NEXT_CREDIT`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_OPENED_WAIT_CREDIT`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_TWO_LEG_CREDIT`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_DISTANCE_DIVISOR`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | entry timeouts | bounded selected/actionful/forward/blocked FW | window fallbacks | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| direct selector from `t=500`, budget defaults to active cap | `550` | `2585/2585` | `0` | `14336/10805/9420/6` | `93` | `0.76s` | `1.33GiB` | `76.6s` | reject; below `553` hard gate |
| conservative prefilter from `t=500`, `BUDGET=4096`, then existing trim | `551` | `2585/2585` | `0` | `14336/10805/9420/6` | `93` | `0.78s` | `1.32GiB` | `78.1s` | reject; below `553` hard gate |

Conclusion:

- moving from post-window overlays and commit-order changes to active-frontier
  selection improves the result slightly (`551` best in this branch), but it
  still fails the protected `553` gate;
- the bounded aggregate action profile remains unchanged, so single-step
  executability changes which agents consume the same action budget but does
  not increase total useful work;
- this is a stronger signal than the rejected post-window probes: task entry
  selection matters, but the selector must estimate multi-step completion yield
  rather than only current-step movement;
- keep this interface default-off. The next architecture branch should replace
  the one-step score with a rolling completion-yield selector: evaluate whether
  each candidate can make progress over a short reservation-aware horizon and
  prioritize candidates that can reach pickup/final milestones, not merely
  candidates that can move on the next tick.

## 2026-04-29 Rolling Completion-Yield Selection Probe

Implementation:

- added a default-off iron-only rolling completion-yield selector in
  `src/combined_track_planner_huge_instance_pipeline.cpp`;
- enable with
  `LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_ENABLE=1`;
- the probe runs before the one-step executability selector and before
  `trim_large_instance_frontier`;
- it simulates each candidate greedily for a short local horizon against the
  current occupied cells, then scores progress, milestone reach, blocked moves,
  turns, waits, and task-role bonuses. The default budget is `2 * active_cap`,
  so the existing trim logic still performs the final cut;
- controls:
  - `LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_START_TIMESTEP`;
  - `LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_BUDGET`;
  - `LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_HORIZON`;
  - `LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_PROGRESS_WEIGHT`;
  - `LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_REACHED_BONUS`;
  - `LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_BLOCKED_PENALTY`;
  - `LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_TURN_PENALTY`;
  - `LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_WAIT_PENALTY`;
  - `LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_FINAL_LEG_BONUS`;
  - `LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_CLOSE_TO_NEXT_BONUS`;
  - `LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_OPENED_WAIT_BONUS`;
  - `LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_TWO_LEG_BONUS`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | entry timeouts | bounded selected/actionful/forward/blocked FW | window fallbacks | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| rolling completion-yield selector from `t=500`, horizon `4`, budget `2 * active_cap` | `546` | `2584/2584` | `0` | `14336/10805/9420/6` | `93` | `0.80s` | `1.30GiB` | `77.8s` | reject; below `553` hard gate |

Conclusion:

- naive short-horizon yield scoring is worse than the simpler one-step
  executable prefilter (`546` vs `551`). It remains within timing and memory
  limits, but it changes task admission in a way that reduces completions;
- the static occupied-cell rollout is too conservative for iron traffic. It
  treats many temporarily occupied cells as blocked and therefore likely
  discards agents that the bounded planner could have advanced through local
  yielding;
- the bounded aggregate action profile again stays unchanged, confirming that
  these selector probes are mostly reshuffling who receives the same action
  budget, not increasing the amount of useful traffic;
- do not promote this interface and do not tune scalar weights further. The
  next architecture step should either:
  - replace the static rollout with a true paired requester/blocker yield model
    before selection; or
  - change the active-cap/window ownership so more of the 93 post-window
    fallback ticks are handled by bounded planning instead of trying to score
    the same 2048-agent window differently.

## 2026-04-29 Paired Requester/Blocker Yield Selection Probe

Implementation:

- extended the default-off one-step active-frontier selector in
  `src/combined_track_planner_huge_instance_pipeline.cpp`;
- enable the base selector with
  `LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_ENABLE=1`;
- enable the paired-yield signal with
  `LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_PAIRED_YIELD_ENABLE=1`;
- when a requester's immediate forward target is occupied, the selector now
  checks whether the blocker has a clear forward escape, or a one-turn setup
  toward a clear escape, and reduces the occupied-forward penalty accordingly;
- controls:
  - `LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_PAIRED_YIELD_CREDIT`;
  - `LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_PAIRED_YIELD_TURN_CREDIT`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | entry timeouts | bounded selected/actionful/forward/blocked FW | window fallbacks | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| one-step selector `BUDGET=4096` + paired-yield credit from `t=500` | `548` | `2587/2587` | `0` | `14336/10805/9420/6` | `93` | `0.79s` | `1.30GiB` | `78.6s` | reject; below `553` hard gate |

Conclusion:

- the paired-yield signal is worse than the plain `BUDGET=4096` executable
  prefilter (`548` vs `551`). It admits slightly more tasks but reduces actual
  completions;
- this confirms that shallow requester/blocker shape tests are not enough. The
  bounded planner already has local yielding, and selector-side credits mostly
  perturb which agents consume the same bounded action budget;
- do not tune paired-yield credit weights further. The remaining high-value
  architecture target is no longer "better scalar admission score" but a change
  in planner ownership: either a real multi-agent repair/commit module that
  replaces the default fallback window, or a different scheduler/planner
  contract that avoids accumulating work the fallback planner cannot convert.

## 2026-04-29 Default-Fallback Repair Shape Diagnostic

Implementation:

- added default-off, read-only fallback-shape diagnostics in
  `src/combined_track_planner.cpp`;
- enable with `LORR_IRON_FALLBACK_REPAIR_SHAPE_DIAGNOSTICS_ENABLE=1`;
- emit interval:
  `LORR_IRON_FALLBACK_REPAIR_SHAPE_DIAGNOSTICS_INTERVAL`;
- the hook runs immediately after `DefaultPlanner::plan` returns in both
  bounded-window fallback and bounded-quality fallback, before any fallback
  post-processing mutates actions;
- it records assigned/opened/final-leg wait agents, improving turn/free-forward
  waits, occupied-forward waits, blocker action classes, simple two-agent
  repairability, and requester/blocker component sizes.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | entry timeouts | window fallbacks | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| fallback repair-shape diagnostic only | `546` | `2585/2585` | `0` | `93` | `0.85s` | `1.30GiB` | `76.6s` | diagnostic only |

Sampled diagnostic totals from emitted rows every 100 ticks:

| signal | sampled total |
|---|---:|
| assigned waits | `2214` |
| improving turn waits | `1468` |
| improving forward-free waits | `507` |
| improving forward-blocked waits | `5` |
| two-agent wait-repairable pairs | `0` |
| size-2 blocker components | `5` |
| blocker components size `>=5` | `0` |

Conclusion:

- the fallback bottleneck is not a dense local blocker graph. The sampled
  occupied-forward signal is tiny (`5`), and no simple two-agent wait repair
  appears;
- most repair-shaped waits are either orientation work or free forward progress
  that fallback chose not to execute. This matches the earlier failures of
  one-step final-leg repair, local RHPP, paired-yield selection, and
  multi-traffic greedy overlays: forcing isolated actions after fallback
  creates churn but does not create durable task conversion;
- do not build the previously considered paired/blocker repair module unless a
  future hidden run shows a materially different blocker distribution;
- the next architectural target should sit above fallback mutation: task/route
  ownership and active-window turnover, not another local collision repair.

## 2026-04-29 Default-Fallback Multi-Step Horizon Probe

Implementation:

- added a default-off iron-only override for the `num_steps` argument passed to
  `DefaultPlanner::plan` in bounded-window and bounded-quality fallback;
- enable with `LORR_IRON_DEFAULT_FALLBACK_NUM_STEPS=<N>`;
- default behavior is unchanged when the env var is unset;
- the intent was to test whether giving fallback a longer PIBT rollout window
  would turn the many orientation/free-progress waits into durable progress
  without manual action rewriting.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | entry timeouts | window fallbacks | planner max | planner mean | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| fallback `num_steps=2` | `237` | `2282/2282` | `0` | `93` | `0.92s` | `0.83s` | `1.28GiB` | `92.4s` | reject |

Conclusion:

- simply increasing fallback planning depth is harmful. It burns planner budget,
  reduces scheduler assignment turnover (`2585 -> 2282`), and collapses
  completions (`553` gate vs `237`);
- do not sweep `num_steps=3/4`. The failure is large enough that this is not a
  tuning issue;
- keep the override as a default-off diagnostic only;
- next work should target an explicit route/assignment ownership layer before
  fallback, with strict completion-gate validation, rather than asking
  DefaultPlanner fallback to own a longer horizon for all agents.

## 2026-04-29 Active-Cap Overflow Admission Probe

Implementation:

- added a default-off iron-only scheduler probe in
  `src/combined_track_scheduler.cpp`;
- enable with `LORR_IRON_ACTIVE_CAP_OVERFLOW_ENABLE=1`;
- when active assignments are already at the active cap, the default scheduler
  returns immediately. This probe instead allows a small additional assignment
  budget to flow through the existing huge-instance completion selector and
  assignment path;
- controls:
  - `LORR_IRON_ACTIVE_CAP_OVERFLOW_START_TIMESTEP`;
  - `LORR_IRON_ACTIVE_CAP_OVERFLOW_END_TIMESTEP`;
  - `LORR_IRON_ACTIVE_CAP_OVERFLOW_BUDGET`;
  - `LORR_IRON_ACTIVE_CAP_OVERFLOW_MAX_OVER_CAP`;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---|
| overflow budget `16`, max over-cap `64`, start `500` | `547` | `2584/2584` | `0` | `0.76s` | `1.31GiB` | `78.8s` | reject |
| overflow budget `4`, max over-cap `16`, start `500` | `545` | `2581/2581` | `0` | `0.82s` | `1.29GiB` | `78.8s` | reject |

Conclusion:

- the narrow overflow path does not pass the `553` hard gate. Smaller overflow
  is not safer; it loses even more completions;
- this rejects the hypothesis that the main issue is merely a lack of new task
  entry while the cap is full. Adding new assignments beyond the cap perturbs
  the active set and does not improve short-window conversion;
- do not continue overflow-budget or max-over-cap sweeps;
- keep the interface default-off only as a future diagnostic;
- next architecture branch should diagnose and then replace low-conversion
  active assignments, or move long final-leg route ownership into the planner
  before fallback. It should not increase active volume blindly.

## 2026-04-29 Final-Leg Stalled Release Probe

Implementation:

- added a default-off iron-only scheduler probe in
  `src/combined_track_scheduler.cpp`;
- enable with `LORR_IRON_FINAL_LEG_STALLED_RELEASE_ENABLE=1`;
- the probe tracks agents whose active assignment is already on the final leg
  (`idx_next_loc > 0` and the next location is the last task location), then
  counts repeated calls with the same task/index/distance;
- once a final-leg assignment is old, far from target, and repeatedly stalled,
  the probe releases a very small number of these assignments back into
  `free_agents/free_tasks`;
- controls:
  - `LORR_IRON_FINAL_LEG_STALLED_RELEASE_START_TIMESTEP`;
  - `LORR_IRON_FINAL_LEG_STALLED_RELEASE_MIN_STALLED_CALLS`;
  - `LORR_IRON_FINAL_LEG_STALLED_RELEASE_MIN_DISTANCE`;
  - `LORR_IRON_FINAL_LEG_STALLED_RELEASE_MIN_AGE`;
  - `LORR_IRON_FINAL_LEG_STALLED_RELEASE_BUDGET_PER_CALL`;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| final-leg stalled release, start `500`, calls `30`, min distance `256`, age `300`, budget `2` | `550` | `2666/2666` | `404` | `0` | `0.82s` | `1.30GiB` | `76.6s` | hard reject |

Conclusion:

- this result is a semantic failure, not a parameter miss. Even though the
  finished count is close to the `553` local gate, the probe creates hundreds
  of schedule errors;
- opened/final-leg assignments cannot be released by directly setting
  `proposed_schedule[agent] = -1` and reintroducing the task to
  `free_tasks`. That bypasses task-manager invariants for already-opened work;
- do not continue this release/reassignment direction for final-leg tasks;
- future variants must preserve scheduler semantics:
  - only release unopened assignments through the existing unopened-release
    path; or
  - keep the same task owner and change planner-side route/action selection;
  - if reassignment is needed, introduce an explicit safe task handoff API
    rather than mutating `proposed_schedule` directly;
- the next architecture work should focus on planner-side route ownership or a
  safe low-conversion active-assignment diagnostic before changing assignment
  ownership.

## 2026-04-29 Current Default Reproducibility Recheck

After rejecting the final-leg release probe, reran the current source default
to verify that the newly added default-off probes did not silently alter the
submission path.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | env mode | finished | assigned/kept | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| current source default | standard LORR env | `547` | `2584/2584` | `0` | `0` | `0.87s` | `1.28GiB` | `80.8s` | below `553` gate |
| current source default | `LORR_BENCH_CLEAN_DEFAULT=1` | `549` | `2583/2583` | `0` | `0` | `0.79s` | `1.30GiB` | `77.6s` | below `553` gate |

Conclusion:

- the current default remains realtime-safe and memory-safe, but it does not
  reproduce the protected `553 @1000` reference;
- clean-default mode only recovers `+2` tasks, so the regression is not caused
  by stray local `LORR_*` environment variables;
- keep `553` as the promotion threshold. A candidate that only beats the latest
  `547/549` rerun but fails `553` must still be rejected;
- do not stack additional micro-probes on top of the current default. The next
  work should either:
  - isolate the exact source/runtime difference that produced the `553`
    reference; or
  - move to a larger planner-side ownership change that beats `553` directly
    under clean-default validation.

## 2026-04-29 Explicit Candidate Recheck

Testing note:

- `LORR_BENCH_CLEAN_DEFAULT=1` is only valid for default-path reproduction.
  The benchmark wrapper clears all `LORR_*` variables before launching
  `lifelong`, so it also clears explicit candidate flags such as
  `LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_ENABLE=1`;
- explicit candidate tests must therefore use standard mode, with the active
  env recorded from `raw/iron.active_lorr_env.txt`;
- clean-default reruns with candidate flags set are invalid candidate tests and
  should be treated as default-path repeats.

Rechecked the two closest planner-side, task-owner-preserving probes on
`iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | mode | finished | assigned/kept | entry timeouts | planner max | peak RSS | decision |
|---|---|---:|---:|---:|---:|---:|---|
| rebuilt current default | clean default | `549` | `2584/2584` | `0` | `0.81s` | `1.28GiB` | below `553` gate |
| local RHPP forward-request only | standard explicit env | `547` | `2588/2588` | `0` | `0.87s` | `1.30GiB` | reject |
| turn-forward commit, budget `64`, min distance `64` | standard explicit env | `551` | `2585/2585` | `0` | `0.81s` | `1.29GiB` | reject |

Conclusion:

- the previous `552` local-RHPP/turn-forward signals are not currently
  reproducible above the `553` protected threshold;
- turn-forward commit still has a weak positive short-window signal relative
  to the latest clean default (`551` vs `549`), but it remains insufficient and
  should stay default-off;
- local RHPP forward-request now loses to default and should not be stacked
  with other fallback patches;
- this reinforces the architecture decision: stop adding post-window fallback
  patches. The next viable branch must move ownership earlier into bounded
  planner selection or task-route commitment, while preserving task ownership
  and avoiding scheduler-side release of opened work.

## 2026-04-29 Bounded Route-Commitment Diagnostic

Implementation:

- added a default-off iron-only bounded-planner diagnostic in
  `src/combined_track_planner_huge_instance_pipeline.cpp`;
- enable with
  `LORR_IRON_BOUNDED_ROUTE_COMMITMENT_DIAGNOSTICS_ENABLE=1`;
- diagnostic output tag: `[LORR_IRON_BOUNDED_ROUTE_COMMIT]`;
- it tracks final-leg route commitment inside `try_plan_huge_instance_bounded`:
  selected/actionful/forward/turn/wait, same-call route continuation,
  adjacent bounded-call route continuation, task/goal switches, and waits with
  a progress target classified as free/reserved/occupied/reverse-edge/no-target;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | bounded invocations | window fallbacks | selected/actionful/forward/blocked FW | schedule errors | planner max | peak RSS | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| route-commit diagnostic, interval `1` | `548` | `7` | `93` | `14336/10805/9420/6` | `0` | `0.77s` | `1.31GiB` | diagnostic only |

Key route-commit observations:

- bounded planner only emits seven bounded plans and still expires after the
  early window. By timestep `50`, all later planner episodes are default/window
  fallback (`window_default_fallbacks=93`);
- final-leg work appears only in later bounded calls: selected final-leg
  candidates rise from `88` at timestep `10` to `1951` at timestep `50`;
- within bounded calls, final-leg route continuity is high:
  same-call continuations reach `1463 / 1951` selected at timestep `50`;
- adjacent bounded-call continuity is also stable once final-leg work appears:
  cross-call continuations rise to `466` by timestep `50`, with
  `cross_call_changed=0`;
- direct bounded forward blockage is tiny: only `6` aggregate blocked-forward
  events and `4` route-commit waits with reserved/occupied progress targets at
  timestep `50`;
- most final-leg waits inside bounded planning are no-progress target waits
  (`13` at timestep `50`), not classic occupied-forward conflicts.

Conclusion:

- the local bottleneck is not a missing one-step unblocking heuristic inside
  the early bounded planner. The early bounded route decisions are mostly
  continuous and rarely blocked;
- the structural gap is ownership after bounded expiration: final-leg traffic
  is handed back to default fallback for most of the run, so route commitment
  disappears exactly when long final-leg assignments dominate;
- next optimization should build a post-window route-owner layer or a cheap
  rolling-horizon bounded continuation that preserves current task owners and
  commits short route segments. It should be gated by observed final-leg mass
  and expected route continuity, not by static terrain filters or blind active
  cap increases;
- reject further micro-tuning of assignment filters, blocked-forward penalties,
  and one-step final-leg repair unless a new diagnostic shows a larger
  bottleneck than the current `93` fallback episodes.

## 2026-04-29 Route-Mass Conditional Bounded Continuation Trial

Rationale:

- the route-commitment diagnostic showed that final-leg route ownership
  disappears after bounded planning expires;
- instead of another post-window action overlay, tested whether an existing
  conditional bounded extension can serve as a cheap rolling continuation when
  final-leg mass is high.

Candidate env on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

```
LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_ENABLE=1
LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_START_TIMESTEP=60
LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_MAX_TIMESTEP=1000
LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_INTERVAL_TIMESTEP=10
LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_DISTANCE=512
LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_MIN_FINAL_CLOSE_AGENTS=64
LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_MIN_OPENED_WAIT_AGENTS=0
LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_ACTIVE_CAP=512
LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_HORIZON_CAP=2
LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_MAX_USES=20
```

Result:

| branch | finished | bounded invocations | window fallbacks | selected/actionful/forward/blocked FW | assigned/kept | entry timeouts | planner max | peak RSS | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| route-mass conditional bounded H2 cap512 uses20 | `446` | `27` | `73` | `34816/30424/28223/23` | `2212/2483` | `0` | `0.75s` | `1.28GiB` | hard reject |

Conclusion:

- adding bounded planning after expiry can be runtime-safe, but it badly hurts
  completion throughput (`548` diagnostic/default-scale reference vs `446`);
- the extra bounded calls increased local motion/yield counters but reduced
  assignment turnover and finished tasks. The issue is not simply that bounded
  planning should run longer;
- do not continue broad route-mass conditional bounded sweeps. The next
  architecture branch must be narrower: a post-window route-owner slot that
  commits a small number of stable final-leg owners without replacing the
  whole fallback planner episode.

## 2026-04-29 Stable Route-Slot Post-Window Trial

Implementation:

- added a default-off iron-only post-window route-slot overlay in
  `src/combined_track_planner.cpp`;
- enable with
  `LORR_IRON_POST_WINDOW_FINAL_LEG_STABLE_ROUTE_SLOT_ENABLE=1`;
- the overlay tracks stable final-leg owners by `(task_id, target_location,
  desired_orientation)` and only touches agents whose fallback plan is
  `W, W`;
- it can commit either `FW` or `turn, FW` for a small candidate set after the
  default fallback planner, with step-0/step-1 vertex and edge reservations;
- useful controls:
  `LORR_IRON_POST_WINDOW_FINAL_LEG_STABLE_ROUTE_SLOT_BUDGET`,
  `LORR_IRON_POST_WINDOW_FINAL_LEG_STABLE_ROUTE_SLOT_MIN_STABLE_TICKS`,
  `LORR_IRON_POST_WINDOW_FINAL_LEG_STABLE_ROUTE_SLOT_MIN_DISTANCE`, and
  `LORR_IRON_POST_WINDOW_FINAL_LEG_STABLE_ROUTE_SLOT_STDOUT`;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | window fallbacks | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| stable route-slot, budget `32`, stable ticks `2`, min distance `64` | `544` | `2586/2586` | `93` | `0` | `0` | `0.78s` | `1.30GiB` | `78.1s` | hard reject |
| same branch with stdout diagnostics | `550` | `2588/2588` | `93` | `0` | `0` | `0.75s` | `1.33GiB` | `77.1s` | reject |

Stdout diagnostics from the second run:

- route-slot work appears only after fallback has taken over:
  `timestep=600` applied `32`, `timestep=700` applied `1`,
  `timestep=800` applied `32`, while timesteps `500` and `900` applied `0`;
- candidates can exist (`512` at timestep `700`), but most are rejected
  because the fallback baseline is not a clean two-wait slot or because the
  desired orientation is not a single-turn/forward move;
- vertex/edge conflict rejections are nearly absent. This is not a collision
  bottleneck; it is a weak timing/ownership layer.

Conclusion:

- fallback-layer two-step stable owner-slot is rejected. It is safe and cheap,
  but it does not beat the protected `553 @1000` hard gate;
- the positive work it performs is too sparse and too late. It patches a few
  `W, W` slots after DefaultPlanner has already decided the episode, so it
  cannot restore long-run route ownership;
- do not continue budget/min-distance/stable-tick sweeps for this overlay;
- the next architecture attempt should move stable final-leg ownership earlier:
  either inside bounded planner continuation, or inside a true planner-owned
  subset that builds the short route segment before default fallback decisions
  are fixed.

## 2026-04-29 DefaultPlanner Stable Final-Leg Priority Trial

Implementation:

- added a default-off iron-only priority signal inside
  `default_planner/planner.cpp`;
- enable with
  `LORR_IRON_DEFAULT_PLANNER_FINAL_LEG_STABLE_PRIORITY_ENABLE=1`;
- the signal runs before PIBT ordering, not after fallback action generation;
- it tracks stable final-leg owners by `(task_id, target_location,
  desired_orientation)` and adds a bounded priority bonus to candidates that
  remain stable for enough planner cycles;
- useful controls:
  `LORR_IRON_DEFAULT_PLANNER_FINAL_LEG_STABLE_PRIORITY_BONUS`,
  `LORR_IRON_DEFAULT_PLANNER_FINAL_LEG_STABLE_PRIORITY_MAX_AGENTS`,
  `LORR_IRON_DEFAULT_PLANNER_FINAL_LEG_STABLE_PRIORITY_MIN_STABLE_TICKS`,
  `LORR_IRON_DEFAULT_PLANNER_FINAL_LEG_STABLE_PRIORITY_MIN_DISTANCE`, and
  `LORR_IRON_DEFAULT_PLANNER_FINAL_LEG_STABLE_PRIORITY_STDOUT`;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | window fallbacks | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| stable final-leg priority, bonus `5`, max agents `256` | `549` | `2585/2585` | `93` | `0` | `0` | `0.84s` | `1.30GiB` | `76.8s` | reject |
| stable final-leg priority, bonus `5`, max agents `64` | `547` | `2587/2587` | `93` | `0` | `0` | `0.76s` | `1.30GiB` | `77.8s` | reject |
| stable final-leg priority, per-agent once per planner cycle, bonus `5`, max agents `256` | `547` | `2587/2587` | `93` | `0` | `0` | `0.79s` | `1.32GiB` | `76.6s` | reject |

Stdout diagnostics:

- the corrected scope now hits iron fallback episodes. At timestep `600`,
  there are hundreds of final-leg stable candidates, and the priority branch
  can apply up to the configured max-agent cap;
- after preventing the same agent from receiving the bonus repeatedly in one
  planner cycle, internal multi-step refresh can still expose many distinct
  final-leg candidates in the same fallback episode;
- reducing the cap from `256` to `64` did not improve completion throughput.

Conclusion:

- this rejects the idea that a simple PIBT ordering bonus is enough to recover
  post-window route ownership. It is earlier than post-fallback overlays, but
  still too indirect: PIBT may reorder agents without guaranteeing route
  segment commitment or preserving assignment turnover;
- do not continue bonus/cap/min-distance sweeps for this priority-only branch;
- keep the interface default-off as a diagnostic and possible ingredient for a
  later planner-owned subset, but do not promote it;
- next architecture branch should build an explicit short route segment for a
  bounded subset of stable final-leg owners and arbitrate it against fallback,
  instead of only changing PIBT priority order.

## 2026-04-29 Explicit Short Route Segment Arbitration Trial

Implementation:

- added a default-off iron-only fallback overlay in
  `src/combined_track_planner.cpp`;
- enable with `LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_ENABLE=1`;
- the branch tracks stable final-leg owners and builds a short greedy segment
  toward the task target for a bounded subset;
- the proposal is scored, then accepted only if it improves the local segment
  score and passes vertex/reverse-edge checks against the remaining fallback
  baseline plus already accepted segment proposals;
- useful controls:
  `LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_HORIZON`,
  `LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_BUDGET`,
  `LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_MIN_DISTANCE`,
  `LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_MIN_STABLE_TICKS`,
  `LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_MAX_CANDIDATES`,
  `LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_MIN_SCORE_GAIN`, and
  `LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_STDOUT`;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | window fallbacks | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| short segment `horizon=4`, `budget=64`, `min_gain=12` | `548` | `2587/2587` | `93` | `0` | `0` | `0.94s` | `1.56GiB` | `86.1s` | reject |
| short segment `horizon=3`, `budget=16`, `min_gain=24` | `542` | `2581/2581` | `93` | `0` | `0` | `0.80s` | `1.37GiB` | `80.6s` | reject |
| short segment + immediate blocker-yield, `horizon=4`, `budget=64`, `min_gain=12` | `546` | `2586/2586` | `93` | `0` | `0` | `0.87s` | `1.57GiB` | `84.4s` | reject |

Stdout diagnostics:

- `horizon=4,budget=64` commits many local segments after fallback starts:
  timesteps `600/700/800/900` each accepted up to `64` proposals and changed
  about `108-127` action slots;
- vertex/reverse-edge conflict rejections are rare, so this branch is not
  failing because of local collision arbitration;
- the stricter `horizon=3,budget=16,min_gain=24` variant still commits every
  sampled post-window episode but drops further to `542`, which rules out a
  simple "too many local rewrites" explanation.
- the blocker-yield extension adds
  `LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_BLOCKER_YIELD_ENABLE`, but it
  saw only `2` immediate blocker-yield candidates across the sampled post-window
  rows and accepted `0`; the branch still committed `64` owner segments per
  sampled episode while falling to `546`.

Conclusion:

- explicit single-agent short route segments are safe but do not improve
  completion throughput, and both tested variants fail the protected
  `553 @1000` hard gate;
- immediate blocker-yield does not activate often enough to explain the lost
  throughput. The key failure is earlier than one-cell occupancy: the owner
  route proposal is locally conflict-free but still does not create completed
  tasks;
- do not continue horizon/budget/min-score sweeps for owner-only segments or
  one-step blocker-yield variants;
- the next branch should move out of fallback overlays and into pre-fallback
  active-set selection: either a true rolling-horizon subset with completion
  turnover gates, or a scheduler-side admission change that prevents the
  long-final-leg wave from dominating the post-window active set.

## 2026-04-29 Active-Set Turnover Admission Score Trial

Implementation:

- added a default-off iron-only scheduler admission score in
  `src/combined_track_scheduler.cpp`;
- enable with
  `LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_ENABLE=1`;
- the score does not release opened/final-leg tasks. It only changes candidate
  ordering for newly admitted completion tasks when the current active set is
  already dominated by final-leg work;
- trigger controls:
  `LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_START_TIMESTEP`,
  `LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_MIN_ACTIVE`, and
  `LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_MIN_FINAL_LEG_PCT`;
- penalty controls:
  `LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_MIN_REMAINING`,
  `LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_WEIGHT`,
  `LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_DIVISOR`, and
  `LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_MAX_PENALTY`;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| turnover score `min_remaining=384`, `weight=4`, `divisor=16`, `max=512` | `546` | `2585/2585` | `0` | `0` | `0.83s` | `1.26GiB` | `82.6s` | reject |
| turnover score `min_remaining=512`, `weight=2`, `divisor=32`, `max=256` | `548` | `2591/2591` | `0` | `0` | `0.83s` | `1.29GiB` | `81.6s` | reject |

Stdout diagnostics:

- the trigger is real after the active-cap switch. At timestep `600`, the
  active set has about `2030` assignments and about `1930` final-leg
  assignments, so the pressure gate is active;
- strong line `384/4/16/512` penalized roughly `7960` candidates per sampled
  post-window row, with penalty sums around `1.66M-1.69M`;
- conservative line `512/2/32/256` still penalized roughly `7950` candidates
  per row, with penalty sums around `355k-362k`, and recovered only to `548`.

Conclusion:

- scheduler-side long-remaining admission scoring is realtime-safe and
  semantics-safe, but it still fails the protected `553 @1000` hard gate;
- this rejects the narrow hypothesis that selecting shorter newly admitted
  tasks after the cap switch is enough to repair iron. The active set is already
  dominated by opened/final-leg owners, and changing the few new admissions
  cannot restore route ownership;
- do not continue scalar active-set turnover score sweeps;
- the next branch should be a planner-owned active subset before fallback:
  select a bounded set of existing final-leg owners, preserve their task
  ownership, and commit a joint rolling-horizon segment only when it improves
  local route progress without reducing scheduler turnover.

## 2026-04-29 Pre-Fallback Final-Leg Owner Subset Trial

Implementation:

- added a default-off iron-only pre-fallback owner-subset planner branch in
  `src/combined_track_planner.cpp`;
- enable with
  `LORR_IRON_PRE_FALLBACK_FINAL_LEG_OWNER_SUBSET_ENABLE=1`;
- the branch selects long final-leg owners before the DefaultPlanner fallback,
  commits one local greedy step for selected owners, and sets non-selected
  agents to wait;
- controls:
  `LORR_IRON_PRE_FALLBACK_FINAL_LEG_OWNER_SUBSET_START_TIMESTEP`,
  `LORR_IRON_PRE_FALLBACK_FINAL_LEG_OWNER_SUBSET_HORIZON`,
  `LORR_IRON_PRE_FALLBACK_FINAL_LEG_OWNER_SUBSET_BUDGET`,
  `LORR_IRON_PRE_FALLBACK_FINAL_LEG_OWNER_SUBSET_MIN_DISTANCE`,
  and `LORR_IRON_PRE_FALLBACK_FINAL_LEG_OWNER_SUBSET_MAX_CANDIDATES`;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | fallback calls | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| pre-fallback owner subset `horizon=1`, `budget=128`, `min_distance=128` | `157` | `2205/2205` | `94` | `0` | `0` | `0.79s` | `0.99GiB` | `52.2s` | hard reject |

Stdout diagnostics:

- the branch activates as intended after timestep `500`;
- each sampled row selected the full `128` owner budget;
- candidate volume stayed high: about `341-379` valid owner candidates per
  sampled row;
- simple local conflict rejections were not the bottleneck: reverse-edge and
  next-reservation rejections were `0`, while occupied-forward rejections rose
  from `2` at timestep `500` to `47` at timestep `900`;
- all accepted actions were forward moves in this trial, with no turn-only
  commits.

Conclusion:

- this branch is safe and fast, but it is not viable. Returning directly from a
  small owner-subset branch bypasses DefaultPlanner action coverage and
  collapses both assignment turnover and completions;
- do not continue budget, distance, or horizon sweeps for any branch that sets
  all non-selected agents to wait and bypasses the fallback planner;
- the next branch must be fallback-compatible: either preseed/priority hints
  that DefaultPlanner can incorporate, or a baseline-arbitrated joint subset
  that first computes the normal fallback action vector and only replaces a
  bounded selected subset when the local comparison is clearly better.

## 2026-04-29 Default-Fallback Owner Arbitration Trial

Implementation:

- added a default-off iron-only post-DefaultPlanner owner arbitration branch in
  `src/combined_track_planner.cpp`;
- enable with
  `LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_OWNER_ARBITRATION_ENABLE=1`;
- the branch preserves the full DefaultPlanner action vector, scores a local
  final-leg owner proposal against the baseline first action, removes that
  owner's baseline action from the one-step conflict table, and only commits
  the replacement when the proposal is score-positive and has no vertex or
  reverse-edge conflict;
- controls:
  `LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_OWNER_ARBITRATION_START_TIMESTEP`,
  `LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_OWNER_ARBITRATION_BUDGET`,
  `LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_OWNER_ARBITRATION_MIN_DISTANCE`,
  `LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_OWNER_ARBITRATION_MAX_CANDIDATES`,
  and `LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_OWNER_ARBITRATION_MIN_SCORE_GAIN`;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | fallback calls | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| owner arbitration `budget=128`, `min_distance=96`, `min_score_gain=4` | `541` | `2579/2579` | `93` | `0` | `0` | `0.85s` | `1.46GiB` | `83.4s` | hard reject |
| owner arbitration `budget=64`, `min_distance=96`, `min_score_gain=16` | `547` | `2585/2585` | `93` | `0` | `0` | `0.83s` | `1.35GiB` | `80.3s` | reject |

Stdout diagnostics:

- loose scoring commits too many turn actions: after timestep `600`, it applies
  the full `128` budget per sampled row with only `39-76` forward actions and
  `52-89` turn actions;
- stronger scoring removes the turn actions and leaves only `12-22` forward
  actions per sampled row after timestep `600`, but still reaches only `547`;
- conflict rejection is not the limiting factor in either run: vertex rejects
  stay at `0-4` per sampled row and reverse-edge rejects stay at `0`.

Conclusion:

- preserving the DefaultPlanner baseline fixes the catastrophic action-coverage
  failure from the pre-fallback owner-subset branch, but one-step owner action
  arbitration still fails the protected `553 @1000` gate;
- the bottleneck is not local one-step collision filtering. The local proposals
  are usually conflict-free, but they do not improve global task completion;
- stop post-fallback one-step owner arbitration sweeps. The next architecture
  branch should change which tasks enter and stay in the active set together
  with route ownership, not only patch the first action after planning.

## 2026-04-29 Active-Pressure Unopened Release Trial

Implementation:

- added a default-off iron-only scheduler active-set replacement branch in
  `src/combined_track_scheduler.cpp`;
- enable with `LORR_IRON_ACTIVE_PRESSURE_UNOPENED_RELEASE_ENABLE=1`;
- the branch only releases unopened assignments (`idx_next_loc == 0`) back to
  `free_agents/free_tasks`, so it does not touch already opened or final-leg
  task-manager state;
- trigger controls:
  `LORR_IRON_ACTIVE_PRESSURE_UNOPENED_RELEASE_START_TIMESTEP`,
  `LORR_IRON_ACTIVE_PRESSURE_UNOPENED_RELEASE_MIN_ACTIVE`, and
  `LORR_IRON_ACTIVE_PRESSURE_UNOPENED_RELEASE_MIN_FINAL_LEG_PCT`;
- release controls:
  `LORR_IRON_ACTIVE_PRESSURE_UNOPENED_RELEASE_MIN_DISTANCE`,
  `LORR_IRON_ACTIVE_PRESSURE_UNOPENED_RELEASE_MIN_AGE`,
  and `LORR_IRON_ACTIVE_PRESSURE_UNOPENED_RELEASE_BUDGET_PER_CALL`;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | fallback calls | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| active-pressure unopened release `budget=8`, `final_leg_pct=85`, `min_distance=128`, `min_age=100` | `547` | `2596/2596` | `93` | `0` | `0` | `0.79s` | `1.30GiB` | `81.4s` | reject |

Stdout diagnostics:

- the branch triggered only when final-leg pressure was very high: sampled rows
  had about `2040` active tasks and `1830-1952` final-leg tasks;
- unopened candidates were scarce by the time pressure triggered. The run
  released only `10` total unopened assignments across logged rows, usually
  `1` per row;
- release was semantics-safe in this conservative form: schedule errors stayed
  at `0`, unlike the earlier final-leg release probe.

Conclusion:

- safe unopened replacement is not enough to repair iron. It increases
  assigned/kept to `2596/2596`, but completion throughput remains below the
  `553 @1000` hard gate;
- this confirms that the problematic mass is already-opened/final-leg work,
  not a large pool of bad unopened assignments that can be safely churned;
- do not continue unopened-release threshold sweeps. The next branch should
  keep task ownership fixed and change how active final-leg owners are planned
  over multiple steps, or introduce a true safe opened-task handoff API rather
  than mutating `proposed_schedule` for opened tasks.

## 2026-04-29 Local RHPP Ownership-Preserving Probe

Implementation:

- reused the existing default-off iron-only local RHPP branch in
  `src/combined_track_planner.cpp`;
- enable with `LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_ENABLE=1`;
- added a default-off stdout diagnostic
  `LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_STDOUT=1`;
- the branch preserves task ownership and tries a small joint repair around
  final-leg owners after DefaultPlanner fallback. It only patches selected
  agents when the local joint solver improves accepted-forward/actionful
  counts;
- important controls:
  `LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_BUDGET`,
  `LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_MIN_DISTANCE`,
  `LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_MAX_CANDIDATES`,
  `LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_OPTION_LIMIT`, and
  `LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_REQUIRE_FORWARD_REQUEST`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | fallback calls | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| local RHPP `budget=64`, `min_distance=64`, forward-request only, stdout off | `551` | `2586/2586` | `93` | `0` | `0` | `0.90s` | `1.30GiB` | `82.3s` | reject; below `553` |
| same config with stdout diagnostics | `545` | `2588/2588` | `93` | `0` | `0` | `0.84s` | `1.28GiB` | `81.1s` | reject; no stable gain |
| local RHPP with `REQUIRE_FORWARD_REQUEST=0` | `548` | `2587/2587` | `93` | `0` | `1` | `1.03s` | `1.28GiB` | `82.8s` | hard reject |

Stdout diagnostics:

- forward-request-only sampled rows show many candidates but no blocked
  candidates: at timesteps `600/700/800/900`, candidates were
  `219/139/79/49`, while `blocked_candidates=0` and no clusters were applied;
- with `REQUIRE_FORWARD_REQUEST=0`, the diagnostic row at timestep `500`
  showed `candidates=0`, and the run also introduced one entry timeout;
- therefore this branch is not limited by solver capacity or budget. Its
  trigger model is too narrow for the real iron bottleneck.

Conclusion:

- preserving ownership through local RHPP is the right semantic direction, but
  the current blocked-forward two-agent trigger does not match iron's dominant
  failure mode;
- do not continue local RHPP budget/option-limit sweeps;
- next planner-side branch should select active final-leg owners directly from
  low-conversion route state, not from "waiting requester blocked by waiting
  neighbor" events. It should either:
  - build a multi-owner corridor/lane reservation for a small set of stable
    final-leg owners; or
  - add a higher-level final-leg lane ownership queue before fallback, then let
    DefaultPlanner use that queue as priority/order input.

## 2026-04-29 Final-Leg Lane Owner Queue Probe

Implementation:

- added a default-off iron-only final-leg lane owner queue in
  `src/combined_track_planner.cpp`;
- enable with
  `LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_OWNER_QUEUE_ENABLE=1`;
- the branch tracks stable final-leg owner intent per agent, groups candidates
  by coarse movement lane `(desired_orientation, row/col lane)`, and limits
  accepted owners with both a global budget and `MAX_PER_LANE`;
- it only mutates fallback output for agents whose step-0 action is `W`.
  Forward moves keep step-0 vertex / planned-next / reverse-edge checks, while
  single-turn owners can commit a two-step `turn -> FW` if step-1 reservations
  are clear;
- stdout diagnostics are available through
  `LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_OWNER_QUEUE_STDOUT=1`;
- after the first run, `rejected_turn` was split into
  `rejected_not_two_wait` and `rejected_reverse_turn` to distinguish fallback
  step-1 occupancy from true 180-degree heading mismatch.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | fallback calls | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| lane owner queue `budget=48`, `max_per_lane=2`, `lane_stride=1`, `min_distance=64`, `stable_ticks=2` | `550` | `2586/2586` | `93` | `0` | `0` | `0.89s` | `1.27GiB` | `82.3s` | reject; below `553` |
| same config with split turn diagnostics | `550` | `2589/2589` | `93` | `0` | `0` | `0.84s` | `1.29GiB` | `81.1s` | reject; confirms same bottleneck |

Stdout diagnostics:

- at timestep `600`, the branch saw `1938` final-leg agents and `863`
  waiting step-0 owners; it accepted the full budget (`48`) with `19` forward
  commits and `29` turn-forward commits;
- later rows had many candidates but almost no accepted owners:
  timestep `700` had `806` candidates but only `1` applied, timestep `800`
  had `545` candidates but only `3` applied, and timestep `900` had `289`
  candidates but only `1` applied;
- `lane_overflow=0` in every sampled row. The bottleneck is not too many owners
  competing for the same lane under this grouping;
- split diagnostics show that almost all late turn rejections are true reverse
  heading mismatches, not fallback step-1 occupancy: sampled
  `rejected_reverse_turn` at timesteps `600/700/800/900` was
  `247/527/308/142`, while `rejected_not_two_wait` was only `2/1/2/1`.

Conclusion:

- the queue is runtime-safe and does not introduce schedule errors or entry
  timeouts, but it is still an after-fallback action overlay and cannot beat
  the protected `553 @1000` gate;
- the diagnostic rules out simple lane-cap pressure and fallback step-1
  occupancy as the main iron loss. The stalled mass is made of stable final-leg
  owners already facing away from their next useful direction, so useful
  progress requires earlier multi-step orientation/position ownership, not a
  late two-step patch;
- do not continue `budget`, `MAX_PER_LANE`, or `lane_stride` sweeps. The next
  architecture step should move this owner queue before fallback and let the
  rolling/bounded planner consume it as priority input for multi-step owner
  reservations.

## 2026-04-29 Pre-Fallback Reverse-Turn Frontier Reserve Probe

Implementation:

- added a default-off iron-only pre-fallback reserve in
  `src/combined_track_planner_huge_instance_route.cpp`;
- enable with
  `LORR_IRON_PRE_FALLBACK_REVERSE_TURN_FRONTIER_RESERVE_ENABLE=1`;
- the branch runs in `trim_large_instance_frontier`, before bounded planner
  local PIBT ordering. It detects final-leg owners whose dominant
  distance-improving direction is opposite their current heading, then reserves
  a bounded slice of the active frontier for them;
- useful controls:
  `LORR_IRON_PRE_FALLBACK_REVERSE_TURN_FRONTIER_RESERVE_BUDGET`,
  `LORR_IRON_PRE_FALLBACK_REVERSE_TURN_FRONTIER_RESERVE_MIN_DISTANCE`,
  `LORR_IRON_PRE_FALLBACK_REVERSE_TURN_FRONTIER_RESERVE_START_TIMESTEP`, and
  `LORR_IRON_PRE_FALLBACK_REVERSE_TURN_FRONTIER_RESERVE_STDOUT`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | fallback calls | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| reverse-turn frontier reserve `budget=64`, `min_distance=64`, start `500` | `542` | `2585/2585` | `93` | `0` | `0` | `0.87s` | `1.29GiB` | `81.1s` | hard reject |
| same env after stdout fix | `548` | `2587/2587` | `93` | `0` | `0` | `0.82s` | `1.26GiB` | `84.4s` | reject; reserve stdout did not trigger |
| reverse-turn task-priority soft bonus `250` | `546` | `2583/2583` | `93` | `0` | `0` | `0.86s` | `1.29GiB` | `78.6s` | reject |

Conclusion:

- reserve stdout did not trigger even after printing on every reserve call,
  which means the local `@1000` bottleneck is not caused by reverse-turn owners
  being dropped by `trim_large_instance_frontier`;
- adding a task-priority soft bonus is also harmful (`546`), so simply ordering
  reverse-turn owners earlier inside bounded/local PIBT does not produce enough
  useful multi-step orientation progress;
- do not promote either interface and do not continue reserve/bonus sweeps;
- the next architecture step should add explicit multi-step turn reservation
  for a tiny final-leg reverse-turn subset, with a commit gate based on
  accepted-forward/actionful improvement, instead of manipulating frontier
  membership or scalar priority.

## 2026-04-29 Post-Window Reverse-Turn Multi-Step Commit Probe

Implementation:

- added a default-off iron-only three-step reverse-turn overlay in
  `src/combined_track_planner.cpp`;
- enable with
  `LORR_IRON_POST_WINDOW_FINAL_LEG_REVERSE_TURN_COMMIT_ENABLE=1`;
- the branch only touches final-leg agents whose fallback output is exactly
  `W,W,W` and whose distance-improving orientation is opposite their current
  heading;
- it commits `CR,CR,FW` with step-2 vertex and reverse-edge reservation checks.
  This is a narrow test of whether explicit multi-step orientation reservation
  can recover the reverse-turn population found by the lane-owner diagnostics;
- useful controls:
  `LORR_IRON_POST_WINDOW_FINAL_LEG_REVERSE_TURN_COMMIT_BUDGET`,
  `LORR_IRON_POST_WINDOW_FINAL_LEG_REVERSE_TURN_COMMIT_MIN_DISTANCE`,
  `LORR_IRON_POST_WINDOW_FINAL_LEG_REVERSE_TURN_COMMIT_MAX_CANDIDATES`, and
  `LORR_IRON_POST_WINDOW_FINAL_LEG_REVERSE_TURN_COMMIT_STDOUT`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | fallback calls | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| reverse-turn commit `budget=16`, `min_distance=64` | `544` | `2583/2583` | `93` | `0` | `0` | `0.80s` | `1.30GiB` | `79.6s` | hard reject |

Stdout diagnostics:

- the branch applied the full `16` budget at timesteps `600/700/800/900`,
  adding `16` forward-gain and `48` actionful-gain each sampled row;
- conflicts were not the limiting factor: `rejected_step2_vertex=0` and
  `rejected_step2_edge=0` in sampled rows;
- most candidates were not true reverse-turn candidates after the stricter
  `W,W,W` gate: sampled `rejected_not_reverse` was `74/97/109/94`.

Conclusion:

- the three-step overlay is mechanically safe but still loses throughput.
  Forcing delayed `turn,turn,FW` after fallback does not translate into more
  completions even when step-2 reservations are clear;
- this rules out another post-fallback action overlay as the main fix. The
  useful direction is earlier route-level ownership: the bounded planner or
  task-frontier handoff must choose a target/heading that avoids creating large
  reverse-turn tails in the first place;
- do not continue increasing `budget` or lowering `min_distance`. The next
  architecture branch should target task-frontier handoff / optimistic target
  selection so final-leg owners approach the last target with a compatible
  heading before fallback begins.

## 2026-04-29 Task-Frontier Reverse-Heading Gate Probe

Implementation:

- added a default-off iron-only handoff commit gate in
  `src/combined_track_planner.cpp`;
- enable with
  `LORR_IRON_TASK_FRONTIER_HANDOFF_REVERSE_HEADING_GATE_ENABLE=1`;
- the branch checks dynamic fresh handoff proposals before mutating the
  frontier candidate. It only rejects proposals whose target is the final task
  leg and whose target direction is opposite the agent's current heading;
- useful controls:
  `LORR_IRON_TASK_FRONTIER_HANDOFF_REVERSE_HEADING_GATE_UNTIL_TIMESTEP` and
  `LORR_IRON_TASK_FRONTIER_HANDOFF_REVERSE_HEADING_GATE_STDOUT`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | fallback calls | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| reverse-heading gate until `1000` | `552` | `2586/2586` | `93` | `0` | `0` | `0.79s` | `1.30GiB` | `82.1s` | reject |

Stdout diagnostics:

- total dynamic fresh handoff proposals/admissions remained `30/30`;
- sampled gate rows checked only `3` proposals per call and saw no reverse-turn
  targets: all candidates were forward-aligned or single-turn;
- aggregate metrics also stayed at `dynamic_fresh_handoff_rejected=0`, so this
  branch did not actually remove the reverse-turn tail population observed in
  post-window diagnostics.

Conclusion:

- final-leg reverse-turn tails are not mainly introduced by the current dynamic
  fresh handoff commit path, at least on local `@1000`;
- keep the interface default-off for future diagnosis, but do not promote it or
  spend more sweeps on handoff rejection;
- the next non-micro direction should move earlier than handoff rejection:
  rebuild optimistic target selection / assignment-side target choice so agents
  receive heading-compatible final-leg targets before they enter the bounded
  planner window.

## 2026-04-29 Assignment / Completion Candidate Selection Probes

Implementation:

- tested the existing default-off assignment-time executable-slot gate:
  `LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_ENABLE=1`;
- tested the existing GPU-guided completion candidate refinement:
  `LORR_HUGE_COMPLETION_GUIDED_REFINE_ENABLE=1`,
  `LORR_HUGE_COMPLETION_GUIDED_REFINE_MULTIPLIER=2`,
  `LORR_HUGE_COMPLETION_GUIDED_PROBE_MAX_AGENTS=256`;
- added a lighter default-off iron-only completion candidate score:
  `LORR_IRON_COMPLETION_EXECUTABLE_PICKUP_SCORE_ENABLE=1`. It estimates the
  nearest free agent for each candidate pickup and adjusts the task selection
  score by whether that nearest agent can make immediate heading-compatible
  progress. This keeps the idea earlier than handoff/planning, but avoids the
  broad GPU guided-cost launch pattern.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | fallback calls | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| assignment executable-slot gate default | `549` | `2586/2586` | `93` | `0` | `0` | `0.84s` | `1.26GiB` | `79.6s` | reject |
| GPU guided completion refine `m=2`, `probe_agents=256` | `113` | `2145/2145` | `57` | `0` | `360` | `5.46s` | `1.07GiB` | `94.1s` | hard reject; timeout |
| completion executable-pickup score default | `548` | `2587/2587` | `93` | `0` | `0` | `0.82s` | `1.24GiB` | `80.6s` | reject |

Conclusion:

- assignment-time nearest-agent heading compatibility is not enough. Both the
  direct assignment gate and completion candidate pickup score lose throughput;
- broad GPU-guided candidate refinement is currently unusable on local `@1000`:
  it produced `360` entry timeouts and only `113` completions. The GPU work must
  not be invoked across broad candidate/target sets in the scheduler;
- the consistent failure mode is not missing a small heading penalty. The next
  architecture branch should change route ownership inside the planner window:
  persistent corridor/goal ownership with rolling-horizon PP, plus a hard
  quality gate against the current per-instance baseline.

## 2026-04-29 Planner-Window Corridor Ownership Probe

Implementation:

- first re-tested the existing default-off proactive requester corridor path:
  `LORR_HUGE_PROACTIVE_REQUESTER_CORRIDOR_ENABLE=1`;
- added a default-off iron-only early final-leg owner seed in
  `src/combined_track_planner_huge_instance_route.cpp` and
  `src/combined_track_planner_huge_instance_pipeline.cpp`;
- enable with `LORR_IRON_EARLY_FINAL_LEG_CORRIDOR_OWNER_ENABLE=1`;
- useful controls:
  `LORR_IRON_EARLY_FINAL_LEG_CORRIDOR_OWNER_BUDGET`,
  `LORR_IRON_EARLY_FINAL_LEG_CORRIDOR_OWNER_ACTIVE_LIMIT`,
  `LORR_IRON_EARLY_FINAL_LEG_CORRIDOR_OWNER_MIN_DISTANCE`,
  `LORR_IRON_EARLY_FINAL_LEG_CORRIDOR_OWNER_MAX_ETA_TICKS`,
  `LORR_IRON_EARLY_FINAL_LEG_CORRIDOR_OWNER_START_TIMESTEP`, and
  `LORR_IRON_EARLY_FINAL_LEG_CORRIDOR_OWNER_STDOUT`;
- the branch seeds stable final-leg corridor owners before frontier trim and
  completion/executable candidate selection, then lets the existing requester
  corridor reservation/priority logic consume those owners inside the bounded
  planner window.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | fallback calls | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| existing proactive requester corridor default | `544` | `2586/2586` | `93` | `0` | `0` | `0.83s` | `1.30GiB` | `81.1s` | reject |
| early final-leg corridor owner default | `547` | `2583/2583` | `93` | `0` | `0` | `0.80s` | `1.30GiB` | `79.4s` | reject |
| early owner + `LORR_HUGE_REQUESTER_CORRIDOR_CONTRACT_ENABLE=0` | `545` | `2586/2586` | `93` | `0` | `0` | `0.80s` | `1.28GiB` | `78.8s` | reject |

Diagnostics:

- existing proactive corridor still creates real corridor state
  (`15` corridors, `52` reservations), but throughput drops to `544`;
- early owner fills the active corridor budget quickly. Stdout samples reached
  `active_corridors=64` by timestep `30`, but default contract gating deferred
  `891` corridor attempts and produced `0` requester-corridor reservations;
- disabling the contract confirms that the deferred gate was real:
  requester-corridor reservations rose to `2176`, local reservations to `2219`,
  and active yields to `898`, but forward slots dropped from `9420` to `8567`
  and completions fell to `545`.

Conclusion:

- the failure is not lack of persistent owner records. The owner records can be
  created, and when contract gating is disabled they heavily affect the bounded
  window;
- the current requester-corridor reservation path over-yields in open iron
  traffic and reduces forward throughput. Do not promote early owner seeding,
  proactive requester corridors, or contract-off variants;
- the next architecture branch should stop reserving greedy corridor cells for
  many owners. A better target is a small joint rolling-horizon owner group with
  an admission gate based on accepted-forward delta, or a scheduler-side target
  geography change that prevents long final-leg owner queues before they enter
  the bounded planner.

## 2026-04-29 Bounded Owner-Group RHPP Probe

Implementation:

- added a default-off iron-only bounded-planner joint repair in
  `src/combined_track_planner_huge_instance_pipeline.cpp`;
- enable with `LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_ENABLE=1`;
- the branch runs inside each bounded planner step, before normal per-agent
  frontier action assignment;
- it selects final-leg owners whose intended `FW` step is blocked by another
  current occupant, builds a tiny two-agent cluster `(requester, blocker)`,
  and reuses the existing local joint-step solver;
- admission is intentionally hard: baseline accepted-forward is treated as
  `0` for the blocked requester, and a repair only commits when accepted-forward
  improves, blocked-forward is eliminated, and the solution is actionful;
- useful controls:
  `LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_BUDGET_PER_STEP`,
  `LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_MAX_CANDIDATES`,
  `LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_MIN_DISTANCE`,
  `LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_OPTION_LIMIT`, and
  `LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_STDOUT`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | fallback calls | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| owner-group RHPP default, budget/step `4`, candidates `96` | `541` | `2583/2583` | `93` | `0` | `0` | `0.79s` | `1.30GiB` | `80.1s` | hard reject |
| owner-group RHPP narrowed, budget/step `1`, candidates `32` | `548` | `2584/2584` | `93` | `0` | `0` | `0.78s` | `1.28GiB` | `81.1s` | reject |

Conclusion:

- moving the local joint repair from post-window fallback into the bounded
  planner does not recover the missing throughput. The default budget is
  actively harmful, and the narrow budget still trails the `553 @1000` hard
  gate;
- this rejects the "blocked current occupant -> local two-agent RHPP" framing as
  the next main architecture step. The admission gate is safe mechanically, but
  accepted-forward gains at this local scale do not predict task completions;
- do not continue budget/candidate sweeps. The next non-micro branch should
  target a different bottleneck: final-leg task geography before assignment, or
  a broader route-prefix planner that optimizes completion timing rather than
  one-step accepted-forward.

## 2026-04-29 Final-Leg Finish-Pressure Scheduler Probe

Implementation:

- added a default-off iron-only scheduler candidate score in
  `src/combined_track_scheduler.cpp`;
- enable with `LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_ENABLE=1`;
- the branch extends the committed-pressure bin snapshot with
  `final_leg_finish_counts`, counting only currently assigned tasks that are
  already on their final leg;
- when the active final-leg mass is high, candidate tasks whose final target is
  near a heavily occupied final-leg finish bin receive a score penalty before
  assignment;
- useful controls:
  `LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_START_TIMESTEP`,
  `LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_END_TIMESTEP`,
  `LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_MIN_ACTIVE`,
  `LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_MIN_REMAINING`,
  `LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_WEIGHT`,
  `LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_DIVISOR`,
  `LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_MAX_PENALTY`, and
  `LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_STDOUT`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| same-source default-off baseline | `548` | `2588/2588` | `0` | `0` | `0.86s` | `1.28GiB` | `80.4s` | reference |
| final-leg finish pressure default | `543` | `2585/2585` | `0` | `0` | `0.81s` | `1.29GiB` | `79.6s` | reject |

Diagnostics:

- at `t=990`, the run had about `2044` active assignments and `1943`
  final-leg assignments;
- the pressure score touched `7949` candidates and added a total penalty of
  `136534`, so it changed broad candidate ordering rather than isolating a
  small hotspot;
- the branch reduced assignment turnover slightly (`2588 -> 2585`) and lost
  completions (`548 -> 543`), even though planner runtime and memory were safe.

Conclusion:

- final-leg finish congestion is observable, but penalizing candidate final
  regions is too broad and does not solve the existing active final-leg backlog;
- keep the interface default-off as a diagnostic hook only;
- do not continue scalar finish-pressure or active-set-turnover sweeps. The next
  useful architecture branch must either plan active final-leg route prefixes
  together with feeder traffic, or change assignment persistence/ownership so
  active final-leg work is not repeatedly stranded after bounded windows expire.

## 2026-04-29 Bounded Planner Window Architecture Probes

Implementation:

- added a default-off iron-only bounded-frontier route mix in
  `src/combined_track_planner_huge_instance_route.cpp`;
- enable with `LORR_IRON_BOUNDED_FINAL_LEG_FEEDER_MIX_ENABLE=1`;
- the branch can reserve long final-leg agents and nearby feeder/blocker traffic
  in the same bounded frontier before local PIBT priority is applied;
- useful controls:
  `LORR_IRON_BOUNDED_FINAL_LEG_FEEDER_MIX_START_TIMESTEP`,
  `LORR_IRON_BOUNDED_FINAL_LEG_FEEDER_MIX_FINAL_BUDGET`,
  `LORR_IRON_BOUNDED_FINAL_LEG_FEEDER_MIX_FEEDER_BUDGET`,
  `LORR_IRON_BOUNDED_FINAL_LEG_FEEDER_MIX_MIN_FINAL_DISTANCE`,
  `LORR_IRON_BOUNDED_FINAL_LEG_FEEDER_MIX_FEEDER_RADIUS`, and
  `LORR_IRON_BOUNDED_FINAL_LEG_FEEDER_MIX_STDOUT`.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | bounded invocations | window fallbacks | entry timeouts | planner max | peak RSS | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| same-source default-off baseline | `548` | `2588/2588` | `7` | `93` | `0` | `0.86s` | `1.28GiB` | reference |
| final-leg feeder mix, default start `500` | `551` | n/a | n/a | n/a | `0` | `0.81s` | `1.28GiB` | still below `553`, reject |
| final-leg feeder mix, `START_TIMESTEP=0` | `548` | `2586/2586` | `7` | `93` | `0` | `0.81s` | `1.32GiB` | reject |
| full rolling horizon window `100` | `530` | `2565/2565` | `12` | `88` | `0` | `0.79s` | `1.27GiB` | hard reject |
| post-window conditional final-close bounded subset | `526` | `2572/2572` | `8` | `90` | `24` | `3.38s` | `1.28GiB` | hard reject |

Diagnostics:

- the dominant bottleneck is not missing GPU or memory headroom. Memory stayed
  near `1.3GiB`, but bounded planner success was sparse: the baseline had only
  `7` bounded invocations and `93` window-default fallbacks;
- extending the global rolling horizon from `50` to `100` increased bounded
  planner work (`7 -> 12` invocations) but reduced completions sharply
  (`548 -> 530`), so "more bounded planner" harms throughput;
- conditional post-window bounded repair is worse: even a small final-close
  subset produced `24` entry timeouts and only `526` completions;
- feeder mixing is directionally less harmful than full-window extension, but
  the best observed value (`551`) still misses the hard gate (`553`) and was not
  robust when started early.

Conclusion:

- do not promote any bounded-window extension as default. Keep feeder-mix and
  conditional-extension controls default-off for diagnosis only;
- the next architecture step should avoid invoking bounded planner after the
  early window. Target the fallback path itself: single-step local repair,
  ownership persistence, and route-prefix intent that can run inside the normal
  fallback budget without entry timeout risk;
- specifically avoid more sweeps of `ROLLING_HORIZON_WINDOW`, final-close
  bounded subset size, or feeder budgets until a new admission metric predicts
  task completions rather than one-step accepted-forward.

## 2026-04-29 Fallback Action and Cap Rechecks

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | entry timeouts | planner max | peak RSS | decision |
|---|---:|---:|---:|---:|---:|---|
| fallback shape diagnostic only | `547` | `2588/2588` | `0` | `0.83s` | `1.27GiB` | diagnostic only |
| final-leg turn repair, budget `256`, min distance `64` | `547` | `2587/2587` | `0` | `0.81s` | `1.27GiB` | reject |
| final-leg safe-forward repair, budget `512`, min distance `64` | `545` | `2586/2586` | `0` | `0.82s` | `1.28GiB` | reject |
| active cap early `832` recheck | `542` | `2583/2583` | `0` | `0.82s` | `1.30GiB` | reject |

Diagnostics:

- shape diagnostics at `t=600/700/800/900` show many final-leg waits with
  immediate turn candidates, but applying those turns does not recover
  throughput;
- `improving_forward_free_wait` is present, but direct safe-forward repair loses
  completions, so accepted step-0 progress remains a poor proxy for task
  completions;
- the historical short-horizon `EARLY=832` signal no longer reproduces on the
  current code stack.

Conclusion:

- do not promote turn repair, safe-forward repair, or short-horizon early cap;
- stop treating fallback step-0 actionfulness as the bottleneck. The remaining
  likely issue is task ownership/route rhythm: agents enter large final-leg
  waves, but local action repairs and broader bounded planning both fail to turn
  that wave into completions;
- next branch should change task selection or ownership persistence before the
  final-leg backlog forms, not patch the fallback action after the backlog is
  already visible.

## 2026-04-29 Assignment-Time Conversion Sampler

Implementation:

- added a default-off iron-only assignment sampler in
  `src/combined_track_scheduler.cpp`;
- enable with `LORR_IRON_ASSIGNMENT_CONVERSION_SAMPLER_ENABLE=1`;
- `LORR_IRON_ASSIGNMENT_CONVERSION_SAMPLER_WINDOW` controls the completion
  observation window, tested at `300`;
- `LORR_IRON_ASSIGNMENT_CONVERSION_SAMPLER_EMIT_INTERVAL` controls stdout
  cadence, tested at `100`;
- unlike the earlier candidate sampler, this records only tasks that are
  actually assigned to an agent, with pickup cost, remaining cost, total-cost
  bucket, remaining-cost bucket, and coarse pickup-to-finish direction. It does
  not alter scheduling behavior.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| assignment conversion sampler, window `300` | `546` | `2585/2585` | `0` | `0` | `0.87s` | `1.28GiB` | `81.8s` | diagnostic only |

Sampler summary across emitted intervals:

| metric | count |
|---|---:|
| assigned samples | `2491` |
| completed within window | `43` |
| expired before completion | `2224` |
| total bucket `0/1/2` assigned | `130` |
| total bucket `0/1/2` completed | `43` |
| total bucket `4/5` assigned | `1985` |
| total bucket `4/5` completed | `0` |
| total bucket `4/5` expired | `1773` |
| remaining bucket `0/1/2` assigned | `163` |
| remaining bucket `0/1/2` completed | `43` |
| remaining bucket `4/5` assigned | `1952` |
| remaining bucket `4/5` completed | `0` |
| remaining bucket `4/5` expired | `1741` |

Direction summary:

| direction bin | assigned | completed | expired |
|---:|---:|---:|---:|
| `0` | `405` | `2` | `360` |
| `1` | `188` | `5` | `169` |
| `2` | `433` | `8` | `393` |
| `3` | `214` | `1` | `193` |
| `4` | `433` | `14` | `373` |
| `5` | `198` | `2` | `179` |
| `6` | `432` | `9` | `387` |
| `7` | `188` | `2` | `170` |

Interpretation:

- the true assignment stream has the same shape as the earlier selected-task
  sampler, but the signal is stronger: all observed short-window completions
  came from total/remaining buckets `0-2`, while buckets `4/5` consumed almost
  all assignment volume and did not complete inside `300` ticks;
- route direction is not the primary discriminator. Direction bins are fairly
  balanced, and every direction has poor conversion once cost is high;
- this rejects further route-direction reserve or finish-basin balancing as a
  main architecture path. The bad mass is long intrinsic work entering active
  ownership, not a directional concentration artifact;
- the next non-micro branch should use this assignment-time evidence to test a
  hard-gated admission or ownership-persistence policy:
  - late assignments in total/remaining bucket `5+` should be either delayed or
    admitted only with a paired route/owner commitment;
  - any gate must preserve enough near-term bucket `0-2` work and must pass the
    protected `553 @1000` threshold before `@3000`;
  - do not promote a plain volume cut unless it beats the hard gate, because
    previous static cap reductions lost throughput.

## 2026-04-29 Assignment Bucket Gate Trial

Implementation:

- added a default-off iron-only assignment bucket gate in
  `src/combined_track_scheduler.cpp`;
- enable with `LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_ENABLE=1`;
- the gate runs inside huge completion candidate selection and is mutually
  exclusive with conversion reserve, route-direction reserve, finish diversity,
  and guided reject, so the effect is attributable;
- it treats tasks as preferred only when both total-cost and remaining-cost
  buckets are under configured thresholds, then preserves a configurable long
  task reserve instead of cutting assignment volume outright;
- useful controls:
  `LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_START_TIMESTEP`,
  `LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_END_TIMESTEP`,
  `LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MAX_TOTAL_BUCKET`,
  `LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MAX_REMAINING_BUCKET`,
  `LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_LONG_RESERVE_PCT`,
  `LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MIN_LONG_KEPT`, and
  `LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_STDOUT`;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| bucket gate default, start `500`, max buckets `4/4`, long reserve `10%`, min long `16` | `551` | `2588/2588` | `0` | `0` | `0.82s` | `1.29GiB` | `83.1s` | reject; below `553` |
| bucket gate start `600` | `551` | `2587/2587` | `0` | `0` | `0.79s` | `1.27GiB` | `80.8s` | reject; below `553` |
| bucket gate min long `0` | `546` | `2586/2586` | `0` | `0` | `0.86s` | `1.34GiB` | `81.6s` | hard reject |

Diagnostics:

- the default gate preserves assignment volume and is realtime-safe, but still
  misses the protected `553 @1000` hard gate;
- stdout showed that the default gate mainly changes the large timestep `500`
  admission wave. Later admissions are small, and `MIN_LONG_KEPT=16` allows
  those small waves to pass through as long tasks;
- setting `MIN_LONG_KEPT=0` forces those late small waves to prefer bucket `<=4`
  candidates, but drops completions to `546`. The late long tasks are poor
  short-window conversion candidates, yet blindly suppressing them disrupts
  route/ownership continuity.

Conclusion:

- keep the assignment bucket gate default-off as a diagnostic/probe only;
- do not continue scalar bucket/reserve/start sweeps. The best version matches
  other near-miss scheduler-side selectors (`551`) but still does not beat the
  gate;
- the assignment-time evidence is real, but the fix cannot be "delay long
  tasks" alone. The next architecture branch should attach long bucket `5+`
  admissions to an owner/route commitment:
  - either admit a long task only when the assigned agent has a cheap first
    route segment and can preserve that segment across post-window fallback;
  - or create a small persistent owner cohort for newly admitted long tasks and
    give those owners planner-side priority/route slots for several ticks;
  - promotion still requires `@1000 >= 553` before running longer horizons.

## 2026-04-29 Long-Admission Owner Route-Slot Trial

Implementation:

- added a default-off shared owner cohort in
  `CombinedTrackIronArchitecture`;
- scheduler records `(agent, task, assigned_timestep)` when a newly assigned
  iron task is in long total/remaining buckets, controlled by:
  `LORR_IRON_LONG_ADMISSION_OWNER_ROUTE_SLOT_ENABLE`,
  `LORR_IRON_LONG_ADMISSION_OWNER_ROUTE_SLOT_START_TIMESTEP`,
  `LORR_IRON_LONG_ADMISSION_OWNER_ROUTE_SLOT_TTL`,
  `LORR_IRON_LONG_ADMISSION_OWNER_MIN_TOTAL_BUCKET`, and
  `LORR_IRON_LONG_ADMISSION_OWNER_MIN_REMAINING_BUCKET`;
- planner reuses the stable route-slot machinery, but in this mode it only
  considers agents still present in the long-admission owner cohort;
- stdout can be enabled with
  `LORR_IRON_LONG_ADMISSION_OWNER_ROUTE_SLOT_STDOUT=1`;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | schedule errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| long-admission owner route-slot default | `547` | `2586/2586` | `0` | `0` | `0.85s` | `1.30GiB` | `83.4s` | reject |

Stdout diagnostics:

| timestep | candidates | stable candidates | applied | forward | turn-forward | non-cohort skipped |
|---:|---:|---:|---:|---:|---:|---:|
| `500` | `0` | `0` | `0` | `0` | `0` | `1268` |
| `600` | `242` | `158` | `27` | `8` | `19` | `1607` |
| `700` | `191` | `191` | `0` | `0` | `0` | `1552` |
| `800` | `118` | `117` | `0` | `0` | `0` | `1484` |
| `900` | `48` | `48` | `0` | `0` | `0` | `1410` |

Conclusion:

- the scheduler/planner handoff works and the owner cohort is observable, but
  the post-fallback route-slot still fails the `553 @1000` hard gate;
- the t=600 cohort can apply a small number of two-step moves, yet later cohort
  owners are mostly rejected because their useful direction requires reverse
  orientation work, matching the earlier lane-owner diagnostics;
- therefore simply binding long admissions to a post-fallback owner slot is not
  enough. The owner commitment must happen before fallback decisions collapse
  into wait/turn states:
  - next branch should push cohort membership into the bounded frontier /
    local PIBT priority before `DefaultPlanner::plan`, not after it;
  - or persist a route-prefix/orientation intent immediately when the long task
    is assigned, so the owner reaches fallback already aligned with its first
    useful segment;
  - keep this interface default-off and do not promote without beating
    `553 @1000`.

## 2026-04-29 Long-Admission Owner Frontier-Priority Trial

Implementation:

- extended `CombinedTrackIronArchitecture` so the long-admission owner cohort is
  recorded when any owner consumer is enabled, instead of only when route-slot
  is enabled;
- added a default-off bounded-frontier consumer controlled by
  `LORR_IRON_LONG_ADMISSION_OWNER_FRONTIER_PRIORITY_ENABLE=1`;
- when enabled, long bucket `5+` owner agents receive a planner task-priority
  bonus before frontier trimming and local PIBT sorting;
- controls:
  `LORR_IRON_LONG_ADMISSION_OWNER_FRONTIER_PRIORITY_START_TIMESTEP`,
  `LORR_IRON_LONG_ADMISSION_OWNER_FRONTIER_PRIORITY_BONUS`,
  `LORR_IRON_LONG_ADMISSION_OWNER_ROUTE_SLOT_TTL`,
  `LORR_IRON_LONG_ADMISSION_OWNER_MIN_TOTAL_BUCKET`, and
  `LORR_IRON_LONG_ADMISSION_OWNER_MIN_REMAINING_BUCKET`;
- default behavior is unchanged when the frontier-priority env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | schedule/planner errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| current worktree default rerun | `548` | `2583/2583` | `0/0` | `0` | `0.80s` | `1.30GiB` | `79.6s` | below historical `553`; not a passing baseline |
| owner frontier priority default bonus | `543` | `2587/2587` | `0/0` | `0` | `0.77s` | `1.28GiB` | `81.1s` | hard reject |

Conclusion:

- pushing long-admission owner commitment into frontier selection is realtime
  safe but loses `5` tasks versus the same worktree default and `10` tasks
  versus the protected `553 @1000` hard gate;
- selected/actionful/forward bounded-planner totals stayed effectively
  unchanged, while assignment volume rose slightly. The loss is therefore not a
  planner capacity or timeout issue; it is a task-mix/order issue;
- this rejects the simple "boost long owners earlier" architecture. It likely
  displaces short-horizon convertible work without improving long-task
  conversion within the hidden horizon;
- keep the implementation default-off as a diagnostic hook only. Do not tune the
  bonus/start/TTL scalars unless a new diagnostic first shows a specific owner
  subset with positive conversion;
- next non-micro branch should move away from broad long-task priority and
  instead attack hidden-horizon conversion directly:
  - identify assigned tasks with low remaining-distance-to-completion within
    `100-300` ticks and protect only those;
  - build a completion-ETA admission gate that reserves frontier capacity for
    near-convertible tasks, not all long bucket `5+` owners;
  - restore the local default path to at least `553 @1000` before testing any
    `@3000/@5000` variant.

## 2026-04-29 Horizon-Fit Completion Reserve Trial

Implementation:

- added a default-off iron-only scheduler selector:
  `LORR_IRON_COMPLETION_HORIZON_FIT_RESERVE_ENABLE=1`;
- the selector uses the resolved simulation horizon and current timestep to
  reserve a portion of completion-candidate slots for tasks whose
  `pickup_cost + remaining_cost <= remaining_horizon + slack`;
- controls:
  `LORR_IRON_COMPLETION_HORIZON_FIT_RESERVE_START_TIMESTEP`,
  `LORR_IRON_COMPLETION_HORIZON_FIT_RESERVE_END_TIMESTEP`,
  `LORR_IRON_COMPLETION_HORIZON_FIT_RESERVE_PCT`,
  `LORR_IRON_COMPLETION_HORIZON_FIT_RESERVE_SLACK`, and
  `LORR_IRON_COMPLETION_HORIZON_FIT_RESERVE_STDOUT`;
- this is mutually exclusive with conversion reserve, route-direction reserve,
  assignment bucket gate, finish diversity, and guided reject so the experiment
  stays attributable;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | schedule/planner errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| current worktree default rerun | `548` | `2583/2583` | `0/0` | `0` | `0.80s` | `1.30GiB` | `79.6s` | reference for this dirty tree |
| horizon-fit reserve, pct `25`, slack `100` | `548` | `2584/2584` | `0/0` | `0` | `0.79s` | `1.29GiB` | `78.8s` | neutral; below `553` hard gate |

Conclusion:

- this narrower completion-ETA reserve is realtime-safe and does not reproduce
  the owner-priority regression, but it also does not recover the lost
  short-window tasks;
- one extra assignment did not convert by `@1000`, matching the broader pattern:
  scheduler-side task admission can change volume cheaply, but completion gains
  require planner-side progress on final-leg traffic;
- keep this selector default-off for future hidden-horizon diagnostics. Do not
  promote it and do not sweep pct/slack until the default path is restored to
  the `553 @1000` reference;
- next architecture step should focus on planner-side final-leg progress or a
  true route-prefix commitment for near-convertible tasks, rather than more
  scheduler-only reserve logic.

## 2026-04-29 Bounded Owner-Group RHPP Trial

Implementation already present in
`src/combined_track_planner_huge_instance_pipeline.cpp`:

- enable with `LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_ENABLE=1`;
- inside `try_plan_huge_instance_bounded`, it looks for blocked final-leg
  owners and their immediate blocker, then runs a tiny joint-step local solver;
- default controls:
  `LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_START_TIMESTEP`,
  `LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_BUDGET_PER_STEP`,
  `LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_MAX_CANDIDATES`,
  `LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_MIN_DISTANCE`, and
  `LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_OPTION_LIMIT`;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | bounded selected/actionful/forward/blocked FW | window fallbacks | schedule/planner errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| owner-group RHPP default | `547` | `2586/2586` | `14336/10805/9424/6` | `93` | `0/0` | `0` | `0.81s` | `1.29GiB` | `81.6s` | reject |

Conclusion:

- the branch is realtime-safe, but it loses one task versus the current dirty
  default reference (`548`) and remains below the protected `553 @1000` gate;
- bounded forward actions rise only from `9420` to `9424`, while blocked-forward
  and window-fallback counts stay unchanged. The mechanism touches only a tiny
  early bounded-planner surface;
- this further rejects early local blocker repair as the main iron bottleneck.
  The remaining issue is the active-set lifecycle after bounded expiry, where
  `93` fallback episodes dominate and final-leg ownership is no longer planned
  by the bounded route machinery;
- keep owner-group RHPP default-off. Do not tune its budget/candidate/option
  scalars unless a later active-set lifecycle change makes bounded final-leg
  blocker conflicts visible again.

Next direction:

- first restore or isolate the local default path so the short proxy reliably
  reaches the previous `553 @1000` reference;
- then target active-set lifecycle rather than local motion patches:
  - measure which active final-leg tasks remain unfinished for long windows;
  - prevent newly admitted long tasks from displacing near-convertible active
    owners;
  - consider a bounded active-owner TTL/release policy that preserves
    scheduler turnover without setting non-selected agents to wait.

## 2026-04-29 Active Final-Leg Lifecycle Diagnostics

Implementation:

- added a default-off iron-only scheduler diagnostic in
  `src/combined_track_scheduler.cpp`;
- enable with
  `LORR_IRON_ACTIVE_FINAL_LEG_LIFECYCLE_DIAGNOSTICS_ENABLE=1`;
- controls:
  `LORR_IRON_ACTIVE_FINAL_LEG_LIFECYCLE_DIAGNOSTICS_INTERVAL` and
  `LORR_IRON_ACTIVE_FINAL_LEG_LIFECYCLE_STALE_TICKS`;
- the diagnostic tracks each active final-leg assignment by
  `(agent, task, task-index, target)`, records first-seen timestep, last/min
  Manhattan distance, and non-improving ticks, then emits age, distance, and
  stagnation buckets;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | schedule/planner errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| lifecycle diagnostics only | `547` | `2587/2587` | `0/0` | `0` | `0.76s` | `1.30GiB` | `76.8s` | diagnostic only |

Key observation:

- at timestep `500`, active final-leg count is only `729`, with `576`
  assignments farther than 64 cells;
- at timestep `600`, active final-leg jumps to `1892`, and `1723` of them are
  farther than 64 cells;
- stagnation is not the dominant signal: at timestep `900`, `stagnant_ge_50`
  is only `11`, while `distance_gt_64` remains `1723`.

Conclusion:

- the bottleneck is not mainly agents stuck next to a goal or local final-leg
  blockers. It is a long-distance final-leg wave that occupies the active set
  after the active-cap transition;
- planner-side local repair cannot recover enough score unless assignment-side
  admission avoids feeding this long final-leg wave, or planner-side route
  ownership can carry those long legs through completion;
- keep this diagnostic available for long-window runs and hidden-horizon
  inference.

## 2026-04-29 Final-Leg Release Boundary Trial

Implementation:

- added an iron-only pressure final-leg release experiment in
  `src/combined_track_scheduler.cpp`;
- the plain enable flag is intentionally not enough after validation. It now
  also requires
  `LORR_IRON_ACTIVE_PRESSURE_FINAL_LEG_RELEASE_UNSAFE_ALLOW=1`, because the
  first gate showed that opened/final-leg handoff violates scheduler
  consistency;
- this remains a rejected reproduction hook, not an optimization candidate.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | schedule/planner errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| pressure final-leg release, budget `16` | `547` | `3905/3905` | `13602/0` | `0` | `0.82s` | `1.28GiB` | `78.1s` | hard reject; unsafe |

Diagnostics:

- the trigger is real. At timestep `570`, active assignments were `2041`,
  final-leg assignments `1714`, and far final-leg candidates `1128`;
- the release path freed `16` opened/final-leg assignments per eligible
  scheduler call, increasing assignment churn from `2587` to `3905`;
- that churn created `13602` schedule errors without improving finished tasks.

Conclusion:

- opened/final-leg tasks have effective ownership and cannot be safely handed
  off through the scheduler free-task path;
- do not attempt mid-leg final-task release as a recovery mechanism;
- any future owner turnover must happen before pickup/final-leg ownership is
  established, or must be a planner-side route commitment that preserves task
  ownership.

## 2026-04-29 Active-Set Turnover Rerun From Lifecycle Signal

Rerun:

```bash
LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_ENABLE=1
LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_STDOUT=1
```

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | schedule/planner errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| active-set turnover default line | `547` | `2587/2587` | `0/0` | `0` | `0.80s` | `1.31GiB` | `77.1s` | reject |

Diagnostics:

- the pressure gate activates exactly where lifecycle diagnostics predicted:
  at timestep `600`, active assignments were `2037`, final-leg assignments
  `1938`, and long final-leg assignments `1011`;
- the score penalized about `7960` candidates per post-window sampled row, but
  did not reduce the final-leg wave or increase completions;
- by timestep `900`, lifecycle diagnostics still showed `1941` active
  final-leg assignments and `1757` farther than 64 cells.

Conclusion:

- a scalar penalty on long remaining cost is too weak a structural change. It
  changes candidate scores but does not alter the active-set phase transition;
- the next non-micro branch should be an explicit admission structure, not
  another penalty scale:
  - reserve a hard quota for near-completion buckets during the post-500 wave,
  - admit far final-leg work only with persistent route/owner commitments, or
  - split active caps by task phase so long final-leg work cannot consume the
    entire turnover budget.

## 2026-04-29 Pressure-Gated Phase Quota Trial

Implementation:

- added a default-off iron-only pressure-gated phase quota in
  `src/combined_track_scheduler.cpp`;
- enable with `LORR_IRON_COMPLETION_PHASE_QUOTA_ENABLE=1`;
- unlike the older assignment bucket gate, this does not activate by timestep
  alone. It first measures the current active set and only changes candidate
  selection when active assignments are dominated by final-leg tasks;
- controls:
  `LORR_IRON_COMPLETION_PHASE_QUOTA_START_TIMESTEP`,
  `LORR_IRON_COMPLETION_PHASE_QUOTA_END_TIMESTEP`,
  `LORR_IRON_COMPLETION_PHASE_QUOTA_MIN_ACTIVE`,
  `LORR_IRON_COMPLETION_PHASE_QUOTA_MIN_FINAL_LEG_PCT`,
  `LORR_IRON_COMPLETION_PHASE_QUOTA_NEAR_MAX_TOTAL_BUCKET`,
  `LORR_IRON_COMPLETION_PHASE_QUOTA_NEAR_MAX_REMAINING_BUCKET`,
  `LORR_IRON_COMPLETION_PHASE_QUOTA_NEAR_PCT`, and
  `LORR_IRON_COMPLETION_PHASE_QUOTA_STDOUT`;
- it is mutually exclusive with route-direction reserve, conversion reserve,
  finish diversity, guided reject, horizon-fit reserve, and the older
  assignment bucket gate;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | schedule/planner errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| phase quota default, near bucket `4/4`, near pct `90` | `550` | `2584/2584` | `0/0` | `0` | `0.74s` | `1.32GiB` | `75.8s` | reject; below `553` |
| phase quota, near bucket `5/5`, near pct `90` | `548` | `2581/2581` | `0/0` | `0` | `0.84s` | `1.29GiB` | `79.8s` | reject |

Diagnostics:

- default `4/4` was too strict for iron scale. At timestep `600`,
  `near_available=0`, so the phase quota mostly degenerated into normal sorted
  selection;
- `5/5` produced a real quota effect. At timestep `600`,
  `near_available=3078`, `far_available=4882`, and all `8` kept tasks were
  near-bucket tasks;
- despite that, lifecycle diagnostics stayed almost unchanged: at timestep
  `600`, active final-leg was `1940` and `distance_gt_64=1773`; at timestep
  `900`, active final-leg was `1944` and `distance_gt_64=1763`.

Conclusion:

- pressure-gated candidate quotas are realtime-safe and do not cause schedule
  errors, but they still do not alter the already-formed final-leg wave enough
  to pass the protected `553 @1000` gate;
- this rejects another scheduler-only admission variant. The remaining
  high-leverage directions are now narrower:
  - phase-split active cap, so long final-leg tasks cannot consume the whole
    active budget after the cap switch;
  - owner/route commitment for far final-leg work, so admitted long legs keep
    planned progress after bounded-window expiry;
  - a planner-side post-window continuation path that preserves actionful route
    prefixes instead of falling back to plain local PIBT after the `93` bounded
    window expirations.

## 2026-04-29 Phase-Split Active Cap Trial

Implementation:

- added a default-off iron-only phase-split active-cap path in
  `src/combined_track_scheduler.cpp`;
- enable with `LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_ENABLE=1`;
- controls:
  `LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_START_TIMESTEP`,
  `LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_END_TIMESTEP`,
  `LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_TRIGGER_SLACK`,
  `LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_MIN_FINAL_LEG_PCT`,
  `LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_BUDGET`,
  `LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_MAX_OVER_CAP`,
  `LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_LONG_DISTANCE`, and
  `LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_STDOUT`;
- when the active set is near or above cap and final-leg pressure is high, it
  grants a small assignment budget beyond the normal active-cap budget;
- candidate selection reuses the phase quota path, but if only phase-split is
  enabled it defaults to near-only selection and does not fill unused budget
  with far tasks;
- default behavior is unchanged when the env var is unset.

Validation on `iron-example_10000.json @1000`, GPU0, 128GiB memory gate:

| branch | finished | assigned/kept | schedule/planner errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| phase-split cap default | `546` | `2585/2585` | `0/0` | `0` | `0.78s` | `1.29GiB` | `77.8s` | reject |
| phase-split cap, budget `64`, max over-cap `64`, near bucket `5/5` | `546` | `2647/2647` | `0/0` | `0` | `0.82s` | `1.35GiB` | `77.3s` | hard reject |

Diagnostics:

- default phase-split did not materially change the flow and remained below
  the protected `553 @1000` gate;
- strong phase-split did trigger as intended. At timestep `570`, it granted
  budget `64` with active `2038/2048`, final-leg `1703`, and long final-leg
  `1542`;
- after that, active assignments stayed around `2100`, but lifecycle
  diagnostics worsened instead of improving. At timestep `900`, active
  final-leg reached `2029` and `distance_gt_64=1845`.

Conclusion:

- active-cap overflow, even restricted to near-bucket candidates, expands the
  congested active set and does not create enough additional completed tasks;
- this rejects scheduler-side phase-split/overflow as the primary iron fix;
- the remaining high-leverage path is planner-side: preserve progress after
  bounded-window expiry with route-prefix continuation or owner route
  commitment. Scheduler admission can prevent some bad entries, but it cannot
  make the long final-leg owners move once they dominate the active set.

## 2026-04-29 Default Baseline Regression Recheck

Context:

- current protected short proxy remains
  `iron-example_10000.json @1000`, with historical promotion gate `553`;
- after the latest default-off probes, the dirty worktree default was rechecked
  before adding new algorithm branches;
- all runs used GPU0 only and the 128GiB memory guard.

Validation:

| branch | finished | assigned/kept | schedule/planner errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| standard default recheck | `545` | `2583/2583` | `0/0` | `0` | `0.76s` | `1.30GiB` | `77.8s` | below gate |
| clean-default recheck, all `LORR_*` scrubbed except entry timing | `547` | `2584/2584` | `0/0` | `0` | `0.79s` | `1.33GiB` | `77.8s` | below gate |
| reverse-heading gate recheck | `544` | `2585/2585` | `0/0` | `0` | `0.78s` | `1.30GiB` | `77.6s` | reject |
| clean worktree at `5108b23` | `546` | `2586/2586` | `0/0` | `0` | `0.79s` | `1.28GiB` | `76.8s` | committed baseline also below gate |

Conclusion:

- the local default path is now below both the historical protected `553` gate
  and the recent `548` dirty-reference range;
- clean-default scrub confirms the drop is not caused by leftover `LORR_*`
  environment variables;
- a detached clean worktree at `5108b23` also scores only `546`, so the main
  regression is already present in the committed baseline rather than coming
  from the latest uncommitted default-off probes;
- the previously near-miss reverse-heading gate does not reproduce and should
  remain default-off;
- do not promote any current iron branch. The next task is to isolate or
  restore the per-instance protected baseline first, then only accept new
  architecture changes that beat that restored baseline on the same local
  proxy.

Updated next steps:

1. Build a clean comparison worktree for the historical protected iron
   baseline, then compare it against `5108b23` and the dirty tree without
   reverting user changes.
2. Identify the committed change range that dropped the default path below
   `553`. Priority suspects are bounded route ownership, scheduler assignment
   rhythm, active-cap handling, and post-window fallback ownership changes.
3. Keep failed probes default-off and do not stack more scheduler or fallback
   overlays until the default path is back at or above `553`.
4. After restoration, resume architecture work at route-prefix ownership inside
   the planner window, with hard promotion gate `@1000 >= restored baseline`.

## 2026-04-29 Historical Baseline Isolation

Goal:

- locate whether the current short-proxy loss below the protected `553 @1000`
  line came from the latest dirty default-off probes or from an already
  committed baseline;
- use detached worktrees so the dirty main worktree is not reverted or mixed
  into the comparison;
- keep all new tests on GPU0. Commits whose benchmark wrapper already supports
  `LORR_BENCH_MEMORY_LIMIT_GIB` used the 128GiB hard memory guard.

Validation on `iron-example_10000.json @1000`:

| commit/worktree | mode | finished | assigned/kept | schedule/planner errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| dirty main default | standard | `545` | `2583/2583` | `0/0` | `0` | `0.76s` | `1.30GiB` | `77.8s` | below gate |
| dirty main default | clean default | `547` | `2584/2584` | `0/0` | `0` | `0.79s` | `1.33GiB` | `77.8s` | below gate |
| `5108b23` clean worktree | clean default | `546` | `2586/2586` | `0/0` | `0` | `0.79s` | `1.28GiB` | `76.8s` | committed baseline below gate |
| `5c00418` clean worktree | clean default | `540` | `2581/2581` | `0/0` | `0` | `0.77s` | `1.20GiB` | `77.9s` | below gate |
| `f5e05c2` clean worktree | clean default | `539` | `2580/2580` | `0/0` | `0` | `0.81s` | `1.17GiB` | `76.8s` | below gate |
| `9052b38` clean worktree | clean default | `224` | n/a | `0/0` | `0` | `0.76s` | `0.84GiB` | `74.1s` | pre-architecture baseline is much worse |

Notes:

- `f5e05c2` only changes benchmark resource-limit scripts, so its `539`
  result should be treated as equivalent to the parent algorithm state
  `5c0d743`;
- `9052b38` predates the `iron_guidance_rhpp_v0` architecture and confirms
  that reverting before `5c0d743` is not a restoration path;
- the `553` line appears to be a local dirty-tree reference recorded during
  active-cap rhythm testing, not a reproducible clean HEAD result. Later
  default repeats in the same document already drifted to `547-549`;
- the current regression is therefore not isolated to `5108b23` or the latest
  default-off probes. It is either local variance/build-state sensitivity
  around the guidance architecture path, or a lost uncommitted/default setting
  from the period that produced the `553` reference.

Updated next steps:

1. Treat `5c0d743/f5e05c2` as the committed architecture floor (`539-540
   @1000`), not as a target to revert past.
2. Reconstruct the best documented near-`553` interfaces in standard mode:
   `PIBT per-plan rand reset`, `turn-forward commit`, `local RHPP
   forward-request`, and `bucket/pre-filter` variants. Do not promote unless
   the clean-default or explicit candidate run reaches at least `553`.
3. If none reproduces, lower the restoration target from the non-reproducible
   `553` dirty reference to a reproducible clean baseline after at least three
   repeats, then resume architecture work against that measured gate.
4. Future historical worktree tests whose local wrapper predates
   `LORR_BENCH_MEMORY_LIMIT_GIB` should be launched through an outer `ulimit`
   or the newer `run_with_resource_limits.py` wrapper so memory overflow fails
   closed.

## 2026-04-29 Explicit Candidate Restoration Replay

Goal:

- replay the best documented near-gate explicit interfaces on the current
  dirty tree, without promoting or stacking them;
- use standard benchmark mode for explicit `LORR_*` candidate flags because
  clean-default mode intentionally scrubs those flags before launching
  `lifelong`;
- keep the same GPU0 and 128GiB memory hard guard.

Validation on `iron-example_10000.json @1000`:

| branch | env | finished | assigned/kept | schedule/planner errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| turn-forward commit replay | `ENABLE=1,BUDGET=64,MIN_DISTANCE=64` | `547` | `2584/2584` | `0/0` | `0` | `0.77s` | `1.33GiB` | `77.6s` | reject |
| assignment bucket gate replay | `ENABLE=1,START=500,MAX_TOTAL=4,MAX_REMAINING=4,LONG_RESERVE=10,MIN_LONG=16` | `547` | `2586/2586` | `0/0` | `0` | `0.76s` | `1.32GiB` | `78.1s` | reject |

Interpretation:

- the previous `551-552` turn-forward signal does not reproduce on the current
  dirty tree;
- the previous `551` assignment bucket/pre-filter signal also does not
  reproduce. It preserves assignment volume and remains memory-safe, but the
  finish count stays in the same `547` band as default;
- the result is indistinguishable from the latest default range (`545-549`) and
  still misses the protected `553` promotion gate;
- both replayed candidates remain default-off diagnostics only and should not
  be combined with other fallback patches.

Follow-up:

- `PIBT per-plan rand reset` is documented as a historical near-gate
  candidate, but the current editable combined layer does not expose an
  obvious standalone `LORR_*` reset flag. Before replaying it, inspect whether
  the old result came from a temporary protected-planner edit, a removed env
  interface, or a commit-local source default;
- because two current explicit near-gate replays both land at `547`, do not
  spend more time on scalar scheduler/fallback micro-tuning. The next useful
  action is to establish a reproducible clean baseline with repeated
  clean-default runs, then move to the larger planner-side owner-route
  continuation branch against that measured gate.

## 2026-04-29 Clean Gate Recalibration and Continuation Probe

Goal:

- replace the non-reproducible single `553 @1000` reference with a measured
  current clean-default gate;
- test whether planner-side simulated task-frontier continuation is a real
  architecture improvement instead of another scalar micro-tune;
- keep continuation default-off until it passes both short and medium horizon
  gates on the same server.

Current clean-default baseline on `iron-example_10000.json`:

| run | horizon | finished | assigned/kept | schedule/planner errors | entry timeouts | planner max | peak RSS | wall time |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| repeat 1 | `1000` | `548` | `2587/2587` | `0/0` | `0` | `0.778934s` | `1.30GiB` | `77.3s` |
| repeat 2 | `1000` | `541` | `2584/2584` | `0/0` | `0` | `0.761224s` | `1.30GiB` | `76.8s` |
| repeat 3 | `1000` | `547` | `2586/2586` | `0/0` | `0` | `0.774293s` | `1.30GiB` | `76.1s` |
| clean default | `3000` | `2369` | `4411/4411` | `0/0` | `0` | `0.784991s` | `1.88GiB` | `226.0s` |

Recalibrated local gate:

- short proxy: beat the median `547 @1000`, and preferably beat the observed
  high repeat `548`;
- medium proxy: do not lose against `2369 @3000`;
- any branch that wins only at `@1000` but loses at `@3000` remains
  diagnostic/default-off.

Minimal simulated final-target continuation probe:

```text
LORR_HUGE_TASK_FRONTIER_CONTINUATION_ENABLE=1
LORR_HUGE_TASK_FRONTIER_CONTINUATION_REQUIRE_CORRIDOR=1
LORR_HUGE_TASK_FRONTIER_CONTINUATION_MAX_STAGED_NONWAIT=2
LORR_HUGE_TASK_FRONTIER_CONTINUATION_FINAL_TARGET_ONLY=1
```

| horizon | finished | assigned/kept | schedule/planner errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `1000` | `565` | `2603/2603` | `0/0` | `0` | `0.758737s` | `1.28GiB` | `77.8s` | strong short win |
| `3000` | `2358` | `4398/4398` | `0/0` | `0` | `0.800869s` | `1.88GiB` | `227.5s` | reject broad promotion |

Interpretation:

- simulated continuation is a real signal: it increases early completions by
  roughly `+17/+18` versus clean repeats and keeps memory/time safe;
- the same broad predicate loses `11` tasks at `@3000`, so it appears to
  over-prioritize early final-target closure and reduce medium-horizon
  task-flow quality;
- because the official `SharedEnvironment` does not expose
  `simulation_time_limit` or `num_task_finished`, horizon-aware source defaults
  must not depend on those fields. Any time gating must use available
  `curr_timestep/system_timestep` or remain explicit environment tuning.

Next continuation branch:

1. Keep continuation default-off.
2. Add explicit default-off
   `LORR_HUGE_TASK_FRONTIER_CONTINUATION_START_TIMESTEP` and
   `LORR_HUGE_TASK_FRONTIER_CONTINUATION_END_TIMESTEP` gates so the next
   experiment can test early-only continuation without touching unavailable
   official fields.
3. Validate early-only continuation with the same hard gate order:
   `@1000 -> @3000 -> @5000`; stop if `@3000` remains below clean default.
4. If early-only still fails at `@3000`, reduce continuation breadth next
   (`MAX_STAGED_NONWAIT=1/0`, then `MAX_TARGET_DISTANCE`) instead of returning
   to assignment filters or blocked-forward scalar penalties.

## 2026-04-29 Continuation Time Window and Scope Gate Results

Implementation update:

- added default-off time-window gates to the simulated task-frontier
  continuation path:
  `LORR_HUGE_TASK_FRONTIER_CONTINUATION_START_TIMESTEP` and
  `LORR_HUGE_TASK_FRONTIER_CONTINUATION_END_TIMESTEP`;
- the gates use only `env.system_timestep`/`env.curr_timestep`, not unavailable
  official fields such as `simulation_time_limit`;
- default behavior remains unchanged when
  `LORR_HUGE_TASK_FRONTIER_CONTINUATION_ENABLE` is unset.

Same-server validation, GPU0 only, 128GiB memory hard gate:

| branch | horizon | finished | assigned/kept | schedule/planner errors | entry timeouts | planner max | peak RSS | wall time | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| current clean default | `5000` | `3701` | `5877/5877` | `0/0` | `0` | `0.802015s` | `2.10GiB` | `372.6s` | long baseline |
| continuation `END_TIMESTEP=999`, `MAX_STAGED_NONWAIT=2` | `1000` | `560` | `2598/2598` | `0/0` | `0` | `0.791404s` | `1.28GiB` | `79.6s` | short pass |
| continuation `END_TIMESTEP=999`, `MAX_STAGED_NONWAIT=2` | `3000` | `2249` | `4286/4286` | `0/0` | `0` | `0.785773s` | `1.67GiB` | `230.3s` | reject |
| continuation `MAX_STAGED_NONWAIT=1` | `1000` | `565` | `2603/2603` | `0/0` | `0` | `0.776015s` | `1.28GiB` | `79.1s` | short pass |
| continuation `MAX_STAGED_NONWAIT=1` | `3000` | `2374` | `4412/4412` | `0/0` | `0` | `0.881416s` | `1.93GiB` | `235.8s` | medium pass |
| continuation `MAX_STAGED_NONWAIT=1` | `5000` | `2437` | `4612/4612` | `0/0` | `0` | `0.790536s` | `1.53GiB` | `369.4s` | hard reject |

Interpretation:

- early-only continuation (`END_TIMESTEP=999`) is not enough. It preserves the
  short-window gain but collapses `@3000`, which means early continuation
  changes the downstream task/route state rather than only adding short-term
  completions;
- narrower continuation (`MAX_STAGED_NONWAIT=1`) is the first branch in this
  family to pass both `@1000` and `@3000`, but it catastrophically fails
  `@5000`;
- the long failure is not a runtime or memory issue. It keeps planner max below
  `0.8s`, uses less memory than clean default, and has no schedule/planner
  errors;
- the real failure mode is task-flow starvation: clean default reaches
  `5877/5877` assigned/kept at `@5000`, while the continuation branch reaches
  only `4612/4612`. The branch increases bounded-window actionfulness
  (`~0.998` actionful ratio) but reduces long-run assignment throughput.

Decision:

- keep all simulated task-frontier continuation interfaces default-off;
- do not promote `MAX_STAGED_NONWAIT=1` despite the `@1000/@3000` gains;
- stop continuation scalar sweeps for now. The mechanism is useful as a
  diagnostic signal, but without scheduler/assignment coupling it starves the
  long horizon.

Updated optimization path:

1. Move from planner-only continuation to coupled route-owner admission:
   a task can receive continuation only if the scheduler keeps enough fresh
   assignment turnover in the same timestep bucket.
2. Add diagnostics that directly compare `assigned/kept`, active final-leg
   share, and bounded actionful ratio per horizon bucket; the gate should fail
   a branch early if assignment throughput drops while actionfulness rises.
3. Test a hard assignment-throughput guard before any future route continuation:
   reject continuation for the current planner call if recent assignment count
   or kept count is below the clean-default rhythm for the same timestep band.
4. Continue architecture work on owner-route + congestion-aware assignment
   together, not planner-only final-target continuation.

## 2026-04-29 Continuation Assignment-Throughput Guard

Implementation update:

- added a default-off planner-side assignment-throughput guard for the
  simulated task-frontier continuation path;
- the guard uses only official-safe state already available in
  `SharedEnvironment`: `curr_task_schedule`, `curr_states`, and
  `curr_timestep/system_timestep`;
- it does not depend on unavailable fields such as `simulation_time_limit` or
  cumulative `num_task_finished`;
- the guard disables continuation for the current planner call when active
  assignment count is below the configured floor, or when the current final-leg
  assignment share is above the configured ceiling;
- benchmark metadata now records guard checks, disabled count, active
  assignment sum, final-leg assignment sum, final-leg percentage sum, and the
  maximum active-assignment requirement used during the run.

New default-off environment controls:

```text
LORR_HUGE_TASK_FRONTIER_CONTINUATION_ASSIGNMENT_GUARD_ENABLE=1
LORR_HUGE_TASK_FRONTIER_CONTINUATION_ASSIGNMENT_GUARD_START_TIMESTEP=<int>
LORR_HUGE_TASK_FRONTIER_CONTINUATION_ASSIGNMENT_GUARD_MIN_ACTIVE=<int>
LORR_HUGE_TASK_FRONTIER_CONTINUATION_ASSIGNMENT_GUARD_MIN_ACTIVE_PCT=<int>
LORR_HUGE_TASK_FRONTIER_CONTINUATION_ASSIGNMENT_GUARD_MAX_FINAL_LEG_PCT=<int>
```

Smoke validation, GPU0 only, 128GiB memory hard gate:

```text
LORR_HUGE_TASK_FRONTIER_CONTINUATION_ENABLE=1
LORR_HUGE_TASK_FRONTIER_CONTINUATION_ASSIGNMENT_GUARD_ENABLE=1
LORR_HUGE_TASK_FRONTIER_CONTINUATION_ASSIGNMENT_GUARD_MIN_ACTIVE=100000
```

| horizon | finished | schedule/planner errors | entry timeouts | guard checks | guard disabled | simulated advances | planner max | peak RSS | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `100` | `3` | `0/0` | `0` | `7` | `7` | `0` | `0.722404s` | `0.94GiB` | smoke pass |

Observed guard metadata:

- active assignment sum: `5120`;
- final-leg assignment sum: `1410`;
- final-leg percentage sum: `181`;
- max active-assignment requirement: `100000`.

Interpretation:

- the guard successfully suppresses simulated continuation when the active
  assignment floor is impossible, and the benchmark wrapper correctly exports
  the new metrics;
- bounded planner continuation action counters can still include non-simulated
  baseline handoff actions, so promotion decisions should use
  `simulated_advances` together with the new guard-disabled counters;
- the next useful step is not another scalar continuation sweep. It is to
  calibrate assignment-throughput thresholds from clean-default `@1000/@3000`
  traces, then only allow continuation while the live assignment rhythm remains
  close to the clean baseline.

Next calibration path:

1. Run clean-default `@1000` and `@3000` with guard metrics enabled but without
   simulated continuation, to collect active-assignment and final-leg-share
   rhythm.
2. Set `MIN_ACTIVE_PCT` and `MAX_FINAL_LEG_PCT` from that rhythm, then retest
   continuation with the hard gate order `@1000 -> @3000 -> @5000`.
3. Reject any branch that improves short actionfulness while reducing
   `assigned/kept` or active assignment rhythm versus clean default.
4. Keep the guard and continuation interfaces default-off until an `@5000`
   branch is at least tied with clean default.

## 2026-04-29 Clean-Default Guard Rhythm Calibration

Benchmark wrapper update:

- `LORR_BENCH_CLEAN_DEFAULT=1` still scrubs strategy variables before running
  `lifelong`;
- the scrub now preserves only
  `LORR_HUGE_TASK_FRONTIER_CONTINUATION_ASSIGNMENT_GUARD_*` diagnostics, so
  clean-default runs can collect guard rhythm without enabling continuation;
- wrapper metadata now also exports derived guard samples:
  active-assignment min/max/last and final-leg-percentage min/max/last.

Same-server calibration, GPU0 only, 128GiB memory hard gate, clean-default
behavior plus guard diagnostics:

| run | horizon | finished | assigned/kept | guard checks | active assignment sum/avg/min/max/last | final-leg pct sum/avg/min/max/last | planner max | peak RSS | wall time |
|---|---:|---:|---:|---:|---|---|---:|---:|---:|
| guard rhythm | `1000` | `549` | `2584/2584` | `7` | `5120 / 731.4 / 512 / 768 / 768` | `181 / 25.9 / 2 / 63 / 63` | `0.740805s` | `1.30GiB` | `76.3s` |
| guard rhythm | `3000` | `2350` | `4389/4389` | `7` | `5120 / 731.4 / 512 / 768 / 768` | `181 / 25.9 / 2 / 63 / 63` | `0.799228s` | `1.82GiB` | `227.0s` |
| meta smoke | `100` | `3` | `769/769` | `7` | `5120 / 731.4 / 512 / 768 / 768` | `181 / 25.9 / 2 / 63 / 63` | `0.710588s` | `0.94GiB` | `9.8s` |

Interpretation:

- current guard telemetry is valid, but it samples only the bounded-planner
  startup window. The `@100`, `@1000`, and `@3000` guard rhythms are identical,
  while assignment throughput diverges later (`769`, `2584`, `4389`);
- therefore this guard is useful as a local continuation safety check, but it
  cannot by itself detect the `@5000` long-run assignment starvation observed
  in the `MAX_STAGED_NONWAIT=1` continuation branch;
- promoting a continuation branch based only on bounded-planner active
  assignments would be unsafe. A hard gate must also include scheduler-side
  throughput after the bounded planner window.

Updated route:

1. Keep planner-side continuation and assignment guard default-off.
2. Add scheduler-side clean-default rhythm diagnostics for assignment turnover:
   assigned count, kept count, and active assignment count by coarse timestep
   buckets.
3. Use those scheduler buckets as the hard gate for future continuation:
   disable or reject any branch whose long-run assignment turnover drops below
   clean-default rhythm, even if short-window actionfulness improves.
4. Stop treating planner-only bounded-window metrics as sufficient promotion
   evidence for `iron`; the next meaningful optimization must couple
   assignment throughput with route commitment.

## 2026-04-29 Scheduler Rhythm Diagnostics

Benchmark wrapper update:

- clean-default scrub now also preserves
  `LORR_IRON_LONG_RUN_RHYTHM_DIAGNOSTICS_*`;
- benchmark metadata parses scheduler-only
  `[LORR_IRON_LONG_RUN_RHYTHM] source=scheduler` records and exports
  interval-level assignment/completion candidate rhythm;
- planner-side rhythm records share the same log tag, so summary parsing
  deliberately ignores non-scheduler rhythm lines.

Clean-default rhythm, GPU0 only, 128GiB memory hard gate:

| horizon | finished | total assigned/kept | rhythm interval | interval assigned/kept | active assignments last | assignment budget last | free agents/tasks after | planner max | peak RSS |
|---|---:|---:|---|---:|---:|---:|---:|---:|---:|
| `1000` | `549` | `2586/2586` | `0-1000` | `2586/2586` | `2044` | `4` | `7952/7952` | `0.780684s` | `1.30GiB` |
| `3000` | `2337` | `4376/4376` | `0-1000` | `2593/2593` | `2038` | `10` | `7952/7952` | `0.793217s` | `1.89GiB` |
| `3000` | `2337` | `4376/4376` | `1000-2000` | `592/592` | `2041` | `7` | `7952/7952` | `0.793217s` | `1.89GiB` |
| `3000` | `2337` | `4376/4376` | `2000-3000` | `1191/1191` | `2037` | `11` | `7952/7952` | `0.793217s` | `1.89GiB` |

Interpretation:

- the scheduler is already running near the active-task cap (`~2037-2044`
  active assignments), so simply increasing bounded planner actionfulness is
  not enough;
- the middle bucket (`1000-2000`) has a natural low-turnover period
  (`592` assignments), while the final bucket rebounds to `1191`. Future
  continuation gates must not mistake this baseline dip for a regression;
- the previous failed continuation branch at `@5000` had `4612/4612`
  assigned/kept versus clean default `5877/5877`, so the hard gate should focus
  on cumulative assignment turnover by bucket, not only active assignment count.

Next implementation target:

1. Add a default-off experiment gate that can compare live scheduler rhythm
   against fixed floor values per interval band.
2. Start with diagnostic-only rejection flags:
   - `0-1000`: warn below roughly `2500` assigned;
   - `1000-2000`: warn below roughly `550` assigned;
   - `2000-3000`: warn below roughly `1100` assigned.
3. Do not use these floors to change behavior until they are validated against
   continuation branches at `@1000`, `@3000`, and `@5000`.
4. For architecture work, prefer scheduler-coupled route commitment over
   planner-only continuation: route commitment may only stay enabled if the
   scheduler rhythm remains above the relevant floor.

Implementation follow-up:

- benchmark metadata now includes diagnostic-only rhythm floor checks for the
  first three 1000-step scheduler buckets;
- current floors are intentionally conservative and derived from clean-default
  rhythm:
  - `0-1000`: `2500` assignments;
  - `1000-2000`: `550` assignments;
  - `2000-3000`: `1100` assignments;
- exported fields include total floor checks, violation count, minimum/last
  margin, and per-bucket violation flags;
- these are not promotion criteria by themselves. They are rejection signals:
  any future continuation or route-commitment branch with a floor violation
  must be rejected before spending `@5000` time, unless the floor is first
  recalibrated by a clean-default repeat.

## 2026-04-29 Rhythm Floor Gate Validation

Validation runs, GPU0 only, 128GiB memory hard gate:

| run | horizon | status | finished | total assigned/kept | floor checks/violations | floor margin min/last | total floor violations | peak RSS | wall time |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| impossible bucket-floor smoke | `1000` | `iron_rhythm_floor_failed` | `547` | n/a | `1/1` | n/a / `-997414` | n/a | `1.31GiB` | `77.6s` |
| continuation `MAX_STAGED_NONWAIT=2 FINAL_TARGET_ONLY=1` | `3000` | `ok` | `2382` | `4422/4422` | `3/0` | `27/132` | `0` | `1.97GiB` | `229.2s` |
| impossible total-floor smoke | `100` | `iron_rhythm_total_floor_failed` | `3` | `769/769` | `0/0` | `0/0` | `1` | `0.94GiB` | `9.8s` |
| impossible task-floor smoke | `50` | `task_finished_floor_failed` | `0` | n/a | `0/0` | `0/0` | `0` | `0.94GiB` | `8.3s` |

Interpretation:

- bucket floors are wired correctly and can stop catastrophic starvation before
  wasting `@5000` time;
- the tested continuation branch no longer reproduces the older rejected
  `@3000` behavior in this worktree: it reaches `2382`, above the clean-default
  rhythm run (`2337`) and above the clean-default assigned/kept total
  (`4422` vs `4376`);
- therefore bucket floors alone are too coarse as a promotion gate. They should
  remain a hard rejection signal, while promotion still requires score and
  cumulative assignment/kept throughput to meet the current clean-default or
  historical-best floor;
- benchmark metadata now also supports a default-off cumulative rhythm gate:
  `LORR_BENCH_FAIL_ON_IRON_RHYTHM_TOTAL_FLOOR=1` plus
  `LORR_BENCH_IRON_RHYTHM_TOTAL_ASSIGNED_FLOOR` and/or
  `LORR_BENCH_IRON_RHYTHM_TOTAL_KEPT_FLOOR`;
- benchmark metadata also supports a generic score gate:
  `LORR_BENCH_FAIL_ON_TASK_FINISHED_FLOOR=1` plus
  `LORR_BENCH_TASK_FINISHED_FLOOR`. This is the submission-style hard gate:
  if the branch does not meet the protected score floor, the case status is
  marked `task_finished_floor_failed`.

Updated gate recipe:

1. For `@1000`, keep the bucket floor gate only as a catastrophic stop.
2. For `@3000`, require no bucket-floor violation and total assigned/kept to be
   at least the latest clean-default calibration (`4376`, with a small repeat
   tolerance only if the clean repeat itself drifts).
3. For `@5000`, require total assigned/kept near the protected clean-default
   long-run floor (`5877/5877`) before considering any planner-side actionful
   gains. The known bad continuation branch (`4612/4612`) would fail this gate.
4. Do not promote an iron-only architecture branch unless it clears both the
   score floor and the cumulative rhythm floor at the longest tested horizon.

## 2026-04-29 Gated Continuation Ladder Result

Candidate:

- `LORR_HUGE_TASK_FRONTIER_CONTINUATION_ENABLE=1`
- `LORR_HUGE_TASK_FRONTIER_CONTINUATION_REQUIRE_CORRIDOR=1`
- `LORR_HUGE_TASK_FRONTIER_CONTINUATION_MAX_STAGED_NONWAIT=2`
- `LORR_HUGE_TASK_FRONTIER_CONTINUATION_FINAL_TARGET_ONLY=1`
- `LORR_HUGE_TASK_FRONTIER_CONTINUATION_ASSIGNMENT_GUARD_ENABLE=1`

Same-server validation, GPU0 only, 128GiB memory hard gate:

| horizon | status | finished | task floor / margin | assigned/kept | total floor / margin | bucket checks/violations | bucket margin min/last | simulated advances | planner max | peak RSS | wall time |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `1000` | `ok` | `567` | `553 / +14` | `2605/2605` | `2586 / +19` | `1/0` | `105/105` | `1315` | `0.806130s` | `1.27GiB` | `78.6s` |
| `3000` | `ok` | `2355` | `2337 / +18` | `4393/4393` | `4376 / +17` | `3/0` | `22/113` | `1301` | `0.816156s` | `1.91GiB` | `232.4s` |
| `5000` | `task_finished_floor_failed` | `2590` | `3701 / -1111` | `4763/4763` | `5877 / -1114` | `3/1` | `-519/-519` | `1669` | `0.801978s` | `1.63GiB` | `375.6s` |

`@5000` scheduler rhythm:

| interval | assigned/kept | active assignments | assignment budget | free agents/tasks after |
|---|---:|---:|---:|---:|
| `0-1000` | `2553/2553` | `2041` | `7` | `7952/7952` |
| `1000-2000` | `1261/1261` | `2038` | `10` | `7952/7952` |
| `2000-3000` | `581/581` | `2044` | `4` | `7952/7952` |
| `3000-4000` | `299/299` | `2044` | `132` | `7824/7824` |
| `4000-5000` | `69/69` | `2175` | `1` | `7824/7824` |

Decision:

- reject this continuation branch. It passes `@1000/@3000` but repeats the
  long-run failure mode at `@5000`;
- the core failure is not memory or planner timeout. Planner max remains below
  `0.82s`, peak RSS stays below `2GiB`, and active assignments remain high;
- the failure is late task turnover collapse: after `t=3000`, new
  assigned/kept tasks fall to `299`, then `69`, while the active assignment
  pool is still saturated. Continuation is keeping agents busy, but not on a
  productive task-completion rhythm.

Next route:

1. Keep continuation default-off and do not point iron submission to this
   branch.
2. Add late-bucket rhythm floors (`3000-4000`, `4000-5000`) after a clean
   default `@5000` diagnostic repeat, so future branches can fail earlier on
   long-horizon turnover collapse.
3. Shift optimization away from planner-side continuation volume. The next
   architecture change should target scheduler-coupled reassignment/route
   renewal: when active assignments are saturated but per-bucket turnover drops,
   release or reprioritize low-yield long routes instead of extending final-leg
   commitments.
4. Any new iron branch must clear:
   - `@1000` protected score floor;
   - `@3000` score and cumulative assignment floor;
   - `@5000` score floor, cumulative assignment floor, and late-bucket rhythm
     floor once calibrated.

## 2026-04-29 Clean-Default Late Rhythm Calibration

Clean-default repeat, GPU0 only, 128GiB memory hard gate, scheduler rhythm
diagnostics only:

| horizon | status | finished | assigned/kept | planner max | peak RSS | wall time |
|---:|---|---:|---:|---:|---:|---:|
| `5000` | `ok` | `3697` | `5867/5867` | `0.821871s` | `2.13GiB` | `377.6s` |

Clean-default `@5000` rhythm:

| interval | assigned/kept | active assignments | assignment budget | free agents/tasks after |
|---|---:|---:|---:|---:|
| `0-1000` | `2546/2546` | `2041` | `7` | `7952/7952` |
| `1000-2000` | `1276/1276` | `2038` | `10` | `7952/7952` |
| `2000-3000` | `679/679` | `2042` | `6` | `7952/7952` |
| `3000-4000` | `876/876` | `2041` | `135` | `7824/7824` |
| `4000-5000` | `490/490` | `2172` | `4` | `7824/7824` |

Correction:

- the earlier `2000-3000` bucket floor of `1100` is valid for the shorter
  `@3000` rhythm calibration, but it is not valid for `@5000`: clean default
  itself reaches only `679` in that bucket;
- fixed bucket floors must therefore be horizon-aware. The benchmark wrapper
  now uses a lower default `2000-3000` floor for `@5000+`, and also exports
  late-bucket floors for `3000-4000` and `4000-5000`;
- calibrated default `@5000` bucket floors:
  - `0-1000`: `2500`;
  - `1000-2000`: `550`;
  - `2000-3000`: `650`;
  - `3000-4000`: `800`;
  - `4000-5000`: `450`.

Re-evaluating the rejected continuation branch against these calibrated
`@5000` floors:

| interval | branch assigned/kept | calibrated floor | margin |
|---|---:|---:|---:|
| `0-1000` | `2553/2553` | `2500` | `+53` |
| `1000-2000` | `1261/1261` | `550` | `+711` |
| `2000-3000` | `581/581` | `650` | `-69` |
| `3000-4000` | `299/299` | `800` | `-501` |
| `4000-5000` | `69/69` | `450` | `-381` |

This confirms the failure is a late turnover collapse, not a false positive
from the old `2000-3000` floor. Future `@5000` branches should run with both
`LORR_BENCH_FAIL_ON_IRON_RHYTHM_FLOOR=1` and the cumulative/score floors.

## 2026-04-29 Scheduler-Coupled Route Renewal Probes

Motivation:

- the failed continuation branch keeps active assignments high but collapses
  late task turnover;
- clean-default lifecycle diagnostics show the late bottleneck is not mostly
  final-leg tasks already sitting at their target. At `t=4000`, only `8`
  final-leg agents have reached the final target, while active tasks are split
  into `729` final-leg and `1305` non-final/unopened assignments;
- therefore the next probes target scheduler-side task selection and conservative
  route renewal, not planner continuation volume.

Clean-default lifecycle diagnostic, GPU0 only, 128GiB memory hard gate:

| horizon | status | finished | assigned/kept | planner max | peak RSS | wall time |
|---:|---|---:|---:|---:|---:|---:|
| `5000` | `ok` | `3673` | `5849/5849` | `0.953738s` | `2.05GiB` | `383.5s` |

Lifecycle snapshots:

| timestep | finished delta | active | opened | unopened | final-leg | final target reached | final-leg age avg/max | stale final-leg | distance avg | distance >64 |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `1000` | `499` | `2040` | `1986` | `54` | `1986` | `10` | `764/990` | `0` | `251` | `1744` |
| `2000` | `1273` | `2037` | `1819` | `218` | `1819` | `7` | `918/1990` | `0` | `372` | `1669` |
| `3000` | `699` | `2040` | `1395` | `645` | `1395` | `7` | `1441/2990` | `1` | `303` | `1230` |
| `4000` | `741` | `2034` | `729` | `1305` | `729` | `8` | `1995/3990` | `21` | `276` | `574` |

Interpretation:

- late turnover loss is tied to active-pool composition: by `t=4000`, most
  active assignments are no longer final-leg; they are non-final/unopened tasks
  that still occupy the active cap;
- final-leg unsafe release is not the primary fix. It failed the short gate
  (`551 < 553 @1000`) and the diagnostic shows too few reached final-leg agents
  to explain the `4000-5000` collapse;
- assignment-only finishability penalty is also insufficient: it improves the
  `3000-4000` bucket but misses the protected score and cumulative floors.

Probe results, GPU0 only, 128GiB memory hard gate:

| branch | horizon | status | finished | task margin | assigned/kept | total assigned margin | bucket margin min/last | planner max | peak RSS | decision |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---|
| late final-leg unsafe release | `1000` | `task_finished_floor_failed` | `551` | `-2` | `2588/2588` | `+2` | `88/88` | `0.808607s` | `1.29GiB` | reject before `@3000` |
| finishability penalty from `t=3000` | `5000` | `task_finished_floor_failed` | `3661` | `-40` | `5835/5835` | `-42` | `-25/-25` | `0.835487s` | `2.05GiB` | reject |
| unopened stalled release from `t=3000` | `5000` | `task_finished_floor_failed` | `3641` | `-60` | `5817/5817` | `-60` | `-4/-4` | `0.852145s` | `2.01GiB` | reject |

Late bucket comparison:

| branch | `2000-3000` | `3000-4000` | `4000-5000` |
|---|---:|---:|---:|
| clean-default lifecycle repeat | `699` | `869` | `461` |
| finishability penalty | `682` | `901` | `425` |
| unopened stalled release | `709` | `860` | `446` |

Decision:

- do not promote any of these branches;
- finishability penalty and unopened stalled release are close enough to keep as
  diagnostics, but neither solves the protected `@5000` gap;
- the next implementation should be an active-pool replacement diagnostic:
  identify active non-final/unopened assignments with old age, long pickup or
  remaining distance, and poor progress, then compare them against currently
  free tasks that have lower finishability cost. Only if the replacement score
  is strongly positive should the scheduler release a bounded number of those
  active assignments.

Next implementation target:

1. Add a default-off `iron_low_yield_active_assignment_diagnostics` pass after
   `seed_proposed_schedule` and before `assignment_budget` is computed.
2. Emit counts by active task type: unopened, non-final opened, final-leg;
   within unopened/non-final, count old+long and non-improving candidates.
3. Estimate a replacement opportunity count using free tasks whose
   pickup+remaining cost is below a late-horizon finishability threshold.
4. Only after that diagnostic confirms replacement supply exists, implement a
   bounded release policy. Hard gate remains `@1000 -> @3000 -> @5000`; no
   route-renewal branch is promotable without clearing protected score and
   rhythm floors.

## 2026-04-29 Low-Yield Active Assignment Diagnostic

Implementation:

- added default-off scheduler diagnostic
  `LORR_IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_DIAGNOSTICS_ENABLE`;
- clean-default wrapper now preserves
  `LORR_IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_*` diagnostics;
- emitted fields include active task composition, old+long unopened/non-final
  candidates, stale unopened/non-final candidates, and rough replacement-task
  supply against the remaining horizon.

Clean-default diagnostic run, GPU0 only, 128GiB memory hard gate:

| horizon | status | finished | assigned/kept | planner max | peak RSS | wall time |
|---:|---|---:|---:|---:|---:|---:|
| `5000` | `ok` | `3706` | `5877/5877` | `0.827919s` | `2.07GiB` | `380.6s` |

Low-yield active assignment snapshots:

| timestep | active | unopened | final-leg | old+long unopened | stale unopened | unopened age avg | unopened distance avg | remaining time | replacement fit/short |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `1000` | `2041` | `52` | `1989` | `8` | `0` | `936` | `45` | `4000` | `4096/3908` |
| `2000` | `2042` | `189` | `1853` | `7` | `1` | `1583` | `24` | `3000` | `4096/3108` |
| `3000` | `2041` | `529` | `1512` | `7` | `104` | `2154` | `16` | `2000` | `3943/1240` |
| `4000` | `2042` | `1160` | `882` | `3` | `412` | `2802` | `12` | `1000` | `1381/1` |

Scheduler rhythm for the same run:

| interval | assigned/kept | active assignments | assignment budget |
|---|---:|---:|---:|
| `0-1000` | `2543/2543` | `2041` | `7` |
| `1000-2000` | `1270/1270` | `2042` | `6` |
| `2000-3000` | `701/701` | `2041` | `7` |
| `3000-4000` | `852/852` | `2042` | `134` |
| `4000-5000` | `511/511` | `2176` | `0` |

Interpretation:

- the active pool is not dominated by far old unopened assignments. At
  `t=4000`, only `3` unopened assignments satisfy the old+long threshold;
- the actual pattern is many stale unopened assignments that are already close
  to pickup (`1160` unopened, average pickup distance `12`, `412` stale);
- replacement supply exists in a loose sense (`1381` tasks fit the remaining
  horizon threshold), but nearly none are very short (`1` short task). Blindly
  releasing active tasks would mostly churn similar work rather than unlock a
  clearly better queue;
- this explains why unopened stalled release did not beat clean default: the
  released set is too small or too close-to-pickup to be the main bottleneck.

Updated next route:

1. Do not implement broad active-assignment release yet.
2. Shift the next architecture probe to pickup-zone local progress:
   identify agents close to unopened pickup targets that remain stale, then
   improve their first-step execution through local repair, pickup-cell
   reservation, or assignment-side congestion avoidance around pickup cells.
3. Keep low-yield diagnostics as the gate for any future route-renewal branch:
   release only if old+long or stale+far candidates are large enough, not merely
   because active assignments are saturated.

## 2026-04-29 Unopened Close Reserve Probe

Implementation:

- generalized the existing early-only `LORR_HUGE_UNOPENED_ONE_STEP_RESERVE`
  bounded-planner frontier hook into a default-off close-pickup reserve:
  - `LORR_HUGE_UNOPENED_CLOSE_RESERVE_ENABLE`;
  - `LORR_HUGE_UNOPENED_CLOSE_RESERVE_START_TIMESTEP`;
  - `LORR_HUGE_UNOPENED_CLOSE_RESERVE_END_TIMESTEP`;
  - `LORR_HUGE_UNOPENED_CLOSE_RESERVE_BUDGET`;
  - `LORR_HUGE_UNOPENED_CLOSE_RESERVE_MAX_DISTANCE`;
  - `LORR_HUGE_UNOPENED_CLOSE_RESERVE_STDOUT`;
- default behavior is unchanged. The late reserve path is off unless explicitly
  enabled.

Gated probe, GPU0 only, 128GiB memory hard gate:

| branch | horizon | status | finished | task margin | assigned/kept | total assigned margin | bucket violations | bucket margin min/last | planner max | peak RSS | wall time |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| late-only close reserve from `t=3000` | `1000` | `task_finished_floor_failed` | `546` | `-7` | `2588/2588` | `+2` | `0` | `88/88` | `0.758765s` | `1.31GiB` | `77.8s` |
| close reserve from `t=0`, budget `128`, distance `8` | `1000` | `ok` | `554` | `+1` | `2587/2587` | `+1` | `0` | `87/87` | `0.783224s` | `1.28GiB` | `79.6s` |
| close reserve from `t=0`, budget `128`, distance `8` | `3000` | `ok` | `2341` | `+4` | `4378/4378` | `+2` | `0` | `20/107` | `0.797080s` | `1.91GiB` | `234.0s` |
| close reserve from `t=0`, budget `128`, distance `8` | `5000` | `task_finished_floor_failed` | `2183` | `-1518` | `4358/4358` | `-1519` | `4` | `-563/-418` | `0.784358s` | `1.49GiB` | `367.1s` |

`@5000` scheduler rhythm for the start-0 close reserve:

| interval | assigned/kept | active assignments | assignment budget |
|---|---:|---:|---:|
| `0-1000` | `2495/2495` | `2039` | `9` |
| `1000-2000` | `1144/1144` | `2042` | `6` |
| `2000-3000` | `450/450` | `2045` | `3` |
| `3000-4000` | `237/237` | `2047` | `129` |
| `4000-5000` | `32/32` | `2176` | `0` |

Decision:

- reject close-pickup bounded-frontier reserve. It passes short and mid gates
  but catastrophically collapses long-run turnover;
- stdout confirms this hook only fires in the early bounded-planner window
  (`t=0..50` in this run). It is not a true late pickup-zone repair mechanism;
- reserving many close unopened agents early overcommits the active pool to
  near-pickup work and repeats the same failure mode more severely: active
  assignments stay saturated while late assigned/kept turnover collapses.

Updated next route:

1. Do not continue bounded-frontier reserve tuning for iron.
2. Move pickup-zone work to the post-window path that is still active at
   `t=3000+`: scheduler-side assignment scoring, executor/planner local repair,
   or a late active-assignment replacement policy gated by low-yield diagnostics.
3. Any future pickup-zone local progress branch must include `@5000` late bucket
   rhythm in the first full validation; short/mid improvements are not enough.

## 2026-04-29 Executable Pickup/Assignment Gate Rechecks

Motivation:

- after close-pickup bounded-frontier reserve failed, the next candidate was the
  post-window scheduler path that remains active after the bounded planner
  expires;
- two existing default-off interfaces were replayed with hard gates:
  assignment-time executable slot scoring and completion-candidate executable
  pickup scoring.

Validation on `iron-example_10000.json @1000`, GPU0 only, 128GiB memory hard
gate:

| branch | status | finished | task margin vs `553` | assigned/kept | total assigned margin vs `2586` | planner max | peak RSS | decision |
|---|---|---:|---:|---:|---:|---:|---:|---|
| assignment executable slot gate, default penalties | `task_finished_floor_failed` | `521` | `-32` | `2561/2561` | `-25` | `0.763242s` | `1.30GiB` | reject |
| completion executable pickup score, default penalties | `task_finished_floor_failed` | `543` | `-10` | `2583/2583` | `-3` | `0.790654s` | `1.29GiB` | reject |

Conclusion:

- first-step orientation/blockage is not a safe global scheduler score for iron;
- assignment-time gating is especially harmful because it reduces both task
  completions and assignment turnover;
- completion-candidate scoring is less destructive but still below the protected
  short proxy and does not justify `@3000`;
- do not continue scalar penalty/credit sweeps for these two interfaces.

## 2026-04-29 Near-Completion Owner Route-Slot Probe

Implementation:

- added a default-off shared near-completion owner cohort in
  `CombinedTrackIronArchitecture`;
- scheduler records newly assigned iron tasks only when both
  `pickup_cost + remaining_cost` and `remaining_cost` are below configured
  limits;
- planner reuses the post-window stable route-slot path, but in this mode it
  only protects agents still in the near-completion owner cohort;
- controls:
  - `LORR_IRON_NEAR_COMPLETION_OWNER_ROUTE_SLOT_ENABLE`;
  - `LORR_IRON_NEAR_COMPLETION_OWNER_ROUTE_SLOT_START_TIMESTEP`;
  - `LORR_IRON_NEAR_COMPLETION_OWNER_ROUTE_SLOT_TTL`;
  - `LORR_IRON_NEAR_COMPLETION_OWNER_MAX_TOTAL_COST`;
  - `LORR_IRON_NEAR_COMPLETION_OWNER_MAX_REMAINING_COST`.

Gated validation, GPU0 only, 128GiB memory hard gate:

| branch | horizon | status | finished | task margin | assigned/kept | total assigned margin | bucket violations | planner max | peak RSS | decision |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---|
| near-completion owner route-slot, max total/remaining `300` | `1000` | `ok` | `548` | `0` | `2587/2587` | `+3` | `0` | `0.791361s` | `1.30GiB` | short neutral |
| near-completion owner route-slot, max total/remaining `300` | `3000` | `task_finished_floor_failed` | `2208` | `-161` | `4252/4252` | `-124` | `1` | `0.842573s` | `1.67GiB` | reject |

`@3000` rhythm:

| interval | assigned/kept | floor | margin |
|---|---:|---:|---:|
| `0-1000` | `2595/2595` | `2500` | `+95` |
| `1000-2000` | `585/585` | `550` | `+35` |
| `2000-3000` | `1072/1072` | `1100` | `-28` |

Conclusion:

- the narrower owner cohort avoids an immediate short-window regression, but it
  still collapses medium-horizon task flow;
- this rejects post-window stable route-slot ownership as the next iron
  architecture lever, even when restricted to near-completion admissions;
- the recurring pattern is now consistent across long-owner, owner-priority,
  owner-group RHPP, continuation, and near-completion route-slot probes:
  planner-side ownership overlays can improve or preserve early actionfulness,
  but they reduce later assignment turnover unless the scheduler changes the task
  lifecycle itself;
- keep the implementation default-off. Do not run `@5000` for this branch.

Updated route:

1. Stop route-slot/cohort overlays as a promotion path.
2. Move the next architecture work to task lifecycle policy before final-leg
   ownership is established: admit fewer medium/long tasks into the same wave,
   or split active capacity by lifecycle class instead of applying a post-window
   repair after the wave forms.
3. Use the scheduler rhythm floors as the primary rejection gate for any future
   branch; `@1000` neutrality is not sufficient.

## 2026-04-29 Pre-Wave Lifecycle Admission Recheck

Motivation:

- post-window owner/cohort overlays repeatedly preserve or improve short
  actionfulness but reduce later assignment turnover;
- the next hypothesis is that iron needs lifecycle control before the large
  final-leg wave forms, not after ownership has already moved into final-leg
  tasks;
- instead of adding a new selector immediately, this reuses the existing
  default-off assignment bucket gate as a lifecycle admission proxy.

Experiment:

```text
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_ENABLE=1
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_START_TIMESTEP=0
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MAX_TOTAL_BUCKET=5
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MAX_REMAINING_BUCKET=5
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_LONG_RESERVE_PCT=0
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MIN_LONG_KEPT=0
```

Gated validation, GPU0 only, 128GiB memory hard gate:

| branch | horizon | status | finished | task margin | assigned/kept | total assigned margin | bucket violations | planner max | peak RSS | decision |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---|
| pre-wave bucket gate, full horizon | `1000` | `ok` | `549` | `+1` vs `548` | `2586/2586` | `+2` | `0` | `0.773843s` | `1.31GiB` | weak short signal |
| pre-wave bucket gate, full horizon | `3000` | `task_finished_floor_failed` | `2355` | `-14` vs `2369` | `4397/4397` | `+21` | `0` | `0.836602s` | `1.90GiB` | reject for promotion |
| pre-wave bucket gate, end at `1000` | `3000` | `task_finished_floor_failed` | `2311` | `-58` vs `2369` | `4348/4348` | `-28` | `0` | `0.824341s` | `1.73GiB` | hard reject |

Full-horizon `@3000` rhythm:

| interval | assigned/kept | floor | margin |
|---|---:|---:|---:|
| `0-1000` | `2595/2595` | `2500` | `+95` |
| `1000-2000` | `585/585` | `550` | `+35` |
| `2000-3000` | `1217/1217` | `1100` | `+117` |

Interpretation:

- this is the first scheduler-side lifecycle variant in the recent batch that
  preserves assignment rhythm at `@3000`;
- it still loses completions against the high clean-default `2369 @3000` line,
  so it cannot be promoted;
- early-only gating is worse than full-horizon gating, which means the useful
  signal is not merely smoothing the initial cap expansion. The selected task
  mix remains important after the first 1000 ticks;
- the branch should not go to `@5000` yet because it missed the task gate, even
  though it passed rhythm floors.

Next diagnostic:

1. Run clean default and full-horizon pre-wave bucket gate with
   `LORR_IRON_COMPLETION_CONVERSION_DIAGNOSTICS_ENABLE=1` and
   `LORR_IRON_ASSIGNMENT_CONVERSION_SAMPLER_ENABLE=1`.
2. Compare selected/completed/expired bucket distributions, especially bucket
   `5` versus bucket `6+`.
3. Only after identifying a bucket class with positive conversion should a new
   lifecycle selector be implemented. Do not continue blind bucket threshold
   sweeps.

## 2026-04-29 Conversion-Guided Bucket Lifecycle Probe

Diagnostics setup:

```text
LORR_IRON_COMPLETION_CONVERSION_DIAGNOSTICS_ENABLE=1
LORR_IRON_COMPLETION_CONVERSION_WINDOW=1000
LORR_IRON_COMPLETION_CONVERSION_EMIT_INTERVAL=1000
LORR_IRON_ASSIGNMENT_CONVERSION_SAMPLER_ENABLE=1
LORR_IRON_ASSIGNMENT_CONVERSION_SAMPLER_WINDOW=1000
LORR_IRON_ASSIGNMENT_CONVERSION_SAMPLER_EMIT_INTERVAL=1000
```

Default diagnostic run, `iron-example_10000.json @3000`, GPU0 only, 128GiB
memory hard gate:

| interval end | assigned interval | completed interval | expired interval | selected b3/b4/b5 | completed b3/b4/b5 | expired b3/b4/b5 |
|---:|---:|---:|---:|---:|---:|---:|
| `1000` | `2587` | `549` | `222` | `380 / 1303 / 773` | `319 / 110 / 0` | `46 / 169 / 0` |
| `2000` | `587` | `23` | `1804` | `15 / 87 / 481` | `12 / 8 / 0` | `4 / 1017 / 781` |

Interpretation:

- bucket `5` has effectively zero 1000-tick conversion in this proxy. It is not
  a short-horizon completion source;
- bucket `4` is mixed: it contributes some completions but is also the dominant
  expiry source in the next window;
- this supports a targeted bucket `<=4` admission test, not another broad
  post-window owner repair.

Strict bucket `<=4` probe:

```text
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_ENABLE=1
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_START_TIMESTEP=0
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MAX_TOTAL_BUCKET=4
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MAX_REMAINING_BUCKET=4
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_LONG_RESERVE_PCT=0
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MIN_LONG_KEPT=0
```

Gated validation:

| branch | horizon | status | finished | task margin | assigned/kept | total assigned margin | bucket violations | planner max | peak RSS | decision |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---|
| strict bucket `<=4` | `1000` | `ok` | `551` | `+3` vs `548` | `2588/2588` | `+4` | `0` | `0.782757s` | `1.30GiB` | short positive |
| strict bucket `<=4` | `3000` | `task_finished_floor_failed` | `2347` | `-22` vs `2369` | `4388/4388` | `+12` | `0` | `0.856564s` | `1.89GiB` | reject for promotion |

Conclusion:

- conversion diagnostics correctly identified bucket `5` as a poor short-window
  converter, and strict `<=4` improves `@1000`;
- however, the `@3000` gate still fails. The branch preserves scheduler rhythm
  but does not convert enough of the admitted bucket `4` work into completed
  tasks;
- do not promote strict bucket `<=4`, and do not run `@5000`;
- the next selector must split bucket `4` rather than simply include or exclude
  it. Candidate signals to test next:
  - route direction from assignment sampler;
  - pickup/finish congestion bins inside bucket `4`;
  - lower-cost sub-buckets using raw `total_cost` or `remaining_cost`, not only
    coarse bucket IDs.

## 2026-04-29 Bucket-4 Direction Cross-Diagnostic

Implementation:

- extended the default-off assignment conversion sampler with a total-bucket x
  route-direction cross counter;
- the stdout emission currently reports the bucket `4` direction split as
  `b4_dir_assigned_N`, `b4_dir_completed_N`, and `b4_dir_expired_N`;
- added a default-off assignment bucket gate hook:
  `LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_BUCKET4_REJECT_DIRECTION_MASK`.
  The mask is only read when the assignment bucket gate is enabled. Default
  behavior remains unchanged.

Strict bucket `<=4` cross-diagnostic, `iron-example_10000.json @3000`, GPU0,
128GiB memory hard gate:

| branch | status | finished | assigned/kept | total assigned margin | bucket violations | planner max | peak RSS | decision |
|---|---|---:|---:|---:|---:|---:|---:|---|
| strict bucket `<=4` + cross diagnostic | `ok` | `2393` | `4432/4432` | `+56` | `0` | `0.823248s` | `1.97GiB` | promising but must be reproduced |

Bucket `4` direction split:

| interval end | dir | assigned | completed | expired | note |
|---:|---:|---:|---:|---:|---|
| `1000` | `0` | `206` | `19` | `25` | medium |
| `1000` | `1` | `99` | `9` | `8` | medium |
| `1000` | `2` | `239` | `22` | `42` | medium, high expiry |
| `1000` | `3` | `116` | `4` | `16` | weak |
| `1000` | `4` | `212` | `13` | `23` | weak-medium |
| `1000` | `5` | `102` | `13` | `11` | strongest among bucket `4` |
| `1000` | `6` | `241` | `23` | `36` | medium, high expiry |
| `1000` | `7` | `92` | `4` | `12` | weak |
| `2000` | `0` | `12` | `1` | `161` | expiry-dominated |
| `2000` | `1` | `14` | `1` | `81` | expiry-dominated |
| `2000` | `2` | `15` | `2` | `173` | expiry-dominated |
| `2000` | `3` | `14` | `2` | `95` | expiry-dominated |
| `2000` | `4` | `15` | `2` | `174` | expiry-dominated |
| `2000` | `5` | `9` | `0` | `78` | expiry-dominated |
| `2000` | `6` | `15` | `1` | `182` | expiry-dominated |
| `2000` | `7` | `5` | `0` | `76` | expiry-dominated |

Interpretation:

- the surprisingly strong `2393 @3000` score contradicts the previous strict
  bucket `<=4` run (`2347`). Treat it as a reproducibility candidate, not as a
  promoted result, until the exact non-diagnostic branch is rerun;
- route direction is a real bucket `4` sub-signal in the first 1000 ticks:
  `dir3/dir7` have the weakest completion counts, while `dir5` has the best
  local conversion;
- after timestep `1000`, bucket `4` is mostly expiry-dominated in every
  direction. Direction alone cannot fix the mid-horizon lifecycle problem.

Bucket `4` direction rejection trial:

```text
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_ENABLE=1
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_START_TIMESTEP=0
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MAX_TOTAL_BUCKET=4
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MAX_REMAINING_BUCKET=4
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_LONG_RESERVE_PCT=0
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MIN_LONG_KEPT=0
LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_BUCKET4_REJECT_DIRECTION_MASK=136
```

Validation:

| branch | horizon | status | finished | task margin | assigned/kept | total assigned margin | rejected bucket4 dir candidates | peak RSS | decision |
|---|---:|---|---:|---:|---:|---:|---:|---:|---|
| reject bucket4 `dir3/dir7` | `1000` | `iron_rhythm_total_floor_failed` | `529` | `-19` vs `548` | `2567/2567` | `-17` | about `194-195` early candidates | `1.31GiB` | hard reject |

Conclusion:

- direct direction rejection is too destructive. It removes enough preferred
  candidates to reduce assignment turnover and immediate completions;
- keep the bucket4 direction mask as a diagnostic/test hook only. Do not promote
  or run `@3000` for this rejected branch;
- the next useful branch should split bucket `4` by raw cost or remaining-cost
  subranges, not by coarse direction alone. If direction is used again, it
  should be a soft score inside a larger admission model, not a hard filter.

Strict bucket `<=4` non-diagnostic reproduction:

| branch | horizon | status | finished | assigned/kept | total assigned margin | bucket violations | planner max | peak RSS | decision |
|---|---:|---|---:|---:|---:|---:|---:|---:|---|
| strict bucket `<=4` repro, no conversion sampler | `3000` | `iron_rhythm_total_floor_failed` | `2230` | `4271/4271` | `-105` | `2` | `0.828960s` | `1.81GiB` | hard reject |

Reproduction conclusion:

- the `2393 @3000` cross-diagnostic run is not reproducible enough to promote;
- strict bucket `<=4` is unstable under the current lifecycle and can starve
  mid-horizon turnover (`1000-2000` dropped to `564`, cumulative turnover
  missed the protected floor by `105`);
- do not continue the strict bucket promotion path. Use the diagnostic evidence
  only to design a more stable admission model:
  - raw cost subranges inside bucket `4`;
  - owner/route persistence for the subset admitted after timestep `1000`;
  - soft scoring instead of hard removal when preferred supply is tight.

## 2026-04-29 Bucket-4 Raw-Cost Subrange Trial

Implementation:

- extended the assignment bucket gate with default-off raw-cost test hooks:
  `LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_BUCKET4_MAX_TOTAL_COST` and
  `LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_BUCKET4_MAX_REMAINING_COST`;
- added a separate default-off soft score:
  `LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_ENABLE`;
- the hard gate moves bucket `4` candidates above the raw threshold out of the
  preferred set. The soft score keeps candidates selectable but adds a capped
  ordering penalty when bucket `4` raw total/remaining cost exceeds configured
  thresholds;
- useful soft-score controls:
  `LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_START_TIMESTEP`,
  `LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_END_TIMESTEP`,
  `LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_MAX_TOTAL_COST`,
  `LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_MAX_REMAINING_COST`,
  `LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_WEIGHT`,
  `LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_DIVISOR`, and
  `LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_MAX_PENALTY`;
- default behavior is unchanged when env vars are unset.

Hard subrange validation, GPU0 only, 128GiB memory hard gate:

| branch | horizon | status | finished | task margin | assigned/kept | total assigned margin | raw-rejected candidates | peak RSS | decision |
|---|---:|---|---:|---:|---:|---:|---:|---:|---|
| bucket gate, bucket4 raw `<=384` | `1000` | `iron_rhythm_total_floor_failed` | `547` | `-1` vs `548` | `2581/2581` | `-3` | about `719-731` early candidates | `1.30GiB` | reject |
| bucket gate, bucket4 raw `<=448` | `1000` | `iron_rhythm_total_floor_failed` | `544` | `-4` vs `548` | `2582/2582` | `-2` | about `378-390` early candidates | `1.28GiB` | hard reject |

Soft-score validation:

```text
LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_ENABLE=1
LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_MAX_TOTAL_COST=448
LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_MAX_REMAINING_COST=448
LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_WEIGHT=1
LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_DIVISOR=16
LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_MAX_PENALTY=64
```

| branch | horizon | status | finished | task margin | assigned/kept | total assigned margin | bucket floor min | planner max | peak RSS | decision |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---|
| bucket4 raw soft `448`, full horizon | `1000` | `ok` | `557` | `+9` vs `548` | `2593/2593` | `+9` | `+93` | `0.831095s` | `1.27GiB` | strong short signal |
| bucket4 raw soft `448`, full horizon | `3000` | `iron_rhythm_floor_failed` | `2212` | `-157` vs `2369` | `4253/4253` | `-123` | `-4` | `0.833174s` | `1.82GiB` | hard reject |
| bucket4 raw soft `448`, end at `1000` | `3000` | `iron_rhythm_total_floor_failed` | `2284` | `-85` vs `2369` | `4321/4321` | `-55` | `+38` | `0.863792s` | `1.77GiB` | reject |

Interpretation:

- bucket `4` raw-cost tail is a real short-horizon signal: the soft score
  improved `@1000` to `557` without reducing assignment turnover;
- the same signal damages medium-horizon lifecycle. Full-horizon soft scoring
  starved the `1000-2000` bucket (`546`, floor miss), while the end-at-`1000`
  variant restored per-bucket floors but still missed cumulative turnover by
  `55` and stayed far below the task floor;
- the first-wave active-set composition has long-lived consequences. Turning
  the soft score off later does not undo the shifted owner/task mix;
- do not promote raw-cost hard gates or full-horizon raw soft scoring;
- next architecture branch should keep the short-horizon raw signal only as an
  input to an owner lifecycle policy: score the first wave, then explicitly
  preserve/refresh owners whose admitted tasks are still making progress, rather
  than relying on candidate ranking alone.

## 2026-04-29 Bucket-4 Raw Owner Route-Slot Trial

Implementation:

- added a default-off bucket4 raw owner cohort in
  `CombinedTrackIronArchitecture`;
- scheduler records `(agent, task)` owners when
  `LORR_IRON_BUCKET4_RAW_OWNER_ROUTE_SLOT_ENABLE=1` and the assigned task is in
  bucket `4` with raw total/remaining cost under the configured owner limits;
- planner reuses the existing post-window final-leg stable route-slot path, but
  filters candidates to the bucket4 raw owner cohort when this mode is enabled;
- useful controls:
  `LORR_IRON_BUCKET4_RAW_OWNER_ROUTE_SLOT_ENABLE`,
  `LORR_IRON_BUCKET4_RAW_OWNER_ROUTE_SLOT_START_TIMESTEP`,
  `LORR_IRON_BUCKET4_RAW_OWNER_ROUTE_SLOT_TTL`,
  `LORR_IRON_BUCKET4_RAW_OWNER_MAX_TOTAL_COST`, and
  `LORR_IRON_BUCKET4_RAW_OWNER_MAX_REMAINING_COST`;
- default behavior is unchanged when env vars are unset.

Validation setup paired the owner cohort with the previously best short-horizon
raw soft score:

```text
LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_ENABLE=1
LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_END_TIMESTEP=1000
LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_MAX_TOTAL_COST=448
LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_MAX_REMAINING_COST=448
LORR_IRON_BUCKET4_RAW_OWNER_ROUTE_SLOT_ENABLE=1
LORR_IRON_BUCKET4_RAW_OWNER_ROUTE_SLOT_START_TIMESTEP=500
LORR_IRON_BUCKET4_RAW_OWNER_ROUTE_SLOT_TTL=1000
LORR_IRON_BUCKET4_RAW_OWNER_MAX_TOTAL_COST=448
LORR_IRON_BUCKET4_RAW_OWNER_MAX_REMAINING_COST=448
```

GPU0 only, 128GiB memory hard gate:

| branch | horizon | status | finished | task margin | assigned/kept | total assigned margin | bucket floor min | planner max | peak RSS | decision |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---|
| raw soft end `1000` + bucket4 raw owner route-slot, budget `32` | `1000` | `ok` | `549` | `+1` vs `548` | `2584/2584` | `0` | `+84` | `0.930365s` | `1.28GiB` | weak short pass |
| raw soft end `1000` + bucket4 raw owner route-slot, budget `32` | `3000` | `iron_rhythm_total_floor_failed` | `2332` | `-37` vs `2369` | `4371/4371` | `-5` | `+23` | `0.878276s` | `1.85GiB` | reject |
| raw soft end `1000` + bucket4 raw owner route-slot, budget `16` | `1000` | `ok` | `547` | `-1` vs `548` | `2588/2588` | `+4` | `+88` | `0.883394s` | `1.28GiB` | reject |

Interpretation:

- owner route-slot improves the medium-horizon line versus raw soft end-`1000`
  alone (`2332` vs `2284`), and it nearly restores cumulative assignment
  rhythm (`-5` total margin);
- however, it still misses the task floor by `37`, and it collapses the strong
  raw soft short signal (`557`) down to `549`;
- reducing route-slot budget to `16` does not fix the short-horizon disruption;
- therefore the current stable route-slot is the wrong lifecycle carrier for
  bucket4 raw owners. It can preserve some turnover, but it does not turn that
  ownership into completions.

Next step:

- keep the bucket4 raw owner cohort default-off as instrumentation;
- do not continue route-slot budget/min-distance sweeps;
- next branch should diagnose owner progress directly:
  - for raw-score-admitted owners, track distance-at-assignment versus distance
    after `500/1000` ticks;
  - split owners into progress/improving/flat/worse cohorts;
  - only then decide whether to refresh ownership, release stale owners, or give
    planner priority to improving owners.

## 2026-04-29 Bucket-4 Raw Owner Progress Diagnostic

Implementation:

- added default-off rolling progress diagnostics for bucket4 raw owners:
  `LORR_IRON_BUCKET4_RAW_OWNER_PROGRESS_DIAGNOSTICS_ENABLE`;
- the diagnostic reuses the bucket4 raw owner cohort but does not change
  decisions;
- each emit compares current owner distance to the previous observed distance
  for the same target. If the owner advances from pickup to the next task
  location, it is counted as `target_changed` rather than as worse progress;
- stdout line:
  `[LORR_IRON_BUCKET4_RAW_OWNER_PROGRESS]`.

Validation setup reused the rejected owner route-slot branch so the diagnostic
observes the same lifecycle:

```text
LORR_IRON_BUCKET4_RAW_OWNER_PROGRESS_DIAGNOSTICS_ENABLE=1
LORR_IRON_BUCKET4_RAW_OWNER_PROGRESS_DIAGNOSTICS_INTERVAL=1000
LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_ENABLE=1
LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_END_TIMESTEP=1000
LORR_IRON_BUCKET4_RAW_OWNER_ROUTE_SLOT_ENABLE=1
LORR_IRON_BUCKET4_RAW_OWNER_ROUTE_SLOT_TTL=1000
LORR_IRON_POST_WINDOW_FINAL_LEG_STABLE_ROUTE_SLOT_BUDGET=32
```

Run result, `iron-example_10000.json @3000`, GPU0, 128GiB memory hard gate:

| status | finished | task margin | assigned/kept | total assigned margin | bucket floor min | planner max | peak RSS | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `iron_rhythm_total_floor_failed` | `2314` | `-55` vs `2369` | `4355/4355` | `-21` | `+34` | `0.914793s` | `1.79GiB` | diagnostic only |

Progress emissions:

| emit timestep | records | completed | still assigned | improving | flat | worse | target changed | age >= 500 | age >= 1000 | interpretation |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `1060` | `552` | `0` | `552` | `5` | `4` | `1` | `542` | `517` | `0` | most owners reached pickup and switched to the next target |
| `2060` | `67` | `0` | `67` | `0` | `29` | `0` | `38` | `18` | `1` | remaining same-target owners are mostly flat, not improving |

Interpretation:

- the bucket4 raw short signal really selects tasks whose first leg can be
  opened quickly: by about `t=1060`, almost all observed owners have changed
  target;
- the lost medium-horizon score is not explained by failing to reach pickup.
  It appears after target switch, when the remaining cohort stops making
  distance progress and cumulative assignment turnover falls short;
- stable route-slot is therefore solving the wrong part of the lifecycle. It
  protects ownership after the first leg, but the protected owners are not
  reliably moving toward completion;
- next branch should not add more route-slot budget. It should act on the
  progress cohort:
  - release or deprioritize flat bucket4 raw owners after a grace window;
  - or refresh them into a new assignment wave while preserving improving
    owners;
  - any release must be conservative and avoid touching already completed or
    target-changing owners.

Rolling-distance correction:

- the first progress diagnostic compared current distance against assignment
  pickup distance, which incorrectly labels target switches as worse progress;
- the diagnostic was corrected to compare against the previous observed
  distance for the same target and count pickup-to-next-leg transitions as
  `target_changed`.

Corrected diagnostic replay, same branch:

| status | finished | task margin | assigned/kept | total assigned margin | bucket floor min | planner max | peak RSS | decision |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `iron_rhythm_total_floor_failed` | `2314` | `-55` vs `2369` | `4355/4355` | `-21` | `+34` | `0.914793s` | `1.79GiB` | diagnostic only |

Corrected progress emissions:

| emit timestep | records | completed | still assigned | improving | flat | worse | target changed | age >= 500 | age >= 1000 | interpretation |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `1060` | `552` | `0` | `552` | `5` | `4` | `1` | `542` | `517` | `0` | first-leg opening is strong; most owners already switched target |
| `2060` | `67` | `0` | `67` | `0` | `29` | `0` | `38` | `18` | `1` | remaining same-target owners are flat rather than improving |

Updated interpretation:

- bucket4 raw scoring is good at choosing tasks whose pickup can be opened
  quickly;
- the failure happens after target switch, where the remaining owners do not
  make enough rolling distance progress;
- existing safe release code only releases unopened assignments. The problematic
  cohort is already opened/final-leg, so reusing unopened release would not
  address it, and unsafe final-leg release should not be enabled without a new
  consistency guard;
- next implementation should be a safe refresh primitive, not a raw release:
  mark flat opened owners as low priority for route-slot/planner protection,
  while allowing normal scheduler turnover to refill free agents when the task
  manager naturally frees them.
