# Official Repository Gap Analysis 2026-04-19

See also the condensed retrospective and replan note:
`docs/optimization_retro_and_replan_20260424.md`.

This note tracks the gap against the official repository score report supplied
on 2026-04-19. Scores are ratios to the all-submission best for each hidden
instance; the official repository is a public baseline, not the best value.

## Best-Value Replan 2026-04-23

The optimization target has been updated: future work should be prioritized by
gap to the hidden best score (`1.0`), not by gap to the public official
repository.

Hidden-score snapshot from the official evaluation of commit
`3f1ea4cf17e2c8b97c30eb7a0a2e5646746c10ff`:

| Instance | Score | Gap to `1.0` |
|---|---:|---:|
| maze-A | 0.327 | 0.673 |
| iron | 0.440 | 0.560 |
| maze-B | 0.619 | 0.381 |
| fulfill-B | 0.674 | 0.326 |
| room-B | 0.696 | 0.304 |
| bos | 0.766 | 0.234 |
| fulfill-C | 0.781 | 0.219 |
| room-A | 0.793 | 0.207 |
| orz | 0.830 | 0.170 |
| rand-A | 0.879 | 0.121 |
| fulfill-A | 0.917 | 0.083 |
| Total | 7.722 | 3.278 |

Re-ranked optimization order against hidden best values:

1. `maze` family (`maze-A` then `maze-B`)
   - combined gap is still the largest visible family deficit
   - do not revisit a single global maze default; continue toward
     topology-aware split routing for narrow-corridor vs less brittle maze
     layouts
2. `iron`
   - single-instance gap is the second largest and is large enough to erase a
     full round of gains elsewhere
   - the hidden regression on commit `3f1ea4c` is strong enough that the local
     `max_timestep=100` proxy should not remain the default
3. `fulfill` family, with emphasis on `fulfill-B`
   - `fulfill-B` is ahead of the public baseline but still far from the hidden
     best score
   - continue first-episode warehouse planner work, but keep it scoped to the
     experimental path and checkpoint-gated
4. `room` family
   - both room splits are ahead of the public baseline, yet still materially
     below the hidden best
   - continue room work only through topology-aware routing, not through simple
     team-size or reveal-rate guards
5. `bos`
   - not catastrophic, but still large enough to justify a dedicated
     planner/executor/scheduler ablation once `maze` and `iron` are stabilized

Current execution plan:

1. Contain `iron` hidden regression first by restoring a conservative huge
   bounded-planner default.
2. Continue warehouse first-episode structural work on the experimental path,
   but do not let warehouse optimization block the `maze` and `iron` recovery
   lines.
3. Preserve current gains on `rand`, `room`, and `fulfill-C` while the larger
   hidden-gap families are being reworked.

Immediate action taken on 2026-04-23:

- Restore the `iron_harvest` huge bounded-planner default window from `100`
  back to the conservative `500` inside `select_huge_instance_phase_policy()`.
- Local source-default iron checkpoint on
  `example_problems/iron_harvest.domain/iron-example_10000.json @2000`:
  `813` tasks, output root
  `local/benchmarks/iron_hidden_regression_containment_20260423/source_default_2000`.
- Treat this only as containment validation. The hidden official regression was
  much larger than this public example can explain, so the next iron step is to
  add a stronger regression gate before attempting another aggressive bounded
  default.

## Baseline Comparison

| Instance | a7df Tasks | Official Tasks | Task Delta | a7df Score | Official Score | Score Delta |
|---|---:|---:|---:|---:|---:|---:|
| bos | 6516 | 6535 | -19 | 0.876 | 0.878 | -0.002 |
| fulfill-A | 10478 | 11060 | -582 | 0.880 | 0.929 | -0.049 |
| fulfill-B | 20030 | 18871 | +1159 | 0.698 | 0.658 | +0.040 |
| fulfill-C | 5376 | 5584 | -208 | 0.741 | 0.770 | -0.029 |
| iron | 15344 | 15490 | -146 | 0.713 | 0.720 | -0.007 |
| maze-A | 64 | 83 | -19 | 0.388 | 0.503 | -0.115 |
| maze-B | 66 | 143 | -77 | 0.292 | 0.633 | -0.341 |
| orz | 2992 | 2947 | +45 | 0.845 | 0.833 | +0.012 |
| rand-A | 5562 | 5609 | -47 | 0.795 | 0.802 | -0.007 |
| room-A | 253 | 287 | -34 | 0.625 | 0.709 | -0.084 |
| room-B | 473 | 358 | +115 | 0.750 | 0.567 | +0.183 |
| Total | 67154 | 66967 | +187 | 7.603 | 8.002 | -0.399 |

## Interpretation

- Total task count is misleading here: a7df completed 187 more tasks than the
  official repository but scored 0.399 lower because the largest score losses
  are on low-task hidden instances.
- Preserve existing advantages: fulfill-B, room-B, and orz are already ahead of
  the official repository baseline.
- Highest score recovery target: maze-B, then maze-A. Together they account for
  0.456 score of the visible official gap.
- Second target: room-A. The room-B gain shows that the room scheduler is useful
  but uneven across hidden room layouts.
- Warehouse must remain guarded by checkpoint validation. fulfill-B is ahead,
  while fulfill-A and fulfill-C are behind; a warehouse-wide scheduler default
  risks hurting the wrong split.
- Iron and rand-A are near the official repository baseline. Recent default
  lanes should be treated as low-risk reinforcement, not the main gap closer.

## Current Optimization Order

1. Maze-A/B: inspect default planner/executor behavior and prefer changes that
   improve narrow-corridor throughput without changing other profiles.
2. Room-A: separate room-A regression from room-B gain and add a shape-specific
   guard if needed.
3. fulfill-A/C: continue checkpoint-gated warehouse experiments, avoiding global
   default enablement until 5000-tick behavior is stable.
4. Preserve iron/rand/orz/room-B gains with clean-default checks before every
   default-lane commit.

## Maze Local Probe 2026-04-19

Current source rebuild clean-default is 94 tasks at the public maze 1000-tick
checkpoint, so the a7df hidden score gap should not be treated as the current
branch state without a fresh official run.

Test command pattern:
`CUDA_VISIBLE_DEVICES=0 LORR_BENCH_WALL_TIMEOUT_SEC=300 ./scripts/run_benchmark_case.sh ...`

| Candidate | Tick 250 | Tick 500 | Tick 750 | Tick 1000 | Delta @1000 |
|---|---:|---:|---:|---:|---:|
| `source_rebuilt_clean` | 15 | 47 | 73 | 94 | +0 |
| `scheduler_on` | 20 | 49 | 71 | 88 | -6 |
| `planner_wrapper` | 10 | 27 | 54 | 75 | -19 |
| `flowcap720` | 13 | 46 | 65 | 92 | -2 |
| `sorted_near` | 15 | 45 | 75 | 98 | +4 |
| `sorted_far` | 12 | 44 | 68 | 92 | -2 |
| `sorted_near_no_tie` | 13 | 40 | 73 | 93 | -1 |
| `minpibt50` | 16 | 49 | 72 | 95 | +1 |
| `minpibt50_until500` | 14 | 45 | 71 | 98 | +4 |
| `minpibt50_until250` | 14 | 48 | 77 | 97 | +3 |
| `sorted_default_clean` | 14 | 40 | 70 | 96 | +2 |

Longer checkpoint validation on 2026-04-19 reversed the 1000-tick conclusion.
Using the same rebuilt source as control, `baseline_off` reached `196/412`
completed tasks at ticks `2000/5000`, while the default-enabled maze sorted
lane reached only `164/338` (`-32/-74`, `-16.3%/-18.0%`). This is not a small
late fade; it is a strong long-horizon regression.

Decision: keep the maze sorted-default-scheduler lane as an opt-in experiment
behind `LORR_MAZE_SORTED_DEFAULT_SCHEDULER_ENABLE=1`, but do not enable it by
default. The 1000-tick gain was real, yet it did not survive 2000/5000
checkpoint validation. Do not default-enable the full combined scheduler, full
planner wrapper, flow cap, far-first order, or reduced PIBT reservation.

Next action: shift focus to room-A/room-B split protection and only revisit maze
with candidates that stay non-negative through 5000 ticks.

## Maze Component + Topology Probe 2026-04-23

Re-opened the maze line under the best-value plan, but with component ablation
first and no new global sorted-lane experiments.

Public `maze-example_40` component ablation:

| Variant | Tasks @1000 | Delta vs current | Tasks @5000 | Delta vs current |
|---|---:|---:|---:|---:|
| `current` | 98 | +0 | 320 | +0 |
| `executor restore off` | 74 | -24 | not run | n/a |
| `executor-only` | 78 | -20 | not run | n/a |
| `planner-only` | 94 | -4 | not run | n/a |
| `scheduler-only` | 98 | +0 | 329 | +9 |

Interpretation:

- The current public maze result is still anchored by official executor restore.
  Disabling restore or replacing it with the combined executor is a clear
  regression.
- The combined planner remains negative on the public maze and should not become
  a default lane.
- The combined scheduler is neutral at `1000` and positive at `5000` when kept
  isolated from planner/executor changes.

This is different from the rejected `maze sorted default scheduler` lane. The
sorted lane had already failed `2000/5000` checkpoint validation and remains
opt-in only. The new evidence instead supports a topology-routed scheduler
default for a subset of maze-like maps.

To support split routing, `SceneClassification` now records structural map
features directly from `env.map`:

- traversable cell count
- dead-end / corridor / straight-corridor / turn-corridor / junction counts
- corresponding permille ratios
- coarse tags:
  - `narrow_corridor_topology`
  - `junction_dense_topology`

Public `maze-example_40` itself classifies as junction-dense rather than narrow
corridor (`corridor_ratio ~= 159/1000`, `turn_corridor_ratio ~= 118/1000`,
`junction_ratio ~= 835/1000`). A synthetic corridor proxy stays off the same
tag.

Follow-up after adding scene/topology classification:

| Variant | Tasks @5000 | Delta vs old `current` |
|---|---:|---:|
| `current` with cached scene classification | 426 | +106 |
| topology-routed maze scheduler default | 266 | -54 |

Interpretation:

- The expensive part was not the topology features themselves but recomputing
  them repeatedly. Caching `SceneClassification` by environment restored and
  materially improved the maze public baseline.
- Even after cache, routing maze through default combined scheduler is still a
  strong regression. The positive `scheduler-only` isolated signal does not
  survive source-default wiring.

Decision for this round:

- keep official executor restore as the maze baseline
- keep combined planner off by default for maze
- keep the topology classifier and the new scene-classification cache in
  `SceneClassification`, but do not default enable maze scheduler yet
- do not enable any special lane for narrow-corridor maze until a separate
  proxy reproduces a hidden `maze-A` style gain

Source-default rebuild invalidated the first router default attempt:

| Variant | Tasks @5000 | Delta vs `current` |
|---|---:|---:|
| `scheduler-only` with explicit track allowlist | 329 | +9 |
| topology-routed `source-default` rebuild | 286 | -34 |

That means the isolated scheduler signal is real, but wiring it through the
default component gate is not behavior-equivalent. Some other global combined
track path is getting activated under source-default. Keep the topology
classification refactor, but leave maze default behavior unchanged until the
router can select scheduler behavior without changing unrelated global gates.

## Scene Classification Cache Probe 2026-04-23

`classify_scene()` had become too expensive after topology feature extraction
was added, because the same scene classification was being rebuilt repeatedly
from `env.map`. The fix was to cache `SceneClassification` by
`SharedEnvironment*`, keyed by stable structural fields (`map_name`,
`num_agents`, `rows`, `cols`, `map.size()`).

This cache is worth keeping regardless of later maze/router decisions: it turns
scene classification back into effectively O(1) after the first call instead of
rescanning the whole map graph on every component gate check.

Follow-up implementation refinement:

- topology extraction is now lazy-scoped to `maze`, `room`, and explicit
  topology-proxy families instead of all scenes

Source-default spot checks after cache + lazy topology scope:

| Case | Tasks @5000 | Notes |
|---|---:|---|
| `bos-example_600` | 2171 | in line with the weak-item clean-default recovery level |
| `room-example_150` | 384 | close to prior room public source-default range |
| `maze-example_40` | 297 | inconsistent with an earlier cached probe that reached `426`; needs repeat |

Interpretation:

- The cache itself is safe infrastructure and should stay.
- `bos` does not show regression after lazy topology scope, which is important
  because city maps do not consume topology features yet.
- `room` stays in the same rough public range and does not show an obvious new
  regression from the cache work.
- `maze` is still too noisy to treat a single cached run as a stable new
  baseline. Keep the cache, but do not claim a confirmed maze recovery without
  repeated source-default checkpoints.

Repeated host validation on the same public maze case (`5000` ticks, 3 repeats)
landed at:

| Repeat | Tasks |
|---|---:|
| `r01` | 391 |
| `r02` | 302 |
| `r03` | 397 |
| mean ± std | `363.3 +- 43.4` |
| range | `302..397` |

Repeat root:

- `local/benchmarks/maze_source_default_repeats_20260423`

Interpretation:

- The earlier `426` and `297` single-run results were both within the broader
  noise story: the maze public source-default line has large host variance even
  without any new maze-specific default lane.
- That makes `maze` a poor target for one-off local decisions right now.
- Keep the scene-classification cache because it is sound infrastructure, but do
  not use single-run public maze gains as evidence for a new maze default.
- The next maze step, if revisited, should be repeat-based and topology-split
  specific; otherwise effort should shift to a more stable weak item such as
  `bos`.

## Bos Component Probe 2026-04-23

After the maze line was downgraded to repeat-only investigation, the next
stable weak item was `bos`. A quick component ablation on the public
`bos-example_600` isolated the direction cleanly.

`@1000`:

| Variant | Tasks | Delta vs current |
|---|---:|---:|
| `current` | 262 | +0 |
| `planner-only` | 255 | -7 |
| `scheduler-only` fast screen | 417 | +155 |
| `scheduler-only` solo rerun | 411 | +149 |

`@5000`:

| Variant | Tasks | Delta vs current |
|---|---:|---:|
| `current` | 2171 | +0 |
| `scheduler-only` solo | 2259 | +88 |
| source-default after enabling city scheduler default | 2263 | +92 |

Interpretation:

- `bos` is not waiting on a planner rewrite. The planner-only lane is slightly
  negative even at `@1000`.
- The positive signal is concentrated in the combined scheduler, and it remains
  positive after a solo rerun and a full source-default validation.
- Unlike the rejected maze default experiment, the source-default city
  scheduler route is behavior-equivalent to the isolated scheduler lane on the
  public bos case.

Decision:

- enable the combined scheduler by default for `SceneProfile::City`
- keep planner/executor defaults unchanged for city
- treat this as the current best follow-up line after the scene-cache
  infrastructure work

Benchmark roots:

- `local/benchmarks/bos_component_ablation_20260423`
- `local/benchmarks/bos_default_city_scheduler_20260423/source_default_5000`

## Bos CUDA Target Costs Probe 2026-04-23

Once the city scheduler default was in place, the next question was whether the
large-city special case that disables scheduler CUDA target costs was still
helping. A coarse parallel screen pointed positive, then the candidate was
rerun on the public `bos-example_600` in solo mode.

`@1000`:

| Variant | Tasks | Delta vs current source-default |
|---|---:|---:|
| current source-default | 406 | +0 |
| `LORR_SCHEDULER_CUDA_TARGET_COSTS_ENABLE=1` | 418 | +12 |
| source-default after removing city default-disable | 419 | +13 |

`@5000`:

| Variant | Tasks | Delta vs current source-default |
|---|---:|---:|
| current source-default | 2263 | +0 |
| `LORR_SCHEDULER_CUDA_TARGET_COSTS_ENABLE=1` | 2533 | +270 |
| source-default after removing city default-disable | 2527 | +264 |

Interpretation:

- The old large-city CPU-cost fallback is no longer the better default on the
  public Boston case.
- The gain is not just short-window noise: the `@5000` run stays positive with
  no entry timeouts and slightly lower planner mean time.
- This is a scheduler-path improvement layered on top of the earlier city
  scheduler default, not a planner-side interaction.
- The source-default post-patch `@1000` rerun lands on the same improved branch
  as the env-forced probe, so the code change is behaving as intended.
- The source-default post-patch `@5000` rerun stays on the same branch as the
  env-forced probe (`2527` vs `2533`), so the default code path preserves the
  long-horizon gain as well.

Decision:

- remove the `SceneProfile::City` default-disable in
  `scheduler_cuda_target_costs_enabled()`
- keep the environment override so the old behavior can still be forced for
  regression checks

Benchmark roots:

- `local/benchmarks/bos_city_feature_probe_20260423/default_solo_1000`
- `local/benchmarks/bos_city_feature_probe_20260423/cuda_costs_solo_1000`
- `local/benchmarks/bos_city_feature_probe_20260423/source_default_postpatch_1000`
- `local/benchmarks/bos_city_feature_probe_20260423/cuda_costs_solo_5000`
- `local/benchmarks/bos_city_feature_probe_20260423/source_default_postpatch_5000`

## Bos City Directional Guidance Generation Probe 2026-04-24

The next city-side structural idea was to move one layer up from scheduler
flags and generate a lightweight directional highway directly in the guidance
graph for city-like maps without a prebuilt asset. The prototype added
alternating one-way preferences on long horizontal and vertical street runs,
then let the existing planner/scheduler consumers reuse those transition
penalties unchanged.

Validation roots:

- `local/benchmarks/bos_city_directional_guidance_20260424`

Results on `bos-example_600`:

| Variant | `@1000` | `@5000` |
|---|---:|---:|
| retained city default (`LORR_CITY_DIRECTIONAL_GUIDANCE_ENABLE=0`) | 419 | 2525 |
| directional guidance generation on | 420 | 2523 |
| delta | `+1` | `-2` |

Interpretation:

- The guidance-generation layer is the right structural place to probe next on
  city maps, but this specific lane-generator is too weak and too noisy to
  keep.
- The prototype did not collapse throughput, which is useful, but it also did
  not produce a stable long-horizon gain; the `@5000` run regressed slightly
  while planner time and timeout shape stayed essentially unchanged.
- So the city gap should still be treated as a guidance/traffic problem, just
  not with this simple alternating street-direction heuristic.

Decision:

- Revert the directional-guidance generation probe from code.
- Keep the retained city defaults unchanged: scheduler default on plus CUDA
  target costs.
- If city work resumes, the next probe should use richer traffic structure than
  row/column alternation, for example congestion-seeded highways or goal-flow
  derived directional lanes.

## Room Proxy Probe 2026-04-21

Team-size split and low-pressure split were both tested on the public room map
before adding any new guard:

| Proxy | Scheduler Off | Scheduler On | Delta |
|---|---:|---:|---:|
| `room150` | 385 | 412 | +27 |
| `room250_proxy` | 490 | 523 | +33 |
| `room150_lowreveal_0.5` | 186 | 214 | +28 |

Interpretation:

- The current room scheduler remains positive on the public room map at both
  `150` and `250` agents.
- Reducing `numTasksReveal` from `1.5` to `0.5` also stayed positive, so the
  hidden room-A regression is not reproduced by a simple low-task-pressure
  proxy either.
- Do not add a team-size gate or low-reveal gate for room based on this local
  evidence. That would throw away verified public gains without a defensible
  match to the hidden split.

Current room conclusion: keep the room scheduler default as-is for now. The
next room investigation, if needed, should target a different hidden-split
hypothesis such as map topology or delay severity rather than team size alone.

## Rand Candidate Probe 2026-04-22

The current random default lane already carries the region-limited candidate
extraction path by profile default. A follow-up 5000-tick probe tested the
strongest 1000-tick extra candidate from 2026-04-18/19:

| Variant | Tasks @5000 | Delta |
|---|---:|---:|
| `rand_current_default` | 3631 | +0 |
| `rand_balanced_m2_cap768` | 3622 | -9 |

Tested environment for the rejected variant:

- `LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_ENABLE=1`
- `LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_TASK_MULTIPLIER=2`
- `LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_MAX_TASKS=768`

Conclusion: keep the current random default lane unchanged. The balanced
candidate extraction looked slightly stronger at 1000 ticks, but it did not
survive the 5000-tick validation.

## Room Assignment Congestion Probe 2026-04-22

Tested whether the existing assignment-congestion scoring should become a room
default instead of staying behind the warehouse/random default lane.

| Variant | Tasks @5000 | Baseline | Delta |
|---|---:|---:|---:|
| `room150 assignment_congestion_d16` | 416 | 412 | +4 |
| `room250 assignment_congestion_d16` | 502 | 523 | -21 |
| `room250 assignment_congestion_d32` | 477 | 523 | -46 |

Interpretation:

- The direction looked mildly positive on `room150`, but it failed on the
  higher-pressure `room250` proxy.
- Weakening the penalty by raising
  `LORR_SCHEDULER_ASSIGNMENT_CONGESTION_PENALTY_DIVISOR` from `16` to `32`
  made `room250` even worse rather than rescuing the long-horizon result.
- Do not default-enable assignment congestion scoring for room, and do not
  spend more time on divisor-only retuning for this hypothesis.

Current room conclusion: the hidden room gap still does not look like a simple
team-size / reveal-rate / assignment-congestion split. If room is revisited,
the next hypothesis should move to topology or delay severity instead.

## Warehouse Scheduler Window Probe 2026-04-22

The warehouse scheduler already supports a staged rollback through
`LORR_WAREHOUSE_EXPERIMENTAL_SCHEDULER_END_TIMESTEP`, so the next question was
whether the short-window gain at `2000` ticks survives a `5000`-tick run.

Known short-window evidence:

| Variant @2000 | Tasks | Delta vs default |
|---|---:|---:|
| `warehouse default scheduler` | 969 | +0 |
| `warehouse experimental scheduler until t<1000` | 978 | +9 |

Long-horizon validation:

| Variant @5000 | Tasks | Reference | Delta |
|---|---:|---:|---:|
| `current default scheduler` | 2816 | current clean default | +0 |
| `warehouse experimental scheduler all run` | 1753 | prior probe | -1063 |
| `warehouse experimental scheduler until t<1000` | 1753 | new probe | -1063 |

Interpretation:

- The `t<1000` rollback does not recover the long-horizon regression.
- On the public fulfill instance it converged to the same `1753` throughput as
  the previously rejected always-on scheduler probe.
- Do not default-enable the warehouse experimental scheduler, even with an
  early rollback window.

Current warehouse conclusion: the scheduler lane is not the safe path for
closing `fulfill-B/C`. If warehouse is revisited, the next probe should move to
planner-side bounded-window behavior or another non-scheduler lever.

## Current Clean-Default Refresh 2026-04-22

Before spending more time on old opt-in probes, the current workspace was
re-checked in `clean_default` mode to see what the real baseline has become.

| Case | Tasks @5000 | Prior local reference | Delta |
|---|---:|---:|---:|
| `iron clean_default current` | 1705 | 1697 | +8 |
| `fulfill clean_default current` | 7875 | 7743 | +132 |

Interpretation:

- The current workspace already outperforms the earlier clean-default public
  checkpoints that were being used as reference.
- `iron` is no longer the urgent optimization target; the default path is
  already ahead of the `1638` opt-in profile benchmark and also ahead of the
  previous `1697` clean-default probe.
- `fulfill` is also on a much stronger public baseline than the old `2816`
  and `7743` references, so future warehouse work should be evaluated against
  this `7875` clean-default baseline instead of older scheduler-only probes.

Current implication: re-anchor future tuning on the current clean-default
benchmarks first. Do not treat older explicit opt-in benchmark roots as the
ground truth for current code.

## Weak-Item Clean-Default Probe 2026-04-22

To avoid mixing old opt-in environments with the current code path, the weak
public proxies were re-run in `clean_default` mode only:

| Case | Current clean-default @5000 | Prior reference | Delta |
|---|---:|---:|---:|
| `bos` | 2171 | 2165 | +6 |
| `maze` | 340 | 243 | +97 |
| `rand` | 3613 | 3352 | +261 |
| `room150` | 390 | 403 | -13 |
| `room250_proxy` | 444 | 523 | -79 |

Interpretation:

- `bos`, `maze`, and `rand` all moved upward under the current clean-default
  baseline, with `maze` and `rand` showing clear gains.
- `room` is the only weak-item family that did not improve with the current
  clean-default refresh, and the higher-pressure `room250_proxy` regressed more
  sharply than `room150`.
- That makes room the best next optimization target among the public weak-item
  proxies.

Benchmark note:

- The suite-level `--assert-clean-default` check flagged `guidedRelax*`
  counters on `room150` and `room250`, but the runs themselves completed
  successfully and the child env remained scrubbed. Treat this as an assertion
  policy mismatch, not as a failed benchmark run.

## Room Component Probe 2026-04-22

The current `room` clean-default path only enabled the combined scheduler by
default, so the next probe isolated planner/executor impact before making any
code change.

`room250_proxy @2000` component screen:

| Candidate | Tasks | Delta vs baseline |
|---|---:|---:|
| baseline | 285 | 0 |
| planner only | 293 | +8 |
| executor only | 316 | +31 |
| planner + executor | 285 | 0 |

Interpretation:

- The room gap is not scheduler-only; enabling the combined executor produces a
  materially larger gain than enabling the planner.
- The planner+executor combination fully gives back the gain, so room should
  not default to both components at once.

Long-horizon validation for the executor-only candidate:

| Case | Current clean-default | Executor-only candidate | Delta |
|---|---:|---:|---:|
| `room150 @5000` | 390 | 400 | +10 |
| `room250_proxy @5000` | 444 | 524 | +80 |

Decision:

- Enable the combined executor by default for `room`.
- Keep the room planner on the official path by default; the current evidence
  says the executor gain is real but the planner+executor interaction is not
  safe.

Post-change verification:

- After wiring the default profile, `clean_default room250_proxy @2000`
  reached `328` tasks, up from the pre-change clean-default `285` at the same
  horizon.

## Room Planner Frontier Probe 2026-04-22

After the executor default was in place, the next question was whether room
could safely recover the earlier planner gain without reintroducing the full
planner+executor regression. The narrow candidate was:

- combined planner enabled
- planner frontier scoring enabled
- external facade still disabled

`room250_proxy` validation:

| Case | Current path | Narrow planner candidate | Delta |
|---|---:|---:|---:|
| `@2000` | 258 | 294 | +36 |
| `@5000` | 488 | 529 | +41 |

`room150` validation:

| Case | Current path | Narrow planner candidate | Delta |
|---|---:|---:|---:|
| `@5000` | 351 | 395 | +44 |

External facade was also checked on `room250_proxy @2000` and reached `330`,
but it never committed a successful facade episode:

- `externalFacadeEpisodeCount = 200`
- `externalFacadeFallbackCount = 200`
- `externalFacadeSuccesses = 0`
- fallback mode stayed at `blocked_forward_ratio`

So the extra gain came from paying facade overhead and then falling back, not
from a stable planner improvement. That path is not a safe default candidate.

Decision:

- The narrow planner-frontier candidate is still worth keeping as an opt-in
  room probe.
- Keep `LORR_EXTERNAL_PLANNER_ENABLE` default-off for room.

Default-profile verification:

- After wiring the room default profile to include the combined planner and
  room frontier scoring, `clean_default room250_proxy @2000` reached `301`
  tasks.
- That is still above the original pre-room-change `285`, but it is below the
  current executor-only room default at `328` (`-27`).

Final decision:

- Do not default-enable the room combined planner or room frontier scoring.
- Keep the current room default at scheduler + executor only.
- The planner-frontier lane is not discarded, but it is not clean-default safe
  enough to replace the executor-only room path.

## Room Topology/Delay Proxy Probe 2026-04-22

To move beyond the earlier team-size and reveal-rate proxies, add a reusable
proxy generator:

- `scripts/generate_room_proxy_variants.py`

It builds a tighter-door `room` map variant by closing alternating separator
doorways while preserving all agent starts and task endpoints, then emits both
`teamSize=150` and `teamSize=250` variants for:

- `base`
- `highdelay`
- `narrowdoor`
- `narrowdoor_highdelay`

Current clean-default probe at `@2000`:

| Case | Tasks |
|---|---:|
| `room150_base` | 290 |
| `room150_highdelay` | 167 |
| `room150_narrowdoor` | 267 |
| `room150_narrowdoor_highdelay` | 140 |

Executor-off comparison (standard mode, `LORR_COMBINED_EXECUTOR_ENABLE=0`):

| Case | Current path | Executor-off | Delta |
|---|---:|---:|---:|
| `room150_base` | 290 | 277 | +13 |
| `room150_highdelay` | 167 | 158 | +9 |
| `room150_narrowdoor` | 267 | 263 | +4 |
| `room150_narrowdoor_highdelay` | 140 | 143 | -3 |

Interpretation:

- Delay alone does not flip the executor gain negative.
- Narrower bottlenecks alone also stay slightly positive.
- The combined `narrowdoor + highdelay` proxy is the first room proxy where
  the executor default turns slightly negative.

Guard attempt:

- A conservative room executor default guard was tested using a static severe
  bottleneck heuristic plus higher delay thresholds.
- Clean-default revalidation on the full proxy suite did not show a stable
  improvement; the target case dropped to `130` in the validation run.

Decision:

- Do not default-enable a room topology/delay executor guard.
- Keep the proxy generator for future hidden-gap work.
- Use these topology/delay variants as the new room benchmark harness, but
  keep the current room default unchanged at scheduler + executor.

## Room Executor Staged-Action Cap Probe 2026-04-22

After the topology/delay proxy harness was in place, the next executor-side
candidate was to cap staged non-wait actions at `1` through
`LORR_HUGE_STAGED_ACTION_CAP=1`. The hypothesis was that a shorter staged queue
could help delayed narrow-door rooms without turning the executor fully off.

`room250` standard-mode validation at `@2000`:

| Case | Current path | `staged_cap=1` | Delta |
|---|---:|---:|---:|
| `room250_base` | 313 | 299 | -14 |
| `room250_highdelay` | 181 | 183 | +2 |
| `room250_narrowdoor` | 280 | 250 | -30 |
| `room250_narrowdoor_highdelay` | 140 | 139 | -1 |

Interpretation:

- The candidate does not generalize from the earlier `room150` probe.
- It mildly helped the pure high-delay proxy, but it regressed the base room
  and failed badly on the narrow-door proxy.
- Even on the target `narrowdoor + highdelay` quadrant it did not improve at
  `teamSize=250`.

Decision:

- Reject `LORR_HUGE_STAGED_ACTION_CAP=1` as a room default candidate.
- Do not spend more time on staged-action-cap tuning for room unless a future
  hidden-gap hypothesis points to a much narrower topology-specific gate.

## Room High-Delay Large-Team Planner Gate Probe 2026-04-23

Room planner defaultization had already failed as a global rule, but the new
topology/delay harness suggested a narrower split worth rechecking:

- `room250_highdelay` had old current-standard `@2000 = 181`
- `room250_narrowdoor_highdelay` had old current-standard `@2000 = 140`
- `room250_narrowdoor` had old current-standard `@2000 = 280`

New planner probes on the same harness showed:

| Variant | Tasks | Delta vs prior current-standard reference |
|---|---:|---:|
| `room250_highdelay + planner` | 190 | +9 |
| `room250_narrowdoor + planner` | 249 | -31 |
| `room250_narrowdoor_highdelay + planner` | 148 | +8 |
| `room150_highdelay + planner` | 158 | -9 |

Interpretation:

- The positive signal is not “narrow door” by itself; narrow-door without the
  stronger delay setting stayed negative.
- The positive signal is also not “high delay” by itself for all room sizes;
  the smaller-team `room150_highdelay` regressed.
- The stable split is therefore closer to `large team + severe delay`, not a
  pure topology split and not a pure planner default.

Validation:

| Variant | Tasks | Delta vs prior current-standard reference |
|---|---:|---:|
| source-default `room250_highdelay @2000` | 188 | +7 |
| source-default `room250_narrowdoor_highdelay @2000` | 153 | +13 |
- source-default `room250_highdelay @5000` | 301 | n/a |
- same-code `room250_highdelay @5000` with planner forced off | 305 | n/a |

Decision:

- Reject the room planner default gate even for the `large team + severe delay`
  subset.
- The `@2000` gain does not survive the `@5000` checkpoint on
  `room250_highdelay` (`301` vs `305` with planner forced off).
- Revert the code change and keep room default at `scheduler + executor` only.

## Iron Bounded-Window Probe 2026-04-22

The current `iron` clean-default path spends the first bounded-planner window
on the huge-instance lane and then falls back to the default planner. Current
diagnostics showed:

- `hugeBoundedPlannerWindowExpired = 449`
- `hugeBoundedPlannerWindowDefaultFallbacks = 449`
- `hugeBoundedPlannerQualityRejected = 0`

So the active lever was the window length, not the quality gate. A targeted
checkpoint probe compared the current default (`max_timestep=500`) against
earlier and later fallbacks:

`iron @2000`:

| Variant | Tasks | Delta |
|---|---:|---:|
| current (`max_timestep=500`) | 779 | +0 |
| `max_timestep=700` | 750 | -29 |
| `max_timestep=300` | 805 | +26 |
| `max_timestep=200` | 822 | +43 |
| `max_timestep=150` | 820 | +41 |
| `max_timestep=100` | 822 | +43 |

`iron @5000`:

| Variant | Tasks | Delta |
|---|---:|---:|
| current (`max_timestep=500`) | 1702 | +0 |
| `max_timestep=300` | 1711 | +9 |
| `max_timestep=200` | 1723 | +21 |
| `max_timestep=100` | 1725 | +23 |

Interpretation:

- Extending the bounded-planner window hurts both mid-horizon and long-horizon
  throughput.
- Shortening the window helps, and the best local result so far is `100`.
- The current iron default appears to switch back to the default planner too
  late rather than too early.

Decision:

- Change the iron-harvest default bounded-planner cutoff from `500` to `100`.
- Keep quality-fallback thresholds unchanged for now; they were inactive in the
  current diagnostics and are not the bottleneck on this line.

## Warehouse Huge-Proxy Planner Probe 2026-04-22

The public warehouse example cannot exercise the huge-instance planner path:

- public `fulfill-example_2500`: `teamSize = 2500`
- public map size: `140 x 500 = 70000` cells
- huge planner gate: `num_agents >= 5000 && map.size() >= 1000000`

To stop probing warehouse planner behavior on the wrong regime, a dedicated
proxy generator was added:

- script: `scripts/generate_warehouse_huge_proxy.py`
- first proxy: tiled `4 x 4` warehouse map
- proxy size: `1120000` cells, `teamSize = 5000`, `taskCount = 90000`

This proxy preserves warehouse naming so the existing warehouse profile and
huge-instance planner gates both engage when the combined planner is allowlisted.

Validation setup:

- baseline: official planner path
- warehouse planner probe:
  - `LORR_COMBINED_TRACK_ENABLE=1`
  - `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=warehouse_planner`
  - `LORR_WAREHOUSE_EXPERIMENTAL_PLANNER_ENABLE=1`
- bounded-window variants additionally set
  `LORR_HUGE_BOUNDED_PLANNER_MAX_TIMESTEP=<N>` and
  `LORR_HUGE_BOUNDED_WINDOW_FALLBACK_TO_DEFAULT=1`

`warehouse huge proxy @1000`:

| Variant | Tasks | Delta vs baseline | Planner time (s) | Huge invocations | Window fallbacks |
|---|---:|---:|---:|---:|---:|
| baseline official path | 3491 | +0 | 91.061 | 0 | 0 |
| combined planner all run | 52 | -3439 | 4.587 | 101 | 0 |
| combined planner `window100` | 3217 | -274 | 80.588 | 12 | 88 |
| combined planner `window20` | 3447 | -44 | 87.583 | 4 | 96 |
| combined planner `window10` | 3458 | -33 | 88.500 | 3 | 97 |
| combined planner `window5` | 3477 | -14 | 89.304 | 2 | 98 |
| combined planner `window1` | 3482 | -9 | 89.394 | 2 | 98 |
| `window1 + active_cap=128 + horizon=2` | 3469 | -22 | 89.251 | 2 | 98 |
| `window1 + handoff staged slack unlimited` | 3493 | +2 | 89.097 | 2 | 98 |

Interpretation:

- The huge planner is now genuinely exercised on this proxy; the harness is
  valid for warehouse huge-instance work.
- Full-run warehouse planner is unusable: it cuts planner time sharply, but the
  throughput collapse is extreme (`3491 -> 52`).
- Very short bounded windows recover most of the loss, but none of the tested
  windows (`100`, `20`, `10`, `5`, `1`) beat the official baseline yet.
- The gap keeps shrinking as the window approaches zero (`-274 -> -44 -> -33 ->
  -14 -> -9`), which suggests the remaining regression is concentrated in the
  first one or two bounded-planner episodes.
- A lighter first-episode bounded policy also did not help: reducing
  `active_cap` and `horizon` to `128/2` at `window1` still regressed to `3469`.
- The remaining loss was not coming from task-frontier gate, continuation, or
  generic local-yield toggles. The useful lever was instead the optimistic
  task-frontier handoff slack: warehouse improved when the handoff lane stopped
  rejecting agents that already had staged non-wait actions.
- The current warehouse planner gap is therefore not “planner all run vs
  official”; it is “can a very short early bounded lane produce a net gain
  before fallback”.

Follow-up checkpoint validation on the same huge proxy showed that the
unlimited handoff slack is only a short-horizon win and should not remain
enabled for the whole run:

`warehouse huge proxy @2000`:

| Variant | Tasks | Delta vs baseline |
|---|---:|---:|
| baseline official path | 8092 | +0 |
| `window1 + handoff slack unlimited all run` | 8041 | -51 |
| `window1 + handoff slack cap=5` | 8117 | +25 |
| `window1 + relaxed-until=200 then cap=5` | 8036 | -56 |
| `window1 + relaxed-until=100 then cap=5` | 8123 | +31 |
| `window1 + relaxed-until=50 then cap=5` | 8093 | +1 |

`warehouse huge proxy @5000`:

| Variant | Tasks | Delta vs baseline |
|---|---:|---:|
| baseline official path | 22068 | +0 |
| `window1 + handoff slack cap=5` | 22089 | +21 |
| `window1 + relaxed-until=100 then cap=5` | 22099 | +31 |

Interpretation:

- The earlier `unlimited` change was not safe. It helped at `@1000`, but it
  gave back more than it earned by `@2000`.
- A pure `cap=5` handoff is already mildly positive on `@2000/@5000`, which
  means the bounded planner line itself is not fundamentally broken once the
  handoff overcommit is contained.
- A short early relax window works better than either extreme:
  - too long (`200`) overcommits and regresses
  - too short (`50`) leaves most of the early gain on the table
  - `100` is the current best local checkpoint on both `@2000` and `@5000`
- The tradeoff is still real at `@1000`: `relax100` scored `3485`, below the
  official baseline `3491`. This line is therefore suitable only for the
  warehouse experimental planner path, not as evidence for changing the clean
  official default.
- Repeated `@2000` runs showed visible variance on this proxy:
  - source-default warehouse planner repeats landed at `7998` and `8087`
  - the explicit `relax100` override landed at `8123` and `8150`
  - one low source-default sample also carried `6` entry timeouts
  This means the long-run direction is encouraging, but single-run deltas below
  roughly a few dozen tasks should not be overinterpreted.

Decision:

- Do not default-enable warehouse planner based on the current evidence.
- Keep the huge proxy as the new fulfill/warehouse planner harness.
- Keep `window1` as the only bounded-window candidate worth carrying forward on
  this proxy.
- For huge warehouse planner instances, use phased handoff slack by default:
  - `LORR_HUGE_TASK_FRONTIER_HANDOFF_MAX_STAGED_NONWAIT=-1` only through
    timestep `100`
  - then fall back to the normal cap `5`
- Expose the phase boundary through
  `LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_UNTIL_TIMESTEP`, default `100`.
- If warehouse planner work continues, stop shrinking the window mechanically
  and work inside the first bounded-planner episode itself; do not spend more
  time on the all-run variant or on simple `active_cap/horizon` tightening.

## Warehouse Huge-Phase Policy Refactor 2026-04-23

The warehouse huge-instance line was still depending on ad hoc benchmark env
overrides. To make the next refactor stage workable, the early bounded-window
rules were moved into a code-level phase policy inside
`combined_track_planner.cpp`.

Refactor scope:

- Introduce `HugeInstancePhasePolicy` so huge-instance bounded defaults,
  fallback defaults, and handoff-relax defaults are selected together instead
  of being spread across independent helpers.
- Keep `iron_harvest` on the same mechanism, so future huge-instance work uses
  one routing layer instead of separate scene-specific conditionals.
- For huge warehouse experimental planner instances, source-default behavior is
  now:
  - bounded window `max_timestep = 1`
  - bounded-window fallback to official planner enabled
  - task-frontier handoff `staged_nonwait = -1` through timestep `100`
  - then revert to the normal `staged_nonwait = 5`

This does not change clean-default official planner behavior. It only affects
the huge warehouse experimental planner path gated by:

- `LORR_COMBINED_TRACK_ENABLE=1`
- `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=warehouse_planner`
- `LORR_WAREHOUSE_EXPERIMENTAL_PLANNER_ENABLE=1`

Current build validation on the same huge proxy:

- output root:
  `local/benchmarks/warehouse_huge_proxy_phase_policy_20260423`

`warehouse huge proxy @1000`:

| Variant | Tasks | Delta |
|---|---:|---:|
| baseline official path | 3484 | +0 |
| source-default warehouse experimental planner | 3475 | -9 |

`warehouse huge proxy @2000`:

| Variant | Tasks | Delta vs earlier documented baseline |
|---|---:|---:|
| source-default warehouse experimental planner | 8132 | +40 vs `8092` |

Interpretation:

- The code-level phase policy reproduces the intended warehouse first-episode
  structure without relying on explicit `LORR_HUGE_BOUNDED_PLANNER_MAX_TIMESTEP`
  or `LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_UNTIL_TIMESTEP` overrides.
- `@1000` remains slightly negative, which is consistent with the earlier
  conclusion that this line is not a short-horizon win.
- `@2000` stayed on the positive side and slightly exceeded the earlier
  `relax100` checkpoint (`8123`), so the structural refactor did not lose the
  medium-horizon direction.
- One `@2000` run still carried `1` entry timeout, so this should be treated as
  a stable refactor foundation, not as a finalized warehouse default for public
  clean-default evaluation.

Decision:

- Keep the new phase-policy structure.
- Treat warehouse optimization from here as a first-episode policy rewrite on
  top of this shared phase-policy layer.
- Do not spend more time on standalone env-driven window scans unless they are
  testing a new structural episode policy.

## Warehouse Handoff-Balanced Admission Probe 2026-04-23

One structural follow-up tried to separate huge warehouse frontier admission
into two buckets during the early bounded phase:

- direct frontier candidates
- task-frontier handoff candidates

The planner reserved part of the trimmed active set for direct candidates so
handoff candidates could not consume the whole early bounded frontier.

Validation root:

- `local/benchmarks/warehouse_huge_proxy_handoff_balance_20260423`

Results:

| Variant | Tasks | Delta vs current source-default phase policy |
|---|---:|---:|
| source-default `@1000` | 3459 | -16 vs `3475` |
| source-default `@2000` | 8127 | -5 vs `8132` |

Interpretation:

- This was not a “short-term loss for long-term gain” tradeoff.
- The quota-based split hurt the short checkpoint clearly and still regressed at
  `@2000`.
- The current warehouse issue is therefore not that handoff candidates occupy
  too much of the trimmed frontier in aggregate; a fixed quota is too blunt.

Decision:

- Do not keep quota-based balanced handoff admission.
- Keep the simpler shared phase policy and continue warehouse work inside the
  first bounded-planner episode itself.

## Warehouse System-Progress Handoff Gate Probe 2026-04-23

Another structural follow-up tried to make the early warehouse handoff relax
more selective.

Instead of giving every task-frontier handoff candidate the relaxed
`staged_nonwait = -1` budget during the first `100` ticks, the probe required
the candidate's projected `system_state` to have already moved off the current
agent location before the relaxed budget was granted. Candidates without that
observed progress were forced back to the steady `staged_nonwait = 5` cap even
inside the early relax window.

Validation root:

- `local/benchmarks/warehouse_huge_proxy_system_progress_gate_20260423`

Results:

| Variant | Tasks | Delta |
|---|---:|---:|
| source-default `@1000` | 3491 | +16 vs current phase-policy `3475` |
| source-default `@2000` | 8077 | -55 vs current phase-policy `8132` |

Interpretation:

- This rule fixed the short checkpoint, but it over-tightened the medium-horizon
  planner flow.
- The `@2000` regression is material, so the rule is not a viable default for
  the warehouse early bounded phase.
- The warehouse issue is therefore not “relax too many handoffs before any
  progress exists” in this direct form.

Decision:

- Revert the system-progress gate from code.
- Keep the shared `HugeInstancePhasePolicy` structure and the existing phased
  `relax-until-100 then cap=5` defaults.
- Continue structural work inside first-episode handoff admission itself,
  especially ordering and accept conditions, instead of gating relaxed slack on
  a simple progress bit.

## Warehouse Handoff Admission Trim Probe 2026-04-23

The next structural change moved the warehouse handoff control one step earlier,
into frontier admission itself, but only at the active-set trimming stage.

Instead of changing handoff generation or changing the later local-PIBT attempt
order, the bounded planner now treats some early warehouse handoff candidates
as deferred during `trim_large_instance_frontier()`:

- scope: huge warehouse experimental planner, early relaxed phase only
- deferred candidates: `task_frontier_handoff` candidates that are neither
  `critical` nor `opened_wait_priority`
- effect: these candidates lose active-set admission ties against direct or
  high-value frontier candidates, but once admitted they still execute under
  the original frontier priority order

This is narrower than the rejected “balanced quota” split and narrower than the
rejected system-progress gate: it changes who gets kept in the trimmed active
set, not who is globally banned and not how later step execution is ordered.

Validation root:

- `local/benchmarks/warehouse_huge_proxy_handoff_trim_only_20260423`

Results:

| Variant | Tasks | Delta vs current phase-policy |
|---|---:|---:|
| source-default `@1000` | 3478 | +3 vs `3475` |
| source-default `@2000` | 8147 | +15 vs `8132` |

Interpretation:

- The short checkpoint barely moved, which means this change is not just
  another way of chasing a `@1000` bump.
- The medium checkpoint improved without changing the later local-PIBT order,
  which suggests the useful control point is active-set admission, not the
  subsequent execution priority.
- The result is still below official-path `@1000`, so this remains warehouse
  experimental-planner work, not evidence for changing clean-default behavior.

Decision:

- Keep trim-stage deferred handoff admission for huge warehouse early bounded
  phase.
- Do not defer the same candidates again in later frontier execution order;
  that wider intervention regressed to `8122`.
- Continue warehouse first-episode work on active-set composition and handoff
  acceptance, not on another global gate.

## Warehouse Carryover-Only Handoff Defer Probe 2026-04-23

The next structural variant narrowed the trim-stage rule further:

- keep the same huge-warehouse early relaxed phase
- keep the same trim-stage admission control point
- but defer only `task_frontier_handoff` candidates that come from optimistic
  carryover, not handoffs generated in the current episode

The intended effect was to keep fresh same-episode handoffs available while
only demoting the staler carryover branch.

Validation root:

- `local/benchmarks/warehouse_huge_proxy_carryover_only_20260423`

Results:

| Variant | Tasks | Delta vs trim-only |
|---|---:|---:|
| source-default `@1000` | 3474 | -4 vs `3478` |
| source-default `@2000` | 8074 | -73 vs `8147` |

Interpretation:

- The tighter rule loses the medium-horizon gain from the earlier trim-only
  change.
- The useful signal is broader than “carryover handoffs are bad”; trimming only
  that subset is too narrow and throws away productive frontier moves.

Decision:

- Revert the carryover-only variant from code.
- Keep the earlier trim-only admission rule as the current warehouse structural
  best point.

## Warehouse Noncritical Yield Probe 2026-04-23

After the trim-only handoff admission change, the medium-horizon diagnostics
showed a new `hugeBoundedPlannerNoncriticalYieldSkips = 16`, while the default
warehouse huge profile still had:

- `LORR_HUGE_NONCRITICAL_LOCAL_YIELD_BUDGET_PER_STEP = 0`
- `LORR_HUGE_NONCRITICAL_LOCAL_YIELD_REQUIRE_PROGRESS_EVIDENCE = 0`

That suggested one possible missed mechanism: the trim-only active set might be
creating legitimate noncritical requester opportunities that the current
warehouse defaults simply never allow.

Probe:

- enable noncritical local yield with a small budget
- require progress evidence to keep the candidate conservative

Validation root:

- `local/benchmarks/warehouse_huge_proxy_noncritical_yield_20260423`

Results:

| Variant | Tasks | Delta vs trim-only |
|---|---:|---:|
| `budget=16, require_progress_evidence=1 @2000` | 8081 | -66 vs `8147` |

Interpretation:

- The newly visible noncritical-yield opportunities are not the missing
  throughput source on warehouse huge.
- Even with progress evidence required, opening this path introduced `2` entry
  timeouts and lost throughput.

Decision:

- Do not enable noncritical local yield for warehouse huge bounded planner.
- Keep warehouse work focused on handoff admission / frontier composition, not
  on widening local-yield eligibility.

## Warehouse Handoff TTL Probe 2026-04-23

The carryover-only defer probe suggested that stale optimistic handoffs were
not the whole issue, but it still left open a simpler variant: keep the same
handoff mechanism and trim-only rule, but sharply shorten optimistic handoff
lifetimes.

Probe:

- `LORR_HUGE_TASK_FRONTIER_HANDOFF_TTL = 1`

Validation root:

- `local/benchmarks/warehouse_huge_proxy_handoff_ttl_probe_20260423`

Results:

| Variant | Tasks | Delta vs trim-only | Delta vs older phase-policy |
|---|---:|---:|---:|
| `handoff_ttl=1 @2000` | 8132 | -15 vs `8147` | `0` vs `8132` |

Interpretation:

- Collapsing optimistic handoff persistence removes the medium-horizon gain from
  trim-only and lands exactly back on the older phase-policy checkpoint.
- That means the beneficial part of trim-only is not “carry handoffs for too
  long”; the existing persistence window is not the primary problem.

Decision:

- Reject short handoff TTL as a warehouse huge default candidate.
- Keep the current handoff lifetime and continue looking at admission logic
  rather than persistence length.

## Warehouse Opened-Wait Follow Probe 2026-04-23

The next mechanism check targeted `opened_wait_guided_follow`, which is enabled
by default and can amplify chained requester behavior after trim-only changes.
If the warehouse gain were being offset by bad follow chains, disabling follow
should have reduced failures without collapsing throughput.

Probe:

- `LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_FOLLOW_ENABLE = 0`

Validation root:

- `local/benchmarks/warehouse_huge_proxy_opened_wait_follow_probe_20260423`

Results:

| Variant | Tasks | Delta vs trim-only |
|---|---:|---:|
| `opened_wait_guided_follow=0 @2000` | 7913 | -234 vs `8147` |

Interpretation:

- `opened_wait_guided_follow` is not the mechanism hurting the current
  warehouse trim-only candidate.
- Removing it caused a large regression and introduced `3` entry timeouts, so
  the follow mechanism is carrying useful work on this huge proxy.

Decision:

- Keep opened-wait guided follow enabled.
- Do not spend more warehouse effort on follow suppression; the remaining gap
  is elsewhere in the first-episode handoff / frontier admission path.

## Warehouse Simulated-Continuation Admission Probe 2026-04-23

The next structural attempt tried to make the first warehouse bounded episode
explicitly continuation-aware.

Change shape:

- extend simulated task-frontier candidates with a continuation marker
- in huge warehouse early bounded phase, prefer marked continuation candidates
  during trim-stage admission and later local-PIBT frontier ordering

The intended effect was to keep agents that had already advanced into the
simulated task frontier from being crowded out by same-episode handoff churn.

Validation root:

- `local/benchmarks/warehouse_huge_proxy_continuation_admission_20260423`

Results:

| Variant | Tasks | Delta |
|---|---:|---:|
| source-default `@1000` | 3478 | `0` vs current trim-only `3478` |
| source-default `@2000` | 8128 | `-19` vs current trim-only `8147` |

Additional diagnostics at `@2000`:

- `hugeBoundedPlannerTaskFrontierSimulatedAdvances = 0`
- `hugeBoundedPlannerTaskFrontierContinuationActions = 201`
- `hugeBoundedPlannerCriticalRequesterAttempts = 8`
- `hugeBoundedPlannerCriticalRequesterSuccesses = 8`

Interpretation:

- This warehouse proxy never produced real simulated frontier advances in the
  bounded episode, so the new continuation-preference signal had no meaningful
  positive population to select for.
- In practice the change just perturbed the existing trim-only admission
  balance and fell back toward the older phase-policy behavior.
- That means the next structural gap is not “continuations are present but not
  admitted early enough”; the missing leverage is still in handoff acceptance
  and frontier construction before simulated continuation even materializes.

Decision:

- Revert continuation-aware admission from code.
- Do not spend more warehouse effort on continuation-priority rules until a
  proxy actually shows nonzero simulated frontier advances.
- Keep warehouse work focused on first-episode handoff/frontier-builder logic.

## Warehouse Final-Leg Fresh Handoff Probe 2026-04-23

The next builder-side attempt made first-episode handoff acceptance stricter in
one very specific way:

- keep optimistic carryover unchanged
- keep trim-stage deferred handoff admission unchanged
- but in huge warehouse early bounded phase, only allow *fresh* handoffs that
  jump directly into the final task leg
- suppress fresh middle-leg handoffs during the relaxed early window

This targeted the warehouse proxy structure directly. The generated tasks are
mostly length-2 and length-3 chains, with adjacent-leg Manhattan distances
still large (`p50 ~= 148`, `p95 ~= 164`). The hypothesis was that early
middle-leg handoffs were creating avoidable churn before the bounded episode had
enough room to exploit them.

Validation root:

- `local/benchmarks/warehouse_huge_proxy_final_leg_handoff_20260423`

Results:

| Variant | Tasks | Delta |
|---|---:|---:|
| source-default `@1000` | 3489 | `+11` vs current trim-only `3478` |
| source-default `@2000` | 8130 | `-17` vs current trim-only `8147` |

Additional diagnostics:

- `@1000`
  - `hugeBoundedPlannerCriticalRequesterAttempts = 40`
  - `hugeBoundedPlannerCriticalRequesterSuccesses = 32`
  - `hugeBoundedPlannerTaskFrontierContinuationActions = 184`
  - `hugeBoundedPlannerBlockedForward = 24`
- `@2000`
  - `hugeBoundedPlannerCriticalRequesterAttempts = 8`
  - `hugeBoundedPlannerCriticalRequesterSuccesses = 8`
  - `hugeBoundedPlannerTaskFrontierContinuationActions = 184`
  - `hugeBoundedPlannerBlockedForward = 0`

Interpretation:

- The builder change clearly helped the short checkpoint, so fresh middle-leg
  handoffs are part of the short-horizon overcommit story.
- But the same restriction collapses medium-horizon requester pressure and
  loses the trim-only gain by `@2000`.
- This is therefore another “good `@1000`, bad `@2000`” warehouse candidate,
  not a stable default.

Decision:

- Revert final-leg-only fresh handoff acceptance from code.
- Keep warehouse work focused on handoff acceptance structure, but not through
  a hard “final leg only” builder rule.
- The next structural direction should be softer than a binary gate, for
  example staged handoff admission based on task phase rather than outright
  suppressing middle-leg handoffs.

## Warehouse Soft Phase-Rank Handoff Probe 2026-04-23

After the hard final-leg gate failed, the next attempt kept the same warehouse
early-bounded shape but softened the intervention:

- keep handoff generation unchanged
- keep trim-only deferred handoff admission unchanged
- add a phase-aware ranking for handoff candidates in early warehouse phase
- preference order:
  - non-optimistic final-leg handoff
  - optimistic final-leg handoff
  - non-optimistic mid-leg handoff
  - optimistic mid-leg handoff

The intent was to preserve some middle-leg throughput for `@2000/@5000` while
still taking the edge off short-horizon overcommit.

Validation root:

- `local/benchmarks/warehouse_huge_proxy_phase_rank_handoff_20260423`

Results:

| Variant | Tasks | Delta |
|---|---:|---:|
| source-default `@1000` | 3480 | `+2` vs trim-only `3478` |
| source-default `@2000` | 8158 | `+11` vs trim-only `8147` |
| source-default `@5000` | 22080 | `-19` vs prior long-run reference `22099` |

Additional diagnostics:

- `@1000`
  - `hugeBoundedPlannerTaskFrontierContinuationActions = 72`
  - `hugeBoundedPlannerCriticalRequesterAttempts/Successes = 16 / 16`
  - `hugeBoundedPlannerBlockedForward = 16`
- `@2000`
  - `hugeBoundedPlannerTaskFrontierContinuationActions = 72`
  - `hugeBoundedPlannerCriticalRequesterAttempts/Successes = 16 / 16`
  - `hugeBoundedPlannerBlockedForward = 0`
- `@5000`
  - `hugeBoundedPlannerTaskFrontierContinuationActions = 72`
  - `hugeBoundedPlannerCriticalRequesterAttempts/Successes = 48 / 40`
  - `hugeBoundedPlannerBlockedForward = 40`
  - `numEntryTimeouts = 1`

Interpretation:

- The softer ranking does avoid the catastrophic `@2000` drop seen with the
  hard final-leg gate and is mildly positive through `@2000`.
- But the phase rank is still too aggressive: it collapses continuation actions
  from the earlier trim-only regime (`214 -> 72`) and fails to hold the known
  long-run reference by `@5000`.
- The `@5000` result is not a safe keep point because it regresses relative to
  the already documented warehouse long-run reference and reintroduces an entry
  timeout.

Decision:

- Revert soft phase-rank handoff ordering from code.
- Do not spend more time on handoff phase ranking by itself.
- The next warehouse structural step should move earlier, into first-episode
  handoff acceptance or frontier construction, rather than further tuning the
  ranking of already generated handoffs.

## Warehouse Trim-Only Phase-Rank Handoff Probe 2026-04-23

After the previous soft phase-rank experiment regressed at `@5000`, the next
attempt narrowed the scope further:

- keep the current trim-only deferred handoff admission
- keep all downstream local PIBT ordering unchanged
- add phase-aware ranking only inside `trim_large_instance_frontier()`
- preference order among handoffs during the relaxed early warehouse phase:
  - fresh final-leg handoff
  - optimistic final-leg handoff
  - fresh middle-leg handoff
  - optimistic middle-leg handoff

The intent was to test the earlier conclusion directly: if active-set
composition is the real control point, maybe phase-aware trim ordering helps
without disturbing later execution.

Validation root:

- `local/benchmarks/warehouse_huge_proxy_trim_phase_rank_20260423`

Results:

| Variant | Tasks | Delta |
|---|---:|---:|
| source-default `@1000` | 3477 | `-1` vs trim-only `3478` |
| source-default `@2000` | 8122 | `-25` vs trim-only `8147` |

Additional diagnostics:

- `@1000`
  - `hugeBoundedPlannerTaskFrontierContinuationActions = 72`
  - `hugeBoundedPlannerCriticalRequesterAttempts/Successes = 16 / 16`
  - `hugeBoundedPlannerBlockedForward = 64`
  - `hugeBoundedPlannerNoncriticalYieldSkips = 64`
  - `hugeBoundedPlannerLocalYieldActions = 16`
- `@2000`
  - `hugeBoundedPlannerTaskFrontierContinuationActions = 72`
  - `hugeBoundedPlannerCriticalRequesterAttempts/Successes = 8 / 8`
  - `hugeBoundedPlannerBlockedForward = 128`
  - `numEntryTimeouts = 0`

Interpretation:

- Restricting the phase-aware preference to trim only still collapses
  continuation actions from the stronger trim-only regime and does not preserve
  requester pressure into `@2000`.
- This confirms that the remaining warehouse gap is not just a ranking problem
  inside active-set trimming. The failure happens earlier, at handoff
  acceptance or frontier construction.

Decision:

- Revert trim-only phase-rank handoff ordering from code.
- Stop spending time on phase ordering variants of already generated handoffs.
- The next warehouse structural step should target first-episode handoff
  acceptance or frontier builder logic directly.

## Warehouse Opened-Only Fresh Handoff Probe 2026-04-23

The next builder-side attempt moved earlier than trim and ranking:

- keep optimistic carryover handoff unchanged
- keep trim-only deferred handoff admission unchanged
- change only fresh handoff acceptance in the relaxed early warehouse phase
- allow fresh handoff when:
  - the target is the final leg, or
  - the task is already opened (`idx_next_loc > 0`)
- reject fresh middle-leg handoff directly from the first task leg

The intent was to suppress the specific overcommit pattern suggested by the
earlier failed probes: jumping from the first task leg directly into an early
middle leg without touching the later trim logic.

Validation root:

- `local/benchmarks/warehouse_huge_proxy_opened_fresh_handoff_20260423`

Results:

| Variant | Tasks | Delta |
|---|---:|---:|
| source-default `@1000` | 3469 | `-9` vs trim-only `3478` |
| source-default `@2000` | 8127 | `-20` vs trim-only `8147` |

Additional diagnostics:

- `@1000`
  - `hugeBoundedPlannerTaskFrontierContinuationActions = 184`
  - `hugeBoundedPlannerCriticalRequesterAttempts/Successes = 0 / 0`
  - `hugeBoundedPlannerBlockedForward = 0`
- `@2000`
  - `hugeBoundedPlannerTaskFrontierContinuationActions = 184`
  - `hugeBoundedPlannerCriticalRequesterAttempts/Successes = 0 / 0`
  - `hugeBoundedPlannerBlockedForward = 0`
  - `numEntryTimeouts = 0`

Interpretation:

- This gate is too restrictive too early. It suppresses fresh middle-leg
  handoff, but also collapses the requester-side pressure that the stronger
  trim-only regime relies on.
- The result is a clean regression at both checkpoints, not a short/medium
  tradeoff worth carrying further.

Decision:

- Revert opened-only fresh handoff acceptance from code.
- Do not keep builder rules that zero out requester pressure this early.
- The next warehouse structural step should preserve requester-side activation
  and instead discriminate among noncritical fresh handoffs using richer
  frontier context than just task phase.

## Warehouse Target-ETA Fresh Handoff Probe 2026-04-23

The next builder-side attempt kept that same goal but used a less rigid gate:

- keep optimistic carryover handoff unchanged
- keep trim-only deferred handoff admission unchanged
- change only fresh handoff acceptance for unopened tasks in the relaxed early
  warehouse phase
- for a fresh middle-leg handoff from the first task leg:
  - allow final-leg targets as before
  - otherwise require the agent's current `system_state` ETA to the handoff
    target to fit within the remaining relaxed early-phase window

The intent was to avoid the previous "opened-only" hard cutoff by preserving
fresh handoff when the agent could plausibly realize that target within the
same early bounded phase.

Validation root:

- `local/benchmarks/warehouse_huge_proxy_target_eta_handoff_20260423`

Results:

| Variant | Tasks | Delta |
|---|---:|---:|
| source-default `@1000` | 3473 | `-5` vs trim-only `3478` |
| source-default `@2000` | 8136 | `-11` vs trim-only `8147` |

Additional diagnostics:

- `@1000`
  - `hugeBoundedPlannerTaskFrontierContinuationActions = 152`
  - `hugeBoundedPlannerCriticalRequesterAttempts/Successes = 0 / 0`
  - `hugeBoundedPlannerBlockedForward = 0`
- `@2000`
  - `hugeBoundedPlannerTaskFrontierContinuationActions = 184`
  - `hugeBoundedPlannerCriticalRequesterAttempts/Successes = 0 / 0`
  - `hugeBoundedPlannerBlockedForward = 0`
  - `numEntryTimeouts = 0`

Interpretation:

- This gate is softer than the opened-only phase gate, but it still suppresses
  requester-side activation too aggressively.
- The reduction in early middle-leg fresh handoff is real, but the lost
  requester pressure is more important than the overcommit it removes.
- The result is another clean regression at both checkpoints.

Decision:

- Revert target-ETA fresh handoff acceptance from code.
- Do not continue with builder gates that classify unopened fresh handoff using
  only task phase plus ETA reachability.
- The next warehouse structural step should reason about frontier context
  across agents, not just whether one handoff target is locally reachable.

## Iron Component Ablation 2026-04-23

To avoid continuing iron work as isolated planner cutoff tuning, the first step
was to re-check where the current public gain actually comes from.

Validation root:

- `local/benchmarks/iron_component_ablation_20260423`

Public `iron-example_10000 @2000`:

| Variant | Tasks | Delta vs clean-default |
|---|---:|---:|
| clean-default | 764 | baseline |
| track-off | 436 | `-328` |
| planner-only | 410 | `-354` |
| scheduler-only | 442 | `-322` |

Interpretation:

- The current public iron gain does not come from planner-only or
  scheduler-only behavior.
- The gain is in the interaction between planner and scheduler under the
  current huge-instance iron profile.
- That means the next iron step must target the combined mechanism itself,
  not keep trying to separate iron into single-component defaults.

Decision:

- Do not pursue iron scheduler-only or planner-only defaults.
- Treat iron as a combined planner+scheduler optimization problem from here on.

## Iron Broad Mechanism Probe 2026-04-23

After confirming iron is a combined-mechanism problem, the next probe disabled
entire broad mechanisms rather than sweeping small numeric parameters.

Validation root:

- `local/benchmarks/iron_mechanism_probe_20260423`

Public `iron-example_10000 @2000`, baseline clean-default `= 764`:

| Variant | Tasks | Delta |
|---|---:|---:|
| `no_exact_eta` | 770 | `+6` |
| `no_corridor_contract` | 768 | `+4` |
| `no_active_blocker_yield` | 766 | `+2` |
| `no_noncritical_yield` | 758 | `-6` |

Interpretation:

- `noncritical local yield` is not the right iron rollback target; removing it
  is already negative on the public example.
- `exact ETA`, `corridor contract`, and `active blocker yield` are all broad
  enough to matter, but only `exact ETA` produced a signal large enough to
  justify a long-run check.

## Iron Exact-ETA Long Check 2026-04-23

The strongest `@2000` signal was `LORR_HUGE_REQUESTER_EXACT_ETA_ENABLE=0`, so
that candidate was promoted to a `@5000` checkpoint before any default change.

Validation root:

- `local/benchmarks/iron_exact_eta_long_20260423`

Results:

| Variant | Tasks | Delta |
|---|---:|---:|
| clean-default `@5000` | 1690 | baseline |
| `no_exact_eta @5000` | 1687 | `-3` |

Additional notes:

- `@2000` did improve slightly (`764 -> 770`) and reduced entry timeouts
  (`15 -> 11`), but that short-horizon signal did not hold at `@5000`.
- Because the long check lost `3` tasks, this is another “good `@2000`, not
  safe at `@5000`” iron candidate.

Decision:

- Do not disable exact ETA by default for iron.
- Keep iron on the current public default and stop here for this mechanism set.
- The next iron step, if reopened, should target a true combined mechanism
  redesign rather than more broad on/off toggles.

## Iron Broad Mechanism Probe 2 2026-04-23

The next iron sweep stayed on broad mechanism switches and skipped the already
rejected `exact ETA` path. Three larger mechanisms were checked first at
`@2000`, then the best one was promoted to `@5000`.

Validation root:

- `local/benchmarks/iron_broad_probe2_20260423`

Public `iron-example_10000 @2000`, baseline clean-default `= 764`:

| Variant | Tasks | Delta |
|---|---:|---:|
| `no_local_reservation` | 766 | `+2` |
| `no_completion_congestion` | 764 | `+0` |
| `no_quality_fallback` | 768 | `+4` |

Promoted long check:

| Variant | Tasks | Delta |
|---|---:|---:|
| clean-default `@5000` | 1690 | baseline |
| `no_quality_fallback @5000` | 1691 | `+1` |

Interpretation:

- `scheduler completion congestion` is not the iron bottleneck on the public
  example.
- `local reservation` has only a weak short-horizon signal.
- `bounded quality fallback` is the first broad iron mechanism in this round
  that stays non-negative through `@5000`.

Decision:

- Change the default of
  `LORR_HUGE_BOUNDED_QUALITY_FALLBACK_TO_DEFAULT` to off.
- Keep this as a small but accepted iron default cleanup, not as a full iron
  redesign.
- Continue to treat iron as a combined planner+scheduler problem if further
  work is reopened later.

Post-patch source-default rebuild:

| Variant | Tasks | Delta |
|---|---:|---:|
| source-default rebuild `@2000` | 766 | `+2` vs baseline |

This rebuild came in slightly below the env-forced probe (`768`), but it
remained on the same side of the line and is best treated as public-instance
run variance rather than a behavioral mismatch.

## Warehouse Dynamic Fresh-Handoff Admission 2026-04-23

The first warehouse builder change that stayed positive through long horizon was
to stop admitting every unopened middle-leg fresh handoff immediately during
the early huge bounded phase. Instead, the builder now:

- keeps optimistic carryover handoff unchanged
- keeps opened-task and final-leg fresh handoff unchanged
- collects unopened middle-leg fresh handoff globally
- ranks them by current requester context
- admits only a dynamic budget of the highest-priority proposals

This is a builder-level cross-agent admission change, not another single-agent
phase or ETA gate.

Validation root:

- `local/benchmarks/warehouse_huge_proxy_dynamic_fresh_handoff_20260423`

Results against the current retained warehouse source-default:

| Variant | Tasks | Delta |
|---|---:|---:|
| source-default `@1000` | 3497 | `+19` vs `3478` |
| source-default `@2000` | 8163 | `+16` vs `8147` |
| source-default `@5000` | 22142 | `+43` vs `22099` |

Additional notes:

- `@1000` stayed timeout-free.
- `@2000` reported `2` entry timeouts, still fewer than several earlier
  rejected warehouse candidates.
- `@5000` reported `1` entry timeout and remained clearly above the retained
  long-check reference.

Interpretation:

- The useful warehouse control point is now clearly inside fresh handoff
  acceptance, not in post-generation trim ordering or single-agent reachability
  gates.
- Cross-agent ranking plus dynamic admission budget preserves requester
  pressure better than the previously rejected hard gates.

Decision:

- Keep dynamic unopened-middle fresh-handoff admission as the current warehouse
  source-default.
- Treat this as the first builder-level warehouse improvement that survives
  `1000/2000/5000` validation in this round.

## Warehouse Dynamic Fresh-Handoff ETA-Rank Probe 2026-04-24

The next refinement attempt kept the same dynamic fresh-handoff admission and
budget, but added a soft ranking penalty for longer system-to-target ETA when
ordering unopened middle-leg fresh handoff proposals.

Validation root:

- `local/benchmarks/warehouse_huge_proxy_dynamic_fresh_handoff_eta_rank_20260424`

Results against the retained dynamic fresh-handoff baseline:

| Variant | Tasks | Delta |
|---|---:|---:|
| ETA-rank `@1000` | 3493 | `-4` vs `3497` |
| ETA-rank `@2000` | 8166 | `+3` vs `8163` |

Interpretation:

- This is not a clean upgrade. The shorter-target bias may help a little at
  `@2000`, but it already gives back part of the short-horizon gain at
  `@1000`.
- The signal is too mixed to justify another long `@5000` run or a default
  change.

Decision:

- Revert ETA-aware ranking from code.
- Keep the simpler priority-plus-staged-slack ranking as the retained dynamic
  fresh-handoff source-default.

## Warehouse Huge Default-Entry Probe 2026-04-24

The retained warehouse builder work was still not entering clean-default,
because huge warehouse instances were blocked twice:

- the warehouse planner component stayed default-off in the scene router
- the large-warehouse planner gate stayed default-off in planner entry

This round first added fresh-handoff composition diagnostics to the existing
`[LORR_HUGE_BOUNDED_PLANNER]` line so the benchmark wrapper could see:

- `dynamic_fresh_handoff_critical_requesters`
- `dynamic_fresh_handoff_opened_wait_requesters`
- `dynamic_fresh_handoff_optimistic_reused`
- `dynamic_fresh_handoff_direct_bypass`
- `dynamic_fresh_handoff_proposals`
- `dynamic_fresh_handoff_admitted`
- `dynamic_fresh_handoff_rejected`

Then two default-entry probes were run on the huge warehouse proxy:

1. planner-entry gate only
2. planner-entry gate plus router planner default for huge warehouse

Validation roots:

- `local/benchmarks/warehouse_huge_proxy_gate_default_on_20260424/source_default_postbuild_1000`
- `local/benchmarks/warehouse_huge_proxy_gate_default_on_20260424/source_default_postrouter_1000`
- `local/benchmarks/warehouse_huge_proxy_gate_default_on_20260424/source_default_postrouter_2000`

Results:

| Variant | Tasks | Delta |
|---|---:|---:|
| clean-default baseline `@1000` | 3457 | reference |
| planner-entry gate only `@1000` | 3479 | `+22` |
| full huge default-entry `@1000` | 3480 | `+23` |
| clean-default baseline `@2000` | 8160 | reference |
| full huge default-entry `@2000` | 8106 | `-54` |

Huge-bounded diagnostics from the retained full-entry `@2000` run:

- `hugeBoundedPlannerInvocations = 2`
- `hugeBoundedPlannerWindowExpired = 198`
- `hugeBoundedPlannerDynamicFreshHandoffProposals / Admitted / Rejected = 17 / 17 / 0`
- `hugeBoundedPlannerDynamicFreshHandoffOptimisticReused = 116`
- `hugeBoundedPlannerDynamicFreshHandoffDirectBypass = 80`
- `hugeBoundedPlannerDynamicFreshHandoffCriticalRequesters = 2914`

Interpretation:

- The huge warehouse planner now demonstrably enters clean-default when both
  gates are opened.
- The fresh-handoff dynamic budget is not the limiting factor in the retained
  `@2000` run. Proposal supply is already low and every proposal is admitted.
- Even with only two early huge-bounded episodes, the default-entry version
  still loses `-54` by `@2000`. That means the current warehouse builder line
  is not safe to defaultize yet.

Decision:

- Revert both huge warehouse default-entry changes.
- Keep the new huge-bounded fresh-handoff diagnostics in code and benchmark
  parsing.
- Use the diagnostics to guide the next warehouse builder rewrite instead of
  reopening default entry now.

## Warehouse Builder Supply Probe 2026-04-24

The next warehouse step stayed on the experimental huge-planner path and asked
one narrower question: is the retained dynamic fresh-handoff builder actually
being blocked by admission gates, or is it simply not reaching the handoff
frontier often enough?

To answer that, the huge-bounded diagnostics were extended again with builder
stage counters:

- `dynamic_fresh_handoff_frontier_ready`
- `dynamic_fresh_handoff_goal_mismatch`
- `dynamic_fresh_handoff_no_next_leg`
- `dynamic_fresh_handoff_blocked_staged_slack`
- `dynamic_fresh_handoff_blocked_system_eta`
- `dynamic_fresh_handoff_direct_opened_bypass`
- `dynamic_fresh_handoff_direct_final_leg_bypass`

Validation roots:

- `local/benchmarks/warehouse_huge_builder_diag_20260424/source_default_1000`
- `local/benchmarks/warehouse_huge_builder_diag_20260424/source_default_2000`

Experimental env:

- `LORR_COMBINED_TRACK_ENABLE=1`
- `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=warehouse_planner`
- `LORR_WAREHOUSE_EXPERIMENTAL_PLANNER_ENABLE=1`
- `LORR_HUGE_BOUNDED_PLANNER_MAX_TIMESTEP=1`
- `LORR_HUGE_BOUNDED_WINDOW_FALLBACK_TO_DEFAULT=1`

Results:

| Metric | `@1000` | `@2000` |
|---|---:|---:|
| tasks | 3472 | 8139 |
| invocations | 2 | 2 |
| `frontier_ready` | 97 | 97 |
| `direct_final_leg_bypass` | 80 | 80 |
| `direct_opened_bypass` | 0 | 0 |
| `proposals` | 17 | 17 |
| `admitted` | 17 | 17 |
| `rejected` | 0 | 0 |
| `blocked_staged_slack` | 0 | 0 |
| `blocked_system_eta` | 0 | 0 |
| `goal_mismatch` | 0 | 0 |
| `no_next_leg` | 0 | 0 |

Interpretation:

- The retained builder is not being choked by `system_eta`, `staged_slack`, or
  dynamic budget.
- In the early huge-bounded episodes, the whole supply is only about one
  hundred handoff-ready cases, and most of those are already trivial final-leg
  bypasses.
- There are still no simulated task-frontier advances in these runs. The
  builder is supply-starved before admission.

That is a much stronger conclusion than the earlier `proposal/admitted`
diagnostic alone. It means the next warehouse gain is unlikely to come from
another admission gate or budget tweak. The real target is upstream:

- how agents reach the frontier in the first two bounded episodes
- how continuation-like progress is produced before handoff admission
- how the builder constructs frontier-ready states, not how it trims them after
  they exist

As a quick structural check, a `handoff-ready trim priority` variant was tested:
the frontier trimmer tried to preserve frontier-ready warehouse candidates ahead
of ordinary ones during the relaxed early phase.

Validation roots:

- `local/benchmarks/warehouse_huge_handoff_ready_trim_20260424/source_default_1000`
- `local/benchmarks/warehouse_huge_handoff_ready_trim_20260424/source_default_2000`

Results:

| Variant | Tasks @1000 | Delta | Tasks @2000 | Delta |
|---|---:|---:|---:|---:|
| builder diagnostics baseline | 3472 | reference | 8139 | reference |
| handoff-ready trim priority | 3481 | `+9` | 8135 | `-4` |

Decision:

- Revert the handoff-ready trim-priority change.
- Keep the new builder supply diagnostics.
- Move the next warehouse iteration further upstream, toward first-episode
  frontier construction / continuation production rather than trim-order or
  admission-order changes.

## Warehouse Near-Ready Fresh Handoff Probe 2026-04-24

After the builder supply probe, one upstream candidate was tested: allow
unopened non-final requester chains that are already very close to their
current frontier target to enter the fresh-handoff proposal pool before exact
arrival.

This was meant to answer a narrower question than earlier ETA gates:

- not "should handoff be accepted later?"
- but "can proposal supply be increased earlier by letting near-frontier agents
  queue one step ahead?"

The candidate was restricted to the huge warehouse early bounded phase and used
the same dynamic proposal pool / admission path as the retained builder.

Validation root:

- `local/benchmarks/warehouse_huge_near_ready_handoff_20260424/source_default_1000`

Result:

| Variant | Tasks @1000 | Delta vs builder-diag baseline |
|---|---:|---:|
| builder-diag baseline | 3472 | reference |
| near-ready fresh handoff | 3469 | `-3` |

Key diagnostics:

- `frontier_ready: 97 -> 80`
- `proposals: 17 -> 17`
- `admitted: 17 -> 17`
- `optimistic_reused: 116 -> 184`

Interpretation:

- The near-ready rule did not increase fresh-handoff proposal supply at all.
- It instead shifted the mix toward more optimistic reuse while slightly
  reducing true frontier-ready cases.
- Since the short-horizon result was already negative and the intended supply
  mechanism did not move, there was no justification to spend another long
  `@2000` run on this variant.

Decision:

- Revert the near-ready fresh-handoff builder rule.
- Keep the current conclusion: the next warehouse gain has to come from better
  first-episode frontier construction or simulated continuation production,
  not from another small expansion of the existing proposal gate.

## Warehouse Continuation-Overlay Probe 2026-04-24

The next structural check tested whether the earlier continuation line was
losing value mainly because it replaced the existing fresh-handoff builder.
Instead of switching the huge-bounded frontier source from `collect_active_frontier`
to `collect_large_instance_simulated_task_frontier`, this probe kept the
standard fresh-handoff frontier and overlaid simulated continuation goals on
top of non-handoff candidates only.

The intent was narrow:

- preserve the retained dynamic fresh-handoff supply
- keep simulated continuation available as an extra goal override
- avoid the earlier "continuation on means proposals collapse to zero" failure mode

Validation roots:

- `local/benchmarks/warehouse_huge_continuation_overlay_20260424/cont_on_1000`
- `local/benchmarks/warehouse_huge_continuation_overlay_20260424/cont_nocorr_1000`
- `local/benchmarks/warehouse_huge_continuation_overlay_20260424/cont_nocorr_2000`

Reference retained builder baseline:

- `@1000 = 3472`
- `@2000 = 8139`

Results:

| Variant | Tasks @1000 | Delta | Tasks @2000 | Delta |
|---|---:|---:|---:|---:|
| continuation overlay, corridor required | 3462 | `-10` | not run | — |
| continuation overlay, no corridor requirement | 3476 | `+4` | 8119 | `-20` |

Key diagnostics for the only short-horizon positive candidate
(`continuation overlay, no corridor requirement`):

- `@1000`
  - `dynamicFreshHandoffProposals / Admitted = 17 / 17`
  - `frontier_ready = 97`
  - `taskFrontierSimulatedAdvances = 97`
- `@2000`
  - `dynamicFreshHandoffProposals / Admitted / Rejected = 20 / 16 / 4`
  - `frontier_ready = 100`
  - `taskFrontierSimulatedAdvances = 100`
  - `numEntryTimeouts = 1`

Interpretation:

- The overlay design did fix the earlier hard failure mode: fresh-handoff
  supply no longer collapsed to zero when continuation was enabled.
- But the combined signal is still not good enough. The best `@1000` variant
  gained only `+4`, then lost `-20` by `@2000` and introduced an entry timeout.
- So the remaining warehouse gap is not solved by simply composing the current
  continuation path with the current fresh-handoff builder.

Decision:

- Revert continuation-overlay behavior from code.
- Keep only the builder diagnostics added earlier in this round.
- Stop spending warehouse iterations on continuation composition. The next
  warehouse rewrite should move further upstream into first-episode frontier
  construction itself, especially how unopened requester chains become
  frontier-ready before continuation or admission logic even matters.

## Warehouse Opened-Chain Priority Probe 2026-04-24

The next builder-side probe tried a narrower upstream intervention: in the
warehouse early bounded phase, boost task priority for opened but non-final
requester chains that are already close to their next task leg.

The reasoning was simple:

- current diagnostics show `direct_opened_bypass = 0`
- almost all early handoff-ready cases are still trivial final-leg bypasses
- maybe the missing supply comes from opened chains not reaching the next
  frontier cell quickly enough in the first two bounded episodes

This probe changed only `large_instance_task_frontier_info(...)` priority
scoring. It did not touch handoff admission, continuation, or trim rules.

Validation root:

- `local/benchmarks/warehouse_huge_opened_frontier_close_boost_20260424/probe_1000`

Reference retained builder baseline:

- `@1000 = 3472`

Result:

| Variant | Tasks @1000 | Delta |
|---|---:|---:|
| retained builder baseline | 3472 | reference |
| opened-chain close priority boost | 3471 | `-1` |

Key diagnostics:

- `frontier_ready: 97 -> 99`
- `proposals/admitted: 17/17 -> 19/19`
- `forward: 2847 -> 2804`

Interpretation:

- The priority boost did move the intended upstream counters: a few more
  opened-chain cases reached the handoff-ready path.
- But those extra ready/proposal counts did not convert into better throughput.
  The run lost more forward movement than it gained from the extra proposals.
- That means the current bottleneck is not "opened non-final chains are ranked
  too low" in isolation.

Decision:

- Revert the opened-chain priority boost from code.
- Keep the warehouse conclusion unchanged: the next structural rewrite has to
  modify frontier construction itself, not just raise the score of one
  requester subset inside the current builder.

## Warehouse Opened-Next Alignment Probe 2026-04-24

The next builder-side probe tested a more direct frontier-construction change:
for opened, non-final warehouse task chains that are already near their next
task location, align the frontier goal to `task.idx_next_loc` immediately
instead of leaving the candidate on the default `env.goal_locations` target.

This was intentionally more structural than the earlier priority-only probe:

- no admission changes
- no continuation changes
- no score boost
- only change the frontier goal that the early bounded planner sees

Validation root:

- `local/benchmarks/warehouse_huge_opened_next_alignment_20260424/probe_1000`

Reference retained builder baseline:

- `@1000 = 3472`

Result:

| Variant | Tasks @1000 | Delta |
|---|---:|---:|
| retained builder baseline | 3472 | reference |
| opened-next alignment | 3462 | `-10` |

Key diagnostics:

- `frontier_ready: 97 -> 72`
- `proposals/admitted: 17/17 -> 8/8`
- `direct_final_leg_bypass: 80 -> 64`
- `optimistic_reused: 116 -> 68`
- `numEntryTimeouts: 0 -> 3`

Interpretation:

- This is a strong negative result. Aligning opened chains to the next task leg
  too early does not help them mature into better handoff supply.
- It instead cannibalizes the stronger current regime: fewer ready cases, fewer
  proposals, fewer bypasses, and more entry timeouts.
- So the next frontier-construction rewrite should not be framed as "pull
  opened chains onto next_location earlier" in isolation.

Decision:

- Revert opened-next alignment from code.
- Keep the warehouse diagnosis unchanged: the missing gain is upstream of
  simple opened-chain alignment and requires a richer construction rule.

## Warehouse Opened-Lookahead Frontier Probe 2026-04-24

The next builder-side probe tested a more aggressive frontier-construction
variant for opened warehouse chains:

- keep the current handoff admission path
- but for opened, non-final chains that are close to their current
  `task.idx_next_loc`, pre-set the frontier goal to `task.idx_next_loc + 1`
- preserve handoff readiness at arrival by explicitly allowing this
  lookahead-goal shape through the boundary check

This was meant to answer a sharper question than the previous probes:

- not "should opened chains be prioritized more?"
- not "should opened chains stay on next_location?"
- but "can the builder safely pre-construct one-step-future frontier goals for
  opened chains before they actually arrive?"

Validation root:

- `local/benchmarks/warehouse_huge_opened_lookahead_20260424/probe_1000`

Reference retained builder baseline:

- `@1000 = 3472`

Result:

| Variant | Tasks @1000 | Delta |
|---|---:|---:|
| retained builder baseline | 3472 | reference |
| opened-lookahead frontier | 3446 | `-26` |

Key diagnostics:

- `frontier_ready: 97 -> 95`
- `proposals/admitted: 17/17 -> 16/16`
- `direct_final_leg_bypass: 80 -> 79`
- `optimistic_reused: 116 -> 112`
- `forward: 2847 -> 2833`
- `numEntryTimeouts: 0 -> 1`

Interpretation:

- This is another clear negative. Even with explicit boundary handling, the
  lookahead frontier weakens the stronger retained builder regime.
- The failure mode is not as catastrophic as opened-next alignment, but it is
  still the same direction: fewer ready/proposal/bypass events and worse
  throughput.
- So the next rewrite should not be "pre-advance opened chains by one target
  leg" either.

Decision:

- Revert opened-lookahead frontier behavior from code.
- Keep the warehouse conclusion unchanged: first-episode frontier construction
  still needs a richer upstream rule than opened-chain target retiming.

## Warehouse Proactive-Rebuild Frontier Probe 2026-04-24

The next frontier-construction probe asked whether proactive requester
corridors were simply arriving too late to influence the current step's
builder. The change was intentionally narrow:

- keep the retained frontier builder unchanged
- keep proactive requester corridor seeding enabled
- but if same-step proactive corridors were created after the initial trim,
  rebuild the frontier once in the same bounded-planner step before local PIBT

This was meant to test one specific theory:

- maybe proactive corridor signals are valid
- but currently they only appear after frontier collection, so the builder
  never gets to react to them in the same step

Validation root:

- `local/benchmarks/warehouse_huge_proactive_rebuild_20260424/probe_1000`

Reference retained builder baseline:

- `@1000 = 3472`

Result:

| Variant | Tasks @1000 | Delta |
|---|---:|---:|
| retained builder baseline | 3472 | reference |
| proactive corridor same-step rebuild | 3456 | `-16` |

Key diagnostics:

- `proactive_requester_corridors = 0`
- `frontier_ready = 97`
- `proposals/admitted = 17/17`
- `forward: 2847 -> 2849`
- `numEntryTimeouts: 0 -> 1`

Interpretation:

- This probe falsified the underlying theory cleanly.
- The same-step rebuild path did not unlock any useful proactive corridor
  signal because no proactive requester corridors were created in the first
  place on this proxy.
- Since the rebuild trigger never produced meaningful builder input, the extra
  churn only added noise and a timeout without creating a new frontier source.

Decision:

- Revert same-step proactive frontier rebuild from code.
- Keep the warehouse conclusion unchanged: the missing first-episode gain is
  upstream of proactive corridor reuse as currently implemented.

## Warehouse Unopened-Nonfinal Taxonomy 2026-04-24

To stop guessing at the warehouse builder, I extended the retained
`task_frontier_handoff` diagnostics with an explicit unopened/non-final
requester taxonomy. The new counters track:

- unopened, non-final requesters seen by the builder
- how many are already `close_to_next`
- how many are still not at the current `next_location`
- how many actually become `frontier_ready`
- subgroup-specific staged-slack / system-ETA blocks
- subgroup-specific proposal / admission counts

Validation roots:

- `local/benchmarks/warehouse_huge_unopened_taxonomy_20260424/source_default_1000`
- `local/benchmarks/warehouse_huge_unopened_taxonomy_20260424/source_default_2000`

Results:

| Metric | `@1000` | `@2000` |
|---|---:|---:|
| tasks | 3468 | 8091 |
| entry timeouts | 0 | 1 |
| huge bounded invocations | 2 | 2 |
| unopened/non-final requesters | 26045 | 23740 |
| unopened/non-final `close_to_next` | 2889 | 2662 |
| unopened/non-final `not_at_next` | 1138 | 432 |
| unopened/non-final `frontier_ready` | 17 | 8 |
| unopened/non-final blocked by staged slack | 0 | 0 |
| unopened/non-final blocked by system ETA | 0 | 0 |
| unopened/non-final proposals/admitted | 17 / 17 | 8 / 8 |

Interpretation:

- The retained warehouse builder is not primarily losing supply to
  `staged_slack`, `system_eta`, or proposal budget.
- A large unopened/non-final population reaches the `close_to_next` bucket,
  but almost none of it converts into `frontier_ready`.
- So the next warehouse rewrite should focus on how first-episode builder
  logic constructs requester state before the handoff boundary, not on
  proposal trimming, proposal budget, or post-generation ranking.

Decision:

- Keep the new taxonomy diagnostics in code.
- Use them as the next decision point for warehouse builder changes.

## Warehouse Unopened-Close Priority Probe 2026-04-24

Using the taxonomy above, I tested one narrow active-set hypothesis:

- keep the retained builder behavior unchanged
- do not alter goal construction or handoff admission
- only boost trim/local frontier priority for requesters that are:
  - unopened
  - non-final
  - `close_to_next`
  - still not at `next_location`

Validation root:

- `local/benchmarks/warehouse_huge_unopened_close_boost_20260424/source_default_1000`

Reference taxonomy baseline:

- `@1000 = 3468`

Result:

| Variant | Tasks @1000 | Delta |
|---|---:|---:|
| taxonomy baseline | 3468 | reference |
| unopened-close priority boost | 3461 | `-7` |

Key diagnostics:

- `forward: 2744 -> 2709`
- `frontier_ready: 97 -> 72`
- `proposals/admitted: 17/17 -> 8/8`
- unopened/non-final `close_to_next: 2889 -> 2662`
- unopened/non-final `frontier_ready: 17 -> 8`

Interpretation:

- This is the wrong control point.
- Pulling these requesters harder through trim/local priority does not help
  them mature into frontier sources; it suppresses the stronger retained
  regime and cuts both proposal supply and throughput.
- So the warehouse gap is not "close requesters are not kept active enough by
  trim". The real gap is earlier: how first-episode requester state is
  constructed before trim ever sees it.

Decision:

- Revert unopened-close priority boost from code.
- Keep the taxonomy conclusion: the next warehouse step should target
  requester-state construction, not active-set priority.

## Warehouse Unopened-One-Step Priority Probe 2026-04-24

After the taxonomy run showed that the broad `close_to_next` bucket was too
coarse, I tested the narrowest active-set variant that still looked
plausible:

- keep builder goals and handoff admission unchanged
- keep trim logic unchanged except for frontier priority
- only boost requesters that are:
  - unopened
  - non-final
  - exactly one step away from `next_location`

Validation roots:

- `local/benchmarks/warehouse_huge_unopened_onestep_boost_20260424/source_default_1000`
- `local/benchmarks/warehouse_huge_unopened_onestep_boost_20260424/source_default_2000`
- `local/benchmarks/warehouse_huge_unopened_onestep_boost_20260424/source_default_5000`

Results:

| Variant | `@1000` | `@2000` | `@5000` |
|---|---:|---:|---:|
| current taxonomy baseline | 3468 | 8091 | reference `22099` |
| unopened-one-step priority boost | 3472 | 8139 | 22042 |
| delta | `+4` | `+48` | `-57` vs retained long reference |

Supporting diagnostics:

- `@1000`
  - `forward: 2744 -> 2764`
  - `frontier_ready: 97 -> 97`
  - `proposals/admitted: 17/17 -> 17/17`
- `@2000`
  - `forward: 2757 -> 2761`
  - `frontier_ready: 72 -> 97`
  - `proposals/admitted: 8/8 -> 17/17`
- `@5000`
  - `forward = 2767`
  - `frontier_ready = 72`
  - `proposals/admitted = 8/8`

Interpretation:

- This candidate is more promising than the earlier broad `close_to_next`
  boost. It can restore the stronger short/mid-run handoff-supply regime.
- But it still fails the real acceptance bar: long-run throughput does not
  hold and drops below the retained warehouse reference.
- So active-set retention by itself is still not the correct control point,
  even for the narrow `distance_to_next == 1` subgroup.

Decision:

- Revert unopened-one-step priority boost from code.
- Keep the warehouse diagnosis unchanged: the next step must modify requester
  state construction before trim/local priority, not after it.

## Warehouse Unopened-One-Step Local-PIBT Probe 2026-04-24

To separate active-set retention from local conflict resolution, I tried one
more narrow warehouse probe:

- keep trim unchanged
- keep frontier goals unchanged
- keep handoff admission unchanged
- only boost local PIBT ordering for unopened, non-final requesters that are
  exactly one step away from `next_location`

Validation root:

- `local/benchmarks/warehouse_huge_unopened_onestep_localpibt_20260424/source_default_1000`

Reference taxonomy baseline:

- `@1000 = 3468`

Result:

| Variant | Tasks @1000 | Delta |
|---|---:|---:|
| taxonomy baseline | 3468 | reference |
| unopened-one-step local PIBT boost | 3452 | `-16` |

Interpretation:

- This is worse than the narrow trim-priority probe.
- So even the most conservative local ordering tweak is still not the right
  lever.
- The warehouse gap is upstream of both trim retention and local PIBT order.

Decision:

- Revert unopened-one-step local PIBT boost from code.
- Keep the next-step plan unchanged: modify requester-state construction, not
  active-set priority or local PIBT ordering.

## Warehouse Unopened-Nonfinal Defer-`distance>1` Probe 2026-04-24

The next builder-side probe finally moved to a stricter requester-state
construction rule:

- keep handoff admission unchanged
- keep local PIBT unchanged
- but in the warehouse relaxed early phase, defer unopened, non-final
  requesters from frontier construction whenever `distance_to_next > 1`

This was meant to test the strongest version of the current hypothesis:

- maybe the frontier is polluted mainly by unopened requesters that are still
  too early in their chain
- so construction should explicitly exclude them rather than just giving
  higher priority to the near-boundary subgroup

Validation root:

- `local/benchmarks/warehouse_huge_unopened_defer_gt1_20260424/source_default_1000`

Reference taxonomy baseline:

- `@1000 = 3468`

Result:

| Variant | Tasks @1000 | Delta |
|---|---:|---:|
| taxonomy baseline | 3468 | reference |
| defer unopened/non-final `distance>1` | 3457 | `-11` |

Key diagnostics:

- `selected: 4096 -> 96`
- `continuation_actions: 201 -> 80`
- `yield_success_probes: 8 -> 0`
- `numEntryTimeouts: 0 -> 2`

Interpretation:

- This is too aggressive. The construction rule collapses the retained
  warehouse regime instead of denoising it.
- So the next warehouse rewrite should not exclude the whole
  `distance_to_next > 1` subgroup from frontier construction.
- The right split is finer than a simple near-vs-not-near distance gate.

Decision:

- Revert the defer-`distance>1` construction rule from code.
- Keep the warehouse plan unchanged: requester-state construction still needs
  a richer multi-bucket split than a single distance threshold.

## Warehouse Unopened-One-Step First-Episode Priority Probe 2026-04-24

I then revisited the only warehouse candidate that had shown clean short and
mid-run signal, but narrowed its scope to the first bounded episode only:

- keep builder goals unchanged
- keep handoff admission unchanged
- keep the candidate restricted to unopened, non-final requesters that are
  exactly one step away from `next_location`
- but only apply the priority boost while `observed_timestep <= 1`

This was meant to test whether the earlier long-run regression came from the
candidate itself or from leaving it active across too much of the warehouse
relaxed phase.

Validation roots:

- `local/benchmarks/warehouse_huge_unopened_onestep_first_episode_20260424/source_default_1000`
- `local/benchmarks/warehouse_huge_unopened_onestep_first_episode_20260424/source_default_2000`

Results:

| Variant | `@1000` | `@2000` |
|---|---:|---:|
| taxonomy baseline | 3468 | 8091 |
| first-episode one-step priority boost | 3477 | 7741 |
| delta | `+9` | `-350` |

Key diagnostics:

- `@1000`
  - small positive gain, no timeout regression
- `@2000`
  - `numEntryTimeouts: 1 -> 11`
  - throughput collapses despite the narrower scope

Interpretation:

- The positive short-run signal is not robust.
- Even when the scope is cut to the first bounded episode, this priority rule
  destabilizes the mid-run warehouse planner.
- So the warehouse gap is not recoverable through another narrower variant of
  "boost one-step unopened requesters".

Decision:

- Revert first-episode one-step priority boost from code.
- Stop pursuing warehouse priority-only variants and keep the next-step plan
  focused on true requester-state construction.

## Warehouse Unopened-One-Step Future-Leg Goal Probe 2026-04-24

The next warehouse construction probe finally changed frontier goals instead of
priorities:

- keep handoff admission unchanged
- keep trim unchanged
- keep local PIBT unchanged
- but for unopened, non-final requesters that are exactly one step away from
  pickup, and only in the first bounded episode, pre-set the frontier goal to
  the next leg when the pickup lies exactly on the shortest path to that next
  leg

This was the narrowest real "future-leg builder" version of the plan.

Validation root:

- `local/benchmarks/warehouse_huge_unopened_onestep_future_leg_20260424/source_default_1000`

Reference taxonomy baseline:

- `@1000 = 3468`

Result:

| Variant | Tasks @1000 | Delta |
|---|---:|---:|
| taxonomy baseline | 3468 | reference |
| unopened-one-step future-leg goal | 3455 | `-13` |

Key diagnostics:

- `continuation_actions: 201 -> 192`
- `numEntryTimeouts: 0 -> 1`

Interpretation:

- Even this narrow future-leg construction rule is not helping.
- The degradation shows up before any long-run checkpoint is needed, so there
  is no reason to continue this line to `@2000/@5000`.
- That means the warehouse gap is not fixed by simply pre-advancing the goal
  of the narrow one-step subgroup either.

Decision:

- Revert unopened-one-step future-leg goal construction from code.
- Keep the warehouse plan unchanged: the next rewrite needs a richer
  requester-state split than either priority tuning or one-step future-goal
  preconstruction.

## Warehouse Unopened-One-Step Reserve Probe 2026-04-24

After the one-step priority variants failed at long checkpoints, I tested a
true multi-bucket construction rule in the trimmer instead of another scalar
priority boost.

Rule:

- keep the retained warehouse builder, goals, and handoff admission unchanged
- only change `trim_large_instance_frontier(...)`
- during the first relaxed warehouse bounded episode, reserve part of the
  active frontier budget for candidates that are:
  - not already handoff candidates
  - assigned
  - unopened (`next_index == 0`)
  - non-final
  - exactly one step away from `next_location`
- the current reserve budget is `64`
- the rest of the frontier still uses the existing deferred-handoff-aware
  comparator

Validation roots:

- `local/benchmarks/warehouse_huge_unopened_onestep_reserve_20260424/source_default_1000`
- `local/benchmarks/warehouse_huge_unopened_onestep_reserve_20260424/source_default_2000`
- `local/benchmarks/warehouse_huge_unopened_onestep_reserve_20260424/source_default_5000_baseline`
- `local/benchmarks/warehouse_huge_unopened_onestep_reserve_20260424/source_default_5000_reserve`

Results:

| Variant | `@1000` | `@2000` | `@5000` |
|---|---:|---:|---:|
| taxonomy baseline | 3468 | 8091 | 22028 |
| unopened-one-step reserve | 3470 | 8107 | 22045 |
| delta | `+2` | `+16` | `+17` |

Key diagnostics:

- `@1000`
  - `forward: 2744 -> 2692`
  - `frontier_ready: 97 -> 97`
  - `proposals/admitted: 17/17 -> 17/17`
  - `numEntryTimeouts: 0 -> 0`
- `@2000`
  - `frontier_ready: 72 -> 89`
  - `proposals/admitted: 8/8 -> 17/17`
  - `continuation_actions: 136 -> 169`
  - `optimistic_reused: 68 -> 84`
  - `direct_final_leg_bypass: 64 -> 72`
  - `numEntryTimeouts: 1 -> 0`
- `@5000`
  - `numTaskFinished: 22028 -> 22045`
  - `numEntryTimeouts: 1 -> 0`
  - `frontier_ready: 97 -> 56`
  - `proposals/admitted: 17/17 -> 0/0`
  - `continuation_actions: 201 -> 120`

Interpretation:

- This is the first warehouse multi-bucket rule in this round that stays
  positive across `1000/2000/5000`.
- The gain is small, so this is not the missing warehouse rewrite by itself.
- But unlike the earlier one-step priority variants, it does not trade
  mid/long-run throughput for a short-horizon spike.
- The `@2000` counters are the strongest signal: the reserve actually restores
  proposal supply and clears the timeout regression.
- The `@5000` profile shifts to a different regime with fewer continuation and
  proposal events, so the retained benefit should be treated as modest rather
  than fully explained.

Decision:

- Keep unopened-one-step reserve in code as the current retained warehouse
  builder improvement.
- Keep the next-step warehouse plan unchanged: continue moving toward richer
  requester-state construction, because this reserve rule is a stabilizer, not
  a full fix.

## Warehouse Unopened-Multi-Bucket Reserve Probe 2026-04-24

After the retained `one-step reserve` survived `1000/2000/5000`, I tried the
next obvious extension: turn it into a true three-bucket trim rule instead of
only reserving one narrow subgroup.

Rule:

- keep the retained `one-step reserve` bucket at `64`
- add a second reserved bucket for unopened, non-final, non-handoff
  candidates that are still `close_to_next` but not one step away
- give that second bucket a reserve budget of `24`
- leave everything else in the normal deferred-handoff-aware bucket

Validation roots:

- `local/benchmarks/warehouse_huge_unopened_multibucket_20260424/source_default_1000`
- `local/benchmarks/warehouse_huge_unopened_multibucket_20260424/source_default_2000`

Reference retained one-step reserve:

- `@1000 = 3470`
- `@2000 = 8107`

Results:

| Variant | `@1000` | `@2000` |
|---|---:|---:|
| taxonomy baseline | 3468 | 8091 |
| retained one-step reserve | 3470 | 8107 |
| multi-bucket reserve | 3468 | 8071 |
| delta vs retained one-step reserve | `-2` | `-36` |

Key diagnostics:

- `@1000`
  - `forward: 2692 -> 2553`
  - `frontier_ready: 97 -> 40`
  - `proposals/admitted: 17/17 -> 8/8`
  - `continuation_actions: 201 -> 72`
- `@2000`
  - `forward: 2752 -> 2447`
  - `frontier_ready: 89 -> 40`
  - `proposals/admitted: 17/17 -> 8/8`
  - `continuation_actions: 169 -> 72`
  - `numEntryTimeouts: 0 -> 5`

Interpretation:

- This is not a noisy sidegrade. The extra close-range bucket collapses the
  stronger one-step reserve regime almost back to the old taxonomy baseline.
- The failure mode is structural: the second reserve bucket suppresses both
  continuation production and fresh-handoff supply.
- So the next warehouse split should not be implemented as "one-step bucket +
  close-rest bucket" inside trim.

Decision:

- Revert multi-bucket reserve from code.
- Keep only the retained one-step reserve.
- The next warehouse rewrite still needs a richer requester-state construction
  rule upstream of trim, not a wider trim-level reserve taxonomy.

## Warehouse Unopened-Close-Rest Noncritical Probe 2026-04-24

After the trim-level multi-bucket split failed, I moved the split one level
upstream and tested a builder-side classification change instead of another
trim taxonomy.

Rule:

- keep the retained `one-step reserve`
- do not change goals
- do not change handoff admission
- but in the warehouse early bounded relaxed phase, mark unopened, non-final,
  `close_to_next` requesters with `distance_to_next > 1` as non-critical
  instead of critical

The intent was to check whether the current builder was simply over-labeling
close-rest requesters as critical and diluting the effective focus of the
first two bounded episodes.

Validation roots:

- `local/benchmarks/warehouse_huge_unopened_close_rest_noncritical_20260424/source_default_1000`
- `local/benchmarks/warehouse_huge_unopened_close_rest_noncritical_20260424/source_default_2000`
- `local/benchmarks/warehouse_huge_unopened_close_rest_noncritical_20260424/source_default_5000`

Reference retained one-step reserve:

- `@1000 = 3470`
- `@2000 = 8107`
- `@5000 = 22045`

Results:

| Variant | `@1000` | `@2000` | `@5000` |
|---|---:|---:|---:|
| retained one-step reserve | 3470 | 8107 | 22045 |
| close-rest noncritical | 3471 | 8129 | 22044 |
| delta | `+1` | `+22` | `-1` |

Key diagnostics:

- `@1000`
  - `critical_requesters: 2825 -> 419`
  - `forward: 2692 -> 2752`
  - `proposals/admitted: 17/17 -> 17/17`
- `@2000`
  - `critical_requesters: 2849 -> 419`
  - `forward: 2752 -> 2740`
  - `proposals/admitted: 17/17 -> 17/17`
  - `numEntryTimeouts: 0 -> 0`
- `@5000`
  - `critical_requesters: 2394 -> 379`
  - `forward: 2702 -> 2766`
  - `proposals/admitted: 0/0 -> 17/17`
  - `numEntryTimeouts: 0 -> 1`

Interpretation:

- The builder-side classification split is directionally cleaner than the
  failed trim-level close-rest reserve.
- It sharply reduces critical-requester pressure and keeps proposal supply alive
  deeper into the run.
- But it still does not improve the acceptance metric that matters: the
  retained long checkpoint is effectively unchanged and slightly worse
  (`22045 -> 22044`) with timeout behavior regressing back to `1`.

Decision:

- Revert close-rest noncritical classification from code.
- Keep only the retained one-step reserve.
- The next warehouse rewrite still needs a real requester-state construction
  change, not just a different critical/non-critical label for the current
  close-rest subgroup.

## Warehouse Unopened-Close-Rest Budget-Exempt Probe 2026-04-24

After the builder-side `close-rest noncritical` probe, I tested an even
lighter variant: keep `info.critical` unchanged, but exempt the same
close-rest unopened subgroup from the dynamic fresh-handoff budget count.

Rule:

- keep the retained `one-step reserve`
- do not change goals
- do not change `info.critical`
- but in the warehouse early bounded relaxed phase, do not count unopened,
  non-final, `close_to_next`, `distance_to_next > 1` requesters into
  `critical_requesters` when computing the dynamic fresh-handoff budget

The intent was to check whether the builder classification was already
reasonable and only the budget accounting was too pessimistic.

Validation roots:

- `local/benchmarks/warehouse_huge_unopened_close_rest_budget_exempt_20260424/source_default_1000`
- `local/benchmarks/warehouse_huge_unopened_close_rest_budget_exempt_20260424/source_default_2000`

Reference retained one-step reserve:

- `@1000 = 3470`
- `@2000 = 8107`

Results:

| Variant | `@1000` | `@2000` |
|---|---:|---:|
| retained one-step reserve | 3470 | 8107 |
| close-rest budget-exempt | 3467 | 8078 |
| delta | `-3` | `-29` |

Key diagnostics:

- `@1000`
  - `critical_requesters: 2825 -> 451`
  - `forward: 2692 -> 2755`
  - `proposals/admitted: 17/17 -> 17/17`
  - `continuation_actions: 201 -> 201`
  - `numEntryTimeouts: 0 -> 1`
- `@2000`
  - `critical_requesters: 2849 -> 300`
  - `forward: 2752 -> 2828`
  - `proposals/admitted: 17/17 -> 0/0`
  - `continuation_actions: 169 -> 120`
  - `noncritical_yield_skips: 36 -> 121`
  - `numEntryTimeouts: 0 -> 0`

Interpretation:

- Decoupling the budget count from close-rest requester volume is not the fix.
- The budget is not merely too small; removing these requesters from the count
  collapses fresh-handoff supply by `@2000` even though raw forward motion
  rises.
- This again points to a requester-state construction problem upstream of
  budgeting, not a budget-accounting bug.

Decision:

- Revert the budget-exempt probe from code.
- Keep the retained `one-step reserve` baseline.
- Stop rewiring `critical_requesters` accounting and move the next warehouse
  iteration further upstream into a dedicated unopened-requester builder lane.

## Warehouse Unopened-One-Step Current-Target Probe 2026-04-24

The next warehouse probe finally tested an explicit unopened-requester builder
lane, but still kept it narrow:

- keep the retained `one-step reserve`
- do not touch future-leg routing
- do not touch handoff admission or dynamic budget
- but in the warehouse early bounded phase, if an unopened, non-final
  requester is exactly one step away from `next_location`, explicitly align its
  frontier goal to the current `next_location`

This was meant to test the most conservative form of "dedicated unopened
builder lane": preserve current target earlier, without preconstructing future
legs.

Validation root:

- `local/benchmarks/warehouse_huge_unopened_onestep_current_target_20260424/source_default_1000`

Reference retained one-step reserve:

- `@1000 = 3470`

Result:

| Variant | `@1000` |
|---|---:|
| retained one-step reserve | 3470 |
| one-step current-target | 3455 |
| delta | `-15` |

Key diagnostics:

- `forward: 2692 -> 2794`
- `frontier_ready: 97 -> 72`
- `proposals/admitted: 17/17 -> 8/8`
- `continuation_actions: 201 -> 136`
- `numEntryTimeouts: 0 -> 0`

Interpretation:

- This is another clear negative.
- Explicitly forcing the one-step unopened subgroup onto the current
  `next_location` goal reduces the stronger retained regime instead of helping
  it mature into more handoff-ready supply.
- So the next warehouse rewrite should not be framed as "preserve current
  target earlier" for the one-step subgroup either.

Decision:

- Revert the one-step current-target builder lane from code.
- Keep only the retained `one-step reserve` baseline plus diagnostics.
- The next warehouse iteration still needs a richer unopened-requester
  construction split than any single-subgroup goal override.

## Warehouse Unopened-Close-Rest First-Episode Noncritical Probe 2026-04-24

The next warehouse probe retried the earlier `close-rest noncritical` idea, but
scoped it down to the first bounded episode only.

Rule:

- keep the retained `one-step reserve`
- do not change goals
- do not change handoff admission or dynamic budget
- but only at `observed_timestep <= 1`, mark unopened, non-final,
  `close_to_next`, `distance_to_next > 1` requesters as non-critical

The intent was narrow: the earlier all-early-phase version was nearly neutral
on long horizon (`22045 -> 22044`), so this checks whether the downside was
coming from staying on for too long rather than from the classification itself.

Validation root:

- `local/benchmarks/warehouse_huge_close_rest_first_episode_noncritical_20260424/source_default_1000`

Reference retained one-step reserve:

- `@1000 = 3470`

Result:

| Variant | `@1000` |
|---|---:|
| retained one-step reserve | 3470 |
| close-rest first-episode noncritical | 3459 |
| delta | `-11` |

Key diagnostics:

- `critical_requesters: 2825 -> 419`
- `frontier_ready: 97 -> 97`
- `proposals/admitted: 17/17 -> 17/17`
- `continuation_actions: 201 -> 173`
- `forward: 2692 -> 2812`
- `numEntryTimeouts: 0 -> 0`

Interpretation:

- Scoping the classification to the first episode does not save it.
- The change still weakens the retained warehouse regime even though proposal
  supply remains alive.
- This again argues against more `critical/non-critical` rewiring for the
  close-rest subgroup.

Decision:

- Revert the first-episode noncritical probe from code.
- Keep the retained `one-step reserve` baseline.
- Stop spending warehouse iterations on close-rest critical-label variants.

## Warehouse Unopened-One-Step Proactive-Corridor Probe 2026-04-24

The next structural probe moved to the proactive corridor path instead of the
builder labels.

Rule:

- keep the retained `one-step reserve`
- do not change trim, goals, or handoff admission
- but in the first bounded episode, allow `unopened + non-final +
  distance_to_next == 1` requesters into the proactive requester corridor
  candidate pool

The motivation was simple: previous proactive rebuild probes always showed
`proactive_requester_corridors = 0`, but that path only considered final-leg
opened requesters. This probe asked whether the missing early warehouse supply
could come from widening the corridor candidate family itself.

Validation root:

- `local/benchmarks/warehouse_huge_unopened_onestep_proactive_corridor_20260424/source_default_1000`

Reference retained one-step reserve:

- `@1000 = 3470`

Result:

| Variant | `@1000` |
|---|---:|
| retained one-step reserve | 3470 |
| unopened-one-step proactive corridor | 3464 |
| delta | `-6` |

Key diagnostics:

- `proactive_requester_candidates: 0 -> 0`
- `proactive_requester_corridors: 0 -> 0`
- `frontier_ready: 97 -> 89`
- `proposals/admitted: 17/17 -> 17/17`
- `continuation_actions: 201 -> 169`

Interpretation:

- This falsifies the widened-corridor idea cleanly.
- The candidate-family expansion did not create any proactive corridor signal at
  all on this proxy.
- It only weakened the retained builder regime, so proactive requester
  corridors are still not the next warehouse lever.

Decision:

- Revert the unopened-one-step proactive corridor probe from code.
- Keep the retained `one-step reserve` baseline.
- Stop spending warehouse iterations on proactive-corridor variants for
  unopened requesters.

## Warehouse Unopened-Far Cap Probe 2026-04-24

After the proactive-corridor line failed long, I went back to the taxonomy and
tested a stricter trim-side split that still avoids touching goals,
continuation composition, or critical labels.

Rule:

- keep the retained `one-step reserve`
- in the same early huge-warehouse relaxed phase, add a cap for
  `unopened + non-final + not close_to_next` candidates
- leave `one-step` reserved, keep `close-rest` in the normal bucket, and only
  limit the truly far unopened subgroup
- default cap used in the probe: `active_cap / 8`

Validation roots:

- `local/benchmarks/warehouse_huge_unopened_far_cap_20260424/source_default_1000`
- `local/benchmarks/warehouse_huge_unopened_far_cap_20260424/source_default_2000`
- `local/benchmarks/warehouse_huge_unopened_far_cap_20260424/source_default_5000`

Reference retained one-step reserve:

- `@1000 = 3470`
- `@2000 = 8107`
- `@5000 = 22045`

Results:

| Variant | `@1000` | `@2000` | `@5000` |
|---|---:|---:|---:|
| retained one-step reserve | 3470 | 8107 | 22045 |
| unopened-far cap | 3481 | 8117 | 22060 |
| delta | `+11` | `+10` | `+15` |

Key diagnostics:

- `@1000`
  - `forward: 2692 -> 2773`
  - `frontier_ready: 97 -> 89`
  - `proposals/admitted: 17/17 -> 17/17`
  - `continuation_actions: 169 -> 169`
  - `numEntryTimeouts: 0 -> 0`
- `@2000`
  - `forward: 2752 -> 2723`
  - `frontier_ready: 89 -> 97`
  - `proposals/admitted: 17/17 -> 17/17`
  - `continuation_actions: 169 -> 201`
  - `numEntryTimeouts: 0 -> 0`
- `@5000`
  - `numTaskFinished: 22045 -> 22060`
  - `numEntryTimeouts: 0 -> 3`

Interpretation:

- This is the first post-reserve warehouse split that stays positive at all
  three checkpoints without touching builder-side labels or goal construction.
- The useful boundary is not `one-step vs close-rest`; that split already
  failed. The useful boundary is `one-step reserved + far unopened capped`.
- The gain is still moderate and the `@5000` timeout count regresses from `0`
  to `3`, so this is not a finished warehouse rewrite. But unlike the earlier
  `close-rest` probes, it does improve the acceptance metric that matters.

Default wiring check:

- `local/benchmarks/warehouse_huge_unopened_far_cap_20260424/source_default_postpatch_1000_rerun`
- after making `one-step reserve` and `far cap` default-on inside the huge
  warehouse early relaxed phase, a no-probe-env rerun reached `3474`
- this is below the env-forced `3481` run, but the diagnostic shape matches
  the retained signal:
  - `proposals/admitted = 20/20`
  - `continuation_actions = 207`
  - `numEntryTimeouts = 0`
- treat that difference as single-run variance, not a routing mismatch

Decision:

- Keep unopened-one-step reserve and unopened-far cap in code for the huge
  warehouse early bounded path.
- Keep the next warehouse plan unchanged: move the next iteration upstream into
  real requester-state construction, because this trim-side split is a useful
  stabilizer, not the final frontier-builder rewrite.

## Warehouse Unopened-Far Frontier Pre-Cap Probe 2026-04-24

After the trim-side `far cap` stayed positive, I tested whether moving the same
split one level upstream would help further: instead of only limiting far
unopened requesters during trim, pre-cap them directly inside
`collect_active_frontier(...)` before trim, local PIBT, or any other downstream
selection step.

Rule:

- keep the retained `one-step reserve + far cap`
- add a builder-side cap for
  `unopened + non-final + not close_to_next + non-handoff`
- apply it only in the first warehouse relaxed bounded episode
- keep the cap size aligned with the trim-side setting (`active_cap / 8`)

Validation root:

- `local/benchmarks/warehouse_huge_unopened_far_frontier_cap_20260424/source_default_1000`

Reference retained source-default after far-cap defaulting:

- `@1000 = 3474`

Result:

| Variant | `@1000` | Delta |
|---|---:|---:|
| retained source-default | 3474 | reference |
| far frontier pre-cap | 3463 | `-11` |

Key diagnostics:

- `forward: 2818 -> 2742`
- `frontier_ready: 100 -> 97`
- `proposals/admitted: 20/20 -> 17/17`
- `continuation_actions: 207 -> 201`
- `numEntryTimeouts: 0 -> 0`

Interpretation:

- The trim-side split is useful, but moving the same restriction upstream into
  frontier construction is not.
- Pre-capping far unopened candidates at builder entry reduces both proposal
  supply and continuation production, and the net throughput drops
  immediately.
- So the right control point remains trim, not `collect_active_frontier(...)`
  filtering.

Decision:

- Revert the far-frontier pre-cap probe from code.
- Keep the retained `one-step reserve + far cap`.
- Do not continue chasing builder-side pre-cap variants of the same split; the
  next warehouse iteration should target a different requester-state lane, not
  an earlier copy of the trim rule.

## Warehouse Unopened-Far Optimistic-Reuse Disable Probe 2026-04-24

The next requester-state probe targeted a different control point from trim or
frontier pre-cap: optimistic handoff carryover reuse.

Rule:

- keep the retained `one-step reserve + far cap`
- but in the first warehouse relaxed bounded episode, suppress optimistic
  handoff reuse only for `unopened + non-final + not close_to_next`
  requesters
- leave fresh handoff proposals, direct bypass, and trim unchanged

Validation roots:

- `local/benchmarks/warehouse_huge_unopened_far_opt_reuse_disable_20260424/source_default_1000`
- `local/benchmarks/warehouse_huge_unopened_far_opt_reuse_disable_20260424/source_default_2000`

Reference retained source-default:

- `@1000 = 3474`
- `@2000 = 8117`

Results:

| Variant | `@1000` | `@2000` |
|---|---:|---:|
| retained source-default | 3474 | 8117 |
| disable far optimistic reuse | 3475 | 8089 |
| delta | `+1` | `-28` |

Key diagnostics:

- `@1000`
  - `forward: 2818 -> 2727`
  - `proposals/admitted: 20/20 -> 17/17`
  - `continuation_actions: 207 -> 201`
  - `optimistic_reused: 119 -> 116`
- `@2000`
  - `forward: 2723 -> 2727`
  - `frontier_ready: 97 -> 72`
  - `proposals/admitted: 17/17 -> 8/8`
  - `continuation_actions: 201 -> 136`
  - `optimistic_reused: 84 -> 68`

Interpretation:

- This is not the right requester-state lane.
- Disabling optimistic reuse for the far unopened subgroup does reduce carryover
  pressure, but it also collapses proposal supply and continuation production
  back toward the old weaker regime by `@2000`.
- So the retained warehouse gain is not coming from "too much far optimistic
  reuse", and this axis should not be pursued further.

Decision:

- Revert the far optimistic-reuse disable probe from code.
- Keep the retained `one-step reserve + far cap`.
- Do not keep iterating on narrower optimistic-reuse suppression for unopened
  requesters; the next warehouse move should be a genuinely new lane, not
  another carryover-throttling variant.

## Warehouse Unopened-One-Step Proactive-Corridor Enabled Probe 2026-04-24

The previous proactive-corridor family probe was not enough to evaluate this
direction, because the global proactive corridor mechanism itself was still
off. I reran the same idea with the actual corridor path enabled.

Rule:

- keep the retained `one-step reserve`
- enable `LORR_HUGE_PROACTIVE_REQUESTER_CORRIDOR_ENABLE=1`
- in the first bounded episode, allow `unopened + non-final +
  distance_to_next == 1` requesters into the proactive requester corridor
  candidate pool

Validation roots:

- `local/benchmarks/warehouse_huge_unopened_onestep_proactive_corridor_enabled_20260424/source_default_1000`
- `local/benchmarks/warehouse_huge_unopened_onestep_proactive_corridor_enabled_20260424/source_default_2000`
- `local/benchmarks/warehouse_huge_unopened_onestep_proactive_corridor_enabled_20260424/source_default_5000`

Reference retained one-step reserve:

- `@1000 = 3470`
- `@2000 = 8107`
- `@5000 = 22045`

Results:

| Variant | `@1000` | `@2000` | `@5000` |
|---|---:|---:|---:|
| retained one-step reserve | 3470 | 8107 | 22045 |
| proactive corridor enabled | 3478 | 8132 | 22026 |
| delta | `+8` | `+25` | `-19` |

Key diagnostics:

- `@1000`
  - `proactive_requester_candidates = 27`
  - `proactive_requester_corridors = 8`
  - `frontier_ready: 97 -> 100`
  - `proposals/admitted: 17/17 -> 20/20`
  - `continuation_actions: 201 -> 207`
- `@2000`
  - `proactive_requester_candidates = 24`
  - `proactive_requester_corridors = 8`
  - `numEntryTimeouts: 0 -> 0`
  - `frontier_ready: 89 -> 97`
  - `continuation_actions: 169 -> 201`
- `@5000`
  - `proactive_requester_candidates = 24`
  - `proactive_requester_corridors = 8`
  - `numEntryTimeouts: 0 -> 8`
  - `continuation_actions: 120 -> 201`

Interpretation:

- This was a real signal, not an empty probe. With proactive corridors truly
  enabled, the widened unopened-one-step candidate family does create corridor
  activity and improves short/mid checkpoints.
- But the long run does not hold. The same mechanism regresses total tasks and
  introduces heavy timeout noise by `@5000`.
- So proactive corridor activation for unopened requesters is still not safe to
  retain as a default warehouse lane.

Decision:

- Revert the enabled proactive-corridor probe from code.
- Keep the retained `one-step reserve` baseline.
- Treat this as another short/mid positive but long negative warehouse signal.

## Warehouse Unopened-Close-Rest Reserve Probe 2026-04-24

After ruling out repeated `close-rest` label variants, I tested one remaining
trim-side split: reserve a small explicit bucket for `unopened + non-final +
close_to_next + distance_to_next > 1` requesters on top of the retained
`one-step reserve + far cap`.

Rule:

- keep the retained `one-step reserve + far cap`
- add a second trim bucket for `close-rest` unopened requesters
- candidate gate only; no builder, handoff, or local-PIBT changes

Validation roots:

- `local/benchmarks/warehouse_huge_unopened_close_rest_reserve_20260424/`

Results on the huge proxy:

| Variant | `@1000` | `@2000` |
|---|---:|---:|
| baseline | 3458 | 8116 |
| close-rest reserve | 3460 | 8085 |
| delta | `+2` | `-31` |

Key diagnostics:

- `@1000`
  - `numEntryTimeouts: 1 -> 0`
  - `plannerTimeMeanSec: 0.916738 -> 0.916111`
- `@2000`
  - `numEntryTimeouts: 2 -> 2`
  - the probe did not recover proposal supply or continuation production enough
    to offset the extra trim pressure

Interpretation:

- This is not a stable extension of the retained `one-step reserve + far cap`
  regime.
- A separate `close-rest` trim bucket can smooth the short checkpoint a bit,
  but by `@2000` it dilutes the stronger retained frontier mix and loses tasks.
- So the useful split is still `one-step reserved + far capped`, with
  `close-rest` left in the regular bucket.

Decision:

- Revert the `close-rest reserve` probe from code.
- Keep the retained `one-step reserve + far cap + diagnostics`.
- Stop spending warehouse iterations on trim-side `close-rest` buckets; the next
  warehouse move still needs a genuinely different requester-state lane.

## Warehouse Unopened-Far Current-Target Lane Probe 2026-04-24

The next warehouse probe tried a genuinely different requester-state lane rather
than another trim or label variant.

Rule:

- keep the retained `one-step reserve + far cap`
- enable the warehouse experimental planner path only for benchmarking
- for `unopened + non-final + not close_to_next` requesters, preserve the
  frontier goal at the current `next_location` instead of letting that subgroup
  keep the farther default target

Valid benchmark surface:

- `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=warehouse_planner`
- `LORR_WAREHOUSE_EXPERIMENTAL_PLANNER_ENABLE=1`

Validation roots:

- `local/benchmarks/warehouse_huge_unopened_far_current_target_20260424/`

Results on the huge proxy:

| Variant | `@1000` | `@2000` | `@5000` |
|---|---:|---:|---:|
| warehouse xp baseline | 3462 | 8081 | 22085 |
| far current-target lane | 3487 | 8119 | 22073 |
| delta | `+25` | `+38` | `-12` |

Key observations:

- This is not a huge-bounded-only effect. The huge-bounded diagnostics stayed at
  zero throughout, so the signal is coming from an earlier combined frontier
  path inside the warehouse experimental planner lane.
- Short and mid checkpoints improved cleanly.
- The long run still regressed, even though `numEntryTimeouts` also improved:
  `4 -> 2`.

Interpretation:

- This is another real `short/mid positive, long negative` warehouse signal.
- Preserving current target for the far unopened subgroup does reduce some early
  routing noise, but by `@5000` it still loses tasks against the retained
  `one-step reserve + far cap` regime.
- So this lane is directionally interesting, but it is not good enough to keep
  as code today.

Decision:

- Revert the unopened-far current-target lane from code.
- Keep the retained `one-step reserve + far cap + diagnostics`.
- If this line is revisited, it should be revisited as a more explicit
  warehouse experimental frontier lane, not as a huge-bounded tweak.

## Warehouse Unopened-Far Current-Target First-Timestep Probe 2026-04-24

After the long-run regression of the broader `far current-target` lane, I tried
the narrowest possible follow-up: keep the same lane, but only during the very
first observed timestep.

Rule:

- keep the retained `one-step reserve + far cap`
- enable the warehouse experimental planner path only for benchmarking
- for `unopened + non-final + not close_to_next` requesters, preserve the
  frontier goal at the current `next_location`
- apply that lane only while `observed_timestep <= 1`

Valid benchmark surface:

- `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=warehouse_planner`
- `LORR_WAREHOUSE_EXPERIMENTAL_PLANNER_ENABLE=1`
- `LORR_HUGE_UNOPENED_FAR_CURRENT_TARGET_ENABLE=1`
- `LORR_HUGE_UNOPENED_FAR_CURRENT_TARGET_UNTIL_TIMESTEP=1`

Validation root:

- `local/benchmarks/warehouse_huge_unopened_far_current_target_t1_20260424/`

Valid rerun results:

| Variant | `@1000` |
|---|---:|
| warehouse xp baseline | 3477 |
| far current-target until timestep 1 | 3378 |
| delta | `-99` |

Key observations:

- Narrowing the lane to only the first timestep did not stabilize it.
- It failed much earlier and much harder than the broader probe.
- `numEntryTimeouts` stayed flat at `2`, so the regression is not explained by
  timeout noise.

Interpretation:

- The previous short/mid signal is not rescued by simply shrinking the scope to
  the first timestep.
- This lane is structurally wrong for the retained warehouse regime, not just
  too long-lived.

Decision:

- Revert the first-timestep far current-target lane from code.
- Keep the retained `one-step reserve + far cap + diagnostics`.
- Stop spending warehouse iterations on scoped current-target variants.

## Warehouse Unopened-Close-Rest Current-Target Lane Probe 2026-04-24

After the far-subgroup current-target lane failed to stabilize, I tested the
same idea on the closer unopened subgroup instead.

Rule:

- keep the retained `one-step reserve + far cap`
- enable the warehouse experimental planner path only for benchmarking
- for `unopened + non-final + close_to_next + distance_to_next > 1`
  requesters, preserve the frontier goal at the current `next_location`

Valid benchmark surface:

- `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=warehouse_planner`
- `LORR_WAREHOUSE_EXPERIMENTAL_PLANNER_ENABLE=1`
- `LORR_HUGE_UNOPENED_CLOSE_REST_CURRENT_TARGET_ENABLE=1`

Validation root:

- `local/benchmarks/warehouse_huge_unopened_close_rest_current_target_20260424/`

Results on the huge proxy:

| Variant | `@1000` |
|---|---:|
| warehouse xp baseline | 3448 |
| close-rest current-target lane | 3373 |
| delta | `-75` |

Key observations:

- This is not a subtle regression. It failed immediately at the short
  checkpoint.
- `numEntryTimeouts` also worsened from `2 -> 4`.
- So preserving current target for the close-rest unopened subgroup is strictly
  worse than the retained regime.

Interpretation:

- The current-target idea is not only unstable for the far unopened subgroup;
  it is outright bad for the close-rest subgroup.
- That means the next warehouse move should not be another current-target lane.

Decision:

- Revert the close-rest current-target lane from code.
- Keep the retained `one-step reserve + far cap + diagnostics`.
- Stop spending warehouse iterations on current-target builder lanes.

## Warehouse Unopened-Far Misaligned Current-Target Lane Probe 2026-04-24

After the broad `far current-target` lane failed long-run and the `close-rest`
variant failed immediately, I tried a more selective warehouse experimental
frontier lane: only keep current target for the far unopened subgroup when the
current pickup is clearly off the reasonable route to the default farther goal.

Rule:

- keep the retained `one-step reserve + far cap`
- enable the warehouse experimental planner path only for benchmarking
- for `unopened + non-final + not close_to_next` requesters:
  - compare the direct Manhattan distance from current location to the default
    farther goal
  - compare the path length that first visits current `next_location`
  - only preserve current `next_location` when the pickup lies outside that
    direct route by more than one step

Valid benchmark surface:

- `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=warehouse_planner`
- `LORR_WAREHOUSE_EXPERIMENTAL_PLANNER_ENABLE=1`
- optional forced probe env for the initial validation:
  `LORR_HUGE_UNOPENED_FAR_MISALIGNED_CURRENT_TARGET_ENABLE=1`

Validation root:

- `local/benchmarks/warehouse_huge_unopened_far_misaligned_current_target_20260424/`

Results on the huge proxy:

| Variant | `@1000` | `@2000` | `@5000` |
|---|---:|---:|---:|
| warehouse xp baseline | 3467 | 8087 | 22023 |
| far misaligned current-target lane | 3477 | 8169 | 22161 |
| delta | `+10` | `+82` | `+138` |

Default wiring recheck:

| Variant | `@1000` |
|---|---:|
| source-default post-patch | 3491 |

Key observations:

- This is the first `current-target` lane that stayed positive through
  `1000/2000/5000`.
- The selective Manhattan-corridor gate avoids the long-run regression seen in
  the broader far-subgroup lane.
- The source-default post-patch rerun landed above both the rerun baseline and
  the earlier forced-probe `@1000`, so the default wiring is behaving as
  intended rather than relying on explicit env forcing.

Interpretation:

- The useful warehouse split is not “all far unopened requesters should keep
  current target”.
- The useful split is “only far unopened requesters whose current pickup is
  materially misaligned with the default farther goal should keep current
  target”.
- That is a real requester-state construction rule, not another trim or label
  tweak.

Decision:

- Keep the far misaligned current-target lane in code as the current retained
  warehouse experimental frontier improvement.
- Keep the retained `one-step reserve + far cap + diagnostics`.
- Future warehouse work should build on this split instead of reopening the
  broader `current-target` family.

## Warehouse Unopened-Close-Rest Misaligned Current-Target Lane Probe 2026-04-24

After the far-misaligned lane held through `5000`, I checked whether the same
misalignment rule could safely extend to the closer unopened subgroup.

Rule:

- keep the retained `one-step reserve + far cap + far misaligned current-target`
- enable the warehouse experimental planner path only for benchmarking
- for `unopened + non-final + close_to_next + distance_to_next > 1`
  requesters, preserve current `next_location` only when that pickup is
  materially off the direct route to the default farther goal

Valid benchmark surface:

- `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=warehouse_planner`
- `LORR_WAREHOUSE_EXPERIMENTAL_PLANNER_ENABLE=1`
- optional forced probe env for the initial validation:
  `LORR_HUGE_UNOPENED_CLOSE_REST_MISALIGNED_CURRENT_TARGET_ENABLE=1`

Validation root:

- `local/benchmarks/warehouse_huge_unopened_close_rest_misaligned_current_target_20260424/`

Results on the huge proxy:

| Variant | `@1000` | `@2000` | `@5000` |
|---|---:|---:|---:|
| baseline with far-misaligned lane retained | 3453 | 8076 | 22141 |
| close-rest misaligned current-target lane | 3479 | 8114 | 22160 |
| delta | `+26` | `+38` | `+19` |

Interpretation:

- Broad `close-rest current-target` was wrong, but the misaligned subset is
  small enough and coherent enough to stay positive through `5000`.
- So the warehouse retained split can now be expressed as:
  - one-step unopened reserved in trim
  - far unopened capped in trim
  - far unopened misaligned keep current target
  - close-rest unopened misaligned keep current target

Decision:

- Keep the close-rest misaligned current-target lane in code.
- Treat it as part of the retained warehouse experimental frontier
  construction, not as a one-off probe.

## Warehouse Misaligned Current-Target Disable-Optimistic-Reuse Probe 2026-04-24

After both misaligned current-target lanes held through `5000`, I checked
whether those preserved-current-target subgroups should also stop reusing
optimistic handoff carryover during the early huge warehouse episodes.

Rule:

- keep the retained warehouse split:
  - one-step reserve
  - far cap
  - far misaligned current-target
  - close-rest misaligned current-target
- benchmark only on the warehouse experimental planner surface
- for requesters whose current target was preserved by one of the misaligned
  lanes, reject optimistic handoff reuse and force fresh frontier handling

Validation root:

- `local/benchmarks/warehouse_huge_misaligned_disable_optimistic_20260424/`

Results:

| Variant | `@1000` | `@2000` | `@5000` |
|---|---:|---:|---:|
| retained misaligned baseline | 3497 | 8182 | 22147 |
| disable optimistic reuse for misaligned lanes | 3504 | 8187 | 22148 |
| delta | `+7` | `+5` | `+1` |

Supporting signals:

- `numEntryTimeouts` improved slightly at `@5000`: `2 -> 1`
- planner time was effectively unchanged:
  `0.9365s -> 0.9372s`

Interpretation:

- This direction is not wrong, but the long-horizon gain is too small to treat
  as a real retained improvement.
- The useful control point remains the requester-state split itself, not
  optimistic reuse suppression layered on top of it.

Decision:

- Revert the misaligned optimistic-reuse suppression from code.
- Keep the retained warehouse split unchanged:
  - one-step reserve
  - far cap
  - far misaligned current-target
  - close-rest misaligned current-target
- Continue warehouse work at the proposal/admission boundary rather than adding
  more reuse-specific micro-gates.

## Warehouse Misaligned Current-Target Proposal-Reserve Probe 2026-04-24

I next tested whether the proposal/admission boundary should reserve a few
fresh-handoff slots for the requesters already preserved by the misaligned
current-target lanes.

Rule:

- keep the retained warehouse split:
  - one-step reserve
  - far cap
  - far misaligned current-target
  - close-rest misaligned current-target
- benchmark only on the warehouse experimental planner surface
- at fresh-handoff admission time, reserve a small fixed budget for proposals
  whose source frontier candidate was already preserving current target because
  it matched one of the misaligned lanes

Validation root:

- `local/benchmarks/warehouse_huge_misaligned_proposal_reserve_20260424/`

Results:

| Variant | `@1000` |
|---|---:|
| retained misaligned baseline | 3494 |
| misaligned proposal reserve | 3491 |
| delta | `-3` |

Interpretation:

- Fixed proposal reserve is too blunt at this boundary.
- Even a small reservation loses short-horizon throughput before there is any
  evidence of a medium-horizon recovery.

Decision:

- Revert the proposal-reserve logic from code.
- Do not keep iterating on fixed-slot admission carve-outs for the misaligned
  subgroup.

## Warehouse Misaligned Current-Target Proposal-Score Probe 2026-04-24

After the fixed reserve failed, I tried the softer version: keep the same
proposal set, but add a score bonus to misaligned-source fresh-handoff
proposals so they sort earlier when budget pressure exists.

Rule:

- keep the retained warehouse split:
  - one-step reserve
  - far cap
  - far misaligned current-target
  - close-rest misaligned current-target
- benchmark only on the warehouse experimental planner surface
- add a bounded score bonus to fresh-handoff proposals whose source frontier
  candidate is already preserving current target because of the misaligned
  lane

Validation root:

- `local/benchmarks/warehouse_huge_misaligned_score_bonus_20260424/`

Results:

| Variant | `@1000` |
|---|---:|
| retained misaligned baseline | 3501 |
| misaligned proposal score bonus | 3482 |
| delta | `-19` |

Supporting signals:

- `numEntryTimeouts` worsened: `0 -> 1`

Interpretation:

- Score-only pressure at the admission boundary is also the wrong control
  point.
- The retained requester-state split is still doing the useful work; trying to
  amplify it with proposal ordering regresses immediately.

Decision:

- Revert the score-bonus probe from code.
- Stop spending warehouse iterations on proposal-reserve or proposal-score
  micro-mechanisms for the misaligned subgroup.

## Warehouse Far-Misaligned Far-Cap Exempt Probe 2026-04-24

After both proposal/admission probes failed, I tried one more requester-state
construction variant closer to the retained split itself: keep the retained
`far misaligned current-target` lane, but exempt that subgroup from the trim
stage `far cap`.

Rule:

- keep the retained warehouse split:
  - one-step reserve
  - far cap
  - far misaligned current-target
  - close-rest misaligned current-target
- benchmark only on the warehouse experimental planner surface
- at trim time, do not place the `far misaligned current-target` subgroup into
  the capped far bucket

Validation root:

- `local/benchmarks/warehouse_huge_far_misaligned_farcap_exempt_20260424/`

Results:

| Variant | `@1000` | `@2000` |
|---|---:|---:|
| retained baseline | 3476 | 8179 |
| far-misaligned exempt from far cap | 3489 | 8167 |
| delta | `+13` | `-12` |

Supporting signals:

- `numEntryTimeouts` changed from `1 -> 0` at `@1000`
- `numEntryTimeouts` changed from `1 -> 0` at `@2000` for the probe run, but
  task throughput still regressed

Interpretation:

- This is not the right axis. The retained `far misaligned current-target`
  lane is useful, but removing its trim-side pressure does not hold through the
  medium horizon.
- So the effective control point remains the retained split itself, not a
  blanket exemption from the far bucket.

Decision:

- Revert the far-cap exemption probe from code.
- Do not continue splitting the retained warehouse lanes by trim-bucket
  exemptions.

## Official Leaderboard Refresh 2026-04-28

Source:

- `https://www.leagueofrobotrunners.org/api/leader_board?track=undefined&comp_id=69ddc7598fc62aa3a2f634ad`
- saved snapshot: `local/official_leaderboard_main_20260428_live.json`
- saved all-submission pages: `local/official_all_submissions_20260428_all.json`

Current public snapshot:

- active competition: `Main`
- virtual best:
  - `iron=55930`
  - `fulfill-B=28848`
  - `fulfill-A=12637`
  - `fulfill-C=8493`
  - `rand-A=7575`
  - `bos=8389`
  - `orz=3614`
  - `room-B=631`
  - `room-A=473`
  - `maze-B=226`
  - `maze-A=165`
- S1mple/BomBooooo public team best remains the
  `2026-04-24T02:38:20.062Z` submission with score `7.607264`;
  Combined rank `3`, All rank `7`.
- The latest public successful S1mple/BomBooooo submission is still
  `2026-04-26T16:06:54.312Z`, score `7.440562`. No newer successful
  S1mple/BomBooooo submission is visible in the public API snapshot.

S1mple/BomBooooo current deltas:

| Reference | Time | Score | Delta vs latest |
|---|---:|---:|---:|
| latest successful | `2026-04-26T16:06:54.312Z` | `7.440562` | `0` |
| previous successful | `2026-04-26T08:51:33.160Z` | `7.501741` | `-0.061179` |
| team best | `2026-04-24T02:38:20.062Z` | `7.607264` | `-0.166702` |

Latest-vs-previous instance deltas:

| Instance | latest | previous | metric delta | score delta |
|---|---:|---:|---:|---:|
| fulfill-A | 10874 | 11059 | -185 | -0.015 |
| fulfill-B | 20803 | 20525 | +278 | +0.010 |
| fulfill-C | 5421 | 5124 | +297 | +0.035 |
| room-A | 262 | 412 | -150 | -0.317 |
| room-B | 573 | 535 | +38 | +0.060 |
| rand-A | 6136 | 6366 | -230 | -0.030 |
| maze-A | 72 | 65 | +7 | +0.042 |
| maze-B | 131 | 109 | +22 | +0.097 |
| iron | 15337 | 15340 | -3 | 0.000 |
| orz | 3033 | 2992 | +41 | +0.011 |
| bos | 6872 | 6494 | +378 | +0.048 |

Latest-vs-team-best losses:

| Instance | latest | team-best | metric delta | score delta |
|---|---:|---:|---:|---:|
| fulfill-A | 10874 | 11474 | -600 | -0.103 |
| fulfill-C | 5421 | 5398 | +23 | -0.082 |
| room-A | 262 | 342 | -80 | -0.169 |
| rand-A | 6136 | 6803 | -667 | -0.088 |
| maze-A | 72 | 105 | -33 | -0.200 |
| maze-B | 131 | 146 | -15 | -0.066 |
| iron | 15337 | 11556 | +3781 | -0.164 |

Interpretation:

- The largest latest-vs-previous regression is `room-A`; this remains a
  split-routing problem because `room-B` improved in the same latest submit.
- `rand-A`, `fulfill-A`, and the `maze` family remain below the best S1mple
  submission and should stay ahead of speculative iron work.
- `iron` is locally stable between the last two public successful submissions,
  but its hidden score is compressed by the much larger current virtual best.
  Continue treating iron as a protection/recovery target; do not promote
  conditional bounded planner branches that fail local hard gates.
- `bos` is the clearest positive movement in the latest submission, but it is
  still materially below the virtual best and should only receive scoped city
  traffic guidance.
