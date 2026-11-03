# Algorithm Optimization Execution Plan 2026-04-24

This note turns the current refactor state into an execution plan.
The structural objective is simple:

- stop spending time on planner-file surgery
- use the new module boundaries to run mechanism-level optimization
- keep every default-path move behind checkpoint and repeated-run validation

See also:

- `docs/optimization_retro_and_replan_20260424.md`
- `docs/benchmark_checkpoint_policy.md`
- `docs/official_repo_gap_analysis_20260419.md`

## Cleanup

The repository no longer needs these historical scripts:

- `scripts/init_project.sh`
  - one-time project bootstrap helper
  - no longer part of the active build / benchmark / submission workflow
- `scripts/profile_frontier_collapse_and_random.py`
  - one-off analysis report generator
  - no longer referenced by docs or active experiment wrappers

Generated `scripts/__pycache__/` artifacts should also stay out of the tree.

## Current Readiness

The planner stack is now modular enough to optimize by mechanism:

- `external_policy`
- `primary_pipeline_entry`
- `external_facade`
- `facade_commit_helpers`
- `facade_fallback_controller`
- `arbitration`
- `windowed_subset`
- `runtime_support`

This is the first point where algorithm work can move faster than structural
cleanup.

## Latest Iron Result Snapshot 2026-04-24

The current validated `iron` line is now the early-heading-filter carryover
variant:

- mechanism:
  - keep the relaxed final-leg carryover admission
  - for `iron_harvest`, only during the first `1000` ticks
  - admit `forward_aligned` relaxed carryover samples and leave later ticks on
    the default relaxed path
- validation roots:
  - `1000`: `local/benchmarks/iron_p0_relaxed_carryover_heading_default_20260424_2011`
  - `2000`: `local/benchmarks/iron_p0_relaxed_carryover_heading_default_20260424_2016`
  - `5000`: `local/benchmarks/iron_p0_relaxed_carryover_heading_forward_until1000_20260424_2004`
- checkpoint results:
  - `1000`: `388` tasks, `plannerTimeMeanSec=0.394032`
  - `2000`: `778` tasks, `plannerTimeMeanSec=0.523804`
  - `5000`: `1703` tasks, `plannerTimeMeanSec=0.611052`,
    `plannerTimeTotalSec=305.526037`
- short repeat check at `1000`:
  - `local/benchmarks/iron_p0_relaxed_carryover_heading_default_repeat_20260424_2020_r01`
  - `local/benchmarks/iron_p0_relaxed_carryover_heading_default_repeat_20260424_2020_r02`
  - both repeats finished `389` tasks with zero planner / schedule errors

Comparison against the two most relevant baselines:

- vs `iron_p0_quality_eta_promotion_20260424_164137_fix`:
  - `1000`: `386 -> 388`
  - `2000`: `778 -> 778`
  - `5000`: `1700 -> 1703`
  - `plannerTimeTotalSec`: `311.603045 -> 305.526037`
- vs `iron_p0_staged_pools_gate_20260424_160813`:
  - `5000`: `1693 -> 1703`
  - `plannerTimeTotalSec`: `316.443347 -> 305.526037`

Interpretation:

- the branch now has a non-negative line across `1000/2000/5000`, with the
  first positive `iron 5000` move that also survives short `1000` repeats
- the useful signal is not "remove relaxed carryover"; it is "only keep the
  early relaxed samples that are already aligned with the next target heading"
- hard-gating that rule for the full horizon was negative at `5000`; limiting
  it to the early window is what preserved the gain
- overlap diagnostics showed the relaxed samples were not simply duplicating the
  ordinary carryover or direct-bypass pools
- the later score-component probe on
  `local/benchmarks/iron_p0_relaxed_carryover_score_component_probe_20260424_202542`
  showed the retained line is not blocked by relaxed-pool arbitration:
  `22/22` relaxed pool candidates were committed, all were `forward_aligned`,
  and the raw relaxed population split as `22 forward_aligned / 37 single_turn`
  plus `24` age rejects
- 2026-04-25 continuation update: this line has been extended in code with an
  iron-only soft ordering bias for relaxed carryover from tick `1001` through
  `2000`; the isolated controlled-yield signal was `551` tasks vs `546` with
  the soft bias explicitly disabled at 2000 ticks, `1199` vs `1195` at 5000
  ticks, while 1000 ticks stayed tied at `344`
- 2026-04-25 window sweep update: extending that soft-bias window through tick
  `3000` produced `1197` tasks at 5000 ticks with planner mean `0.507563s`.
  A first explicit `2500` run hit `1207` tasks, but it did not reproduce:
  explicit `2500` repeat and code-default `2500` validation both landed at
  `1199`. A narrower `2250` probe landed at `1193`, so the promoted default
  remains the narrower `2000`-tick window
- 2026-04-25 guided-follow diagnostic: disabling CUDA guided batch with
  `LORR_HUGE_PLANNER_GUIDED_GOAL_CAP=0` still produced 1000-tick variance
  (`345` then `344` tasks) with identical delay hash `a44b65760958f5c7`;
  first event divergence was agent `5879` / task `168` at tick `438` vs
  `441`, and path state divergence was already visible for agent `36` at
  step `333`. The earliest bounded-planner metric difference was cycle `24`,
  where rollout guided-follow actions appeared in one run but not the other.
  The follow-disable env was therefore tightened so
  `LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_FOLLOW_ENABLE=0` gates both
  persistent and same-rollout follow. That diagnostic switch now yields
  `GuidedFollowActions=0`, but the 1000-tick score was only `342`, so it is
  not promoted as a default algorithm change
- 2026-04-25 guided-follow active-cap sweep: capping opened-wait guided follow
  to `1` active follower produced only `340` tasks at 1000 ticks with planner
  mean `0.336478s` (`298` follow actions / `329` selected). Raising the cap to
  `4` recovered the task count to `344`, but planner mean stayed higher at
  `0.336459s` (`373` follow actions / `1398` selected). This closes the simple
  active-cap tuning line for now: cap `1` is too restrictive, cap `4` only ties
  the default task count with worse cost, and the default cap remains unchanged
- 2026-04-25 guided-follow escape-budget sweep: lowering
  `LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_ESCAPE_BUDGET` from `4` to `2`
  gave a useful but non-reproducible long-window signal. It tied the current
  1000-tick task count at `344` with lower planner mean `0.299426s`, improved
  2000 ticks to `552` tasks with planner mean `0.347894s`, and hit `1207`
  tasks on the first 5000-tick run. The immediate 5000-tick repeat fell back to
  `1197` tasks with planner mean `0.512537s`, below the current retained
  `1199` default. Keep escape budget `4` as default; budget `2` remains a
  diagnostic candidate but is not promoted without a reproducible 5000-tick
  gain
- 2026-04-25 guided-follow narrowing sweep: the remaining simple follow knobs
  did not beat the retained default. `ESCAPE_BUDGET=3` tied 1000 ticks at
  `344` with planner mean `0.310789s`, but fell to `547` at 2000 ticks.
  `FOLLOW_TTL=45` also tied 1000 ticks at `344`, then landed at only `550`
  tasks at 2000 ticks. Tightening `FOLLOW_MAX_DISTANCE` to `64` was cheaper at
  1000 ticks (`344`, planner mean `0.303811s`) but dropped to `546` tasks and
  planner mean `0.360912s` at 2000 ticks. Do not promote any of these knobs;
  the broad opened-wait guided-follow scalar tuning line is now closed unless a
  more specific state predicate is introduced
- 2026-04-25 guided-follow state-predicate probe: added an opt-in diagnostic
  switch,
  `LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_FOLLOW_REQUIRE_PRIORITY=1`, to
  keep persistent and same-rollout guided follow active only while the agent
  still satisfies the current opened-wait priority predicate. The 1000-tick
  result dropped to `342` tasks with planner mean `0.318334s`, and follow
  actions collapsed to `40`. That rejects the hypothesis that post-priority
  follow is mostly harmful long-tail noise; it is carrying necessary progress.
  Keep the switch as diagnostic-only and leave the default off
- 2026-04-25 guided-follow refresh probe: added another opt-in diagnostic,
  `LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_FOLLOW_REFRESH_ENABLE=0`, which
  allows an existing follow to continue until its original TTL but prevents each
  guided follow action from refreshing the expiry. This narrower lifecycle cut
  still failed the 1000-tick checkpoint: `343` tasks, planner mean `0.323689s`,
  and follow actions `207`. The result rejects the "TTL refresh only" version
  of the long-tail-noise hypothesis; follow refresh is also contributing useful
  progress. Keep the default refresh behavior enabled
- the follow-up age-heading probe on
  `local/benchmarks/iron_p0_relaxed_carryover_age_heading_probe_20260424_203644`
  closed the remaining "forward extra age" branch:
  all `24` age rejects were `single_turn`, while `forward_aligned` had
  `0` age rejects; the rejected single-turn samples still had nontrivial
  score mass (`score_sum=125376`, `priority_sum=6720`)
- the single-turn shape probe on
  `local/benchmarks/iron_p0_single_turn_shape_probe_20260424_205721`
  showed this is not a mixed geometry bucket:
  all observed `single_turn` relaxed samples were
  `backward_progress + lateral_ge2`, and all age-rejected single-turn samples
  belonged to that exact same shape
- the blocked-cycle persistence probe on
  `local/benchmarks/iron_p0_relaxed_carryover_single_turn_block_cycles_20260424_210522`
  closed another lifecycle branch:
  at `5000`, the relaxed raw split stayed
  `22 forward_aligned / 37 single_turn / 24 age rejects`, while
  `rejected_blocked_cycles=0`; the retained relaxed candidates carried only
  `11` total blocked cycles across `22` admitted forward-aligned samples
- that means stale `single_turn` is not explained by "this carryover was
  blocked by source ETA for too many consecutive planning cycles"
- the refresh-provenance probe on
  `local/benchmarks/iron_p0_relaxed_carryover_origin_probe_20260424_212015`
  narrowed the dominant source:
  at `5000`, the raw relaxed `single_turn` split was
  `31 carryover-origin / 6 direct-bypass-origin`, and the
  age-rejected `single_turn` split was
  `20 carryover-origin / 4 direct-bypass-origin`
- the first provenance-gated experiment on
  `local/benchmarks/iron_p0_single_turn_origin_filter_carryover_20260424_212912`
  closed the coarse "drop carryover-origin single-turn" branch:
  rejecting `11` carryover-origin `single_turn` relaxed samples with an
  env-only gate still moved `iron 5000` from the retained `1703` line down to
  `1701`, while the retained relaxed pool stayed `22/22` candidates committed
- the carryover-lineage probe on
  `local/benchmarks/iron_p0_carryover_lineage_probe_20260424_213921`
  showed the carryover-origin branch is not "fresh carryover":
  all `31` raw carryover-origin `single_turn` samples and all `20`
  age-rejected carryover-origin `single_turn` samples had
  `same_source_goal_refresh_streak >= 2`, and all of them also had a nonzero
  `origin_breakpoint_count`
- the follow-up previous-origin probe on
  `local/benchmarks/iron_p0_carryover_prev_origin_probe_20260424_214749`
  showed this carryover-origin stale branch is itself split, not dominated by
  one immediate precursor:
  raw carryover-origin `single_turn` was
  `16 prev-carryover / 15 prev-direct-bypass`,
  and age-rejected carryover-origin `single_turn` was
  `10 prev-carryover / 10 prev-direct-bypass`
- the first split-gate experiments on
  `local/benchmarks/iron_p0_prev_origin_filter_direct_bypass_20260424_215626`
  and
  `local/benchmarks/iron_p0_prev_origin_filter_carryover_20260424_215626`
  closed the symmetric-delete branch:
  filtering `prev-direct-bypass` removed `5` samples and preserved the retained
  `iron 5000 = 1703` line, while filtering `prev-carryover` removed `6`
  samples and dropped `iron 5000` to `1692`
- the switch-age probe on
  `local/benchmarks/iron_p0_prev_direct_bypass_switch_age_probe_20260424_221138`
  showed the `prev-direct-bypass` branch is itself highly uniform:
  all `15` raw samples and all `10` age-rejected samples in that branch were
  `switch_age >= 6` and all of them preserved the same `source-goal` across the
  direct-bypass -> carryover switch
- the repeat probe on
  `local/benchmarks/iron_p0_prev_direct_bypass_switch_age_probe_20260424_221854`
  confirmed the same shape on a second `5000` run:
  the `prev-direct-bypass` carryover-origin `single_turn` bucket again stayed
  `15 raw / 10 age-rejected`, and every one of those samples remained
  `switch_age >= 6` with unchanged `source-goal`
- the first narrow stale-round-trip gate on
  `local/benchmarks/iron_p0_stale_round_trip_gate_20260424_222727`
  closed the obvious local delete:
  removing the exact
  `prev-direct-bypass + same-source-goal + switch_age>=6` bucket filtered
  `5` samples but still dropped `iron 5000` to `1693`, so the problem is not
  "those raw candidates should never be admitted" in isolation
- the first refresh/decay-side expiry experiment on
  `local/benchmarks/iron_p0_stale_round_trip_expire_20260424_223542`
  was less destructive but still non-positive:
  expiring the same bucket at the optimistic-frontier lifecycle layer only
  hit `1` sample and finished at `1700`, which means the stale round-trip is
  still not best attacked by a narrow point delete at the end of its lifetime
- the carryover-refresh-side gate on
  `local/benchmarks/iron_p0_refresh_block_stale_round_trip_20260424_224342`
  also closed as negative:
  blocking stale same-goal round-trips at the carryover refresh point hit
  `159` refreshes but still finished at `1695`, so the actionable problem is
  earlier than carryover refresh itself
- the switch-creation probe on
  `local/benchmarks/iron_p0_carryover_switch_creation_probe_20260424_2259`
  finally pinned the event that recreates the lineage:
  there were `639` direct-bypass -> carryover same-goal switches,
  split `504 prev_age<=2 / 0 prev_age3_5 / 135 prev_age>=6`;
  `639/639` were `critical + close_to_next`, `638/639` had
  `source_distance<=1`, `0` were `unopened_nonfinal`, and none of these switch
  events landed in the `forward_aligned` or `single_turn` heading buckets
- the post-switch aging bridge probe on
  `local/benchmarks/iron_p0_post_switch_aging_probe_20260424_2306`
  closed the remaining ambiguity about how this lineage enters the relaxed
  bucket:
  the full `prev-direct-bypass + same-source-goal` relaxed raw bucket stayed
  `15`, and all `15/15` were already `single_turn`;
  their current carryover-age split was `0 age<=8 / 5 age9_12 / 10 age>=13`,
  and the corresponding age-rejected stale subset remained `10`
- the follow-up retention/refresh probe on
  `local/benchmarks/iron_p0_post_switch_retention_probe_20260424_2311`
  closed the "frequently refreshed stale lineage" branch:
  the same `15` raw samples were still all `single_turn`, all stayed in the
  same `age9_12 / age>=13` bands, but all `15/15` had only `refresh_count<=2`
  and all `15/15` had only `blocked_source_system_eta_cycles in 1..2`
- the first narrow retention-decay env experiment on
  `local/benchmarks/iron_p0_retention_decay_narrow_20260424_2318`
  also closed as negative:
  even with a builder-side decay targeted at
  `prev-direct-bypass + same-source-goal + age>=9 + refresh<=2 + blocked<=2`,
  the run only expired `1` sample and still dropped `iron 5000` to `1694`
- that means the next unresolved question is no longer "how should the
  relaxed pool rank candidates"; it is "which raw relaxed samples should be
  allowed to become candidates in the first place"

That changes the local optimization goal for `iron`: the next gain should come
from upstream builder / age-gate refinement on raw relaxed samples, especially
the stale `single_turn` subset, not from more carryover-pool ranking changes
and not from widening `forward_aligned` age admission. It also means further
heading-shape splitting inside `single_turn` is unlikely to pay off, and the
first lifecycle cut we tried, blocked-cycle persistence, did not separate the
bad samples. The refresh-provenance cut did identify `carryover` as the
dominant lineage, but the first coarse delete on that lineage was still
negative, so the next useful cut should move to a finer builder-state signal
inside the carryover lineage. The new result says the right next cut is not
"carryover vs non-carryover", and it is also not a symmetric
`prev-carryover / prev-direct-bypass` delete. The evidence now points toward
the `prev-direct-bypass -> carryover -> single-turn` round-trip as the safer
branch to keep probing, while `prev-carryover` appears to contain useful
samples that should not be broadly removed. The newest probe also says the
`prev-direct-bypass` branch is already a single narrow bucket, so the next
cut should move above this local shape and inspect why those stale same-goal
round-trips survive for `>= 6` ticks after the original direct-bypass switch,
rather than adding yet another equivalent gate on the same bucket. The first
attempt to simply delete that bucket was negative, and the first expiry-side
cut was only neutral-to-negative, so the next branch should target the refresh
event that recreates the lineage, not the final admission point or the tail-end
decay point alone. The newest switch-creation probe sharpens that further:
the stale lineage is being recreated by a very narrow
`critical + close_to_next + source_distance<=1` direct-bypass -> carryover
switch event, and not by `unopened_nonfinal` or the existing relaxed heading
sub-buckets. The newest bridge probe sharpens that one step further:
the bad lineage does not gradually drift across multiple relaxed headings;
it first appears inside relaxed final-leg admission already as a high-age
`single_turn` bucket, with no observed low-age bridge samples. That means the
next cut should not be another carryover refresh gate, and it also should not
be a relaxed-pool ranking tweak. It should inspect the builder-state transition
between the narrow same-goal direct-bypass -> carryover switch event and the
later high-age relaxed `single_turn` sample, especially the refresh/retention
conditions that let this lineage survive into the `age9_12` and `age>=13`
bands. The latest retention probe narrows that even more: this lineage is not
being kept alive by repeated refreshes, and it is not stuck behind many blocked
source-ETA cycles either. It survives with low refresh count and only mild
source-ETA blocking, which points more toward a permissive retention / expiry
condition on old carryover state than toward a refresh-heavy feedback loop. The
first narrow retention-decay experiment, however, hit only one sample and was
still negative, so the actionable fault is probably not at the tail-end expiry
check either. That pushes the next cut one step earlier again: the builder-state
transition from the narrow same-goal direct-bypass -> carryover switch into the
later relaxed-final-leg bucket, rather than another local decay condition on
already-old carryover state. That is still a narrower and more defensible target
than another geometry bucket, blocked-cycle cap, or coarse provenance bucket
delete.

The latest practical implication is that the next experiment should target the
switch-creation side directly: inspect or gate the specific
`critical + close_to_next + source_distance<=1` direct-bypass -> carryover
same-goal switch event that later feeds the stale relaxed `single_turn` bucket,
instead of adding more decay logic after the lineage is already old.

That switch-creation gate was also tested directly in
`local/benchmarks/iron_p0_switch_gate_prev_direct_bypass_age6_20260424_2325`:
blocking the `prev-direct-bypass` same-goal carryover switch when the prior
direct-bypass age was already `>= 6` hit `134` switch events, but still dropped
`iron 5000` to `1695`. That closes the last practical branch on this narrow
same-goal round-trip line: neither final admission, tail-end decay, nor direct
switch creation gating produced a positive result.

The next optimization step should therefore move off this lineage and back onto
another `iron` bottleneck with clearer headroom. The most defensible next cut is
to revisit non-round-trip proposal generation quality for the huge-instance path
instead of spending more iterations on this stale same-goal carryover branch.

Builder-side diagnosis on
`local/benchmarks/iron_p0_unopened_nonfinal_goal_gap_probe_20260424_2345`
clarified the next target further:

- `dynamic_fresh_handoff_unopened_nonfinal_requesters = 17575`
- `dynamic_fresh_handoff_unopened_nonfinal_requesters_goal_present = 17575`
- `dynamic_fresh_handoff_unopened_nonfinal_seen = 0`

That means the current `iron` bottleneck is not an `unopened_nonfinal` ranking
failure. The bucket itself is structurally dead on `iron`: the requester metric
counts `next_index == 0 && !final_leg`, while the actual `unopened_nonfinal`
builder only admits cases with `next_index + 2 < task_size`. On `iron`, these
requesters are effectively first-leg two-hop tasks with no middle leg, so they
never enter the staged unopened-middle builder at all.

The next concrete P0 cut should therefore target two-leg pickup-to-delivery
proposal generation on the huge-instance path, not more tuning on the dormant
`unopened_nonfinal` middle-pool lane.

A narrow frontier-side experiment on
`local/benchmarks/iron_p0_two_leg_one_step_reserve_20260424_2356` also came
back negative: reserving `iron` first-leg two-leg requesters with
`distance_to_next == 1` at frontier trim time dropped `iron 5000` from the
retained `1703` line to `1696`. That is enough to rule out coarse active-frontier
reservation as the main fix for this bucket.

So the next `iron` cut should stay on the same two-leg pickup-to-delivery line,
but move one layer deeper than frontier trimming: inspect whether the current
goal on these first-leg two-leg tasks is already aligned to pickup, or whether
the real miss is in current-target handoff / proposal creation rather than in
frontier selection.

`local/benchmarks/iron_p0_two_leg_pickup_path_probe_20260425_0021` resolved that
question:

- `two_leg_first_requesters = 17575`
- `two_leg_first_goal_pickup = 17575`
- `two_leg_first_at_next = 1755`
- `two_leg_first_at_next_carryover_queued = 1009`
- `two_leg_first_at_next_direct_bypass_candidates = 644`
- `two_leg_first_at_next_blocked_system_eta = 89`

So `iron` first-leg two-leg tasks are not misaligned to delivery. Their current
goal is already pickup, and the main split at the pickup point is:
carryover reuse first, direct-bypass creation second, with a much smaller
`source_system_eta` blocked tail. The next cut should therefore move off
current-target alignment and into the carryover/direct-bypass creation rules for
these two-leg first-leg requesters.

Two immediate follow-up probes sharpened that next cut:

- `local/benchmarks/iron_p0_direct_bypass_source_distance_20260425_0102`
  was slightly negative at `iron 5000 = 1701`
  - filling fresh direct-bypass `source_distance` alone is not enough
  - the bottleneck is not just missing direct-bypass ranking metadata
- `local/benchmarks/iron_p0_two_leg_pickup_carryover_origin_probe_20260425_0110`
  kept the focus on the pickup split itself
  - at the peak observed `two_leg_first_at_next` carryover snapshot:
    - `carryover_queued = 208`
    - `origin=carryover = 130`
    - `origin=direct_bypass = 78`
    - `direct_bypass_candidates = 92`
    - `blocked_system_eta = 7`
  - age split at that same snapshot:
    - `age<=2 = 145`
    - `age3_5 = 0`
    - `age6_12 = 63`
    - `age>=13 = 0`

This changes the local hypothesis again:

- the pickup-point carryover bucket is not dominated by very old stale samples
- it is mostly a low-age reuse bucket, split between immediate carryover lineage
  and recent direct-bypass lineage
- so the next useful `iron` cut should not reuse the old stale-round-trip
  playbook
- it should directly test pickup-point creation policy:
  - whether some `age<=2` carryover-at-pickup samples should bypass reuse and be
    rebuilt as fresh direct-bypass
  - or whether the `origin=carryover` and `origin=direct_bypass` sub-buckets
    need different creation rules at pickup

That pickup rewrite branch has now been tested and can be narrowed further:

- `local/benchmarks/iron_p0_two_leg_pickup_rebuild_prev_direct_bypass_age2_20260425_0119`
  hit `91` pickup samples and dropped `iron 5000` to `1695`
- `local/benchmarks/iron_p0_two_leg_pickup_rebuild_carryover_age2_20260425_0127`
  hit `80` pickup samples and still dropped `iron 5000` to `1700`
- `local/benchmarks/iron_p0_two_leg_pickup_lineage_probe_20260425_0153`
  showed the dominant low-age pickup carryover bucket is already a short
  breakpoint-rich refresh chain, not a fresh one-shot carryover:
  - at the peak pickup snapshot, `origin=carryover + age<=2` split into
    `50 prev-origin=direct-bypass` and `61 prev-origin=carryover`
  - `111/111` of those samples already had
    `same_source_goal_refresh_streak >= 2` and a nonzero
    `origin_breakpoint_count`
- the narrow delete on
  `local/benchmarks/iron_p0_two_leg_pickup_block_carryover_prev_direct_bypass_20260425_0203`
  closed the obvious suspicious sub-bucket:
  blocking `64` pickup carryover samples in the
  `origin=carryover + age<=2 + same_source_goal_refresh>=2 +
  origin_breakpoint>0 + prev-origin=direct-bypass` branch dropped
  `iron 5000` to `1692`

So the next useful question is no longer "should pickup carryover be rewritten
or deleted at admission time". The local creation policy has already been hit
in the obvious ways and the results were negative.

The continuation-value probe on
`local/benchmarks/iron_p0_two_leg_pickup_continuation_probe_20260425_0244`
sharpens the answer:

- the run itself was only diagnostic and finished at `1697`, so it is not a new
  retained line
- but the peak nonzero bounded-planner continuation snapshot showed:
  - `task_frontier_continuation_actions = 811`
  - `two_leg_first_at_next selected = 253`
  - `two_leg_first_at_next actionful = 253`
  - `two_leg_first_at_next forward = 144`
  - carryover-origin pickup lineage:
    - `selected = 154`
    - `actionful = 154`
    - `forward = 103`
  - direct-bypass-origin pickup lineage:
    - `selected = 99`
    - `actionful = 99`
    - `forward = 41`
  - inside the low-age carryover branch:
    - `prev-origin=carryover`: `97 selected / 74 forward`
    - `prev-origin=direct-bypass`: `57 selected / 29 forward`

That means the pickup carryover bucket is not just surviving by accident.
Even the suspicious low-age pickup carryover chains are converting into more
downstream forward progress than the fresh direct-bypass bucket at the pickup
point. This closes the remaining rationale for more pickup-time lineage deletes
or late rewrites.

The next `iron` cut should therefore move one layer later than pickup creation
and one layer earlier than task-finish outcome:

- inspect the post-pickup continuation / yield value carried by these lineages
- explain why fresh direct-bypass has similar local pickup quality but weaker
  downstream forward conversion
- avoid more pickup-time delete/rebuild experiments until that continuation gap
  is explained

The first post-pickup yield-side probe on
`local/benchmarks/iron_p0_two_leg_pickup_yield_probe_20260425_0305`
already closes one candidate explanation:

- the run is still diagnostic only and finished at `1696`
- the peak nonzero pickup-continuation snapshot kept the same continuation split:
  - total `two_leg_first_at_next = 253 selected / 253 actionful / 144 forward`
  - carryover-origin `= 154 / 154 / 103`
  - direct-bypass-origin `= 99 / 99 / 41`
  - low-age carryover split:
    - `prev-origin=carryover = 97 selected / 74 forward`
    - `prev-origin=direct-bypass = 57 selected / 29 forward`
- but every pickup-lineage yield-side counter stayed `0`:
  - `yield_assisted = 0`
  - `pre_yield_successes = 0`
  - `chain_successes = 0`
  - `local_reservations = 0`
  - `requester_corridor_reservations = 0`
  - and the carryover/direct-bypass sub-buckets were all `0` too

So the post-pickup conversion gap is not coming from blocker displacement,
pre-yield preparation, requester-corridor reservation, or local-reservation
support. The carryover lineage is simply converting into more true forward
movement without relying on those mechanisms, while direct-bypass is spending
more of its non-wait actions on non-forward moves.

That narrows the next step again:

- do not spend another round on yield-side tuning for this bucket
- inspect the post-pickup action mix itself:
  carryover vs direct-bypass forward/lateral/turn composition
- then trace whether the weaker direct-bypass forward conversion comes from
  immediate action geometry, lower continuity with prior path state, or a
  different target-local steering pattern after pickup

The first action-mix probe on
`local/benchmarks/iron_p0_two_leg_pickup_action_mix_probe_20260425_0320`
now pins that down further:

- the run is still diagnostic-only and finished at `1699`
- at the peak nonzero pickup-continuation snapshot:
  - total `two_leg_first_at_next = 253 selected / 253 actionful / 144 FW`
  - there were no waits in this bucket at all
  - the non-forward remainder was entirely turns:
    - `CR = 97`
    - `CCR = 12`
- carryover-origin split:
  - `154 selected / 154 actionful / 103 FW`
  - turns: `45 CR / 6 CCR`
- direct-bypass-origin split:
  - `99 selected / 99 actionful / 41 FW`
  - turns: `52 CR / 6 CCR`
- the low-age carryover sub-buckets still outperform direct-bypass on forward
  conversion:
  - `prev-origin=carryover = 97 selected / 74 FW / 19 CR / 4 CCR`
  - `prev-origin=direct-bypass = 57 selected / 29 FW / 26 CR / 2 CCR`

So the post-pickup gap is no longer "forward vs wait", and it is not a
yield-support problem either. It is specifically a turn-heavy direct-bypass
pattern, with a strong excess of clockwise turns. The next useful cut should
therefore stop treating all actionful non-forward moves as one bucket and move
to a narrow steering experiment:

- inspect why direct-bypass proposals at pickup are entering with a much larger
  immediate `CR` burden than carryover
- test whether a small steering/heading preference at direct-bypass creation
  can reduce that early turn load without disrupting the better downstream
  continuity already carried by pickup reuse

Implementation checkpoint:

- added an opt-in experiment gate,
  `LORR_HUGE_TWO_LEG_DIRECT_BYPASS_FORWARD_STEERING_ENABLE=1`
- scope is only `two_leg_first_at_next + origin=direct_bypass` candidates whose
  immediate chosen action is `CR`
- when enabled, the bounded planner may replace that `CR` with `FW` only if the
  forward cell is valid and its pickup-delivery Manhattan distance is no worse
  than the current distance plus
  `LORR_HUGE_TWO_LEG_DIRECT_BYPASS_FORWARD_STEERING_MAX_EXTRA_DISTANCE`
  (default `0`)
- new diagnostics report attempts, applied overrides, and rejected overrides in
  the `[LORR_HUGE_BOUNDED_PLANNER]` line
- default behavior is unchanged; this must remain an opt-in iron benchmark
  until checkpoint and full-horizon validation show a retained gain

2026-04-25 validation note:

- 20-tick smoke with `MAX_EXTRA_DISTANCE=0` confirmed the gate triggers
  (`10 attempts / 0 applied / 10 rejected`) and leaves behavior conservative
- 20-tick smoke with `MAX_EXTRA_DISTANCE=1` confirmed the override path changes
  actions (`84 attempts / 83 applied / 1 rejected`) without planner or schedule
  errors
- 1000-tick opt-in run with `MAX_EXTRA_DISTANCE=1` completed successfully:
  `342` tasks finished, planner mean `0.309912s`, and
  `122 attempts / 121 applied / 1 rejected`
- 1000-tick opt-in run with `MAX_EXTRA_DISTANCE=0` also completed
  successfully, but all candidates were rejected:
  `343` tasks finished, planner mean `0.325960s`, and
  `121 attempts / 0 applied / 121 rejected`
- same-config baseline without the new gate completed `345` tasks, planner mean
  `0.322987s`
- conclusion: the direct-bypass steering hook is mechanically valid and slightly
  cheaper in the `MAX_EXTRA_DISTANCE=1` short run, but it lost `3` tasks at
  1000 ticks; the conservative `MAX_EXTRA_DISTANCE=0` setting applied no
  overrides and still did not beat baseline. Keep it opt-in and do not promote
  it to default. The next iteration should either add an immediate
  shadow-quality check before committing the `CR -> FW` override or narrow the
  predicate beyond `two_leg_first_at_next + direct_bypass + CR`.

Second steering iteration:

- added `LORR_HUGE_TWO_LEG_DIRECT_BYPASS_FORWARD_STEERING_REQUIRE_CLEAR`
  (default true inside the opt-in forward steering experiment) and split forward
  steering rejects into distance / blocked / guided buckets
- the clear-cell gate did not explain the loss:
  - 20-tick `MAX_EXTRA_DISTANCE=1`: `84 attempts / 83 applied /
    1 distance-rejected / 0 blocked-rejected`
  - 1000-tick `MAX_EXTRA_DISTANCE=1`: `341` tasks, planner mean `0.336979s`,
    `120 attempts / 119 applied / 1 distance-rejected / 0 blocked-rejected`
- tested a guidance-backed commit gate via
  `LORR_HUGE_TWO_LEG_DIRECT_BYPASS_FORWARD_STEERING_REQUIRE_GUIDED=1`
  - 20-tick run rejected `9/10` candidates through the guided gate, but caused
    `numEntryTimeouts=1` and planner max near `3s`
  - keep this as explicit diagnostic only; do not enable by default
- added a cheaper, narrower U-turn countersteer experiment:
  `LORR_HUGE_TWO_LEG_DIRECT_BYPASS_U_TURN_COUNTERSTEER_ENABLE=1`
  - scope is only direct-bypass two-leg pickup candidates whose selected `CR`
    comes from a 180-degree target orientation, where `CR` vs `CCR` is locally
    symmetric
  - 20-tick smoke applied `44` countersteers with no timeout
  - 1000-tick run applied `64` countersteers, completed `344` tasks, and had
    planner mean `0.304638s`
- conclusion: countersteer is safer than the forward override and cheaper than
  guided shadow gating, but still misses the `345`-task baseline at 1000 ticks.
  Keep both steering variants opt-in. The next useful cut should combine the
  U-turn countersteer with a narrower downstream success signal instead of
  applying it to all direct-bypass U-turns.

Third steering iteration:

- added
  `LORR_HUGE_TWO_LEG_DIRECT_BYPASS_U_TURN_COUNTERSTEER_REQUIRE_SIDE_ADVANTAGE`
  (default true inside the opt-in U-turn countersteer experiment)
- the gate applies the `CR -> CCR` U-turn countersteer only when the `CCR` side
  has a strictly better one-step side score than the original `CR` side; blocked
  side cells receive an additional penalty
- 20-tick smoke reduced applied countersteers from `44` to `33`
  (`44 attempts / 33 applied / 11 side-rejected`) with no timeout
- 1000-tick run completed successfully with no timeout, but did not improve
  quality: `343` tasks, planner mean `0.302363s`,
  `61 attempts / 47 applied / 14 side-rejected`
- conclusion: the side-advantage gate reduces U-turn countersteer blast radius
  and keeps planner cost low, but quality moved further below both the `345`
  baseline and the `344` full-countersteer run. Keep it opt-in and do not
  promote this steering family without a direct rollout or task-completion
  validation signal.

Fourth continuation-policy iteration:

- stopped expanding the direct-bypass steering family after repeated negative
  A/B results and returned to the earlier retained relaxed-carryover heading
  signal
- promoted the existing iron-only relaxed final-leg carryover heading soft bias
  to default:
  - hard `target_heading_mode=0` remains active through tick `1000`
  - from tick `1001` through `2000`, relaxed carryover pool ordering now
    prefers lower `heading_bucket` instead of hard-rejecting non-forward samples
  - other scenes still default this soft bias off
- controlled-yield `all-quality-early` validation:
  - 1000 tick default: `344` tasks, planner mean `0.313893s`
  - 1000 tick with soft bias explicitly disabled: `344` tasks, planner mean
    `0.306429s`
  - 2000 tick default: `551` tasks, planner mean `0.343015s`
  - 2000 tick with soft bias explicitly disabled: `546` tasks, planner mean
    `0.337455s`
  - 5000 tick default: `1199` tasks, planner mean `0.502658s`
  - 5000 tick with soft bias explicitly disabled: `1195` tasks, planner mean
    `0.506026s`
  - 5000 tick with soft-bias window extended through tick `2500`: first run
    `1207` tasks / planner mean `0.511583s`; explicit repeat `1199` tasks /
    planner mean `0.521930s`; code-default validation `1199` tasks / planner
    mean `0.500747s`
  - 5000 tick with soft-bias window extended through tick `2250`: `1193`
    tasks, planner mean `0.515199s`
  - 5000 tick with soft-bias window extended through tick `3000`: `1197`
    tasks, planner mean `0.507563s`
  - all 5000 window runs had no entry timeout / planner error / schedule error
- variance diagnostic:
  - all compared runs used the same `delayIntervals` hash
    (`2c50c5701d5f8e1e`), so the single `2500 -> 1207` result was not caused
    by a different delay sample
  - the first event divergence between the first `2500` run and the repeat
    occurred at tick `432`: agent `2883` received task `829` three ticks earlier
    in the high run
  - the planner-cycle-43 logs already differed at tick `430`
    (`planner_ms=197.616` in the high run vs `291.071` in the repeat) and had
    different bounded-planner/yield counters, so the variance is upstream of
    later task generation
- conclusion: unlike action steering, the soft-bias change improves the first
  horizon where it can take effect (`+5` tasks at 2000) while leaving the 1000
  result unchanged in task count, and the 5000 disabled-control run confirms a
  retained `+4` task long-window gain at the original `2000` cutoff. Extending
  the window to `2500` produced one high run but did not reproduce, while
  `2250` and `3000` weaken to `1193` and `1197`; keep the iron default
  promotion at the `2000`-tick window. The next useful cut is not another
  broad cutoff sweep; it is a determinism/tie-break diagnostic around the
  bounded-planner frontier and guided-path selection near planner cycle `43`.
- added a default-off bounded-frontier trace for that next cut:
  - filters:
    `LORR_HUGE_BOUNDED_FRONTIER_TRACE_STEP`,
    `LORR_HUGE_BOUNDED_FRONTIER_TRACE_PLANNER_CYCLE`,
    `LORR_HUGE_BOUNDED_FRONTIER_TRACE_TIMESTEP`,
    `LORR_HUGE_BOUNDED_FRONTIER_TRACE_TIMESTEP_BEGIN`,
    `LORR_HUGE_BOUNDED_FRONTIER_TRACE_TIMESTEP_END`
  - payload:
    frontier order hash, unique-goal order hash, selected opened-wait count,
    guided-follow selected count, task-frontier handoff count, remaining guided
    budgets, and a bounded candidate-order head controlled by
    `LORR_HUGE_BOUNDED_FRONTIER_TRACE_HEAD_CAP`
  - `scripts/run_benchmark_case.sh` extracts matching lines into
    `traces/<case>.huge_bounded_frontier.trace.log` and post-rollout step
    hashes into `traces/<case>.huge_bounded_step.trace.log`
  - purpose: compare the high and repeat soft-bias runs at cycle `43` without
    changing default behavior, then decide whether the next change should
    target frontier ordering, guided-batch goal ordering, or local yield
    arbitration
  - first use narrowed repeat variance to planner cycle `39` / timestep `380`;
    cycle `38` step-0 frontier hashes still matched, while cycle `39` step-0
    diverged. The next diagnostic now compares post-step `action_hash` and
    `state_hash` inside cycle `38` to find which rollout step first produces a
    different simulated state

## Live Main Leaderboard Snapshot 2026-04-24

Online sources used for this refresh:

- `https://www.leagueofrobotrunners.org/api/get_all_competitions`
- `https://www.leagueofrobotrunners.org/api/leader_board?track=Combined&comp_id=69ddc7598fc62aa3a2f634ad`
- `https://www.leagueofrobotrunners.org/api/all_submissions?comp_id=69ddc7598fc62aa3a2f634ad&page=1`
- `https://expo25.leagueofrobotrunners.org/resources/No-Man-Sky.pdf`
- `https://expo25.leagueofrobotrunners.org/resources/Verstand.pdf`
- `https://expo25.leagueofrobotrunners.org/resources/Ausdroid-unimelb.pdf`
- `https://expo24.leagueofrobotrunners.org/resources/AIRLAB.pdf`
- `https://expo24.leagueofrobotrunners.org/resources/shadoks.pdf`

Current official round:

- `Main`
- active window: `2026-04-14T04:00:00Z` to `2026-07-23T12:00:00Z`
- daily limit: `5`

Current Combined snapshot:

- `S1mple` is rank `10/24` with score `7.802` on `2026-04-23T16:52:36.913Z`
- current leader is `Someone` with score `9.175` on `2026-04-22T13:45:47.239Z`
- current `Default Entry` score is `7.614`

Current `S1mple` per-instance gap to the current best value `1.0`:

| Instance | Score | Gap |
|---|---:|---:|
| iron | 0.438 | 0.562 |
| maze-B | 0.544 | 0.456 |
| maze-A | 0.564 | 0.436 |
| room-B | 0.628 | 0.372 |
| room-A | 0.632 | 0.368 |
| fulfill-B | 0.679 | 0.321 |
| fulfill-C | 0.724 | 0.276 |
| bos | 0.796 | 0.204 |
| rand-A | 0.890 | 0.110 |
| fulfill-A | 0.908 | 0.092 |
| orz | 1.000 | 0.000 |

Implications:

- `warehouse/fulfill` is no longer the first optimization target
- the largest family deficit is `maze + room`, but the largest single-instance
  deficit is `iron`
- `S1mple` is already strong on `orz`, `rand-A`, and `fulfill-A`
- relative to `Default Entry`, the branch is still behind on `iron`, `bos`,
  `fulfill-C`, `fulfill-A`, and `maze-B`

## Public Method Benchmark

The leaderboard does not expose the top teams' current implementation details,
so the method benchmark should come from the official Expo reports that already
match this competition family.

Best-fit public method families for the current gaps:

- `iron` / huge-instance:
  - `No Man's Sky 2025`
  - operation-footprint planning, EPIBT-style macro decisions, fast bounded
    scheduling, graph-guided routing
- `fulfill`:
  - `Verstand 2025`
  - congestion-aware MG-TAPF task assignment, especially first-goal congestion
    and requester overlap
- `maze` / `room`:
  - `Ausdroid 2025`, `AIRLAB 2024`, `Shadoks 2024`
  - centrality heuristics, deadlock escape, instance-specific planner lanes,
    localized repair instead of one global default

That changes the execution goal. The next round should not try to win by a
generic budget sweep. It should close the current leaderboard deficit by map
family using mechanism-specific changes that already have public method support.

## Optimization Order

### P0. Iron / Huge-Instance: staged proposal builder plus operation-footprint control

Target:

- recover `iron` first
- stop losing to `Default Entry` on the largest single-instance gap
- keep `orz`, `rand-A`, and `fulfill-A` untouched while doing it

Why first:

- current live leaderboard says `iron` is the largest single-instance deficit
- this branch is already below `Default Entry` on `iron`
- the current huge-instance route is modular enough to target directly
- public best-fit method evidence points to operation-footprint control, not a
  blind cap sweep

Implementation line:

- finish the first bounded episode builder as a real staged pool pipeline:
  - carryover
  - direct bypass
  - opened-task fresh handoff
  - unopened middle-leg fresh handoff
- keep all huge-instance proposal generation inside one comparable interface
- add pool-level diagnostics:
  - proposed / admitted / committed count by pool
  - pool yield by instance family
  - conflict and overlap reasons at admission
- refine the `carryover` quality line first:
  - freshness
  - staged slack
  - `system_eta` admission
- split `carryover_pool_blocked_system_eta` into subcases before any more
  ranking work:
  - `at_next`
  - source-goal vs target-goal ETA ready
  - bypass-shape vs non-bypass-shape
  - source-distance / target-distance relation
- couple the builder to `epibt_macro_repair` and huge-instance fallback only
  where operation-footprint evidence is positive
- treat `direct bypass` ranking as frozen for now unless new diagnostics show a
  non-zero promoted population
- do not spend time on budget-threshold sweeps until pool yield is stable

Primary files:

- `src/combined_track_planner_huge_instance_route.cpp`
- `src/combined_track_planner_huge_instance_pipeline.cpp`
- `src/combined_track_planner_external_facade_proposal_build.cpp`
- `src/combined_track_planner_epibt_macro_repair.cpp`
- `inc/combined_track_planner.h`
- `src/Entry.cpp`

Exit gate:

- `iron` checkpoint validation at `1000/2000/5000`
- repeated non-negative result against the early-heading-filter `iron` line
- retained baseline is now the validated early-heading-filter line:
  - `1000`: `local/benchmarks/iron_p0_relaxed_carryover_heading_default_20260424_2011`
  - `2000`: `local/benchmarks/iron_p0_relaxed_carryover_heading_default_20260424_2016`
  - `5000`: `local/benchmarks/iron_p0_relaxed_carryover_heading_forward_until1000_20260424_2004`
- explicit `Default Entry` parity checkpoint before any default-lane promotion

### P1. Maze + Room: topology-aware traffic plus localized repair

Target:

- recover `maze-A` / `maze-B`
- improve `room-A` without giving back `room-B`

Why second:

- `maze + room` is the largest combined family gap on the live leaderboard
- current evidence still rejects one global scheduler/planner default
- public best-fit methods point to centrality, deadlock escape, and
  instance-specific lanes rather than one universal route

Implementation line:

- extend scene/topology routing with reusable traffic signals:
  - corridor-mouth count
  - dead-end depth proxy
  - turn density
  - junction clustering
- bottleneck centrality proxy
- add topology-routed traffic behavior:
  - directional flow preference in narrow corridors
  - head-on contention damping near corridor mouths
  - local deadlock escape and short repair controller around brittle
    corridor/junction interactions
  - keep official executor restore untouched on brittle maze layouts

Primary files:

- `src/combined_track_profile.cpp`
- `src/combined_track_guidance.cpp`
- `src/combined_track_planner_external_policy.cpp`
- `src/combined_track_planner_runtime_support.cpp`
- `src/combined_track_planner_local_cluster.cpp`
- `src/combined_track_planner_windowed_subset.cpp`

Exit gate:

- synthetic topology proxy first
- then source-default public validation
- no promotion without `5000`-tick non-negative result

### P2. Fulfill: targeted warehouse continuation, not global retuning

Target:

- lift `fulfill-B` and `fulfill-C`
- preserve the current `fulfill-A` advantage
- do not let warehouse work dominate the whole roadmap again

Why third:

- live leaderboard says warehouse is behind, but it is not the first gap any
  more
- public best-fit evidence says the next warehouse gain should come from
  congestion-aware assignment and better proposal generation, not generic
  planner pressure
- the first staged-pool split is already in progress and can now continue under
  a narrower target

Implementation line:

- continue the staged pool builder work, but scope evaluation to
  `fulfill-B/C` first
- add first-goal congestion and requester-overlap signals before admission
- move optimistic carryover and direct bypass under the same pool diagnostics
  contract as fresh handoff
- keep warehouse changes off the default path unless repeated checkpoints stay
  non-negative on all three `fulfill` splits

Primary files:

- `src/combined_track_planner.cpp`
- `src/combined_track_planner_huge_instance_pipeline.cpp`
- `src/combined_track_scheduler.cpp`
- `inc/combined_track_planner.h`

Exit gate:

- repeated `fulfill-A/B/C` checkpoint non-regression
- no promotion if `fulfill-A` gives back its current lead

### P3. BOS / City: guidance and traffic before planner pressure

Target:

- raise `bos`
- avoid planner-heavy regressions on city-like traffic layouts

Why fourth:

- current positive signal is guidance / target-cost driven
- planner-only changes stayed weak or negative

Implementation line:

- extend city guidance cost shaping
- improve traffic-aware target selection near contested fronts
- keep planner pressure changes experimental until traffic layer stabilizes

Primary files:

- `src/combined_track_guidance.cpp`
- `src/combined_track_profile.cpp`
- `src/combined_track_planner_external_policy.cpp`

Exit gate:

- repeated public validation
- no regressions on current city-friendly defaults

### P4. Preservation / Regression Gates

Target:

- preserve `orz` line honours
- keep `rand-A` and `fulfill-A` near current strength
- stop accidentally trading a strong split for a weak one

Why needed:

- the current branch already has a few real strengths
- leaderboard climbing from rank `10` will come from closing the largest gaps,
  not from churning already-good splits

Implementation line:

- add family-specific retained baselines for:
  - `orz`
  - `rand-A`
  - `fulfill-A`
- require clean repeated comparison before any new default-path promotion on
  unrelated families

Primary files:

- `docs/benchmark_checkpoint_policy.md`
- `scripts/check_submission_guardrails.sh`
- experiment wrapper scripts under `scripts/`

Exit gate:

- no default-path merge without preserved non-regression on the retained
  strengths

## Execution Rules

Every algorithm task should follow the same discipline:

1. Start with checkpoint runs, not full `5000`-tick sweeps.
2. Use the correct retained baseline for that mechanism.
3. Promote only after repeated runs stay non-negative.
4. Do not mix structural refactors with algorithm behavior changes in one patch.
5. Do not run generic budget-threshold sweeps before proposal-generation
   diagnostics explain what is failing.
6. Do not treat total finished tasks as sufficient evidence when family-level
   score tradeoffs move in the wrong direction.

## Immediate Next Action

Start the new P0 on `iron`:

- keep `iron_p0_quality_eta_promotion_20260424_164137_fix` as the retained
  baseline
- stop iterating on direct-bypass ranking without new evidence
- add blocked-`system_eta` subcase diagnostics for the carryover pool
- identify which blocked subcase should be:
  - relaxed back into carryover admission
  - converted into a fresh staged proposal
  - left blocked
- validate only on `iron 1000/2000/5000` before returning to any
  `fulfill-B/C` work

## 2026-04-25 Continuation Notes

- added default-off executor and Entry boundary traces:
  - `LORR_EXECUTOR_BOUNDARY_TRACE_ENABLE`,
    `LORR_EXECUTOR_BOUNDARY_TRACE_TIMESTEP`,
    `LORR_EXECUTOR_BOUNDARY_TRACE_TIMESTEP_BEGIN`,
    `LORR_EXECUTOR_BOUNDARY_TRACE_TIMESTEP_END`
  - `LORR_ENTRY_BOUNDARY_TRACE_ENABLE`,
    `LORR_ENTRY_BOUNDARY_TRACE_TIMESTEP`,
    `LORR_ENTRY_BOUNDARY_TRACE_TIMESTEP_BEGIN`,
    `LORR_ENTRY_BOUNDARY_TRACE_TIMESTEP_END`
  - extracted by `scripts/run_benchmark_case.sh` into
    `traces/<case>.executor_boundary.trace.log` and
    `traces/<case>.entry_boundary.trace.log`
- executor boundary result:
  - `local/benchmarks/iron_executor_boundary_370_390_r01_20260425`
  - `local/benchmarks/iron_executor_boundary_370_390_r02_20260425`
  - first difference appeared at timestep `380`, phase
    `process_new_plan_begin`
  - only `plan_hash` differed; `staged_hash`, `system_hash`,
    `predicted_hash`, and `previous_hash` were identical
  - conclusion: executor state application is not the first divergence point
- Entry boundary result:
  - `local/benchmarks/iron_entry_boundary_370_390_r01_20260425`
  - `local/benchmarks/iron_entry_boundary_370_390_r02_20260425`
  - `after_scheduler` and `after_goal_update` were identical
  - first cross-run difference was `after_planner.plan_hash`
  - conclusion: current evidence points to planner output nondeterminism under
    identical schedule/goal/task inputs
- rejected stabilization attempts:
  - framework-level double buffering in `CompetitionSystem` removed the
    suspected shared-vector race but produced `numScheduleErrors=89`, so it
    was reverted
  - Entry-local schedule isolation broke `python_interface_test`, so it was
    reverted
- next cut:
  - keep the new traces default-off
  - localize planner nondeterminism inside bounded planner cycle `37-39`
  - prefer deterministic tie-break/sort fixes inside submission-owned planner
    code over framework-level scheduler/output-buffer changes

## 2026-04-25 Later Continuation Notes

- added default-off bounded final plan trace:
  - `LORR_HUGE_BOUNDED_PLAN_TRACE` is extracted into
    `traces/<case>.huge_bounded_plan.trace.log`
  - it reuses the bounded frontier trace filters; leave
    `LORR_HUGE_BOUNDED_FRONTIER_TRACE_STEP` unset to capture the final plan
  - fields include selected/actionful/forward/blocked counts, `plan_hash`,
    and per-step action hashes
- raised explicit diagnostic `LORR_HUGE_BOUNDED_FRONTIER_TRACE_HEAD_CAP`
  upper clamp to `512`; default trace head remains unchanged
- cycle localization:
  - cycle `38` frontier, step, and final plan traces matched across the
    checked pair
  - cycle `39` diverged at step `0` frontier input, before bounded action
    selection could explain it
  - `370-380` paired trace stayed equal through cycle `38` and diverged at
    timestep `380` / planner cycle `39`
- agent `9522` finding:
  - head512 frontier trace showed the same goal `2578583`, but current
    projected location differed: `2268938` vs `2267138`
  - joint frontier + planner/executor trace reproduced this at cycle `39`
  - executor true `system_location` was still identical at tick `380`
    (`2256330`), while staged queue length differed (`16` vs `15`)
  - tick `370` planner trace for the same agent matched; the split is
    consistent with async staged/predicted state observation between plan
    processing and simulation movement
- rejected stabilization attempt:
  - adding a `Simulator` state mutex compiled, but `python_interface_test`
    failed in `e2e_py_planner_short_sim` with double-free/corruption, so the
    change was reverted
- default-off algorithm experiment:
  - added `LORR_HUGE_BOUNDED_SYSTEM_FRONTIER_STATE_ENABLE=1` to score the
    initial bounded frontier from `system_states` while keeping rollout on the
    existing predicted `curr_states`
  - `local/benchmarks/iron_system_frontier_state_1000_20260425` finished
    `344` tasks at `1000` ticks, tying the retained default, but planner mean
    time increased to `0.334698s` and quality fallbacks rose to `31`
  - do not promote this switch to default without stronger `2000/5000` evidence
- active-cap window experiment:
  - added default-off `LORR_HUGE_PLANNER_ACTIVE_CAP_EARLY` and
    `LORR_HUGE_PLANNER_ACTIVE_CAP_EARLY_UNTIL_TIMESTEP`; when unset, the
    default active cap remains `512`
  - full-run `LORR_HUGE_PLANNER_ACTIVE_CAP=640` gave a short-window bump
    (`345` tasks at 1000 ticks) but fell to `549` at 2000 ticks
  - early `640` through tick `1000` improved 2000 ticks to `553`, but failed
    the long-window gate with only `1189` tasks at 5000 ticks versus the
    retained `1199`
  - early `640` through tick `500` also failed, landing at `550` tasks at
    2000 ticks
  - keep active cap `512` as default; the new early-cap knobs are diagnostic
    only
- projected-system drift handoff gate:
  - added default-off
    `LORR_HUGE_TASK_FRONTIER_HANDOFF_MAX_PROJECTED_SYSTEM_DISTANCE`; when set,
    task-frontier handoff is skipped for agents whose predicted frontier
    location is farther than that many Manhattan cells from `system_states`
  - threshold `12` tied 1000 ticks at `344` while reducing planner mean to
    `0.310609s`
  - threshold `16` improved 1000 ticks to `345`, but failed the 2000-tick gate
    with only `549` tasks and planner mean `0.349440s`
  - keep this as a diagnostic-only knob; do not enable by default
- system-at-next handoff judgment:
  - added `LORR_HUGE_TASK_FRONTIER_HANDOFF_SYSTEM_AT_NEXT_ENABLE`; when
    enabled, only the handoff predicates that mean "agent is at
    `task.locations[next_index]` use `system_states[agent]` instead of the
    projected frontier location
  - pathing, candidate goal, distance scoring, and frontier collection still
    use the existing predicted state, so the change is narrower than switching
    the whole frontier to `system_states`
  - opt-in `iron-example_10000` results:
    - 1000 ticks: `383` tasks, planner mean `0.398826s`
    - 2000 ticks: `778` tasks, planner mean `0.533399s`
    - 5000 ticks: `1691` tasks, planner mean `0.631901s`
  - promoted as an `iron_harvest` default only; non-iron huge profiles keep
    the switch default-off
- bounded-window follow-up under system-at-next:
  - `LORR_HUGE_BOUNDED_PLANNER_MAX_TIMESTEP=100` improved the promoted
    system-at-next line:
    - 1000 ticks: `448` tasks, planner mean `0.605639s`
    - 2000 ticks: `816` tasks, planner mean `0.652875s`
    - 5000 ticks: `1724` tasks, planner mean `0.678858s`
  - `LORR_HUGE_BOUNDED_PLANNER_MAX_TIMESTEP=50` then cleared the long-window
    gate:
    - 1000 ticks: `451` tasks, planner mean `0.637982s`
    - 2000 ticks: `821` tasks, planner mean `0.657253s`
    - 5000 ticks: `1731` tasks, planner mean `0.675842s`
  - promoted iron bounded window default from `500` to `50`; quality improves
    over both the original system-at-next default and the intermediate `100`
    default while keeping `maxPlannerTime` below the tested public-checkpoint
    failure zone
  - code-default validation after promotion:
    `local/benchmarks/iron_system_at_next_window100_default_1000_20260425`
    completed `447` tasks with planner mean `0.610033s` and no errors
  - final code-default validation after promoting `50`:
    `local/benchmarks/iron_system_at_next_window50_default_1000_20260425`
    completed `453` tasks with planner mean `0.633003s` and no errors
  - shorter `LORR_HUGE_BOUNDED_PLANNER_MAX_TIMESTEP=25` tied the code-default
    short-window task count (`453` at 1000 ticks), but increased planner mean
    to `0.662370s`; keep `50` as the default
- bounded-window default-fallback cap experiment:
  - added diagnostic-only
    `LORR_HUGE_BOUNDED_WINDOW_DEFAULT_FALLBACK_LIMIT_MS`; unset/default `-1`
    preserves the existing full-budget `DefaultPlanner` fallback after the
    bounded window expires
  - added
    `LORR_HUGE_BOUNDED_WINDOW_DEFAULT_FALLBACK_LIMIT_UNTIL_TIMESTEP` so the
    cap can be scoped to early ticks; both knobs are guardrail allow-listed
  - full-run cap results under the retained window-50 line:
    - `500ms`: 1000 ticks dropped to `356` tasks despite mean `0.159964s`
    - `800ms`: 1000 ticks reached `451` tasks with mean `0.472597s`
    - `750ms`: 1000 ticks reached `454` tasks with mean `0.416218s`, and
      2000 ticks reached `826` tasks with mean `0.432267s`, but 5000 ticks
      collapsed to `1183` tasks
  - early-scoped `750ms` cap:
    - until tick `2000`: 5000 ticks recovered to `1679` tasks, still below
      the retained `1731` gate
    - until tick `1000`: 2000 ticks tied the retained `821` tasks with lower
      mean `0.549891s`, but 5000 ticks reached only `1728` tasks
  - follow-up boundary sweep rejected default promotion:
    - `850ms` until tick `1000`: 1000 ticks tied `453` tasks with lower mean
      `0.519040s`, and 2000 ticks reached `823` tasks with mean `0.596294s`,
      but 5000 ticks fell to `1725` tasks
    - `750ms` until tick `500`: 1000 ticks fell to `452` tasks despite lower
      mean `0.533952s`
    - `1000ms` until tick `1000`: 1000 ticks fell to `451` tasks with mean
      `0.638094s`, giving neither a quality nor timing win
  - keep both fallback-cap knobs diagnostic-only; they are useful for timing
    probes, but the long-window gate does not justify a default change
- completion-candidate congestion penalty follow-up:
  - under the retained system-at-next + bounded-window-50 line, reducing
    `LORR_HUGE_COMPLETION_CONGESTION_PENALTY_WEIGHT` from the previous iron
    default `2` to `1` improved all tested horizons:
    - 1000 ticks: `457` tasks, planner mean `0.643410s`
    - 2000 ticks: `824` tasks, planner mean `0.647369s`
    - 5000 ticks: `1741` tasks, planner mean `0.674933s`
  - the 5000-tick run clears the retained long-window gate (`1731` tasks,
    planner mean `0.675842s`) while preserving the same bounded-planner
    invocation count and window fallback count (`7` and `494`)
  - promoted the iron default completion congestion penalty weight from `2`
    to `1`; non-iron huge profiles keep the default `0`
  - code-default validation after promotion:
    `local/benchmarks/iron_completion_weight1_default_1000_20260425`
    completed `460` tasks with planner mean `0.627986s` and no errors
- completion-candidate age/bin-size sweep:
  - `LORR_HUGE_COMPLETION_AGE_CREDIT_DIVISOR=4` reached `459` tasks at 1000
    ticks with planner mean `0.628501s`; stronger age credit did not beat the
    retained code default
  - `LORR_HUGE_COMPLETION_AGE_CREDIT_DIVISOR=8` reached only `458` tasks at
    1000 ticks with planner mean `0.652654s`; weaker age credit is also worse
  - `LORR_HUGE_COMPLETION_CANDIDATE_BIN_SIZE=24` showed useful diagnostic
    signal:
    - 1000 ticks: `461` tasks, planner mean `0.628241s`
    - 2000 ticks: `829` tasks, planner mean `0.657592s`
    - 5000 ticks: `1741` tasks, planner mean `0.665866s`
  - however, an attempted code-default promotion of bin size `24` validated at
    only `459` tasks for 1000 ticks, below the retained default validation
    (`460` tasks); keep the bin size default at `32`
  - `LORR_HUGE_COMPLETION_CANDIDATE_BIN_SIZE=28` fell to `454` tasks at 1000
    ticks despite planner mean `0.626578s`, so the bin-size sweep is retained
    as diagnostic-only for now
- completion-candidate pickup/remaining weight sweep:
  - added diagnostic-only selector weights
    `LORR_HUGE_COMPLETION_PICKUP_COST_WEIGHT` and
    `LORR_HUGE_COMPLETION_REMAINING_COST_WEIGHT`; both default to `1`, so the
    retained score remains
    `pickup_cost + remaining_cost + congestion_penalty - age_credit`
  - increasing remaining-cost weight to `2` was strongly negative:
    `455` tasks at 1000 ticks with planner mean `0.633469s`; favoring shorter
    tail work appears to hurt assignability under the current binned-agent
    candidate filter
  - increasing pickup-cost weight to `2` reached only `459` tasks at 1000
    ticks with planner mean `0.631569s`; favoring immediately nearby pickups
    also does not beat the retained line
  - keep both weights at `1`. This rejects the simple linear reweighting
    branch; the next completion-selector cut needs a stateful feature
    (for example finish-area congestion or selected-task diversity), not a
    global pickup/remaining scalar
- completion-candidate finish diversity probe:
  - added default-off diagnostic finish-bin diversity controls:
    `LORR_HUGE_COMPLETION_FINISH_DIVERSITY_ENABLE`,
    `LORR_HUGE_COMPLETION_FINISH_DIVERSITY_RESERVE_PCT`, and
    `LORR_HUGE_COMPLETION_FINISH_DIVERSITY_MAX_PER_BIN`
  - with the default reserve shape (`20%` reserve, max `4` selected tasks per
    finish bin), 1000 ticks finished only `456` tasks with planner mean
    `0.629425s`, below the retained `460`-task default
  - a narrower reserve shape (`5%` reserve, max `8` selected tasks per finish
    bin) improved the probe but still reached only `458` tasks with planner
    mean `0.629635s`
  - the negative result suggests finish-area over-diversification is removing
    too many high-quality completion candidates before assignment can exploit
    them. Keep the diversity path disabled; future completion-selector work
    should validate direct finish feasibility or requester/worker pairing
    quality before reserving lower-ranked finish bins
- completion-candidate pairing-credit probe:
  - added default-off diagnostic requester/worker pairing controls:
    `LORR_HUGE_COMPLETION_PAIRING_CREDIT_ENABLE`,
    `LORR_HUGE_COMPLETION_PAIRING_CREDIT_SLACK`,
    `LORR_HUGE_COMPLETION_PAIRING_CREDIT_MAX_AGENTS`, and
    `LORR_HUGE_COMPLETION_PAIRING_CREDIT_WEIGHT`
  - the probe counts free agents within `nearest pickup distance + slack` for
    each candidate pickup and subtracts a bounded credit from the completion
    selector score; this tests whether tasks with more near interchangeable
    workers should survive the pre-assignment candidate cut
  - default pairing credit (`slack=16`, max `8` agents, weight `4`) finished
    only `458` tasks at 1000 ticks with planner mean `0.629024s`
  - a weaker tie-breaker shape (`slack=8`, max `4` agents, weight `1`) improved
    timing but still reached only `459` tasks with planner mean `0.625956s`
  - keep the pairing-credit path disabled. Pickup-side worker multiplicity is
    not enough to recover the missing early completions; the next selector cut
    should either use the actual assignment lower-bound matrix or validate
    short-horizon finish feasibility for the selected agent-task edge
- assignment/candidate boundary sweep:
  - `LORR_HUGE_ASSIGNMENT_REGION_LIMITED_ENABLE=1` with the default radius
    `2` reached `459` tasks at 1000 ticks with planner mean `0.626172s`;
    region-limited assignment found all assignments through binned hits, but
    the changed matching order did not beat the retained `460`-task default
  - `LORR_SCHEDULER_ASSIGNMENT_CONGESTION_AWARE_ENABLE=1` reached `459`
    tasks at 1000 ticks with planner mean `0.629390s`; assignment-side
    congestion scoring is not promoted
  - `LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_EXTRACTION_ENABLE=1` tied the
    retained default at `460` tasks, but planner mean increased to
    `0.635608s` and max planner time to `0.727089s`; keep disabled for iron
  - `LORR_HUGE_COMPLETION_CONGESTION_PENALTY_WEIGHT=0` fell to `454` tasks at
    1000 ticks, confirming the promoted weight `1` is still the best retained
    boundary among tested values
  - disabling `LORR_HUGE_COMPLETION_CANDIDATE_SELECTION_ENABLE` collapsed 1000
    ticks to `26` tasks; the completion candidate selector remains a required
    component rather than an optional timing optimization
- opened-wait guided-step probe:
  - enabling `LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_STEP_ENABLE=1`
    reached only `458` tasks at 1000 ticks with planner mean `0.647027s`
  - the run did not materially improve the opened-wait counters over the
    retained default: selected stayed at `2`, guided actions stayed at `4`,
    guided follow actions stayed at `3`, and the bounded planner still had
    `93` default fallbacks
  - keep guided-step disabled by default; the retained guided escape/follow
    path already captures the useful opened-wait signal in this profile
- proactive requester corridor probe:
  - enabling `LORR_HUGE_PROACTIVE_REQUESTER_CORRIDOR_ENABLE=1` activated the
    previously idle requester-corridor path (`55` proactive candidates, `15`
    proactive corridors, `52` requester-corridor reservations)
  - quality moved the wrong way: 1000 ticks finished `457` tasks with planner
    mean `0.641062s`, below the retained `460`-task code default
  - do not promote or expand this switch to 2000/5000 yet; the added corridor
    reservations are not translating into enough early completions under the
    current system-at-next/window-50 line
- local PIBT priority probe:
  - enabling `LORR_HUGE_LOCAL_PIBT_PRIORITY_ENABLE=1` tied the retained
    1000-tick task count at `460`
  - planner mean was slightly worse (`0.630675s` vs retained `0.627986s`),
    while max planner time improved modestly (`0.705248s` vs `0.716809s`)
  - keep the switch disabled for now; a max-time-only improvement without a
    task-count or mean-time gain is not enough to change the iron default
- task-frontier idle-critical probe:
  - enabling `LORR_HUGE_TASK_FRONTIER_IDLE_CRITICAL_ENABLE=1` reached `459`
    tasks at 1000 ticks with planner mean `0.639317s`
  - critical requester attempts increased from the retained default's `1` to
    `2`, but this did not translate into more completions
  - keep idle-critical disabled; the extra critical handling is slightly
    harmful under the retained system-at-next/window-50/default-completion line
- opened staged-priority probe:
  - enabling `LORR_HUGE_TASK_FRONTIER_OPENED_STAGED_PRIORITY_ENABLE=1` also
    reached only `459` tasks at 1000 ticks with planner mean `0.632807s`
  - opened-wait selected/guided counters stayed identical to the retained
    default (`2` selected, `4` guided actions, `3` guided-follow actions), so
    this priority path is not moving the actual opened-wait bottleneck
  - keep staged priority disabled
- task-frontier continuation probe:
  - enabling `LORR_HUGE_TASK_FRONTIER_CONTINUATION_ENABLE=1` strongly changed
    the bounded planner internals: continuation actions rose from `22` to
    `1176`, simulated advances rose from `0` to `1053`, and bounded forward
    actions rose from `9651` to `10747`
  - the improved local action mix still finished only `459` tasks at 1000
    ticks, with planner mean `0.628382s`
  - do not promote the broad continuation switch; it improves rollout-looking
    movement but does not clear the retained `460`-task early-completion gate.
    The useful next cut is a completion-aware continuation predicate rather
    than enabling continuation for the whole task-frontier bucket
- completion-aware continuation merge experiment:
  - added diagnostic-only
    `LORR_HUGE_TASK_FRONTIER_CONTINUATION_MERGE_ACTIVE_ENABLE=1`; this keeps
    the normal active frontier and its handoff/opened-wait metadata, then only
    overrides an agent's goal with the simulated continuation target when the
    candidate passes the continuation gate
  - added `LORR_HUGE_TASK_FRONTIER_CONTINUATION_FINAL_TARGET_ONLY` (default
    true for the merge experiment) and
    `LORR_HUGE_TASK_FRONTIER_CONTINUATION_MAX_TARGET_DISTANCE` to limit the
    override blast radius
  - unrestricted merge preserved handoff/opened-wait counters but was still too
    broad: 1000 ticks finished `456` tasks with planner mean `0.645083s`,
    continuation actions `1186`, and simulated advances `1053`
  - distance-limited merge was safer but still below the retained default:
    - max target distance `8`: `459` tasks, planner mean `0.634056s`,
      continuation actions `26`
    - max target distance `4`: `459` tasks, planner mean `0.627211s`,
      continuation actions `22`
  - keep all merge continuation knobs diagnostic-only. Even near-target
    continuation can perturb the retained `460`-task line, so the next
    algorithm cut should not be another continuation-width sweep; return to
    completion selector ranking or add a direct task-finish validation signal
    before overriding frontier goals
- pickup-density selector promotion, 2026-04-26:
  - corrected the earlier `209/218 @1000` pickup-density notes: those runs did
    not enable the iron combined planner/scheduler path, so their huge counters
    stayed at zero and they are invalid selector measurements
  - added scene-scoped controls:
    `LORR_<SCENE>_HUGE_COMPLETION_PICKUP_DENSITY_PENALTY_WEIGHT`,
    `LORR_<SCENE>_HUGE_COMPLETION_PICKUP_DENSITY_CREDIT_WEIGHT`,
    `LORR_<SCENE>_HUGE_COMPLETION_PICKUP_DENSITY_PENALTY_FREE_COUNT`,
    `LORR_<SCENE>_HUGE_COMPLETION_PICKUP_DENSITY_START_TIMESTEP`, and
    `LORR_<SCENE>_HUGE_COMPLETION_PICKUP_DENSITY_END_TIMESTEP`; legacy global
    keys still work
  - valid iron activation requires
    `LORR_COMBINED_SCHEDULER_ENABLE=1`,
    `LORR_COMBINED_PLANNER_ENABLE=1`,
    `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=iron_harvest`,
    `LORR_IRON_HARVEST_EXPERIMENTAL_SCHEDULER_ENABLE=1`, and
    `LORR_IRON_HARVEST_EXPERIMENTAL_PLANNER_ENABLE=1`
  - with the valid activation, `penalty weight=2` reached `461 @1000` and
    `824 @2000`; the full-run version fell to `1738 @5000`, below the retained
    `1741` gate
  - limiting the density penalty to the early phase with
    `END_TIMESTEP=2000` reached `1745 @5000`, so the retained iron combined
    path now defaults to pickup-density penalty `2` until tick `2000` only;
    non-iron huge profiles keep the default `0`
  - follow-up local sweeps did not beat the promoted line:
    `END_TIMESTEP=1500` reached only `823 @2000`, `penalty weight=3` reached
    `459 @1000`, `free_count=1` reached `460 @1000`, and `free_count=3`
    reached `458 @1000`; keep `weight=2,end=2000,free_count=2` as the current
    iron gate

## Leaderboard Snapshot and Replan 2026-04-25

Source: `https://www.leagueofrobotrunners.org/leaderboard`, active `Main`
round API snapshot fetched on 2026-04-25. The page uses
`/api/leader_board?track=Combined&comp_id=69ddc7598fc62aa3a2f634ad` and
`/api/all_submissions?comp_id=69ddc7598fc62aa3a2f634ad&page=N`.

Current online position:

- best `Combined` submission for our team (`LORR26_BomBooooo` / `S1mple`) is
  `7.658777` from `2026-04-24T02:38:20Z`
- this is `#3` on the `Combined` board and `#5` on the all-track board in the
  fetched snapshot
- the later successful submission at `2026-04-24T17:24:26Z` fell to
  `7.310448`, so recent online movement regressed total score despite a small
  `iron` and `bos` gain
- top `Combined` reference points:
  - `YxuanwKeith`: `9.997`
  - `Trzy Kwaterki`: `8.275`
  - `S1mple`: `7.659`

Our successful online trend:

| UTC time | score | iron | fulfill total | rand-A | orz | bos | note |
|---|---:|---:|---:|---:|---:|---:|---|
| 2026-04-14 18:52 | 2.838 | 0 | 9046 | 1792 | 373 | 55 | first success; `bos` invalid |
| 2026-04-15 19:25 | 3.161 | 300 | 6250 | 1758 | 373 | 3904 | fixed most invalid-output issues |
| 2026-04-16 08:51 | 3.595 | 4686 | 5774 | 1697 | 2874 | 2279 | first large `iron` / `orz` jump |
| 2026-04-17 18:53 | 3.536 | 5130 | 5824 | 1631 | 2815 | 2446 | small `iron` gain, total regression |
| 2026-04-18 04:09 | 6.788 | 15344 | 35884 | 5562 | 2992 | 6516 | major scheduler/default-lane jump |
| 2026-04-21 01:34 | 7.282 | 11553 | 35537 | 6279 | 2983 | 6187 | total improves via non-iron cases |
| 2026-04-22 16:33 | 7.327 | 11617 | 36111 | 6657 | 2937 | 6034 | gradual random/warehouse gain |
| 2026-04-23 16:52 | 7.432 | 11550 | 35710 | 6738 | 3614 | 6272 | `orz` reaches current virtual best |
| 2026-04-24 02:38 | 7.659 | 11556 | 36477 | 6803 | 2745 | 6270 | current best total |
| 2026-04-24 17:24 | 7.310 | 11569 | 36332 | 6197 | 2884 | 6764 | regression: `rand-A`, maze, fulfill-A/C |

Best-row gap against current virtual best:

| instance | ours | virtual best | ratio | gap |
|---|---:|---:|---:|---:|
| iron | 11556 | 55839 | 0.207 | 44283 |
| fulfill-B | 19605 | 28734 | 0.682 | 9129 |
| fulfill-C | 5398 | 8493 | 0.636 | 3095 |
| bos | 6270 | 7878 | 0.796 | 1608 |
| fulfill-A | 11474 | 12637 | 0.908 | 1163 |
| orz | 2745 | 3614 | 0.760 | 869 |
| rand-A | 6803 | 7575 | 0.898 | 772 |
| room-B | 484 | 631 | 0.767 | 147 |
| room-A | 342 | 473 | 0.723 | 131 |
| maze-B | 146 | 226 | 0.646 | 80 |
| maze-A | 105 | 165 | 0.636 | 60 |

Interpretation:

- `iron` is still the largest absolute gap, but the online trend shows that
  recent `iron`-focused work has produced only small leaderboard-visible gains
  while creating real regression risk in `rand-A`, maze, and warehouse cases
- the current local iron line (`460` tasks at 1000 ticks and `1741` at 5000 on
  the public proxy) is not enough evidence for online-score promotion unless it
  is paired with a full default-suite regression check
- `orz` already hit the current virtual best once, so further ORZ work should
  be guarded tightly; it is now more important not to regress ORZ while tuning
  other profiles
- `fulfill-B/C`, `bos`, and `room/maze` together represent a more reliable
  total-score path than another broad iron-only sweep
- online failures and canceled runs remain part of the trend; any default-path
  change must run guardrails plus clean-env smoke before submission

Replanned priorities:

1. Restore and protect the best online total line.
   - Treat the `2026-04-24T02:38:20Z` row as the online baseline.
   - Before further promotion, run a clean default suite across `iron`,
     `fulfill`, `rand`, `orz`, `bos`, `room`, and `maze` proxies and compare
     against the pre-iron-focused local checkpoint where available.
   - Any change that improves `iron` but loses `rand-A` or `fulfill-A/C` should
     stay diagnostic-only unless it has a larger total-score projection.

2. Move iron work from broad frontier overrides to assignment-aware validation.
   - Closed branches: continuation width, finish-bin diversity, pickup/remaining
     scalar weights, pairing-agent-count credit, proactive requester corridor,
     and opened-wait scalar tuning.
   - Next useful cut is to connect completion candidate pruning to the actual
     assignment lower-bound matrix, or to run a short-horizon finish-feasibility
     check for selected agent-task edges.
   - Promotion gate: beat the retained `460`-task 1000-tick proxy and preserve
     2000/5000, then pass the full default-suite regression.

3. Rebalance non-iron profiles before another iron-only default change.
   - `fulfill-B/C` and `bos` have large remaining absolute gaps; inspect whether
     the scheduler candidate lanes that helped `fulfill-A` are under-selecting
     long-corridor or high-throughput warehouse tasks.
   - `rand-A` dropped by `606` tasks in the latest successful online row; add a
     local random regression checkpoint to every default-path scheduler change.
   - `room/maze` have small absolute gaps but weak ratios; avoid planner changes
     that assume huge-instance density when the scene profile is sparse or
     narrow.

4. Submission hygiene gate.
   - Because the latest repository is ahead of the submitted online line, do not
     submit the current branch solely on the `iron` proxy improvements.
   - Required next validation batch:
     `cmake --build build -j 4`,
     `ctest --test-dir build --output-on-failure`,
     `./scripts/check_submission_guardrails.sh --strict`, and a clean-env
     multi-case benchmark summary.

## Execution Update 2026-04-25

GPU policy: all local tests and benchmarks in this phase are run with
`CUDA_VISIBLE_DEVICES=0` to avoid occupying later GPUs.

Attempted the planned assignment-aware direction by adding a guarded
`LORR_HUGE_COMPLETION_GUIDED_REFINE_ENABLE` diagnostic path. The path re-scores
the current huge-instance completion candidate prefix with CUDA guided
agent-to-pickup lower bounds before selecting the bounded task batch.

Result:

- default-on guided refine was rejected immediately: the mixed clean-default
  `iron` run reached only about `151` finished tasks by 1000 ticks and entered
  repeated planner timeouts after roughly 1584 ticks
- the feature is therefore default-off and diagnostic-only; the benchmark parser
  now records guided-refine counters so future opt-in experiments are visible in
  meta summaries
- default-off guardrail run:
  `local/benchmarks/iron_guided_refine_default_off_guard_20260425` finished
  `459` tasks at 1000 ticks with planner mean `0.621625s` and
  `hugeCompletionSchedulerGuidedRefineRequested=0`

Conclusion: pure guided pickup re-ranking is too disruptive even when applied
only to the preselected prefix. The next assignment-aware cut should not reorder
the task batch directly; instead use guided costs as a rejection or tie-breaker
only when Manhattan and guided costs disagree by a large threshold, or validate
the final agent-task edge after the existing selector has chosen it.

## Per-Environment Optimization Plan 2026-04-25

This section records the post-leaderboard tuning summary plus public MAPF/LORR
research scan. The main planning constraint is that all local tests and
benchmarks must run on GPU 0 via `CUDA_VISIBLE_DEVICES=0`.

Public reference points used for direction:

- LoRR frames the task as real-time, large-scale, lifelong MAPF/MAPD benchmark
  evaluation with heterogeneous map families. This supports keeping profile
  specific behavior instead of promoting one global heuristic.
- PIBT remains a good real-time base because it provides bounded, online
  priority-inheritance behavior.
- RHCR-style rolling horizon methods are most relevant to warehouse-like
  lifelong task streams, where newly revealed tasks and local congestion are
  more important than one-shot optimality.
- MAPF-LNS and MAPF-LNS2 ideas are useful as local repair tools for random/open
  maps and local conflict clusters, but are too risky as full default
  replacement in the current real-time loop.
- LoRR team reports emphasize graph guidance, traffic-rule overlays,
  multi-action PIBT variants, and tight scheduler/pathfinder coupling.

Cross-cutting lessons from local tuning:

- `iron` has the largest absolute leaderboard gap, but broad frontier overrides
  and direct candidate re-ranking are high-risk. The failed guided-refine
  experiment shows that more accurate pickup lower bounds can still destroy
  throughput if they reorder the bounded task batch too aggressively.
- `bos` improved substantially through city completion/congestion-aware
  scheduling, so city-like maps should continue along bin-level flow and
  completion placement rather than huge-instance frontier logic.
- `fulfill` and `rand` must be treated as total-score guardrails. Any default
  path change that improves `iron` but drops these cases should stay diagnostic.
- `orz` has already reached a strong online line once, so further work should be
  conservative and profile-gated.
- `room` and `maze` have smaller absolute gaps but weak ratios; topology-aware
  local rules should be preferred over dense-map heuristics.

Environment-specific next steps:

| environment | current read | targeted optimization |
|---|---|---|
| `iron` | largest absolute gap; current retained local line is about `459` to `460` tasks at 1000 ticks; direct guided pickup re-ranking regressed to about `151` by 1000 ticks | keep guided refine default-off; use guided costs only as a large-disagreement reject gate or tie-breaker; validate final selected agent-task edges with a short-horizon feasibility check before promotion |
| `fulfill` | large online B/C gap; local best around `7875`, current protected line around `7759` | tune scheduler active cap, task age credit, pickup/delivery suffix balance, and region/station distribution; avoid flooding the same long corridor; consider RHCR-style local cleanup only in high-throughput corridors |
| `rand` | highly sensitive regression guardrail; latest online row lost about `606` on `rand-A` | keep random in every default scheduler regression batch; preserve region-limited candidate extraction; explore tiny local LNS/repair for conflict clusters without changing global ordering |
| `bos` / city | city congestion-aware completion is proven useful; local `bos=2529` is near current local best | continue pickup+finish bin congestion scoring and trunk-road flow penalties; experiment with soft directional guidance guarded by connectivity checks; do not import huge iron frontier overrides |
| `orz` / game | online score has already hit a strong line; regression risk dominates | keep flowcap/budget-only protection; try multi-action PIBT or small local action catalog only behind game-profile gates; require 1000/3000 smoke before 5000 |
| `room` | portal and doorway contention dominate | identify room entrances/portals; add light reservation or alternating priority around door cells; distribute tasks away from overused room entrances |
| `maze` | narrow corridors, dead ends, and junction topology dominate | cache corridor/dead-end/junction structure; use token/directional lock before entering narrow corridors; prioritize dead-end tasks to nearby correctly oriented agents; avoid dense huge-instance strategy |

Recommended execution order:

1. Establish a unified post-commit clean-default baseline for `rand`, `fulfill`,
   `bos`, and `iron` before the next promoted default change.
2. Implement an `iron` guided-cost disagreement gate that never directly sorts
   the full candidate prefix.
3. Implement `fulfill` region/station balancing in the scheduler.
4. Add `maze`/`room` topology probes and portal/corridor-specific local rules.
5. Keep `orz` mostly in protection mode unless a profile-gated local repair
   shows clear smoke-test gains.

## Guided Reject Experiment 2026-04-25

Execution update for the second `iron` guided-cost direction:

- Direct guided reject gate, opt-in only:
  `local/benchmarks/iron_guided_reject_gate_20260425` finished `164` tasks at
  1000 ticks, hit `300` entry timeouts, and had planner mean `1.135204s`.
- Probe-capped guided reject gate, opt-in only:
  `local/benchmarks/iron_guided_reject_gate_capped_20260425` finished `149`
  tasks at 1000 ticks, hit `300` entry timeouts, and had planner mean
  `1.14658s`.
- Both variants are far below the default-off guardrail line of `459` finished
  tasks on the same `iron` 1000-tick smoke.

Conclusion: guided lower-bound calls inside the huge-completion scheduler loop
are still too expensive and too disruptive, even when used as a large-delta
reject gate and even when the probe agent set is capped. Keep all guided
reject/refine switches default-off and diagnostic-only.

Updated optimization rule: the next promoted `iron` attempt should avoid
per-candidate guided search during scheduler selection. If guided information is
used again, it should be precomputed, sampled offline, or applied only after the
existing selector has chosen a very small number of final assignment edges.

## Warehouse Cap Sweep 2026-04-25

After closing the guided-cost `iron` direction, the next low-risk default change
targeted public `fulfill` active-task pressure. All runs used GPU 0.

`fulfill-example_2500`, 1000 ticks:

| cap | finished | entry timeouts | planner mean |
|---:|---:|---:|---:|
| 496 current default | 286 | 0 | 0.903400s |
| 448 | 288 | 0 | 0.903071s |
| 384 | 301 | 0 | 0.902745s |
| 320 | 295 | 0 | 0.903042s |

5000-tick validation:

| cap | finished | entry timeouts | planner mean |
|---:|---:|---:|---:|
| 496 protected reference | 7759 | 0 | previous clean-default line |
| 384 | 7552 | 0 | 0.909809s |
| 528 | 7648 | 0 | 0.910690s |

Decision update: reject `384` as a default despite the 1000-tick gain. It loses
`207` tasks by 5000 ticks. Also reject `528`; it recovers part of the loss but
still trails the protected reference by `111` tasks. Restore the large-warehouse
default active-task cap to `496`; future warehouse cap changes must clear the
5000-tick guardrail, not only the first 1000 ticks.

## Maze Component Screen 2026-04-25

After rejecting broad warehouse cap changes, the next check was whether `maze`
should inherit any of the combined planner / scheduler / executor components.
All runs used GPU 0 on `maze-128-128-10.map`, 1000 ticks.

| variant | finished | entry timeouts | planner mean |
|---|---:|---:|---:|
| official/default path | 101 | 0 | 0.880562s |
| scheduler only | 98 | 0 | 0.880563s |
| executor only | 91 | 0 | 0.880536s |
| planner only | 96 | 0 | 0.880592s |

Decision update: keep broad combined components disabled for `maze` defaults.
The losses are small but consistent across all single-component probes, and
planner cost is effectively unchanged, so this is a quality regression rather
than a runtime tradeoff. The next `maze` work should be topology-specific:
dead-end / corridor / junction admission rules, local task ordering, or
diagnostics that explain blocked movement inside narrow structures. Do not
promote a broad `maze` scheduler, planner, or executor default without first
showing a topology-local reason and a repeatable 1000 -> 5000 validation path.

## Room Scheduler Suffix Screen 2026-04-25

The next `room` pass tested whether the default scheduler's completion-suffix
signal was too weak, too strong, or being masked by generic congestion
penalties. All runs used GPU 0 on `room-example_150.json`, 1000 ticks.

| variant | finished | entry timeouts | planner mean |
|---|---:|---:|---:|
| default before suffix-weight knob | 175 | 0 | 0.883484s |
| assignment congestion enabled | 173 | 0 | 0.883610s |
| guided task suffix disabled | 128 | 0 | 0.884835s |
| suffix weight 75% | 161 | 0 | 0.883630s |
| suffix weight 125% | 167 | 0 | 0.883528s |
| default after suffix-weight knob | 176 | 0 | 0.883530s |

Implementation update: add default-neutral
`LORR_SCHEDULER_TASK_SUFFIX_WEIGHT_PCT`, clamped to `0..400`, and forward it
through benchmark/guardrail wrappers. The default stays `100`, so this is a
diagnostic knob rather than a promoted scoring change.

Decision update: do not promote assignment congestion or suffix scaling for
`room`. The existing guided suffix is a critical positive signal, but both
weakening and strengthening it hurt the 1000-tick checkpoint. Future `room`
work should not be scalar suffix tuning; it should distinguish portal/doorway
tasks from ordinary room-internal tasks and apply local contention rules only
near those choke points.

## Room Portal Task Penalty 2026-04-25

The next `room` attempt implemented that local rule directly. The scheduler now
detects portal cells as straight degree-2 cells with walls on both perpendicular
sides, builds a cached distance-to-portal map, and applies
`LORR_ROOM_PORTAL_TASK_ADJUSTMENT` to tasks whose current target is within
`LORR_ROOM_PORTAL_TASK_RADIUS` cells of a portal. The environment override
remains signed and clamped to `-512..512`.

All runs used GPU 0 on `room-example_150.json`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| current default | 1000 | 176 | 0 | 0.883530s |
| portal penalty `+16`, radius `2` | 1000 | 179 | 0 | 0.883520s |
| portal credit `-16`, radius `2` | 1000 | 168 | 0 | 0.883582s |
| current default | 5000 | 410 | 0 | 0.884418s |
| portal penalty `+16`, radius `2` | 5000 | 439 | 0 | 0.884232s |
| promoted default, no env override | 1000 | 171 | 0 | 0.883653s |
| promoted default, no env override | 5000 | 425 | 0 | 0.884187s |

Decision update: promote the portal penalty as a `room` default. The direction
matches the topology hypothesis: prioritizing portal-adjacent current targets is
bad, while lightly delaying them improves the 5000-tick checkpoint without a
planner-cost increase. The short 1000-tick promoted-default repeat was lower
than the explicit opt-in run, so keep watching this line for variance; the
decisive same-code 5000 comparison is still positive at `425` vs `410`. The
default is `+16` only for `room`; other profiles keep `0`, and
`LORR_ROOM_PORTAL_TASK_ADJUSTMENT=0` can still disable the rule for diagnostics.

Follow-up implementation update: precompute `LORR_ROOM_PORTAL_TASK_ADJUSTMENT`
and `LORR_ROOM_PORTAL_TASK_RADIUS` once per scheduler plan cycle, then pass the
values into task suffix scoring. This keeps the same scoring semantics while
removing repeated env/profile/radius checks from the per-task loop.

Follow-up validation on GPU 0:

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| precomputed promoted default | 1000 | 157 | 0 | 0.883514s |
| precomputed with portal disabled | 1000 | 189 | 0 | 0.883516s |
| precomputed with portal disabled | 5000 | 397 | 0 | 0.884435s |

Decision update: do not disable the room portal default based on the 1000-tick
counterexample. The 1000-tick checkpoint is noisy and currently favors disabling
the portal penalty, but the 5000-tick disabled run drops to `397`, below both
the promoted default repeat (`425`) and the explicit `+16/r2` run (`439`). Keep
`+16/r2` as the default, but require any future room portal retune to validate
both short and 5000-tick behavior.

## Room Portal Timing / Strength Follow-up 2026-04-25

The next `room` pass tested whether the 1000-tick weakness was simply caused by
applying the portal penalty too early or too strongly. Implementation added a
default-neutral diagnostic knob,
`LORR_ROOM_PORTAL_TASK_START_TIMESTEP`, clamped to `0..100000`. The default is
`0`, so the promoted `+16/r2` behavior is unchanged unless the knob is set.

All runs used GPU 0 on `room-example_150.json`, 1000 ticks.

| variant | finished | entry timeouts | planner mean |
|---|---:|---:|---:|
| portal penalty starts at timestep 1000 | 170 | 0 | 0.883406s |
| portal penalty `+8`, radius `2` | 165 | 0 | 0.883341s |

Decision update: reject both timing delay and weaker scalar penalty as promoted
defaults. Neither reproduced the `portal disabled` 1000-tick counterexample,
and both sit inside the noisy promoted-default band. Keep
`LORR_ROOM_PORTAL_TASK_START_TIMESTEP` as a diagnostic switch only. The next
room optimization should stop treating all portal-adjacent tasks identically:
separate entering-room, exiting-room, and corridor-through tasks, then apply
different scoring only to the class that creates doorway contention.

## Room Portal Component Classification 2026-04-25

The next pass added a default-neutral component classifier for portal-adjacent
tasks. The room portal cache now also assigns connected components after
removing portal cells, and `LORR_ROOM_PORTAL_TASK_COMPONENT_MODE` controls which
portal-adjacent task pickups receive the existing penalty:

- `0`: all portal-adjacent current targets, matching the promoted default.
- `1`: only tasks whose current target and next task location are in the same
  portal-stripped component.
- `2`: only tasks whose current target and next task location are in different
  portal-stripped components.

All runs used GPU 0 on `room-example_150.json`, 1000 ticks.

| variant | finished | entry timeouts | planner mean |
|---|---:|---:|---:|
| component mode `1`, same component only | 171 | 0 | 0.883513s |
| component mode `2`, cross component only | 165 | 0 | 0.883817s |

Decision update: keep the component-mode classifier diagnostic-only. Same-side
classification lands near the promoted default band, while cross-component
classification is worse. This means pickup/delivery component relation is not a
sharp enough proxy for doorway contention. The next room attempt needs agent
context or direction context: classify whether the assigned agent is approaching
the portal from the room interior, from the corridor, or from another room,
rather than relying only on the task's pickup and delivery components.

## Room Portal Agent Edge Classification 2026-04-25

The next pass moved the portal context from task-only suffix scoring into the
agent-task candidate edge sort. Implementation added two default-off diagnostic
knobs:

- `LORR_ROOM_PORTAL_EDGE_ADJUSTMENT`, signed and clamped to `-512..512`.
- `LORR_ROOM_PORTAL_EDGE_COMPONENT_MODE`: `0` all portal-adjacent candidate
  edges, `1` only edges where the agent and current task target are in the same
  portal-stripped component, and `2` only edges where they are in different
  components.

The existing room task portal default is unchanged. These edge adjustments only
participate in candidate sorting when the edge adjustment is nonzero.

All runs used GPU 0 on `room-example_150.json`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| cross-component edge penalty `+16`, mode `2` | 1000 | 150 | 0 | 0.883689s |
| same-component edge credit `-16`, mode `1` | 1000 | 178 | 0 | 0.883791s |
| same-component edge credit `-16`, mode `1` | 5000 | 410 | 0 | 0.884450s |

Decision update: keep the agent-edge classifier diagnostic-only. Penalizing
cross-component assignments is clearly harmful at the short checkpoint. Rewarding
same-component assignments improves the short checkpoint into the historical
good band, but falls to `410` at 5000 ticks, below the retained promoted room
portal default (`425`) and the explicit `+16/r2` long run (`439`). The useful
signal is therefore temporal rather than globally monotonic: early local
same-room pickups can help startup, while long-window throughput still benefits
from the broader portal-adjacent delay. The next room attempt should add a
timestep gate to edge-level same-component credit or replace the component proxy
with a direct approach-side classifier that only acts before the corridor flow
stabilizes.

## Room Portal Edge Timing Gate 2026-04-25

The follow-up added a default-neutral end-timestep gate for the same agent-edge
signal:

- `LORR_ROOM_PORTAL_EDGE_END_TIMESTEP`, clamped to `0..100000`, default
  `100000`.

The gate only matters when `LORR_ROOM_PORTAL_EDGE_ADJUSTMENT` is nonzero. This
keeps default behavior unchanged while allowing the same-component edge credit
to run only during startup.

All runs used GPU 0 on `room-example_150.json`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| same-component edge credit `-16`, mode `1`, end `1000` | 5000 | 421 | 0 | 0.884314s |
| same-component edge credit `-16`, mode `1`, end `500` | 1000 | 176 | 0 | 0.883454s |
| same-component edge credit `-16`, mode `1`, end `500` | 5000 | 394 | 0 | 0.883959s |

Decision update: keep the edge timing gate diagnostic-only. Limiting the
same-component credit to the first `1000` ticks recovers much of the unrestricted
long-window loss (`421` vs `410`) but still misses the retained promoted room
default (`425`). Narrowing to the first `500` ticks is worse at both checkpoints,
especially the 5000-tick run (`394`). The short-window gain from local same-room
pickup credit is not robust enough to combine with the existing portal penalty.
Next room work should stop tuning the component proxy and instead classify the
approach side more directly, for example by comparing agent-to-portal direction
with pickup-to-portal direction before touching candidate edge scores.

## Room Portal Approach-Side Classification 2026-04-25

The next diagnostic added a default-neutral direct approach-side classifier for
room portal edge scoring. The portal cache now keeps the nearest portal cell for
each reachable map location, and `LORR_ROOM_PORTAL_EDGE_APPROACH_MODE` controls
the additional edge filter when `LORR_ROOM_PORTAL_EDGE_ADJUSTMENT` is nonzero:

- mode `0`: ignore approach side, preserving the existing edge diagnostic.
- mode `1`: only adjust edges where agent and pickup are on the same side of
  the same nearest portal.
- mode `2`: only adjust edges where agent and pickup are on opposite sides of
  the same nearest portal.

The classifier infers portal axis from blocked/open neighboring cells, then
compares the signed agent and pickup offsets along that axis. It is strictly
diagnostic and leaves default room behavior unchanged.

All runs used GPU 0 on `room-example_150.json`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| same-portal same-side edge credit `-16`, approach mode `1` | 1000 | 183 | 0 | 0.883624s |
| same-portal same-side edge credit `-16`, approach mode `1` | 5000 | 400 | 0 | 0.884200s |

Decision update: keep the approach-side classifier diagnostic-only. It gives the
best short checkpoint seen so far for room edge credit (`183` at 1000 ticks),
but the 5000-tick result regresses hard versus the retained promoted room portal
default (`425`) and the explicit `+16/r2` long run (`439`). The short-window
local pickup signal is therefore real but not aligned with long-window
throughput. Next room work should split early and long-window objectives more
explicitly, or search for a positive long-window signal around the task-level
portal penalty (`+16/r2` strength/radius and distance shaping) while keeping
approach-side edge credit as a diagnostic rather than a default.

## Room Portal Task Radius / Band Follow-up 2026-04-25

The next room pass returned to task-level portal scoring because edge-level
signals helped startup but hurt long-window throughput. Two default-neutral
diagnostic controls were added:

- `LORR_ROOM_PORTAL_TASK_EARLY_RADIUS` plus
  `LORR_ROOM_PORTAL_TASK_EARLY_END_TIMESTEP`: allow a different portal radius
  during startup, then fall back to `LORR_ROOM_PORTAL_TASK_RADIUS`.
- `LORR_ROOM_PORTAL_TASK_MIN_DISTANCE`: allow distance-band filtering instead
  of applying the portal adjustment to every task from distance `0..radius`.

Defaults preserve the promoted room behavior: adjustment `+16`, radius `2`,
minimum distance `0`, and no early-radius phase.

All runs used GPU 0 on `room-example_150.json`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| portal penalty `+16`, radius `1` | 1000 | 167 | 0 | 0.883524s |
| portal penalty `+16`, radius `3` | 1000 | 181 | 0 | 0.883507s |
| portal penalty `+16`, radius `4` | 1000 | 167 | 0 | 0.883820s |
| portal penalty `+24`, radius `2` | 1000 | 172 | 0 | 0.883743s |
| portal penalty `+32`, radius `2` | 1000 | 143 | 0 | 0.883763s |
| portal penalty `+8`, radius `3` | 1000 | 149 | 0 | 0.883590s |
| portal penalty `+16`, radius `3` | 5000 | 410 | 0 | 0.884145s |
| early radius `3` until timestep `1000`, then radius `2` | 5000 | 405 | 0 | 0.884258s |
| early radius `3` until timestep `500`, then radius `2` | 5000 | 402 | 0 | 0.883907s |
| distance band `2..2`, penalty `+16` | 1000 | 163 | 0 | 0.883455s |

Decision update: reject all tested retunes as promoted defaults. Radius `3`
has a real short-window signal (`181`), but it drops to `410` at 5000 ticks.
Switching from radius `3` back to radius `2` after startup does not recover the
long-window loss (`405` for end `1000`, `402` for end `500`), so early wider
selection appears to shape later traffic in a harmful way. The distance-band
test also rejects the simple hypothesis that only the distance-2 ring matters.
Keep the current promoted room task portal default (`+16/r2/min0`) and retain
early-radius/min-distance as diagnostic controls only.

Next room optimization should move beyond scalar portal distance bands. The
remaining plausible direction is a structural classifier that distinguishes
whether the pickup itself is in a doorway queue, a room-interior staging point,
or a corridor-side staging point, then changes task priority only for the class
that reduces doorway contention without perturbing the long-window room flow.

## Room Portal Task Structure Classification 2026-04-25

The next diagnostic implemented the structural classifier suggested by the
radius/band follow-up. A map inspection showed that `room-64-64-16` does not
have an obvious single large corridor component after removing portals: the
portal-stripped components are mostly similarly sized rooms. Therefore the
classifier uses local portal geometry rather than component size.

`LORR_ROOM_PORTAL_TASK_STRUCTURE_MODE` is default-neutral and only filters the
existing task portal adjustment when the adjustment is nonzero:

- mode `0`: no structural filter, matching the promoted default.
- mode `1`: only portal cells.
- mode `2`: cells on the nearest portal axis, representing the direct doorway
  queue.
- mode `3`: cells within the portal radius but off the portal axis,
  representing lateral staging cells near a doorway.

All runs used GPU 0 on `room-example_150.json` with portal penalty `+16`,
radius `2`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| structure mode `1`, portal cell only | 1000 | 176 | 0 | 0.883474s |
| structure mode `2`, portal-axis cells | 1000 | 177 | 0 | 0.883703s |
| structure mode `3`, off-axis staging cells | 1000 | 159 | 0 | 0.883638s |
| structure mode `2`, portal-axis cells | 5000 | 392 | 0 | 0.884464s |

Decision update: keep structure mode diagnostic-only. Mode `1` and mode `2`
sit near the 1000-tick default band, while mode `3` is clearly bad. The long
mode-`2` validation drops to `392`, worse than the retained promoted default
(`425`) and the explicit all-portal `+16/r2` long run (`439`). This rejects the
simple local-geometry hypothesis: delaying only the direct doorway queue is not
enough, and may remove useful suppression on adjacent portal-near cells.

Next room work should stop narrowing the task portal penalty by local pickup
geometry alone. The remaining useful direction is likely assignment-state
dependent: keep the broad `+16/r2` task delay, but add an agent-aware exception
or credit only when the selected agent can service a portal-near pickup without
creating a doorway crossing conflict. That should reuse the agent/task nearest
portal and approach-side diagnostics, but should be validated as a small
exception to the task-level default rather than a replacement for it.

## Room Portal Agent-Distance Exception Probe 2026-04-25

The next pass narrowed the earlier same-side edge credit by agent state. The new
diagnostic switch `LORR_ROOM_PORTAL_EDGE_MAX_AGENT_PORTAL_DISTANCE` is default
neutral: `-1` keeps the existing edge diagnostic behavior, while non-negative
values require the candidate agent to be within that distance of its nearest
room portal before the edge adjustment can apply.

This tests whether the useful short-window approach-side signal only comes from
agents already staged near a doorway. All runs used GPU 0 on
`room-example_150.json` with the retained task-level portal penalty plus
same-portal same-side edge credit `-16`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| same-side edge credit, agent portal distance `<=1` | 1000 | 177 | 0 | 0.883474s |
| same-side edge credit, agent portal distance `<=2` | 1000 | 183 | 0 | 0.883455s |
| same-side edge credit, agent portal distance `<=2` | 5000 | 405 | 0 | 0.884118s |
| same-side edge credit, agent portal distance `<=1` | 5000 | 411 | 0 | 0.884369s |

Decision update: keep the agent-distance exception diagnostic-only. The
distance-`<=2` filter preserves the best short-window approach-side result
(`183`), but still drops to `405` at 5000 ticks. The stricter distance-`<=1`
filter reduces the long-window loss (`411`) but gives up short-window benefit
and still misses the retained promoted room default (`425`) and the explicit
all-portal `+16/r2` long run (`439`).

This closes the current edge-credit line: same-side local pickup preference is
real early, but it consistently perturbs long-window room flow. Next room work
should look for a positive long-window signal outside scheduler edge sorting,
most likely in planner-side doorway occupancy/yield behavior or in a delayed
task-release policy that keeps the broad portal-near suppression without
reordering agent-task edges.

## Room Active Task Cap Promotion 2026-04-25

The next pass tested the delayed task-release hypothesis directly. A Room-only
active task cap was added to reuse the existing scheduler path that leaves
excess tasks in `free_tasks` for later assignment instead of exposing the full
task set at every scheduling step.

`LORR_ROOM_ACTIVE_TASK_CAP` controls the cap. The promoted Room default is
`100`; setting the value to `0` or a negative number disables the Room cap and
restores the uncapped behavior. Non-Room maps still ignore this control.

All runs used GPU 0 on `room-example_150.json`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| active task cap `140` | 1000 | 182 | 0 | 0.883094s |
| active task cap `140` | 5000 | 400 | 0 | 0.883661s |
| active task cap `120` | 1000 | 190 | 0 | 0.882529s |
| active task cap `120` | 5000 | 422 | 0 | 0.883248s |
| active task cap `100` | 1000 | 193 | 0 | 0.882132s |
| active task cap `100` | 5000 | 473 | 0 | 0.882643s |
| promoted default, no cap env | 1000 | 182 | 0 | 0.881987s |
| promoted default, no cap env | 5000 | 479 | 0 | 0.882621s |

Decision update: promote `LORR_ROOM_ACTIVE_TASK_CAP=100` as the Room default.
This is the first Room probe in the current sequence that improves both startup
and long-window throughput: the explicit 5000-tick run reaches `473`, and the
post-promotion no-env default validation reaches `479`, both above the retained
promoted task-portal baseline (`425`) and the explicit all-portal `+16/r2`
validation (`439`). The lower planner mean also suggests the cap reduces
assignment pressure rather than shifting cost into planning. The no-env
1000-tick smoke result (`182`) is lower than the explicit cap run (`193`), so
short-window startup remains somewhat noisy; the long-window gain is large
enough to justify promotion while follow-up tests probe nearby caps.

Risk: this is still a static cap tuned on `room-example_150.json`. The next
Room pass should validate nearby caps (`90`, `110`) and test whether an adaptive
cap tied to active-agent/task pressure can preserve the `cap=100` long-window
gain without overfitting to this agent count. Planner-side doorway/yield work
is now lower priority until the promoted cap has been stress-tested.

## Room Active Task Cap Follow-up 2026-04-25

The follow-up stress-tested nearby static caps and a simple time-window
adaptation. Two default-neutral controls were added:

- `LORR_ROOM_ACTIVE_TASK_EARLY_CAP`: optional early cap override.
- `LORR_ROOM_ACTIVE_TASK_EARLY_END_TIMESTEP`: timestep before which the early
  override applies; after this timestep the scheduler returns to
  `LORR_ROOM_ACTIVE_TASK_CAP` (`100` by default).

If either value is unset or non-positive, behavior is unchanged from the
promoted default.

All runs used GPU 0 on `room-example_150.json`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| active task cap `90` | 1000 | 177 | 0 | 0.881919s |
| active task cap `110` | 1000 | 190 | 0 | 0.882358s |
| active task cap `110` | 5000 | 437 | 0 | 0.882871s |
| early cap `110` until timestep `1000`, then cap `100` | 1000 | 184 | 0 | 0.882390s |
| early cap `110` until timestep `500`, then cap `100` | 1000 | 186 | 0 | 0.882152s |

Decision update: keep the promoted Room default at static cap `100`. Static
`90` is too restrictive at startup. Static `110` is close on the 1000-tick
screen but drops to `437` at 5000 ticks, well below the no-env default
validation (`479`). The simple time-window overrides also fail to improve the
short window, so they are retained only as diagnostic controls.

The useful next adaptive direction should be state-dependent rather than
time-dependent: adjust task release based on live assignment pressure, portal
queue occupancy, or active/free agent balance. A fixed early wider cap appears
to admit the wrong tasks early and does not preserve the `cap=100` long-window
flow.

## Room Active Task Cap Midpoint Promotion 2026-04-25

After rejecting the coarse `90/110` static sweep and the simple time-window
override, the next pass tested the midpoint between the promoted cap `100` and
the rejected cap `110`.

All runs used GPU 0 on `room-example_150.json`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| active task cap `100`, profiled repeat | 1000 | 193 | 0 | 0.881917s |
| active task cap `105` | 1000 | 192 | 0 | 0.882267s |
| active task cap `105` | 5000 | 509 | 0 | 0.882969s |
| promoted default, no cap env | 1000 | 194 | 0 | 0.882262s |

Decision update: promote Room static cap `105` as the new default. Unlike
`110`, which fell to `437` at 5000 ticks, cap `105` preserves the strong
startup band and improves the long-window result to `509`, above the previous
no-env cap-`100` validation (`479`). A post-promotion no-env 1000-tick smoke
run reaches `194`, confirming the default path picks up the new cap and does
not regress startup. This suggests the useful operating point is narrow: a
small release increase helps keep enough work available, while a larger
increase admits too many harmful room-flow tasks.

The next Room cap work should validate whether `104..106` is robust across
repeated runs and any additional Room instances. Further adaptive work should
use cap `105` as the base, not `100`, and should remain conservative because
the `105 -> 110` degradation is steep.

## Room Active Task Cap Neighbor Sweep 2026-04-25

The next pass checked the narrow neighborhood around the promoted cap `105`.
All runs used GPU 0 on `room-example_150.json`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| active task cap `104` | 1000 | 196 | 0 | 0.882108s |
| active task cap `106` | 1000 | 179 | 0 | 0.881946s |
| active task cap `104` | 5000 | 450 | 0 | 0.882315s |

Decision update: keep Room static cap `105` as the default. Cap `104` gives the
best short-window result in this local sweep (`196`), but falls to `450` at
5000 ticks, below both the previous cap-`100` validation (`479`) and the
promoted cap-`105` validation (`509`). Cap `106` is already unstable at 1000
ticks (`179`), reinforcing that the useful operating point is very narrow.

The next cap-related work should not keep searching static integer neighbors
unless repeated-run variance data contradicts this result. More promising
follow-up should keep the `105` release level and improve which agents or tasks
consume the limited assignment budget.

## Room Active Task Agent Selection Prototype 2026-04-25

The next local prototype targeted a side effect of the active task cap: when the
cap budget is smaller than the free-agent set, the scheduler truncates free
agents by id before building assignment candidates. The prototype sorted free
agents by nearest Manhattan distance to any currently free task pickup before
applying the cap budget. It was not retained in code.

All runs used GPU 0 on `room-example_150.json` with the promoted default cap
`105`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| nearest-task agent selection mode `1` | 1000 | 190 | 0 | 0.882086s |

Decision update: reject nearest-task agent selection and do not retain the
prototype switch. It does not beat the earlier default no-env smoke (`194`) or
the explicit cap-`105` short run (`192`), so there is no reason to spend a
5000-tick validation budget on this simple proximity rule. Additional no-env
short sanity runs in this session landed at `178`, `177`, and `185`, confirming
that the Room 1000-tick checkpoint is noisy enough that this prototype is not a
defensible promotion candidate. The result suggests that merely picking the
closest idle agents may over-concentrate doorway demand instead of improving the
active task release policy.

The next Room optimization should shift from "which idle agent enters the
budget" to "which free tasks enter the candidate set." A conservative probe is
to keep cap `105`, but when `free_tasks` greatly exceeds the assignment budget,
rank candidate tasks by age plus portal-distance-aware diversity before edge
construction, so the scheduler avoids repeatedly exposing many pickups around
the same doorway while still preserving older work.

## Room Active Task Candidate Width Probes 2026-04-25

The next pass tested the planned task-candidate direction, but kept the promoted
Room defaults unchanged. A local task-selection prototype shrank the Room
free-task candidate set to `assignment_budget * multiplier` and round-robinned
older tasks across nearest portal groups. It was rejected and not retained in
code. One lightweight default-neutral control was retained:

- `LORR_ROOM_REFINED_TASK_TOP_K`: Room-specific override for the refined
  per-agent task fanout. The default remains `8`.

All runs used GPU 0 on `room-example_150.json` with the promoted Room active
task cap `105`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| task selection mode `1`, multiplier `2` | 1000 | 118 | 0 | 0.882448s |
| task selection mode `1`, multiplier `4` | 1000 | 137 | 0 | 0.882466s |
| refined task top-k `12` | 1000 | 185 | 0 | 0.881771s |
| refined task top-k `16` | 1000 | 178 | 0 | 0.881803s |
| refined task top-k `4` | 1000 | 193 | 0 | 0.882045s |
| refined task top-k `4` | 5000 | 494 | 0 | 0.882238s |
| refined task top-k `6` | 1000 | 177 | 0 | 0.881879s |

Decision update: keep the default refined fanout at `8` and do not retain the
task-selection prototype. Shrinking the free-task pool is strongly negative even
at multiplier `4`, so the scheduler appears to rely on seeing the broad
task set even while active assignments are capped. Increasing fanout to `12`
or `16` also lacks a positive signal. Narrowing to `4` preserves the strong
short-window band (`193`) and remains better than earlier cap-`100` long-window
results (`479`), but its 5000-tick validation reaches only `494`, below the
promoted cap-`105/top_k=8` validation (`509`). The midpoint `6` has no short
signal.

The next Room attempt should avoid removing candidate tasks before scoring.
Better candidates are lightweight score modifiers inside the existing full
candidate pool: age credit for very old unassigned tasks, portal-group
popularity penalties after top-k extraction, or a tie-break that spreads
assignments across nearest portals only when lower-bound scores are otherwise
close. Any such rule should be default-off first and must beat the `509`
long-window line before promotion.

## Room Task Age Credit Probe 2026-04-25

The next pass tested the first lightweight full-pool modifier from the previous
section. A default-off Room task age credit was added:

- `LORR_ROOM_TASK_AGE_CREDIT_DIVISOR`: when positive, each free task receives
  `age / divisor` score credit in the candidate ordering.
- `LORR_ROOM_TASK_AGE_CREDIT_MAX`: cap for the age credit, default `16`.

The credit applies after the existing top-k extraction, so it does not shrink
the free-task pool or change target cost generation. All runs used GPU 0 on
`room-example_150.json` with the promoted cap `105` and default refined
top-k `8`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| age credit divisor `50`, max `16` | 1000 | 181 | 0 | 0.881784s |
| age credit divisor `100`, max `8` | 1000 | 182 | 0 | 0.881756s |
| default no-env after controls | 1000 | 185 | 0 | 0.881731s |

Decision update: keep age credit diagnostic-only. Both tested credit strengths
underperform the no-env default sanity run from the same session (`185`) and
the earlier promoted default short-window high (`194`). The likely issue is
that old unassigned Room tasks are not necessarily the tasks that relieve
doorway flow; adding age pressure can pull assignments back toward stale
doorway queues.

The next Room attempt should target portal-group popularity only as a
near-tie-break after lower-bound scoring, not as a hard candidate filter and not
as a broad age priority. This should preserve the current full task visibility
while discouraging multiple agents from choosing very similar portal-near
pickups in the same scheduling episode.

## Room Portal Popularity Penalty Probe 2026-04-25

The next pass tested the planned portal-group popularity direction inside the
existing full candidate pool. A default-off Room portal popularity penalty was
added:

- `LORR_ROOM_PORTAL_POPULARITY_PENALTY_WEIGHT`: when positive, refined
  candidates near the same nearest portal receive a small score penalty based
  on how many refined candidates in the episode target that portal.
- `LORR_ROOM_PORTAL_POPULARITY_PENALTY_MAX`: cap for the penalty, default `8`.
- `LORR_ROOM_PORTAL_POPULARITY_PENALTY_RADIUS`: pickup distance from the nearest
  portal eligible for grouping, default `2`.

This is softer than the rejected task-selection prototype: it does not remove
tasks before scoring, and only changes ordering when the penalty is enabled.
All runs used GPU 0 on `room-example_150.json` with cap `105` and refined
top-k `8`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| portal popularity penalty weight `1`, max `4`, radius `2` | 1000 | 185 | 0 | 0.882034s |
| portal popularity penalty weight `2`, max `8`, radius `2` | 1000 | 190 | 0 | 0.881880s |
| portal popularity penalty weight `2`, max `8`, radius `2` | 5000 | 425 | 0 | 0.882344s |
| default no-env after portal popularity controls | 1000 | 183 | 0 | 0.881932s |

Decision update: keep portal popularity penalty diagnostic-only. The stronger
penalty has a short-window signal (`190`) relative to same-session no-env
(`183`), but collapses to `425` at 5000 ticks, far below the promoted cap-`105`
long-window line (`509`). This matches the earlier pattern: Room doorway-local
diversity rules can help startup but tend to perturb the long-window flow.

The next Room attempt should avoid pre-assignment candidate scoring changes and
instead test a narrow post-selection repair: after the normal greedy assignment
chooses edges, only inspect duplicate nearest-portal pickups within the same
scheduling episode and swap one duplicate to its next-best already-scored
candidate when the lower-bound delta is very small. That keeps the proven
default ordering as primary and applies diversity only to clear near-ties.

## Room Portal Post-Selection Repair Probe 2026-04-25

This pass implemented the post-selection repair described above as a
default-off Room diagnostic. The normal refined greedy assignment remains the
primary decision maker; when enabled, the repair inspects selected edges after
assignment and tries to replace a duplicate nearest-portal pickup with another
already-scored candidate for the same agent if the lower-bound delta is within
`LORR_ROOM_PORTAL_REPAIR_MAX_DELTA`.

Added controls:

- `LORR_ROOM_PORTAL_REPAIR_MAX_DELTA`: maximum lower-bound loss allowed by the
  replacement. Default `-1`, disabled.
- `LORR_ROOM_PORTAL_REPAIR_MAX_SWAPS`: per-scheduling-episode swap cap. Default
  `8`.
- `LORR_ROOM_PORTAL_REPAIR_RADIUS`: pickup distance from the nearest portal
  eligible for grouping. Default `2`.

The first implementation allowed a duplicate portal-near task to be swapped to
a non-portal task. That was too broad for the intended hypothesis, so the final
implementation only swaps to another currently unused portal group. All runs
used GPU 0 on `room-example_150.json` with cap `105` and refined top-k `8`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| broad repair, delta `0`, max swaps `4`, radius `2` | 1000 | 190 | 0 | 0.881929s |
| broad repair, delta `0`, max swaps `4`, radius `2` | 5000 | 469 | 0 | 0.882355s |
| broad repair, delta `0`, max swaps `1`, radius `2` | 1000 | 189 | 0 | 0.881989s |
| portal-group-only repair, delta `0`, max swaps `4`, radius `2` | 1000 | 192 | 0 | 0.881807s |
| portal-group-only repair, delta `0`, max swaps `4`, radius `2` | 5000 | 470 | 0 | 0.882482s |

Decision update: keep the post-selection repair diagnostic-only. The final
portal-group-only variant recovers the short-window Room default line (`192`),
but the long-window result (`470`) is still well below the promoted cap-`105`
default (`509`). The broad version and the max-swap-`1` sanity run point in the
same direction: forcing portal diversity after the greedy assignment perturbs
stable long-window room flow even when the replacement is a lower-bound tie.

Next Room optimization should stop trying to diversify same-episode selected
portal groups directly. The more plausible lever is time/pressure-aware task
release: keep the current broad portal-near suppression and active cap as the
baseline, then adjust the Room active-task cap or release priority only when
live assignment pressure indicates the system is overfeeding doorway-adjacent
work. Candidate gates for that pass:

- compare early-window and long-window cap pressure before changing selected
  assignments;
- test an active-cap easing/tightening rule over 1000 ticks first, but promote
  only with a 5000-tick result above `509`;
- avoid any rule that changes candidate ordering for all portal-near tasks in
  every episode.

## Room Pressure-Gated Active Cap Probe 2026-04-25

This pass tested the planned time/pressure-aware task-release lever without
changing candidate ordering or selected assignments. A default-off Room cap
adjustment was added after active assignments are counted and before the
assignment budget is computed. It only fires when the baseline cap is within a
small remaining-budget threshold and enough free agents/tasks are waiting.

Added controls:

- `LORR_ROOM_ACTIVE_TASK_PRESSURE_DELTA`: signed cap adjustment. Default `0`,
  disabled.
- `LORR_ROOM_ACTIVE_TASK_PRESSURE_MAX_BUDGET`: only adjust when
  `cap - active_assignments` is at or below this value. Default `0`.
- `LORR_ROOM_ACTIVE_TASK_PRESSURE_MIN_FREE_AGENTS`: free-agent gate. Default
  `0`.
- `LORR_ROOM_ACTIVE_TASK_PRESSURE_MIN_FREE_TASKS`: free-task gate. Default `0`.
- `LORR_ROOM_ACTIVE_TASK_PRESSURE_START_TIMESTEP`: optional start gate. Default
  `0`.
- `LORR_ROOM_ACTIVE_TASK_PRESSURE_END_TIMESTEP`: optional end gate. Default
  `0`, no end gate.

All runs used GPU 0 on `room-example_150.json` with the promoted Room static
cap `105` and refined top-k `8`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| pressure cap `+1`, max budget `0` | 1000 | 201 | 0 | 0.881892s |
| pressure cap `+1`, max budget `0` | 5000 | 488 | 0 | 0.882715s |
| pressure cap `+1`, max budget `0`, end timestep `1000` | 5000 | 491 | 0 | 0.882420s |
| pressure cap `+1`, max budget `0`, end timestep `500` | 5000 | 476 | 0 | 0.882526s |
| pressure cap `-1`, max budget `2` | 1000 | 181 | 0 | 0.881970s |

Decision update: keep pressure-gated active-cap adjustment diagnostic-only. The
saturated `+1` rule is the strongest Room short-window signal in this sequence
(`201` at 1000 ticks), but it does not preserve long-window throughput:
full-run `+1` reaches `488`, early-only `+1` until timestep `1000` reaches
`491`, and the shorter end-`500` gate falls to `476`, all below the promoted
static cap-`105` long-window line (`509`). The `-1` pressure rule is rejected
immediately by its 1000-tick result (`181`).

The useful signal is that Room benefits from a tiny saturated-cap overflow at
startup, but the extra early work changes the later doorway flow enough to lose
throughput. The next Room pass should avoid changing the total cap and instead
change which task enters the saturated budget: rank newly admitted work by a
lightweight release score that favors non-portal or already-cleared portal
groups only at the moment free agents are truncated. That keeps cap `105`
intact while testing whether the `201` startup gain can be captured without
raising active load.

## Room Saturated-Budget Release Priority Probe 2026-04-25

This pass implemented the saturated-budget task-selection idea as a default-off
Room diagnostic. Instead of changing cap `105`, the scheduler adds a small
candidate score credit only when all of these are true:

- Room profile is active.
- The active-task cap is enabled.
- The remaining assignment budget is at or below
  `LORR_ROOM_RELEASE_PRIORITY_MAX_BUDGET`.
- Free agents exceed the remaining assignment budget, so the cap is actually
  truncating newly admitted work.

The credit favors tasks that are either not near a portal or are near a portal
group with no more than `LORR_ROOM_RELEASE_PRIORITY_ACTIVE_PORTAL_LIMIT`
currently active assigned tasks. This keeps the rule local to saturated release
episodes instead of changing all Room candidate ordering globally.

Added controls:

- `LORR_ROOM_RELEASE_PRIORITY_CREDIT`: candidate score credit. Default `0`,
  disabled.
- `LORR_ROOM_RELEASE_PRIORITY_MAX_BUDGET`: only apply when remaining assignment
  budget is at or below this threshold. Default `2`.
- `LORR_ROOM_RELEASE_PRIORITY_RADIUS`: portal grouping radius. Default `2`.
- `LORR_ROOM_RELEASE_PRIORITY_ACTIVE_PORTAL_LIMIT`: active assigned tasks
  allowed in a portal group before it stops receiving credit. Default `0`.

All runs used GPU 0 on `room-example_150.json` with static cap `105` and
refined top-k `8`.

| variant | ticks | finished | entry timeouts | planner mean |
|---|---:|---:|---:|---:|
| release credit `8`, max budget `2`, active portal limit `0` | 1000 | 194 | 0 | 0.881948s |
| release credit `16`, max budget `2`, active portal limit `0` | 1000 | 192 | 0 | 0.881919s |
| release credit `8`, max budget `2`, active portal limit `1` | 1000 | 189 | 0 | 0.881998s |

Decision update: keep release-priority diagnostic-only. The conservative
credit-`8` run only matches the known default short-window high (`194`) and
does not approach the pressure-cap overflow signal (`201`). Stronger credit
falls back to `192`, and allowing already lightly active portal groups drops to
`189`. Since no short-window variant clears the current default, no 5000-tick
promotion run was justified.

The likely lesson is that the pressure-cap `+1` gain came from admitting one
more agent/task pair, not from choosing a better pair within the same cap
budget. Further Room work should stop adding candidate score modifiers around
portal release. The next useful direction is measuring why cap `105` long-window
dominates: add low-overhead diagnostics for active assignment age, task
completion age, and portal-near active-task residency, then use those counters
to decide whether a targeted timeout/retirement rule can remove stale doorway
work without increasing active load.

## Official Leaderboard Refresh and ORZ Regression Plan 2026-04-25

Source: `https://www.leagueofrobotrunners.org/leaderboard`, active competition
`Main` (`69ddc7598fc62aa3a2f634ad`), refreshed on 2026-04-25 via the official
page APIs:

- `/api/get_all_competitions`
- `/api/leader_board?track=Combined&comp_id=69ddc7598fc62aa3a2f634ad`
- `/api/all_submissions?comp_id=69ddc7598fc62aa3a2f634ad&page=N`

Current Combined board snapshot:

- rank `1`: `YxuanwKeith`, `10.261`, submitted
  `2026-04-24T20:20:15.904Z`
- rank `2`: `Someone`, `8.504`, submitted `2026-04-22T13:45:47.239Z`
- rank `3`: `Trzy Kwaterki`, `8.267`, submitted
  `2026-04-23T21:48:02.536Z`
- rank `4`: `runner`, `8.240`, submitted `2026-04-24T02:10:25.035Z`
- rank `5`: `S1mple`, `7.652`, submitted `2026-04-24T02:38:20.062Z`

Current virtual best by instance:

| instance | virtual best |
|---|---:|
| `iron` | 55930 |
| `fulfill-B` | 28848 |
| `fulfill-A` | 12637 |
| `fulfill-C` | 8493 |
| `bos` | 7913 |
| `rand-A` | 7575 |
| `orz` | 3614 |
| `room-B` | 631 |
| `room-A` | 473 |
| `maze-B` | 226 |
| `maze-A` | 165 |

Our key successful submissions:

| UTC time | score | iron | fulfill total | rand-A | orz | bos | room total | maze total | note |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 2026-04-23 16:52 | 7.425874 | 11550 | 35710 | 6738 | 3614 | 6272 | 695 | 216 | ORZ line honours / current ORZ virtual best |
| 2026-04-24 02:38 | 7.652224 | 11556 | 36477 | 6803 | 2745 | 6270 | 826 | 251 | current best total score |
| 2026-04-24 17:24 | 7.303461 | 11569 | 36332 | 6197 | 2884 | 6764 | 831 | 198 | latest successful row; total regression |

Why `66cbc78` could coincide with ORZ first while HEAD is worse:

- `66cbc78` is documentation-only:
  `docs/official_repo_gap_analysis_20260419.md` and
  `docs/optimization_retro_and_replan_20260424.md`. It did not change planner,
  scheduler, or executor code. The ORZ first-place result should therefore be
  attributed to the algorithm state around that submission window, not to
  `66cbc78` itself.
- The online data separates ORZ line honours from total score. The
  `2026-04-23T16:52:36.913Z` row hit `orz=3614`, but its total score was
  `7.425874`. The `2026-04-24T02:38:20.062Z` row improved total score to
  `7.652224` by gaining `fulfill-A`, `rand-A`, `room`, and `maze`, while
  sacrificing ORZ to `2745`.
- The latest successful row is not a monotonic ORZ decline from the best-total
  row: ORZ moved `2745 -> 2884`. The total score still fell because `rand-A`
  dropped `6803 -> 6197`, `fulfill-A/C` dropped `11474/5398 -> 10636/4953`,
  and maze dropped `105/146 -> 61/137`.
- Since `66cbc78`, most committed work has targeted warehouse/huge-instance
  and Room behavior. Room knobs are profile-gated, but generic planner,
  scheduler, and executor refactors after `66cbc78` can still perturb Game/ORZ
  through shared default paths, timing, action sanitation, or profile guard
  ordering. The current Game path also keeps experimental planner, scheduler,
  and executor behavior guarded by `LORR_GAME_*` / `LORR_ORZ_*` flags, so an
  environment mismatch or submission build using different flags could explain
  part of the gap.

Updated task plan:

1. Freeze the current online baselines.
   - Overall baseline: `2026-04-24T02:38:20.062Z`, score `7.652224`.
   - ORZ line baseline: `2026-04-23T16:52:36.913Z`, `orz=3614`.
   - Latest successful row is a regression case, not a promotion candidate.

2. Reproduce ORZ before further broad default promotion.
   - Build a clean worktree at `66cbc78` and a clean worktree at HEAD.
   - Run the same ORZ/Game proxy with clean environment on GPU 0 only:
     `CUDA_VISIBLE_DEVICES=0 LORR_BENCH_DEFAULT_VISIBLE_GPU=0`.
   - Run with no `LORR_GAME_*` / `LORR_ORZ_*` overrides first, then run one
     forced-profile pass with `LORR_COMBINED_SCENE_PROFILE=orz` to rule out map
     classification drift.

3. If HEAD loses materially against `66cbc78`, bisect code-impact commits after
   `66cbc78` before tuning new heuristics.
   - First checkpoints: `4b8792b`, `8517527`, `c93fc74`, `7bfe07b`,
     `fe197be`, then scheduler and Room-related commits through HEAD.
   - Record ORZ metric, planner mean, entry timeouts, and whether the
     `combined.planner.game_official_guard` / `combined.scheduler.game_official_guard`
     counters fire.

4. Add an ORZ guardrail to the default promotion policy.
   - Any default scheduler, planner, or executor change must preserve the ORZ
     proxy relative to the protected local baseline before it can be submitted.
   - Room-only or iron-only improvements stay diagnostic if they do not pass
     ORZ, `rand-A`, and `fulfill-A/C` smoke checks.

5. Optimization direction after ORZ is protected.
   - Do not continue broad Room candidate-scoring probes; the latest Room
     release-priority pass failed to clear the default line.
   - Prefer narrow, profile-gated regression fixes: ORZ timing/flowcap
     restoration, random-map guardrail stabilization, then warehouse/Room
     diagnostics only after the total-score baseline is preserved.

## Terrain and Agent-Count Split Implementation 2026-04-25

The current algorithm should no longer be treated as one global default lane.
This pass adds an explicit agent-count dimension to scene classification and
routes scheduler knobs through terrain-plus-scale overrides.

Agent-count scales:

| scale | agents |
|---|---:|
| `tiny` | `< 200` |
| `small` | `200..399` |
| `medium` | `400..999` |
| `large` | `1000..4999` |
| `huge` | `>= 5000` |

Implementation changes:

- `CombinedTrackProfile::SceneClassification` now records `agent_scale` and
  `agent_scale_name`, so every component can distinguish cases such as
  `room_tiny`, `random_medium`, `warehouse_large`, and `iron_harvest_huge`.
- Default component gating now uses both terrain and scale:
  - Room scheduler/executor remain enabled for non-huge room instances.
  - Iron planner/scheduler are default-enabled only for huge iron-harvest
    instances.
  - City scheduler is disabled for tiny city instances.
  - Random scheduler remains enabled from the medium scale upward.
- Scheduler parameters can now be overridden with terrain+scale-specific env
  names before falling back to terrain or generic values. Examples:
  - `LORR_ROOM_TINY_ACTIVE_TASK_CAP`
  - `LORR_ROOM_TINY_REFINED_TASK_TOP_K`
  - `LORR_WAREHOUSE_LARGE_ACTIVE_TASK_CAP`
  - `LORR_RANDOM_MEDIUM_SCHEDULER_REGION_LIMITED_CANDIDATE_MAX_TASKS`
  - `LORR_RANDOM_MEDIUM_SCHEDULER_REGION_LIMITED_CANDIDATE_ACTIVE_CAP_MIN_TASKS`

Policy impact:

- This keeps the protected defaults intact where they have validation support:
  warehouse large cap remains `496`, Room tiny cap remains `105`, Room refined
  top-k remains `8`, and Random medium-plus keeps the region-limited candidate
  lane.
- Future tuning should be submitted as profile-scale changes, not broad global
  changes. For example, a Room-150 improvement should use
  `LORR_ROOM_TINY_*`; a fulfill-2500 improvement should use
  `LORR_WAREHOUSE_LARGE_*`; an ORZ-5000 change should stay under Game/ORZ huge
  profile gates.
- Any new default promotion still requires the cross-map guardrails from the
  ORZ regression plan. The split only narrows the blast radius; it does not make
  unvalidated terrain-specific changes safe by itself.

## Terrain-Scale Optimization Matrix 2026-04-25

This refresh combines the new profile-scale implementation with another pass
over the official problem notes, prior local docs, and public MAPF literature.
External reference points:

- Official LoRR evaluation notes describe hidden instances across seven domains
  with team sizes from `50` to `10000`, variable communication time, delays,
  task lengths, and simulation horizons. This confirms that a single global
  algorithm is structurally wrong.
- PIBT remains the correct low-latency primitive for real-time control: it is
  designed for iterative MAPF and scales to many agents, but its theoretical
  strengths depend on graph structure and short local decisions.
- RHCR is the right conceptual model for lifelong warehouse-style domains:
  resolve only a bounded horizon, keep plans pliable, and adapt to new goals.
- Traffic Flow Optimization and GGO both point to the same hidden failure mode:
  shortest-path guidance creates congestion as agent count rises, so large
  instances need traffic organization rather than only better distances.
- MAPF-LNS is useful as a bounded local repair idea, but only for small
  selected neighborhoods; it is not a safe full-loop replacement under LoRR's
  real-time budget.
- The 2025 No Man's Sky report emphasizes EPIBT, multi-action operations,
  graph guidance, parallel LNS, and a simple scheduler as the winning pattern
  for up to `10000` agents with rotations.

Profile-scale strategy:

| map family | tiny / small | medium | large | huge |
|---|---|---|---|---|
| `warehouse` / `fulfill` | nearest-plus-suffix scheduler; keep candidate set broad enough for short corridors | enable region candidate filtering only after random/warehouse guardrails | tune `LORR_WAREHOUSE_LARGE_ACTIVE_TASK_CAP`, candidate max, suffix/age balance; RHCR-style bounded windows | bounded batch assignment, congestion-aware completion selection, far/unopened requester splits; no full candidate sort |
| `iron_harvest` | official path unless local proxy proves profile match | official path | diagnostic only | profile-specific bounded planner/scheduler; prioritize requester-state and traffic-flow splits over guided lower-bound calls inside scheduler loops |
| `city` / `bos` | official path or minimal scheduler only | bin-level congestion scoring, avoid heavy planner | congestion-aware completion placement and soft trunk-road penalties | same as large, but cap batch widths aggressively to protect time budget |
| `game` / `orz` | official path unless profile-forced smoke improves | keep as regression guardrail | profile-gated flowcap/timing probes | EPIBT-style operation catalog or flowcap wrapper only behind ORZ/Game gates; protect `orz=3614` line |
| `random` | official path; avoid overhead | region-limited candidate extraction and small local conflict repair | region balance plus bounded LNS-style repair on blocked clusters | avoid broad global repair; use graph guidance or traffic costs first |
| `room` | portal-aware scheduler, active cap, refined top-k; tune only with `LORR_ROOM_TINY_*` | portal pressure and stale-assignment diagnostics | avoid tiny-room defaults unless validated | combined Room defaults disabled unless a hidden huge-room proxy proves useful |
| `maze` | official path plus topology diagnostics | dead-end/junction/corridor rules, no global scheduler | token/directional corridor locks only if topology counters are decisive | keep dense-map huge logic off; use local corridor admission if needed |

New implementation surface for this matrix:

- Existing profile-scale overrides remain:
  - `LORR_<PROFILE>_<SCALE>_ACTIVE_TASK_CAP`
  - `LORR_<PROFILE>_<SCALE>_REFINED_TASK_TOP_K`
  - `LORR_<PROFILE>_<SCALE>_SCHEDULER_REGION_LIMITED_CANDIDATE_MAX_TASKS`
  - `LORR_<PROFILE>_<SCALE>_SCHEDULER_REGION_LIMITED_CANDIDATE_ACTIVE_CAP_MIN_TASKS`
- This pass extends profile-scale control to the knobs most relevant to
  different agent counts:
  - `ASSIGNMENT_BATCH_CAP`
  - `ASSIGNMENT_REGION_LIMITED_ENABLE`
  - `ASSIGNMENT_REGION_LIMITED_MAX_RADIUS_BINS`
  - `ASSIGNMENT_REGION_LIMITED_FALLBACK_ENABLE`
  - `COMPLETION_CANDIDATE_SELECTION_ENABLE`
  - `COMPLETION_CANDIDATE_BIN_SIZE`
  - `COMPLETION_CONGESTION_AWARE_ENABLE`
  - `COMPLETION_CONGESTION_BIN_SIZE`
  - `COMPLETION_CONGESTION_PENALTY_WEIGHT`
  - `COMPLETION_CONGESTION_PENALTY_DIVISOR`
  - `COMPLETION_CONGESTION_MAX_PENALTY`
  - `ASSIGNMENT_CONGESTION_AWARE_ENABLE`
  - `ASSIGNMENT_CONGESTION_BIN_SIZE`
  - `ASSIGNMENT_CONGESTION_TASK_WEIGHT`
  - `ASSIGNMENT_CONGESTION_AGENT_WEIGHT`
  - `ASSIGNMENT_CONGESTION_PENALTY_DIVISOR`
  - `ASSIGNMENT_CONGESTION_MAX_PENALTY`
  - `SCHEDULER_REGION_LIMITED_CANDIDATE_EXTRACTION_ENABLE`
  - `SCHEDULER_REGION_LIMITED_CANDIDATE_TASK_MULTIPLIER`
  - `SCHEDULER_REGION_LIMITED_CANDIDATE_MIN_TASKS`
  - `SCHEDULER_REGION_LIMITED_CANDIDATE_AGE_CREDIT_DIVISOR`
  - `SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_ENABLE`
  - `SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_MIN_PER_BIN`
  - `SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_RESERVE_PCT`
  - `SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_START_TIMESTEP`
  - `ACTIVE_TASK_EARLY_CAP`
  - `ACTIVE_TASK_EARLY_END_TIMESTEP`
  - `ACTIVE_TASK_PRESSURE_DELTA`
  - `ACTIVE_TASK_PRESSURE_START_TIMESTEP`
  - `ACTIVE_TASK_PRESSURE_END_TIMESTEP`
  - `ACTIVE_TASK_PRESSURE_MAX_BUDGET`
  - `ACTIVE_TASK_PRESSURE_MIN_FREE_AGENTS`
  - `ACTIVE_TASK_PRESSURE_MIN_FREE_TASKS`
  - `ACTIVE_TASK_DIAG_ENABLE`
  - `ACTIVE_TASK_DIAG_PORTAL_RADIUS`
  - `AGENT_BUDGET_SELECTION_ENABLE`
  - `AGENT_BUDGET_SELECTION_START_TIMESTEP`
  - `AGENT_BUDGET_SELECTION_END_TIMESTEP`
  - `AGENT_BUDGET_SELECTION_TASK_LIMIT`
  - `PORTAL_POPULARITY_PENALTY_WEIGHT`
  - `PORTAL_POPULARITY_PENALTY_MAX`
  - `PORTAL_POPULARITY_PENALTY_RADIUS`
  - `PORTAL_POPULARITY_PENALTY_NEAR_TIE_DELTA`

Concrete examples:

- `LORR_WAREHOUSE_LARGE_ASSIGNMENT_BATCH_CAP=384`
- `LORR_WAREHOUSE_LARGE_COMPLETION_CONGESTION_AWARE_ENABLE=1`
- `LORR_RANDOM_MEDIUM_SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_ENABLE=1`
- `LORR_CITY_LARGE_COMPLETION_CONGESTION_PENALTY_WEIGHT=2`
- `LORR_IRON_HARVEST_HUGE_COMPLETION_CANDIDATE_BIN_SIZE=64`

Next optimization order:

1. Run profile-scale clean baselines for the public proxies that represent
   online families: `room` tiny, `random` medium, `warehouse` large,
   `iron_harvest` huge, `city` large, `game` huge, `maze` tiny/medium.
2. Tune only one profile-scale lane at a time. A candidate may improve its own
   family but still cannot be submitted unless ORZ, random, and fulfill
   guardrails remain acceptable.
3. Start with scheduler-only profile-scale sweeps because they are cheap and
   now isolated:
   - `warehouse_large`: active cap, assignment batch cap, completion congestion
     weight/bin size.
   - `random_medium`: region candidate max/min, balanced bin selection, age
     credit.
   - `city_large`: completion congestion bin/weight.
   - `room_tiny`: active cap/top-k only; stop portal score probes until stale
     assignment diagnostics exist.
4. Planner-side work should be profile-gated and postponed until scheduler
   sweeps stop moving the score. The planner candidates are ORZ/Game EPIBT-like
   operation catalogs, maze/room corridor admission, and iron requester-state
   bounded planning.

## Profile-Scale Sweep 2026-04-25

All benchmark probes in this pass used GPU 0 only via
`CUDA_VISIBLE_DEVICES=0 LORR_BENCH_DEFAULT_VISIBLE_GPU=0`.

Baseline and switch checks:

| case | setting | 1000 tasks | 2000 tasks | decision |
|---|---:|---:|---:|---|
| `random-example_400` | default | 742 | n/a | keep current random-medium defaults |
| `random-example_400` | balanced candidate extraction | 733 | n/a | reject; spatial quota dilutes high-score tasks |
| `random-example_400` | assignment task congestion off | 732 | n/a | reject; congestion signal is useful |
| `random-example_400` | assignment max penalty 64 | 735 | n/a | reject; weaker congestion hurts |
| `random-example_400` | assignment congestion bin size 16 | 741 | n/a | reject; finer bins underweight useful hotspot signal |
| `random-example_400` | assignment congestion bin size 64 | 747 | 1485 | reject as default; short-run lift but below 2000 default |
| `random-example_400` | candidate multiplier 4 | 736 | n/a | reject; broader candidate set adds lower-quality fallback edges |
| `random-example_400` | region candidate extraction off | 731 | n/a | reject; default region filter is a net gain |
| `random-example_400` | external planner max horizon 4, explicit env override | 751 | 1496 | keep experimental; explicit override beat both windows |
| `random-example_400` | scoped `rand-A` combined+external planner h4 after instance-prefix fix | 6 @ 200 ticks | n/a | reject; external facade now truly triggers, but task throughput collapses versus default short-run line |
| `random-example_400` | promote `open_relaxed` horizon 4 to default, no env override | 731 | 1492 | reject as default; promotion did not reproduce the 1000-tick lift and only weakly beat 2000 default |
| `bos-example_600` | default | 423 | n/a | keep city scheduler enabled |
| `bos-example_600` | completion penalty weight 0 | 422 | n/a | reject; congestion direction is useful |
| `bos-example_600` | completion penalty weight 2 | 408 | n/a | reject; over-penalizes trunk-road demand |
| `bos-example_600` | completion penalty divisor 2 | 426 | 998 | promote for city-medium default |
| `bos-example_600` | completion penalty divisor 3 | 433 | 985 | keep experimental; no-env 1000 validation was lower |
| `bos-example_600` | divisor 2 plus max penalty 256 | 427 | n/a | reject; cap underperforms divisor 3 |
| `bos-example_600` | completion bin size 64 | 395 | n/a | reject; coarse bins over-aggregate city congestion |
| `bos-example_600` | combined scheduler off | 284 | n/a | reject; city scheduler is required |
| `fulfill-example_2500` | default | 298 | 2190 | keep as long-run guardrail |
| `fulfill-example_2500` | fixed active cap 384 | 358 | 2118 | reject as default; short-run lift but long-run loss |
| `fulfill-example_2500` | early cap 384 until 1000 | 334 | 2164 | reject as default; still below 2000 guardrail |
| `fulfill-example_2500` | early cap 384 until 500 | n/a | 2111 | reject as default |
| `fulfill-example_2500` | adaptive active cap 384, restore active <= 352 | 316 | n/a | reject; early restore loses most fixed-low-cap startup gain |
| `fulfill-example_2500` | adaptive active cap 384, restore active <= 320 | 333 | 2024 | reject; two-phase cap worsens long-run turnover |
| `fulfill-example_2500` | completion-turnover penalty weight `1`, divisor `32` | 340 | 2141 | reject; improves startup without cap change but still below 2000 default |
| `fulfill-example_2500` | completion-turnover penalty weight `1`, divisor `64` | 310 | n/a | reject; weaker penalty loses most short-window signal |
| `fulfill-example_2500` | completion-turnover penalty weight `1`, pickup credit `1`, divisor `32` | 341 | 2119 | reject; pickup-side credit preserves startup but worsens long-window flow |
| `fulfill-example_2500` | completion-turnover penalty weight `1`, divisor `32`, boundary row margin `8` | 327 | 2054 | reject; storage/interior-only penalty loses long-window turnover |
| `fulfill-example_2500` | completion-turnover penalty weight `1`, divisor `32`, max finish degree `2` | 348 | 2121 | reject; topology gate improves startup but still loses long-window throughput |
| `fulfill-example_2500` | completion-turnover penalty weight `1`, divisor `32`, max finish degree `3` | 321 | n/a | reject; including more open cells destroys the degree-2 signal |
| `fulfill-example_2500` | completion-turnover penalty weight `1`, divisor `32`, max finish degree `2`, end timestep `1000` | n/a | 2082 | reject; early-only task reordering worsens recovery after the window |
| `fulfill-example_2500` | handoff edge penalty weight `16`, boundary margin `8` | 325 | 2078 | reject; same-side pickup bias improves startup but damages long-window task chain flow |
| `fulfill-example_2500` | active cap `384` plus handoff edge penalty weight `16`, boundary margin `8` | 332 | n/a | reject; not complementary with the stronger short-window cap signal |
| `room-example_150` | early cap 106 until 500 | 197 / 186 retest | n/a | keep experimental only; short-window signal is unstable |
| `room-example_150` | fixed active cap 106 | 168 | n/a | reject; static `+1` cap is harmful |
| `room-example_150` | current no-env default after Room controls | 181 | n/a | baseline for this pass; below historical line |
| `room-example_150` | profile-scale pressure `+1,max_budget=0` | 187 | n/a | keep experimental; recovers some short-run loss only |
| `room-example_150` | profile-scale pressure `+2,max_budget=0` | 187 | n/a | reject; no gain over `+1` |
| `room-example_150` | early cap 107 until 500 | 180 | n/a | reject; cap window has a narrow peak |
| `room-example_150` | early cap 106 until 500 plus pressure `+1` | 165 | n/a | reject; budget mechanisms conflict |
| `room-example_150` | cross-component edge penalty 8 at cap saturation | 177 | n/a | reject as policy; keep control for diagnostics only |
| `room-example_150` | Room small carryover cap `+1`, opened/cross/age `70/60/70` | 194 / 190 retest | 316 | reject as default; 2000 below disabled control |
| `room-example_150` | Room small carryover cap `+1`, opened/cross/age `70/60/70`, end `1000` | n/a | 305 | reject; early stop is worse |
| `room-example_150` | Room small carryover cap `-1`, opened/cross/age `70/60/70` | n/a | 316 | reject; tightening does not recover flow |
| `room-example_150` | Room small carryover disabled | n/a | 335 | keep default-off; long-window guardrail |
| `room-example_150` | no-env after temporary carryover-small default | 193 | 316 | reverted; short-window gain does not survive 2000 |
| `room-example_150` | true Room small pressure `+1,max_budget=0` | 176 | n/a | reject; earlier `TINY` pressure labels were not profile hits |
| `room-example_150` | profile-scale agent-budget selection | 178 | n/a | reject; nearest-task free-agent filtering hurts |
| `room-example_150` | true Room small agent-budget selection | 199 | 298 | reject as default; short-window lift collapses by 2000 |
| `room-example_150` | true Room small agent-budget selection, end `1000` | n/a | 299 | reject; early stop does not recover long-window flow |
| `room-example_150` | true Room small agent-budget selection, end `500` | n/a | 325 | reject; closest variant but still below disabled control |
| `room-example_150` | true Room small agent-budget selection, end `250` | n/a | 297 | reject; too narrow and unstable |
| `room-example_150` | true Room small cross-component edge penalty 8 at cap saturation | 180 | n/a | reject; broad cross-component penalty still does not help |
| `room-example_150` | Room small portal popularity near-tie, weight `2`, delta `4` | 188 | 312 | reject; near-tie gate is still too broad |
| `room-example_150` | Room small portal popularity near-tie, weight `2`, delta `1` | 190 | 333 | reject as default; close but below disabled control |
| `room-example_150` | Room small portal popularity near-tie, weight `1`, delta `1` | 181 | n/a | reject; weak penalty loses the short-window signal |
| `room-example_150` | external planner facade enabled | 181 | n/a | reject; facade did not commit useful Room path |
| `room-example_150` | Room portal-yield postprocess, radius `1`, max yields `8` | 195 | 298 | reject as default; strong short lift but long-window collapse |
| `room-example_150` | Room portal-yield postprocess, radius `1`, max yields `8`, end `1000` | n/a | 292 | reject; early-only gate is worse |
| `room-example_150` | Room portal-yield postprocess, radius `1`, max yields `2` | 180 | n/a | reject; weaker yielding loses the short-window signal |
| `room-example_150` | Room portal-yield conflict-only, radius `1`, all subrules | 183 | n/a | reject; stationary-blocked subrule dilutes signal |
| `room-example_150` | Room portal-yield conflict-only, radius `2`, all subrules | 169 | n/a | reject; wider portal radius over-yields |
| `room-example_150` | Room portal-yield stationary-only, radius `1` | 179 | n/a | reject; waiting behind stationary/rotating occupants hurts |
| `room-example_150` | Room portal-yield target+edge only, radius `1` | 191 | 311 | reject as default; best yield variant but still below 2000 control |
| `room-example_150` | Room portal-yield target-only, radius `1` | 190 | 294 | reject; target conflicts carry the short signal but long-window flow is worse than target+edge |
| `room-example_150` | Room portal-yield edge-only, radius `1` | 184 | n/a | reject; edge-swap alone is weak |
| `room-example_150` | Room portal-yield target+edge, max yields `4` | 191 | 302 | reject; reducing per-step yielding does not fix long-window flow |
| `room-example_150` | Room portal-yield target+edge, agent cooldown `10` | 190 | 299 | reject; repeated-yield cooldown does not explain the regression |
| `room-example_150` | Room windowed primary subset repair, blocked-forward min `2` | 196 | 319 | reject as default; best short-window result but long-window still below control |
| `room-example_150` | Room windowed primary subset repair, blocked-forward min `3` | 185 | 290 | reject; intermediate threshold is worse than both BF2 and BF4 |
| `room-example_150` | Room windowed primary subset repair, blocked-forward min `4` | 190 | 336 | promote as default inside explicit Room subset experiment; first variant above disabled 2000 control |
| `room-example_150` | Room windowed primary subset repair, blocked-forward min `5` | 196 | 303 | reject; high short-window score but long-window flow collapses |
| `room-example_150` | Room windowed primary subset repair, BF4 + rollout admission | 185 | 271 | reject; projection gate is too conservative and adds cost |
| `room-example_150` | Room windowed primary subset repair, BF4 + strict gain gate | 186 | 325 | reject; actionful-only candidates include useful BF4 repairs |
| `room-example_150` | Room windowed primary subset repair, BF4 + cluster max `5` | 190 | 325 | reject; wider joint cluster over-repairs long-window flow |
| `room-example_150` | Room windowed primary subset repair, BF4 + option max `6` | 184 | n/a | reject; adding one more local action candidate worsens short-window flow |
| `room-example_150` | Room windowed primary subset repair, BF4 + option max `4` | 174 | n/a | reject; pruning local options removes useful repairs |
| `room-example_150` | Room windowed primary subset repair, BF4 + actionful-only progress gate | 177 | n/a | reject; local progress gate removes useful setup/turn repairs |
| `room-example_150` | Room windowed primary subset repair, BF4 + end timestep `1000` | n/a | 299 | reject; early-only BF4 leaves state that later default flow cannot recover |
| `room-example_150` | Room windowed primary subset repair, BF4 + start timestep `1000` | n/a | 319 | reject; late-only BF4 is below continuous BF4 and disabled control |
| `room-example_150` | Room windowed primary subset repair, BF4 + actionful-only max cluster `2` | 188 | 295 | reject; pruning larger actionful-only setup repairs collapses long-window flow |
| `room-example_150` | Room windowed primary subset repair, BF4 + actionful-only max cluster `3` | 182 | n/a | reject; looser actionful-only cluster gate is also below BF4 control |

Note: `room-example_150.json` loads `agents/room-example_250.agents`, which is
classified as `small` by the current profile thresholds. New profile-scale Room
experiments for this benchmark should use `LORR_ROOM_SMALL_*`; older `TINY`
labels in this section should be read as historical probe names, not the actual
profile scale for this input. Where an old run used only a `LORR_ROOM_TINY_*`
key against this benchmark, treat it as a default/no-op probe unless a matching
global `LORR_ROOM_*` key was also present.

Implementation carried forward:

- `warehouse_active_task_cap` now supports an explicit early-cap experiment:
  `LORR_WAREHOUSE_LARGE_ACTIVE_TASK_EARLY_CAP` and
  `LORR_WAREHOUSE_LARGE_ACTIVE_TASK_EARLY_END_TIMESTEP`.
- The early-cap default is intentionally off (`early_end=0`) because every
  validated 2000-tick run underperformed the long-run default, even when the
  1000-tick score improved.
- `warehouse_active_task_cap` also has a default-off pressure experiment:
  `LORR_WAREHOUSE_LARGE_ACTIVE_TASK_PRESSURE_DELTA`,
  `..._MAX_BUDGET`, `..._MIN_FREE_AGENTS`, `..._MIN_FREE_TASKS`,
  `..._START_TIMESTEP`, and `..._END_TIMESTEP`.
- Assignment congestion enable/bin-size and region candidate extraction enable
  now accept profile-scale overrides, e.g.
  `LORR_RANDOM_MEDIUM_ASSIGNMENT_CONGESTION_BIN_SIZE=16` and
  `LORR_CITY_LARGE_SCHEDULER_REGION_LIMITED_CANDIDATE_EXTRACTION_ENABLE=0`.
- Room early-cap and pressure-cap experiments now also accept profile-scale
  overrides such as `LORR_ROOM_SMALL_ACTIVE_TASK_PRESSURE_DELTA=1` for
  `room-example_150.json`, while the
  legacy `LORR_ROOM_ACTIVE_TASK_*` names remain valid global fallbacks.
- A default-off Room active-task diagnostic was added behind
  `LORR_ROOM_ACTIVE_TASK_DIAG_ENABLE` or
  profile-scale keys such as `LORR_ROOM_SMALL_ACTIVE_TASK_DIAG_ENABLE`. It
  records active carryover count,
  opened/unopened split, portal-near agents and targets, cross-component active
  assignments, and task age buckets. When scheduler benchmark diagnostics are
  enabled it also prints `[LORR_ROOM_ACTIVE_TASK_DIAG]` rows using the observed
  timestep. This is instrumentation for the next Room change, not a scheduling
  default.
- A default-off Room agent-budget selection experiment was added behind
  profile-scale keys such as `LORR_ROOM_SMALL_AGENT_BUDGET_SELECTION_ENABLE`.
  When active cap truncates free agents, it keeps agents closest to the first
  pending task targets instead of keeping the lowest ids. It now also has
  timestep gates (`..._START_TIMESTEP`, `..._END_TIMESTEP`) for early-only
  probes. Correct Room-small validation was mixed (`199` at 1000 ticks but
  `298` at 2000 ticks), so this remains a diagnostic branch only.
- Room portal popularity penalty now accepts profile-scale keys such as
  `LORR_ROOM_SMALL_PORTAL_POPULARITY_PENALTY_WEIGHT` and has an optional
  near-tie gate
  `LORR_ROOM_SMALL_PORTAL_POPULARITY_PENALTY_NEAR_TIE_DELTA`. The gate applies
  duplicate-portal penalties only when the agent's best and second-best
  lower-bound choices are close, preserving obvious best assignments.
- A default-off Room cross-component edge penalty was added behind
  profile-scale keys such as `LORR_ROOM_SMALL_CROSS_COMPONENT_EDGE_PENALTY`,
  with budget and timestep gates (`..._MAX_BUDGET`, `..._START_TIMESTEP`,
  `..._END_TIMESTEP`). The first validation was negative, so it must remain off
  by default.
- A default-off Room active-task carryover cap adjustment was added behind
  `LORR_ROOM_SMALL_ACTIVE_TASK_CARRYOVER_DELTA`, with budget, timestep,
  portal-radius, opened-task, cross-component, and age-bucket gates. It produced
  a short-window lift when targeted at opened/cross-component stale carryover,
  but the 2000-tick control regressed, so it remains off by default.
- A default-off Room planner portal-yield postprocess was added behind
  `LORR_ROOM_PORTAL_YIELD_POSTPROCESS_ENABLE`, with radius, max-yields,
  max-agents-per-portal, and timestep gates. It rewrites only the first default
  planner action before the existing invalid-forward sanitizer, so it is safe to
  A/B without changing scheduler assignment. Validation showed a real 1000-tick
  doorway signal (`195`) but a 2000-tick regression (`298`), so it remains an
  experimental diagnostic rather than a default policy.
- The portal-yield postprocess now has a conflict-only mode, enabled by default
  when the postprocess itself is enabled. It can separately gate same-target
  conflicts, edge swaps, and stationary-blocked moves. The stationary-blocked
  subrule defaults off because validation showed it hurts (`179` at 1000 ticks),
  while same-target conflict handling is the main useful short-window signal
  (`190` target only, `191` target+edge). Target-only dropped to `294` at 2000
  ticks, while target+edge reached `311`, still below the `335` disabled
  control. Reducing `MAX_YIELDS` to `4` preserved the 1000-tick result (`191`)
  but fell to `302` at 2000 ticks; adding an agent cooldown of `10` produced
  `190`/`299`. Keep edge-swap enabled inside this experimental branch, keep
  stationary-blocked disabled, and keep the whole postprocess default-off.
- A default-off Room windowed primary subset repair gate was added behind
  `LORR_ROOM_WINDOWED_PRIMARY_SUBSET_REPAIR_ENABLE` and requires
  `LORR_EXTERNAL_PLANNER_ENABLE=1` for execution. It lets Room instances use the
  existing external-facade windowed subset repair path for `dense_structured`
  and `balanced_default` policies instead of only applying one-step waits.
  `BLOCKED_FORWARD_MIN=2` reached `196` at 1000 ticks but only `319` at 2000;
  tightening the default experimental threshold to `4` reached `190`/`336`,
  the first Room small planner variant above the `335` disabled 2000-tick
  control. `BLOCKED_FORWARD_MIN=5` recovered the short-window `196` but dropped
  to `303` at 2000, so raw blocked-forward count is not a sufficient quality
  gate. `BLOCKED_FORWARD_MIN=3` was worse at both horizons (`185`/`290`), so
  the useful trigger is not monotonic with lower thresholds. A second
  default-off rollout admission gate was added behind
  `LORR_ROOM_WINDOWED_PRIMARY_SUBSET_ROLLOUT_ADMISSION_ENABLE` to reject
  candidates whose short prefix projects into worse downstream accepted,
  actionful, or blocked-forward metrics, but BF4+rollout fell to `185`/`271`
  and should remain rejected. A cheaper default-off strict-gain gate behind
  `LORR_ROOM_WINDOWED_PRIMARY_SUBSET_STRICT_GAIN_ENABLE` rejects actionful-only
  candidates, but it also regressed to `186`/`325`; keep it disabled because
  actionful-only candidates appear to be part of the useful BF4 repair set. The
  joint local solver now exposes a default-off Room subset cluster limit
  `LORR_ROOM_WINDOWED_PRIMARY_SUBSET_CLUSTER_MAX_SIZE`; increasing it from `4`
  to `5` held 1000 ticks at `190` but fell to `325` at 2000, so wider clusters
  over-repair. The local action list also has
  `LORR_ROOM_WINDOWED_PRIMARY_SUBSET_OPTION_MAX`; `6` dropped to `184`, while
  `4` dropped to `174`, confirming the current option width `5` is the useful
  local balance. A stricter actionful-only progress gate behind
  `LORR_ROOM_WINDOWED_PRIMARY_SUBSET_ACTIONFUL_ONLY_PROGRESS_ENABLE` dropped to
  `177`, so non-progress setup/turn actions are still part of the useful BF4
  repair set and that gate must remain off. The Room subset path now also has
  default-neutral timestep gates
  `LORR_ROOM_WINDOWED_PRIMARY_SUBSET_START_TIMESTEP` and
  `LORR_ROOM_WINDOWED_PRIMARY_SUBSET_END_TIMESTEP` for isolating early-vs-late
  BF4 effects without changing the default experiment behavior, but
  `END_TIMESTEP=1000` fell to `299` at 2000 ticks and `START_TIMESTEP=1000`
  reached only `319`; BF4's small long-window gain depends on continuous local
  correction rather than a fixed phase. A final default-off actionful-only
  limiter, `LORR_ROOM_WINDOWED_PRIMARY_SUBSET_ACTIONFUL_ONLY_MAX_CLUSTER_SIZE`,
  tested whether large actionful-only setup repairs were the bad cases. The
  answer was no: max `2` scored `188`/`295`, and max `3` scored `182` at 1000,
  so the actionful-only setup repairs are broadly coupled to the Room flow and
  should not be pruned by size.
  Keep the Room subset feature default-off until broader Room scales are
  checked.

Updated optimization path:

1. Do not retune random-medium by widening candidates or disabling congestion.
   The useful next random step is planner/executor local repair around blocked
   clusters, not scheduler candidate breadth.
2. Do not strengthen city completion congestion globally. The next city step
   should split penalties by road role or by local demand gradient, because both
   coarser bins and heavier weights hurt.
3. For warehouse-large, avoid full-run active-cap reduction. If warehouse early
   throughput remains important for a short public metric, test a two-phase
   policy that raises cap only when active assignments drain, rather than using
   a fixed timestep boundary.
4. The next code target should be adaptive warehouse cap based on observed
   `active_assignments` / `assignment_budget` pressure, behind
   `LORR_WAREHOUSE_LARGE_*` controls, then validate against both 1000 and 2000
   ticks before enabling by default.
5. For Room, stop promoting static cap changes from single short-window runs.
   The active-task cap surface is narrow and noisy: `106/end500` gave `197`
   once but `186` on retest, while adjacent or combined settings regressed.
   Use `ACTIVE_TASK_DIAG_ENABLE` to separate stale opened tasks near portals
   from ordinary newly released tasks, then tune release/continuation priority
   for opened tasks rather than adding broad cross-component penalties. The
   carryover-cap experiment confirms the same warning: targeted cap relief can
   improve 1000 ticks but still hurt 2000 ticks, so Room changes need at least a
   2000-tick same-code disabled-control before promotion.

2026-04-25 continuation:

- `fulfill-example_2500`, pressure cap `delta=-32,max_budget=0`: `345` tasks
  at 1000 ticks, but only `2085` at 2000 ticks. This repeats the earlier
  pattern: lowering warehouse cap helps startup but damages long-run flow.
- Keep warehouse pressure cap default-off. Further warehouse work should use
  richer state than cap pressure alone, such as source/target corridor load or
  completion-side turnover, before changing defaults.
- A default-off warehouse adaptive cap state machine was added behind
  `LORR_WAREHOUSE_ACTIVE_TASK_ADAPTIVE_ENABLE`. It starts from a low cap
  (`LORR_WAREHOUSE_ACTIVE_TASK_ADAPTIVE_LOW_CAP`) and restores the base cap
  only after the low-cap phase has saturated and active assignments drain below
  `LORR_WAREHOUSE_ACTIVE_TASK_ADAPTIVE_RESTORE_ACTIVE_MAX`. This directly
  tested the "low cap for startup, restore after drain" hypothesis. With low
  cap `384`, restore `352` reached only `316` at 1000 ticks; restore `320`
  improved to `333` at 1000 but fell to `2024` at 2000. Reject this family as a
  promotion path: the warehouse loss is not solved by active-count hysteresis,
  and future work should target task geography / corridor turnover rather than
  more cap thresholds.
- A default-off completion-side turnover penalty was added behind
  `LORR_WAREHOUSE_COMPLETION_TURNOVER_PENALTY_WEIGHT`. It adds a suffix-cost
  penalty for tasks whose final location is in a locally congested completion
  region, using `LORR_WAREHOUSE_COMPLETION_TURNOVER_PENALTY_DIVISOR`,
  `MAX_PENALTY`, and `BIN_SIZE`. This tested task geography without lowering
  the active cap. Weight `1`, divisor `32`, max `128` reached `340` at 1000
  ticks and `2141` at 2000; divisor `64` fell to `310` at 1000. This is a
  better direction than cap hysteresis because it preserves more long-window
  throughput, but still misses the 2000 guardrail (`2190`). Keep it default-off;
  the next warehouse attempt should distinguish inbound pickup lanes from
  outbound completion lanes instead of using one finish-location congestion
  scalar. A follow-up pickup-side credit
  `LORR_WAREHOUSE_COMPLETION_TURNOVER_PICKUP_CREDIT_WEIGHT=1` made the penalty
  depend on `finish_congestion - pickup_congestion`; it held the short-window
  signal (`341`) but dropped the 2000-tick result to `2119`, worse than
  finish-only. Simple net congestion is therefore not enough: pickup congestion
  is not interchangeable with outbound completion congestion, and future work
  needs lane/topology roles rather than subtracting two local bin counts. A
  second follow-up, `LORR_WAREHOUSE_COMPLETION_TURNOVER_BOUNDARY_ROW_MARGIN=8`,
  skipped top/bottom boundary completions so the penalty mostly targeted
  interior/storage completions. It scored only `327`/`2054`, worse than the
  all-finish variant. A topology-gated follow-up added
  `LORR_WAREHOUSE_COMPLETION_TURNOVER_MAX_FINISH_DEGREE` and optional
  `START_TIMESTEP` / `END_TIMESTEP` controls. Restricting the penalty to
  low-degree finish cells (`max_finish_degree=2`) improved the 1000-tick score
  to `348`, but still fell to `2121` at 2000 ticks. Widening to degree `3`
  scored only `321` at 1000, and ending the degree-2 penalty at timestep `1000`
  fell further to `2082` at 2000. End the current turnover-penalty family here:
  row bands, local bin counts, and simple cell-degree gates do not capture the
  warehouse's useful circulation roles. The next warehouse attempt should model
  directional lane flow or task-chain handoff explicitly, not add another scalar
  suffix penalty. A first edge-level handoff attempt added default-off
  `LORR_WAREHOUSE_HANDOFF_EDGE_PENALTY_WEIGHT` and
  `LORR_WAREHOUSE_HANDOFF_EDGE_BOUNDARY_MARGIN`; it penalizes assignments where
  the free agent's current half-map side differs from the next pickup boundary
  side. Weight `16`, margin `8` scored `325` at 1000 and only `2078` at 2000;
  combining it with active cap `384` scored `332` at 1000, below cap-only
  `358`. This rejects simple top/bottom side bias as a warehouse solution. The
  next viable model needs lane orientation and congestion state around actual
  corridors, not just pickup-side matching.
- `random-example_400`, assignment congestion bin size `64`: improves the
  1000-tick proxy from `742` to `747`, but trails the 2000-tick default
  (`1485` vs `1489`). Keep bin-size profile-scale tuning available, but do not
  promote it as a random-medium default. A later external-planner probe set
  `LORR_EXTERNAL_PLANNER_MAX_HORIZON=4` for Random's `open_relaxed` policy and
  scored `751`/`1496`, but promoting that value into the profile default did
  not reproduce the short-window gain (`731` at 1000, `1492` at 2000). Leave
  the default horizon at `6` and keep horizon `4` as a retest-only candidate
  until the policy override path and no-env profile path explain the divergence.
  Next Random work should target deterministic scheduler-side features first:
  row/column demand dispersion, active-agent-to-task pressure by spatial bin,
  and late-window avoidance of over-concentrating fallbacks, rather than
  promoting planner-horizon changes from a single env-only run.
- `bos-example_600`, completion congestion divisor `2`: improves both 1000
  ticks (`426` vs `423`) and 2000 ticks (`998` vs `974`). Follow-up `divisor=3`
  produced one stronger explicit 1000-tick run (`433`) and stayed above the old
  2000-tick default (`985` vs `974`), but no-env validation after promotion only
  reached `426`, below the prior divisor-2 no-env validation (`428`). Keep
  divisor `2` as the city-medium default and leave divisor `3` experimental.
- `bos-example_600`, completion max penalty `256` with the city-medium default
  divisor underperforms (`427`), so the improvement comes from softer global
  penalty scaling rather than clipping only the hottest bins.
- `room-example_150`, early cap `106` until timestep `500`: one run reached
  `197` tasks at 1000 ticks, but the retest under the current code reached only
  `186`. This is not stable enough to promote.
- `room-example_150`, full-run static cap `106`: `168` tasks at 1000 ticks.
  This confirms the Room improvement is not "more active tasks everywhere"; the
  useful signal is pressure-triggered release at saturation. Keep Room cap `105`
  and diagnose stale portal carryover before enabling any default change.
- After adding profile-scale Room controls, the no-env Room 1000-tick baseline
  in this pass was `181`. Later scale-name validation showed that
  `room-example_150` is Room-small, so the older `LORR_ROOM_TINY_*` pressure
  probes against this input should be treated as no-op/default-variance probes.
- `LORR_ROOM_TINY_AGENT_BUDGET_SELECTION_ENABLE=1` reached only `178` at 1000
  ticks. The loss suggests that selecting free agents by nearest pending target
  disrupts doorway flow, but because this benchmark is Room-small this exact
  profile-scale key did not match. Future validation should use
  `LORR_ROOM_SMALL_AGENT_BUDGET_SELECTION_ENABLE` before drawing a final
  scale-local conclusion.
- `LORR_ROOM_TINY_CROSS_COMPONENT_EDGE_PENALTY=8` with
  `MAX_BUDGET=0` reached only `177` at 1000 ticks, but this key also did not
  match the Room-small input. The diagnostic observation that many active tasks
  are cross-component still should not be interpreted as proof that broad
  suppression is useful; validate any such rule with `LORR_ROOM_SMALL_*`.
- `LORR_ROOM_TINY_ACTIVE_TASK_PRESSURE_DELTA=2` with `MAX_BUDGET=0` reached
  `187`, matching `+1` and giving no extra gain, but the profile-scale key did
  not match this input. Combining `early106/end500` with pressure `+1` fell to
  `165`, so cap mechanisms should still not be stacked without a matching
  Room-small validation.
- `LORR_ROOM_TINY_ACTIVE_TASK_EARLY_CAP=107` until timestep `500` reached
  `180`; because this key did not match the Room-small input, keep only the
  broader lesson that early-cap observations must be validated with the correct
  profile-scale key before promotion.
- `LORR_ROOM_SMALL_AGENT_BUDGET_SELECTION_ENABLE=1` is the first matching
  profile-scale validation for the nearest-task free-agent filter. It reached
  `199` at 1000 ticks, but only `298` at 2000 ticks against a same-code disabled
  control of `335`. Timestep gates did not fix the issue: `END_TIMESTEP=1000`
  reached `299`, `END_TIMESTEP=500` reached `325`, and `END_TIMESTEP=250`
  reached `297`. Keep the selector as a diagnostic branch only; Room work should
  move back to task release / continuation priority and doorway wait behavior.
- `LORR_ROOM_SMALL_CROSS_COMPONENT_EDGE_PENALTY=8` with `MAX_BUDGET=0` reached
  `180` at 1000 ticks. The matching Room-small result confirms that broad
  cross-component suppression is still not a useful default path.
- `LORR_ROOM_SMALL_ACTIVE_TASK_CARRYOVER_DELTA=1` with
  `MAX_BUDGET=0`, `MIN_OPENED=70`, `MIN_CROSS_COMPONENT=60`, and
  `MIN_AGE_GE_100=70` reached `194` and `190` on 1000-tick runs. Temporarily
  promoting the same policy to the Room-small default gave `193` at 1000 ticks,
  but only `316` at 2000 ticks versus `335` with
  `LORR_ROOM_SMALL_ACTIVE_TASK_CARRYOVER_DELTA=0`. Revert the default and keep
  the control for diagnostics only.
- Adding `END_TIMESTEP=1000` to the same Room-small carryover `+1` rule dropped
  the 2000-tick result further to `305`; flipping the rule to
  `DELTA=-1` reached only `316`. Both confirm that active-cap perturbation is
  the wrong long-window lever for this Room small case.
- `LORR_ROOM_SMALL_ACTIVE_TASK_PRESSURE_DELTA=1` with `MAX_BUDGET=0` reached
  only `176` at 1000 ticks. This invalidates the earlier apparent
  `LORR_ROOM_TINY_ACTIVE_TASK_PRESSURE_*` signal for `room-example_150`, because
  that input is `small` and the `TINY` profile-scale key did not match.
- Near-tie portal diversity was better than the earlier broad popularity
  penalty but still not default-worthy. `WEIGHT=2,NEAR_TIE_DELTA=4` reached
  `188` at 1000 ticks and only `312` at 2000. Tightening to
  `WEIGHT=2,NEAR_TIE_DELTA=1` improved the tradeoff (`190` at 1000, `333` at
  2000) but remained below the `335` disabled control. Weakening to `WEIGHT=1`
  collapsed to `181` at 1000. Keep the near-tie gate default-off; the next Room
  work should move below scheduler scoring into planner/executor doorway wait
  behavior or active-task continuation handling.
- External planner facade enablement reached `181` at 1000 ticks and the facade
  commit metrics stayed at zero, so it is not an effective Room path in the
  current pipeline.
- The new default-off portal-yield planner postprocess confirms that doorway
  wait behavior is a real Room lever but needs state-aware gating. Radius `1`
  with `MAX_YIELDS=8` lifted 1000 ticks to `195`, yet 2000 ticks fell to `298`;
  adding `END_TIMESTEP=1000` fell further to `292`, and weakening to
  `MAX_YIELDS=2` gave only `180` at 1000. Do not promote blind per-portal
  first-step throttling. The next Room planner attempt should require a local
  blocked/oscillation signal or a planned edge conflict before yielding, rather
  than throttling every contested doorway.
- Splitting conflict-only yielding showed that same-target first-step conflicts
  are the main reliable short-window signal in this branch: target-only reached
  `190`, target+edge reached `191`, edge-only reached `184`, and stationary-only
  reached `179`. The 2000-tick validation separated target+edge (`311`) from
  target-only (`294`), so edge-swap is weak alone but useful when paired with
  target conflicts. Limiting yields to `4` (`191`/`302`) and adding a one-cycle
  agent cooldown (`190`/`299`) both worsened long-window throughput, so the
  regression is not caused simply by too many waits in one timestep or by
  repeatedly sacrificing the same agent. Moving the signal into windowed primary
  subset repair is stronger: the wide Room gate (`BLOCKED_FORWARD_MIN=2`) gave
  `196`/`319`, while the stricter gate (`BLOCKED_FORWARD_MIN=4`) gave
  `190`/`336`. The next Room planner optimization should keep the strict gate
  and add rollout admission or Room scale-specific promotion checks before
  enabling it by default.

## Official Leaderboard Refresh 2026-04-26

Source: public Main round API
`https://www.leagueofrobotrunners.org/api/leader_board?track=Combined&comp_id=69ddc7598fc62aa3a2f634ad`
queried on 2026-04-26. The top-level public board only exposes the best row per
team, but the same API's `all_submissions` payload includes `S1mple` /
`LORR26_BomBooooo` historical submissions. The latest visible row,
`2026-04-25T19:39:56.796Z`, is treated as the official result corresponding to
commit `072576a` because it was submitted immediately after that commit.

Public virtual-best and visible leader by instance:

| instance | virtual best | visible leader | leader tasks | ratio |
|---|---:|---|---:|---:|
| `bos` | 7913 | `claude4.6_opus` / Scheduler | 7810 | 0.987 |
| `fulfill-A` | 12637 | `YxuanwKeith` / Combined | 12633 | 1.000 |
| `fulfill-B` | 28848 | `YxuanwKeith` / Combined | 28230 | 0.979 |
| `fulfill-C` | 8493 | `YxuanwKeith` / Combined | 8446 | 0.994 |
| `iron` | 55930 | `YxuanwKeith` / Combined | 55930 | 1.000 |
| `maze-A` | 165 | `YxuanwKeith` / Combined | 143 | 0.867 |
| `maze-B` | 226 | `Rovnou` / Combined | 205 | 0.907 |
| `orz` | 3614 | `YxuanwKeith` / Combined | 3470 | 0.960 |
| `rand-A` | 7575 | `Someone` / Scheduler | 7575 | 1.000 |
| `room-A` | 473 | `wonder` / Scheduler | 436 | 0.922 |
| `room-B` | 631 | `wonder` / Scheduler | 565 | 0.895 |

Top public Combined row is currently `YxuanwKeith` at score `10.261`
(`2026-04-24T20:20:15.904Z`, submission `69ebd0808fc62aa3a220058d`), with
visible per-instance metrics:

| instance | tasks |
|---|---:|
| `bos` | 7679 |
| `fulfill-A` | 12633 |
| `fulfill-B` | 28230 |
| `fulfill-C` | 8446 |
| `iron` | 55930 |
| `maze-A` | 143 |
| `maze-B` | 187 |
| `orz` | 3470 |
| `rand-A` | 7262 |
| `room-A` | 386 |
| `room-B` | 561 |

Updated task state:

1. `072576a` is not a restored baseline. It scored `7.253337` and preserved
   only the historical `fulfill-B` and `room-B` task counts. It regressed the
   other nine instances against the best S1mple historical per-instance rows.
2. `rand-A` remains a hard guardrail. The public best is already at the virtual
   best (`7575`), and the visible Scheduler leader wins this instance without a
   broad Combined change. Keep Random defaults conservative: preserve region
   candidate extraction and assignment congestion; next Random experiments
   should be deterministic scheduler-side dispersion / blocked-cluster local
   repair only.
3. `fulfill-A/B/C` are now the clearest high-score public target because the
   visible Combined leader is near the virtual best on all three warehouse
   instances. The rejected local scalar cap, turnover, and side-handoff probes
   should stay default-off. Next warehouse work must model directional lane
   occupancy and pickup/finish corridor flow directly.
4. `iron` is no longer optional if the private result trails the current public
   line: the visible top row exactly matches the virtual best on `iron`.
   Continue to avoid guided per-candidate scheduler search; if reopened, use
   final selected edge feasibility checks or combined planner+scheduler state,
   not direct guided re-ranking.
5. `room-A/B` remain separate from Random and Warehouse. The public Scheduler
   leader is strong on both (`436`/`565`), which supports the existing plan to
   look below broad scheduler score modifiers and into doorway wait / local
   conflict handling. `ROOM_WINDOWED_PRIMARY_SUBSET` remains the closest
   default-off candidate, but still needs scale-specific guardrails.
6. `maze-A/B` have lower public ratios than warehouse and iron. Keep the
   restored official executor/planner path as the baseline, and only revisit
   maze after the private `072576a` row shows whether current changes damaged or
   preserved these smaller instances.

Next execution order:

1. Freeze the S1mple per-instance historical bests as hard gates.
2. Restore one profile lane at a time until the official result reaches at
   least the historical best for that instance.
3. Promote a new optimization only if it strictly exceeds the instance gate and
   does not move any checked guardrail below its own gate.
4. Run all validation on GPU 0 only.

## Delta Table Execution 2026-04-26

This section executes the comparison plan using the public API's
`all_submissions` payload for `S1mple` / `LORR26_BomBooooo`.

Known historical comparison against the current public virtual best:

| instance | current public best | best-total row tasks | best-total ratio | known latest row tasks | latest delta vs best-total | missing-to-best from best-total |
|---|---:|---:|---:|---:|---:|---:|
| `bos` | 7913 | 6270 | 0.792 | 6764 | +494 | 1643 |
| `fulfill-A` | 12637 | 11474 | 0.908 | 10636 | -838 | 1163 |
| `fulfill-B` | 28848 | 19605 | 0.680 | 20743 | +1138 | 9243 |
| `fulfill-C` | 8493 | 5398 | 0.636 | 4953 | -445 | 3095 |
| `iron` | 55930 | 11556 | 0.207 | 11569 | +13 | 44374 |
| `maze-A` | 165 | 105 | 0.636 | 61 | -44 | 60 |
| `maze-B` | 226 | 146 | 0.646 | 137 | -9 | 80 |
| `orz` | 3614 | 2745 | 0.760 | 2884 | +139 | 869 |
| `rand-A` | 7575 | 6803 | 0.898 | 6197 | -606 | 772 |
| `room-A` | 473 | 342 | 0.723 | n/a | n/a | 131 |
| `room-B` | 631 | 484 | 0.767 | n/a | n/a | 147 |

Interpretation before the private `072576a` row arrives:

- The latest known successful row did not simply regress everything. It gained
  `bos`, `fulfill-B`, `iron`, and `orz`, but lost `rand-A`, `fulfill-A`,
  `fulfill-C`, and `maze-A/B` versus the best-total row.
- The largest known normalized regression from the best-total row is `maze-A`
  (`-44` over a `165` best, about `-26.7%`), followed by `rand-A` (`-606` over
  `7575`, about `-8.0%`), `fulfill-A` (`-838` over `12637`, about `-6.6%`),
  and `fulfill-C` (`-445` over `8493`, about `-5.2%`).
- The largest remaining absolute public gap is still `iron`, but the known
  latest row gained only `+13` tasks there while losing major non-iron score.
  Therefore, do not choose iron as the next lane unless the private `072576a`
  result shows an unexpectedly large iron drop.
- Until `072576a` private metrics are attached, the provisional next lane is
  non-iron regression recovery, with `rand-A` and `fulfill-A/C` as hard
  guardrails and `maze-A` as a small-instance canary. This matches the observed
  failure mode: broad scheduler/profile changes can improve one large class
  while silently damaging sparse or random layouts.

Official result treated as `072576a`:

| instance | S1mple history best | source UTC | `072576a` tasks | delta |
|---|---:|---|---:|---:|
| `bos` | 6764 | `2026-04-24T17:24:26.749Z` | 6626 | -138 |
| `fulfill-A` | 11474 | `2026-04-24T02:38:20.062Z` | 10568 | -906 |
| `fulfill-B` | 21804 | `2026-04-25T19:39:56.796Z` | 21804 | +0 |
| `fulfill-C` | 5855 | `2026-04-22T16:33:36.629Z` | 5769 | -86 |
| `iron` | 15344 | `2026-04-18T04:09:16.714Z` | 11619 | -3725 |
| `maze-A` | 105 | `2026-04-24T02:38:20.062Z` | 48 | -57 |
| `maze-B` | 146 | `2026-04-24T02:38:20.062Z` | 135 | -11 |
| `orz` | 3614 | `2026-04-23T16:52:36.913Z` | 2735 | -879 |
| `rand-A` | 6803 | `2026-04-24T02:38:20.062Z` | 6274 | -529 |
| `room-A` | 412 | `2026-04-26T08:51:33.160Z` | 274 | -138 |
| `room-B` | 558 | `2026-04-25T19:39:56.796Z` | 558 | +0 |

Hard gate implementation:

- Machine-readable gates live in `config/official_instance_gates.json`.
- `scripts/check_official_instance_gates.py <official-result.json> --mode restore`
  validates that a result has recovered the S1mple historical best for each
  checked instance.
- `scripts/check_official_instance_gates.py <official-result.json> --mode promote`
  requires strictly exceeding the historical best by at least one task.
- `scripts/check_submission_guardrails.sh` now runs this checker when
  `LORR_OFFICIAL_RESULT_JSON` is set. Use
  `LORR_OFFICIAL_GATE_MODE=restore` for baseline recovery checks and
  `LORR_OFFICIAL_GATE_MODE=promote` before accepting a new optimization.

Decision rule from now on:

1. Compute `072576a - best-total row` per instance.
2. Sort by normalized loss `(best-total - 072576a) / current_public_best`.
3. If `rand-A`, `fulfill-A`, or `fulfill-C` is in the top three losses, recover
   that lane before any new feature work.
4. If only `maze-A/B` regressed materially, isolate recent sparse-profile or
   official-path guard changes before touching warehouse/random scheduler
   defaults.
5. If a candidate does not pass the relevant hard gate, do not apply it as a
   default. Keep it default-off or revert it.

## Restore-First Execution 2026-04-26

The recovery order is now sorted by `072576a` hard-gate loss, not by the
latest local experiment lineage:

1. `iron`: `-3725`
2. `fulfill-A`: `-906`
3. `orz`: `-879`
4. `rand-A`: `-529`
5. `room-A`: `-101`

Applied restore:

- `iron` no longer enables the combined-track planner/scheduler by default.
  The historical best row predates the current default iron experimental path,
  and local `iron @1000` confirms the restored default has
  `hugeBoundedPlannerInvocations=0`,
  `hugeCompletionSchedulerInvocations=0`, and `numTaskFinished=210`.
- The iron experiments remain available only through explicit opt-in:
  `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=iron_harvest`,
  `LORR_IRON_HARVEST_EXPERIMENTAL_SCHEDULER_ENABLE=1`, and
  `LORR_IRON_HARVEST_EXPERIMENTAL_PLANNER_ENABLE=1`.

Do not blindly revert or extend `072576a` for the remaining lanes:

- `fulfill @1000` produced `numTaskFinished=271`, with all combined scheduler
  and huge-planner counters at `0`. The current default fulfillment path is not
  the warehouse experimental scheduler/planner path, so the `fulfill-A`
  official regression needs commit bisection or official-result feedback rather
  than another warehouse-default tweak.
- `orz @1000` produced `numTaskFinished=287`, `numEntryTimeouts=4`, and all
  combined scheduler/planner counters at `0`. The ORZ regression is likewise
  not explained by a default ORZ experimental component being enabled.
- `rand @1000` produced `numTaskFinished=740`, with the random scheduler lane
  active (`regionLimitedCandidateSchedulerInvocations=96` and
  `assignmentCongestionSchedulerInvocations=96`). That is slightly above the
  previous local `random_current_1000` sample (`733`), so no random default was
  reverted in this pass.
- `room @1000` produced `numTaskFinished=190`, matching the best active-cap
  local line. Since `room-B` is already at the S1mple historical best and
  `room-A` loss is smaller, keep the current room cap default until an official
  room-A-specific failure sample proves it is the cause.

GPU note: all restore probes in this section were run with
`CUDA_VISIBLE_DEVICES=0 LORR_BENCH_DEFAULT_VISIBLE_GPU=0`.

## Instance-Specific Routing 2026-04-26

The algorithm selection layer now supports exact map plus agent-count routing.
This is required because an instance family such as fulfillment or room can
need different defaults for different official agent counts.

Runtime identity fields:

- `map_token`: lower-case map name with non-alphanumeric characters normalized
  to `_`
- `instance_name`: `<map_token>_a<num_agents>`
- `profile_instance_name`: `<profile>_<map_token>_a<num_agents>`

Component default override precedence:

1. `LORR_<PROFILE_INSTANCE>_COMBINED_<COMPONENT>_ENABLE`
2. `LORR_<INSTANCE>_COMBINED_<COMPONENT>_ENABLE`
3. `LORR_<PROFILE>_A<num_agents>_COMBINED_<COMPONENT>_ENABLE`
4. `LORR_<PROFILE>_<SCALE>_COMBINED_<COMPONENT>_ENABLE`
5. code default for the profile

Scheduler integer tuning precedence:

1. `LORR_<PROFILE>_<OFFICIAL_INSTANCE>_<SUFFIX>`
2. `LORR_<OFFICIAL_INSTANCE>_<SUFFIX>`
3. `LORR_<PROFILE_INSTANCE>_<SUFFIX>`
4. `LORR_<INSTANCE>_<SUFFIX>`
5. `LORR_<MAP_TOKEN>_<SUFFIX>`
6. `LORR_<PROFILE>_<SCALE>_<SUFFIX>`
7. `LORR_<PROFILE>_<SUFFIX>`
8. `LORR_<SCALE>_<SUFFIX>`
9. global/default value

Example: for `room-example_150.map` with `150` agents, the exact scheduler cap
can be isolated with
`LORR_ROOM_EXAMPLE_150_MAP_A150_ACTIVE_TASK_CAP=104`, without changing room
instances at other agent counts. For component routing, the profile-qualified
form would be
`LORR_ROOM_ROOM_EXAMPLE_150_MAP_A150_COMBINED_SCHEDULER_ENABLE=0`.

2026-04-26 update: `fulfill-A/B/C` and `room-A/B` can now also be targeted by
agent-count inferred official buckets, e.g. `LORR_FULFILL_A_ACTIVE_TASK_CAP`
or `LORR_ROOM_B_ACTIVE_TASK_CAP`, before falling back to exact map/profile
keys. These bucket keys are candidate routing only; they are not promoted to
defaults unless the official hard gate improves.

2026-04-26 follow-up: official-instance routing now also covers `bos`, `orz`,
`rand-A`, and `maze-A/B`. Exact map tokens win first; otherwise Boston/city
maps route to `bos`, ORZ/game maps route to `orz`, random maps route to
`rand-A`, and maze maps use `<80` agents for `maze-A` and `>=80` for `maze-B`.
This makes per-instance candidate envs possible:

- `LORR_BOS_*` or `LORR_CITY_BOS_*`
- `LORR_ORZ_*` or exact `LORR_GAME_<map>_A<num_agents>_*`
- `LORR_RAND_A_*`
- `LORR_MAZE_A_*` / `LORR_MAZE_B_*`

These are routing handles only. They do not change the default algorithm and
must still pass the official restore/promote gates before any candidate is
made default.

The experimental planner/scheduler entry gates now use the same scoped suffixes
as numeric scheduler knobs:

- `EXPERIMENTAL_PLANNER_ENABLE`
- `EXPERIMENTAL_SCHEDULER_ENABLE`
- `EXPERIMENTAL_SCHEDULER_END_TIMESTEP`

Legacy profile keys such as `LORR_WAREHOUSE_EXPERIMENTAL_PLANNER_ENABLE` and
`LORR_ORZ_EXPERIMENTAL_SCHEDULER_ENABLE` still work through the profile or
official-instance prefix. New probes should prefer exact-instance or
official-instance keys, e.g. `LORR_FULFILL_A_EXPERIMENTAL_SCHEDULER_ENABLE=1`,
so a candidate cannot silently affect `fulfill-B/C`.

Current candidate status:

- Fulfill-A turnover candidate recheck, 2026-04-26: the previous
  `373/2202` entry was not reproducible as a promotion candidate. The only
  fully valid combined scheduler hit must include all of:
  `LORR_COMBINED_SCHEDULER_ENABLE=1`,
  `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=fulfill_a`,
  `LORR_FULFILL_A_EXPERIMENTAL_SCHEDULER_ENABLE=1`, and the turnover knobs.
  Under that valid hit, `fulfill-example_2500` reached `417` at 1000 ticks
  but only `979` at 2000 ticks, far below clean-default `2164`.
- Windowing the valid hit with
  `LORR_FULFILL_A_EXPERIMENTAL_SCHEDULER_END_TIMESTEP=1000` reached only
  `911` at 2000 ticks. The early combined-scheduler assignments therefore
  create irreversible downstream damage; switching back to the default
  scheduler after 1000 ticks does not rescue the run.
- Mis-gated rechecks are now recorded as diagnostic failures: turnover knobs
  without combined scheduler produced `2099` at 2000 ticks; adding only
  `LORR_FULFILL_A_EXPERIMENTAL_SCHEDULER_ENABLE=1` produced `2065`; adding
  `LORR_COMBINED_SCHEDULER_ENABLE=1` without the experimental allowlist
  produced `1988`. In all three cases combined scheduler counters stayed at
  zero, so they cannot be treated as valid turnover measurements.
- The Fulfill-A turnover/combined-scheduler path is demoted to
  rejected/diagnostic. Do not submit it, and do not stack further fulfill
  changes on top of it unless a new candidate first beats clean-default at both
  1000 and 2000 ticks. The next Fulfill-A direction should stay on the default
  scheduler route and alter only finer task ordering/cap heuristics.
- Fulfill-A default scheduler ordering probe, 2026-04-26:
  `default_planner/scheduler.cpp` now exposes a scoped
  `DEFAULT_SCHEDULER_ORDER_MODE` interface plus optional
  `DEFAULT_SCHEDULER_ORDER_START_TIMESTEP` and
  `DEFAULT_SCHEDULER_ORDER_END_TIMESTEP` gates. Non-maze instances reject the
  expensive best-makespan modes `1/3`; lightweight modes `2/4/5/6` remain
  available for scoped probes. Mode `1` caused `674` entry timeouts and `0`
  tasks on `fulfill-example_2500` at 1000 ticks, so it is still restricted to
  the pre-existing maze diagnostic path.
- Fulfill-A promotion update, 2026-04-26: mode `2` (`agent_id` ascending) with
  `END_TIMESTEP=1000` is now the retained Fulfill-A default. The automatic
  instance-detected run, with no manual `LORR_FULFILL_A_*` env, reached `2197`
  at 2000 ticks on `fulfill-example_2500`, beating the clean-default `2164`,
  full-window mode2 `2172`, end `500` (`2183`), and end `1500` (`2188`).
  Combined scheduler counters stayed at zero, so this is a default-scheduler
  route change rather than a combined-scheduler retry.
- Fulfill-A order-window follow-up, 2026-04-26: narrower neighbors did not
  improve the retained line. `END_TIMESTEP=800` reached only `2144 @2000`,
  `END_TIMESTEP=1200` reached `2157 @2000`, and delaying the stable order with
  `START_TIMESTEP=200,END_TIMESTEP=1000` collapsed to `301 @1000`. This
  confirms the useful shape is not a movable window: Fulfill-A needs stable
  `agent_id` ordering from startup, but keeping it past roughly 1000 ticks
  starts damaging the long-run task-pool shape.
- Rejected Fulfill-A ordering variants: mode `4` reached only `398` at 1000
  ticks, mode `5` reached `458`, mode `6` reached `521` at 1000 but collapsed
  to `1713` at 2000, and mode `6` with `END_TIMESTEP=1000` reached only
  `1651` at 2000. The conclusion is that reverse or location-based ordering
  can front-load completions but damages the later task-pool shape.
- Fulfill-A task tie-break probe, 2026-04-26:
  `DEFAULT_SCHEDULER_TASK_TIE_MODE` is available as a scoped diagnostic
  interface for default-scheduler task ties. Mode `1` prefers closer pickup
  when makespan ties and reached only `474 @1000`; mode `2` prefers farther
  pickup and reached `455 @1000`. Both are below the retained mode2 line
  (`475 @1000` / `2197 @2000`), so the interface remains default-off.
- Fulfill-A order mode 2 guardrails: C proxy current no-candidate was `627`
  at 1000 ticks and A-scoped mode2 was `639`, so no C-side negative proxy
  signal was observed. B proxy current no-candidate was `11` at 500 ticks and
  A-scoped mode2 was `9`; this synthetic B proxy is very low-confidence, so the
  result is a warning to require the official `fulfill-B >= 21804` hard gate,
  not a reason to promote or reject by itself.
- After hardening the Fulfill-A default, automatic B/C guardrails stayed local:
  Fulfill-B 5000 proxy reached `14` at 500 ticks and Fulfill-C 1200 proxy
  reached `637` at 1000 ticks with no manual A env. This confirms the default
  is scoped to inferred/forced `fulfill_a`, while official B/C remain hard
  gates before submission confidence.
- ORZ `66cbc78` was rechecked and is a docs-only commit. Treat that hash as an
  official-result timestamp marker, not as an algorithm restore point. The next
  ORZ action is to recover the exact submitted package/environment for the
  `orz=3614` row or continue exact `LORR_GAME_ORZ900D_MAP_A1800_*` probes.

P0 guardrail recheck, 2026-04-26:

| case | mode | ticks | tasks | key counters | decision |
|---|---|---:|---:|---|---|
| `iron` | standard, GPU0 | 1000 | 209 | huge planner/scheduler `0/0` | default experiments remain off; do not restore iron by broad default enablement |
| `rand` | standard, GPU0 | 1000 | 741 | region/assignment scheduler `97/97` | current random scheduler path remains the protected default |
| `orz` | standard, GPU0 | 1000 | 310 | combined scheduler/planner counters `0` | ORZ regression is not explained by a default experimental component being enabled |
| `room` | standard, GPU0 | 1000 | 169 | combined experimental counters `0` | single noisy short run; do not use as a promotion/revert signal |
| `room` | clean-default, GPU0 | 1000 | 185 | only `LORR_ENTRY_TIMING_STDOUT=1` | matches the retained clean-default Room-A local line |

The P0 result keeps the queue unchanged: recover iron/orz from exact submitted
state or instance-scoped opt-in candidates, keep random protected, and only
promote Room-A changes after clean-default repeats plus Room-B guardrail pass.

Optimization rule from here:

- Recover or promote one exact instance key at a time.
- Keep existing best-preserving lanes at their current defaults.
- Only lift an exact-instance change to profile-scale or profile-wide default
  after it passes the hard gate on every checked instance in that wider group.

## 2026-04-26 web/doc refresh and next queue

Sources refreshed:

- League leaderboard API:
  `https://www.leagueofrobotrunners.org/api/leader_board?track=Combined&comp_id=69ddc7598fc62aa3a2f634ad`
- Official Benchmark Archive:
  `https://github.com/MAPF-Competition/Benchmark-Archive/tree/main/2024%20Competition`
- Official Start-Kit:
  `https://github.com/MAPF-Competition/Start-Kit`
- LORR Expo 2025 writeups, especially congestion-aware task assignment and
  EPIBT / graph guidance / LNS based optimization ideas.

The live leaderboard API now returns parseable JSON. The current local refresh
is `local/official_leaderboard_main_20260426_live.json`. For S1mple it contains
12 historical Combined submissions:

| instance | S1mple best | latest submission | gap to restore | official virtual-best | latest / virtual-best |
|---|---:|---:|---:|---:|---:|
| `iron` | 15344 | 15340 | 4 | 55930 | 0.274 |
| `fulfill-A` | 11474 | 11059 | 415 | 12637 | 0.875 |
| `orz` | 3614 | 2992 | 622 | 3614 | 0.828 |
| `rand-A` | 6803 | 6366 | 437 | 7575 | 0.840 |
| `bos` | 6764 | 6494 | 270 | 7913 | 0.821 |
| `room-A` | 412 | 412 | 0 | 473 | 0.871 |
| `fulfill-C` | 5855 | 5124 | 731 | 8493 | 0.603 |
| `maze-A` | 105 | 65 | 40 | 165 | 0.394 |
| `maze-B` | 146 | 109 | 37 | 226 | 0.482 |
| `fulfill-B` | 21804 | 20525 | 1279 | 28848 | 0.711 |
| `room-B` | 558 | 535 | 23 | 631 | 0.848 |

Trend interpretation:

- Submission 09 was the best balanced recovery point for `fulfill-A`,
  `maze-A/B`, and `rand-A`, but it did not preserve `fulfill-B` and `room-B`.
- Submission 11 restored `fulfill-B` and `room-B`, but regressed `iron`,
  `orz`, `rand-A`, `room-A`, `maze-A`, and `fulfill-A`. This confirms that the
  current optimization cannot continue from the latest global default as one
  shared algorithm.
- `iron` has the largest absolute restore gap and the worst virtual-best ratio,
  but local public proxies have not reproduced the hidden gap. Treat it as an
  exact package/hidden-signal recovery problem before adding new mechanics.
- `maze-A` has the worst latest/virtual-best ratio among nonzero instances.
  Because the absolute score is tiny, any topology change must be tested with
  repeated short deterministic proxies before it is allowed to affect `maze-B`.
- `fulfill-B` and `room-B` are protected baselines. New A/C or room-A work must
  be exact-instance scoped and cannot reduce these two restored instances.

Next optimization queue:

1. Restore-oriented diff analysis:
   compare the implementation and submission env around S1mple submissions 04,
   06, 07, 09, and 11. The goal is to turn historical per-instance winners into
   scoped default lanes, not to replay the latest commit globally.
2. Fulfill-A scoped promotion candidate:
   keep the turnover candidate as the first official probe because it improved
   the `fulfill-example_2500` proxy at 1000/2000 ticks and did not trip the
   short B/C sentinels. It can only become default for `fulfill-A`, never for
   all warehouse.
3. Maze-A/B topology work:
   add diagnostics for dead-end, corridor, and junction pressure. Candidate
   controls should be `LORR_MAZE_A_*` / `LORR_MAZE_B_*` first, then exact
   `map_token + agent_count` if the A/B split is still too coarse.
4. Rand-A conflict-cluster scheduler:
   preserve the current random scheduler default and add a rand-A-only
   conflict-cluster repair or task-ordering probe. Do not reuse warehouse or
   room assignment knobs on random maps without a rand-A hard gate. The
   2026-04-26 scoped external-planner rerun fixed the `rand-A` route and proved
   the facade can be invoked per instance, but the h4 facade candidate completed
   only `6/200` tasks on `random-example_400`; keep it as a diagnostic interface,
   not as a default or promotion candidate.
5. Room-A small-scale repair:
   build `room-A` candidates on `150`-agent proxy behavior and protect
   `room-B` with a `250`-agent guardrail. Previous active-cap and subset-repair
   variants are rejected until they beat the clean-default 185 local line and
   pass official restore.
6. ORZ exact recovery:
   stop using `66cbc78` as an algorithm anchor because it is docs-only. Recover
   the exact package/env for the `orz=3614` official row or continue exact
   `LORR_GAME_ORZ900D_MAP_A1800_*` flowcap probes with `wrapper840` as the
   best local long-window reference. 2026-04-26 follow-up added an opt-in
   staged cap (`840` base with `830` before timestep `1000`), but
   `orz_staged830_840_end1000_1000_20260426` only reached `295 @1000`
   (`planner mean 0.924s`, max `0.987s`). This is below both the clean default
   `310 @1000` and the earlier fixed `830ms` short-window `312 @1000`, so the
   staged cap is rejected for default submission and should only be used as a
   diagnostic interface.
7. Bos and Fulfill-C cleanup:
   only after the P0 restore queue, test bos-scoped city traffic guidance and
   fulfill-C medium-density warehouse knobs. Both are smaller restore gaps than
   iron / fulfill-A / orz / rand-A / room-A.

Validation protocol:

- All local GPU runs use GPU0 only:
  `CUDA_VISIBLE_DEVICES=0 LORR_BENCH_DEFAULT_VISIBLE_GPU=0`.
- Each candidate gets a restore check against
  `config/official_instance_gates.json`; promotion requires strictly exceeding
  the S1mple historical best for that exact instance.
- A candidate that improves a proxy but fails the official hard gate remains an
  opt-in env path and must not be committed into the default submission route.

### Rand-A and Bos scoped interface probes 2026-04-26

Rand-A scheduler probes after the scoped route fix:

| 候选 | 公开代理 | 任务数 | 对照 | 结论 |
|---|---:|---:|---:|---|
| `rand_default_200` | 200 | 87 | - | 短窗对照 |
| `LORR_RAND_A_REFINED_TASK_TOP_K=4` | 200 | 94 | 87 | 短窗提升 |
| `LORR_RAND_A_REFINED_TASK_TOP_K=4` | 1000 | 733 | 746 | 长窗低于对照，拒绝默认化 |
| `LORR_RAND_A_SCHEDULER_REGION_LIMITED_CANDIDATE_MAX_TASKS=192` | 200 | 94 | 87 | 短窗提升 |
| `LORR_RAND_A_SCHEDULER_REGION_LIMITED_CANDIDATE_MAX_TASKS=192` | 1000 | 735 | 746 | 长窗低于对照，拒绝默认化 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` | 200 | 92 | 87 | 短窗正信号 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` | 1000 | 748 | 746 | 窄幅领先，继续验证 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` | 2000 | 1496 | 1495 | 窄幅领先，保留 opt-in；未过官网 hard gate 前不默认化 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` recheck | 200 | 88 | 87 | 短窗收益不稳定 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` after diagnostic timestep fix | 200 | 87 | 87 | 再次追平，确认不稳定 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` + `TASK_POPULARITY_MAX_PENALTY=64` | 200 | 87 | 87 | cap 太低，丢失分散收益 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=2` | 200 | 87 | 87 | 过强 penalty 回落，拒绝 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=2` + `TASK_POPULARITY_NEAR_TIE_DELTA=4` | 200 | 90 | 87 | 低于 weight=1，拒绝 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` + `TASK_POPULARITY_FALLBACK_ENABLE=0` | 200 | 92 | 87 | refined-only 短窗恢复正信号 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` + `TASK_POPULARITY_FALLBACK_ENABLE=0` | 1000 | 738 | 746 | 长窗明显回落，拒绝默认化 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` + `TASK_POPULARITY_START_TIMESTEP=500` | 1000 | 743 | 746 | late-only 仍低于对照，拒绝 |
| `LORR_RAND_A_TASK_POPULARITY_PENALTY_WEIGHT=1` + `TASK_POPULARITY_END_TIMESTEP=1000` | 2000 | 1493 | 1495/1496 | early-only 低于默认和全程 weight=1，拒绝 |
| `LORR_RAND_A_TASK_AGE_CREDIT_DIVISOR=50` + `TASK_AGE_CREDIT_MAX=16` | 1000 | 748 | 746 | 救长期未分配任务，追平此前最好短窗 |
| `LORR_RAND_A_TASK_AGE_CREDIT_DIVISOR=50` + `TASK_AGE_CREDIT_MAX=16` | 2000 | 1509 | 1495/1496 | 当前 Rand-A 最强本地 opt-in；未过官网 hard gate 前不默认化 |
| `LORR_RAND_A_TASK_AGE_CREDIT_DIVISOR=25` + `TASK_AGE_CREDIT_MAX=32` | 1000 | 740 | 746 | 年龄信用过强，拒绝 |
| `LORR_RAND_A_TASK_AGE_CREDIT_DIVISOR=75` + `TASK_AGE_CREDIT_MAX=16` | 1000 | 736 | 746 | 年龄信用过弱，拒绝 |
| `LORR_RAND_A_TASK_AGE_CREDIT_DIVISOR=50` + `TASK_AGE_CREDIT_MAX=32` | 1000 | 734 | 746 | cap 过高，拒绝 |
| `LORR_RAND_A_TASK_AGE_CREDIT_DIVISOR=40` + `TASK_AGE_CREDIT_MAX=16` | 1000 | 744 | 746 | 信用偏强，低于 `50/16` |
| `LORR_RAND_A_TASK_AGE_CREDIT_DIVISOR=50` + `TASK_AGE_CREDIT_MAX=16` | 5000 | 3613 | 3613 clean-default | 长窗追平，不是默认化证据 |
| `TASK_POPULARITY_PENALTY_WEIGHT=1` + `TASK_AGE_CREDIT_DIVISOR=50` + `TASK_AGE_CREDIT_MAX=16` | 1000 | 743 | 746/748 | popularity 与 age credit 叠加互相干扰，拒绝 |
| `TASK_AGE_CREDIT_DIVISOR=50` + `TASK_AGE_CREDIT_MAX=16` + `TASK_AGE_CREDIT_END_TIMESTEP=2000` | 5000 | 3618 | 3613 clean-default/full-age | early-only 长窗首次出现正信号，保留 opt-in |
| auto rand-A default promoted to `50/16/end2000` | 1000 | 739 | 746 clean-default / 748 explicit | 自动提交路径未复现，按硬门槛撤回默认化 |
| auto rand-A after reverting age-credit default | 1000 | 747 | 746 clean-default | 默认路径恢复到保护线附近；日志无 age-credit 触发 |

结论：Rand-A 的 `top_k` 和 region candidate 截断类参数呈现明显短窗假阳性，
不能再按 200 tick 结果推广。task-popularity penalty 的早期 1000/2000 正信号
只有 1-2 个任务，后续 recheck、refined-only、late-only 和 early-only 均暴露出
长窗不稳定；它只能作为下一次官方或更长代理测试的显式接口，未过官网 hard gate
前不进入默认提交路径。2026-04-26 后续修正：scheduler benchmark 诊断统一打印
`system_timestep/curr_timestep` 的 observed timestep，避免把时间门控误读为
全程 `0`。
2026-04-26 追加：task-age credit 的 `divisor=50,max=16` 达到 `1509 @2000`，
优于当前 2000 tick 对照；全程 `5000` tick 只追平 clean-default `3613`，
加 `end=2000` 后到 `3618 @5000`，但 auto rand-A 默认化回测只有 `739 @1000`，
低于 clean-default `746`；撤回默认化后 auto rand-A 回到 `747 @1000` 且日志无
age-credit 触发。相邻参数 `25/32`、`40/16`、`50/32` 与 `75/16` 均回落。
结论是它可保留为 Rand-A scoped 显式诊断/官网验证接口，但不能按本地长窗证据
默认化。

Bos/city flow-budget cap 接口修复：

- `src/combined_track_planner_default_pipeline_entry.cpp` 现在可以在显式开关
  打开时把 city flow-budget cap 传入 `DefaultPlanner::plan`。
- 默认开关仍为关闭；该改动只提供 scoped 实验接口，不改变提交默认路径。
- scoped key 支持 `LORR_BOS_CITY_PLANNER_FLOW_BUDGET_CAP_ENABLE/MS`、
  `LORR_CITY_*` 和 exact map/agent bucket 前缀。

| 候选 | 公开代理 | 任务数 | 对照 | 结论 |
|---|---:|---:|---:|---|
| `bos_city_flowcap720_1000` | 1000 | 422 | 423 | 低于对照，拒绝默认化 |
| `bos_city_flowcap840_1000` | 1000 | 423 | 423 | 仅追平，保留为 opt-in 接口 |

### Room scoped bottleneck fix 2026-04-26

Current bottleneck found while the official test is running:

- Historical Room probes show repeated short-window signals around portal
  popularity, post-selection repair, pressure release, and portal yield.
- The same probes usually collapse by 2000/5000 ticks, and `room-B` is already
  restored on the latest submission.
- A code-level reason to avoid another broad Room retry is that several
  Room portal / release knobs still used only `LORR_ROOM_*` fallback keys.
  That made them too coarse for the new official-instance routing: a Room-A
  probe could not be made the default candidate without risking Room-B.

Implementation update:

- `src/combined_track_scheduler.cpp` now routes Room portal / release controls
  through `scene_scoped_env_int_or_default` before the legacy global fallback.
- Default no-env behavior is unchanged.
- Room release priority now also has scoped `START_TIMESTEP` and
  `END_TIMESTEP` controls so short-window portal release experiments can be
  bounded without changing the default all-episode behavior.
- New probes should use exact instance keys first, for example:
  - `LORR_ROOM_A_PORTAL_TASK_ADJUSTMENT`
  - `LORR_ROOM_A_PORTAL_POPULARITY_PENALTY_WEIGHT`
  - `LORR_ROOM_A_PORTAL_REPAIR_MAX_DELTA`
  - `LORR_ROOM_A_RELEASE_PRIORITY_CREDIT`
  - `LORR_ROOM_B_*` guardrail overrides only when deliberately validating
    Room-B protection.

Search-guided direction:

- External LoRR/MAPF references keep pointing to congestion-aware task
  assignment, guidance/traffic rules, EPIBT, and LNS as stronger levers than
  scalar caps.
- For Room-A, reuse the existing doorway/portal machinery but only as an
  instance-scoped candidate. Do not promote another all-Room portal penalty.
- First candidate family after this patch: saturated-release rules that keep
  cap `105` unchanged, use `LORR_ROOM_A_RELEASE_PRIORITY_*`, and only fire
  when remaining assignment budget is near zero. This tests the same startup
  bottleneck without changing Room-B or all Room candidate ordering.

Validation queue:

1. Compile and targeted CTest after the scoped-env patch.
2. Run a forced `room-A` proxy only on GPU0 if there is enough wall time:
   `LORR_COMBINED_OFFICIAL_INSTANCE=room-A` plus `LORR_ROOM_A_*` candidate
   envs on the Room public/proxy input.
3. Repeat clean default and a `room-B`/250-agent guard before any promotion.
4. If official test results arrive first, reorder by the official hard-gate
   failures and keep this Room-A work as an opt-in candidate unless it restores
   `room-A >= 413` without reducing the current Room-B gate. The 2026-04-27
   refresh below raises that B-side gate from `558` to `573`.

Room-A release-priority probes on GPU0:

| 候选 | 公开代理 | 任务数 | 对照/门槛 | 结论 |
|---|---:|---:|---:|---|
| `credit=24,budget=2,radius=2,portal_limit=1` | 1000 | 193 | 185 | 短窗提升 |
| `credit=32,budget=2,radius=2,portal_limit=1` | 1000 | 201 | 185 | 当前最好短窗 |
| `credit=48,budget=2,radius=2,portal_limit=1` | 1000 | 197 | 201 | 过强 credit 回落 |
| `credit=32,budget=2,radius=2,portal_limit=1` | 2000 | 293 | ~335 | 全程启用长窗失败 |
| `credit=32,budget=2,radius=2,portal_limit=1,end=1000` | 2000 | 337 | ~335 | 窄幅通过本地 2000 对照，保留官方验证候选 |
| `credit=32,budget=2,radius=2,portal_limit=1,end=800` | 2000 | 324 | 337 | 退出太早，拒绝 |
| `credit=32,budget=2,radius=2,portal_limit=1,end=1200` | 2000 | 300 | 337 | 退出太晚，后半程污染，拒绝 |
| `credit=32,budget=2,radius=2,portal_limit=1,start=200,end=1000` | 2000 | 326 | 337 | 启动期也需要释放优先级，延迟启动会损失早期流量 |
| `credit=32,budget=2,radius=2,portal_limit=0,end=1000` | 2000 | 323 | 337 | 空 portal 条件过窄，拒绝 |
| `credit=32,budget=1,radius=2,portal_limit=1,end=1000` | 2000 | 331 | 337 | 预算门槛过窄，拒绝 |
| `credit=32,budget=3,radius=2,portal_limit=1,end=1000` | 2000 | 317 | 337 | 预算门槛过宽，释放规则扰乱后程 |
| `credit=28,budget=2,radius=2,portal_limit=1,end=1000` | 2000 | 304 | 337 | credit 过弱，不能形成有效释放优先级 |
| `credit=32,budget=2,radius=1,portal_limit=1,end=1000` | 2000 | 330 | 337 | 半径过窄，拒绝 |
| `credit=32,budget=2,radius=3,portal_limit=1,end=1000` | 2000 | 307 | 337 | 半径过宽，拒绝 |
| `release end=1000` + `windowed primary subset BF4` | 2000 | 133 | 337 | 两个修复不互补，组合严重退化 |
| `room-B` forced with only `LORR_ROOM_A_*` candidate env | 1000 | 237 | 230/232 | B 侧哨兵通过 |
| `credit=32,budget=2,radius=2,portal_limit=1,end=1000` forced Room-A rerun | 5000 | 436 | 390 | 长窗强于 clean-default/proxy，保留为官方验证候选 |
| `credit=32,budget=2,radius=2,portal_limit=1,end=1000` auto routing with only `ROOM_A_*` env | 1000 | 189 | 185/201 | 未复现 forced 201，公开代理可能按 agent file 归到 Room-B 桶 |
| `credit=32,budget=2,radius=2,portal_limit=1,end=1000` forced Room-A rerun | 1000 | 188 | 185/201 | 当前 dirty code 不再复现早期 201，短窗结论降级为不可依赖 |
| `credit=32,budget=2,radius=2,portal_limit=2,end=1000` forced Room-A | 1000 | 190 | 188/337 | 短窗略升但不足以推广，进入 2000 复核 |
| `credit=32,budget=2,radius=2,portal_limit=2,end=1000` forced Room-A | 2000 | 291 | 337 | 放宽 active portal limit 后长窗严重回落，拒绝 |
| `credit=32,budget=2,radius=2,portal_limit=1,near_tie_delta=8,end=1000` forced Room-A | 1000 | 177 | 188 | near-tie gate 过窄，切断有效释放边，拒绝 |

Current Room-A opt-in candidate:

```bash
LORR_COMBINED_OFFICIAL_INSTANCE=room-A
LORR_ROOM_A_RELEASE_PRIORITY_CREDIT=32
LORR_ROOM_A_RELEASE_PRIORITY_MAX_BUDGET=2
LORR_ROOM_A_RELEASE_PRIORITY_RADIUS=2
LORR_ROOM_A_RELEASE_PRIORITY_ACTIVE_PORTAL_LIMIT=1
LORR_ROOM_A_RELEASE_PRIORITY_END_TIMESTEP=1000
```

Decision update: this is stronger than the previous Room-A scalar-cap and
portal-popularity probes. The 5000-tick rerun reaches `436` versus the retained
clean-default/proxy `390`, so it remains the only useful Room-A opt-in signal.
However, the current 1000-tick reruns only reach `188/189` and do not reproduce
the earlier `201`, which means the short-window evidence is no longer reliable.
The local sweep still brackets the useful window:
`end=800` exits too early, `end=1200` exits too late, `portal_limit=0` is too
narrow, `budget=1` is too conservative, `radius=1` is too narrow, and
`radius=3` is too broad. Keep the `end=1000,budget=2,radius=2,portal_limit=1`
candidate out of the default path until official hard gates confirm both
`room-A >= 413` and the current `room-B >= 574` promote gate. Follow-up sweeps
on 2026-04-26 confirm the
same narrow optimum: `start=200` drops to `326`, `budget=3` drops to `317`, and
`credit=28` drops to `304`. The useful rule is therefore not a broad portal
preference; it is a startup-to-1000 saturated-budget release priority with
credit `32`, radius `2`, and at most one active task already near that portal.
Because public `room-example_150.json` may load a 250-agent file, forced
`LORR_COMBINED_OFFICIAL_INSTANCE=room-A` is required for local A-proxy
validation; auto routing alone is not a sufficient Room-A proof. A 100-tick
diagnostic rerun with `LORR_BENCHMARK_DIAG=1` confirmed that forced Room-A does
hit the release-priority scheduler path: timesteps `50/60/70` printed
`[LORR_ROOM_RELEASE_PRIORITY_SCHEDULER]` with `assignment_budget=1` and
`credited_edges=8`. Future Room-A sweeps should inspect this line before using
task count as evidence. The next local sweep rejected two natural broaden/narrow
neighbors: `portal_limit=2` rises only to `190 @1000` and then drops to
`291 @2000`, while `near_tie_delta=8` falls to `177 @1000` with many skipped
release edges. Keep `near_tie_delta` as a default-off diagnostic interface, not
as a Room-A candidate.

### Official Main test bottleneck update 2026-04-26

Source: League of Robot Runners Main leaderboard API and
`/api/all_submissions?comp_id=69ddc7598fc62aa3a2f634ad`. Latest S1mple
successful submission is `2026-04-26T08:51:33.160Z`, score `7.548307350873337`.
It improves `room-A` to a new S1mple best but still fails restore on most
instances.

| Instance | Latest tasks | S1mple history best | Delta vs history | Public virtual best | Delta vs public |
|---|---:|---:|---:|---:|---:|
| `fulfill-B` | 20525 | 21804 | -1279 | 28848 | -8323 |
| `fulfill-C` | 5124 | 5855 | -731 | 8493 | -3369 |
| `orz` | 2992 | 3614 | -622 | 3614 | -622 |
| `rand-A` | 6366 | 6803 | -437 | 7575 | -1209 |
| `fulfill-A` | 11059 | 11474 | -415 | 12637 | -1578 |
| `bos` | 6494 | 6764 | -270 | 7913 | -1419 |
| `maze-A` | 65 | 105 | -40 | 165 | -100 |
| `maze-B` | 109 | 146 | -37 | 226 | -117 |
| `room-B` | 535 | 558 | -23 | 631 | -96 |
| `iron` | 15340 | 15344 | -4 | 55930 | -40590 |
| `room-A` | 412 | 412 | +0 | 473 | -61 |

Bottleneck read:

- The largest immediate restore failures are scheduler/assignment side:
  `fulfill-B`, `fulfill-C`, `orz`, `rand-A`, and `fulfill-A`.
- `room-A` improved, but the same submission regressed `room-B`; Room-A
  release-priority remains opt-in until a candidate passes both A and B gates.
- `iron` is nearly restored versus S1mple history, but the public virtual best
  gap is enormous. Treat it as a separate long-term algorithm gap, not a reason
  to keep perturbing the current default.
- `maze-A/B` still need topology-aware routing. Scalar default lanes remain
  banned because previous maze-wide changes failed to protect both labels.

Updated optimization route:

1. `fulfill-B/C` restore first. Use per-label warehouse routes and replay the
   strongest known restore candidates independently; do not let A-mode
   scheduler ordering apply to B/C.
2. `orz` restore second. Compare the current ORZ runtime knobs against the
   `3614` official submission package; default changes must be ORZ-scoped.
3. `rand-A` restore third. Keep task-age credit as explicit
   `50/16/end2000` validation only; do not default it after the auto-route
   `739 @1000` failure.
4. `maze-A/B` topology route. Build topology signals before any new default;
   every candidate must report A and B together.
5. `room-A/B` guardrail. At that snapshot the hard gate was
   `room-A >= 412`, `room-B >= 558`; the 2026-04-27 refresh below raises the
   B-side gate to `573`. Release-priority can only promote if it improves A
   without reducing B.
6. `iron` protection. Add a repeated official-style gate around `15344` before
   attempting new iron planner aggression.

### Official Main test update 2026-04-27

Source: League of Robot Runners Main leaderboard API, refreshed to
`local/official_leaderboard_main_20260427_live.json` on 2026-04-27. The latest
S1mple successful Combined submission is `2026-04-26T16:06:54.312Z`, score
`7.440562216414921`.

This latest run improves `bos` and `room-B` to new S1mple history bests, but
regresses `room-A`, `rand-A`, `fulfill-A`, and still leaves the warehouse /
ORZ / maze restore gaps open.

| Instance | Latest tasks | Updated S1mple history best | Delta vs history | Public virtual best | Delta vs public |
|---|---:|---:|---:|---:|---:|
| `fulfill-B` | 20803 | 21804 | -1001 | 28848 | -8045 |
| `rand-A` | 6136 | 6803 | -667 | 7575 | -1439 |
| `fulfill-A` | 10874 | 11474 | -600 | 12637 | -1763 |
| `orz` | 3033 | 3614 | -581 | 3614 | -581 |
| `fulfill-C` | 5421 | 5855 | -434 | 8493 | -3072 |
| `room-A` | 262 | 412 | -150 | 473 | -211 |
| `maze-A` | 72 | 105 | -33 | 165 | -93 |
| `maze-B` | 131 | 146 | -15 | 226 | -95 |
| `iron` | 15337 | 15344 | -7 | 55930 | -40593 |
| `bos` | 6872 | 6872 | +0 | 8389 | -1517 |
| `room-B` | 573 | 573 | +0 | 631 | -58 |

Gate updates:

- `bos` restore gate increases from `6764` to `6872`; promote now requires
  `6873`.
- `room-B` restore gate increases from `558` to `573`; promote now requires
  `574`.
- `room-A` is no longer restored by the latest submission (`262` vs history
  `412`), so Room-A release-priority remains default-off and must protect the
  new Room-B gate.

Updated priority queue:

1. Restore `fulfill-B/C/A` with per-label warehouse routing. Latest B and C
   recovered relative to the 2026-04-26 08:51 row, but still fail history best.
2. Restore `rand-A`; the latest `6136` is worse than the previous `6366`, so
   task-age credit remains explicit-only.
3. Restore `orz`; latest `3033` is better than `2992`, but still far below the
   `3614` history/virtual-best line.
4. Restore `room-A` without losing `room-B >= 573`; this is now a stricter
   coupled gate than before.
5. Keep `bos` and `room-B` protected. They are now restored to S1mple history,
   so no broad default change should risk them.
6. Continue Maze-A/B topology diagnostics and iron protection; both remain
   below history but are not helped by the recent scalar branches.

### Fulfill-B restore candidate rejected 2026-04-26

Candidate evaluated: promote the existing large-warehouse experimental planner
only for true huge `fulfill-B` inferred instances. The candidate was scoped to
`scene_official_instance_name(env) == "fulfill_b"` plus
`huge_instance_safe_wait_mode(env)`, and remained reversible with
`LORR_FULFILL_B_EXPERIMENTAL_PLANNER_ENABLE=0`.

Why this is the first P0 change:

- Older local `fulfill_b_5000`/huge warehouse proxy showed a restore signal
  around `22147-22161 @5000` when the experimental planner was enabled.
- The 2026-04-26 official latest is `20525`, below the S1mple history best
  `21804`, so B is currently the largest immediate restore failure.
- New 4x4 huge proxy validation contradicted the older signal: default-off
  completed more tasks than the scoped experimental planner.

Validation result:

| case | ticks | tasks | key diagnostics | decision |
| --- | ---: | ---: | --- | --- |
| `fulfill_b_2x2_auto_huge_guard_500_20260426` | 500 | 11 | `official=fulfill_b`, `component_planner=0`, `hugeBoundedPlannerInvocations=0` | guard passed, no small-map widening |
| `fulfill_b_huge4x4_auto_huge_scoped_500_20260426` | 500 | 129 | `hugeBoundedPlannerInvocations=2`, `hugeBoundedPlannerWindowDefaultFallbacks=48` | failed against off baseline |
| `fulfill_b_huge4x4_exp_off_500_20260426` | 500 | 174 | `LORR_FULFILL_B_EXPERIMENTAL_PLANNER_ENABLE=0`, `hugeBoundedPlannerInvocations=0` | retained baseline |

Decision: do not apply the Fulfill-B experimental planner default. Keep the
large-warehouse experimental planner default-off and continue Fulfill-B work on
scheduler/task-ordering and bounded-planner quality gates instead of route
promotion.

Validation required before submit:

1. Build and targeted CTest.
2. Next Fulfill-B candidate must beat the `174 @500` 4x4 huge off baseline and
   the official hard gate `fulfill-B >= 21804`.
3. `fulfill_c_1200_20260426` proxy: auto route should stay on default planner
   unless an explicit `LORR_FULFILL_C_EXPERIMENTAL_PLANNER_ENABLE=1` is set.
4. Official hard gate must then recheck
   `fulfill-A >= 11474`, `fulfill-C >= 5855`.

### Fulfill-C startup stable scheduler route 2026-04-27

Candidate evaluated: reuse the default scheduler startup stable agent-order
route that was retained for `fulfill-A`, but scope it to inferred
`fulfill-C` only. This keeps combined scheduler/planner disabled and only
changes the default scheduler free-agent traversal to stable `agent_id` order
until timestep `1000`.

Validation result:

| case | ticks | tasks | key diagnostics | decision |
| --- | ---: | ---: | --- | --- |
| `fulfill_c_sched_order_mode2_end1000_1000_20260427` | 1000 | 715 | `LORR_FULFILL_C_DEFAULT_SCHEDULER_ORDER_MODE=2`, combined counters `0`, one entry timeout | promote to C-only default route pending auto-route and B guard |
| `fulfill_c_auto_sched_order_mode2_default_1000_20260427` | 1000 | 697 | no C env, auto inferred `fulfill_c`, combined counters `0`, one entry timeout | auto-route positive vs current C proxy baselines |
| `fulfill_c_default_order_mode2_end1000_2000_20260427` | 2000 | 2300 | forced `fulfill-C`, current default `mode=2,end=1000`, combined counters `0`, one entry timeout | retained C-only default; above clean/default `2164 @2000` |
| `fulfill_c_order_mode2_end500_2000_20260427` | 2000 | 2285 | forced `fulfill-C`, stable ordering only to timestep 500 | positive but below end1000; reject shorter window |
| `fulfill_c_order_mode2_end1500_2000_20260427` | 2000 | 2219 | forced `fulfill-C`, stable ordering to timestep 1500 | over-extended stable order hurts later turnover; reject |
| `fulfill_c_order_mode4_end1000_1000_20260427` | 1000 | 437 | forced `fulfill-C`, reverse `agent_id` order | reject; far below C mode2 line |
| `fulfill_b_huge4x4_sched_order_mode2_end1000_500_20260427` | 500 | 169 | `LORR_FULFILL_B_DEFAULT_SCHEDULER_ORDER_MODE=2`, combined counters `0` | reject for B; below `174 @500` off baseline |
| `fulfill_b_huge4x4_sched_order_mode5_end1000_500_20260427` | 500 | 25 | `LORR_FULFILL_B_DEFAULT_SCHEDULER_ORDER_MODE=5`, combined counters `0` | reject |
| `fulfill_b_huge4x4_sched_order_mode6_end1000_500_20260427` | 500 | 30 | `LORR_FULFILL_B_DEFAULT_SCHEDULER_ORDER_MODE=6`, combined counters `0` | reject |
| `fulfill_b_huge4x4_after_c_default_guard_500_20260427` | 500 | 150 | no env, after C default route | low/noisy guard; do not promote B scheduler-order |
| `fulfill_b_huge4x4_after_c_default_exp_off_500_20260427` | 500 | 174 | `LORR_FULFILL_B_EXPERIMENTAL_PLANNER_ENABLE=0`, combined counters `0` | retained B guard baseline restored |

Decision: apply the startup stable-order default to `fulfill_c` as well as
`fulfill_a`. This is not a warehouse-wide change: `fulfill-B` remains excluded
because its 4x4 huge proxy rejected the same scheduler-order family.

2026-04-27 long-window follow-up: `mode=2,end=1000` is still the best retained
Fulfill-C line on the public proxy. Shortening the window to `500` loses
`15` tasks at 2000 ticks, while extending it to `1500` loses `81` tasks. This
matches the Fulfill-A pattern: stable startup order is useful, but continuing
it too far pollutes later turnover. Reverse `agent_id` order (`mode=4`) is a
hard rejection for C after only `437 @1000`.

Follow-up validation before submit:

1. Official hard gate must confirm `fulfill-C >= 5855`; local proxy improved
   from the current `627-683` range to `697-715 @1000` and `2300 @2000`, but
   the official instance is still the only promotion gate.
2. Keep `fulfill-B` excluded from startup stable scheduler ordering. The
   explicit-off guard restored `174 @500`, while direct B order modes failed;
   future B candidates must beat that baseline instead of reusing the C route.

### ORZ flowcap current-code rejection 2026-04-27

Candidate evaluated: recheck the existing ORZ/Game flowcap wrapper on the
current codebase before promoting any ORZ default. All runs used GPU0 on
`example_problems/game.domain/orz-example_1800.json` for 1000 ticks.

Validation result:

| case | ticks | tasks | key diagnostics | decision |
| --- | ---: | ---: | --- | --- |
| `orz_clean_current_1000_20260427` | 1000 | 304 | no ORZ env, combined scheduler/planner counters `0` | current clean baseline |
| `orz_flowcap840_current_1000_20260427` | 1000 | 293 | `LORR_ORZ_FLOWCAP_PLANNER_ENABLE=1`, `LORR_ORZ_FLOW_BUDGET_CAP_MS=840` | reject; below clean |
| `orz_flowcap830_current_1000_20260427` | 1000 | 293 | `LORR_ORZ_FLOWCAP_PLANNER_ENABLE=1`, `LORR_ORZ_FLOW_BUDGET_CAP_MS=830` | reject; below clean |

Decision: do not promote ORZ flowcap into the default submission path on the
current code. The older `830/840ms` positive records are not reproducible in
the current local short-window guard; keep the exact-map ORZ flowcap keys as
diagnostic/official-replay interfaces only. The next ORZ work should compare
the full official package for the `orz=3614` row or move to a different
ORZ-scoped mechanism instead of retesting scalar flow-budget caps.

### Room-B task-age credit window probe 2026-04-27

Candidate evaluated: add the same start/end timestep controls to Room
task-age credit that already exist for Rand-A. The interface is default-off;
without explicit `TASK_AGE_CREDIT_DIVISOR` the default path is unchanged.

New scoped env keys:

- `LORR_ROOM_B_TASK_AGE_CREDIT_START_TIMESTEP`
- `LORR_ROOM_B_TASK_AGE_CREDIT_END_TIMESTEP`
- exact map/agent bucket variants through the shared
  `TASK_AGE_CREDIT_START_TIMESTEP` and `TASK_AGE_CREDIT_END_TIMESTEP` suffixes

Validation used forced `room-B` on the 250-agent room proxy, GPU0:

| case | ticks | tasks | key diagnostics | decision |
| --- | ---: | ---: | --- | --- |
| `room_b_forced_clean_1000_20260427` | 1000 | 239 | forced `LORR_COMBINED_OFFICIAL_INSTANCE=room-B` | current B proxy baseline |
| `room_b_release_c32_b2_r2_l1_end1000_1000_20260427` | 1000 | 226 | B-scoped release-priority candidate | reject; below clean |
| `room_b_task_age_d100_m8_1000_20260427` | 1000 | 244 | `TASK_AGE_CREDIT_DIVISOR=100`, `MAX=8` | short-window positive signal |
| `room_b_forced_clean_2000_20260427` | 2000 | 397 | same forced clean baseline | 2000-tick gate |
| `room_b_task_age_d100_m8_2000_20260427` | 2000 | 389 | age credit active for full episode | reject; long-window regression |
| `room_b_task_age_d100_m8_end1000_2000_20260427` | 2000 | 395 | age credit disabled after timestep 1000 | reject; still below clean |

Decision: do not default Room-B task-age credit. The new time-window interface
is useful for controlled sweeps, but the tested Room-B recovery signal is a
short-window false positive. Future Room-B work should move away from release
priority and coarse task-age credit, and should require `>=397 @2000` on this
proxy before any official hard-gate candidate is prepared.

### Maze-A scoped default-scheduler route probe 2026-04-27

Candidate evaluated: extend the default scheduler's scoped env routing beyond
warehouse so `DEFAULT_SCHEDULER_ORDER_*` and
`DEFAULT_SCHEDULER_TASK_TIE_MODE` can target official instances such as
`maze-A/B`, `room-A/B`, `rand-A`, `bos`, and `orz`. This is a routing/interface
change only; all new non-warehouse instance knobs are default-off.

Why this was tested:

- `maze-A/B` still have large official restore gaps.
- Prior maze work showed one-off 1000-tick gains can reverse at 2000/5000
  ticks, so every maze scheduler candidate needs a same-code long-window
  gate before promotion.
- The existing default scheduler already has a stable `agent_id` order mode
  used for `fulfill-A/C`; this probe checks whether the same lightweight
  mechanism can help maze-A without enabling combined scheduler/planner.

Validation used public `maze-example_40` as a `maze-A` proxy, GPU0:

| case | ticks | tasks | key diagnostics | decision |
| --- | ---: | ---: | --- | --- |
| `maze_a_default_current_1000_20260427` | 1000 | 95 | current default, no scheduler/planner experimental counters | baseline |
| `maze_a_order_mode2_end1000_1000_20260427` | 1000 | 99 | `LORR_MAZE_A_DEFAULT_SCHEDULER_ORDER_MODE=2`, `END_TIMESTEP=1000` | short-window positive |
| `maze_a_default_current_2000_20260427` | 2000 | 181 | current default, same code/env family | 2000-tick gate |
| `maze_a_order_mode2_end1000_2000_20260427` | 2000 | 158 | stable `agent_id` order through timestep 1000 | reject; long-window regression |
| `maze_a_order_mode2_end500_2000_20260427` | 2000 | 181 | stable `agent_id` order through timestep 500 | reject for no gain; only ties baseline |

Decision: keep the broader default-scheduler scoped env interface, but do not
default any Maze-A order-mode candidate. The 1000-tick `+4` signal is another
maze short-window false positive. Future maze work should move away from
scalar free-agent ordering and toward topology-aware corridor/dead-end task
selection with repeated 2000/5000 tick gates.

### Maze-A topology task-credit probe 2026-04-27

Candidate evaluated: add a default-off topology-aware task score adjustment
inside the default scheduler. The score keeps the original makespan estimate
but can subtract scoped credits for pickup/dropoff endpoints that sit in
dead ends or corridors. This targets maze task assignment without enabling
combined scheduler/planner lanes.

New scoped env keys:

- `DEFAULT_SCHEDULER_PICKUP_DEAD_END_CREDIT`
- `DEFAULT_SCHEDULER_DROPOFF_DEAD_END_CREDIT`
- `DEFAULT_SCHEDULER_PICKUP_CORRIDOR_CREDIT`
- `DEFAULT_SCHEDULER_DROPOFF_CORRIDOR_CREDIT`
- `DEFAULT_SCHEDULER_PICKUP_DEAD_END_MAX_AGENT_DISTANCE`
- `DEFAULT_SCHEDULER_PICKUP_DEAD_END_NEARBY_AGENT_RADIUS`
- `DEFAULT_SCHEDULER_PICKUP_DEAD_END_MAX_NEARBY_AGENTS`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_PENALTY`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_MAX_DEPTH`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_RADIUS`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_MIN_AGENTS`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_FAR_AGENT_MIN_DISTANCE`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_NEAR_AGENT_CREDIT`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_NEAR_AGENT_MAX_DISTANCE`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_DIAGNOSTICS_ENABLE`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_SAME_COMPONENT_CREDIT`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_CROSS_MOUTH_PENALTY`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_COMPONENT_MAX_DEPTH`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MIN_AGENTS`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MAX_DEPTH`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MOUTH_RADIUS`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MIN_MOUTH_AGENTS`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_FAR_AGENT_MIN_DISTANCE`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MAX_RAW_COST_DELTA`
- `DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_ALTERNATIVE_MODE`
- `DEFAULT_SCHEDULER_TASK_ASSIGNMENT_DIAGNOSTICS_ENABLE`
- `DEFAULT_SCHEDULER_TASK_ASSIGNMENT_DIAGNOSTICS_INTERVAL`
- `DEFAULT_SCHEDULER_TASK_TOPOLOGY_MAX_RAW_COST_DELTA`
- `DEFAULT_SCHEDULER_TASK_TOPOLOGY_CREDIT_START_TIMESTEP`
- `DEFAULT_SCHEDULER_TASK_TOPOLOGY_CREDIT_END_TIMESTEP`

Validation used public `maze-example_40` as a `maze-A` proxy, GPU0:

| case | ticks | tasks | key diagnostics | decision |
| --- | ---: | ---: | --- | --- |
| `maze_a_default_current_1000_20260427` | 1000 | 95 | current default, no topology credit | baseline |
| `maze_a_drop_dead4_1000_20260427` | 1000 | 95 | `DROPOFF_DEAD_END_CREDIT=4` | reject; no gain |
| `maze_a_drop_dead8_1000_20260427` | 1000 | 93 | `DROPOFF_DEAD_END_CREDIT=8` | reject; worse |
| `maze_a_pick_dead4_1000_20260427` | 1000 | 99 | `PICKUP_DEAD_END_CREDIT=4` | short-window positive |
| `maze_a_pick_dead8_1000_20260427` | 1000 | 93 | `PICKUP_DEAD_END_CREDIT=8` | reject; over-bias |
| `maze_a_default_current_2000_20260427` | 2000 | 181 | current default | 2000-tick baseline |
| `maze_a_pick_dead4_2000_20260427` | 2000 | 193 | pickup dead-end credit active for full run | positive at 2000 |
| `maze_a_default_current_5000_20260427` | 5000 | 356 | same-code current default | 5000-tick gate |
| `maze_a_pick_dead4_5000_20260427` | 5000 | 354 | pickup dead-end credit active for full run | reject; below clean by 2 |
| `maze_a_pick_dead4_end2000_5000_20260427` | 5000 | 247 | pickup dead-end credit disabled after timestep 2000 | hard reject; windowing destabilizes later turnover |
| `maze_a_pick_dead4_maxd10_1000_20260427` | 1000 | 84 | pickup credit only if agent-pickup distance <= 10 | reject; near-only gate is too narrow |
| `maze_a_pick_dead4_maxd30_1000_20260427` | 1000 | 95 | pickup credit only if agent-pickup distance <= 30 | reject; no gain vs clean |
| `maze_a_pick_dead4_near_r2_m0_1000_20260427` | 1000 | 95 | pickup credit only if no agent within radius 2 | reject; no gain vs clean |
| `maze_a_pick_dead4_near_r4_m1_1000_20260427` | 1000 | 96 | pickup credit only if <=1 agent within radius 4 | weak short-window signal |
| `maze_a_pick_dead4_near_r4_m1_2000_20260427` | 2000 | 191 | same endpoint congestion gate | positive vs clean 181, below ungated 193 |
| `maze_a_pick_dead4_near_r4_m1_5000_20260427` | 5000 | 295 | same endpoint congestion gate | hard reject; far below clean 356 |
| `maze_a_pick_dead20_stdout_diag_v3_500_20260427` | 500 | 51 | `PICKUP_DEAD_END_CREDIT=20`, diagnostics saw one junction->dead-end change with raw delta 12 | short-window positive only |
| `maze_a_pick_dead20_1000_20260427` | 1000 | 97 | `PICKUP_DEAD_END_CREDIT=20` without diagnostics | ties current default range |
| `maze_a_pick_dead20_2000_20260427` | 2000 | 174 | same credit at 2000 ticks | reject; below clean 181 |
| `maze_a_pick_dead20_maxdelta4_stdout_diag_500_20260427` | 500 | 48 | `PICKUP_DEAD_END_CREDIT=20,MAX_RAW_COST_DELTA=4`, diagnostics saw one corridor->dead-end change with raw delta 3 | no gain vs clean |
| `maze_a_pick_dead20_maxdelta4_1000_20260427` | 1000 | 99 | same raw-delta gate without diagnostics | short-window positive |
| `maze_a_pick_dead20_maxdelta4_2000_20260427` | 2000 | 155 | same raw-delta gate at 2000 ticks | hard reject; worse than ungated credit |

Decision: keep the topology task-credit interface as a default-off diagnostic
path, but do not default any Maze-A topology credit. The pickup dead-end
signal is real at 1000/2000 ticks, yet it fails the same-code 5000-tick gate.
The time-window variant is worse than leaving the credit on, so the next Maze
attempt should not continue scalar endpoint credits. Move to safer topology
features that preserve long-horizon task turnover, such as per-agent
dead-end-entry avoidance, congestion-aware endpoint reservation, or a
candidate-level gate that only applies when the agent is already near the
dead-end branch.

2026-04-27 follow-up: a simple agent-pickup distance gate did not preserve the
short-window signal. `MAX_AGENT_DISTANCE=10` collapses to `84 @1000`, while
`MAX_AGENT_DISTANCE=30` only ties clean `95 @1000`. Do not promote this gate
alone. If revisited, combine it with endpoint congestion or branch-entry
occupancy rather than distance alone.

2026-04-27 endpoint-congestion follow-up: endpoint congestion gating also
failed the long-window gate. `radius=4,max_nearby=1` reached `96 @1000` and
`191 @2000`, but collapsed to `295 @5000` versus clean `356`. This rejects
local endpoint population as a default promotion signal. The remaining maze
direction should shift from task-score bias to movement-level dead-end
handling or branch occupancy measured along the actual corridor path.

2026-04-27 raw-delta follow-up: assignment diagnostics showed that a strong
dead-end pickup credit can create a high-cost junction->dead-end replacement
with raw delta 12. A default-off `TASK_TOPOLOGY_MAX_RAW_COST_DELTA` gate was
added to allow topology credit only when the adjusted task is close to the raw
makespan winner. This did not solve the long-window issue:
`PICKUP_DEAD_END_CREDIT=20,MAX_RAW_COST_DELTA=4` reached `99 @1000` but only
`155 @2000`. The gate preserves a short-window artifact while making task
turnover worse later, so Maze-A should stop tuning scheduler scalar credits.
Keep the interface for diagnostics only; the next candidate should avoid
changing the task set and instead regulate branch entry / waiting at execution
time.

2026-04-27 branch-pressure follow-up: added branch-mouth detection for pickup
tasks by walking/BFS through degree<=2 cells toward the nearest degree>=3
junction, plus default-off pressure controls. The first single-direction mouth
detector rejected both penalty settings: `PENALTY=4,MAX_DEPTH=12,RADIUS=3,
MIN_AGENTS=2` reached only `94 @1000`, and `PENALTY=2` reached `92 @1000`
versus clean `96`. The follow-up BFS mouth detector and agent-gated near-entry
credit also rejected: `NEAR_AGENT_CREDIT=2,NEAR_AGENT_MAX_DISTANCE=4,
MAX_DEPTH=12,RADIUS=3,MIN_AGENTS=2` reached `90 @1000`. This indicates that
task-score branch pressure is still too broad: even when restricted to agents
near the branch mouth, changing task choice disrupts default turnover more than
it clears entrances. Keep the branch-pressure interface and diagnostics
default-off; do not promote any branch task-score candidate. Next maze work
should use the diagnostics to measure coverage, then move below task assignment
toward local entrance reservation / execution rules that preserve the selected
task set.

2026-04-27 branch-local task-shaping follow-up: added default-off controls to
distinguish agents already inside the same degree<=2 branch component from
agents outside the branch mouth. The intent was to let in-branch agents clear
local branch pickup tasks while avoiding broad entry pressure. Results still
rejected the direction: `maze_a_branch_local_task_shape_c4_p4_d16_1000_20260427`
with `SAME_COMPONENT_CREDIT=4,CROSS_MOUTH_PENALTY=4,COMPONENT_MAX_DEPTH=16`
reached only `92 @1000`, and removing the cross-mouth penalty
(`maze_a_branch_local_task_shape_c4_only_d16_1000_20260427`) reached only
`95 @1000`. Both are below the latest default no-env repeat `97 @1000`. Keep
the branch-local task-shaping interface default-off for diagnostics; do not
continue scalar task-score shaping without assignment-change observability.

2026-04-27 assignment-change diagnostics follow-up: refactored the default
scheduler task scan so a default-off diagnostic path can compare the raw
makespan winner against the topology-adjusted winner. New key:
`DEFAULT_SCHEDULER_TASK_ASSIGNMENT_DIAGNOSTICS_ENABLE`. The no-env protection
run after this refactor is `maze_a_default_after_assignment_diag_refactor_1000_20260427`
with `96 @1000`, matching the clean `96/97` range. Rechecking the branch-local
candidate after the refactor still rejected it:
`maze_a_branch_local_task_shape_c4_only_d16_after_diag_refactor_1000_20260427`
was `93 @1000`. Enabling diagnostics without `LORR_PROFILE_OUTPUT` reached
`97 @1000`, matching default, while enabling `LORR_PROFILE_OUTPUT` produced an
outlier `103 @1000` but no profile file was written by the benchmark helper.
Treat the profile run as timing perturbation, not an algorithm signal. Next
step: if assignment diagnostics are needed, use a lower-overhead stdout or
benchmark-integrated counter path before using the data to design new gates.

2026-04-27 low-overhead assignment diagnostics follow-up: replaced reliance on
`LORR_PROFILE_OUTPUT` with explicit stdout aggregate lines gated by
`DEFAULT_SCHEDULER_TASK_ASSIGNMENT_DIAGNOSTICS_ENABLE` and sampled by
`DEFAULT_SCHEDULER_TASK_ASSIGNMENT_DIAGNOSTICS_INTERVAL`. The line prefix is
`[LORR_DEFAULT_SCHEDULER_TASK_ASSIGNMENT_DIAGNOSTICS]` and reports scheduler
call count, mean free agents/tasks, selection count, changed count, raw-cost
delta, and pickup-degree buckets for changed assignments. Validation:
`maze_a_branch_local_task_shape_global_stdout_diag_v3_100_20260427` produced
visible heartbeat lines. The scoped 500-tick diagnostic
`maze_a_branch_local_task_shape_c4_only_d16_stdout_diag_v3_500_20260427`
finished `49 @500`; across the printed buckets it saw `45 + 28 = 73`
selections and `0` changed assignments. This means
`SAME_COMPONENT_CREDIT=4,COMPONENT_MAX_DEPTH=16` is mostly a no-op in actual
task selection on the public Maze-A proxy. Do not spend more sweeps on this
scalar credit; a useful next candidate must either raise the credit high enough
to create controlled assignment changes in diagnostics, or use a different
signal that changes a small, explainable set of assignments.

2026-04-27 high-credit branch-local follow-up: raised the branch-local
same-component credit to `20` and added `MAX_RAW_COST_DELTA=4` so only close
raw-cost alternatives can be selected. This produced a real short-window signal:
`maze_a_branch_local_task_shape_c20_d16_maxdelta4_1000_20260427` reached
`100 @1000`. The long-window gate failed hard:
`maze_a_branch_local_task_shape_c20_d16_maxdelta4_2000_20260427` reached only
`161 @2000` versus clean `181`. Disabling the credit after timestep `1000`
improved the 2000-tick result to `171`, but still failed the gate. This closes
branch-local scalar task shaping: even when the credit is strong enough to
change assignments and raw-cost gated, the early task reshuffle damages later
turnover. Future Maze-A scheduler work should require assignment diagnostics
before benchmarking and should prefer stateful branch occupancy/reservation
signals over static pickup-component credits.

2026-04-27 branch occupancy gate follow-up: added a default-off stateful gate
`DEFAULT_SCHEDULER_PICKUP_BRANCH_SAME_COMPONENT_MAX_AGENTS`. When set, the
same-component pickup credit is allowed only if the degree<=2 branch component
around the pickup currently contains at most that many agents. This preserves
the selected task set unless the branch is lightly occupied. The first tests
closed this path as an optimization candidate: with
`SAME_COMPONENT_CREDIT=20,COMPONENT_MAX_DEPTH=16,MAX_RAW_COST_DELTA=4`,
`MAX_AGENTS=1` reached `96 @1000`, and `MAX_AGENTS=2` also reached
`96 @1000`. The gate removes the harmful long-window reshuffle, but it also
removes the short-window benefit. Keep the interface default-off for
diagnostics only. The next Maze-A scheduler idea should not be another scalar
credit gate; it needs a direct branch occupancy/reservation action with a
measured admission outcome.

2026-04-27 branch outsider defer follow-up: added a default-off hard admission
gate for task assignment:
`DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MIN_AGENTS` and
`DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MAX_DEPTH`. Instead of changing
task scores, this gate temporarily skips a branch pickup for an agent outside
that degree<=2 branch component when the component already contains at least
`MIN_AGENTS` agents. Results rejected the idea as a promotion path:
`maze_a_branch_outsider_defer_m2_d16_1000_20260427` tied the clean range with
`96 @1000`, but `maze_a_branch_outsider_defer_m2_d16_2000_20260427` fell to
`169 @2000` versus clean `181`. A more conservative
`MIN_AGENTS=3,MAX_DEPTH=16` only reached `92 @1000`. This closes task-layer
branch pickup defer for now: hard-skipping outside agents is safer than scalar
reshuffling at 1000 ticks, but still harms 2000-tick turnover. Keep the
interface default-off for diagnostics only. The next Maze-A branch should use
observed corridor direction / release state rather than pickup-component
population alone.

2026-04-27 frontier-gated branch outsider defer follow-up: narrowed the same
default-off hard defer with branch-mouth pressure and far-agent checks:
`DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MOUTH_RADIUS`,
`DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MIN_MOUTH_AGENTS`, and
`DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_FAR_AGENT_MIN_DISTANCE`.
The tested gate required branch component agents `>=2`, mouth radius `2` with
mouth-near agents `>=2`, and outsider distance to mouth `>=3`. It reached
`101 @1000`, but only `164 @2000`; disabling the gate after timestep `1000`
improved the 2000 result to `178`, still below clean `181`. This means the
frontier signal is real enough to create a short-window task deferral benefit,
but the early task selection perturbation still harms mid-window turnover.
Keep these controls default-off for diagnostics only. Do not promote task-layer
hard defer without a stronger assignment-outcome guard than branch population
plus mouth pressure.
Follow-up added `DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MAX_RAW_COST_DELTA`
as an outcome guard: when the raw-best task is deferred, the defer is cancelled
if the selected alternative task is more than the configured raw makespan delta
worse. This protected against some over-deferral but also removed the useful
signal: `MAX_RAW_COST_DELTA=4` fell to `96 @1000`, and `MAX_RAW_COST_DELTA=8`
fell further to `93 @1000`. Keep the guard available for diagnostics, but stop
this task-layer defer family unless a future diagnostic shows a specific
assignment-change subset with positive 1000/2000/5000 gates.
Follow-up added
`DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_ALTERNATIVE_MODE` to reject a
defer if the selected replacement task would enter a different branch mouth.
Mode `1` allows junction/outside pickups and same-mouth branch pickups. The
frontier gate plus this replacement filter reached only `96 @1000`
(`maze_a_branch_outsider_defer_frontier_alt_same_mouth_1000_20260427`), tying
the clean lower range and losing the earlier short-window signal. Do not
continue the hard-defer task layer without a new diagnostic that identifies a
profitable assignment-change subset.

### Maze-A movement-level corridor/dead-end probe 2026-04-27

Candidate evaluated: add default-off movement-level knobs for the default
planner/PIBT path, scoped to Maze-A proxy instances only. This deliberately
does not change the task scheduler default and does not promote the failed
endpoint-credit direction.

New default-off env keys:

- `LORR_MAZE_A_DEFAULT_PLANNER_DEAD_END_PRIORITY_BONUS`
- `LORR_MAZE_A_DEFAULT_PLANNER_CORRIDOR_PRIORITY_BONUS`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKED_CORRIDOR_PRIORITY_BONUS`
- `LORR_MAZE_A_DEFAULT_PLANNER_PRIORITY_BONUS_START_TIMESTEP`
- `LORR_MAZE_A_DEFAULT_PLANNER_PRIORITY_BONUS_END_TIMESTEP`
- `LORR_MAZE_A_DEFAULT_PLANNER_REPLAN_AFTER_TURN`
- `LORR_MAZE_A_DEFAULT_PLANNER_NUM_STEPS`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_ENABLE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_MAX_DEPTH`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_MIN_OCCUPIED`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_MAX_EMPTY`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_MAX_AGENTS_PER_STEP`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_START_TIMESTEP`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_END_TIMESTEP`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_DIAGNOSTICS_ENABLE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_DIAGNOSTICS_INTERVAL`
- `LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_ENABLE`
- `LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_CURRENT_MIN_DEGREE`
- `LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_CURRENT_MAX_DEGREE`
- `LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_TARGET_MIN_DEGREE`
- `LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_TARGET_MAX_DEGREE`
- `LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_MIN_CHAIN_DEPTH`
- `LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_MAX_CHAIN_DEPTH`
- `LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_REQUIRE_BLOCKER_WANTS_REQUESTER_CELL`
- `LORR_MAZE_A_DEFAULT_PLANNER_MOVE_CHECK_WAIT_DIAGNOSTICS_ENABLE`
- `LORR_MAZE_A_DEFAULT_PLANNER_MOVE_CHECK_WAIT_DIAGNOSTICS_INTERVAL`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RELEASE_ENABLE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RELEASE_MAX_REPAIRS_PER_STEP`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_ENABLE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_MAX_REPAIRS_PER_STEP`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_BLOCKER_WANTS_REQUESTER_MODE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_CURRENT_MIN_DEGREE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_CURRENT_MAX_DEGREE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_TARGET_MIN_DEGREE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_TARGET_MAX_DEGREE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_START_TIMESTEP`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_END_TIMESTEP`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_REQUIRE_TWO_STEP_SHADOW`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_TWO_STEP_SHADOW_MODE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_ENABLE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_MAX_PER_STEP`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_BLOCKER_WANTS_REQUESTER_MODE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_CURRENT_MIN_DEGREE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_CURRENT_MAX_DEGREE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_TARGET_MIN_DEGREE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_TARGET_MAX_DEGREE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_START_TIMESTEP`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_END_TIMESTEP`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_REQUIRE_SAME_TURN_ACTION`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_MIN_CHAIN_DEPTH`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_MAX_CHAIN_DEPTH`
- `LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_REQUIRE_RELEASE_SHADOW`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_EXIT_PRIORITY_BONUS`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_EXIT_PRIORITY_MAX_DEPTH`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_EXIT_PRIORITY_MIN_AGENTS`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_BONUS`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_MAX_DEPTH`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_REQUIRE_REQUESTER_FW`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_REQUIRE_REQUESTER_IMPROVES`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_REQUIRE_EXIT`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_DIAGNOSTICS_ENABLE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_DIAGNOSTICS_INTERVAL`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_PRIORITY_BONUS`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_TTL_STEPS`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_MAX_COUNT`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_MIN_CHAIN_DEPTH`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_MAX_CHAIN_DEPTH`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_REQUIRE_BLOCKER_TURN`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_REQUIRE_NO_HEADON`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_REQUIRE_BLOCKER_EXIT`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_REQUIRE_REQUESTER_IMPROVES`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_REQUESTER_COOLDOWN_PRIORITY_PENALTY`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_REQUESTER_COOLDOWN_TTL_STEPS`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_MOUTH_HISTORY_ENABLE`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_MOUTH_HISTORY_TTL_STEPS`
- `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_MOUTH_HISTORY_MAX_DEPTH`
- `LORR_MAZE_A_PIBT_CORRIDOR_WAIT_PENALTY`
- `LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_CREDIT`
- `LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_MAX_REGRET`
- `LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_START_TIMESTEP`
- `LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_END_TIMESTEP`
- `LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_MAX_RECURSION_DEPTH`
- `LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_REQUIRE_CURRENT_FREE`
- `LORR_MAZE_A_PIBT_REQUESTER_BLOCKED_EMPTY_YIELD_CREDIT`
- `LORR_MAZE_A_PIBT_REQUESTER_BLOCKED_EMPTY_YIELD_MAX_REGRET`
- `LORR_MAZE_A_PIBT_REQUESTER_BLOCKED_EMPTY_YIELD_START_TIMESTEP`
- `LORR_MAZE_A_PIBT_REQUESTER_BLOCKED_EMPTY_YIELD_END_TIMESTEP`
- `LORR_MAZE_A_PIBT_INHERITED_FORWARD_EMPTY_YIELD_CREDIT`
- `LORR_MAZE_A_PIBT_INHERITED_FORWARD_EMPTY_YIELD_START_TIMESTEP`
- `LORR_MAZE_A_PIBT_INHERITED_FORWARD_EMPTY_YIELD_END_TIMESTEP`
- `LORR_MAZE_A_PIBT_INHERITED_FORWARD_EMPTY_YIELD_MAX_RECURSION_DEPTH`
- `LORR_MAZE_A_PIBT_INHERITED_FORWARD_EMPTY_YIELD_REQUIRE_DOWNSTREAM_EMPTY_BRANCH`
- `LORR_MAZE_A_PIBT_BLOCKER_DIAGNOSTICS_ENABLE`
- `LORR_MAZE_A_PIBT_BLOCKER_DIAGNOSTICS_INTERVAL`
- `LORR_MAZE_A_PIBT_BLOCKER_DIAGNOSTICS_START_TIMESTEP`
- `LORR_MAZE_A_PIBT_BLOCKER_DIAGNOSTICS_END_TIMESTEP`
- `LORR_MAZE_A_PIBT_BRANCH_ENTRY_BLOCKER_RELEASE_CREDIT`
- `LORR_MAZE_A_PIBT_BRANCH_ENTRY_BLOCKER_RELEASE_START_TIMESTEP`
- `LORR_MAZE_A_PIBT_BRANCH_ENTRY_BLOCKER_RELEASE_END_TIMESTEP`
- `LORR_MAZE_A_PIBT_BRANCH_ENTRY_BLOCKER_RELEASE_MAX_RECURSION_DEPTH`
- `LORR_MAZE_A_PIBT_BRANCH_ENTRY_BLOCKER_RELEASE_REQUIRE_FORWARD_ALIGNED`
- `LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_PENALTY`
- `LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_MAX_DEPTH`
- `LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_MIN_OCCUPIED`
- `LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_REQUIRE_ENTRY_OCCUPIED`
- `LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_MAX_EMPTY`
- `LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_REQUIRE_OPPOSING_EXIT`
- `LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_MIN_EXITING_AGENTS`
- `LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_START_TIMESTEP`
- `LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_END_TIMESTEP`

Validation used public `maze-example_40` as a `maze-A` proxy, GPU0:

| case | ticks | tasks | key diagnostics | decision |
| --- | ---: | ---: | --- | --- |
| `maze_a_default_off_1000_20260427` | 1000 | 96 | new movement knobs all default-off | baseline |
| `maze_a_dead_end_bonus20_1000_20260427` | 1000 | 94 | extra dead-end priority on top of existing `+10` | reject; over-prioritizes dead-end agents |
| `maze_a_dead_end_bonus_neg5_1000_20260427` | 1000 | 95 | reduces existing effective dead-end priority to `+5` | reject; below clean |
| `maze_a_blocked_corridor_bonus20_1000_20260427` | 1000 | 96 | only boosts degree<=2 agents whose best next guide-path cell is occupied | reject; ties clean |
| `maze_a_pibt_wait_penalty1_1000_20260427` | 1000 | 95 | adds small wait heuristic penalty in corridor/dead-end PIBT successor ordering | reject; below clean |
| `maze_a_replan_after_turn_1000_20260427` | 1000 | 36 | releases cross-step target reservation after CR/CCR and replans next step | hard reject; target pre-reservation is necessary for stability |
| `maze_a_num_steps5_1000_20260427` | 1000 | 95 | caps default planner internal rollout horizon to 5 | reject; below clean |
| `maze_a_num_steps15_1000_20260427` | 1000 | 99 | extends default planner internal rollout horizon to 15 | short-window positive |
| `maze_a_num_steps15_2000_20260427` | 2000 | 159 | same `NUM_STEPS=15` candidate | reject; long-window regression vs clean 181 |
| `maze_a_branch_entry_wait_d8_m2_empty2_cap1_1000_20260427` | 1000 | 98 | post-plan branch-entry wait pacing, at most one agent per step | weak short-window signal |
| `maze_a_branch_entry_wait_d8_m2_empty2_cap1_2000_20260427` | 2000 | 136 | same wait pacing | hard reject; direct waiting breaks turnover |
| `maze_a_branch_entry_wait_consistent_d8_m2_empty2_cap1_1000_20260427` | 1000 | 91 | same wait pacing after synchronizing `decided` and `next_states` when a wait is applied | hard reject; corrected internal state loses short-window signal |
| `maze_a_branch_entry_wait_diag_only_500_20260427` | 500 | 50 | diagnostics-only branch-entry wait counters, no pacing | observation-only; stdout diagnostics work |
| `maze_a_sync_movecheck_waits_1000_20260427` | 1000 | 98 | syncs internal `decided`/`next_states` when original `moveCheck` demotes a forward move to wait | weak short-window signal |
| `maze_a_sync_movecheck_waits_2000_20260427` | 2000 | 163 | same moveCheck wait synchronization | reject; below clean 181 |
| `maze_a_sync_movecheck_waits_curmax2_1000_20260427` | 1000 | 95 | sync only when demoted agent is currently in degree<=2 cell | reject; no short-window gain |
| `maze_a_sync_movecheck_waits_curmin3_1000_20260427` | 1000 | 102 | sync only when demoted agent is currently at degree>=3 junction, parallel run | unstable; required solo repeat |
| `maze_a_sync_movecheck_waits_curmin3_repeat_1000_20260427` | 1000 | 96 | solo repeat of current degree>=3 sync | reject; parallel 102 was noise |
| `maze_a_sync_movecheck_waits_tgtmax2_1000_20260427` | 1000 | 92 | sync only when demoted target cell is degree<=2 | reject; worse than clean |
| `maze_a_sync_movecheck_waits_tgtmin3_1000_20260427` | 1000 | 97 | sync only when demoted target cell is degree>=3 | reject; too weak |
| `maze_a_movecheck_wait_diag_500_20260427` | 500 | 49 | diagnostics-only demoted wait counters, interval 25 | observation-only; stdout diagnostics work |
| `maze_a_movecheck_wait_diag_followup_500_20260427` | 500 | 42 | diagnostics-only with previous-target follow-up occupancy counters | observation-only; heavier stdout/counter path |
| `maze_a_movecheck_wait_diag_blocker_500_20260427` | 500 | 45 | diagnostics-only blocker action and empty-neighbor counters | observation-only; blocker is mostly turning |
| `maze_a_movecheck_direction_diag_500_20260427` | 500 | 46 | diagnostics-only with blocker direction/release-state counters | observation-only; blocker-wants-requester is common, and many blockers still have another guide-improving neighbor |
| `maze_a_sync_movecheck_waits_blocker_wants_req_1000_20260427` | 1000 | 89 | sync demoted waits only when the blocker guide heuristic improves toward the requester's current cell | hard reject; narrower blocker-wants-requester sync worsens the short window |
| `maze_a_blocker_turn_release_cap1_1000_20260427` | 1000 | 97 | post-moveCheck repair: when requester FW is demoted to W, convert a turning blocker to FW only if it has an empty guide-improving forward neighbor; cap 1 repair per step | reject; ties high clean/default but does not beat gate |
| `maze_a_blocker_turn_release_cap2_1000_20260427` | 1000 | 97 | same blocker-turn release with cap 2 | reject; still no improvement |
| `maze_a_blocker_turn_release_cap10_1000_20260427` | 1000 | 94 | same repair with cap 10 | hard reject; over-release disrupts queue turnover |
| `maze_a_blocker_turn_pair_release_cap1_1000_20260427` | 1000 | 96 | stricter post-moveCheck pair repair: move turning blocker forward and restore requester FW in the same step | reject; immediate accepted-FW gain still does not improve throughput |
| `maze_a_pair_release_no_headon_cap1_1000_20260427` | 1000 | 101 | pair release with blocker-wants-requester mode `-1`, excluding blockers that improve toward the requester's current cell | short-window positive |
| `maze_a_pair_release_no_headon_cap1_2000_20260427` | 2000 | 169 | same no-head-on pair release | reject; broad non-head-on pair release still damages mid-window turnover |
| `maze_a_pair_release_no_headon_branch_entry_cap1_1000_20260427` | 1000 | 98 | no-head-on pair release only when requester current degree>=3 and target degree<=2 | weak short-window positive |
| `maze_a_pair_release_no_headon_branch_entry_cap1_2000_20260427` | 2000 | 184 | same branch-entry filtered pair release | positive vs clean 181 |
| `maze_a_pair_release_no_headon_branch_entry_cap1_5000_20260427` | 5000 | 336 | same branch-entry filtered pair release | reject; below clean 356 long-window gate |
| `maze_a_pair_release_no_headon_branch_entry_cap1_end2000_5000_20260427` | 5000 | 269 | same branch-entry filtered pair release disabled after timestep 2000 | hard reject; stopping after 2000 leaves worse long-run queue state |
| `maze_a_pair_release_no_headon_branch_entry_cap1_start1000_end2000_2000_20260427` | 2000 | 187 | same branch-entry filtered pair release enabled only on `[1000,2000)` | positive vs clean 181 |
| `maze_a_pair_release_no_headon_branch_entry_cap1_start1000_end2000_5000_20260427` | 5000 | 293 | same middle-window pulse | reject; middle-window pair rewrite still damages long-run turnover |
| `maze_a_pair_release_no_headon_branch_entry_shadow2_cap1_1000_20260427` | 1000 | 94 | branch-entry no-head-on pair release with strict two-step shadow requiring blocker exit and requester follow/exit | reject; strict proof removes useful short-window releases |
| `maze_a_pair_release_no_headon_branch_entry_shadow_blocker_cap1_1000_20260427` | 1000 | 99 | branch-entry no-head-on pair release requiring only blocker to have a guide-improving next-step exit | short-window positive |
| `maze_a_pair_release_no_headon_branch_entry_shadow_blocker_cap1_2000_20260427` | 2000 | 166 | same blocker-only shadow gate | reject; blocker-only proof still damages mid-window turnover |
| `maze_a_pibt_branch_entry_blocker_release_c1_1000_20260427` | 1000 | 97 | pre-moveCheck PIBT recursive blocker successor credit for branch-entry no-head-on release, forward-aligned only | reject; only ties high clean/default and does not beat the short gate |
| `maze_a_pibt_branch_entry_blocker_release_c1_2000_20260427` | 2000 | 150 | same pre-moveCheck blocker-release credit | hard reject; below clean 181, so no 5000 expansion |
| `maze_a_blocker_turn_reservation_same_turn_cap1_1000_20260427` | 1000 | 88 | post-moveCheck reservation-only blocker retarget: keep current turn action, reserve a guide-improving empty branch exit target for next internal step | hard reject; broad reservation retarget breaks optimistic rollout |
| `maze_a_blocker_turn_reservation_same_turn_chain2_cap1_1000_20260427` | 1000 | 101 | same reservation-only retarget, limited to branch-entry no-head-on demoted waits with chain depth >= 2 | short-window positive |
| `maze_a_blocker_turn_reservation_same_turn_chain2_cap1_2000_20260427` | 2000 | 172 | same chain depth >= 2 reservation-only retarget | reject; below clean 181, no 5000 expansion |
| `maze_a_blocker_turn_reservation_same_turn_chain2only_cap1_1000_20260427` | 1000 | 96 | same reservation-only retarget, exact chain depth 2 | reject; exact chain-2 removes the short-window signal |
| `maze_a_blocker_turn_reservation_chain2_shadow_release_1000_20260427` | 1000 | 96 | same chain>=2 reservation-only retarget, plus shadow proof that the blocker reservation has a guide-improving exit | reject; release proof removes the short-window signal |
| `maze_a_blocker_turn_reservation_chain2_shadow_release_anyturn_1000_20260427` | 1000 | 94 | same release-shadow gate but allows changing the turn direction | hard reject; looser turn action destabilizes the local queue |
| `maze_a_branch_entry_blocker_priority_b10_fw_exit_1000_20260427` | 1000 | 96 | pre-PIBT local priority bonus for a degree<=2 blocker at a branch entry; requester must be forward-aligned and blocker must have a guide-improving exit | reject; no gain vs clean |
| `maze_a_branch_entry_blocker_priority_b50_fw_exit_1000_20260427` | 1000 | 98 | same admission, stronger blocker priority bonus | short-window positive |
| `maze_a_branch_entry_blocker_priority_b50_fw_exit_2000_20260427` | 2000 | 187 | same stronger blocker priority bonus | positive vs clean 181 |
| `maze_a_branch_entry_blocker_priority_b50_fw_exit_5000_20260427` | 5000 | 450 | same stronger blocker priority bonus | strong positive vs clean 356 |
| `maze_a_branch_entry_blocker_priority_b50_fw_exit_repeat_1000_20260427` | 1000 | 94 | explicit repeat of the same stronger blocker priority bonus | reject promotion; repeat failed the short gate |
| `maze_a_forced_branch_entry_blocker_priority_b50_no_req_improve_1000_20260427` | 1000 | 91 | same blocker priority, but `REQUIRE_REQUESTER_IMPROVES=0` while keeping requester FW, no-head-on, and blocker exit | hard reject; relaxing the sparse requester-improves gate is too broad |
| `maze_a_branch_entry_blocked_history_priority_b50_ttl1_1000_20260427` | 1000 | 91 | outcome-gated priority: boost blocker only after actual branch-entry `FW -> W`, no requester-improves requirement | hard reject; actual blocked-FW history alone is still too broad |
| `maze_a_branch_entry_blocked_history_priority_b50_ttl1_reqimp_1000_20260427` | 1000 | 93 | same blocked-history priority, also requiring requester guide improvement | reject; stricter outcome gate still below clean |
| `maze_a_branch_entry_requester_cooldown_p50_ttl1_1000_20260427` | 1000 | 95 | outcome-gated requester priority penalty after actual branch-entry `FW -> W` | reject; better than blocker boost but still below clean |
| `maze_a_branch_entry_requester_cooldown_p10_ttl1_1000_20260427` | 1000 | 96 | lighter requester cooldown after actual branch-entry `FW -> W` | reject; ties clean but does not exceed the short gate |
| `maze_a_branch_blocked_mouth_task_penalty_p10_ttl30_far3_1000_20260427` | 1000 | 95 | planner records recently blocked branch mouth; default scheduler penalizes far pickups entering that mouth | reject; upstream task penalty did not beat the short gate |
| `maze_a_sync_movecheck_waits_chain2plus_1000_20260427` | 1000 | 96 | sync only demoted waits with estimated chain depth >= 2 | reject; no gain |
| `maze_a_sync_movecheck_waits_chain1_1000_20260427` | 1000 | 96 | sync only demoted waits with estimated chain depth == 1 | reject; no gain |
| `maze_a_inherited_empty_yield_c2_r1_1000_20260427` | 1000 | 98 | inherited blocker in degree<=2 prefers empty candidate if heuristic regret <= 1 | short-window positive |
| `maze_a_inherited_empty_yield_c2_r1_2000_20260427` | 2000 | 171 | same `credit=2,regret=1` candidate | reject; long-window regression vs clean 181 |
| `maze_a_inherited_empty_yield_c2_r1_free_d3_1000_20260427` | 1000 | 88 | adds `REQUIRE_CURRENT_FREE=1` and `MAX_RECURSION_DEPTH=3` to inherited blocker yield | hard reject; strict current-free admission removes useful PIBT exploration |
| `maze_a_inherited_empty_yield_c2_r1_end1000_2000_20260427` | 2000 | 161 | same old `credit=2,regret=1`, disabled after timestep 1000 | reject; early disturbance still worsens later turnover |
| `maze_a_inherited_empty_yield_c1_r0_1000_20260427` | 1000 | 98 | weaker inherited blocker yield: only non-worsening empty candidate, `credit=1` | short-window positive |
| `maze_a_inherited_empty_yield_c1_r0_2000_20260427` | 2000 | 198 | same weaker inherited blocker yield | positive vs clean 181 |
| `maze_a_inherited_empty_yield_c1_r0_5000_20260427` | 5000 | 261 | same weaker inherited blocker yield | hard reject; severe long-window throughput collapse vs clean 356 |
| `maze_a_inherited_empty_yield_c1_r0_end2000_5000_20260427` | 5000 | 302 | same weaker inherited blocker yield, disabled after timestep 2000 | reject; windowing helps but remains below clean 356 |
| `maze_a_inherited_empty_yield_c1_r0_end1000_5000_20260427` | 5000 | 313 | same weaker inherited blocker yield, disabled after timestep 1000 | reject; best windowed variant still below clean 356 |
| `maze_a_inherited_empty_yield_c1_r0_start1000_end2000_5000_20260427` | 5000 | 420 | same weaker inherited blocker yield, enabled only for timestep `[1000,2000)` | candidate; middle-window activation beats clean 356 and reverses the full-run collapse |
| `maze_a_inherited_empty_yield_c1_r0_start1000_end2000_1000_20260427` | 1000 | 94 | exact same `[1000,2000)` middle-window candidate | reject for promotion; below clean/default 96-97 short gate |
| `maze_a_inherited_empty_yield_c1_r0_start1001_end2000_1000_20260427` | 1000 | 89 | shift start one tick later to protect the 1000 boundary | reject; worse than clean/default, short-window boundary remains unsafe |
| `maze_a_inherited_empty_yield_c1_r0_start1000_end2000_2000_20260427` | 2000 | 172 | exact same `[1000,2000)` middle-window candidate | reject for default; below clean 181 despite 5000-tick gain |
| `maze_a_inherited_empty_yield_c1_r0_start1500_end2000_2000_20260427` | 2000 | 175 | narrower pre-2000 middle pulse | reject; still below clean 181 |
| `maze_a_inherited_empty_yield_c1_r0_start2001_end3000_5000_20260427` | 5000 | 286 | move the pulse after the 2000 gate | reject; loses the only observed long-window benefit |
| `maze_a_requester_blocked_empty_yield_c2_r1_1000_20260427` | 1000 | 90 | only yields when the requester is strictly improving into the blocker's corridor cell | reject; stricter gate still disrupts throughput |
| `maze_a_requester_blocked_empty_yield_c1_r0_1000_20260427` | 1000 | 97 | same requester-blocked gate, no blocker heuristic regret allowed | short-window positive |
| `maze_a_requester_blocked_empty_yield_c1_r0_2000_20260427` | 2000 | 159 | same `credit=1,regret=0` candidate | reject; long-window regression vs clean 181 |
| `maze_a_requester_blocked_empty_yield_c1_r0_end1000_2000_20260427` | 2000 | 164 | enables `credit=1,regret=0` only before timestep 1000 | reject; window reduces but does not remove the regression |
| `maze_a_pibt_blocker_diagnostics_v2_200_20260427` | 200 | 6 | default planner with diagnostics only, interval 50 | observation-only; inherited-corridor metrics emit correctly |
| `maze_a_pibt_blocker_diagnostics_v2_1000_20260427` | 1000 | 100 | default planner with diagnostics only, interval 100 | observation-only; no default behavior change intended |
| `maze_a_inherited_forward_empty_yield_c1_d3_1000_20260427` | 1000 | 88 | only credits inherited corridor blockers that can move to an empty strictly-forward candidate, recursion depth <= 3 | reject; local forward vacancy still disrupts global queue |
| `maze_a_inherited_forward_empty_yield_c1_d3_branch_1000_20260427` | 1000 | 93 | additionally requires a downstream empty branch from the candidate cell | reject; safer than 88 but still below clean 96 |
| `maze_a_pibt_branch_entry_pressure_p2_d8_m2_1000_20260427` | 1000 | 103 | penalizes PIBT successor from junction into occupied degree<=2 branch; `PENALTY=2,MAX_DEPTH=8,MIN_OCCUPIED=2` | short-window positive |
| `maze_a_pibt_branch_entry_pressure_p2_d8_m2_2000_20260427` | 2000 | 83 | same `PENALTY=2` candidate | hard reject; severe long-window regression |
| `maze_a_pibt_branch_entry_pressure_p2_d8_m2_end1000_2000_20260427` | 2000 | 152 | same `PENALTY=2`, disabled after timestep 1000 | reject; windowing still below clean 181 |
| `maze_a_pibt_branch_entry_pressure_p1_d8_m2_1000_20260427` | 1000 | 99 | weaker branch-entry successor penalty | positive vs clean 96 |
| `maze_a_pibt_branch_entry_pressure_p1_d8_m2_2000_20260427` | 2000 | 193 | same `PENALTY=1` candidate | positive vs clean 181 |
| `maze_a_pibt_branch_entry_pressure_p1_d8_m2_5000_20260427` | 5000 | 433 | same `PENALTY=1` candidate | strong positive vs clean 356 |
| `maze_a_default_branch_entry_pressure_promoted_1000_20260427` | 1000 | 90 | no-env promotion check after temporarily making `PENALTY=1` the default | reject promotion; failed clean default gate |
| `maze_a_pibt_branch_entry_pressure_p1_d8_m2_repeat_1000_20260427` | 1000 | 97 | explicit `PENALTY=1,MAX_DEPTH=8,MIN_OCCUPIED=2` repeat after promotion check | still positive, but weaker and inconsistent |
| `maze_a_default_branch_entry_pressure_reverted_1000_20260427` | 1000 | 97 | no-env default after restoring branch-entry pressure default to `0` | default path restored; no branch-entry env active |
| `maze_a_pibt_branch_entry_pressure_p1_d8_m2_repeat_2000_20260427` | 2000 | 166 | explicit `PENALTY=1,MAX_DEPTH=8,MIN_OCCUPIED=2` repeat | reject; repeat falls below clean 181 |
| `maze_a_pibt_branch_entry_pressure_p1_d8_m2_end1000_2000_20260427` | 2000 | 173 | same `PENALTY=1` but disabled after timestep 1000 | reject; windowing still below clean 181 |
| `maze_a_pibt_branch_entry_pressure_p1_d8_m2_entry_occ_1000_20260427` | 1000 | 95 | additionally requires the branch entry cell itself to be occupied/reserved before applying penalty | reject; stricter gate loses short-window signal |
| `maze_a_pibt_branch_entry_pressure_p1_d8_m2_empty1_1000_20260427` | 1000 | 96 | only penalizes branch-entry if the scanned branch has at most one empty cell | reject; no gain vs clean |
| `maze_a_pibt_branch_entry_pressure_p1_d8_m2_empty2_1000_20260427` | 1000 | 98 | only penalizes branch-entry if the scanned branch has at most two empty cells | weak short-window signal |
| `maze_a_pibt_branch_entry_pressure_p1_d8_m2_empty2_2000_20260427` | 2000 | 190 | same `MAX_EMPTY=2` gate | positive vs clean 181 |
| `maze_a_pibt_branch_entry_pressure_p1_d8_m2_empty2_5000_20260427` | 5000 | 337 | same `MAX_EMPTY=2` gate | reject; below clean 356 |
| `maze_a_branch_entry_pressure_p1_d8_m2_oppexit_1000_20260427` | 1000 | 101 | requires at least one scanned branch occupant whose guide heuristic improves toward the branch mouth | short-window positive |
| `maze_a_branch_entry_pressure_p1_d8_m2_oppexit_2000_20260427` | 2000 | 156 | same opposing-exit gate | hard reject; precise entrance-pressure gate still damages mid-window turnover |

Decision: keep these movement-level controls as default-off diagnostics only.
The result is useful because it rules out simple priority and wait-ordering
fixes for Maze-A. It also rules out naively releasing target reservations
after turns: the location-level reservation is conservative, but it keeps the
default planner stable under the turn-cost model. Horizon tuning is also a
short-window trap: `NUM_STEPS=15` matches the earlier pattern of 1000-tick gain
followed by 2000-tick regression. The next Maze direction should inspect actual
blocked corridor chains and branch occupancy, not add more scalar priority,
remove turn reservations, or tune rollout horizon alone. The inherited-blocker
empty-yield probe is a more local version of the desired swap/yield idea, but
it still fails at 2000 ticks, so it should not be promoted. The stricter
requester-blocked version also fails: even when the requester is strictly
improving into the blocked corridor cell and the blocker moves only to an empty
non-recursive candidate, the 2000-tick throughput drops. The next Maze step
should add observability for real blocked-corridor chains and branch occupancy
before trying another intervention. A candidate gate should be based on measured
chain depth, downstream branch vacancy, and post-yield local forward mass,
instead of scalar credit alone.

2026-04-27 post-plan branch-entry wait follow-up: added a default-off
post-PIBT pacing hook that can convert a limited number of junction-to-branch
`FW` actions into waits when the scanned branch window is occupied and has few
empty cells. The first implementation changed the emitted action but left
`decided`/`next_states` pointing at the original forward target; those
`98 @1000` and `136 @2000` results are kept as debug evidence, not a valid
promotion signal. After synchronizing the internal rollout state when a wait is
applied and refusing to wait if another agent is already entering the junction,
the same `MAX_DEPTH=8,MIN_OCCUPIED=2,MAX_EMPTY=2,MAX_AGENTS_PER_STEP=1`
candidate fell to `91 @1000`. Direct branch-entry waiting is therefore a hard
reject. Diagnostics-only mode is safe and useful:
`maze_a_branch_entry_wait_diag_only_500_20260427` reached `50 @500`, and stdout
showed hundreds of `FW` actions and dozens of branch-entry candidates per
sample, but almost no congested candidates under the `MAX_EMPTY=2` gate. Keep
the wait hook default-off; use the diagnostics only to find a different local
repair trigger. Do not promote direct branch-entry waiting.

2026-04-27 moveCheck wait synchronization follow-up: the original
`moveCheck` can demote a forward action to wait when a dependency chain cannot
move, but the multi-step planner's internal `decided`/`next_states` rollout
still points at the original forward target. A default-off Maze-A scoped
`SYNC_MOVE_CHECK_WAITS` candidate synchronizes those internal states to the
current location for demoted waits. It reached `98 @1000`, but only
`163 @2000`, below clean `181`. Do not default this synchronization for
Maze-A. The result suggests that the optimistic internal rollout may be
masking some short-term blockage but helps future-step guidance on this proxy;
future repair should be localized and evidence-gated rather than globally
correcting every demoted wait.

2026-04-27 moveCheck degree-filter follow-up: added default-off current/target
degree filters for the synchronization candidate. Filtering by current
degree<=2 gave `95 @1000`; current degree>=3 gave `102 @1000` in a parallel
run but only `96 @1000` in the solo repeat; target degree<=2 gave `92 @1000`;
target degree>=3 gave `97 @1000`. This rejects degree-only subdivision of
moveCheck wait synchronization. Do not continue this branch without a
diagnostic showing which demoted waits are actually harmful. The next local
repair attempt should first count demoted waits by chain depth, degree bucket,
and whether the blocked target clears in the next internal step.

2026-04-27 moveCheck wait diagnostics and chain-depth follow-up: added
diagnostics-only stdout aggregation under
`MOVE_CHECK_WAIT_DIAGNOSTICS_ENABLE`. The `500` tick observation run finished
`49 @500` and emitted `[LORR_MAZE_A_MOVE_CHECK_WAIT_DIAGNOSTICS]` lines.
Across the sampled windows, demoted waits are mostly junction->junction and
mostly estimated chain depth `1`; depth `2/3` exists but is much rarer. Chain
depth filters did not produce a candidate: synchronizing only depth>=2 was
`96 @1000`, and synchronizing only depth==1 was also `96 @1000`. This closes
the current moveCheck synchronization branch as an optimization path. Keep the
diagnostics for future analysis; the next repair should identify whether a
demoted wait's target clears on the next internal step before attempting a
localized correction.

2026-04-27 moveCheck follow-up target diagnostics: extended the diagnostics to
track whether a demoted wait's target cell is free at the start of the next
internal rollout step. The heavier observation run
`maze_a_movecheck_wait_diag_followup_500_20260427` finished `42 @500`, so treat
its score as diagnostics overhead rather than algorithm behavior. The stdout
evidence is still useful: every sampled follow-up target check was occupied
(`followup_target_free=0`, `followup_target_occupied>0` in all printed
windows). This indicates the bad cases are not naturally clearing one step
later. Since requester-side waiting/synchronization already failed, the next
Maze-A repair direction should inspect blocker-side release opportunities:
which blocker occupies the target, whether that blocker has an empty
guide-improving alternative, and whether moving it preserves local forward
mass.

2026-04-27 moveCheck blocker-side diagnostics: extended the same diagnostics
to bucket the blocker action and count empty / guide-improving empty neighbors.
`maze_a_movecheck_wait_diag_blocker_500_20260427` finished `45 @500`; treat the
score as diagnostics overhead. The stdout pattern is consistent: blockers are
mostly turning (`blocker_before_turn` dominates), rarely already moving
forward, and never simply waiting in the sampled windows. Most blockers have
some empty neighbor, but guide-improving empty neighbors cover only a subset
of demoted waits. This argues against a broad forced-yield repair. The next
candidate, if attempted, should be narrow: only consider blocker-before-turn
cases with an empty guide-improving alternative and require local actionful
mass not to decrease.

2026-04-27 moveCheck direction/release-state diagnostics follow-up: extended
the observation fields to count whether the blocker would improve toward the
requester's current cell (`blocker_wants_requester_cell`) and whether it also
has another guide-improving neighbor. `maze_a_movecheck_direction_diag_500_20260427`
finished `46 @500`; treat the score as diagnostics overhead. The sampled lines
show that blocker-wants-requester cases are common, but they are not a clean
deadlock class: many of those blockers also have a separate improving
alternative, and demoted waits are still dominated by turning blockers rather
than already-waiting blockers. A narrower synchronization candidate that only
syncs demoted FW->W when the blocker improves toward the requester's current
cell finished `89 @1000`, a hard reject. This closes the requester-side
internal-state synchronization branch more strongly: the next candidate should
not sync `decided`/`next_states` for demoted waits. It needs either a
release-conditioned corridor reservation/shadow proof or no action rewrite.

2026-04-27 blocker-turn release follow-up: implemented that narrow candidate
as a default-off post-`moveCheck` repair. It only targets a requester whose
pre-check `FW` was demoted to `W`, finds the blocker occupying the requested
target, requires the blocker to have been turning before `moveCheck`, and only
changes the blocker to `FW` if the destination is currently empty, has no other
inbound `FW`, is guide-improving for the blocker, and is already forward-facing
for the blocker. `MAX_REPAIRS_PER_STEP=1` and `2` both reached only `97 @1000`,
which ties the high clean/default run but does not exceed the hard gate.
`MAX_REPAIRS_PER_STEP=10` dropped to `94 @1000`, showing that broad blocker
release damages queue structure. Keep this as a default-off experiment only.
The next Maze-A direction should stop trying direct action rewrites unless a
shadow rollout proves an immediate accepted-forward gain and no loss in local
actionful mass.

2026-04-27 blocker-turn pair release follow-up: tested the immediate-gain
variant that moves the turning blocker forward and restores the blocked
requester's original `FW` in the same step. It rejects swaps into the
requester's current cell, rejects any extra inbound `FW` to the requester's
target or blocker destination, and still requires the blocker destination to
be empty, guide-improving, and currently forward-facing. Even with cap `1`, it
reached only `96 @1000`. This rules out the simple local two-agent rewrite:
adding immediate forward mass is not enough if it changes the branch queue at
the wrong point. Keep the pair-release switch default-off.

2026-04-27 no-head-on branch-entry pair release follow-up: added default-off
pair-release filters for blocker direction and requester/target degree.
Direction mode `-1` excludes cases where the blocker would improve toward the
requester's current cell, avoiding the head-on/swap-shaped subset identified
by direction diagnostics. The broad no-head-on pair release reached
`101 @1000`, but only `169 @2000`, so it remains a short-window trap.
Restricting the same repair to branch-entry shape (`requester current
degree>=3`, `target degree<=2`) reached `98 @1000` and `184 @2000`, beating
the short and mid gates, but the 5000-tick run fell to `336`, below clean
`356`. Keep these filters default-off. The signal is useful but not promotable:
some non-head-on branch-entry blockers are worth releasing, but doing it as a
local one-step pair rewrite still harms long-run branch turnover. The next
candidate should preserve this admission shape and replace the immediate
action rewrite with a release-conditioned reservation or shadow rollout that
proves multi-step turnover, not just the first accepted forward action.

2026-04-27 pair-release time-window follow-up: added default-off start/end
window keys to the same pair-release switch. Disabling the branch-entry
no-head-on repair after timestep 2000 made the 5000-tick result worse
(`269 @5000`) than the all-run rejected value (`336 @5000`). A middle-window
activation `[1000,2000)` improved the 2000-tick gate to `187 @2000`, but still
finished only `293 @5000`. This rejects simple windowing of the one-step
pair rewrite. The evidence is now consistent: the admission shape is useful
for local release, but the action rewrite itself leaves long-run branch queues
in a bad state. Stop sweeping start/end windows for this interface; the next
Maze-A candidate should use the same admission as a trigger for shadow proof
or reservation, and commit only if multi-step turnover improves.

2026-04-27 pair-release shadow-gate follow-up: added default-off shadow
filters to the same branch-entry no-head-on pair-release path. Strict mode
requires the blocker destination to have a guide-improving empty next-step
exit and the requester to have either an empty improving exit or the ability
to follow the blocker; it fell to `94 @1000`, so it is too strict or checks
the wrong local invariant. Blocker-only mode requires only the blocker to
have a guide-improving next-step exit. It reached `99 @1000`, but only
`166 @2000`, below clean `181`. Reject both shadow modes as action rewrite
promotion gates. The useful lesson is narrower: proving the blocker can
continue is not enough, and requiring requester continuation is too strict.
The next Maze-A repair should stop committing a repaired step directly and
instead use the branch-entry/no-head-on signal to influence planning order or
reservation before `moveCheck`, where the full PIBT dependency chain can still
respond.

2026-04-27 PIBT branch-entry blocker-release credit follow-up: moved the same
admission before `moveCheck` by adding a default-off recursive PIBT successor
credit for the blocker. The credit only applies when the requester is at a
degree>=3 junction, the blocker is in a degree<=2 branch/corridor cell, the
requester improves into the blocker's current cell, the blocker does not
improve back into the requester, and the blocker candidate is an empty,
guide-improving forward-aligned cell. `CREDIT=1` reached `97 @1000` but only
`150 @2000`, below the clean `181 @2000` hard gate, so the candidate is
rejected without a 5000-tick expansion. This closes the local PIBT scalar
credit branch for now: the next Maze-A attempt should use explicit
admission/outcome-checked corridor reservation or task/frontier prevention
rather than more successor-score credits.

2026-04-27 blocker turn reservation follow-up: implemented a default-off
reservation-only variant of the branch-entry/no-head-on blocker release. It
does not force the blocker to move forward in the current step; instead, when
`moveCheck` demotes a requester from `FW` to `W`, it may retarget a turning
blocker's `decided` reservation to an empty guide-improving neighbor while
keeping the same current turn action. The broad branch-entry gate failed
immediately at `88 @1000`. Adding `MIN_CHAIN_DEPTH=2` recovered a short-window
signal at `101 @1000`, but the 2000 gate fell to `172`, below clean `181`.
Restricting to exact chain depth 2 produced only `96 @1000`, so the useful
short-window signal comes from longer-chain perturbations that do not survive
the mid-window gate. Keep the interface default-off for diagnostics only; do
not promote reservation retargeting unless a future version includes a stronger
outcome check than local chain depth.
Follow-up added
`LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_REQUIRE_RELEASE_SHADOW`
as that stronger local check: the blocker's reserved cell must still have a
guide-improving empty exit in a shadow occupancy view where the blocked target
is released. The same branch-entry/no-head-on/chain>=2 admission fell to
`96 @1000`; allowing the reservation to change turn direction fell further to
`94 @1000`. This closes the current post-`moveCheck` reservation-retarget
surface. A future corridor-direction candidate should reserve or observe the
direction before `moveCheck`, not retarget `decided` after a demoted wait.

Diagnostic readout from `maze_a_pibt_blocker_diagnostics_v2_1000_20260427`:
inherited PIBT recursion exists throughout the run (`inherited_calls` roughly
5-20 at sampled timesteps), but actual inherited corridor blockers are rare
(`inherited_corridor_calls` is usually 0-3 per 100-tick sample). The useful
forward-yield case appears early at timestep 100
(`inherited_corridor_forward_mean=0.333333`, best regret sum `-1`), while later
available corridor vacancies are mostly side moves with positive regret
(for example timestep 700 has three inherited-corridor samples, all side
vacancies, best regret sum `3`). This explains the long-window regressions:
the broad yield probes mostly create side displacement rather than true
forward mass. The next intervention should require `best_regret < 0`, a
nonzero downstream empty branch, and no observed recursive chain failure in the
local attempt; side-only vacancies should remain no-op.

Follow-up intervention result: the explicit forward-only candidate also fails.
`credit=1,max_depth=3` gives only `88 @1000`; adding
`REQUIRE_DOWNSTREAM_EMPTY_BRANCH=1` improves to `93 @1000`, but remains below
the clean `96 @1000`. This rules out PIBT successor reordering as the primary
Maze-A lever, even with strict forward and branch checks. The next Maze-A work
should move up one layer: task-assignment/frontier pressure and entrance-flow
shaping, while leaving PIBT successor ordering default unless a future
candidate has an explicit before/after local rollout proof.

2026-04-27 branch-entry pressure follow-up: a more targeted PIBT successor
penalty produced one promising explicit sweep, but failed repeat gates. It only
applies when an agent is at a degree>=3 junction, the candidate move enters a
degree<=2 branch, the move improves the guide-path heuristic, and the bounded
branch path already has at least `MIN_OCCUPIED` occupied/reserved cells.
The later `MAX_EMPTY` gate tried to narrow the penalty to nearly full branch
windows. `MAX_EMPTY=1` tied clean at `96 @1000`; `MAX_EMPTY=2` reached
`98 @1000` and `190 @2000`, but failed the long-window gate with
`337 @5000` versus clean `356`. This rejects branch-entry penalty threshold
tuning as a promotion path. Keep the interface default-off for future
diagnostics, but do not continue sweeping scalar entrance penalties. The next
Maze-A direction should use branch pressure as observation only and test a
different mechanism, such as localized schedule pacing or post-plan conflict
repair that does not globally discourage entering useful branches.
`PENALTY=1,MAX_DEPTH=8,MIN_OCCUPIED=2` first reached `99 / 193 / 433`,
beating clean `96 / 181 / 356`; `PENALTY=2` was too strong and collapsed at
2000 ticks. However, the no-env promotion check after temporarily defaulting
`PENALTY=1` produced only `90 @1000`, the explicit 2000-tick repeat fell to
`166`, and the `END_TIMESTEP=1000` variant only reached `173 @2000`. A
stricter entry-occupied gate also failed at `95 @1000`. The default value is
therefore restored to `0`, and the branch-entry pressure family is rejected as
a promotion path for now. Keep the interface default-off for diagnostics only;
the next Maze-A work should move away from PIBT successor penalties and toward
task/frontier flow shaping with repeated 2000-tick gates. Do not continue from
the temporary default-on state.

2026-04-27 branch-exit priority follow-up: added a default-off Maze-A scoped
planner priority bonus for agents already inside a degree<=2 branch component
when the component has at least `MIN_AGENTS` occupants and moving toward the
branch mouth improves the guide-path heuristic. The intent was to clear occupied
branches without changing task assignment or globally penalizing branch entry.
The first raw run was a short-window positive:
`maze_a_branch_exit_priority_b10_d16_m2_1000_20260427` reached `101 @1000`.
The long-window gate rejected it:
`maze_a_branch_exit_priority_b10_d16_m2_2000_20260427` reached only `176 @2000`
versus clean `181 @2000`. A cached topology refactor repeat,
`maze_a_branch_exit_priority_cached_b10_d16_m2_1000_20260427`, fell back to
`96 @1000`, confirming the signal is not robust enough for promotion. Keep
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_EXIT_PRIORITY_*` default-off for diagnostics
only. The next Maze-A attempt should require an explicit admission/outcome check
showing improved branch throughput across `1000/2000/5000`, not another scalar
local-priority nudge.

2026-04-27 inherited blocker yield follow-up: extended
`LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_*` with timestep, recursion
depth, and current-free admission gates, all default-off unless the existing
`CREDIT` is set. The strict current-free/depth gate failed immediately
(`88 @1000`), showing the earlier short-window gain was not from a trivially
safe empty cell. Windowing the old `credit=2,regret=1` behavior to the first
1000 ticks also failed (`161 @2000`). A weaker `credit=1,regret=0` candidate
was the best local shape, reaching `98 @1000` and `198 @2000`, but collapsed at
`261 @5000` versus clean `356`. Early/ending time-windowing reduced but did not
remove the damage: `END_TIMESTEP=2000` reached `302 @5000`, and
`END_TIMESTEP=1000` reached `313 @5000`. However, enabling the same weak
`credit=1,regret=0` behavior only in the middle window
`START_TIMESTEP=1000,END_TIMESTEP=2000` reached `420 @5000`, above the clean
`356 @5000` line and far above the full-run `261`. The required short/mid gates
then rejected it: the same window produced `94 @1000` and `172 @2000`, both
below the restored clean range. Shifting the start to `1001` did not protect
the short gate (`89 @1000`), narrowing the pulse to `1500-2000` still failed
the 2000 gate (`175 @2000`), and moving the pulse after the 2000 gate failed
the long gate (`286 @5000`). Therefore inherited blocker yield remains
default-off diagnostics only. The isolated `420 @5000` result is useful
evidence that a mid-run queue-release mechanism can help, but successor
reordering is the wrong implementation surface because it trades away the
1000/2000 official gates. The next Maze-A work should move to a gateable
task/frontier or corridor-reservation mechanism with explicit
`1000/2000/5000` admission checks.

2026-04-27 opposing-exit branch-entry pressure follow-up: added default-off
`LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_REQUIRE_OPPOSING_EXIT` and
`LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_MIN_EXITING_AGENTS`. This narrows the
branch-entry successor penalty to cases where the scanned degree<=2 branch
contains an occupant whose guide heuristic improves by moving toward the branch
mouth, or whose partial PIBT decision already targets the mouthward cell. The
short-window signal was strong (`101 @1000` with `PENALTY=1,MAX_DEPTH=8,
MIN_OCCUPIED=2`), but the 2000-tick gate failed hard (`156 @2000` versus clean
`181`). This closes the current PIBT entrance-penalty family: even an
opposing-flow admission signal acts too locally and disrupts the mid-window
queue. Keep the interface default-off for diagnostics only. The next Maze-A
candidate should not penalize entry in successor ordering; it should either
change the selected task/frontier before agents reach the mouth or reserve
corridor direction with an explicit release condition.

2026-04-27 branch-entry pressure depth/empty follow-up: tried the remaining
natural variants around the only earlier partial signal
(`PENALTY=1,MAX_DEPTH=8,MIN_OCCUPIED=2,MAX_EMPTY=2`). Relaxing the empty gate to
`MAX_EMPTY=3` collapsed the short gate to `90 @1000`. Extending the scan to
`MAX_DEPTH=12` with `MAX_EMPTY=2` reached `97 @1000` but only `151 @2000`.
This confirms the failure is not from an overly short branch scan; successor
entry penalties remain too local and should not be swept further for Maze-A.

2026-04-27 branch-entry blocker priority follow-up: moved the successful-looking
branch-entry signal one layer earlier than post-`moveCheck` rewrites, but kept it
outside PIBT successor penalties. The default-off interface adds local priority
to the blocker already occupying a degree<=2 branch-entry cell when an adjacent
degree>=3 requester is forward-aligned into that cell, the requester's guide
heuristic improves by entering it, the blocker is not guide-improving back into
the requester's cell, and the blocker has a separate guide-improving exit.
`BONUS=10,MAX_DEPTH=16,REQUIRE_REQUESTER_FW=1,REQUIRE_EXIT=1` tied clean at
`96 @1000`. `BONUS=50` looked like the first complete positive sweep:
`98 @1000`, `187 @2000`, and `450 @5000` versus the clean `96/181/356`
reference. However, an explicit repeat of the same 1000-tick case dropped to
`94 @1000`, below the restored default line. Therefore this is a high-variance
candidate, not a promotion. Keep
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_*` default-off and do
not stack new default changes on top of it. Added default-off diagnostics via
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_DIAGNOSTICS_ENABLE`
and `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_DIAGNOSTICS_INTERVAL`
to report call-interval trigger counts, admission-stage counts, and affected
branch-mouth locations. The next Maze-A step should run repeated diagnostic
gates and use the observed trigger distribution to add an outcome guard before
any default promotion.

Diagnostic smoke
`maze_a_forced_branch_entry_blocker_priority_b50_diag_200_20260427` produced
`7 @200` and emitted 32 call-interval diagnostic rows: 3200 checks, 246
branch-blocker states, 339 adjacent requester candidates, but only one
requester-improves admission and one applied bonus. This confirms the original
admission is too sparse to be a stable promotion path. Added
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_REQUIRE_REQUESTER_IMPROVES`
as a default-on guard so the next experiment can explicitly relax only that
stage while keeping forward alignment, no-head-on, and blocker-exit checks.
That relaxation was tested in
`maze_a_forced_branch_entry_blocker_priority_b50_no_req_improve_1000_20260427`
and reached only `91 @1000`, so the failure is not solved by simply admitting
all forward-aligned requesters. This closes the plain branch-entry blocker
priority family for now: strict admission is too sparse and broad admission
damages turnover. The next attempt should require an outcome signal such as
recent blocked-FW history, local branch occupancy trend, or a requester/blocker
release shadow before applying any priority boost.

Implemented the first outcome-gated follow-up as a default-off
branch-entry blocked-history priority. It records actual `moveCheck`
`FW -> W` demotions where a degree>=3 requester is blocked entering a degree<=2
branch cell, then gives the blocker a short-lived local priority bonus on the
next internal rollout step. The default admission keeps blocker-turn,
no-head-on, and blocker-exit guards enabled; requester-improves is default-off
for this history route because the outcome signal already proves a real blocked
forward attempt. No default behavior changes unless
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_PRIORITY_BONUS` is
set explicitly.
The first 1000-tick screens rejected this surface: `BONUS=50,TTL=1` reached
only `91 @1000`; adding `REQUIRE_REQUESTER_IMPROVES=1` improved slightly to
`93 @1000` but still missed the clean `96/97` short gate. This suggests the
problem is not just admission stability: boosting the blocker after a demoted
branch-entry wait still changes local queue order in a harmful way. Keep the
blocked-history interface default-off for diagnostics only. The next Maze-A
attempt should avoid priority boosts and instead test a no-commit observation
or task/frontier prevention signal before the blocked-FW event forms.

Implemented a paired default-off requester-cooldown route using the same actual
branch-entry `FW -> W` event, but applying a short local priority penalty to the
requester rather than a priority bonus to the blocker. This tests whether
reducing repeated pressure at the branch mouth is safer than advancing the
blocker. It is controlled by
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_REQUESTER_COOLDOWN_PRIORITY_PENALTY`
and `LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_REQUESTER_COOLDOWN_TTL_STEPS`;
the same blocked-history admission guards still apply.
`PENALTY=50,TTL=1` reached `95 @1000`; `PENALTY=10,TTL=1` reached
`96 @1000`, tying but not beating the clean short gate. Do not expand this
candidate to 2000/5000. The result reinforces that reacting after a
branch-entry demotion is too late or too local; future Maze-A work should move
the signal upstream into task/frontier selection or use diagnostics to identify
which tasks route agents toward repeatedly blocked branch mouths.

Implemented that upstream handoff as a default-off planner/scheduler bridge.
Planner can now record recently blocked branch mouths from actual branch-entry
`FW -> W` events with
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_MOUTH_HISTORY_ENABLE`,
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_MOUTH_HISTORY_TTL_STEPS`, and
`LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_MOUTH_HISTORY_MAX_DEPTH`.
Scheduler can then penalize pickup tasks whose branch mouth is in this recent
history via scoped/default-off
`DEFAULT_SCHEDULER_PICKUP_BRANCH_BLOCKED_MOUTH_PENALTY`,
`DEFAULT_SCHEDULER_PICKUP_BRANCH_BLOCKED_MOUTH_MAX_DEPTH`, and
`DEFAULT_SCHEDULER_PICKUP_BRANCH_BLOCKED_MOUTH_FAR_AGENT_MIN_DISTANCE`.
This moves the reaction from post-`moveCheck` local priority to next-cycle task
selection; default behavior is unchanged unless both sides are explicitly
enabled.
