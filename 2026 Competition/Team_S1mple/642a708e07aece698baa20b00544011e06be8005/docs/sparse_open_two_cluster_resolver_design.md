# Sparse-Open Two-Cluster Resolver Design

## Status

This line is now closed as of `sparse_open_two_cluster_shadow_v3`.

Repeated host evidence showed:

- no `two_cluster_shadow_probe=1` episodes
- every raw `pure_unresolved_low_cluster_count` match in that run also had
  `carry_over_shadow_probe=1`
- the old bucket was therefore a cross-step `carry_over` aggregate artifact,
  not a same-step two-cluster shape

Do not promote or continue extending the `two-cluster resolver` line unless a
future run produces non-zero same-step candidates after the bucket is split from
the carry-over path.

## Context

Current `sparse_open_balanced + windowed_subset` gains are real, but the latest
attempt diagnostics show that the remaining `windowed_subset_no_gain` mass is
not homogeneous.

The dominant residual buckets are:

- `singleton_fragmented`
- `pure_unresolved_low_cluster_count`
- `pure_unresolved_low_forward_mass`

This note originally treated `pure_unresolved_low_cluster_count` as a strong
candidate for a new repair path. The later `v3` shadow run invalidated that
interpretation because the apparent low-cluster-count mass came from aggregated
`carry_over` episodes rather than same-step two-cluster shapes.

The original rationale was that it had unresolved-forward dominant mass, no
terminal-wait, and a small number of large clusters. That would be materially
different from both:

- `singleton_fragmented`, which should be skipped, not repaired
- `pure_unresolved_low_forward_mass`, which looks like weak forward demand and
  should cheap-fallback rather than trigger more repair work

Since this design note was first drafted, both skip lines have now been tested
as runtime gates and rejected:

- `pure_unresolved_low_forward_mass` remains diagnostic-only after
  `low_forward_mass_skip_gate_compare_v1`
- `singleton_fragmented` remains diagnostic-only after
  `singleton_fragmented_skip_gate_compare_v1`

That conclusion no longer holds. There is no remaining unfrozen sparse-open
structural direction inside this Phase 1 branch.

## Target Bucket

The intended trigger is:

- `policy == sparse_open_balanced`
- `windowed_subset` attempt would otherwise be considered
- `unresolved_forward_agents == focus_agents`
- `terminal_wait_agents == 0`
- `cluster_count < 4`
- `max_cluster_size >= 2`

Observed representative shapes from shadow analysis:

- `(focus=11, unresolved=11, clusters=2, max_cluster=6, requested_fw=1, actionful=1)`
- `(focus=7, unresolved=7, clusters=2, max_cluster=4, requested_fw=1, actionful=1)`

This is effectively a `2-cluster` unresolved-forward conflict, not a broad
windowed subset.

## Design Goal

Add a dedicated `two-cluster resolver` for this bucket instead of widening the
general `windowed_subset` path.

The resolver should try to answer one narrow question:

- can we rearrange the first step for two large unresolved-forward clusters so
  that at least one cluster unlocks forward progress without increasing
  blocked-forward mass?

## Why A Dedicated Resolver

The current `windowed_subset` logic assumes that useful work comes from
splitting a subset into several small repairable clusters. That is a good fit
for the existing accepted pattern:

- `focus = 5 or 9`
- `cluster_count = 4`
- `repaired_clusters = 2`

It is a poor fit for the low-cluster-count bucket:

- large unresolved-forward mass
- only `2` large clusters
- current joint-step cluster solver produces `no_gain`

That suggests the missing capability is not “bigger subset repair”; it is
explicit reasoning about the interaction between two large unresolved-forward
clusters.

## Proposed Shadow Probe

Phase A should be shadow-only.

For episodes matching `pure_unresolved_low_cluster_count`:

1. identify the top two unresolved-forward clusters
2. keep the current base plan unchanged
3. run a local probe that scores a small set of first-step alternatives:
   - cluster A keeps priority, cluster B yields
   - cluster B keeps priority, cluster A yields
   - both clusters reroute one step locally if a non-blocking alternative exists
4. evaluate against the current base step using:
   - accepted forward count
   - actionful count
   - blocked forward count
   - whether either cluster gains a usable opening

No runtime commit should happen in Phase A.

## Candidate Runtime Promotion Rule

Only consider runtime promotion if the shadow probe shows all of the following:

- improved accepted-forward mass over the base plan
- no increase in blocked-forward count
- consistent wins on repeated host runs
- no regression on `generic_open_empty`

If promoted, the runtime resolver should remain tightly scoped:

- only for `sparse_open_balanced`
- only for `pure_unresolved_low_cluster_count`
- only as a first-step repair
- no multi-step search

## Non-Goals

This resolver should not:

- replace `windowed_subset`
- handle `terminal_wait` dominated subsets
- handle `singleton_fragmented` subsets
- generalize to `random` or `brc` without separate evidence

## Validation Result

The planned shadow-only probe was run in `sparse_open_two_cluster_shadow_v3`.

- `two_cluster_shadow_probe=1`: `0`
- raw low-cluster-count matches: all co-occurred with `carry_over_shadow_probe=1`
- interpretation: the bucket was a classification artifact, not evidence for a
  dedicated same-step resolver

Decision:

- freeze the `two-cluster resolver` line
- keep the design note only as historical context
