# Phase 5a Algorithm Overview: Small Baseline Fallback

## Baseline

The comparison baseline is Phase 3d, the guardrail-only scheduler candidate.

## Hypothesis

For small and medium instances, the default scheduler's assignment behavior might recover the small-case regression seen in earlier guardrail-only results. For larger instances, Phase 3d should remain unchanged.

## Implemented Trial

Phase 5a activated a small baseline fallback when:

```text
env->num_of_agents <= 200
```

In that case, it called `DefaultPlanner::schedule_plan`, then sanitized `proposed_schedule` to remove invalid, duplicate, already-finished, or already-reserved assignments.

When the condition was false, the scheduler kept the Phase 3d guardrail-only path.

## Safety Problem

The fallback could not safely control the default scheduler's internal persistent free-task set. Finished task ids could remain inside the default scheduler state and be emitted again in later timesteps. Because those internal sets are not exposed, a post-call sanitizer is not sufficient.

## Decision

Reject this implementation and restore Phase 3d.
