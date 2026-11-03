# Phase 5a Results

## Setup

Phase 5a tested a small/medium fallback to `DefaultPlanner::schedule_plan` for `env->num_of_agents <= 200`, with a post-call schedule sanitizer.

The scheduler built successfully:

```bash
./compile.sh
```

## Core Safety Result

| Case | Phase 3d | Phase 5a | Delta | Schedule errors | Planner errors | Entry timeouts |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| maze | 98 | 95 | -3 | 18 | 0 | 0 |
| room | 155 | 150 | -5 | 69 | 0 | 0 |

The full core benchmark was stopped after the small/medium fallback failed the safety rule. Since any schedule error is a rollback condition, expanded smoke tests were not run.

## Error Analysis

A detailed maze run showed the remaining schedule errors were `task already finished`. This means the fallback could emit task ids that were no longer present in the task manager's ongoing task set.

Root cause:

- `DefaultPlanner::schedule_plan` maintains its own persistent free-task set.
- `TaskScheduler.cpp` cannot remove stale task ids from that internal set.
- Sanitizing only `proposed_schedule` after the call does not repair the default scheduler's future internal state.

## Decision

Decision: `rollback`.

Phase 5a should be recorded as a rejected experiment. The current branch candidate should be restored to Phase 3d.
