# Goal Prompt: First Strategy Phase 1

Use `/server/first strategy.md` as the strategy source.

Use strategy branch `first_startegy`.

Implement Phase 1 only:

- Safe deterministic scheduler.
- Preserve valid schedules.
- Do not implement heap global greedy, congestion cost, delay heatmap, or flow-based assignment yet.
- Modify only scheduler-track-allowed files, preferably `src/TaskScheduler.cpp`.

Before changing code:

- Record base branch and commit.
- Copy the strategy into the trial directory as `first_strategy.md`.
- Write `validation_plan.md`.
- Run and record baseline benchmark results.

After implementation:

- Build with `./compile.sh`.
- Run the same smoke and medium benchmarks.
- Write `baseline.md`, `phase_01_safe_scheduler.md`, and `changed_files.md`.
- Summarize whether Phase 1 should be kept, modified, or rolled back.
