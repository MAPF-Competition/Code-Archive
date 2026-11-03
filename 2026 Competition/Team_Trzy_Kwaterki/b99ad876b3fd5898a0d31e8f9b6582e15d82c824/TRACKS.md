# Single-track experiments (Execution / Scheduling)

How to run clean, faithful experiments on one competition track. Read this before
starting exec- or sched-only work.

## The rule that makes or breaks fidelity
Each track keeps **your** component and replaces the others with the **reference**
(start-kit) at eval. So you must develop with reference non-track components — else your
farm run uses our strong custom planner while eval uses the weak reference one and
nothing transfers. Reference baseline = the `v3.1.0` tag (thin wrappers: MAPFPlanner 40
lines, Executor 21, TaskScheduler 40).

Allowed to change per track (from `Evaluation_Environment.md`):
- **Execution** — only `src/Executor.cpp`, `inc/Executor.h`. (Planner, scheduler, Entry, Plan = reference.)
- **Scheduling** — only `src/TaskScheduler.cpp`, `my_planner/my_scheduler.*`. (Planner, executor, Entry, Plan = reference.)

## Base branches (already built + compile-verified)
- **`exec/base`** = reference planner+scheduler+Entry + our **GeoExec** executor; `my_planner` removed. Clean.
- **`sched/base`** = reference planner+executor+Entry + our **scheduler**. Keeps `my_scheduler` + `block_oracle` + `tfog_*`.
  - ⚠️ **Decoupling work needed:** our scheduler leans on data built by OUR planner —
    `BlockOracle` APSP and `TFOG` contraflow flow (`my_scheduler` links
    `TFOG::opposing_flow`/`cell_contraflow`). With the reference planner neither is
    populated, so the scheduler runs **degraded** (oracle fallback, zero contraflow).
    For a real entry, make `my_scheduler` self-sufficient: bootstrap
    `BlockOracle::preprocess` itself and drop the TFOG-flow dependency.

Both keep the calibrated `example_problems/` configs, so farm runs work immediately.

## Workflow
```bash
git checkout -b exec/my-idea exec/base       # or sched/my-idea sched/base
# ... edit ONLY the allowed files ...
./compile.sh                                 # local build check
bash utils/track_guard.sh exec               # FAIL if you touched a forbidden file
../bin/rr run iron --track exec              # farm run; scored vs our EXEC baseline
../bin/rr serve                              # dashboard: track badge on runs; farm_tracks per map
```
- `rr run --track exec|sched` tags the run; the dashboard scores it against our
  **same-track** farm best (not the combined ceiling). `farm_tracks` in `/api/vbest`
  holds per-track baselines; the eval "per track" table shows the leaderboard side.
- First run on a track seeds that track's farm baseline (vs-best = 1.0); beat it to improve.

## Submit
Push the branch to the `lorr-submit-queue` repo's `queue.txt` tagged with the track
(same flow as Combined). Run `utils/track_guard.sh <track>` first — a forbidden-file
change is a silent disqualifier.

## Our standing (for picking a track) — see the dashboard "Eval — per track"
Execution and Scheduling ceilings are much lower than full/Combined; our best-ever per
track is in the eval table. Execution was once our strongest relative result (exec-geo #1).
