# my_scheduler — participant-owned task scheduler fork (LoRR 2026)

Submission-valid scheduler module. It lives entirely in **NEW files** and is
wired from the modifiable track file `src/TaskScheduler.cpp`. It does **not**
edit `default_planner/*` or any core `src/`+`inc/` file — instead it *forks* the
start-kit greedy scheduler so the eval server's revert of unmodifiable files
cannot touch our logic.

## What it contains

Three run modes in one module:

- **`default`** — a byte-for-byte fork of the start-kit greedy nearest-task
  scheduler (`default_planner/scheduler.cpp::schedule_plan`). Same persistent
  `free_agents` / `free_tasks` sets, same min-makespan greedy, same anytime
  timeout. This is the can't-regress baseline.

- **`c2` — Regret-k anytime insertion (PRIMARY).** Runs the greedy fork first to
  get a **seed** assignment, then re-optimizes the *reassignable pool* —
  {agents not locked to an opened task} × {tasks with `idx_next_loc == 0`} — by
  regret-based greedy insertion (lazy max-regret heap: each step the task whose
  best-vs-2nd-best agent gap is largest is placed first). Anytime: stops on the
  budget and discards partial work.

- **`c1` — Bounded global re-matching.** Same pool and same sparse k-NN
  candidate graph, but solved with a **Bertsekas auction** (sparse LAP) that
  minimizes total makespan instead of regret-ordered greedy. For A/B against C2.

C1 and C2 share all the scaffolding: pool construction, k-NN candidate
generation (`KNN` nearest unopened tasks per agent by `get_h` to the first
errand), the full multi-errand makespan cost via `DefaultPlanner::get_h`, the
scoring function, and the accept gate.

## The toggle — how to select default / C2 / C1

**Runtime, via the `MY_SCHEDULER` environment variable** (read once, cached):

| `MY_SCHEDULER` value            | mode    |
|---------------------------------|---------|
| `default` / `0`                 | default |
| `c2` / `regret` / `1` (or unset)| C2      |
| `c1` / `lap` / `auction` / `2`  | C1      |

Examples:

```bash
MY_SCHEDULER=default ./build/lifelong -i <input.json> ...   # exact baseline
MY_SCHEDULER=c2      ./build/lifelong -i <input.json> ...   # primary candidate
MY_SCHEDULER=c1      ./build/lifelong -i <input.json> ...   # global re-matching
```

Unset → **C2** (the primary). Matching is case-insensitive.

**Compile-time overrides** (optional, for A/B builds that can't be
misconfigured at run time):

- `-DSCHED_DEFAULT_MODE=0|1|2` changes the fallback used when `MY_SCHEDULER` is
  unset (default `1` = C2).
- `-DSCHED_FORCE_MODE=0|1|2` **pins** the mode and ignores the env var entirely
  (e.g. `target_compile_definitions(... SCHED_FORCE_MODE=0)` for a guaranteed
  baseline binary).

## How it's wired

- `src/TaskScheduler.cpp` includes `my_scheduler.h` and calls
  `MyScheduler::schedule_initialize` / `MyScheduler::schedule_plan` instead of
  the `DefaultPlanner::` equivalents. The `time_limit/2 - tolerance` budget
  split is unchanged.
- `CMakeLists.txt` adds `include_directories("my_scheduler")` and globs
  `my_scheduler/*.cpp` into `SOURCES` (the `lifelong` target and the
  `python_interface_test` target, both of which link `src/TaskScheduler.cpp`).
  It is intentionally **not** added to `DEFAULT_PLANNER_SOURCES`, because the
  `multi_step_plan_test` target does not link `TaskScheduler.cpp`.

## Can't-regress guarantee

C1/C2 are seeded from the greedy result (= the default schedule). Each agent's
candidate list always includes its seed task, so the seed matching is itself
reproducible by the solver. After solving, the new pool assignment is scored
lexicographically — **coverage first** (tasks assigned, weighted by `COVER_W`),
then **lower total makespan** — and is applied **only if it strictly beats the
seed** by more than the hysteresis margin `HYST` (which also suppresses
inter-step churn). If the solver hits the time budget, the iteration cap, or
finds no strict improvement, the seed is returned untouched. Locked agents
(task `idx_next_loc > 0`) and opened tasks are never in the pool, so the output
always satisfies `TaskManager::validate_task_assignment`. Worst case therefore
equals the default scheduler exactly.

## Tunables (top of `my_scheduler.cpp`)

`KNN` (candidate tasks/agent, 8), `HYST` (accept margin, 4), `COVER_W`
(coverage weight, 1e9), `AUCTION_EPS` (min bid increment, 1), `CLOCK_EVERY`
(wall-clock check cadence, 256 evals).
