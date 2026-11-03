# Submission Guardrails

This file records the submission and branch-sync pitfalls that already cost
time in this repo. Keep it present on every active branch before making another
competition submission.

## Non-Negotiable Checks

- Run `git status --short --branch` before every commit, branch switch, merge,
  cherry-pick, and push.
- Stage files explicitly. Do not use `commit.sh` unless you intentionally want
  `git add . && git commit && git push`; it can include unrelated work.
- Run `git diff --check` before committing.
- Run `./compile.sh` and `ctest --test-dir build --output-on-failure` before a
  branch is considered submission-ready.
- Keep official submission and baseline evaluation shells free of combined
  experimental environment variables. In particular, leave
  `LORR_COMBINED_TRACK_ENABLE`, `LORR_COMBINED_SCENE_PROFILE`,
  `LORR_COMBINED_SCENE_PROFILE_ALLOWLIST`,
  `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST`, and component override
  flags unset unless the run is explicitly an opt-in experiment. Leave
  `LORR_PLANNER_FRONTIER_SCORE_ENABLE` unset for official/default runs; it is
  only useful when a consumer such as the external planner is also enabled.
  Leave `LORR_CITY_PLANNER_FLOW_BUDGET_CAP_MS` unset unless a city opt-in
  benchmark is explicitly testing DefaultPlanner flow/PIBT time balance.
  Leave `LORR_CITY_COMPLETION_CONGESTION_AWARE_ENABLE`,
  `LORR_CITY_COMPLETION_CONGESTION_BIN_SIZE`, and
  `LORR_CITY_COMPLETION_CONGESTION_PENALTY_WEIGHT` unset unless a city opt-in
  benchmark is explicitly testing scheduler task-quality scoring.
  Leave `LORR_SCHEDULER_CUDA_TARGET_COSTS_ENABLE` unset unless a benchmark is
  explicitly testing scheduler target-cost backends.
  Leave `LORR_SCHEDULER_GUIDED_TASK_SUFFIX_ENABLE` unset unless a benchmark is
  explicitly testing guided task suffix scoring.
  Leave `LORR_ORZ_FLOWCAP_PLANNER_ENABLE`,
  `LORR_ORZ_FLOW_BUDGET_CAP_MS`, and
  `LORR_ORZ_FLOWCAP_ADAPTIVE_ENABLE` unset unless an ORZ opt-in benchmark is
  explicitly testing the protected-API-free flowcap wrapper.
  Leave `LORR_HUGE_TWO_LEG_DIRECT_BYPASS_FORWARD_STEERING_ENABLE` and
  `LORR_HUGE_TWO_LEG_DIRECT_BYPASS_FORWARD_STEERING_MAX_EXTRA_DISTANCE`, and
  `LORR_HUGE_TWO_LEG_DIRECT_BYPASS_FORWARD_STEERING_REQUIRE_CLEAR` /
  `LORR_HUGE_TWO_LEG_DIRECT_BYPASS_FORWARD_STEERING_REQUIRE_GUIDED` and
  `LORR_HUGE_TWO_LEG_DIRECT_BYPASS_U_TURN_COUNTERSTEER_ENABLE` /
  `LORR_HUGE_TWO_LEG_DIRECT_BYPASS_U_TURN_COUNTERSTEER_REQUIRE_SIDE_ADVANTAGE`
  unset unless an iron huge-instance opt-in benchmark is explicitly testing
  pickup direct-bypass steering.
- Verify that `main`, `track-combined`, `track-scheduler`, and
  `track-execution` all contain required start-kit, build, and guardrail fixes.

## Pitfalls Already Seen

1. `docs/` is ignored by `.gitignore`.
   Any roadmap or benchmark note written only under `docs/` is local-only unless
   it is intentionally force-added. Submission-critical notes belong in tracked
   root docs or scripts.

2. Start-kit version drift is real.
   Main-round submissions must be on the required start-kit version. Keep
   upgrade commits synced across all track branches, and do not rely on stale
   local example paths from older start-kit docs.

3. The evaluator build must be clean from a fresh checkout.
   `compile.sh`, `CMakeLists.txt`, `.dockerignore`, `apt.txt`, and `pip.txt`
   must not depend on local-only directories such as `local/`, ignored docs,
   cached build products, or workstation-specific paths.

4. Protected environment boundaries matter.
   Do not store mutable planner state inside protected environment/system data
   structures, do not alter protected API semantics, and do not use shared
   environment fields to distort default component behavior. Keep custom state
   in planner/scheduler/executor-owned code.

5. Unreachable planner targets must be tolerated.
   Guidance/A* calls can see unreachable locations on evaluator maps. They must
   return a safe fallback instead of crashing or asserting.

6. Host and container evidence are different.
   Host smoke/repeated runs are useful for iteration. Container runs are the
   submission proxy. Do not promote a change on one host run only.

7. Repeated benchmark runs should not overload one GPU.
   When running several cases concurrently, assign `CUDA_VISIBLE_DEVICES`
   explicitly so all jobs do not land on the same GPU.

8. Submission UI choices must match the implementation.
   Use a CUDA-capable base image that matches the branch build, and select the
   Python runtime only when the submitted component actually depends on Python.
   For the current C++/CUDA path, avoid enabling extra Python runtime pieces
   unless a branch explicitly needs them.

9. Branch-specific code must not leak across tracks.
   Combined-track changes can touch planner/scheduler/executor integration.
   Scheduler-only and execution-only branches should receive shared build,
   docs, guardrails, and start-kit fixes, but not combined-only behavior unless
   it is intentionally shared.

10. Diagnostics must be lane-level, not guesswork.
    For planner optimization, record the lifecycle lane that actually won:
    base window, subset-primary, windowed repair, local cluster, or default
    fallback. Do not infer the active path only from loose profile/reason
    strings.

11. Huge maps must fail closed before CUDA allocation.
    The `iron_harvest` evaluator can expose 10k agents on multi-million-cell
    maps. Never preallocate planner distance/frontier buffers as
    `agents * map_cells`, and never let scheduler/planner global matrices abort
    the process before a safe wait fallback can run. Reproduce with
    `example_problems/iron_harvest.domain/iron-example_10000.json` before
    submitting a branch that changes CUDA batching or initial scheduling.

12. Warehouse, iron-harvest, and game/ORZ profile work is experimental by
    default.
    Ordinary combined-track allowlists and component overrides must not enable
    these profiles in official baseline or submission runs. Use
    `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=warehouse` or
    `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=iron_harvest`,
    `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=game`, or
    `LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST=orz` only for
    explicitly labeled optimization experiments. These profiles still keep the
    official scheduler, planner, and executor unless a component-specific
    experiment flag is also set, such as
    `LORR_WAREHOUSE_EXPERIMENTAL_SCHEDULER_ENABLE=1`,
    `LORR_WAREHOUSE_EXPERIMENTAL_PLANNER_ENABLE=1`,
    `LORR_WAREHOUSE_EXPERIMENTAL_EXECUTOR_ENABLE=1`,
    `LORR_IRON_HARVEST_EXPERIMENTAL_SCHEDULER_ENABLE=1`,
    `LORR_IRON_HARVEST_EXPERIMENTAL_PLANNER_ENABLE=1`, or
    `LORR_IRON_HARVEST_EXPERIMENTAL_EXECUTOR_ENABLE=1`,
    `LORR_GAME_EXPERIMENTAL_SCHEDULER_ENABLE=1`,
    `LORR_GAME_EXPERIMENTAL_PLANNER_ENABLE=1`,
    `LORR_GAME_EXPERIMENTAL_EXECUTOR_ENABLE=1`,
    `LORR_ORZ_EXPERIMENTAL_SCHEDULER_ENABLE=1`,
    `LORR_ORZ_EXPERIMENTAL_PLANNER_ENABLE=1`, or
    `LORR_ORZ_EXPERIMENTAL_EXECUTOR_ENABLE=1`.

13. Dependency fixes must respect the evaluator Python and protected-file
    overlay.
    The evaluator uses a Python 3.11 conda runtime. Ubuntu 22's
    `pybind11-dev` package provides pybind11 2.9.1, which fails to compile
    against Python 3.11 with `PyFrameObject` incomplete-type errors. Do not add
    `pybind11-dev` to `apt.txt`; use `pybind11-global>=2.12.0` in `pip.txt`.
    Keep Boost as explicit apt packages because the starter kit CMake still
    requires `program_options`, `system`, `filesystem`, `log`, and
    `log_setup`.

14. The website overwrites protected start-kit files before compilation.
    A local build can pass while the official evaluation fails if custom code
    depends on symbols added only to protected files. This happened with a
    `DefaultPlanner::set_next_flow_budget_cap_ms` extension added under
    `default_planner/`: local builds saw it, but the evaluator restored the
    official default planner and the symbol disappeared. Custom combined-track
    code must treat protected start-kit/default-planner APIs as immutable. If a
    feature needs a protected API change, either move the feature into allowed
    code without changing protected signatures, or keep it disabled.

15. A successful Docker image build is not the same as a successful submission
    build.
    The recent failures happened in three separate phases: first Docker build
    failed when apt could not reach Ubuntu mirrors; then Docker succeeded but
    CMake failed because Boost was missing; then Boost succeeded but
    compilation failed because apt pybind11 was too old and custom code depended
    on a protected default-planner symbol. Read the progress log phase before
    changing dependencies or source code.

16. Official per-instance historical bests are hard gates.
    `config/official_instance_gates.json` records the best raw task count that
    this team has achieved for every official instance. A candidate may be used
    only as a restoration baseline if it reaches those counts in `restore` mode.
    A new optimization may be promoted only if it strictly exceeds the relevant
    instance gate in `promote` mode and does not move checked guardrails below
    their own gates. Results below the gate must stay default-off or be reverted.

17. Prefer exact instance routing before profile-wide promotion.
    The runtime exposes `map_token`, `instance_name`, and
    `profile_instance_name` so the same map family can use different algorithms
    at different agent counts. Start with exact map-plus-agent-count component
    switches or scheduler knobs, then broaden to profile-scale only after the
    official hard gates show no regression across that wider group.

## Required Local Command

Before a submission or cross-branch sync, run:

```bash
scripts/check_submission_guardrails.sh --strict
```

Strict mode now also compiles a temporary worktree with the any-track protected
files restored to the start-kit baseline. This is the local proxy for the
website's protected-file overwrite step. It is slower, but it catches
protected-symbol dependencies before a submission reaches the official queue.
Set `LORR_GUARDRAIL_SKIP_PROTECTED_OVERLAY=1` only for local iteration, never
for a final submission gate.

When an official result JSON is available, include it in the gate:

```bash
LORR_OFFICIAL_RESULT_JSON=local/official_leaderboard_main_20260426.json \
LORR_OFFICIAL_GATE_MODE=promote \
scripts/check_submission_guardrails.sh --strict
```

Use the default quick mode during development:

```bash
scripts/check_submission_guardrails.sh
```

Quick mode reports warnings without blocking exploratory work. Strict mode is
for commit/push/submission gates.
