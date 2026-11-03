# plans/patches — owner-applied patch queue

Patches in this directory are prepared by worker nodes of
`plans/PLANVIZ_REVIEW_CORRECTION_PLAN.md` against files those workers are
forbidden to edit (protected framework files or another session's uncommitted
WIP). They are **never applied by workers**; the human owner applies them
after the listed preconditions hold.

General rules:

- Verify freshness before applying: `git apply --check plans/patches/<name>.patch`.
  If the check fails, the target file moved since patch generation; regenerate
  from the node's spec instead of forcing the hunk.
- Apply with `git apply plans/patches/<name>.patch`, then run the node's tests
  and re-check the `[Knobs]`/banner engagement lines.
- One patch = one node. Do not batch-apply unrelated patches in one commit.

## Index

### r0_preopen_default_off.patch — node R0 (plan §4 R0)

**STATUS UPDATE (2026-07-17, branch fix/room-preopen-default-off): PARTIALLY
SUPERSEDED.** Eval receipt 6a58ba4f (e82e0fe) proved the room pin harmful the
first time it fired on hidden rooms (room-A -49% / room-B -39%, [Invalid
Schedules] fingerprint newly on room-A/B), so the call site now consults
`PreopenRematchGate::resolve_map_default(maze_sig, room_sig)` — maze stays
pinned ON, room is demoted to OFF. This patch's hunk no longer applies as
written. Full R0 (maze also OFF) is now a one-line, unit-tested change: make
`resolve_map_default` return 0 unconditionally. The preconditions
(G0 + per-map AB before any re-pin) are unchanged.

- **Target:** `src/TaskScheduler.cpp` (flip site around lines 315-320,
  `refine_assignments`).
- **What:** demotes the legacy maze/room pre-open rematch map defaults to OFF
  by replacing the inline `maze||room ? 1 : 0` pin with
  `PreopenRematchGate::map_default(env)` (ships 0 for every signature).
  `LORR_MAZE_PREOPEN_REMATCH=on` remains the experiment arm; `=off` remains
  the kill switch. Correctness only — no effect claim.
- **Preconditions:**
  1. The pre-open batch WIP owner has handed off `src/TaskScheduler.cpp`
     (the file is that session's uncommitted WIP; do not touch it before
     handoff).
  2. `git apply --check` passes against the then-current working tree.
- **Verification after apply:**
  - `tests/preopen_rematch_default_test.cpp` GREEN on all three arms
    (`unset`, `on`, `off`); it locks parse_tristate/resolve/map_default and
    the R0 semantics (unset -> OFF, env `on` -> ON).
  - A default-env run on a maze/room instance shows no `[PREOPEN_REMATCH]`
    banner and no `preopen_rematch=on` token (zero unexpected engagement).
- **Turning a map default back ON** is out of scope here: it requires G0
  (generation-safe schedule publication) plus a per-map registered
  `lorrh ab` win (plan §4 R2), and lands as a per-map pin inside
  `PreopenRematchGate::map_default`, not as an inline flip site.

### t0_taskmanager_timestamp.patch — node T0 (plan §4 T0)

- **Target:** `inc/TaskManager.h` + `src/TaskManager.cpp` (protected framework
  files — owner applies; a worker must not implement this node).
- **What:** fixes the schedule timestamp contract. `TaskManager::curr_timestep`
  is never initialized, and `set_task_assignment()` stamps both
  `planner_schedule` and `actual_schedule` with that member instead of its
  explicit `timestep` argument. The first publication happens before the first
  `update_tasks()` (CompetitionSystem.cpp simulate loop), so every agent's
  FIRST schedule entry is stamped with garbage. Recomputed 2026-07-16 from
  `results/latest` (3000-tick files): random 400/400 first=926157361,
  Boston 600/600 first=909129004, room 150/150 first=1020054736,
  maze 0/40 (zero only by accident, still an uninitialized read). The fix
  default-initializes the member to 0 and records with the explicit argument;
  the single call site (`CompetitionSystem.cpp:212`) already passes
  `simulator.get_curr_timestep()`, so no call-site change is needed and the
  initial assignment becomes deterministically tick 0.
- **RED test draft:** `plans/patches/t0_taskmanager_timestamp_test.cpp` —
  intentionally NOT registered in `CMakeLists.txt` (it is RED at HEAD).
  It placement-news a `TaskManager` into 0x5A-poisoned storage (macOS
  zero-on-free defeats heap-recycling poison; the poisoned buffer models the
  real BaseSystem-member storage), reveals a task, and publishes the first
  schedule before any `update_tasks()`, asserting both first stamps are 0.
- **Worker verification (2026-07-16, clang++ 17 idiom on macOS, scratch
  framework-linked build; never touched the real files):**
  - HEAD arm: assert fails deterministically 3/3, first stamps =
    1515870810 (0x5A5A5A5A), exit 134.
  - Patched arm (patch applied to scratch copies): stamps = 0, exit 0; also
    clean under `-fsanitize=address,undefined`.
  - `git apply --check plans/patches/t0_taskmanager_timestamp.patch` passes
    at `e82e0fe` (+ unrelated WIP in the worktree).
- **Preconditions:**
  1. Owner has weighed behavior parity with pristine upstream (eval builds
     this framework). Mid-run stamps are unchanged whenever the simulator
     advances one tick per loop iteration; only the first record
     (garbage -> 0) and multi-tick-move iterations (`elapsed_tick > 1`)
     differ.
  2. `git apply --check` passes against the then-current tree.
- **Verification after apply:**
  - Compile and run the draft test (exact command in its header comment);
    it must be GREEN. Optionally rerun under MSan on Linux — the
    authoritative uninitialized-read detector.
  - A fresh run's `actualSchedule`/`plannerSchedule` first stamps must all
    lie in `[0, makespan]` (the plan §3.1 defect fingerprint disappears).
  - Only then may the integrator register the test in `CMakeLists.txt`.

### r1_call_site_cap_wiring.patch — node R1 (plan §4 R1, §3.6)

- **Target:** `src/TaskScheduler.cpp` (`refine_assignments`, right before the
  `g_preopen_rematch.rematch(...)` call around lines 331-332).
- **What:** populates `g_preopen_rematch.excluded_agents` from `is_capped()`
  each call (clear + rebuild, so `LORR_DYN_CAP` membership changes are
  honored), mirroring the batch path's population loop in
  `try_preopen_batch_plan()` (~lines 278-280). Companion to the R1 seam
  already implemented worker-side in `src/dp_fork/preopen_rematch.h` (a CLEAN
  file, edited directly): an immutable `std::unordered_set<int>
  excluded_agents` consulted at agent collection. Exclusion boundary (stated
  in the header comment): an excluded agent never receives a new/changed
  assignment; an excluded holder of an UNOPENED task keeps it and that task is
  withheld from the pool (never stolen), independent of `pickup_lock_dist`; an
  OPENED task keeps finishing per the existing cap policy; tasks released by
  non-excluded agents remain available to the active fleet. Default-empty set
  = byte-identical legacy behavior; with the cap off (`g_agent_cap == 0`,
  default) the populated set is always empty. Correctness only — no effect
  claim. No new knob: the existing `LORR_MAZE_PREOPEN_REMATCH` gate and cap
  knobs are reused (plan R1 "do not create a second cap knob").
- **RED->GREEN evidence (worker, 2026-07-16, clang++ std=c++17 standalone):**
  - RED: `tests/preopen_rematch_cap_test.cpp` failed to compile at HEAD seam
    (`no member named 'excluded_agents' in 'dp_fork::preopen::PreopenRematch'`,
    8 errors).
  - GREEN after the seam edit: cap test exit 0; unmodified
    `tests/preopen_rematch_test.cpp` exit 0 (legacy byte-identical half of the
    zero-change proof); unmodified `tests/preopen_batch_test.cpp` exit 0 (the
    WIP subclass's own same-named member hides the base seam, so the batch
    pipeline is unchanged); `preopen_rematch.h` standalone `-fsyntax-only`
    clean; the patched COPY of `TaskScheduler.cpp` compiles `-fsyntax-only`
    clean with `-Iinc -Isrc -Iatlas -Idefault_planner`.
- **Preconditions:**
  1. The pre-open batch WIP owner has handed off `src/TaskScheduler.cpp`.
  2. `git apply --check` passes against the then-current tree (verified at
     generation time on 2026-07-16).
- **Verification after apply:**
  - Compile + run `tests/preopen_rematch_cap_test.cpp` (standalone,
    `clang++/g++ -std=c++17 -I inc` + boost include) — must be GREEN.
  - Integrator registers the test in `CMakeLists.txt` (worker did not, per
    node rules) and re-runs the eval-equivalent `BUILD_TESTS=ON` build.
  - On a room-150/cap-100 run with the rematch gate ON: executor-reached
    active assigned count must never exceed the effective cap because of the
    rematch, and `numScheduleErrors == 0` (plan §4 R1 GREEN gate). Effect
    claims only via registered `lorrh ab` (node R2).
