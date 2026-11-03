---
name: lorr-submission-compliance
description: "🚨 READ BEFORE WRITING ANY LoRR CODE. Our code goes ONLY in src/{TaskScheduler,MAPFPlanner,Executor}.cpp — NEVER in default_planner/, which the evaluator OVERWRITES. Plus the traps that silently zero a submission, and the mandatory pre-submit gate."
metadata: 
  node_type: memory
  type: project
  originSessionId: b9b5c444-44a2-49dd-a9d8-247c85fe43b3
---

# 🚨 THE CARDINAL RULE

**Our code goes in `src/TaskScheduler.cpp` / `src/MAPFPlanner.cpp` / `src/Executor.cpp` (+ our own NEW files
under `src/`). NEVER in `default_planner/`.**

**Why:** `Evaluation_Environment.md` step 2 — *"**overwrite** the set of unmodifiable files from the
start-kit"*. `default_planner/*` (planner.cpp, scheduler.cpp, default_executor.cpp, pibt.cpp, const.h, …) is on
the **"in any track"** unmodifiable list, along with all `src/`+`inc/` system files. **Anything we write there
is DELETED before the build.** It also breaches official Rule 5.

`default_planner/` is the **reference/default implementation** — the fixed baseline every entrant runs.
"default" is literal. The near-empty forwarding shells in `src/` are the **answer sheet**; they are what we are
supposed to fill in.

## STATUS (13 Jul 2026, after the fix)
**MIGRATED. `default_planner/` is now byte-identical to the start-kit; all our code lives in `src/`:**
`src/our_planner.cpp` + `src/lacam.cpp` (RUN 1-7 planner), `src/our_scheduler.cpp` (RUN 8 auction, +210%),
wired in via `src/MAPFPlanner.cpp` → `our_plan` and `src/TaskScheduler.cpp` → `our_schedule_plan`.
Collision-avoidance: our copies' globals are `static`, entry points renamed `our_*`; the pristine
planner.cpp/scheduler.cpp still ship and compile but are never called. Behaviour verified unchanged
(paired A/B, within the ±0.8% noise floor, 0 errors). **The eval-sim gate now PASSES.**
Executor: `src/Executor.cpp` still forwards to the reference executor (E1 dead, E2 valueless — nothing to
migrate yet).

## What this cost us (13 Jul 2026) — do not repeat

RUN 1–7 planner (LaCAM, 4237 lines), RUN 8 scheduler (auction, +210%), RUN 9 executor — **ALL of it written
into `default_planner/`.** Consequence, *proven* by reconstructing the evaluation (copy repo → restore the 33
protected files from the pristine commit `357cd81` → run `compile.sh`):

> **The submission does not even BUILD.** `lacam.cpp` (our new file, unlisted ⇒ survives the overwrite) calls
> `lacam_gp_*` / `lacam_flow_*`, defined only in our *modified* `planner.cpp` (which is reverted) ⇒
> `undefined reference` ⇒ link error ⇒ **no `build/lifelong` ⇒ failed evaluation = ZERO**, not a degraded score.
> (`CMakeLists.txt:15` globs `default_planner/*.cpp`, so the orphan is still compiled and linked.)

**And we have never clicked "Start Evaluation" — 80+ iterations, zero real scores, delivery path never tested.**

## Per-track file map (`Prepare_Your_Submission.md:231/247/258` + `Evaluation_Environment.md`)

| Track | We MAY write | Additionally FORBIDDEN (on top of the any-track list) |
|---|---|---|
| **Scheduling** | `inc/TaskScheduler.h`, `src/TaskScheduler.cpp`, our own new files, `compile.sh`, `CMakeLists.txt`, `apt.txt`, `pip.txt` | `MAPFPlanner.*`, `Entry.*`, `Executor.*`, `inc/Plan.h` |
| **Execution** | `inc/Executor.h`, `src/Executor.cpp`, our own new files, build files | `MAPFPlanner.*`, `TaskScheduler.*`, `Entry.*`, `inc/Plan.h` |
| **Combined** | Planner + Scheduler + Executor files **and `Entry`** (no signature changes) | the any-track list |

**No standalone Planner track exists in 2026** (only Scheduling / Execution / Combined) ⇒ **the LaCAM planner
only pays off in Combined.** One git branch per track, each independently compliant (`Submission_Instruction.md`:
*"You can evaluate a specific branch… this allows for different algorithms or variant features"*).

**Legal:** NEW files under `src/` (CMake globs `src/*.cpp`; no CMake edit needed); **copying** the reference
implementation's code into our own file as a starting point (start-kit is MIT: "use, copy, modify"); **calling**
`DefaultPlanner::*` read-only from our files (the stock shells do exactly that).
**Never** place our files in `default_planner/` — the whole directory is protected, and that is what broke the build.

## Traps that silently zero or cripple a submission

1. **Env-var gates never fire.** The eval box sets **no** `LORR_*` variables ⇒ every `getenv`-gated feature runs
   at its **default**. A "promoted" feature that defaults to off simply **never runs**. **Hardcode the intended
   behaviour; never ship `getenv` as the switch.**
2. **`BUILD_TESTS` defaults ON**, and `compile.sh` builds *all* targets ⇒ **a failing test target fails the whole
   submission.**
3. **Rule 7 — no distorting the default components**, "*directly or indirectly through other modules, shared data
   structures, side effects*". Our `planner.cpp:508` did `env->start_states = rolled_states;` — **exactly this
   violation. Never mutate `env->*` to steer a default component.** Return results through the official API only.
4. **Execution-track staged-action validation is a CRASH, not a penalty.** *"predicted states must match the ending
   states of `staged_actions`, and the staged actions must remain a prefix of (previous staged + new plan),
   excluding waits."* Violation ⇒ uncaught `std::runtime_error` ⇒ `std::terminate` ⇒ **run dies = zero**. The
   `--disableStagedActionValidation` escape hatch is **Combined-only** — we never control the eval CLI.
5. **`assert()` is compiled out** at eval (`-DCMAKE_BUILD_TYPE=Release` ⇒ `NDEBUG`). Asserts protect nothing there.
6. Preprocess limit **30 min/map** (overrun ⇒ exit 124). Planning/executor limits are **soft** (overrun ⇒ forced
   wait ticks ⇒ score loss, not disqualification).

## 🔒 MANDATORY PRE-SUBMIT GATE (before EVERY evaluation request)

Reconstruct what the evaluator does, and prove the outcome:
1. Copy the repo to a scratch dir.
2. **Restore every "Unmodified File" from the pristine start-kit commit `357cd81`** (full list in
   `Evaluation_Environment.md`).
3. Run `compile.sh`. **Confirm `./build/lifelong` exists.**
4. Run the benchmark. **Confirm the score still reflects OUR algorithm** — if it collapses to stock numbers, our
   code is in the wrong place.

If any step fails, the submission is worthless no matter how good the algorithm looks locally.

## Untapped, and allowed
Eval box = **32 vCPU, 128 GB RAM, GPU A10G**, "full access to all machine resources". **Multithreading is allowed**
and we have never used it. RUN 6's own report named parallel incremental flow-guidance as the one remaining
order-of-magnitude lever — and it *requires* the eval box.

## Open questions — CONFIRM WITH ORGANIZERS (do not assume)
- **How is the track selected** — declared on the submission page, or inferred from the diff? (Decides the branch
  strategy.)
- Evaluation quotas / cooldowns.
- Doc contradiction: `Prepare_Your_Submission.md:304` says the `const.h` timing constants are tunable, but
  `default_planner/const.h` is on the **unmodifiable** list and is overwritten. Safe reading: **edits there are
  silently reverted — never tune in `const.h`.**

## Post-results obligations
Rule 3: source becomes **public** after results. Rule 4: choose an open license. ⇒ before the public release, add
our own license notice and **scrub `agent_state/`** (104 MB of internal strategy notes currently committed to the
submission repo).

Related: [[lorr-rules]], [[lorr-startkit-interface]], [[lorr-benchmark-fidelity]], [[lorr-progress]].
