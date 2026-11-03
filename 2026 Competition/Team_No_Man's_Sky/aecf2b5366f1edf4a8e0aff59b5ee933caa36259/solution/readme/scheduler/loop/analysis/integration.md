# Scheduler ↔ LoRR framework / STEP integration — analysis

Lens: framework / STEP integration. Goal: how `TOPK_HUNGARIAN_GREEDY` (+ lookahead)
plugs into the LoRR `BaseSystem` loop and `PlannerMode::STEP`, and where the
*integration layer* (not the assignment math) leaves throughput on the table.

All claims below are traced to code (`file:line`) or to a number parsed from
`solution/readme/scheduler/loop/lookahead_confirm_medians.csv` (median of 9
dummy-rep rows per scenario × pct, parsed with the embedded-comma-aware CSV
reader; `pct` from the `topk_hungarian_lookahead_pct=` token in the config label).

---

## 1. How the scheduler is actually wired in

### 1.1 Call site and ordering (NOT in the executor)

`Entry::compute` (`src/Entry.cpp:22-41`) is the single per-window entry point. It:

1. `scheduler->plan(time_limit, proposed_schedule)` (line 31) — runs the task scheduler;
2. `update_goal_locations(proposed_schedule)` (line 35) which does `env->curr_task_schedule = proposed_schedule` (line 47) and rebuilds `env->goal_locations`;
3. `planner->plan(time_limit, plan)` (line 39) — runs the path planner.

`TaskScheduler::plan` (`src/TaskScheduler.cpp:51-77`) forwards to
`straple::schedule_from_shared_env` → `bridge::detail::schedule_impl`
(`solution/src/scheduler/scheduler_dispatch.cpp:350`). **The scheduler runs only
here, on the planner thread.** The STEP executor path
(`next_command_step_planner` / `next_command_micro_planner` in
`executor_dispatch.cpp`) never calls the scheduler — a grep for
`schedule_from_shared_env` / `schedule_impl` in `solution/src/executor/` returns
zero hits. In `PlannerMode::STEP` the *planner* returns an empty plan
(`planner_dispatch.cpp:1165-1169`) and the executor re-solves paths every
`action_cost` ticks via the side-channel; **task→agent assignment is fully
decoupled from that per-tick re-planning.**

### 1.2 Budget split

`TaskScheduler::plan` gives the scheduler `time_limit/2 - SCHEDULER_TIMELIMIT_TOLERANCE`
(`TaskScheduler.cpp:55`). Inside `schedule_impl`, that half is split again:
`sync_hm_targets` gets `time_limit_ms/2` (`scheduler_dispatch.cpp:387`), the
matching gets the rest. So on the planner thread the scheduler nominally owns
~half the window; in STEP that thread does nothing else, so the matching is
effectively free up to the budget — but it still races `sync_hm_targets` for the
first half.

### 1.3 Cadence — once per plan window, not per tick

`scheduler.dispatch.calls ≈ steps / ⌈plan_budget_ms / 100⌉` is confirmed exactly
in data (`action_time`=100ms; `driver.cpp:240` `ticks_per_call = (plan_comm_limit+99)/100`):

| scenario | agents | plan_budget | action_cost | sched calls / 10000 ticks | ticks between sched runs |
|---|--:|--:|--:|--:|--:|
| rand-A | 1500 | 250 | 5 | 3334 | ~3 |
| rand-C | 1500 | 900 | 3 | 1112 | ~9 |
| rand-D | 1500 | 5000 | 5 | 200 | **~50** |
| maze-A | 50 | 3000 | 10 | 334 | ~30 |
| room-A | 200 | 600 | 3 | 1667 | ~6 |

The scheduler cadence is governed by `plan_budget_ms`, and `action_cost` (how
often the STEP executor re-plans paths) is *independent*. On large-budget cells
(rand-D `pb=5000`) **a task that frees at tick t can wait up to ~50 ticks before
the scheduler even looks at it** — a structural assignment latency that the
per-tick executor cannot fix.

### 1.4 Fresh instance every window — no persisted state

`make_scheduler` builds a brand-new `TopkHungarianGreedyScheduler` on every call
(`scheduler_dispatch.cpp:323-339`); the base-class comment
(`scheduler.hpp:14-18`, `scheduler_dispatch.cpp:320-322`) makes this an explicit
design rule ("inter-tick state … must stay inactive, exactly as per-tick
construction in the old bridge"). Every member (`desires`, `task_to_robot`,
`lookahead_pool`, `dp`, …; `topk_hungarian_greedy_scheduler.hpp:110-148`) is
re-allocated and recomputed from `env` each window. The only `static` in the
file is the `LORR_SCHED_ANYTIME_HUNGARIAN` flag cache (`...cpp:584`). **There is
no reservation store, no warm-start, no carry-over of lookahead claims.**

---

## 2. The one-task-per-agent constraint and the validate rules

`Task` (`inc/Tasks.h:4-63`) carries the *whole* errand chain in `locations` with a
single cursor `idx_next_loc`; `SharedEnvironment::curr_task_schedule` is
`agent_id → task_id` (one int per agent, `inc/SharedEnv.h:39`). There is no slot
for a *next* task. `validate_task_assignment` (`src/TaskManager.cpp:14-68`)
enforces, per agent, exactly one task and these rules:

- assignment must be an **ongoing** task or it is reset to -1 (line 29-35);
- a task may appear **once** across all agents (line 38-43);
- if the agent **already opened** its current task (`idx_next_loc > 0`) it is
  force-kept on that task (line 46-51);
- a task **opened by another** agent cannot be taken (line 54-59).

So the framework hard-limits us to one *committed* task per agent, and only
permits re-assignment while `idx_next_loc == 0` (the agent has not yet reached
the first waypoint). This is exactly the TPTS "swap only un-picked-up tasks"
rule from the MAPD literature (Ma et al.; see §6).

**Could a real next-task QUEUE be persisted?** Not through the framework: there
is no second-task field, and `set_task_assignment` clears every task's
`agent_assigned` to -1 each window and re-derives it from the single-int vector
(`TaskManager.cpp:93-111`). A "queue" can therefore only live on *our* side
(scheduler/bridge state), and committing it is a no-op until the head task
finishes and the queue head is written into `curr_task_schedule` next window.
That is precisely what `QUEUE_DEPTH≥2` pre-claim tries to approximate inside one
window — and it loses (-3…-8% net, `lookahead_FINAL.md:33`) because the
reservation is thrown away every window (§1.4) and re-derived against a moved
fleet, so chains thrash instead of sticking.

---

## 3. The `is_taken` / `SCHEDULER_ENABLE_REASSIGN` / Manhattan≤2 policy

`SCHEDULER_ENABLE_REASSIGN=1` is compiled in (CMake option defaults **ON**,
`CMakeLists.txt:312-314`), so the active branch is `scheduler_dispatch.cpp:127-151`:
a task whose owner has `idx_next_loc==0` is `is_taken` only if the owner is within
**Manhattan ≤ 2** of the first waypoint; otherwise it goes into `free_tasks` and a
different free robot may take it.

### 3.1 The policy is a no-op at the system level — measured

`scheduler.reassignment_rate = 0.0000` on **every scenario and every pct** in the
confirm sweep (maze-A/B, rand-A/B/C/D, room-A/B, all simple-*, all tunnel-*).
That metric (`src/motion_metrics.cpp:310-333,400-402`) counts real→real
transitions in `actualSchedule` with no idle gap — i.e. an agent dropping task T
for a different task T′ without going idle. **It is identically zero**: no agent
ever has its in-flight assignment preempted. The Manhattan≤2 machinery
(`scheduler_dispatch.cpp:132-151`) exists, compiles, and runs, but in practice
free robots get the free tasks and busy robots keep theirs — reassignment is
emergently disabled by the surrounding write-back (§4). The detailed per-task
debug branch and the threshold-tuning comment (`...cpp:143-147`) describe a
behaviour the data says does not materialise.

Two readings, both worth a follow-up: (a) `idx_next_loc==0 && far` tasks are rare
because the planner opens tasks fast (the agent is usually already ≤2 from wp0 by
the next window), or (b) the `prepare_robots_and_task_pool` override (§4) re-fixes
the owner before the matcher can move the task. Either way the flag is currently
dead weight and the `#ifdef`/Manhattan comment is misleading vs. observed
behaviour (a code-vs-comment discrepancy — comment claims it "blocks useful
reassignments", data shows it blocks *all* of them, including the ones it was
meant to allow).

### 3.2 Double bookkeeping of `is_taken`

`build_straple_task_pool` computes `is_taken` per the Manhattan policy
(`...cpp:101-162`), then `prepare_robots_and_task_pool` *unconditionally* re-marks
every task referenced by `curr_task_schedule` as `is_taken=true` and pins
`agent_assigned` (`...cpp:228-242`). So whatever the Manhattan branch decided is
overwritten for any task that is currently in the schedule vector. The only tasks
that can stay free-with-owner are ones whose owner's `curr_task_schedule` entry is
**not** that task — which, given `set_task_assignment` keeps them in sync, is
essentially never. This is the concrete mechanism behind the measured
`reassignment_rate=0` and explains why §3.1(b) is the likely cause.

---

## 4. Selective write-back — robust, but with one latent gap

`schedule_impl` writes back only entries the scheduler *changed* vs. the input
snapshot (`scheduler_dispatch.cpp:399-408`):

```
input_task_id = env->curr_task_schedule[i]            // snapshot at sync time
output_task_id = result.proposed_schedule[i]
if (input_task_id != output_task_id) proposed_schedule[i] = output_task_id;
```

This defends a real data race (documented `...cpp:392-398`): `proposed_schedule`
is shared with the main `BaseSystem::simulate` thread, which, *while the planner
thread runs*, calls `task_manager.update_tasks` every tick
(`CompetitionSystem.cpp:263`) → `check_finished_tasks` sets
`proposed_schedule[finished_agent] = -1` (`TaskManager.cpp:213-220`). A full
overwrite would resurrect a just-finished task → "task already finished" in
validate. Skipping unchanged entries preserves the main thread's -1.

Threading facts that make this sound (verified):

- `env->task_pool` is a **stable snapshot** during the planner run: it is rewritten
  only by `sync_shared_env` (`TaskManager.cpp:170-178`) which runs on the main
  thread *before* launching the planner (`CompetitionSystem.cpp:241-246`).
  `check_finished_tasks` mutates `ongoing_tasks` (the source), not the copy. So the
  matcher reads a consistent task set; only `proposed_schedule` is concurrently
  mutated.
- The scheduler reads `env->curr_task_schedule` (= `current_assignment` from the
  pre-launch sync, `TaskManager.cpp:175`) as `input_task_id`. Same vector the
  write-back diffs against. Consistent.

### 4.1 Latent gap: a *changed* entry can clobber a concurrent finish

The diff key is `input != output`. Consider agent `i` whose snapshot task is A,
which the scheduler **re-assigns to B** (output=B). The write-back writes
`proposed_schedule[i] = B`. But if the main thread, mid-run, finished A and set
`proposed_schedule[i] = -1` *and* (next ticks) the agent had already been handed a
new task by an earlier accepted schedule, the write of B is based on a stale view.
In practice §3.1 shows re-assignment never fires (output almost always == input),
so this path is currently inert — but it is the one case the selective-write-back
does **not** guard, and it would activate the moment reassignment becomes
effective (e.g. if §3 is "fixed"). Validate will catch the worst cases
(`TaskManager.cpp:29-59`) by resetting to -1 or to `current_assignment`, so it is a
*lost-throughput / churn* risk, not a crash. Confidence this is currently dormant:
high (reassignment_rate=0). Confidence it would bite if reassignment is enabled:
moderate — needs a targeted test.

### 4.2 First-tick skip

`schedule_impl` skips the custom scheduler on the very first process call
(`...cpp:378-380`, `skip_first_tick`) and returns the base schedule, to keep the
initial plan inside `initial_plan_time_limit` (rationale `...cpp:362-377`). One
window of default assignment at t=0; negligible over 10000 ticks but worth knowing
when reading early-tick logs.

---

## 5. Integration-level improvement opportunities (concrete)

Ranked by expected throughput impact × portability, grounded in the data above.

### 5.1 Decouple scheduler cadence from `plan_budget_ms` (assignment latency)

**Problem.** §1.3: on large-budget cells the scheduler runs as rarely as once per
~50 ticks (rand-D), yet `avg_service_ticks` is 1500+ there and the per-tick STEP
executor cannot re-assign. Freed agents idle (or coast on stale `-1`) until the
next window. **Idea.** Run the assignment pass on the *executor* step-boundary
cadence for the **free-agent delta only** (newly-freed agents + currently-`-1`
agents), reusing `bridge::TaskDataCache` (already populated for the executor,
`planner_dispatch.cpp:1123-1129`; consumed in `executor_dispatch.cpp:2746-2779`).
The expensive global Hungarian stays on the plan-window cadence; the cheap "match
the handful of new free agents to nearest free tasks" runs every `action_cost`.
This is a greedy *incremental* assignment between full re-solves (CENTRAL-style
staged assignment, §6). Cost is tiny: `idle_agent_share` ≤ 10% and free agents
~50/10000, so the delta set is small. **Caveat:** writing assignments from the
executor side needs a commit path — currently only `set_task_assignment` (main
thread) commits, so this likely surfaces as *staged* desires that the next
plan-window write-back ratifies. Reversible behind a flag; default-off.
Expected: shrinks `avg_service_ticks` on high-`pb` cells (rand-D, maze-A, room-B),
where lookahead is currently flat (rand-D pct20 ≈ pct0: 8357 vs 8344).

### 5.2 Make `SCHEDULER_ENABLE_REASSIGN` actually reach the matcher, or retire it

**Problem.** §3: the Manhattan≤2 reassignment branch is overwritten by the
`prepare_robots_and_task_pool` pin (`...cpp:228-242`), so `reassignment_rate=0`
everywhere and the flag is dead. **Idea A (make it work):** in
`prepare_robots_and_task_pool`, do **not** force `is_taken=true` for a scheduled
task whose owner has `idx_next_loc==0` and Manhattan>2 — let `build_straple_task_pool`'s
decision stand. Then a closer free robot can grab it (regret-style swap). Pair
with §4.1 hardening of the write-back. **Idea B (retire):** if a test confirms it
stays at zero impact even when unpinned, delete the branch and the misleading
comment (`...cpp:101-162`) — it is pure complexity. Either outcome is a net win
(throughput or simplicity). This needs a run to decide; my prior (from
`reassignment_rate=0` being uniform and `idle_agent_share` low) is that the upside
is small on these maps but the *cleanup* is real.

### 5.3 Persist lookahead claims across windows as a soft prior (not a hard reservation)

**Problem.** §1.4 + §2: claims are recomputed from scratch each window; the
"claimed task sticks because the busy agent stays the nearest as its remaining
path shrinks" is purely emergent and fragile (it is exactly why `QUEUE_DEPTH≥2`,
which over-commits chains, loses). **Idea.** Keep a tiny persistent map
`task_id → (claimer_agent, claim_tick)` in a `static` store guarded like the
metrics slot (the codebase already accepts a serialized static accumulator,
`scheduler_dispatch.cpp:255-270`). Use it only as a **cost bonus** in `get_dist`
for the remembered claimer (a small negative offset), never as a hard exclusion,
and expire entries when the task leaves the pool or `claim_tick` is too old. This
turns the emergent stickiness into an explicit, bounded prior without violating
the one-task-per-agent commit rule (nothing is written to the framework until the
claimer frees). **Hard constraint to respect:** the repo memory forbids
warm-start / horizon-memory for the *planner* (MSEPIBTX). This is a *scheduler*
cost-prior, default-off, reversible, and does not seed planner paths — but it must
be framed and flagged as such and validated as a strict A/B, because it is
adjacent to that prohibition. Confidence it helps: low-moderate (the
single-window joint lookahead already captures most of the gain: +5.6% agg);
worth one experiment, easy to abandon.

### 5.4 Spend the STEP planner-thread idle budget on assignment quality

**Problem.** §1.1-1.2: in STEP the planner thread is otherwise idle, yet the
matcher's `solve_ms` is small (rand-A pct0 ≈2.5ms of a 125ms half-budget) and the
Hungarian is anytime-truncated (`...cpp:462-469`). The lookahead solve cost
(rand-A 2.5→16.7ms at pct20, rand-C 3.8→17.2ms) is well within budget. **Idea.**
On STEP/SYNC_STEP, raise the matching budget (or `k_topk`, or the lookahead `pct`
specifically for STEP) since the time is free — the global submission `pct` is one
number, but the data shows fulfill wants `pct~5-10` while cross-map wants `pct~20`
(`lookahead_FINAL.md:38-43`). Gating `pct` by map-type pattern (`*_RANDOM_ONLY`
style, per repo convention) lets fulfill keep a smaller K while maze-A/B+room-A/B+rand-A/B/C/D/maze keep 20.
This is config-only, fully reversible. Expected: recover the −1.4% fulfill-A
regression without losing the cross-map +5.6%.

### 5.5 Avoid the double `is_taken` pass / redundant `agent_assigned` churn

**Minor / cleanliness.** `update()` (`topk_hungarian_greedy_scheduler.cpp:361-371`)
*clears* `agent_assigned` for every non-taken task (resetting the pin that
`prepare_robots_and_task_pool` just set at `...cpp:240-241`), then re-derives
free/fixed sets. The pin→clear→re-derive round-trip is redundant work proportional
to `|task_pool|` (~5000) every window. Folding the `is_taken`/owner decision into a
single pass would cut a few hundred µs/window on maze-A/B+room-A/B+rand-A/B/C/D; not a throughput driver
but removes a confusing data-flow (two places decide `is_taken`, one undoes the
other). Confidence it is redundant: high (traced both writes); confidence it
matters for time: low.

---

## 6. Literature framing (integration angle)

- **RHCR / Windowed MAPF** (Li et al.): a Windowed MAPF episode *can* assign an
  agent a **sequence** of goals and only resolves collisions for the first `w`
  steps. LoRR's framework is the opposite on the assignment side — `curr_task_schedule`
  is strictly one task per agent (`SharedEnv.h:39`), so the "queue" must live in our
  layer (§2). This is the structural reason a persisted next-task queue cannot be
  pushed to the framework, only emulated. (arxiv 2005.07371; icaps24e LoRR design.)
- **CENTRAL** (Ma et al. 2017): Hungarian on travel-time estimates *then* MAPF,
  with new-task agents and free agents handled separately — directly motivates §5.1
  (cheap incremental assignment of the free-agent delta between full re-solves).
- **TPTS** (token passing with task swaps): swap only tasks not yet picked up —
  this is exactly the `idx_next_loc==0` rule in `validate_task_assignment`
  (`TaskManager.cpp:46-59`); our Manhattan≤2 policy is a (currently inert, §3) TPTS
  variant.
- **RMCA / regret + LNS, anytime, warm-started** (Chen et al. 2021): improve an
  initial assignment within the runtime budget. Relevant to §5.3/§5.4 (spend the
  free STEP budget), but the warm-start across windows must be a *soft* scheduler
  prior, not a planner seed, to stay clear of the repo's no-warm-start rule.
- **Flow-based assignment** (2508.05890): "agents delivering items will not be
  reassigned — this estimate is stable." Validates the lookahead design choice of
  *not* writing busy-robot claims to the framework; the busy agent's path estimate
  stays stable, exactly as the lookahead offset assumes.

Sources: arxiv 2404.16162, 2005.07371, 2508.05890, 2605.07835, 2208.01223;
idm-lab icaps24e LoRR design; idm-lab aamas19a (CENTRAL).

---

## 7. Summary

The scheduler is cleanly decoupled from STEP: it runs once per **plan window** on
the planner thread (cadence `steps/⌈pb/100⌉`, verified in data), reads a stable
`task_pool` snapshot, and writes back only changed entries to dodge the
finished-task race (sound, with one dormant gap §4.1). The framework hard-limits
one committed task per agent (`SharedEnv.h:39`, `TaskManager.cpp:14-68`), so a real
persisted queue is impossible to push downstream — only emulatable in our layer,
and the fresh-instance-per-window design (`scheduler.hpp:14-18`) means even our
lookahead claims evaporate each window. The biggest integration levers are: run a
cheap incremental free-agent match at executor cadence on high-budget cells
(§5.1), and either make the dead reassignment policy reach the matcher or retire it
(§5.2, `reassignment_rate=0` everywhere). Persisting claims as a soft cost prior
(§5.3) and spending the free STEP budget via map-gated `pct` (§5.4) are smaller,
reversible bets.
