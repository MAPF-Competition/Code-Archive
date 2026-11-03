# PlanViz 4-case review correction plan

## 0. Status and decision

This document audits the claims made about the random, Boston, maze, and room
screenshots against the current source tree and the available run artifacts. It is an
implementation plan, not an effect claim. No planner behavior is approved for shipping
by this audit.

The previous review is **partly correct but not reliable as a whole**:

- the initial-assignment timestamp defect is real;
- Boston's initial greedy assignment really leaves a strictly better legal pair swap;
- the concrete random agent-281 explanation, the maze/OP5 explanation, the claim that
  schedule errors are harmless, and the room remediation priority are wrong or
  materially incomplete;
- the four 3000-tick files in `results/latest` do not share a trustworthy manifest with
  `results/latest/meta.json`, so they may be used for event reconstruction but not for a
  causal performance verdict.

Implementation must follow `AGENTS.md`: one node is one change, RED before GREEN, new
mechanisms default-OFF behind one gate, four-point knob wiring, and effect claims only
through registered `lorrh ab` evidence. Protected framework, `Makefile`, eval scripts,
and harness changes are owner actions, not worker edits.

## 1. Evidence boundary and provenance finding

Current checkout:

- HEAD is `e82e0fe`; the worktree already contains unrelated pre-open batch WIP.
- `results/latest/meta.json` describes a dirty, local, 1000-tick, Boston-only smoke run
  created at 16:49.
- the four inspected JSONs were written around 21:15, have 3000 ticks, and their logs
  start with `[BUILD] stamp=unknown-20260716T111414Z`.
- therefore `meta.json` is not the manifest for these four JSON/log pairs.

The local PlanViz targets select the newest matching JSON by filename glob. The remote
city/maze/room targets only fetch `results/latest`; they do not create fresh runs. This
allows a mixed `latest` directory to look authoritative.

Image identity also matters:

| image | actual visual identity | consequence |
|---|---|---|
| Image 1 | room-64 (partition walls, at most 150 agent IDs) | it is not evidence for random-400 |
| Image 2 / 5 | Boston city | usable for the 425/89/728 question |
| Image 3 | maze-32 | usable only when aligned with task events at tick 500 |
| Image 4 | external estimate table | not runtime proof of a map signature or active knob |

Until provenance node P0 is complete, the numerical reconstruction below is
**descriptive evidence for these files**, not an AB result.

## 2. Review verdict by claim

| prior claim | verdict | corrected finding |
|---|---|---|
| random looks unassigned because the first timestamp is garbage | confirmed with qualification | random has 400/400 invalid first timestamps, but Image 1 is room and only 392/400 agents are actually assigned at tick 200 |
| all 400 random agents are working | overstated | corrected schedule shows 392 assigned at tick 200; short handoff gaps remain |
| random agent 281 should be swappable at tick 332 | false for this case | task 406 was opened at tick 306; `idx_next_loc==1`, so the framework legally locks it |
| ATPP is mostly inert because `env->curr_timestep` is dead | directionally correct, incomplete | the clock is dead, but the lag formula also mixes ticks with cell distances and compares full-chain `h0` with pickup-only `remaining` |
| use roughly 80% of random agents and park the rest at the edge | unproved | random-400 ships cap 0; peripheral dwell exists but is OFF; only high-density random proxies justify a future cap ladder |
| Boston permanently falls back to Manhattan | false | Boston is below the 90k-cell threshold, so pickup scoring uses lazy exact BFS; Manhattan is still used for TOP-K filtering and cold internal-chain cost |
| Boston 89/425 assignment is visibly suboptimal | confirmed | exact BFS pair cost is 68 now and 58 after swapping, a legal gain of 10 at tick 15 |
| maze agent 11 demonstrates a large wasteful loop caused by one-step PIBT | not established | tick 500 is exactly the first-waypoint completion; there are no revisited cells from tick 400 to 600 |
| OP5 is the correct fix for the maze screenshot | unsupported | a short post-switch overshoot exists, but OP5 lacks complete four-point wiring and no F7 AB verdict was found; prior macro-op evidence is strongly adverse |
| `task already finished` errors are harmless because TaskManager repairs them | false | validation writes `-1`; in these files every matched repair leaves the agent unassigned for the full 10-tick scheduler cadence |
| room should next get least-queued-door pricing | wrong priority | the run first violates cap=100, activates all 150 agents, and publishes stale finished-task assignments |
| hidden room signatures still miss the 64x64 gate | stale/false at HEAD | `e82e0fe` already generalized the signature to 4k..20k cells, though it lacks a committed characterization test in that change |

## 3. Reconstructed facts

### 3.1 Common timestamp and PlanViz defects

`TaskManager::curr_timestep` is not initialized by its constructor.
`set_task_assignment(..., timestep)` ignores its `timestep` argument and records both
planner and actual schedules using the member. Initial assignment happens before
`update_tasks` initializes that member.

Observed first actual-schedule timestamps:

| map | invalid first timestamps | shared first value |
|---|---:|---:|
| random | 400/400 | 926157361 |
| Boston | 600/600 | 909129004 |
| maze | 0/40 | 0 by accident, still undefined behavior |
| room | 150/150 | 1020054736 |

PlanViz drops any assignment with `assign_tstep > end_tstep` and drops `-1`, so the
initial arrows disappear silently. On random at tick 200, the raw PlanViz interpretation
shows 60 assigned agents; correcting only the impossible first timestamp to zero shows
392.

The plot labelled `Throughput` is cumulative completions divided by elapsed time, not a
sliding rate. A descending curve after an initial burst means the cumulative average is
settling; it does not by itself prove a growing gridlock. `Instant` or fixed-width window
counts must be used for time-local diagnosis.

### 3.2 Random: agent 281 and reassignment semantics

Agent 281's schedule assigns task 406 at tick 270. It reaches task 406's first waypoint
at tick 306. At tick 332:

- current next waypoint index is 1 of 4;
- exact BFS distance to that waypoint is 20, Manhattan is 18;
- several other agents are closer, but the task is already opened;
- `TaskManager::validate_task_assignment` requires an agent with an opened task to keep
  the same task and forbids another agent from taking it.

Therefore the concrete non-swap is legal and intentional. The closest-agent picture
cannot establish a valid swap after tick 306.

The existing ATPP path does have three independent semantic faults:

1. assignment time and current time use `env->curr_timestep`, which this framework does
   not advance across scheduler calls;
2. elapsed time is in simulator ticks, while `h0`/`remaining` are grid-distance cells
   (`agentMaxCounter==3` here), so a naive clock-only fix would mark normal motion late;
3. `h0` includes pickup plus every internal errand leg, but `remaining` includes only the
   current pickup leg, creating a large negative bias for multi-stop tasks.

The worst-10 / minimum-lag-8 / five-free-task local matrix is an additional coverage
limit, but it is downstream of those correctness defects.

For fleet throttling, the public random-400 run has cap 0 and historically reaches full
utilization. Existing data shows a density reversal only at larger random proxies
(roughly 800 better than 1500); it does not validate an 80% pin for 400 agents. Also,
`idle_dwell` is present but OFF, so capped agents normally stay at spawn rather than
moving to peripheral dwell cells.

### 3.3 Boston: exact pair regret, hybrid distance, and no swap

At tick 15:

| quantity | value |
|---|---:|
| agent 425 to its task 728 pickup | exact 19, Manhattan 19 |
| agent 89 to task 728 pickup | exact 9, Manhattan 9 |
| agent 89 to its own task 390 pickup | exact 49, Manhattan 31 |
| current exact pair pickup cost | 19 + 49 = 68 |
| swapped exact pair pickup cost | 49 + 9 = 58 |
| strict gain | 10 |

Both tasks are unopened, so this is a legal pair swap. The user's local observation is
correct even under exact BFS.

The initial assignment is not globally optimized. With more than 100 free agents, the
custom scheduler iterates an `unordered_set` of agents, retains each agent's Manhattan
TOP-16 tasks, then greedily consumes one task. Boston has 65,536 cells, so `fast_dist`
uses lazy exact `get_h` for the pickup. The log says full BFS warm-up was skipped, and
the task-internal leg is therefore still priced by Manhattan. The real model is hybrid:

```text
arbitrary agent order
  -> Manhattan TOP-16 candidate truncation
  -> exact lazy-BFS pickup + Manhattan internal chain
  -> irreversible greedy consume
```

The ordinary ATPP pass does not repair this pair: the dead clock, tick/cell mismatch,
and full-chain-versus-pickup mismatch keep both agents out of a meaningful lagger set.
Even a corrected lag detector would not automatically fix a normally progressing but
globally poor initial pairing; initial/pre-open matching is a separate mechanism.

### 3.4 Maze: event-aligned interpretation

Agent 11 reaches task 72's first waypoint `(20,24)` at exactly tick 500. PlanViz then
switches the teal line immediately to the second waypoint `(19,2)`, whose exact distance
is 33 although Manhattan is 23. The long line is the new errand, not the route just
traversed.

From tick 400 to 600, reconstructed execution has:

- 50 cell transitions and 51 distinct cells: zero cell revisits;
- action ticks `F=149, R=6, C=15, W=30`;
- distance to the first waypoint falls from 23 to 0 before tick 500;
- after the switch, exact distance temporarily rises from 33 to 38 by tick 520, then
  falls to 18 by tick 600; task 72 completes at tick 675.

Thus there is a small, real post-switch overshoot to diagnose, but not the large loop
claimed in the review. Its shape is consistent with a stale staged suffix or a
reservation/congestion choice; this screenshot alone cannot distinguish them.

The current tree contains an OP5 gate and engine, but it is absent from the scheduler
knob banner, `verify_knobs.py`, and `bench.sh` passthrough, and the inspected logs contain
no OP5 engagement token. No registered F7 same-binary AB verdict was found. OP5 must not
be presented as the proven remedy for this event.

### 3.5 Schedule-generation race is harmful

The maze file has 338 schedule errors: 336 finished-task errors and two opened-task
conflicts. The room file has 390: 389 finished-task errors and one opened-task conflict.
For errors that can be matched to actual-schedule repair:

| map | matched `-1` repairs | gap histogram | lost assigned agent-ticks |
|---|---:|---|---:|
| maze | 337 | 337 x 10 ticks | 3370 |
| room | 389 | 389 x 10 ticks | 3890 |

The planner computes against a snapshot while tasks can finish before the proposed
schedule is applied. Validation correctly rejects the stale task, but the next scheduler
publication is ten ticks later. This is a generation/publication contract defect, not a
benign log cosmetic.

### 3.6 Room: cap bypass precedes door optimization

The room log proves `cap=100` and `preopen_rematch=on`. The normal scheduler prunes
capped free agents, but legacy `PreopenRematch::collect_reoptimizable_agents` adds every
free agent and has no cap exclusion. It therefore assigns tasks back to IDs 100..149.

At tick 500, after correcting the first timestamp:

- 150/150 agents are assigned, not 100;
- PlanViz shows only 104 because of the timestamp defect;
- agents 100..149 executed 10,409 forward ticks, 2,996 rotation ticks, and 11,595 wait
  ticks during ticks 0..500;
- total waiting agents grow from 70 at tick 500 to 92 at tick 2000 in this run.

The current uncommitted pre-open batch WIP already has an `excluded_agents` seam for
capped agents. The legacy default-on room rematch does not. Do not duplicate or overwrite
that WIP; either share the exclusion contract after its owner finishes or keep the legacy
room path OFF.

The room signature was generalized at HEAD, so signature work is not the immediate
fix. Nor is scheduler-side "least queued door" sufficiently specified: the scheduler
chooses an agent/task pair, while the route planner chooses a door. Prior room evidence
also shows distance-global assignment and several door/occupancy penalties losing.

## 4. Correct implementation order

Each item below is an independent node and must be committed/evaluated separately.

### P0 — provenance-sealed PlanViz input (owner action)

**Change:** make visualization select an explicit run directory/artifact manifest and
fail closed when JSON, log, build stamp, problem, tick count, and metadata do not match.
Do not choose by newest filename alone.

**RED:** a fixture with a Boston `meta.json` plus newer room/random JSONs must be rejected;
`[BUILD] stamp=unknown` must not pass the effect-evidence path.

**GREEN:** the selected JSON/log pair has one run ID, one binary stamp, registered
instance identity, and matching hashes. Fetch-only viewing remains possible but is
labelled stale/non-causal.

**Ownership:** likely protected `Makefile`/run tooling; owner applies. Reuse the active
handoff's G0k canonical-provenance rules rather than inventing a second contract.

### T0 — TaskManager schedule timestamp contract (owner action)

**Change:** initialize the member and record with the explicit `timestep` argument passed
to `set_task_assignment`; make initial assignment deterministically tick 0.

**RED:** construct a `TaskManager`, apply the first schedule before `update_tasks`, and
assert both planner/actual schedule timestamps are 0 across repeated/ASan/UBSan runs.

**GREEN:** all first timestamps lie in `[0,makespan]`; no consumer-side inference is
needed.

**Ownership:** `inc/TaskManager.h` and `src/TaskManager.cpp` are protected framework
files. A worker must not implement this node.

### V0 — PlanViz strict schedule validation

**Change:** reject or prominently warn on negative/out-of-range/non-monotone schedule
timestamps instead of silently dropping them. A legacy repair mode, if retained, must be
explicit and visually watermarked; it must never be used for effect evidence.

**RED:** fixtures for garbage first time, non-monotone time, duplicate time, and valid
tick-zero schedules.

**GREEN:** strict mode cannot render the three corrupted files as if they were complete.
The throughput popup also names the series "cumulative average" in the primary label.

### G0 — generation-safe schedule publication (owner action)

**Change:** stamp scheduler proposals with source tick plus task/assignment generation.
At apply time, merge a completion-during-window patch into a fresh accepted-assignment
snapshot or reject the stale per-agent entry without clobbering a newly freed agent for
the whole cadence. Reuse the Atlas `SchedulePatch`/identity pattern conceptually.

**RED:** a real-thread integration fixture completes a task after snapshot capture but
before publication. The stale task must never reach `TaskManager`, and the agent must be
eligible in the next accepted schedule without a 10-tick `-1` hole.

**GREEN:** maze and room report zero schedule errors and zero stale-generation repairs
on a clean 3000-tick run.

**Ownership:** the necessary apply-time bridge is protected framework territory. A
worker may add a default-OFF diagnostic in allowed code, but not patch the bridge.

### R0 — restore unproved pre-open map defaults to OFF

**Change:** independently demote legacy maze/room pre-open rematch map defaults to OFF
until G0 and the per-map AB gates pass. The existing env gate remains the experiment arm.

**RED:** map/signature tests show unset -> OFF, explicit on -> ON, explicit off -> OFF for
public and generalized hidden-room fixtures.

**GREEN:** the pinned baseline again has zero unexpected rematch engagement. This node
does not claim a throughput win.

**Coordination:** `src/TaskScheduler.cpp` is currently modified by another WIP. Do not
edit it until that owner hands off or provides a non-overlapping seam.

### R1 — cap-safe legacy pre-open rematch

**Change:** give legacy `PreopenRematch` the same immutable excluded-agent contract as
the batch path. Free capped agents are excluded; an already working agent may finish
according to the existing cap policy; released tasks remain available to active agents.

**RED:** room-150/cap-100 fixtures for initial free fleet, working-then-capped, dynamic
mask, deadline abort, and ledger conservation. Assert no ID 100..149 receives a new task.

**GREEN:** executor-reached telemetry proves active assigned count never exceeds the
effective cap because of rematch, and task/free-agent ledgers close.

**Gate:** reuse the pre-open rematch gate; do not create a second cap knob.

### A0 — dimensionally correct reassignment-v2

**Change:** add a default-OFF reassignment-v2 mode whose lag is one coherent ETA quantity:
real `system_timestep`, distance converted to tick units using the action model, and the
same remaining-chain scope at assignment and observation. Do not silently change the
default-on legacy ATPP path before an AB verdict.

**RED:** pure tests must cover normal progress (lag near zero), wait/delay (positive
lag), moving away, multi-stop tail cancellation, `agentMaxCounter=3`, opened-task lock,
and deterministic worst-K selection.

**GREEN:** the lagger set changes for the intended reason; an engagement counter reports
eligible, selected, legal-swap, accepted, and executor-survived changes separately.

**Four-point:** one gate/banner token, `verify_knobs.py`, Docker passthrough, and
unset/on/off test. Protected pieces are owner actions.

### C0 — Boston pre-open exact rematch screen

**Change:** do not add another global Hungarian implementation. Finish/audit the existing
default-OFF pre-open batch WIP as the Boston candidate only after its owner hands it off.
The Boston path must preserve exact pickup distance through candidate generation, honor
cap exclusions, be deadline-atomic, and bound churn.

**RED:** a reduced 425/89/728 fixture must retain the beneficial pair and reduce exact
pair cost from 68 to 58. Also test Manhattan TOP-K adversaries, deterministic tie order,
opened-task exclusion, and OFF-path identity.

**GREEN:** initial/pre-open assignment regret falls on the registered Boston trace while
schedule errors remain zero. Planner guide rebuild/churn and task throughput are both
reported; lower assignment cost alone is not a ship result.

**Effect gate:** same binary, explicit OFF/ON arms, registered ABBA order, 95% CI and sign
test through `lorrh ab`. Pin Boston only if the per-map throughput gate wins.

### M0 — event-aligned path diagnosis, not OP5

**Change:** add a PlanViz/event diagnostic that shows current task ID, waypoint cursor,
goal-change tick, exact-distance delta, and the executor-reached action suffix around a
selected agent. This is an observation node, not a planner mechanism.

**RED:** the agent-11 fixture must mark tick 500 as `waypoint 0 -> 1`, distinguish the
pre-switch path from the new straight overlay, and report the 33 -> 38 -> 18 distance
sequence.

**Decision:** if the suffix is stale, G0 owns the correction. If it is generation-fresh,
register a separate reservation/path-choice hypothesis. Do not revive turn penalties,
errand-lookthrough, assignment lookahead, or OP5 from this screenshot alone.

### O0 — OP5 compliance gate (parked, optional owner action)

This is not on the critical path for the four observations. If the human owner chooses
to continue OP5 independently, first complete its missing four-point banner/verification/
passthrough coverage, then run the existing F7 engagement and AB gates. A planner-side
`[OP5]` counter is insufficient: staged/executed actions must prove executor reach.

### R2 — room rematch verdict under the restored cap

After G0, R0, and R1 are green, compare legacy/batch pre-open rematch OFF versus exactly
one ON mechanism with cap=100 held constant. Required hard gates:

- active assigned count respects 100;
- schedule/planner errors are zero;
- provenance and arm engagement are proved;
- same-binary registered `lorrh ab` throughput verdict is positive.

Only after this gate may a room map default be turned ON. A single 343/410-style run or
assignment-cost improvement is not adoption evidence.

### R3 — optional fleet/dwell and door work

The user's fleet-throttling idea splits into two existing levers and must not be bundled:

1. cap fraction/absolute cap controls how many agents work;
2. `idle_dwell` controls where inactive agents settle.

For public room, restore the already measured cap=100 before trying 80%. `idle_dwell`
remains a separate default-OFF, borderline candidate and needs its own registered room
AB. For random, run a cap ladder only on the high-density proxy where collapse was
observed; keep random-400 uncapped unless it independently wins.

A new least-queued-door/task-price mechanism is allowed only if post-fix telemetry proves
that alternative doors have unused service capacity and that agent/task reassignment can
select those doors without detour loss. Otherwise the previously measured door/occupancy/
global-assignment tombstones stand.

## 5. Required acceptance gates

No node is complete unless its applicable gates pass:

1. provenance is canonical and one binary produced both arms;
2. knob state and mechanism engagement are present in logs;
3. `numScheduleErrors == 0`, `numPlannerErrors == 0`, and deadline gates are clean;
4. cap telemetry measures assignments/actions that reach the executor, not scheduler
   intent;
5. local/unit GREEN proves only correctness, never effect;
6. effect comes from `lorrh ab` ABBA delta, 95% CI, and sign p;
7. adoption is a per-map pin, never a global default;
8. every independent node gets a file-level `git diff` review before commit.

## 6. Recommended execution sequence

```text
P0 provenance seal
  -> T0 producer timestamp + V0 strict viewer
  -> G0 generation-safe publication
  -> R0 restore default-OFF baseline
  -> R1 cap-safe rematch
  -> C0 Boston pre-open screen and A0 reassignment-v2 as separate campaigns
  -> M0 event-aligned diagnosis
  -> R2 room rematch AB
  -> optional R3 cap/dwell or door work
```

O0/OP5 stays parked unless the human explicitly selects that independent campaign.

## 7. Explicit non-actions

- Do not swap random agent 281's opened task.
- Do not infer a random fleet policy from the room screenshot.
- Do not fix Boston by replacing exact BFS with Manhattan or by shipping an unmeasured
  global Hungarian default.
- Do not treat the tick-500 maze overlay as proof of a loop or OP5 benefit.
- Do not accept TaskManager repair logs as harmless.
- Do not tune room doors while cap and schedule-generation invariants are broken.
- Do not modify the protected framework or the existing dirty pre-open WIP from a worker
  node.
