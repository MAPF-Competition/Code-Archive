# Phase 2 (Task 59) — MEASUREMENT / SYNERGY / EXPECTED-MAGNITUDE lens

Lens C. Question answered: **is "hard-commit → scheduler skips reassign of committed
agents" big enough to move throughput, or is it within-noise / redundant with guards
that already ship?** Every claim below is traced to code (`file:line`) or Phase-1 data.
Read-only proposal; no source edited, nothing built.

Phase-2 flag referenced as **`LORR_WORLD_HARD_COMMIT_SCHED`** (`world.hard_commit_sched`,
default-off) — the impl agent should confirm the final name. Assumed semantics: when `=1`
it (a) forces `world.observe` on, and (b) in the continuous snapshot block bumps the stale
`idx_next_loc` of every hard-committed agent's task from `0`→`≥1` so the existing
`idx_next_loc>0 → taken` guard (`scheduler_dispatch.cpp:259`) excludes it. So the whole
A/B is a **single self-contained sweep** `LORR_WORLD_HARD_COMMIT_SCHED=0,1`.

---

## TL;DR verdict (confidence 8/10)

**Expected magnitude: LIKELY WITHIN NOISE on every map, including fulfill.** There is a
**serious redundancy wall**: the main-thread apply-pass already **fully** protects
hard-committed tasks in the *committed* schedule (verified below), so Phase 2's effect on
the shipped metric (`numTaskFinished`) is bounded by a *second-order* worker-solve channel
(reassign_cap slot allocation) that a documented prior says does **not** convert to
throughput on fulfill-A. **Do the cheap diagnostic FIRST** (measure the baseline
"switch-after-open" count on fulfill-A); if it is ≈0, the axis is confirmed redundant and
the expensive A/B can be skipped or expected-flat.

---

## 1. Mechanism recap (verified anchors)

Two **different** env views, at two **different** stages:

- **Worker view (stale).** `executor_dispatch.cpp:3705-3712`: every tick, when the worker
  is idle, the executor publishes a snapshot = **fresh positions** (`env->curr_states =
  env->system_states`, :3706) + **30-tick-stale task data** (`goal_locations /
  curr_task_schedule / task_pool` copied from `TaskDataCache`, :3710-3712). The async worker
  (`scheduler_dispatch.cpp:803-867`) runs `prepare_robots_and_task_pool` on this snapshot;
  `is_taken` is decided from the **stale** `idx_next_loc` (:259 `if (lorr.idx_next_loc<=0)`,
  :268 `taken=(manh<=2)`). A hard-committed agent (picked up, moved toward dropoff) still
  reads `idx==0` and is now *far* from its already-passed first waypoint → marked
  **reassignable**. This is the thrash source Phase 2 targets.

- **Main-thread view (live).** `schedule_impl` (`scheduler_dispatch.cpp:933`) runs on the
  planner thread **once per plan window** with the **harness-live env** (integration.md §1.3:
  "once per plan window, not per tick"; `scheduler_metrics.hpp:38-42` states it sees the
  "истинный committed-schedule … живость/открытость задач (`env->task_pool`)"). Its
  apply-pass (:1104-1235) re-validates the worker's `latest_out/latest_in` against this
  **live** `task_pool`.

Phase 2 corrects the **worker** view (bump stale idx). It does **not** touch the main-thread
apply-pass, which already reads live idx.

## 2. The redundancy WALL — the apply-pass already protects committed hard-commits

This is the core of the magnitude verdict. On the **live** env the apply-pass pins
hard-committed tasks by **two independent mechanisms**:

1. **Pass-1 owner-pin** (`scheduler_dispatch.cpp:1114-1116`):
   `must_keep = task!=nullptr && (task->idx_next_loc>0 || !reassign_active)`.
   `task_at(cur)` reads the **live** pool. A hard-committed agent has live `idx>0` →
   `must_keep=true` → its task is re-pinned to it (`rebuilt[agent]=cur`, `claimed.insert(cur)`
   at :1195). The worker's proposed steal is discarded.

2. **Pass-2 non-owner refusal** (`:1224-1228`): even for un-pinned agents, an already-open
   task (`desired_task->idx_next_loc>0`) is `acceptable` **only** if `desired==cur` (the
   current owner). So a hard-committed task can **never** be handed to a different agent.

⇒ **The committed schedule already never reassigns a hard-committed (live-idx>0) task.**
Phase 2 corrects the worker's *proposal*, but the apply-pass already neutralises that exact
proposal for the *commit*. For the shipped metric, Phase 2 is **largely redundant**.

**Falsifiable prediction (the decisive diagnostic).** Define, from the CSV aggregates,

```
switch_after_open = committed_switch_total − switch_before_open_total − switch_after_gone_total
```

This is the count of committed switches where the previous task was **live and already open**
(`idx>0`) — i.e. exactly a hard-committed agent losing its committed task. By the analysis
above this must be **≈0 in the baseline**. **If baseline `switch_after_open ≈ 0`, Phase 2 has
nothing to remove from the committed schedule → within-noise, redundant.** If it is materially
`>0`, my analysis has a leak (e.g. `incoming[agent]!=cur` desync at :1111, or a claim race)
and Phase 2 has real room. **Measure this before the A/B.**

## 3. The only channel where Phase 2 *could* still help: worker-solve, on fulfill

Phase 2 removes hard-committed tasks from the worker's **reassignable pool** *before* two
worker-side steps that the apply-pass does not undo:

- **R1 — pool bloat.** On fulfill-A (10k agents, multi-waypoint pickup→dropoff) a large,
  continuously-refreshed fraction of agents are "picked up but stale-idx==0". They inflate
  the reassignable set → bigger `rebuild_dp` → the exact budget-blowout `reassign_cap` was
  built for (`config.hpp:1965-1973`).
- **R2 — reassign_cap slot-waste (strongest concrete argument).** `reassign_cap=3000`
  (`config.hpp:3911`) keeps the **farthest** reassignable agents (`:282-291`, sort ascending
  Manhattan, pin the closest). Hard-committed agents moved *far* from their passed first
  waypoint → **large Manhattan → preferentially kept by the cap**, crowding out genuinely-free
  far agents. Phase 2 excludes them pre-cap → the 3000 slots go to real reassign candidates
  → potentially better assignment quality within the same budget.

**Why this probably still lands within noise:** `readme/scheduler/baselines.md:213-214`
records that on fulfill-A a **faster / fresher scheduler does not add throughput** ("быстрее/
свежее scheduler здесь не [помогает]"; the 216 ms solve ≪ 1000 ms budget). R1 is a
speed argument → dead by that prior. R2 is a *quality* argument (better use of cap slots),
which is the **one** way Phase 2 could break out — low but non-zero probability. This is why
fulfill (not dense) is the only plausible beneficiary, and why the verdict is "likely, not
certainly, within noise."

**Warehouse gap window is real and repeated** (supports concentrating on fulfill): warehouse
tasks are multi-waypoint, so "crossed first waypoint (picked up) but stale idx==0" recurs for
every agent, every trip. Small dense maps have short/often single-waypoint tasks (Phase-1
`simple-1` shows 3-waypoint tasks but rand tasks are short), so the gap barely exists there.

## 4. Metrics to watch (what "working" looks like)

**Primary — committed-thrash ceiling (from `scheduler.reassign.*`, CSV-native, no `-DLORR_STATS`):**
- `switch_after_open` (derived, §2) — **the ceiling of Phase 2's committed effect.** Must drop
  toward 0 ON vs OFF *if* it was >0 OFF. If ≈0 OFF → redundant, stop.
- `committed_switch_total` — should drop slightly ON if any hard-commit steals were leaking to
  commit; flat if the apply-pass was already tight.
- ⚠ `switch_before_open_total` will **not** move: it counts live-`idx==0` switches; Phase 2
  touches only `idx>0` agents. Do **not** expect this task-47 headline metric to react — a
  common trap.

**Secondary — worker-solve channel (R1/R2), from `scheduler.active.*` (CSV-native):**
- `scheduler.active.refine_churn_avg` (:395) — reassigns/steal per worker run; Phase 2 → **down**.
- `scheduler.active.rebuild_dp_time_ms_avg` (:361) — pool-size proxy; Phase 2 → **down** (R1).
- `scheduler.active.fixed_taken_avg` (:390) — pinned tasks; Phase 2 → **up**.
- `scheduler.active.free_tasks_avg` (:386) — queue congestion; watch for regression.

**Context — `metrics.world.*`** (`hard_commit_total`, `done_total`): from Phase-1, rand-A
`hard_commit_total=21142` vs `done_total=19760`, rand-C `35735`/`34406` — i.e. ~1.3–2× more
first-waypoint crossings than completions, confirming the gap window is heavily populated (so
the *opportunity* is large; the wall is that the apply-pass already exploits it).
⚠ `world.*` is **not** in the benchmark.py CSV whitelist — either run `PULL_JSON=1` and parse
`out.json["metrics"]["world"]`, or (recommended) have the Phase-2 impl add
`world.hard_commit_total` / `world.done_total` to the whitelist mirroring `reassign.*`.

**Bottom line — `numTaskFinished`** (`= metrics.throughput.finished`): the only metric that
decides submit. All the above are mechanism-explainers.

## 5. Isolation from existing guards — how to make Phase 2's effect isolable

The flagship already ships (verified `config.hpp:3900-3925`): `enable_reassign=true`,
`bg_reassign_guard=6`, `reassign_cap=3000`, `reassign_switch_margin_pct_warehouse=5`;
`min_hold=0`, `pingpong=false`, `max_switches=0` (off); `continuous=true`,
`continuous_releases=false`, mode BACKGROUND.

- **`bg_reassign_guard=6`** (`:1121-1133`) pins agents within Manhattan≤6 of their **first**
  waypoint (live positions). But a hard-committed agent has **moved away** toward the dropoff
  → Manhattan to the (passed) first wp is *large* → the guard does **not** cover it. So
  bg_reassign_guard and Phase 2 protect **disjoint** agent sets (near-first-wp vs
  already-past-first-wp) — **not** the source of redundancy.
- **The redundancy is the pass-1 `idx>0` owner-pin + pass-2 non-owner refusal (§2)**, not the
  Manhattan guards.
- **Isolation design:** run Phase2 **OFF vs ON at the fixed flagship config** (all guards at
  their kDefaults). The only bit that changes is the worker snapshot idx correction → the
  delta is Phase 2's marginal effect **on top of** every existing guard. This is exactly the
  Phase-1 methodology (`--env-sweep FLAG=0,1`, no other override).

## 6. Test plan + EXACT commands (diagnostic-first)

Rules honored: threading by map size, real delay (never `--delay disable`), 10k ticks,
flagship kDefaults (no `--planners` override — test the ship config, mirroring Phase 1),
env-sweep both cells, one build dir / serial (fulfill then dense), `--build-jobs 32` (small
`parallel×threads`). `-DLORR_STATS` **not** needed (aggregates + numTaskFinished suffice; only
the per-tick `series` needs it). Fulfill 1-run noise ~1–3% → outside-noise Δ ≥ ~3% on
`numTaskFinished` (task-47 criterion); take **max 2 runs**, report spread. **fulfill-C not run.**

**STEP 0 — DECISIVE DIAGNOSTIC (baseline only, cheapest).** Run OFF-only on fulfill-A/B,
pull the CSV, compute `switch_after_open` (§2). This is the ceiling of the whole idea.
```
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --parallel 2 --threads 16 \
    --steps 10000 --build-jobs 32
```
Read from `logs/benchmark_results.csv`:
`scheduler.reassign.committed_switch_total − switch_before_open_total − switch_after_gone_total`.
- ≈0 → **STOP: redundant, expected within-noise.** Close the axis with a documented negative.
- ≫0 → apply-pass leaks; proceed to the A/B, effect plausible.

**STEP 1 — PRIMARY A/B (fulfill, the only plausible beneficiary), `p2×t16`.**
```
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B \
    --env-sweep LORR_WORLD_HARD_COMMIT_SCHED=0,1 \
    --parallel 2 --threads 16 --steps 10000 --build-jobs 32
```
Cell `00`=OFF flagship baseline, `01`=ON. Compare `numTaskFinished` (primary) + the §4 metrics.
Both fulfill-A **and** fulfill-B (two independent warehouse proxies) to separate signal from
1-run noise. If the two maps disagree in sign → noise. Repeat once (2 runs total) if the Δ is
in the 1–3% grey zone; report the between-run spread.

**STEP 2 — dense regression control, `p16×t1` (must not drop).**
```
./scripts/run_remote.sh --scenario dense \
    --env-sweep LORR_WORLD_HARD_COMMIT_SCHED=0,1 \
    --parallel 16 --threads 1 --steps 10000 --build-jobs 32
```
`dense` = 50 scenarios → 100 cells. **Judge on Σrand4 and TOTAL only** — Phase-1 showed
maze/room/simple/tunnel per-cell swing ±10–40% run-to-run (maze bimodality) while rand is the
reliable low-noise signal (rand −0.021% OFF-vs-ON = the noise floor). Baseline anchors from
Phase-1 flagship: dense TOTAL **118529**, rand4 **79299**, rand-C numTF **34407**. Expect flat
(Phase 2 barely engages on short dense tasks).

## 7. Synergy verdict

- **vs Task 47 (`readme/todo/47`): OVERLAPPING, not additive, on the *committed* metric.**
  Task 47's shipped lever (`switch_margin_warehouse=5`) and Phase 2 both suppress warehouse
  reassign churn, but at different agents: margin gates *low-value* switches of *any* task at
  the apply-pass; Phase 2 removes *hard-committed* tasks from the worker pool. Since the
  apply-pass already never commits a hard-committed steal (§2), Phase 2 adds little **on top of
  the margin** for `numTaskFinished`. They touch different `reassign.*` buckets
  (`switch_before_open` for margin/idx==0; `switch_after_open` for Phase 2/idx>0) → run them as
  **independent** env cells, never combined, to keep effects isolable. Do **not** expect their
  gains to sum.
- **vs the BACKGROUND-scheduler campaign** (`project_background_scheduler_state`: "BG + reassign
  + guard=6 = +18%"): that +18% is the *reassign feature itself*. Phase 2 is a **de-noising of
  the same feature's worker input**, i.e. deep in diminishing-returns territory — the large win
  is already banked by reassign+guard, and the apply-pass caps the residual. Reinforces the
  within-noise prior.
- **vs Phase 3** (fresh task-channel, `todo 59` §3): Phase 3 *removes* the 30-tick staleness
  wholesale (replaces the cache read with the World channel), which would make Phase 2's manual
  idx-correction a **no-op subset**. If Phase 3 is on the roadmap, Phase 2's marginal value
  shrinks further — consider Phase 2 mainly as the incremental, reversible stepping-stone that
  validates the hard-commit set before Phase 3 rewires the channel.

## 8. What would break the "within-noise" verdict (adversarial)

- Baseline `switch_after_open ≫ 0` on fulfill → apply-pass leaks → Phase 2 real. (Step 0 checks.)
- `reassign_cap` is genuinely the fulfill bottleneck **and** hard-committed agents dominate the
  farthest-3000 → R2 converts to assignment quality → `numTaskFinished` up >3%. (Watch
  `fixed_taken_avg` up + `refine_churn_avg` down alongside finished.)
- Both are low-probability against the `baselines.md:213-214` prior. Honest expectation:
  **flat within noise; ship OFF; close with a documented negative** unless Step 0 or the
  fulfill A/B surprises.
