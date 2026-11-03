# Scheduler ↔ framework / STEP integration — REVIEW of integration.md

Reviewer pass over `integration.md`. Every finding re-verified against code
(`file:line`) and against the raw CSVs. Verdicts, corrections, and one missed
item below. Source CSV for all numbers unless noted:
`solution/readme/scheduler/loop/lookahead_confirm_medians.csv` (261 data rows;
`pct` parsed from `topk_hungarian_lookahead_pct=` in the `planner type` label).

Overall: the analysis is strong and mostly accurate. The two load-bearing
structural claims (reassign policy is dead; scheduler runs once per plan window,
decoupled from STEP executor) are **confirmed by code**. A second independent
reviewer (`bugs.md`) reached the same reassign conclusion. Corrections are needed
on (a) a handful of CSV numbers cited in the rand-D "flat" narrative, (b) the
causal strength of the "assignment latency" claim, and (c) one wrong line-cite.

---

## Finding 1 — SCHEDULER_ENABLE_REASSIGN is dead (reassignment_rate=0). VERDICT: CONFIRMED

Mechanism verified end-to-end in code:

- Flag is **compiled ON**: `CMakeLists.txt:312` `option(LORR_SCHEDULER_ENABLE_REASSIGN ... ON)`,
  `:313-314` emits `target_compile_definitions(lifelong PRIVATE SCHEDULER_ENABLE_REASSIGN=1)`.
  (Note: the file is the **root** `CMakeLists.txt`, not `solution/CMakeLists.txt`;
  the analyst's "`CMakeLists.txt:312-314`" line range is right, the path is implied
  wrong — the root repo file is the one that builds `lifelong`.) So the active
  branch is `scheduler_dispatch.cpp:127-151` (the `#ifdef`), NOT the `#else`
  (`:152-158`).
- `build_straple_task_pool` sets `is_taken=false` for an owned task whose owner is
  Manhattan>2 from wp0 (`:147,150-151`, `taken_reason="far_enough"`).
- `prepare_robots_and_task_pool` then loops `curr_task_schedule` and, for every
  `tid>=0` present in the pool, **unconditionally** sets `task.is_taken=true`,
  `task.agent_assigned=i` (`:228-242`). Since `agent_assigned=i ⟺ curr_task_schedule[i]=tid`
  (derived in `set_task_assignment`, `TaskManager.cpp:102-110`, then copied to
  `curr_task_schedule` in `sync_shared_env`, `:175`), **every** owned task is
  re-pinned. The far_enough→free branch is overwritten for all of them.
- Metric: `scheduler.reassignment_rate = 0.0` on **all 261 rows** (re-ran the CSV;
  distinct values = `{0.0}`). Confirmed across maze-A/B, rand-A/B/C/D, room-A/B,
  simple-1..8, tunnel-2..28.

Corroboration: `bugs.md:228-235` (a different lens) independently states the same:
"the reassign path … is effectively neutralised by `prepare_robots_and_task_pool:228-242`
… `SCHEDULER_ENABLE_REASSIGN=ON` is largely a no-op". Two reviewers, same root
cause.

Code-vs-comment discrepancy is real: the comment at `:143-147` claims threshold≥3
"blocks useful reassignments", implying ≤2 allows some — but the data shows the
surrounding pin blocks **all** of them. Flag + Manhattan machinery + per-task debug
branch (`:163-196`) are dead weight as wired.

One precision note on the metric semantics (does not change the verdict, but makes
the "0" even stronger): `reassign_direct` counts consecutive **change-log** entries
in `actual_schedule[a]` where both prev and curr task are real (`motion_metrics.cpp:328-329`).
`actual_schedule` only gets a new entry when the assignment value changes
(`TaskManager.cpp:115-117`), and the per-tick `proposed_schedule[finished]=-1`
(`:219`) is **not** written to `actual_schedule` (only `set_task_assignment` writes
it, `:113-119`). So a "finish A then get B next window with no idle window" would
ALSO log as a direct A→B and count as reassignment. `=0` therefore means: no agent
ever switched real→real in the change-log at all — strictly stronger than just "no
mid-flight preempt". Confirms the policy is fully inert.

Recommendation (analyst's A/B) stands: either unpin far_enough scheduled tasks
(let the Manhattan branch reach the matcher, paired with Finding 3 hardening), or
delete the branch + misleading comment. Importance: 4 — real dead code / dead
config, cheap to act on, but the throughput upside of "fixing" it is unproven on
these congestion-bound maps (idle≈3%, see Finding 2).

## Finding 2 — Cadence once per plan window, decoupled from STEP executor. VERDICT: CORRECTED

Structural claim CONFIRMED, causal claim OVERSTATED, two cites off.

Confirmed:
- `Entry::compute` runs scheduler (`Entry.cpp:31`) then planner (`:39`), per window.
- STEP planner returns empty actions: `planner_dispatch.cpp:1165-1169` (`if mode != DEFAULT → plan.actions.assign({}); return`). Guard is `!= DEFAULT` (covers STEP, MICRO).
- Executor never calls the scheduler: `grep schedule_from_shared_env|schedule_impl`
  in `solution/src/executor/` → only comment hits, zero call sites. Confirmed.
- Cadence formula `calls = ⌈steps / ⌈pb/100⌉⌉` confirmed in CSV:
  rand-A pb=250→3334, rand-C pb=900→1113, rand-D pb=5000→201, maze-A pb=3000→334,
  room-A pb=600→1667. (CSV medians are ±1 off the analytic value, rounding.)

Cite corrections:
- The formula lives at **`driver.cpp:241`** `ticks_per_call = (plan_comm_limit + 99) / 100`
  and `:243-244` `total_plan_calls = ⌈sim_ticks / ticks_per_call⌉`. The analyst cited
  `driver.cpp:240`, which is a comment line — off by one.
- The "100" is `action_time`/comm granularity, set via `simulator_time_limit`
  (`CompetitionSystem.cpp:298`), not a literal `action_time` field at driver:240.

Causal claim CORRECTED — "high-budget cells get **severe** assignment latency"
is weakly supported:
- `scheduler.idle_agent_share` on rand-D = **0.0327** (3.3%), not high. Freed agents
  are NOT sitting unassigned; they are reassigned next window but the next window is
  ~50 ticks out — yet they spend those ticks moving on their *previous* task or in
  congestion, not idle.
- `avg_service_ticks` is reveal→completion (`motion_metrics.cpp:378` =
  `last_completion_tick - reveal_tick`), which is **dominated by travel+congestion**
  (~93% of wait is congestion per the brief), not by assignment wait. So
  `avg_service_ticks≈1516` on rand-D is congestion-bound, NOT evidence of assignment
  latency. `data.md` makes the same point: "robots are busy but *slow* … consistent
  with the congestion-bound regime."
- Empirically, raising assignment frequency-equivalent effort (more lookahead) does
  NOT help these cells: rand-D pct20=8015 vs pct0=8360 = **−4.1%** (see Finding 6).

So the latency mechanism is real and verified, but its throughput cost is
unquantified and likely small here. The recommendation (incremental free-agent
match at executor cadence, reusing `bridge::TaskDataCache`) is grounded —
`TaskDataCache` is populated at `planner_dispatch.cpp:1123-1130` and consumed
read-only at `executor_dispatch.cpp:2747-2778` (verified). BUT feasibility caveat
is bigger than stated: the executor reads the cache under an **RAII restorer**
that swaps the snapshot in and **restores it afterward** (`executor_dispatch.cpp:2756-2778`)
— there is **no executor→framework write path** for assignments; only
`set_task_assignment` (main thread, `CompetitionSystem.cpp:233`) commits. So any
executor-side assignment can only be a staged hint ratified by the next plan-window
write-back, exactly as the analyst hedged. Importance downgraded to 2: real
structural decoupling, but thin evidence it costs throughput on the tested maps.

## Finding 3 — Selective write-back latent gap (changed entry clobbers a concurrent finish). VERDICT: CONFIRMED (well-hedged)

Threading model verified:
- `proposed_schedule` is a `CompetitionSystem` member (`CompetitionSystem.h:93`),
  passed by-ref to the planner thread (`planner->compute`, `:95`) AND mutated on the
  main thread by `set_task_assignment` (`:233`) and `update_tasks → check_finished_tasks`
  (`:263` → `TaskManager.cpp:219` sets `proposed_schedule[finished]=-1`) while the
  planner runs.
- Sync ordering: `set_task_assignment` (`:233`) → `sync_shared_env_planner` (`:241`,
  copies `current_assignment` → `env->curr_task_schedule`) → launch planner (`:246`).
  So `input_task_id = env->curr_task_schedule[i]` is the snapshot the write-back
  diffs against (`scheduler_dispatch.cpp:399-408`). Consistent.
- Selective write-back (`:405-407`, write only if `input != output`) correctly
  preserves the main thread's `-1` for the common (unchanged) case.

Gap as stated holds: if the scheduler re-assigns A→B (`output=B != input=A` → writes
B) while the main thread finished A and wrote `-1`, the B write clobbers the `-1`.
Next iteration's `set_task_assignment([…B…])` → `validate_task_assignment`: A is
finished but the agent is now assigned B (a different, ongoing task), so the "task
already finished" check (`TaskManager.cpp:29-35`) does NOT fire on B; the agent
simply takes B. Net effect: a reassignment of a just-freed agent — churn / lost
throughput, not a crash. Correctly rated dormant (reassignment_rate=0) and
moderate-confidence-if-enabled. Cites accurate. Importance: 2 — only matters if
Finding 1 is "fixed"; should be paired.

## Finding 4 — No persisted reservations; QUEUE_DEPTH chains thrash. VERDICT: CONFIRMED

- `make_scheduler` returns a fresh instance every call (`scheduler_dispatch.cpp:323-339`);
  design rule comment at `scheduler.hpp:11-17` (analyst cited `:14-18` — the comment
  block actually spans ~11-17; minor). All matching state (`desires`, `task_to_robot`,
  `lookahead_pool`, `dp`, `is_lookahead`, …) is per-instance and recomputed in
  `update()` each window (`topk_hungarian_greedy_scheduler.hpp` members;
  re-init in `.cpp:331-444`). The only file `static` is the
  `LORR_SCHED_ANYTIME_HUNGARIAN` cache (`.cpp:584`). Confirmed.
- Lookahead claims are emergent-only: claimer's `desires[r]` is reset to its current
  task at `.cpp:727-732`, never written to the framework; the claimed task is left
  unowned this window and re-derived next window. Confirmed.
- `lookahead_FINAL.md:33` QUEUE_DEPTH≥2 nets −3…−8% — confirmed in file text.

Recommendation (tiny persistent `task_id→(claimer, tick)` soft cost-prior, default-off)
is reasonable and the analyst correctly flags the adjacency to the repo's
no-warm-start rule (which targets the MSEPIBTX *planner*, per memory note
`feedback_no_warm_start.md`, not the scheduler). Frame strictly as a scheduler
cost-prior, default-off. Importance: 2 — speculative; single-window joint lookahead
already captures the gain (+5.94% agg, see Finding 6), low-moderate confidence it
beats that.

## Finding 5 — One-task-per-agent is a hard framework constraint. VERDICT: CONFIRMED

- `SharedEnvironment::curr_task_schedule` = `vector<int>`, one task per agent
  (`SharedEnv.h:39`). Confirmed.
- `Task` carries the whole chain in `locations` + single cursor `idx_next_loc`
  (`Tasks.h:10-12`; struct spans `:4-65`, analyst said `:4-63`/`:11-12` — close).
- `validate_task_assignment` (`TaskManager.cpp:14-68`) enforces: ongoing-only
  (`:29-35`), unique across agents (`:38-43`), force-keep if `idx_next_loc>0`
  (`:46-51`), can't take a task opened by another (`:54-59`). Confirmed.
- `set_task_assignment` clears all `agent_assigned` to −1 and re-derives from the
  single-int vector each window (`:93-111`). Confirmed.

Conclusion (emulate queues in our layer; commit only head on finish; prefer soft
prior over hard pre-claim chains) is sound and TPTS-consistent. Importance: 2 — a
correct framing/constraint, not an actionable lever by itself.

## Finding 6 — Single global pct; fulfill vs cross-map want different K; STEP budget idle. VERDICT: CONFIRMED (one number corrected)

- `TaskScheduler::plan` gives scheduler `time_limit/2 - SCHEDULER_TIMELIMIT_TOLERANCE`
  (`TaskScheduler.cpp:55`). Confirmed.
- STEP planner thread otherwise idle (Finding 2). Confirmed.
- Matcher solve_ms small vs budget, using the correct column
  `scheduler.dispatch.solve_ms_avg`: rand-A pct0=**2.51ms**, pct20=**16.69ms**
  (analyst's "2.5→16.7" CORRECT); rand-C pct0=**4.15ms**, pct20=**17.18ms**
  (analyst said "3.8→17.2"; pct0 slightly off, pct20 right). Both well under the
  ~125ms half-budget. Confirmed.
- `lookahead_FINAL.md` "Нюанс fulfill-A": pct20→K1000 was −1.4%, fulfill wants
  pct~5-10. Confirmed in file.
- High-budget cell behavior: **CORRECTION.** Analyst wrote "rand-D pct20 ≈ pct0:
  8357 vs 8344 (flat)". Actual CSV medians: rand-D pct0=**8360**, pct15=**8344**,
  pct20=**8015**. So (a) the two cited numbers are mislabeled — 8344 is pct15, not
  pct20 — and 8357≠8360; (b) pct20 is **−4.1%** (not flat). The qualitative point
  (high-budget cells don't benefit; here pct20 actively hurts) is *strengthened*,
  but the specific numbers were wrong.

Recommendation (map-gate `pct`/`k_topk` via the `*_RANDOM_ONLY` env-flag convention
so fulfill/rand-D keep a smaller K while maze-A/B+room-A/B+rand-A/B/C/D/maze keep 20) is the **highest-value,
lowest-risk** item in this lens: config-only, fully reversible, and the data shows
the aggregate +5.94% gain at pct20 *already absorbs* the rand-D −4.1% regression —
gating it away would recover that too. Importance: 4.

## Finding 7 — Redundant double is_taken / agent_assigned round-trip. VERDICT: CONFIRMED

- `prepare_robots_and_task_pool` pins `is_taken=true` + `agent_assigned=i`
  (`scheduler_dispatch.cpp:240-241`). Then `update()` clears `agent_assigned` for
  every non-taken task (`topk_hungarian_greedy_scheduler.cpp:365-368`) and
  re-derives free/fixed. Two places decide `is_taken` (build vs pin), one undoes
  part of the other. Confirmed. O(|task_pool|)~5000/window.
- Note: the clear at `:365-368` only fires for `!is_taken` tasks, so it does not
  undo the pin (pinned tasks are `is_taken=true` and skipped at `:362`). The "churn"
  is really: build decides → pin overrides → update re-derives free/fixed from the
  final `is_taken`. Still a confusing 3-pass data flow worth folding, but the "pin→clear"
  framing is slightly imprecise (the clear targets *non*-taken tasks). Cleanliness
  only. Importance: 1.

---

## MISSED / ADDITIONAL (this lens)

### A. data.md mis-states the reassign flag as OFF — integration.md got it right

`data.md:55-56` claims "`SCHEDULER_ENABLE_REASSIGN` is **off** (`scheduler_dispatch.cpp:152-158`)".
That is **wrong**: the flag defaults ON (`CMakeLists.txt:312-314`), so the compiled
branch is `:127-151`, not the `#else` `:152-158`. `integration.md` Finding 1
correctly says it is compiled ON and the branch is neutralised downstream. Worth a
one-line fix in `data.md` so the two docs agree; the *conclusion* (reassign is inert)
is the same, but for the right reason only in integration.md. Category: bug (in the
sibling doc). Importance: 2.

### B. Headline +5.6% re-derived as +5.94% on the confirm set; rand-D drag is absorbed

Aggregating `finished tasks` over all confirm scenarios: pct20 total=42443 vs
pct0=40063 = **+5.94%**; pct15 = +3.35%. Consistent with the brief's "+5.6%"
(different grouping/weighting). Importantly, this aggregate *includes* the rand-D
−4.1% and is still strongly positive — driven by rand-C (+19.8%: 12515 vs 10451) and
maze-B (+30.8%: 777 vs 594, with pct15 maze-B=845 = +42%). This directly supports
Finding 6: map-gating pct away from rand-D/fulfill keeps the cross-map win and drops
the regressions. Category: data. Importance: 3.

### C. lookahead claim leaves a stale `task_to_robot[T_claim]` (footgun, currently safe)

At `solve()` end the lookahead robot's `desires[r]` is reset to its own task
(`:727-732`), but `task_to_robot[T_claim]` from the matcher is **not** cleared, and
`T_claim` is excluded from the fallback loop only because lookahead robots are
skipped (`:712-715`). The claimed task stays "owned" by a robot whose `desires`
points elsewhere — invisible to `validate()` of the next free robot in the same
solve. It is safe because (a) the instance is discarded each window, (b) the claimed
task simply isn't handed to a free robot this window (the intended behavior). But it
is a latent inconsistency if anyone later iterates assignment within one solve.
`bugs.md` NB2 already logged this as "safe (footgun)". Not unique to this lens but
relevant to the "persist claims" idea (Finding 4): any persistence must clear/own
this explicitly. Category: bug (dormant). Importance: 1.

---

## Verdict summary

| # | Finding | Verdict | Importance |
|---|---|---|--:|
| 1 | Reassign policy dead (rate=0, overwritten by pin) | confirmed | 4 |
| 2 | Cadence per plan-window, decoupled from STEP | corrected (causal overstated, cites off) | 2 |
| 3 | Selective write-back latent gap | confirmed | 2 |
| 4 | No persisted reservations; queue thrash | confirmed | 2 |
| 5 | One-task-per-agent hard constraint | confirmed | 2 |
| 6 | Global pct; map-gate K (fulfill vs cross-map) | corrected (rand-D numbers) | 4 |
| 7 | Redundant double is_taken pass | confirmed | 1 |
| A | data.md mis-states flag as OFF | missed | 2 |
| B | +5.94% agg; rand-D drag absorbed | missed | 3 |
| C | stale task_to_robot[T_claim] footgun | missed | 1 |

Top integration levers, post-review: **map-gate lookahead pct** (Finding 6, config-only,
recovers rand-D −4.1% and fulfill −1.4% while keeping +5.94% cross-map) and **resolve
the dead reassign branch** (Finding 1, fix-or-delete). The executor-cadence
incremental-assignment idea (Finding 2) is structurally interesting but
under-evidenced on these congestion-bound maps (idle≈3%) and blocked by the absence
of an executor→framework commit path.
