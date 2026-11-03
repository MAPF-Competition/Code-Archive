# Task 59 Phase 2 — Correctness / Coherence review + the scheduler-read alternative (lens B)

**Scope.** Phase 2 = make the BACKGROUND scheduler NOT reassign hard-committed agents
(agent that has passed its task's FIRST waypoint). Lens B = correctness, coherence, and
the "scheduler reads World directly" alternative to the idx-correction design. READ-ONLY;
all claims verified against code bodies (line anchors inline).

---

## 0. Premise verification (against code, not comments)

| Premise | Verdict | Code |
|---|---|---|
| Continuous snapshot = fresh positions + 30-tick-stale task data | **Confirmed** | `executor_dispatch.cpp:3704-3713`: `env->curr_states = env->system_states` (real), then `goal/curr_task_schedule/task_pool = cache.*` (TaskDataCache). Submitted at `:3733`. |
| Worker `idx_next_loc>0 → taken` guard reads stale idx | **Confirmed** | `scheduler_dispatch.cpp:130-132` (build pool) + `:259` (`if lorr.idx_next_loc<=0`) — both read `env->task_pool` = snapshot = stale cache. |
| `bg_reassign_guard` reads **fresh** positions | **Imprecise — corrected** | The config-named `bg_reassign_guard` (`:1121-1132`) reads the **planner** env `curr_states` = `predict_states` **frozen at the gate** (`Simulator.cpp:378` + `sync_shared_env_planner` runs at the gate only, `CompetitionSystem.cpp:245`). The **fresh**-position guards are the *worker* build-pool Manhattan checks (`:143-157`, `:262-269`), which read `roll` via `planning_state → curr_states` (`bridge_state_convert.cpp:97`) on the snapshot whose `curr_states` was overwritten with real `system_states` at `:3706`. The gap holds either way. |
| Flagship reaches the insertion point | **Confirmed** | `continuous=true` (`config.hpp:3924`), `mode=BACKGROUND`, `planner.mode=STEP` → continuous block at `:3692` runs inside `next_command_step_planner` (invoked `:4735`). `enable_reassign=true` (`:3900`), `bg_reassign_guard=6` (`:3901`), `reassign_cap=3000` (`:3911`), `continuous_releases=false` (`:3925`), `world.observe=false` (`:2639`). |

---

## 1. The coherence keystone (why Phase 2 is fundamentally safe)

Two facts dominate every correctness question:

**(K1) World and the scheduler snapshot are stale-CONSISTENT — same source, same mutex.**
World's agent→task binding is `cache.curr_task_schedule[agent]` + `cache.task_pool[tid]`
(`world.cpp:66-100`). The continuous worker snapshot copies the *same* TaskDataCache
fields (`executor_dispatch.cpp:3711-3712`) under the *same* `task_data_cache_mutex()`.
So World's "hard-committed set" indexes into exactly the task-space the worker optimises.
There is no binding mismatch to reconcile.

**(K2) The harness itself hard-pins hard-committed agents — it is the ground-truth backstop.**
`TaskManager::validate_task_assignment` (`TaskManager.cpp:46-51`, UNMODIFIABLE):
```
if (current_assignment[i] != -1 && ongoing_tasks[current_assignment[i]]->idx_next_loc > 0
        && assignment[i] != current_assignment[i]) {
    ... assignment[i] = current_assignment[i];   // FORCE back to the opened task
}
```
Every scheduler proposal is validated/overridden at each 30-tick gate
(`set_task_assignment`, `CompetitionSystem.cpp:237`). Once an agent opens a task
(`idx_next_loc>0`, incremented in `check_finished_tasks:137-140` from the SAME real
positions World reads), the harness refuses any reassignment of it — ground truth.

**Corollary.** Phase 2 cannot corrupt ground truth. In the worst case its pin is
*redundant* with the harness's own pin. Phase 2 is a **throughput/churn optimisation
inside a hard correctness envelope**, not a correctness-bearing change. Confidence: high.

### The gap Phase 2 actually closes (mid-window hard-commit)
At gate G, agent X's task T necessarily has `idx_next_loc==0` (else it could not have
been (re)assigned — K2). X reaches T's first waypoint at G+7 → harness sets `idx→1`
(`:137-140`) and pins X→T. **But the cache is frozen at G** (`sync_shared_env_planner`
only runs at the gate), so `cache.task_pool[T].idx_next_loc` stays `0` until G+30. The
continuous worker therefore still sees T as reassignable and keeps re-shuffling X every
tick — churn that the harness rejects at G+30 (wasted planner windows + lost travel,
task 47). The `bg_reassign_guard`/build Manhattan guards only catch X while it is *near*
`locations[0]`; once X moves on toward `locations[1]`, `Manhattan(X, locations[0]) >
guard` → X escapes → thrash. World closes this by detecting the mid-window pickup from
fresh positions and marking X committed.

---

## 2. The dangerous coherence question — worst-case trace + verdict

**Requested worst case:** harness reassigned X to NEW task T2 at the last gate, cache
still shows X→OLD T1, World claims "X hard-committed to T1", Phase 2 protects X on T1.

**Trace (step by step, against code):**
1. For the harness to commit X→T2 at gate G, X's prior task T1 must have had
   `idx_next_loc(T1)==0` (K2 / validate:46). ⇒ **X was NOT hard-committed to T1 at G**
   (it never passed T1's first waypoint), so `hard_commit_emitted_[X]==0` in World.
2. Post-gate, `sync_shared_env_planner` sets the planner env to X→T2; the planner then
   repopulates TaskDataCache from that env (`planner_dispatch.cpp:1650-1652`) →
   `cache.curr_task_schedule[X]=T2`. There is a **transient** (gate → first
   `plan_paths_impl` completion) where the cache still reads X→T1.
3. During that transient, World's binding for X is still T1. For World to *newly* emit
   hard-commit on T1 it needs `system_states[X].location == T1.locations[0]`
   (`world.cpp:98-107`). But X is now routed to T2, moving away from T1 — this requires
   X to physically sit on T1's first-waypoint cell by coincidence.
4. Even if it fires: the moment the cache refreshes to X→T2, World **rebinds**
   (`world.cpp:82`, task_id changed) and **re-seeds** `hard_commit_emitted_` from T2's
   idx (`:92-96`) → the T1 illusion clears. And the harness commits its own ground truth
   (X→T2) at G+1, overriding any scheduler pin (K2).

**Does the scheduler *wrongly pin* X?** Transiently yes; harmfully no. Note that the
scheduler's *own* worker view is equally stale (same cache, K1) — during the transient
it already believes X→T1 and was never going to move X onto T2 (it does not know T2 yet).
So Phase 2 does not fight the scheduler; it agrees with the scheduler's own stale view.
The pin lasts ≤ cache-lag ticks, self-heals at rebind, and is overridden at the next
gate. **Verdict: over-guarding is a BOUNDED, SELF-HEALING THROUGHPUT MICRO-COST — not a
mis-schedule, not a crash, not ground-truth corruption.**

**Is over-guarding a real throughput risk in the common case?** No. A *genuinely*
hard-committed agent is *also* pinned by the harness (validate:46) — there is no "should
be reassigned" alternative for it; the harness forbids the reassignment regardless. So
Phase 2's pin matches ground truth exactly and costs zero throughput; it only removes
futile churn. The only over-guard is the pathological stale-binding illusion above, which
is bounded. Confidence: high.

---

## 3. Design A (idx-correction) vs Design B (scheduler-read) — which is safer

Both aim to make the worker treat hard-committed agents' tasks as `is_taken`.

### Design A — idx-correction in the snapshot (executor main-thread, pre-submit)
In the continuous block (`executor_dispatch.cpp:3716-3732`), for each agent World marks
hard-committed-and-not-done, bump `env->task_pool[tid].idx_next_loc` up to World's tracked
`last_idx_` (true current index). Then submit. The worker's *existing* guards do the rest:
`build_straple_task_pool:130` (`idx_next_loc>0 → is_taken=true`) **and**
`prepare_robots_and_task_pool:259` (`if idx_next_loc<=0` skipped → taken). One correction
fixes **both** worker sites at the root.

- **Thread-safety:** mutation is on the *local* snapshot copy (`env->task_pool` is already
  the moved-in `cache.task_pool` copy at `:3712`), on the executor main-thread, *before*
  `submit_fresh` deep-copies into `pending_snapshot_` (`:723`). The worker reads a
  by-value copy. **No new shared state, no live pointers, no race.**
- **Coherence:** correction is applied to the exact snapshot the worker computes on, using
  World's binding which is the same cache (K1). Fully coherent.
- **Downstream:** because the worker no longer *proposes* switching X, `latest_out[X] ==
  latest_in[X]` → the apply-pass pass-2 (`:1206-1215`) keeps X→T. The apply-pass's own
  stale `idx_next_loc` (planner env) never matters — no switch reaches it.
- **done / single-wp handled for free:** setting idx to true `last_idx_` = `size` for a
  done/single-wp task makes `start >= size` → task **dropped** from the worker pool
  (`build_straple_task_pool:87-89`) → agent correctly freed for new work.
- **No unmodifiable-file edits** (`SharedEnvironment` untouched — the bump is on a field
  that already exists on the local copy).

### Design B — scheduler-read (separate committed-set field into the snapshot)
Pass a by-value `hard_committed` set alongside the snapshot; the worker forces
`is_taken=true` for those agents' tasks in build.

- **Thread-safety:** safe **only if** the set is copied by-value at submit (same executor
  main-thread as World's writer). A live `&get_world()` handed to the worker thread =
  data race with `world_observe_tick` (`:4646`). Requires an explicit snapshot copy.
- **Plumbing cost:** `SharedEnvironment` is UNMODIFIABLE (`Evaluation_Environment.md`) →
  the set cannot ride on the snapshot; it needs a **parallel channel** through
  `AsyncScheduler` (mirroring `pending_heatmap_`, `:727-732`, `:816-820`), a new
  `Scheduler::Request` field, and read logic in **two** build sites
  (`build_straple_task_pool` + `prepare_robots_and_task_pool`). Larger surface.
- **New failure mode:** forcing `is_taken` does NOT drop a done/single-wp task (its stale
  `idx` may still be 0 → non-empty `targets` → task kept and pinned to the agent) → the
  agent idles holding a phantom finished task until the next gate = **throughput loss**.
  Design B must *explicitly* exclude done agents; Design A gets it for free.
- Two parallel snapshots (env + committed-set) must be kept index-aligned.

### Verdict — **Design A (idx-correction) is safer.**
It reuses the *existing, battle-tested* `idx>0 → taken` guard at the root layer where the
switch is proposed, mutates only a local copy on a single thread, touches no unmodifiable
file, needs no new snapshot channel, and handles the done/single-wp edge automatically.
Design B's only theoretical edge — not "faking" idx — is cosmetic (the task is taken, not
re-planned), and Design A eliminates even that by bumping to World's *true* `last_idx_`.
Design B trades that cosmetic purity for a parallel channel, duplicated read logic, and a
done-agent footgun. Confidence: high.

---

## 4. Guard-interaction analysis (idx-correction)

| Existing mechanism | Code | Interaction with idx-correction |
|---|---|---|
| `idx_next_loc>0 → taken` (worker) | `:130-132`, `:259` | **This is the vehicle.** Correction feeds it; no conflict. |
| build-pool Manhattan guard (fresh) | `:143-157`, `:262-269` | Corrected task hits the `idx>0` branch FIRST (`:130`) → never reaches the Manhattan branch. No double-eval. |
| `reassign_cap` (`:282-291`) | pins N closest reassignable | Hard-committed task is `is_taken` via `:130` → never pushed to `reassignable` (`:275`) → **excluded from the cap's sort**. No double-count, cap frees up for genuinely-reassignable agents. |
| `bg_reassign_guard` (apply-pass) | `:1121-1132` (gate-frozen positions) | **Moot** for hard-committed X: worker proposes no switch → `latest_out==latest_in` → pass-2 keeps X. Harmless belt-and-suspenders. |
| min-hold / ping-pong / switch-margin | `:1138-1193` | All gated on `worker_switch` (`:1153`). Worker doesn't switch a taken task → these never trigger for X. No interaction. |
| `ReassignThrashTracker` | `:341-526` | Observes the *planner* env schedule; idx-correction is on the *worker* snapshot → coupling is indirect and benign (fewer worker switches → fewer committed switches → `switch_before_open` metric drops — the intended signal). |
| `continuous_releases` | `:3717-3731` | **ONLY real ordering hazard.** Both mutate the snapshot. Releases sets `curr_task_schedule[a]=-1` for DONE agents; idx-correction must run **after** releases and skip `schedule[a]<0`, else it could bump/resurrect a released agent's task. Default-OFF in flagship (`:3925`) → only co-active if both flags enabled. |
| SAFETY INVARIANT nullify | `:1288-1310` | Final backstop: any non-live `proposed_schedule` entry → `-1`. Contains any residual mistake before it reaches the harness. |

---

## 5. Edge-case table

| Edge | Behaviour (verified) | Risk |
|---|---|---|
| single-waypoint task (first==last) | hard-commit AND done fire same tick (`world.cpp:103-112`). idx-correction → idx=`size` → task dropped from worker pool (`:87-89`) → agent freed. | **None (Design A).** Design B pins phantom done task unless it excludes done. |
| agent in delay AT first waypoint | World detects by position only (`world.cpp:98`); harness `check_finished_tasks:137` is also position-only (ignores delay). Same event. | None — coherent hard-commit. |
| task erased from cache pool | World skips (find-guard `world.cpp:79`); idx-correction must `find(tid)` in snapshot pool before bump, else skip. Done handled by releases + nullify (`:1288`). | None if the `find` guard is mirrored. |
| cache not yet valid (first plan cycle) | `cache.valid==false` → World does nothing; continuous block itself gated on `cache.valid` (`:3704`) → correction is a no-op. | None. |
| reassign OFF | `must_keep = !reassign_active = true` (`:1116`); build pool marks every owned task taken → correction is a no-op (already taken). | None — Phase 2 only bites with reassign ON. |
| stale-binding illusion (§2) | bounded, self-heals at rebind (`:82`), harness-overridden at gate. | Throughput micro-cost only. |
| World set 1 tick stale | **Not stale** — `world_observe_tick` (`:4646`) runs before `next_command_step_planner` (`:4735`) in the same `next_command` → correction reads current-tick World. | None. |

---

## 6. Correctness risks, ranked

1. **(MEDIUM, contained) `continuous_releases` ordering / released-agent resurrection.**
   The only path that could emit an *invalid* schedule entry (rather than a mere
   throughput cost). Mitigation is trivial (apply after releases; skip `schedule[a]<0`),
   and it is double-contained by the SAFETY INVARIANT nullify (`:1288-1310`) and the
   harness "task already finished" rejection (`TaskManager.cpp:29-35`). Only live if both
   `continuous_releases` and the Phase-2 flag are enabled (releases is default-off).
2. **(LOW) Stale-binding over-guard illusion (§2).** Bounded, self-healing, harness-
   overridden. Throughput micro-cost, not a correctness bug.
3. **(LOW) idx precision** — bumping to `1` vs true index only distorts cost for an
   already-taken task (cosmetic). Eliminated by using World's `last_idx_`.
4. **(VERY LOW) done/single-wp mis-pin** — a non-issue for Design A (auto-drop); a real
   footgun for Design B if it forgets to exclude done agents.

**Single biggest correctness hazard:** the `continuous_releases` co-mutation ordering
(risk 1) — but it is fully contained by two existing backstops and the harness validate,
so even it cannot corrupt ground truth. Net: Phase 2 is correctness-safe by construction;
`validate_task_assignment:46` is a hard envelope that makes ground-truth corruption
impossible regardless of what World/idx-correction assert.

---

## 7. Recommendation
Ship **Design A (idx-correction)** behind a new default-off flag
(`LORR_WORLD_PHASE2_*` / e.g. `scheduler.skip_reassign_hard_committed`). Apply the bump in
the continuous block **after** the `continuous_releases` loop, gated on `schedule[a]>=0`,
using World's true `last_idx_` (expose it as a Phase-2 read getter per the world.hpp
Phase-1 note). Expect: `scheduler.reassign.switch_before_open` ↓ on warehouse (fulfill-A/B),
throughput neutral-to-up, everything else byte-identical (flag off). Because the harness
already pins opened tasks, the *ceiling* of this change is "recover the wasted planner
windows / lost travel between mid-window pickup and the next gate" — measurable on
warehouse, likely noise on small maps where windows are short.
