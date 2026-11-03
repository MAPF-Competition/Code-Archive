# Lookahead / queue / preclaim / joint — correctness bug audit

Lens: **correctness / bug audit**. Scope: `topk_hungarian_greedy_scheduler.{cpp,hpp}`,
`scheduler_dispatch.cpp`, cross-checked against the framework
(`src/TaskManager.cpp`, `src/CompetitionSystem.cpp`) and the HM (`heuristic_matrix.hpp`).

Build facts that frame severity:
- `ENABLE_ASSERT=1` is **ON** in the benchmark binary (`CMakeLists.txt:82,262-263`).
  A violated `ASSERT(...)` calls `FAILED_ASSERT` → process `_exit(status)`
  (`solution/src/utils/assert.hpp:11-16`). So invariant breaks **crash**, they
  don't silently corrupt, in the shipped/bench build.
- All lookahead knobs are **default-off**: `lookahead_k=0, lookahead_pct=0,
  lookahead_queue_depth=1` (`config.hpp:1135-1139`). The audited code never runs in
  the default submission; it only runs under explicit env overrides / sweeps.
- Scheduler instance is **fresh per scheduler call** (`scheduler_dispatch.cpp:320-329`
  `make_scheduler` → `make_unique`). No member state survives across ticks.

---

## BUG 1 (real, latent crash): `solve_greedy_heap` ignores `task_to_robot`, so queue-mode preclaims are unprotected on the greedy branch

**Where:** `topk_hungarian_greedy_scheduler.cpp:645-650` (`task_still_free` lambda),
triggered via `add()` at `:675` whose invariant is `:238`.

```cpp
auto task_still_free = [&](uint32_t task_id) -> bool {
    if (task_id >= used_task.size() || used_task[task_id]) return false;
    if (!task_pool.contains(task_id)) return false;
    if (task_pool.at(task_id).agent_assigned != kNoRobot) return false;
    return true;                       // <-- never checks task_to_robot[task_id]
};
```

Every other assignment site guards on `task_to_robot[t] != kNoRobot`:
- Hungarian real apply: `:611`
- Hungarian greedy fallback: `:632`
- final free-robot fallback in `solve()`: `:716`

Only `solve_greedy_heap` omits it.

**Why it matters with preclaim:** `preclaim_queue_chains()` reserves chain tasks by
writing **only** `task_to_robot[best_t] = r` (`:213`). It does **not** set
`task_pool.at(best_t).agent_assigned` and does **not** set `used_task`. The preclaimed
`best_t` is drawn from `free_tasks` (`:197`), so `!is_taken` ⇒ it is in every free
robot's `dp[r]` row and is pushed into the heap. `task_still_free(best_t)` then returns
`true` (agent_assigned is still kNoRobot), and the heap does `add(free_r, best_t)`
(`:675`). Inside `add()`:

```cpp
ASSERT(task_to_robot[t] == kNoRobot, 508, "already have robot");   // :238
```

`task_to_robot[best_t]` already equals the queue robot `r` ⇒ **ASSERT 508 fires →
`_exit(508)`** in the bench build. With asserts compiled out it would instead
double-write `task_to_robot[best_t]`, double-assigning the task (silent corruption /
later `validate()` mismatch 511).

**Exact trigger:** `lookahead_queue_depth >= 2` **and** the greedy branch is selected,
i.e. `free_robots.size() >= threshold` (or `== 0`) at `solve():700`, **and** at least
one queue agent successfully preclaimed a task that is the next-best free task for some
free robot in the heap.

**Why the sweeps did not catch it:** in `queue_depth_x_pct.csv` every queue_depth∈{2,3}
row has `exit=0, sched_err=0`. On those maps steady-state free-robot count stays far
below `threshold=2000` (rand has ~50 free of 10000), so the **Hungarian** branch
(`solve_topk_hungarian`, which *is* guarded) always ran; `solve_greedy_heap` never
executed alongside preclaims. The cold-start tick *does* hit greedy (n≈num_agents) but
has **no busy robots**, so `build_lookahead_pool` returns early (`:130`,
`busy_robots.empty()`) and `queue_agents` is empty ⇒ no preclaim. The bug needs a map /
config where >2000 robots are simultaneously free **and** some busy robots are near
completion — not present in the recorded sweeps, hence latent.

**Fix:** add the missing guard to `task_still_free`:
`if (task_id < task_to_robot.size() && task_to_robot[task_id] != kNoRobot) return false;`
(mirrors `:611/:632/:716`).

Severity 4 (hard `_exit` in bench build), confidence 9. Gated behind a default-off,
data-rejected feature (queue_depth>=2 ⇒ net −3..−8%, `lookahead_FINAL.md:33`), so
production-impact is low, but it is a genuine reachable crash for anyone sweeping queue
mode on large-open maps.

---

## NON-BUG 1 (verified safe): joint-mode restore vs framework one-task-per-agent write-back — the busy lookahead robot's current task is NOT dropped

This is the headline concern in the task. Traced end-to-end; it is **correct**.

1. A robot is eligible for lookahead only if `task_pool.contains(t) &&
   task_pool.at(t).is_taken` (`:376`). For such a robot `T_cur = robots[r].task_id`
   is **taken**, hence excluded from `free_tasks` (`:361-371`) ⇒ no other robot can be
   matched to it.
2. `prepare_robots_and_task_pool` sets `robots[r].task_id` *from*
   `env->curr_task_schedule[r]` (`scheduler_dispatch.cpp:224`) and force-marks that task
   `is_taken=true, agent_assigned=r` (`:240-241`). So `robots[r].task_id ==
   curr_task_schedule[r]` for every assigned robot.
3. `solve()` restore (`:727-732`) overwrites `desires[r] = robots[r].task_id` (= `T_cur`)
   for joint-mode agents, so `get_schedule()` returns `T_cur`.
4. Selective write-back (`scheduler_dispatch.cpp:399-408`): `output = T_cur`,
   `input = curr_task_schedule[r] = T_cur` ⇒ equal ⇒ entry is **not** written. The shared
   `proposed_schedule[r]` keeps the main-thread value (which is exactly the desired
   behaviour — incl. when the main thread already zeroed it because `T_cur` just
   finished, `CompetitionSystem.cpp:263` / `TaskManager.cpp:131-159`).
5. The claimed task `T_claim`: lookahead robot won it via `add(r, T_claim)` ⇒
   `task_to_robot[T_claim]=r`. The final fallback (`:710-720`) skips lookahead robots
   (`:715`) and skips tasks with `task_to_robot != kNoRobot` (`:716`), so no free robot
   gets `T_claim` either. After restore, `T_claim` is owned by nobody in `desires` ⇒ it
   is simply left unassigned this tick and re-evaluated next tick. This is the intended
   "claim steers free robots away, real pickup later" design.

`set_task_assignment` (`TaskManager.cpp:93-111`) resets all `agent_assigned=-1` then
re-applies, and `validate_task_assignment` only force-reverts an agent to its old task
when `idx_next_loc > 0` (`:46`). Because the write-back never *changes* a busy lookahead
robot's entry, none of these framework branches can drop `T_cur`. **No bug.**

Confidence 8.

---

## NON-BUG 2 (verified safe): joint-mode `task_to_robot[T_claim]` is left stale after restore, but harmlessly

After restore (`:731`) sets `desires[r]=T_cur`, the entry `task_to_robot[T_claim]=r`
is **not** cleared, so it is inconsistent with `desires` (no agent desires `T_claim`).
This does *not* trip `validate()` because `validate()` (`:245-258`) only iterates
`desires[]` and checks the forward direction `task_to_robot[desires[r]]==r`; it never
scans `task_to_robot` for orphans. And the `validate()` call at `:708` runs **before**
the restore, while `desires[r]` and `task_to_robot[T_claim]` are still consistent. After
restore nothing else reads `task_to_robot`, and the instance is discarded
(`scheduler_dispatch.cpp:320`). So the staleness is invisible. **No bug**, but it is a
latent footgun: any future code added after the restore that reads `task_to_robot` would
see a phantom owner. Confidence 8.

---

## NON-BUG 3 (verified safe): queue agents create a forward-only `task_to_robot`/`desires` mismatch that `validate()` cannot see

In queue mode a queue agent `r` (is_lookahead==2) is also a **fixed** robot (`:390-397`),
so `desires[r]=T_cur` and `task_to_robot[T_cur]=r`. `preclaim_queue_chains` then sets
`task_to_robot[best_t]=r` for the chain tasks **without** setting `desires` for them
(`:213`). So `r` "owns" multiple entries in `task_to_robot` while desiring only one.
`validate()` is forward-only (desires→task_to_robot) so it passes. This is intentional
(preclaim suppresses tasks without assigning them) and is safe **on the Hungarian
branch** because the guards at `:611/:632/:716` honour `task_to_robot`. It becomes unsafe
**only** on the greedy branch — that is exactly BUG 1. By itself the classification /
mismatch is not a bug. Confidence 8.

---

## BUG 2 (real, theoretical only): unsigned overflow in `get_dist` cost accumulation with extreme `offset_weight`

**Where:** `topk_hungarian_greedy_scheduler.cpp:106-109`.

```cpp
const uint64_t dist = base_offset * lookahead_offset_weight
        + static_cast<uint64_t>(dist_to_target) * source_weight + task_metric[t];
constexpr uint64_t kMax = std::numeric_limits<uint32_t>::max();
return static_cast<uint32_t>(std::min(dist, kMax));
```

`base_offset = lookahead_offset[r]` is a **uint64 sum of HM `get()` values** over the
remaining waypoints (`build_lookahead_pool:147-151`). `get()` returns `uint32_t`; for
Precomputed/Lazy-built rows it is a `uint16_t`-stored value (≤ 65535), but the Lazy
empty-row fallback returns `manhattan * max_weight_` (`heuristic_matrix.hpp:254`), which
on a large map can reach the 1e8–1e9 range (historical sentinel
`kLazyNotBuiltDist=1'000'000'000`, `heuristic_matrix.hpp:107`). With
`base_offset ≈ 1e10` and a pathological `lookahead_offset_weight` near uint32-max
(it is parsed by `parse_positive_uint_env`, `config.cpp:356`, with no upper clamp), the
product `base_offset * lookahead_offset_weight` can exceed `UINT64_MAX (1.8e19)` and
wrap **before** the `std::min` clamp, yielding a tiny cost and inverting the intended
"penalise waiting" ordering.

**Realistic exposure:** none with sane configs — `offset_weight` is swept in {1..~10}
and HM rows are normally built (values ≤ 65535), so the product is ≤ ~1e7. The clamp at
`:109` is otherwise correct (real cost ≤ uint32-max < `kDummyCost = 1<<40 ≈ 1.1e12`,
so the Hungarian dummy/real separation at `:568` is safe). Flagging as a defense-in-depth
issue: the multiply should be done in a way that saturates (e.g. clamp `base_offset`
first, or use `__int128`/checked mul) rather than relying on operands staying small.

Severity 1, confidence 7 (overflow is real arithmetic but only under a config no sweep
uses).

---

## NON-BUG 4 (verified safe): edge cases — empty pools, eff_k=0, threshold flip, cold start

- **`eff_k=0` / empty `busy_robots` / empty `free_tasks`(pct base)**: `build_lookahead_pool`
  early-returns at `:130` leaving `is_lookahead` all-zero ⇒ byte-identical to no-lookahead.
  `by_remaining.empty()` early-return at `:154`. `take = min(eff_k, by_remaining.size())`
  (`:158`) and `partial_sort(begin, begin+take, end)` (`:160`) are in-range. Safe.
- **Empty `free_tasks` / `free_robots`**: `solve_topk_hungarian` returns at `:524`
  (`n==0 || m_total==0`) and at `:555` (`m_prime==0`). `solve_greedy_heap` pushes nothing
  and the `while` never enters. `rebuild_dp(TimePoint)` returns at `:287` (`n==0`). Safe.
- **Threshold flip `n = free + K` crossing 2000**: joint lookahead pushes agents into
  `free_robots` (`:179`) *before* `solve():700` reads `n=free_robots.size()`, so adding K
  can flip Hungarian→greedy. Functionally fine: lookahead agents' `dp[r]` rows are built
  (rebuild_dp iterates `free_robots`, `:282`, and runs after `build_lookahead_pool`), they
  get matched then restored. Only a perf/quality effect, not a correctness break.
- **Cold start (all robots free)**: `n≈num_agents ≥ threshold` ⇒ greedy branch, but
  `busy_robots` empty ⇒ lookahead/queue inert. Safe (and is why BUG 1 doesn't fire at
  cold start).

Confidence 8.

---

## NON-BUG 5 (verified safe): preclaim scan budget / anytime

`preclaim_queue_chains` is **O(K · D · |free_tasks|)** with no deadline check
(`:192-218`). For the winner config (queue_depth=1) it never runs (`solve():695` gate).
For queue_depth≥2 with adaptive K=pct%·free_tasks this is
O(pct%·|free_tasks| · D · |free_tasks|) = O(|free_tasks|²) — on fulfill (free_tasks≈5000,
pct=20⇒K=1000, D=2) ≈ 1e7 HM lookups, which can overrun the plan budget since there is no
`get_now() >= end_time` break inside the loop (unlike the Hungarian/greedy solvers which
check the deadline). This is a **latency/anytime weakness**, not a correctness bug: it
cannot produce a wrong assignment, only a slow tick. Worth a deadline guard if queue mode
is ever revived. Severity 1 (perf), confidence 7.

---

## NON-BUG 6 (verified safe): stale `task_to_robot` across ticks

`update()` does **not** globally `assign(size, kNoRobot)` `task_to_robot`; it only resets
the `free_tasks` entries (`:420-424`) and sets `fixed_robots` entries (`:426-432`), and
grows via `resize(t+1, kNoRobot)`. This would be a cross-tick staleness hazard **iff** the
instance persisted — but `make_scheduler` builds a **fresh** `TopkHungarianGreedyScheduler`
every call (`scheduler_dispatch.cpp:320-329`), so `task_to_robot` starts empty each tick
and the new-grown entries default to `kNoRobot`. No staleness. Confidence 9.

(Tangential, pre-existing, not lookahead-specific: the reassign path in
`build_straple_task_pool:127-151` that frees tasks whose owner is manhattan>2 away is
effectively neutralised by `prepare_robots_and_task_pool:228-242`, which re-forces every
`curr_task_schedule` task to `is_taken=true`. So `SCHEDULER_ENABLE_REASSIGN=ON` is largely
a no-op in steady state. This is orthogonal to the lookahead audit but means
`busy_robots` ≈ "every robot with any assignment", which is the intended lookahead input.)

---

## Summary table

| # | Kind | Where | Severity | Conf | Trigger |
|---|------|-------|---------:|-----:|---------|
| BUG 1 | reachable `_exit`/double-assign | `:645-650` (`task_still_free`) | 4 | 9 | queue_depth≥2 + greedy branch (free≥2000) + preclaimed task is a free robot's best |
| BUG 2 | unsigned overflow | `:106-109` (`get_dist`) | 1 | 7 | absurd `offset_weight` × large unbuilt-HM offset |
| NB 1 | safe | joint restore vs write-back | — | 8 | busy lookahead current task never dropped |
| NB 2 | safe (footgun) | `:727-732` stale `task_to_robot[T_claim]` | — | 8 | invisible to validate; instance discarded |
| NB 3 | safe | queue fixed+preclaim mismatch | — | 8 | forward-only validate; guarded on Hungarian branch |
| NB 4 | safe | empty pools / eff_k=0 / flip / cold | — | 8 | all early-returns in range |
| NB 5 | perf only | `:192-218` no deadline | 1 | 7 | queue_depth≥2 on fulfill, O(free_tasks²) |
| NB 6 | safe | cross-tick task_to_robot | — | 9 | fresh instance per call |

**Bottom line:** exactly **one** genuine correctness defect (BUG 1) — a missing
`task_to_robot` guard in `solve_greedy_heap` that makes queue-mode preclaims crash the
process on the large-map greedy branch. It is latent (default-off, not hit by recorded
sweeps) but should be fixed before any queue-mode work resumes. The headline worry — the
joint-mode busy robot losing its current task — is **not** a bug: the restore + selective
write-back keep `T_cur` intact by construction. Everything else is either safe or a
non-correctness (perf / footgun) note.
