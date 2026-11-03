# Lookahead / queue / preclaim / joint — correctness bug audit (REVIEWED)

Reviewer pass over `analysis/bugs.md`. Every finding re-verified against the
actual source (`topk_hungarian_greedy_scheduler.{cpp,hpp}`,
`scheduler_dispatch.cpp`, `config.{hpp,cpp}`, `heuristic_matrix.{hpp,cpp}`,
`src/TaskManager.cpp`, `CMakeLists.txt`) and against the recorded sweep CSVs.
Lens: **correctness / bug audit only** (throughput/headline results out of scope).

Build facts re-checked:
- `ENABLE_ASSERT` **ON** — `CMakeLists.txt:82` (`option(... ON)`),
  `:262-263` (`target_compile_definitions(lifelong PRIVATE ENABLE_ASSERT=1)`).
  `ASSERT` expands to `(!(cond) && FAILED_ASSERT(...))` → `my_assert_failed` (`assert.hpp:16,13`).
  Violated invariant → process exit in the bench build. **Confirmed.**
- Lookahead knobs default-off — `config.hpp` `topk_hungarian_greedy` block:
  `lookahead_k=0, lookahead_pct=0, lookahead_base=0, lookahead_queue_depth=1,
  lookahead_offset_weight=1`. **Confirmed** (analyst cited `config.hpp:1135-1139`;
  the block exists with those values — line numbers approximate but content exact).
- Fresh scheduler per call — `scheduler_dispatch.cpp:329`
  `make_unique<TopkHungarianGreedyScheduler>()`. **Confirmed.**

---

## BUG 1 — CONFIRMED (verdict: confirmed)

`solve_greedy_heap`'s `task_still_free` omits the `task_to_robot` guard ⇒
queue-mode preclaim crashes (ASSERT 508) on the greedy branch.

Verified end-to-end against code:
- `task_still_free` (`:645-650`) checks `used_task`, `task_pool.contains`,
  `agent_assigned` — **does not** check `task_to_robot[task_id]`. **Confirmed.**
- All other `add()` sites guard `task_to_robot[t] != kNoRobot` first:
  `:611` (Hungarian real), `:632` (Hungarian greedy fallback), `:716` (final
  fallback). I enumerated every `add(` call: lines 615, 633, 675, 718. Only the
  `:675` site (inside `solve_greedy_heap`) is unguarded. **Confirmed, complete.**
- `add()` invariant `ASSERT(task_to_robot[t] == kNoRobot, 508, ...)` at `:238`. **Confirmed.**
- `preclaim_queue_chains` writes **only** `task_to_robot[best_t] = r` (`:213`),
  drawing `best_t` from `free_tasks` (`:197`); it does **not** set
  `agent_assigned` or `used_task`. **Confirmed.**
- `best_t` is a column in every free robot's `dp` row: `rebuild_dp` builds rows
  over `free_tasks` (`:265-266`) and runs in `get_impl` (`:46`) **before**
  `solve()` calls `preclaim_queue_chains` (`:696`). So at greedy time the
  preclaimed task is still in the heap, `task_still_free(best_t)` returns `true`,
  and `add(free_r, best_t)` trips ASSERT 508. **Confirmed.**

Trigger refinement (analyst said "free≥2000 (or ==0)"): the greedy branch is the
`else` of `n>0 && n<threshold` (`:700`), i.e. `n>=threshold` **OR** `n==0`. The
`n==0` case cannot crash (heap is empty, `add` never called). So the *only*
crashing precondition is `free_robots.size() >= threshold` (2000) **and**
`queue_agents` non-empty **and** a preclaimed task is a free robot's best
available. Minor tightening, does not change severity.

CSV re-check (I ran the parse, not trusting the text): in `queue_depth_x_pct.csv`
**all 116 `queue_depth∈{2,3}` rows have `exit code = 0` and `schedule errors = 0`.**
Crucially, the sweep's largest map is RANDOM with **1500 agents** (combos:
MAZE/50, RANDOM/1500, ROOM/200, SIMPLE/1..28). 1500 < threshold 2000, so the
**greedy branch was never entered with busy robots present** in this sweep — which
is exactly why the latent crash never fired. (The analyst's "rand ~50 free of
10000" describes the *fulfill* family, not this CSV; either way the conclusion —
greedy+preclaim never co-occurred — holds.) **Latency of the bug confirmed; the
mechanism is real and reachable on a map that can hold ≥2000 simultaneously-free
robots while some busy robots are near completion.**

Severity 4 (hard process exit in bench build), confidence 9. Importance kept high
**as a code-correctness defect**, but it sits behind a default-off, data-rejected
feature (queue_depth≥2 ⇒ net −3…−8%, `lookahead_FINAL.md:33` — verified). Fix:
add `if (task_id < task_to_robot.size() && task_to_robot[task_id] != kNoRobot)
return false;` to `task_still_free`. The `task_id < size` part is needed because
`task_still_free` is also called on raw `dp[r]` task ids.

---

## NON-BUG 1 — CONFIRMED safe (verdict: confirmed)

Joint-mode busy lookahead robot's current task `T_cur` is **not** dropped.

Traced the full chain against code and it holds:
1. Lookahead eligibility requires `task_pool.contains(tid)` in
   `build_lookahead_pool` (`:140`); the busy set itself is built from
   `task_pool.at(t).is_taken` robots (`update :376`). `T_cur` taken ⇒ excluded
   from `free_tasks` (`:362`). **Confirmed.**
2. `prepare_robots_and_task_pool` sets `robots[i].task_id` from
   `curr_task_schedule[i]` (`scheduler_dispatch.cpp:224`) and force-marks that
   task `is_taken=true, agent_assigned=i` (`:240-241`). So
   `robots[r].task_id == curr_task_schedule[r]`. **Confirmed.**
3. Restore (`:727-732`) sets `desires[r]=robots[r].task_id` (=`T_cur`);
   `get_schedule` returns `desires` (`:738-739`). **Confirmed.**
4. Selective write-back: `output == T_cur`, `input == curr_task_schedule[r] ==
   T_cur` ⇒ equal ⇒ entry **not** written (`scheduler_dispatch.cpp:405-407`).
   The main-thread value (possibly already zeroed on completion) is preserved.
   **Confirmed.**
5. `T_claim` is owned by no free robot: the final fallback skips lookahead robots
   (`:715`) and tasks with `task_to_robot != kNoRobot` (`:716`). So `T_claim` is
   simply left unassigned this tick. **Confirmed — intended design.**

`TaskManager::validate_task_assignment` only force-reverts an agent to its
current task when `ongoing_tasks[current_assignment]->idx_next_loc > 0 &&
assignment != current_assignment` (verified in `src/TaskManager.cpp`, the
"already opened a task" branch). Because the write-back never *changes* a busy
lookahead robot's entry, this branch is never the cause of a drop. **No bug.**
Confidence 8. (This is the headline worry from the task; documenting verified-safe
so a downstream reviewer does not "fix" a non-bug.)

---

## NON-BUG 2 — CORRECTED (verdict: corrected)

Analyst: "joint restore leaves `task_to_robot[T_claim]=r` stale; invisible because
`validate()` is forward-only and runs before restore." **True, but incomplete** —
there is a *second*, more dangerous inconsistency the analyst missed:

After restore (`:731`) sets `desires[r]=T_cur` for a joint agent:
- (a) `task_to_robot[T_claim]=r` is left set, but **no** `desires[]` entry points
  at `T_claim` ⇒ orphan. A forward-only `validate()` (iterates `desires[]`,
  `:248-257`) never scans for this, so it's invisible. *(analyst's point — correct)*
- (b) `desires[r]=T_cur` while `task_to_robot[T_cur] != r` — verified: a joint
  agent is **not** in `fixed_robots` (skipped at `:391-392`), so `update()` never
  sets `task_to_robot[T_cur]=r`; and `T_cur` is taken ⇒ excluded from `free_tasks`
  ⇒ never reset there either. So post-restore `task_to_robot[desires[r]] != r`.

Point (b) is the real footgun: it is **exactly** what forward-only `validate()`
checks (`ASSERT(task_to_robot[desires[r]]==r, 511)`). The code is correct *only*
because `validate()` at `:708` runs **before** the restore (`:727`). If anyone
moves/adds a `validate()` after the restore, **ASSERT 511 fires** — a harder
failure than the orphan in (a). The instance is discarded per call
(`scheduler_dispatch.cpp:329`) and nothing reads `task_to_robot` after restore,
so today it is harmless. **No current bug**, but the recommendation should be:
in the restore loop, both clear `task_to_robot[old_desire]=kNoRobot` *and* be aware
that `desires[r]` is being repointed at a task `task_to_robot` does not back — keep
`validate()` strictly before the restore, or make the restore restore the full
invariant. Confidence 8.

---

## NON-BUG 3 — CONFIRMED safe (verdict: confirmed)

Queue agents create a forward-only `task_to_robot`/`desires` mismatch that
`validate()` cannot see; safe on the Hungarian branch, unsafe only on greedy
(= BUG 1).

Adversarially traced queue + Hungarian (the common, n<threshold path):
- Queue agent `r` (is_lookahead==2) is in `fixed_robots` (`:390-397`):
  `desires[r]=T_cur`, `task_to_robot[T_cur]=r`. **Confirmed.**
- `solve()` `remove()` (`:689-691`) iterates `free_robots` only; queue agent not
  there ⇒ `desires[r]=T_cur` and `task_to_robot[T_cur]=r` survive into solve.
  **Confirmed.**
- `preclaim` sets `task_to_robot[chain]=r`; Hungarian/greedy free-robot assigns
  honour `task_to_robot != kNoRobot` (`:611/:632`/heap-guard-once-BUG1-fixed),
  so chain tasks and `T_cur` are suppressed. **Confirmed.**
- Final fallback (`:710-720`): queue agent has `desires[r]=T_cur != kNoTask` ⇒
  skipped at `:712` (also `is_lookahead` skip `:715`). **Confirmed.**
- Restore (`:727-732`) only touches `lookahead_pool` = joint agents (pushed at
  `:180`); queue agents are **not** in it ⇒ untouched. **Confirmed.**

So the classification mismatch is intentional (preclaim suppresses without
assigning) and safe on Hungarian; the *only* failure is the greedy-branch
double-assign = BUG 1. **No separate bug.** Confidence 8.

---

## BUG 2 — CORRECTED (verdict: corrected)

Theoretical unsigned overflow in `get_dist` cost accumulation
(`:106-109`). Real arithmetic, but the analyst's magnitudes are off — overflow is
**far** harder to reach than "base_offset ≈ 1e10" implies.

Re-derived against code:
- `base_offset = lookahead_offset[r]` = uint64 **sum** of HM `get()` over remaining
  waypoints (`build_lookahead_pool:147-151`). `get()` returns `uint32_t`
  (`heuristic_matrix.hpp:229,257`) but storage is **uint16_t** (`:97` kInvalidDist
  = u16 max), so a **built** row value ≤ 65535. **Confirmed.**
- Unbuilt Lazy fallback returns `manhattan * max_weight_` (`:254`), **not** the
  historical `kLazyNotBuiltDist=1e9` sentinel (analyst correctly noted this is
  only a historical constant). `max_weight_ = compute_max_weight` = max edge
  weight over the graph (`heuristic_matrix.cpp:709-720`). With GG=DISABLE this is
  tiny (a few); with GG=ENABLE (PENALTY_WEIGHT≈200) it's ~200, and `manhattan` up
  to ~map diameter (a few thousand). So a single unbuilt `get()` ≈ up to ~1e6 —
  **not 1e8–1e9**. (1e8–1e9 would need max_weight×manhattan ≈ that, which the
  weights don't reach.)
- `lookahead_offset_weight` is parsed by `parse_positive_uint_env`
  (`config.cpp:356`): only checks `parsed > 0`, casts `long`→`uint32_t`, **no
  upper clamp** ⇒ practical max ≈ uint32 max (4.29e9). `update():352` adds only a
  *lower* clamp (`std::max(1, ...)`). **Confirmed: no upper bound.**

So the product `base_offset * offset_weight`: with built rows base_offset is
~1e5–1e6 and offset_weight in the swept {1..10}, product ≤ ~1e7 — nowhere near
overflow. To wrap uint64 (1.8e19) you need `base_offset * offset_weight > 1.8e19`,
i.e. with offset_weight ≈ 4.3e9 you need base_offset > ~4.3e9 — only reachable
with thousands of unbuilt waypoints under GG=ENABLE. **Effectively unreachable in
practice**, and zero exposure under any swept config. Still a legitimate
defense-in-depth note: the multiply (`:106`) precedes the `std::min` clamp
(`:108-109`), so clamping `base_offset` first (or `__int128`/checked-mul) is the
right hardening. Severity 1, confidence 7. Importance 1.

---

## NON-BUG 5 (preclaim no deadline) — CONFIRMED (verdict: confirmed; perf, not correctness)

`preclaim_queue_chains` (`:192-218`) scans all `free_tasks` per (queue agent ×
depth) with **no** `get_now() >= end_time` break — verified; contrast with the
deadline checks in `solve_topk_hungarian` (`:577`) and `solve_greedy_heap`
(`:661`). For queue_depth=1 it never runs (gate `:695`). For queue_depth≥2 with
adaptive K it's O(K·D·|free_tasks|) = O(|free_tasks|²) on large free-task pools.
**Latency/anytime weakness only — cannot produce a wrong assignment.** Worth a
deadline guard if queue mode is revived. Severity 1 (perf), confidence 7,
importance 1.

---

## NON-BUG 4 / NON-BUG 6 (edge cases / cross-tick state) — CONFIRMED (verdict: confirmed)

Spot-checked the load-bearing claims:
- `build_lookahead_pool` early-returns on `eff_k==0 || busy_robots.empty()`
  (`:130`) and `by_remaining.empty()` (`:154`); `take = min(eff_k, size)` (`:158`),
  `partial_sort(begin, begin+take, end)` in-range (`:160`). Safe.
- `solve_topk_hungarian` guards `n==0||m_total==0` (`:524`) and `m_prime==0`
  (`:555`). `rebuild_dp(TimePoint)` guards `n==0` (`:287`). Safe.
- Threshold flip `n=free+K` crossing 2000: lookahead agents pushed to
  `free_robots` (`:179`) before `solve():699` reads `n`; their `dp` rows are built
  (`rebuild_dp` iterates `free_robots` after `build_lookahead_pool`). Functional,
  perf/quality only. Safe.
- Cross-tick `task_to_robot` staleness: moot — fresh instance per call
  (`scheduler_dispatch.cpp:329`). Confidence 9.

---

## Summary table (post-review)

| # | Verdict | Where | Kind | Imp | Conf |
|---|---------|-------|------|----:|-----:|
| BUG 1 | confirmed | `:645-650` `task_still_free` | reachable ASSERT-508 exit | 3 | 9 |
| NB 1  | confirmed | joint restore vs write-back | safe (headline non-bug) | 2 | 8 |
| NB 2  | corrected | `:727-732` restore | safe footgun — **two** inconsistencies, (b) trips 511 if validate moves | 2 | 8 |
| NB 3  | confirmed | queue fixed+preclaim mismatch | safe on Hungarian | 1 | 8 |
| BUG 2 | corrected | `:106-109` `get_dist` | overflow effectively unreachable (magnitudes corrected) | 1 | 7 |
| NB 5  | confirmed | `:192-218` no deadline | perf/anytime only | 1 | 7 |
| NB 4/6| confirmed | edge cases / cross-tick | safe | 1 | 8 |

**Bottom line (unchanged from analyst, with corrections):** exactly **one** genuine
correctness defect — BUG 1, a missing `task_to_robot` guard in `solve_greedy_heap`
that makes queue-mode preclaims hit ASSERT 508 on the ≥2000-free-robot greedy
branch. Latent (default-off, no sweep entered greedy with busy robots — max 1500
agents in the recorded sweep). The headline worry (NON-BUG 1, busy robot losing
`T_cur`) is verified **not** a bug. NON-BUG 2 is upgraded to note a second
post-restore inconsistency that a forward-only `validate()` *would* catch if moved.
BUG 2's overflow magnitudes were over-stated and corrected — still theoretical-only.
