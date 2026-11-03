# solution/src cleanup audit — multi-agent (18 agents, 11 modules)

Branch: `refactor/solution-cleanup`. The build channel `scripts/run_remote.sh` was **UNAVAILABLE**
during this work (remote server busy) → **nothing here is compiler-verified**. Everything APPLIED
below is zero-build-risk by construction (uncompiled/unlinked file deletions, deletions of dead
`static` code whose only reference is a comment, removal of self-contained debug-only output blocks).
Everything DEFERRED needs a remote build (and, where noted, a flagship replay diff) before trusting.

Audit method: map reachability (enums + dispatch + CMake + epibtx_replay) → 11 per-module auditors →
adversarial repo-wide grep verification of every deletion claim → synthesis. All DEAD findings were
verdict-confirmed (none refuted). Source of truth was code, not comments.

Stats: tier1 applied = 13 edit-groups (~240 LOC removed now); tier1 deferred = 3 (intentional
scaffolding + 1 large live-file surgery); tier2 backlog ≈ 40 items; tier3 report-only = 4.

---

## APPLIED NOW (tier 1, zero build risk) — on branch `refactor/solution-cleanup`

| # | File | Change |
|---|------|--------|
| 1 | `executor/executor_rolling_policy.cpp` | **Deleted file.** Defined global `::Executor::*` symbols also defined in live `executor_dispatch.cpp` (ODR clash → never linked); absent from the CMake source list; never `#include`d. `.hpp` kept (live). |
| 2 | `executor/executor_chain_push_policy.cpp` | **Deleted file.** Same ODR-orphan situation. CHAIN_PUSH behaviour supplied at runtime by `exec::get_executor`. |
| 3 | `planner/epibt/operations.cpp` | Removed dead `static canonicalize_operation_nonforward_segments` (only ref was a commented-out call) + its commented call + the unconditional `std::cout << "Operations:" ...` init dump + `//std::exit(100)`. |
| 4 | `utils/head_conflict_guard.hpp` | Removed the debug-only `if (blockedCount > 0) { static int totalBlocked ... fprintf(stderr,...) }` counter block; kept `return blockedCount;` (computed above, unaffected). |
| 5 | `scheduler/greedy/greedy_scheduler.cpp` | Removed unconditional `[sched]` stderr block (reads `get_stats()` only; flagship topk already gates the same block behind `LORR_SCHED_LOG`; CSV metrics come from JSON, not this log). |
| 6 | `scheduler/hungarian/hungarian_greedy_scheduler.cpp` | Removed unconditional `[sched]` stderr block. |
| 7 | `scheduler/greedy/multi_task_greedy_scheduler.cpp` | Removed unconditional `[sched]` stderr block. |
| 8 | `scheduler/greedy/congestion_greedy_scheduler.cpp` | Removed unconditional `[sched]` stderr block. |
| 9 | `scheduler/ssp/ssp_greedy_scheduler.cpp` | Removed unconditional `[sched]` stderr block. |
| 10 | `scheduler/lns/lns_scheduler.cpp` | Removed unconditional `[sched]` stderr block. |
| 11 | `scheduler/lns/lns2_scheduler.cpp` | Removed unconditional `[sched]` stderr block. |
| 12 | `planner/causal_pibt/{memory,flow,pibt,search_node}.cpp` | Removed commented-out `//std::cout`/`//exit(1)`/empty `#ifndef NDEBUG`/`// rand()%2` debug leftovers (comment-only; functions untouched). |

These do not change any planner output. The flagship (EPIBTX / TOPK_HUNGARIAN_GREEDY / PRIORITY_TPG)
never executes the 7 non-flagship schedulers, and the removed blocks only wrote to stderr.

---

## DEFERRED tier-1 (verified, but NOT applied — need confirmation or a build)

- **`planner/epibtx/pepibtx.cpp` — dead `g_pepibtx_debug_trace` machinery (~250 LOC).** VERIFIED dead:
  the flag is assigned only `= false` (pepibtx.cpp:25); there is **no `= true` writer anywhere** in the
  tree, so the comment at pepibtx.cpp:24 ("set from step_planner before solve()") is **stale/lying** and
  all 15 `if (g_pepibtx_debug_trace)` blocks (lines 294/307/369/384/408/416/434/449/460/469/476/487/934/975/1344)
  are unreachable. Removal also orphans the anon-ns helpers `atype_char`/`op_to_string` (30-46) and the two
  globals + their externs (pepibtx.hpp:16-17). **Deferred** because it is a 15-block, multi-range surgery on
  the LIVE PEPIBTX planner; with no compiler available a single mis-matched brace yields a non-building
  PEPIBTX the user cannot detect. `if(false){...}` is dead-branch-eliminated anyway → zero runtime cost.
  Do this first when the server frees.
- **`environment/environment.cpp` (empty TU) + `environment/answer.cpp` + `answer.hpp`.** Proven unused by
  every current target (GLOB-excluded via CMake `REMOVE_ITEM`; zero `Answer` refs / `answer.hpp` includes
  outside themselves). **Held** because they are *deliberate* scaffolding for an out-of-this-repo standalone
  "straple" build (the reason CMake excludes them by name). Build-risk of deletion = zero, but confirm intent
  before removing in case that standalone target is reintroduced.

---

## TIER 2 BACKLOG (live-code edits — apply with a remote build; hot-path items also need a replay diff)

Behaviour-preserving but a compiler must confirm no transitive/out-of-tree reference and no codegen regression.

### Dead members / accessors / fields / config
- `utils/config`: flag `epibt2_micro_cap` parsed but never read (hpp:100,1287; cpp:301) — confirm `EpibtConfig` aggregate-init layout after removal. **conf 10**
- `planner/epibtx/epibtx_micro_lns`: `destroy_rebuild_solve` (cpp:157-240) and `shuffle_order` (cpp:152-155) zero callers.
- `planner/causal_pibt`: `getAction(State&,State&)` 2-arg (pibt.cpp:109-124); `get_h(env,src,tgt)` (heuristics.cpp:90-100); `get_deviation`+`deviation_agents` (flow.cpp:54-71/traj_lns.hpp:37); `init_dist_table`+`dist2path_inited` (flow.cpp:128-144); `getNeighbors`/`getNeighbors_nowait` (utils.cpp:39-91); `MemoryPool::free_node`/`close_node` (memory.cpp:68-78,104-117; drop `<utils/assert.hpp>`); comparators `re_f`/`re_jam`/`equal_search_node` (search_node.cpp:65-78); `MemoryPool::is_closed(int)`/`generated()`/`MemoryPool(int)` (memory.cpp:17-66); `Int2`/`max_q`/`pqueue_min_f`/`HNode::other` (types.hpp/heap.hpp); `HNode` priority field/get_set/`compare_node` (types.cpp:13-27); TrajLNS `start_time`/`t_ms`/`traj_inited`/write-only `goal_nodes`.
- `planner/msepibtx`: `set_pick_policy()` dead setter (lns2.hpp:145, lns3.hpp:78); dead LNS stat getters (`lns_iterations`/`accepted`/`post_*`/`lns_steps`); `get_per_agent_smart_dists()` dead (msepibtx.hpp:349-351 comment lies about LNS8 caller); `get_actions()`/`get_action_cost()` (conf 7).
- `environment`: `HmAggType` enum + 2 converters (config.cpp:73-107/config.hpp:305-312); `HeuristicMatrix::start_rotation_cost` (hm.hpp:432-451, comment-only refs); `GuidanceMap::overlay()`; `get_guidance_map()` singleton.
- `executor`: dead `step_planner_last_predicted()` + `StepPlannerPredictedState` (executor_dispatch.cpp:1903-1913); dead `exec_trace::log_raw_line`; write-only `dbg_total_adds` (executor_dispatch.cpp:659,761).
- `planner/tick`: `step_duration()`, `primitive_to_char()`, `graph_to_node()` (both tick TUs); `node_dir()` dead in TICK_OPPOOL.
- `planner/traffic_flow`: `traffic_in_at()` and `total_iters_done()` accessors.
- `planner/epibt`: `get_operation_weight(uint32_t)` + backing static + numbering loop (operations.cpp:126,178-188,251-255 — now write-only after the tier-1 dump removal); `GlobalPlanStatsAccumulator::cells_total_sum`; `PlanStats::lns_score_improvements` (decl epibt, 3 writers in msepibtx — remove together); `get_operations_ids()` write-only.
- `planner/epibtx`: `PEPIBTX::old_score_per_thread_` write-only (pepibtx.hpp:48).
- `planner/tfog_pibt`: `plan()` single-step + sole-caller `prepare_episode_state()` unreachable (planner.cpp:240-256,95-151) — also resolves the priority-block dup.
- `scheduler`: 4 dead lns2 mode/objective<->string converters; `LnsScheduler::current_objective()`; `Lns2Scheduler::single_remove()`; dead public `get_score()` ×8 (conf 6 — API judgement, keep `cur_score` field).
- `utils`: `Matrix::{at_linear×2,clear,empty}`; `Randomizer::get_d()`×2; `Timer::get()`+`operator<<(ostream,Timer)`.
- `bridge`: ~24 unused concrete-planner-class includes in all 4 bridge .cpp (planners are instantiated only in planner_dispatch.cpp — compiler MUST confirm no transitive-only reliance); unused `<atomic>`+`<type_traits>` in all 4.

### Duplication → dedup (hot paths need a replay diff)
- `scheduler`: JV `hungarian_min_sum` copy-pasted ×4 → extract `scheduler/hungarian_solver.cpp` (use TOPK's anytime `end_time` superset; add to explicit CMake list). `rebuild_dp` work-stealing harness ×8 → shared `parallel_rebuild_rows` helper.
- `planner/epibt+epibtx+msepibtx`: op-weight aggregation block byte-identical (epibtx.cpp:857-930 / pepibtx.cpp:197-268) → header-inline helper; opsel-stats helpers ×6 → one labelled helper; `atype_char` re-implements `action_to_char`.
- `planner/msepibtx`: 9 PMSEPIBTX_LNS wrappers duplicate ThreadResult/select/pick_k/seed scaffolding → `portfolio_common.hpp` (subsumes the `pmsepibtx_lns2`-as-template item); MSEPIBTX_LNS3 ≈ LNS2 multi-agent destroy/repair.
- `planner/tick`: `tick_oppool.cpp` ≈ `tick_dijkstra.cpp` (~3700 near-identical LOC) → shared `TickReservationPlannerBase` + `tick_stats.hpp` (biggest single refactor — do incrementally, replay-diff each step).
- `environment`: `set_room`/`set_maze` center-BFS block; `set_iron`/`set_game` reimplement `set_grid` snake loop.
- `executor`: `make_moves()` ×4 + local `env_bool`/`env_int` → reuse existing `straple::rolling_executor::env_bool/env_int`.
- `planner/epibt`: `EPIBT::build_impl` ≈ `EPIBT_LNS::try_build` backtracking skeleton.
- `utils`: 4 numeric `parse_*_env` helpers → one template wrapper (keep env-resolution log lines byte-identical).

### Internal-linkage / const / refactor
- `bridge/bridge_logging.cpp` `log_fw_geo_line`; `environment/graph_guidance.cpp` `env_u32`; `planner/epibt` `get_paths`/`verify_operation` — give internal linkage (static / anon-ns) to kill cross-TU name-collision hazards.
- `bridge/shared_env_bridge.cpp:548` dead always-false `target_1based == 0` operand → tighten bound check.
- `planner/epibt/epibt.cpp:104` unused local `op` in `get_smart_dist_IMPL`.
- `planner/msepibtx/pmsepibtx_lns.cpp:9-10` unused `<memory>`/`<mutex>`.
- `planner/causal_pibt` const-correctness sweep (`const Environment*` + const-ref read-only params).
- `planner/tfog_pibt`: `NodePool::is_seen` redundant conjunct; `PathDistEntry::dist_along_path` misleading INF default.

---

## TIER 3 — REPORT ONLY (may change output/runtime — do NOT apply without build + benchmark)
- `environment/heuristic_matrix.cpp:556-558`: `run_block_pdb_diagnostics` runs unconditionally (200 BFS) on geometric BlockPDB construct → gate behind `LORR_HM_BLOCKPDB_VALIDATE` (hot one-time preprocess; verify build-time drop + unchanged output).
- `bridge/bridge_action_convert.cpp:94-121`: `temp_grid_from_shared_env` does a disk write+parse+unlink of a temp `.map` on **every** plan call → memoize the map-static Grid (verify directly-built Grid == octile-file Grid byte-for-byte first).
- `planner/tick`: write-only debug-stats fields in TDStats/OPPoolStats (do with the tick dedup).
- `planner/tfog_pibt/planner.cpp:287-296`: `rollout_state` lacks the edge-wrap guard its sibling has — latent only (unreachable in live path); do not "fix" without a benchmark.

---

## Stale comments found (code is ground truth — fix alongside the corresponding edit)
- `pepibtx.cpp:24` — "set from step_planner before solve()" is false (flag never set true).
- `msepibtx.hpp:349-351` — falsely claims LNS8 calls `get_per_agent_smart_dists`.
- `pmsepibtx_lns9.hpp:33-45` — references a nonexistent `run_anti_tail_phase`.
- `operations.cpp` — `step_duration`/`get_operation_weight` comments claim usage that does not exist.

## How to verify when the server frees
1. `scripts/run_remote.sh` build of `lifelong` (and `epibtx_replay`) — confirm tier-1 compiles clean.
2. Flagship smoke (EPIBTX / TOPK_HUNGARIAN_GREEDY / PRIORITY_TPG on simple+tunel+dense, `--parallel 16 --threads 1`) — confirm finished/throughput unchanged vs baseline.
3. Then work the tier-2 backlog module-by-module, one remote build per batch; replay-diff the hot-path dedups.

---

## PASS 2 — dead-symbol removal APPLIED (UNVERIFIED — needs a remote build)

Applied on branch `refactor/solution-cleanup` by 8 parallel per-directory coders (7 ok; the
causal_pibt agent crashed mid-run on a transient socket error → that dir is partial-but-consistent,
see below) + orchestrator fix-ups. ~940 LOC removed. **Not compiler-verified.**

Verification done (no compiler): every removed UNIQUE symbol → 0 references tree-wide (30/30);
ambiguous names (get_actions, get_lns_steps, node_dir, total_iters_done, overlay, get_d, step_duration,
get_operation_weight, Matrix at_linear/empty/clear, Timer::get) → only the intended KEPT refs remain;
all modified .cpp/.hpp brace-balanced.

APPLIED:
- epibtx: removed dead `g_pepibtx_debug_trace`/`g_pepibtx_debug_tick` machinery (all ~15 always-false trace blocks + `atype_char`/`op_to_string` helpers + stale comment); `EPIBTX_MICRO_LNS::destroy_rebuild_solve` + `shuffle_order`; `PEPIBTX::old_score_per_thread_`.
- msepibtx: `set_pick_policy` (LNS2/LNS3); dead LNS getters (lns_iterations/accepted, post_*, lns_steps); `get_per_agent_smart_dists`; `get_actions`/`get_action_cost` (MSEPIBTX/TICK).
- environment: `HeuristicMatrix::start_rotation_cost`; `GuidanceMap::overlay`; `get_guidance_map`.
- utils: config flag `epibt2_micro_cap`; `HmAggType` enum + converters; `Matrix::{empty,at_linear×2,clear}`; `Randomizer::get_d`×2; `Timer::get()` + `operator<<(ostream,Timer)`.
- executor: `StepPlannerPredictedState` + `step_planner_last_predicted`; `exec_trace::log_raw_line`; `dbg_total_adds`.
- scheduler: 4 lns2 mode/objective converters; `LnsScheduler::current_objective`; `Lns2Scheduler::single_remove`.
- planner-misc: epibt `get_operation_weight(uint32_t)` + backing `operation_weight` + numbering loop + `get_operations_ids`; unused local in `get_smart_dist_IMPL`; `cells_total_sum`; tick `step_duration`/`primitive_to_char`/`graph_to_node` (both) + `node_dir` (oppool only); traffic_flow `traffic_in_at`/`total_iters_done` getters; tfog `plan()` + `prepare_episode_state`.
- cross-module: `PlanStats::lns_score_improvements` field + 3 writers.
- deleted files: `environment/environment.cpp`, `environment/answer.cpp`, `environment/answer.hpp` (intentional standalone scaffolding, per user OK).

causal_pibt — PARTIAL (agent crashed), consistent: DONE = `getNeighbors`/`getNeighbors_nowait`, causal `get_h`, `get_deviation`+`deviation_agents`, `init_dist_table`+`dist2path_inited`, TrajLNS `start_time`/`t_ms`/`traj_inited`/`goal_nodes`, `MemoryPool(int)` ctor + `generated()` (orchestrator removed the dangling decls the crash left behind).

STILL DEFERRED to the build-time pass (added to backlog):
- causal_pibt remaining dead: `MemoryPool::free_node`/`close_node`/`is_closed(int)`; comparators `re_f`/`re_jam`/`equal_search_node`; `Int2`/`max_q`/`pqueue_min_f`/`HNode::other`; HNode priority machinery (`compare_node`/`get_priority`/`set_priority`/field — RISKY: names collide with live `s_node` versions used by heap.hpp, do with a compiler).
- ALL dedup/extraction refactors (tier-2 DUP list above), ALL `#include` hygiene, const-correctness sweep, tier-3, and the API-judgement `get_score()` — unchanged from the lists above.

REQUIRED next step: `scripts/run_remote.sh` build of `lifelong` + `epibtx_replay` to compile-verify PASS 2, then the flagship smoke (EPIBTX / TOPK_HUNGARIAN_GREEDY / PRIORITY_TPG on simple+tunel+dense) before merge.

---

## PASS 3 — safe-tier behavior-preserving cleanup APPLIED (UNVERIFIED — needs a remote build)

Applied on `refactor/solution-cleanup` by 6 per-module coders + adversarial verify (all 6 verdict=ship,
behavior_preserving). **Только behavior-preserving safe-blind классы** (компилятор ловит ошибку, runtime-вывод
измениться не может): stale/лживые комментарии, `const` на немутируемых локалах, удаление grep-verified
zero-ref dead-символов / write-only / unused локалов, internal-linkage (`static`) для одно-TU функций.
~29 файлов, нетто −24 LOC. **Не скомпилировано.**

APPLIED:
- causal_pibt: const-локалы (pibt.cpp prev_loc/prev_orientation/orien_next_v/diff); удалены unused/write-only
  локалы (search.cpp expanded/generated/total_cross/vertex_flow/next_d1..2/decay_factor/next_neighbors;
  planner.cpp count); починен лживый doxygen (@param preprocess_time_limit убран; time_limit→end_time).
- epibt: `verify_operation` (operations.cpp) + `straple::get_paths` (operations_map.cpp) → `static`
  (одно-TU подтверждено: прочие ссылки — комментарии).
- epibtx: уточнён частично-stale комментарий g_epibtx_debug_trace/g_epibtx_debug_tick.
- msepibtx: comment-фикс try_build_recurse→try_build_at (pmsepibtx_lns9.hpp, msepibtx_lns_allsteps.hpp).
- scheduler: 7 docstring-дефолтов синхронизированы с kDefaults (LNS sw3→1/sf70→10/obj0→2; LNS2 sw3→1/SUM→
  SOFT_MAKESPAN; hungarian sw2→1; topk K20→100, sw3→5; ssp sw3→1) — именно эти stale-docstrings занижали
  severity в improvement-аудите; удалён dead-локал best_new_edge (lns2 multi).
- environment: const-локалы (graph/map/robot/task/graph_guidance); починены лживые kLazyNotBuiltDist-комментарии
  → `manhattan × max_weight_` (реальный возврат Lazy get(), heuristic_matrix.cpp/.hpp:288-303); удалены dead
  TaskPool::gen_next_task + get_step_time.
- cross-module (orchestrator): та же ложь про kLazyNotBuiltDist починена в bridge/shared_env_bridge.cpp:521,
  scheduler/greedy/greedy_scheduler.cpp:55, planner/planner_dispatch.cpp:583.
- infra (utils+bridge+executor): 0 правок кода — весь backlog уже сделан в tier-1/PASS-2 либо отложен.

STILL DEFERRED (нужна сборка, либо replay-diff для hot-path):
- causal_pibt name-COLLISION dead-символы (MemoryPool::is_closed/free_node/close_node; HNode priority
  machinery compare_node/get_priority/set_priority/field; re_f/re_jam/equal_search_node;
  Int2/max_q/pqueue_min_f) — имена коллизят с живым s_node API; нужен компилятор.
- signature-level const (`Environment*`→`const Environment*`) — рябь по заголовкам/callee.
- ВСЕ hot-path dedup'ы (JV hungarian_min_sum ×4, rebuild_dp ×8, tick_oppool≈tick_dijkstra ~3700 LOC,
  set_room/set_maze, set_iron/set_game≈set_grid, op-weight aggregation, msepibtx portfolio) — replay-diff.
- include-hygiene (транзитивная зависимость — вкл. буквальный дубль `#include <unordered_map>` в
  executor_rolling_policy_common.cpp:17-18); bridge shared_env_bridge:548 always-false операнд (flagship bound);
  dead public API (get_score ×8, rolling_executor action_tag/queue_to_string — API judgement); tier-3.

Awareness (НЕ cleanup — поведение): LnsScheduler P95_SUM cur_score использует pair_contribution(raw d), а
obj_delta_*(d−thr) — рассинхрон базиса (= improvement-аудит #2); НЕ «чинить» без бенча.

REQUIRED next: `scripts/run_remote.sh` build для compile-verify PASS 3 (особенно 2 `static`-linkage правки
+ dead-symbol removals), затем flagship smoke.
