# PERF track — Performance & budget: where the per-tick budget goes and how to buy more search

Date: 2026-07-02. Track: perf. Idea prefix: PERF.

Files actually opened this session (all claims anchored in this code, not docs):
- `solution/src/planner/epibtx/epibtx.cpp` (full), `epibtx.hpp`, `epibtx_build.cpp`, `epibtx_solve.cpp`, `epibtx_score.cpp` (get_smart_dist_IMPL, update_score, recompute_objective_unbiased)
- `solution/src/planner/epibtx_lns/epibtx_lns.cpp` (try_build, solve, sweeps loop)
- `solution/src/planner/pepibtx/pepibtx_lns2.cpp` (full: ChainOverlay, chain_*, commit_chain, worker_loop_mt, solve_mt)
- `solution/src/planner/epibt/operations_map.{hpp,cpp}` (compute_op_paths, oneshot ring), `operations.cpp` (pool generator)
- `solution/src/planner/planner_metrics.hpp`, `solution/src/utils/time.hpp`, `solution/src/utils/tools.hpp` (launch_threads), `solution/src/utils/matrix.hpp`, `solution/src/utils/config.cpp` (get_config = function-local static)
- `solution/src/environment/graph.hpp` + `graph.cpp` (ActionReservation CSR, forward_edges, directed-edge id assignment), `environment/heuristic_matrix.hpp` (get(), Precomputed/Lazy)
- `solution/src/executor/async_step_planner.cpp` (worker_loop, DHM/TF budget theft), `executor/executor_dispatch.cpp` (STEP budget controller ~3186-3260, DEFAULT dispatch 80% haircut ~1295-1303)
- History: `loop_ideas/perf_loop/{PROMPT.md,iter1_march_v3.md,iter2_profile.md}`, `solution/readme/planners/baselines_refactors_perf.md`, `results_internals.md`

Ground truth carried over from perf_loop history (do not re-litigate):
- fulfill profile (per-solve): solve_loop 56.6% (get_used/add/remove scatter), seed 17.4%, init_smart_dist 11%, cleanup 10.5%. Hot path ~85% scatter/memory-latency-bound. Global `-march=v3` = zero; software prefetch = zero (OoO covers, dense tables fit L1/L2); DP-sharing (serial shared dp) = −27% dead.
- Measurement: solve_ms between-run noise ±15% on shared dev box → measure via **within-run `--env-sweep FLAG=0,1` finished on budget-bound LNS** (validated noise floor ±0.5% Σ8 dense / ±1.4% per-map). fulfill clean solve_ms needs `--parallel 1`.
- Reservation table sizes: dense used_pos ~49KB (L1) / used_edge ~196KB (L2) → no misses on dense; fulfill used_pos ~840KB / used_edge ~3.4MB (>L2) → cache lever exists ONLY at fulfill/iron scale.

STALE-MEMORY WARNING for reviewers: `LORR_OPMAP_LAZY_BUDGET_MB` / lazy global OperationsMap **no longer exists** — the global table was deleted (`operations_map.hpp:11-13`); EPIBTX now builds a per-robot local path store inside `init_smart_dist_dp` (`epibtx.cpp:1362-1379`), and mode-0 reservation enumeration reads a precomputed per-(node,action) CSR table `Graph::get_action_reservation` (`graph.hpp:57-88`, `epibtx.cpp:165-189`). Ideas below target the CURRENT architecture.

Causal chain all ideas rely on: EPIBTX_LNS / PEPIBTX_LNS are budget-bound (LNS spins until deadline) → any cycles freed from init/conflict-check/thread churn convert directly into more LNS sweeps/chains → higher `numTaskFinished`. Byte-identity of values is preserved by almost all ideas (pure speed), so risk is concentrated in "did it actually get faster", which the within-run env-sweep answers cheaply.

---

## Sub-theme A — allocation churn & data layout (the "fresh-ctor alloc artifact" family)

### PERF-01. Flatten the per-robot op-path store to fixed-stride flat arrays
- **Hypothesis**: killing ~N×|ops|×3 heap alloc/free per `init_smart_dist_dp` call (×2 per boundary with op_inherit) shrinks the init phase measurably and converts to more LNS budget on fulfill.
- **Mechanism**: `EPIBTX::init_smart_dist_dp` (`epibtx.cpp:1365-1379`) does `local_op_nodes_.assign(total, Path())` then per (r,op) `compute_op_paths` (`operations_map.cpp:20-47`) which constructs **3 fresh `std::vector<uint32_t>`** moved into the store — on fulfill (N=10000, |ops|≈25) that is ~750k malloc + ~750k free per init call, and `recompute_objective_unbiased` (`epibtx_score.cpp:693-697`) runs init **again** every boundary (op_inherit default-on). Replace `std::vector<Path> local_op_{nodes,edges,poses}_` (`epibtx.hpp:129-132`) with three flat `std::vector<uint32_t>` of size N×|ops|×depth, filled in place by a `compute_op_paths_into(uint32_t* …)` variant; `op_nodes_path/op_edges_path/op_poses_path` (`epibtx.cpp:43-65`) return `const uint32_t*` (depth is a compile-known small constant per run). Callers only do `path[d]` / `path.back()` → mechanical. Flag `LORR_EPIBTX_FLAT_OP_PATHS` keeping the old store as fallback (both paths compiled, default-off).
- **Expected effect**: fulfill/iron (large N, init ×2 per boundary): init_smart_dist phase (11% of solve, doubled by unbias-recompute) shrinks by the allocator share; finished + on fulfill via extra LNS sweeps; dense ≈ neutral (small N). Also removes the known DEFAULT-mode fresh-ctor alloc artifact (occ-bitset postmortem).
- **Effort**: M. **Risk**: values are byte-identical, so risk = "allocator was already cheap" (glibc fast-bins); mitigated by measuring phase_init_smart_dist_us before/after in one run.
- **Verify plan**: dense p64×t1 env-sweep FLAG=0,1 (byte-identity of finished Σ8 within ±0.5%) → fulfill-A/B p4×t16 10k ticks env-sweep, success = finished up outside 1-3% or `phase_init_smart_dist_us` down >20% with finished not down.

### PERF-02. Make `recompute_objective_unbiased` proportional to biased rows only
- **Hypothesis**: the per-boundary unbias recompute (op_inherit default path) redoes 100% of init work although paths cannot change and only rows with a non-zero inherited seed differ — skipping the rest halves the doubled init cost byte-identically.
- **Mechanism**: `recompute_objective_unbiased` (`epibtx_score.cpp:693-697`) calls full `init_smart_dist_dp()` + `init_robot_desires()`. Inside the same boundary robots[r].node has NOT changed since pass 1, so (a) the local op-path rebuild (`epibtx.cpp:1365-1379`) and (b) the `pos_to_robot_` refill (`epibtx.cpp:1351-1357`) are exact no-ops recomputed from identical inputs; and (c) the inherit bias enters `get_smart_dist_IMPL` only under `inherited_seed_[r] != 0` (`epibtx_score.cpp:604-605`), so dp rows and the `robot_desires[r]` sort of agents with `inherited_seed_[r]==0` are already unbiased. Add `recompute_objective_unbiased_light()`: skip path/pos_to_robot rebuild, recompute dp+sort only for r with `inherited_seed_[r]!=0`. Flag `LORR_EPIBTX_UNBIAS_LIGHT` default-off.
- **Expected effect**: all maps with op_inherit (default): removes ~one full init per boundary minus the biased fraction; on fulfill init≈11% of solve → up to ~5-8% solve-time reduction → more LNS. Byte-identical by the bias gate.
- **Effort**: S-M. **Risk**: hidden dependence of IMPL on something that changed between pass1 and unbias (e.g. movement_heatmap commit inside `EPIBTX::solve` at `epibtx_solve.cpp:367-407` mutates the heatmap AFTER pass 1 when stuck_lambda>0). Guard: light path only when stuck/congestion/tflow lambdas are 0 (flagship default), else fall back to full recompute.
- **Verify plan**: dense p64×t1 env-sweep =0,1 byte-identity check, then fulfill-A/B p4×t16 env-sweep, finished + phase_init_smart_dist_us.

### PERF-03. Sparse reset of `pos_to_robot_` (O(N) instead of O(map_size))
- **Hypothesis**: on iron (3.4M cells) the `pos_to_robot_.assign(map_size, -1)` memset (~13.6MB) twice per boundary is measurable waste; clearing only the previously set N cells makes it O(N).
- **Mechanism**: `init_smart_dist_dp` (`epibtx.cpp:1351-1357`) refills the whole vector each call. Keep a member `pos_to_robot_set_cells_` (the ≤N cells written last time); on re-init, clear exactly those, then write the new N. First call still does the full assign. Same trick class as the existing `cleanup_used_via_prev_paths` (`epibtx.cpp:918-985`) which replaced the O(map×depth) fill for used_pos/used_edge — this is the one fill that pattern missed.
- **Expected effect**: iron/orz (huge maps) — removes 2×O(map) per boundary from the init phase; fulfill small effect; dense none.
- **Effort**: S (quick win). **Risk**: near-zero (byte-identical final array); only bug risk is missing a write path — `pos_to_robot_` is written solely in this loop.
- **Verify plan**: byte-identity smoke on dense p64×t1 env-sweep; effect read on iron 10k p1×t16 via phase_init_smart_dist_us and finished (iron noise 1-3%).

### PERF-04. Flatten `smart_dist_dp` to a contiguous Matrix<int64_t>
- **Hypothesis**: one indirection less on the two `smart_dist_dp[r][…]` loads executed by every `update_score` (i.e. every add_path/remove_path, millions per LNS solve) plus row locality gives a small but real speedup of the dominant solve_loop phase.
- **Mechanism**: `epibtx.hpp:123` declares `std::vector<std::vector<int64_t>> smart_dist_dp`. `update_score` (`epibtx_score.cpp:699-701`) reads `smart_dist_dp[r][0]` and `[desired]` per call; `PEPIBTX_LNS2::chain_add_path/chain_remove_path` (`pepibtx_lns2.cpp:417,461`) do the same in the MT flagship path. Replace with `Matrix<int64_t>` (`utils/matrix.hpp` already row-major contiguous, `assign_shape_fill` reuse-friendly); `get_smart_dist` becomes `data[r*ops+d]`. The shared-init ctor copy (`epibtx.cpp:1321`) becomes one memcpy instead of N vector copies (micro/tick family users, `pepibtx_micro_lns.cpp:81-98`).
- **Expected effect**: all LNS-bound maps, ~1-3% of solve_loop (two dependent loads → one), plus init-side: `smart_dist_dp[r].assign()` per row disappears. Within-noise risk is real; cheap to test.
- **Effort**: S-M (mechanical; several subclasses touch the member). **Risk**: neutral result; touches many files (micro/tick/astar family use `get_smart_dist_dp_ref`).
- **Verify plan**: dense env-sweep p64×t1 finished Σ8 (needs >±0.5%) + fulfill-A/B p4×t16 env-sweep.

### PERF-05. Cross-boundary op-path memoization keyed by `robots[r].node` (NOT solution warm-start)
- **Hypothesis**: on congested maps a large share of agents did not move between boundaries (planner-wait ~45% of ticks on fulfill per E-track notes; node unchanged), so their op-path rows recompute to identical values — a per-row node stamp skips that recompute.
- **Mechanism**: in `init_smart_dist_dp` (`epibtx.cpp:1370-1379`) keep `path_store_node_stamp_[r]`; if `robots[r].node == stamp` skip `compute_op_paths` for that r (dp values are still recomputed every boundary — they depend on target/DHM/heatmap; ONLY the geometric paths are memoized, which are a pure function of node). This is data-structure reuse of a deterministic pure function — explicitly NOT plan/solution inheritance (no desires/horizon state crosses the boundary). Flag `LORR_EPIBTX_PATH_MEMO`.
- **Expected effect**: fulfill/iron congested phases: skips the compute_op_paths share of init for the stationary fraction (often 30-50%); compounds with PERF-01 (flat store makes "skip" free — no per-Path vectors to preserve).
- **Effort**: S-M. **Risk**: none for correctness (paths are f(node) only — verified: `compute_op_paths` reads only graph topology); payoff bounded by stationary fraction.
- **Verify plan**: byte-identity on dense env-sweep; fulfill-A/B env-sweep finished + phase_init_smart_dist_us.

## Sub-theme B — hot-loop micro-costs (config & clock reads)

### PERF-06. Hoist per-call config/gate ladders out of the M-calls-per-solve functions
- **Hypothesis**: `get_config()` (function-local static, `config.cpp:586-595`) plus multi-flag gate ladders are evaluated per call in functions invoked 10⁵-10⁷ times per solve; caching per-solve snapshots in members removes a constant few-% overhead byte-identically.
- **Mechanism**: (a) `update_score` (`epibtx_score.cpp:710-717`) loads `get_config().planner.epibtx` + evaluates obj_follow/obj_arrive gates on EVERY add/remove_path even when both λ=0 (default); (b) `for_each_op_reservation` (`epibtx.cpp:166-189`) reads `get_operations()`, `get_graph()`, `get_config().planner.epibt.depth` on every `get_used`/`add_path`/`remove_path`; (c) `build_impl` re-reads `get_config().planner.epibt.revisit` per blocker check (`epibtx_build.cpp:341,76`); (d) `get_smart_dist_IMPL` (`epibtx_score.cpp:7-146`) walks ~15 λ-gates (tflow/dijkstra/congestion/stuck/compress…) per (r,op) — N×|ops| per init. Cache a POD snapshot (depth, revisit, ops ptr, graph ptr, active-λ struct) in EPIBTX members refreshed in `clear()`/ctor (pattern already used for `reservation_mode_`, `multi_conflict_enabled_` — `epibtx.cpp:1257-1262`). EPIBTX_LNS `consider()` calling `lns_strict_consider()` env-static per accept (`epibtx_lns.cpp:185-190`) gets the same treatment.
- **Expected effect**: all maps, a few % of solve_loop + init; largest relative effect on dense/small maps where per-call work is tiny. Byte-identical.
- **Effort**: S-M. **Risk**: neutral (loads are cheap and branch-predicted); config mutability (set_planner_mode etc.) — snapshots must refresh per clear(), which they do.
- **Verify plan**: dense p64×t1 env-sweep finished Σ8 (>+0.5% = win) + fulfill env-sweep; also compare planner.epibtx.solve_ms_avg within one run.

### PERF-07. Batch deadline checks: countdown instead of `% 4 == 0` + per-agent `get_now()`
- **Hypothesis**: steady_clock reads dominate a small but real slice of budget-bound solve loops (per-agent in three sweep loops + per-entry in recursion), and checking every K=32-64 events with a decrementing counter buys back ~1-5% of LNS iterations at bounded overshoot risk.
- **Mechanism**: call sites verified: `EPIBTX::solve` main loop checks `get_now() >= end_time` per agent (`epibtx_solve.cpp:154-157`) and per agent per WAIT_RETRY pass (`:200-215`); `build_impl` entry checks `recursion_counter % 4 == 0 && get_now()…` (`epibtx_build.cpp:136`) — but `recursion_counter` is reset to 0 per `build()` (`epibtx_build.cpp:632`) so every chainless build_impl entry (the common case) pays a clock read; `EPIBTX_LNS::try_build` same pattern (`epibtx_lns.cpp:193`) plus per-agent `get_now()` per sweep (`:458,499`); `worker_loop_mt` reads the clock every iteration (`pepibtx_lns2.cpp:912`). Replace with a member countdown (`if (--time_check_countdown_ == 0) { countdown_ = K; check clock; }`) sized so worst-case overshoot ≤ ~1ms. Flag `LORR_EPIBTX_TIME_CHECK_STRIDE=K` (0 = current behavior).
- **Expected effect**: dense/small maps with huge sweep counts (LNS runs thousands of sweeps in a 3000ms budget window): 1-3% more sweeps; fulfill: fewer clock reads in seed/solve. Deterministic-ish improvement in iterations/ms.
- **Effort**: S (quick win). **Risk**: budget overshoot → in STEP a block > move_time_limit creates dead ticks (`executor_dispatch.cpp:3194-3199`); mitigate with small K and keeping the per-sweep boundary check exact.
- **Verify plan**: dense env-sweep K=0 vs 32 (finished Σ8 + lns sweeps stat `diag_lns_sweeps`); then fulfill-A/B; watch build_timeout_run_ and dead-tick symptoms (q4_q1_ratio).

### PERF-08. Per-robot HM target-row pointer hoist in the dp fill
- **Hypothesis**: `get_hm().get(end_node, target)` per (r,op) redundantly resolves `pos_to_row_[target]` + row base N×|ops| times; hoisting the row pointer once per robot removes one indirection and one multiply from the 11% init phase.
- **Mechanism**: `HeuristicMatrix::get` Precomputed branch (`heuristic_matrix.hpp:266-279`) computes `row = pos_to_row_[target_pos]` then `matrix_flat_[row*stride + source_node]` per call. In `init_smart_dist_dp`'s worker the target is fixed per r (`epibtx_score.cpp:14,19`). Add `get_row_base(target) -> const uint16_t*` (nullptr for Lazy/ALT kinds → fall back to get()) and use `row[node]` inside `get_smart_dist_IMPL` via a per-r prefetch parameter, or restructure IMPL to take a precomputed `dist_hm` supplier. Also applies to `obj_path_progress` per-step lookups (`epibtx_score.cpp:129-130`).
- **Expected effect**: fulfill/iron init phase −10-20% of its HM-lookup share; dense small. Byte-identical.
- **Effort**: S. **Risk**: API leak of HM internals (row type u16) — keep it an opaque view; Lazy kind must fall back (bos/orz use Lazy? verify per map at runtime via kind_).
- **Verify plan**: fulfill-A p1×t16 solve_ms/phase_init compare within env-sweep run + finished neutrality on dense.

## Sub-theme C — reservation-table cache density (attacks the 56.6% solve_loop phase on large maps)

### PERF-09. uint16 owner ids in `used_pos`/`used_edge` (halve the conflict-table footprint)
- **Hypothesis**: on fulfill used_edge≈3.4MB (>L2; iter2 sizing) and the solve_loop is scatter-latency-bound, so halving the bytes touched per conflict check (u32→u16 owner ids) raises the L2/L3 hit rate and buys LNS iterations — the one cache lever iter2 left open, implemented far cheaper than the "bitset reservation" rewrite.
- **Mechanism**: `Matrix<uint32_t> used_pos/used_edge` (`epibtx.hpp:157-160`); fleets are ≤10000 agents (max fulfill-A) << 65534 → owner fits u16 with sentinels 0xFFFF (vacant) / 0xFFFE (multi). Parameterize the owner type (alias + constexpr sentinels), touch `get_used`/`add_path`/`remove_path`/`for_each_op_reservation` callbacks (`epibtx.cpp:382-616`), seed/cleanup (`:918-1220`), undo journal `old_value` (u32 field can stay), and the MT atomic path — `std::atomic_ref<uint16_t>` is valid and lock-free on x86 (`pepibtx_lns2.cpp:271-311` linearizes over the same buffers). Runtime fallback to u32 when `robots.size() >= 65534`. Flag `LORR_EPIBTX_RESV_U16` default-off. **Differentiation from dead axis #10 (occ-bitset)**: the bitset added a SECOND overlay structure with extra writes per add/remove and was neutral; this SHRINKS the single existing structure — zero extra maintenance, strictly fewer bytes per access.
- **Expected effect**: fulfill/iron only (dense already fits L1/L2 → expect exactly 0 there, which doubles as the control): solve_loop misses down → more LNS chains; target +1-3% finished on fulfill.
- **Effort**: M. **Risk**: occ-bitset precedent suggests get_used may be less miss-bound than sizing implies (many hits are re-touched lines); u16 atomics on MT path need care (tearing across the u32 journal is not an issue — journal stores values, not pointers).
- **Verify plan**: dense env-sweep first (must be byte-identical finished, expect Δ≈0), then fulfill-A/B p4×t16 env-sweep =0,1; success = finished up >1-3% band or clean p1 solve_ms drop.

### PERF-10. Pack the ActionReservation CSR header into one cache line per (node,action)
- **Hypothesis**: each `get_action_reservation` resolves next_node + 2 cell offsets + 2 edge offsets from FIVE parallel arrays (≥3 distinct cache lines), serialized per depth by the `next_node` data dependency — packing the header into a single 16B record cuts header misses ~3× in the hottest call.
- **Mechanism**: `graph.hpp:67-71` declares `action_resv_next`, `action_resv_cell_off`, `action_resv_cell_data`, `action_resv_edge_off`, `action_resv_edge_data`; `for_each_op_reservation` (`epibtx.cpp:165-189`) walks depth 3 with `node = resv.next_node` dependency. Replace the three header arrays with one `struct ResvHeader { uint32_t next_node; uint32_t cell_off; uint32_t edge_off; uint16_t cell_count; uint16_t edge_count; }` (16B, one line covers header i and usually i+1..3 = all 4 actions of the node); data arrays unchanged. `build_action_reservations` (`graph.cpp`) fills it. Byte-identical enumeration.
- **Expected effect**: fulfill/iron solve_loop (get_used dominant): fewer serialized misses per conflict check; dense ~0 (tables cached). Compounds with PERF-09.
- **Effort**: M. **Risk**: header for (node,action) i and i+1 already sit adjacent in the current off arrays, so the win is only the cross-array line count; could be ≤1%.
- **Verify plan**: fulfill-A/B env-sweep finished + p1×t16 solve_ms; dense as byte-identity control.

### PERF-11. Route the MT chain ops through the precomputed reservation table
- **Hypothesis**: the flagship MT LNS phase (PEPIBTX_LNS) still enumerates resources the OLD way — `op[]` + `op_nodes_path` + `op_poses_path` + `get_forward_edges` + a per-call `get_config().planner.epibt.depth` — while base EPIBTX already reads the single-pass CSR table; unifying makes every chain conflict-check cheaper in exactly the code that consumes the fulfill LNS budget.
- **Mechanism**: `chain_get_used` / `chain_add_path` / `chain_remove_path` (`pepibtx_lns2.cpp:329-464`) re-derive per depth: poses_path lookup, nodes_path lookup, op[depth] compare, forward_edges array scan with `edge_id==0` skips. Rewrite them on top of `Graph::get_action_reservation` exactly like `for_each_op_reservation` (`epibtx.cpp:165-189`) — same resources by construction (the table bakes f_edge_mask; comment at `epibtx.cpp:171-175` documents byte-equivalence on validated ops). Also hoists the per-call config/depth reads (overlaps PERF-06 scope for the MT path).
- **Expected effect**: fulfill (MT LNS phase = the throughput engine there): per-chain cost down → more chains/commits per budget; dense via EPIBTX_LNS unaffected (already on the table).
- **Effort**: M. **Risk**: subtle divergence for off-grid/invalid ops (chain code has its own `to_pos==0` continue semantics at `pepibtx_lns2.cpp:392-395`) — must keep observational equivalence; MT correctness is guarded by existing `LORR_PEPIBTX_LNS2_VERIFY` consistency checker (`pepibtx_lns2.cpp:1035-1075`).
- **Verify plan**: run with VERIFY=1 smoke (0 mismatches), then fulfill-A/B p4×t16 env-sweep finished; PEPIBTX_LNS2_STATS iterations/commit_ok per budget as the mechanism check.

### PERF-12 (contrarian). Directed-edge id clustering for co-accessed forward sets
- **Hypothesis**: the 6 directed edges of one FORWARD reservation get ids in map-discovery order (`graph.cpp:77-87`) that differ by ~4×cols, so one conflict check touches up to 6 distinct used_edge cache lines; renumbering ids so edges incident to the same cell sit contiguously packs those 6 rows into ~2 lines.
- **Mechanism**: after graph build, apply a permutation to directed edge ids: group by min-incident-cell in row-major order (each directed edge belongs to exactly one ordered pair (a_pos,b_pos)); remap `to_directed_edge` (`graph.cpp:83-86`), `forward_edges` (`graph.cpp:132-160`), `directed_edges_size` unchanged; `used_edge` row order changes but semantics identical. One-time O(E log E) at preprocess (free — 30-min budget idles). Flag `LORR_EPIBTX_EDGE_CLUSTER`.
- **Expected effect**: fulfill/iron get_used/add/remove edge-side misses down (edge table is the >L2 one). Honest odds: uncertain — the 6-set spans two cells (A and B) plus perpendicular neighbors, so perfect locality is impossible; expect anywhere from 0 to a few %.
- **Effort**: M. **Risk**: high chance of neutral; mixes poorly with PERF-09/10 A/B attribution (test separately).
- **Verify plan**: fulfill-A/B env-sweep =0,1; dense as zero-control; drop immediately if Σ within noise.

## Sub-theme D — threading: churn, contention, oversubscription

### PERF-13. Persistent worker pool behind `launch_threads`
- **Hypothesis**: spawning and joining fresh `std::thread`s (~50-100µs each) 3-5 times per boundary (init_smart_dist_dp, init_robot_desires, MT construction round(s), MT LNS phase, DHM recompute) wastes ~1-5ms per boundary — a few % of typical STEP budgets (80-480ms) — and a parked pool with cv/futex wakeup reclaims it.
- **Mechanism**: `launch_threads` (`tools.hpp:13-27`) creates `std::vector<std::thread>` per call. Call sites per boundary verified: `epibtx.cpp:1391` (init dp), `epibtx.cpp:1468` (desires), ×2 with op_inherit unbias recompute (PERF-02 reduces that), `pepibtx_lns2.cpp:1155` (construction rounds ≤4) and `:1205` (LNS phase), plus DHM/partition recompute internals. Implement a process-wide `ThreadPool::run(n, fn)` with parked workers (condition_variable, generation counter), same chunking semantics and same thread indices; `launch_threads` forwards to it under flag `LORR_THREAD_POOL=1`, default-off.
- **Expected effect**: fulfill/iron (threads=16 per instance, frequent boundaries): 1-3ms per boundary back to solve; small maps run threads=1 → no-op there. Also removes repeated 8-16-thread create/destroy churn that contributed to the historical oversubscription incidents.
- **Effort**: M. **Risk**: lifetime/shutdown ordering (static pool vs static planners), nested `launch_threads` (portfolio builds instances with threads=0 exactly to avoid nesting — pool must keep that contract); TLS-dependent code inside workers (oneshot ring is thread_local — fine, any pool thread has its own).
- **Verify plan**: fulfill-A p1×t16 env-sweep =0,1: solve_ms_avg and finished; iron smoke for RAM/threads sanity; dense p64×t1 neutrality.

### PERF-14. MT-LNS plateau early-stop → return the tail of the budget as real time
- **Hypothesis**: `worker_loop_mt` spins uniformly-random re-picks until `end_time` with no convergence detection, while the simulator does not sleep — on maps where MT-LNS plateaus early, exiting at the plateau unblocks `wait_until` sooner and avoids the documented block→dead-tick conversion without shrinking the budget cap for boundaries that do need it.
- **Mechanism**: `worker_loop_mt` (`pepibtx_lns2.cpp:905-940`) has `while (get_now() < end_time)` only; `EPIBTX_LNS::solve` sweep loop (`epibtx_lns.cpp:499-522`) likewise runs to deadline (with anneal_tol=0 default it keeps shuffling after `strict_converged`). Dead-tick mechanism is documented at `executor_dispatch.cpp:3194-3199` (main blocked in wait_until > move_time_limit ⇒ dead ticks; historical maze-A 185→8 collapse). Add a shared no-progress detector: atomic `last_wrote_commit_us`; if `now - last_wrote > plateau_ms` (flag `LORR_PEPIBTX_LNS_PLATEAU_MS`, 0=off) workers return; single-thread LNS: break after K consecutive sweeps with `cur_score <= prev + 1e-6` AND no accepted sweeps (flag `LORR_LNS_PLATEAU_SWEEPS`). Main's `wait_until` (`async_step_planner.cpp:257-271`) wakes on DONE → earlier handoff.
- **Expected effect**: maze/room/tunnel in STEP-LNS configs (plateau-prone) — fewer dead ticks; fulfill mostly unaffected (LNS keeps finding commits). Complements, not replaces, the adaptive budget controller (`executor_dispatch.cpp:2398-2418`).
- **Effort**: S-M. **Risk**: shuffle-restarts DO escape plateaus sometimes (that is the design); too-small plateau_ms loses late wins — sweep the knob; in SYNC mode early return gives no benefit (ticks are fixed) but costs potential improvements → consider STEP-gating.
- **Verify plan**: dense + tunel p64×t1 env-sweep plateau=0 vs 300ms, watch finished + diag_lns_sweeps + dead-tick proxy (q4_q1_ratio, planner errors); fulfill neutrality check.

### PERF-15. Skip per-solve worker-context array resets via epoch counters
- **Hypothesis**: `ensure_worker_infra` zero-fills 3 arrays × N × K workers plus N claim stores every solve; carrying the monotonic `visited_counter` across solves makes the fills unnecessary and saves ~2MB of writes per fulfill boundary.
- **Mechanism**: `pepibtx_lns2.cpp:1008-1032` assigns `ctx.visited/visited_num/curr_visited` (N each) per worker per solve and resets `ctx.visited_counter = 0`. Epoch pattern: never reset `visited_counter`, persist contexts across solves (they already persist — `worker_contexts_` member), only re-assign when `robot_count` changes. Same for the base-class reset in `EPIBTX::clear` (`epibtx.cpp:1546-1548` assigns visited/visited_num/curr_visited) — `visited_counter` is already monotonic within a solve; make it monotonic across clears (u32 wrap needs a guard: on wrap, do one full clear).
- **Expected effect**: fulfill (N=10k, K=16): ~2MB fewer writes per boundary; small maps negligible. Micro but free and zero-risk with the wrap guard.
- **Effort**: S (quick win). **Risk**: visited_num semantics on first touch after carry-over (guarded by `visited[r] != visited_counter` reset at `pepibtx_lns2.cpp:513-515` — already correct for stale entries); wrap-around once per 4G solves.
- **Verify plan**: byte-identity on dense env-sweep; fulfill finished neutrality + solve_ms.

### PERF-16. Slim the MT commit critical section (measure-first)
- **Hypothesis**: with K=16 workers every accepted chain serializes on ONE `commit_mutex_` for validate+publish (+ best-snapshot copy when anneal on); if stats show meaningful commit wait, moving the validate pre-pass and write-list preparation outside the lock raises commit throughput.
- **Mechanism**: `commit_chain` (`pepibtx_lns2.cpp:642-697`): under the mutex it (1) re-validates every touched slot against shared state, (2) writes changed slots. Step 0 (already outside): no-op detection. Move outside: building a compact changed-entries list (avoid iterating all touched under lock); optionally a seqlock/version counter per… keep simple: optimistic pre-validate outside, lock, revalidate only changed entries (already done — validate loop only checks `cur != base` entries), so remaining win = smaller loop + avoiding `snapshot_best_if_due_locked` desires copy (N u32 under lock, anneal-gated, throttled 2ms — `pepibtx_lns2.cpp:703-717`). FIRST: run existing `LORR_PEPIBTX_LNS2_STATS=1` on fulfill to read commits_ok/commit_fail/claim_busy/stale rates; only implement if the mutex is hot.
- **Expected effect**: fulfill MT LNS phase; unknown until measured — could be 0 (chains are long, commits rare) or several % (short chains).
- **Effort**: M (after an S measurement step). **Risk**: correctness of the linearization point; do not touch if stats show low contention.
- **Verify plan**: stats run first (no code change); then fulfill-A/B env-sweep of the slimmed commit.

## Sub-theme E — budget policy & STEP interplay

### PERF-17. Construction/LNS budget-split knob inside solve_mt
- **Hypothesis**: with st_construct default-on the serial `EPIBTX::solve_multipass` construction runs with the FULL window deadline, so on heavy boundaries it can eat the whole window and starve the MT-LNS phase (skipped when remaining <5ms) — capping construction at α×window guarantees the LNS engine its share.
- **Mechanism**: `solve_mt` (`pepibtx_lns2.cpp:1141-1168`): `st_construct_enabled()` branch calls `EPIBTX::solve_multipass()` bounded only by member `end_time`; LNS phase gate at `:1187-1190` (`remaining_ms >= min_worker_budget_ms()` = 5ms default). Add `LORR_PEPIBTX_CONSTRUCT_FRACTION` (0=off): temporarily set `end_time = solve_start + α×window` around solve_multipass, restore after. Diagnostics already exist: `mt_construct_time_ms_` / `mt_lns_time_ms_` (`:1121-1122,1170,1211`) — first read them on fulfill to size the starvation before sweeping α∈{0.5,0.7}.
- **Expected effect**: fulfill-A (10k agents, construction ~140ms+ × passes): guaranteed LNS share on the boundaries that currently get none; small maps converge early → knob inert.
- **Effort**: S. **Risk**: truncated construction yields worse base plan than full multipass (the +8.17% st_construct win came from QUALITY construction) — α too small regresses; sweep carefully, keep default off.
- **Verify plan**: read mt_construct/mt_lns split from a stats run; fulfill-A/B p4×t16 env-sweep α=0 vs 0.7, finished.

### PERF-18 (contrarian). Reclaim the DEFAULT-dispatch budget haircut when HM sync is a no-op
- **Hypothesis**: DEFAULT/SYNC dispatch hard-codes hm_ms=10% + solver_ms=80% of exec_time_limit; on maps with Precomputed HM the sync slice is a structural no-op, so giving the solver 90-92% (still inside the same tick limit) is free search budget.
- **Mechanism**: `executor_dispatch.cpp:1295-1303`: `hm_ms = budget/10; solver_ms = budget*8/10; sync_hm_targets(env, sync_deadline)`. `HeuristicMatrix::sync_targets` is documented+implemented as no-op for Kind::Precomputed (`heuristic_matrix.hpp:309-311`). Add flag `LORR_DEFAULT_SOLVER_BUDGET_PCT` (default 80): when HM kind is Precomputed use pct, else keep 80. **Explicitly distinct from dead axis "SYNC full budget" (E1, −34%)**: E1 gave SYNC the multi-tick STEP cap (~480ms) blowing past the move window; this stays within the per-tick exec_time_limit and only re-slices its interior.
- **Expected effect**: SYNC/DEFAULT configs on precomputed-HM maps: +12% solver time per tick → more passes/LNS per tick. Flagship runs STEP on large maps, so the main beneficiaries are dense-group SYNC configs and any future SYNC submission.
- **Effort**: S (quick win). **Risk**: the 10% tail margin also absorbs result-conversion/handoff cost; overshoot ⇒ move deadline miss ⇒ dead ticks — sweep 85/90 before 92; Lazy-HM maps (orz/bos) must keep the sync slice.
- **Verify plan**: dense p64×t1 with LORR_PLANNER_MODE=DEFAULT env-sweep pct=80,90 — finished Σ8; confirm zero effect on STEP flagship.

### PERF-19 (contrarian). Move DHM/TrafficFlow recompute off the solve thread onto a dedicated service thread
- **Hypothesis**: the pre-solve DHM recompute steals min(remaining/3, 40ms) — and on WAREHOUSE deliberately UNCAPPED remaining/3 — from every 5th boundary's solve budget; a dedicated background thread with a double-buffered field returns that time to solve while keeping the field equally fresh.
- **Mechanism**: `async_step_planner.cpp:664-693`: pre-solve path computes `compute_budget = max(30ms, remaining/3)` (warehouse uncap at `:678-686`) and runs `recompute_dijkstra` synchronously on the worker before `planner->get()`; TF compute similarly takes up to 30% (`:429-446`). The project already has the exact pattern to copy: the tflow follow-service (`get_epibtx_tflow().ensure_running()` + `publish_input`, `:503-505`) — a background thread + immutable snapshot swap. Port reactive DHM to `DhmService`: worker publishes targets+heatmap snapshot, service recomputes into a back buffer, atomically swaps a `shared_ptr<const Field>`; `get_smart_dist_IMPL` grabs the snapshot once per init (like `tflow_follow_snap_`, `epibtx.cpp:1341-1346`). Flag `LORR_DHM_SERVICE=1` default-off. **Differentiation from Run F (post-solve recompute, neutral)**: post-solve still ran on the SAME thread inside the same boundary window (slack-dependent); a service thread overlaps recompute with BOTH solve and main-tick execution and frees the warehouse-uncapped remaining/3 every recompute boundary.
- **Expected effect**: fulfill (DHM active by warehouse gate, recompute_every=5, budget uncapped): solve gets back up to a third of the window on recompute boundaries → LNS sweeps up; iron unaffected (DHM hard-off).
- **Expected magnitude**: throughput on fulfill +0.5-2% if the theft is real; measurable directly via mt_lns_time_ms_/window.
- **Effort**: M-L. **Risk**: field staleness +1 boundary (currently the recompute reads the freshest heatmap; service adds a lag — DHM tolerates staleness by design, recompute_every=5 already implies 5-tick lag); thread-safety of DynamicHeuristicMatrix reads (currently same-thread by construction — must switch consumers to snapshot pointers); one more thread on the 32-vCPU eval box.
- **Verify plan**: fulfill-A/B p4×t16 env-sweep =0,1, finished + solve window stats; iron/orz smoke (service must stay off where DHM off).

### PERF-20. Budget-aware pass gating in solve_multipass (skip doomed extra passes)
- **Hypothesis**: passes 2-4 of `solve_multipass` are only worth starting if the remaining budget covers a meaningful fraction of a measured pass cost; starting a pass with 5% of its cost left burns time in partial sweeps that mostly re-touch already-converged agents, and (in EPIBTX_LNS/PEPIBTX_LNS) that tail is better spent in the LNS phase.
- **Mechanism**: `solve_multipass` (`epibtx_solve.cpp:548-579`) loops `pass < max_passes` with only the score-improvement break; each inner `EPIBTX::solve()` degrades gracefully via per-agent end_time checks but still pays seed/sort/bookkeeping. Measure pass-1 wall time (Timer already available), before each subsequent pass require `remaining > β × pass1_ms` (flag `LORR_EPIBTX_PASS_MIN_FRACTION`, 0=off, try β=0.3); when the gate fails inside EPIBTX_LNS::solve/solve_mt context, fall through to the LNS loop immediately (which uses leftover budget natively).
- **Expected effect**: maps where boundary budget ≈ pass cost (fulfill-A plain-EPIBTX ~140ms/pass on 480ms windows; SYNC small budgets): reallocates dead partial-pass time to LNS. Neutral where passes converge early (score break already fires).
- **Effort**: S-M. **Risk**: a partial pass sometimes fixes precisely the contested agents near order tail — losing that could cost; strictly flag-gated sweep.
- **Verify plan**: fulfill-A/B env-sweep β=0 vs 0.3 (finished, diag build_timeout down); dense SYNC config secondary.

---

## Priority shortlist (my ranking by expected-value/effort)
1. PERF-02 (unbias-light — pure waste removal on default path, S-M)
2. PERF-01 + PERF-05 (path-store flattening + memo — the alloc-churn family, proven artifact)
3. PERF-13 (thread pool — structural, helps every threaded phase)
4. PERF-09 (u16 reservations — the one open cache lever on the 56.6% phase)
5. PERF-06/07 (clock + config hoists — cheap, compounding)
6. PERF-17 (construction fraction — S, diagnostics already in place)

## Explicit non-overlap with DEAD AXES
- No per-tick reservation, no candidate reordering, no consider()-gates, no per-map backends.
- PERF-05/PERF-02 are pure-function memoization (geometry/values identical by construction), NOT solution warm-start (no desires/horizon state crosses boundaries beyond what op_inherit already ships).
- PERF-09 ≠ occ-bitset (shrinks the existing single structure vs adding an overlay; targets only >L2 maps).
- PERF-18 ≠ E1 full-budget (stays inside per-tick exec_time_limit); PERF-19 ≠ Run F post-solve (dedicated thread, not same-thread slack).
- No SIMD/prefetch anywhere (iter1/iter2 refuted); layout ideas reduce line COUNT, not latency per line.
