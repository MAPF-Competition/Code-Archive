# HEURISTICS track — idea draft (2026-07-02)

Track: Heuristics & memory — HM / DHM / partition-DHM / ClusterPDB / preprocess budget.
Author: idea-generation agent (ideas-only campaign; no code changed, no runs).

Files actually opened this session (all claims anchored there):
- `solution/src/environment/heuristic_matrix.cpp` (full) + `heuristic_matrix.hpp` (full)
- `solution/src/environment/dynamic_heuristic_matrix.{cpp,hpp}` (full)
- `solution/src/environment/partition_dynamic_heuristic_matrix.{cpp,hpp}` (full)
- `solution/src/environment/cell_openness.{cpp,hpp}`, `map_topology.hpp`, `movement_heatmap.hpp`
- `solution/src/environment/graph.cpp` (node layout), `graph.hpp` (skim)
- `solution/src/planner/epibtx/epibtx_score.cpp` (full — HM/DHM apply site)
- `solution/src/executor/async_step_planner.cpp:480-700` (DHM recompute scheduling)
- `solution/src/executor/executor_dispatch.cpp:437-815` (heatmap collector, WAIT branch)
- `solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp:100-249` (scheduler-DHM)
- `solution/src/bridge/shared_env_bridge.cpp:399-850` (preprocess flow, `ensure_backend`, ignored budget)
- `solution/src/utils/config.{hpp,cpp}` (HeuristicMatrixConfig, stuck_*/dijkstra_* blocks)

History read (to avoid repeats): `solution/readme/heuristics/{results,baselines,iron_hm}.md`,
`loop_ideas/partition_dhm_iter1_results.md` (incl. FINAL verdict — partition-DHM parked as planner
apply), `loop_ideas/dhm_fulfill/iter9_coverage_budget.md` (DHM-on-fulfill dimension space EXHAUSTED:
coverage/budget NOT a lever), `loop_ideas/dynamic_hm/iter12_results.md` grep (post-solve ≈ pre-solve,
Run F), `loop_ideas/dynamic_hm/iter18_fulfill.md`, `loop_ideas/scheduler_dhm/iter0_results.md`,
`loop_ideas/static_congestion_hm/iter1_results.md` (static bake = regression).

Hard constraints respected: no DHM env-knob tuning on fulfill (dead axis 7), no ClusterPDB rotations
(dead 12), no heatmap cap/scale (dead 13), no per-map backend dispatch (single-effect flags only),
everything behind default-off runtime config flags (`config.hpp` + env), unmodifiable files untouched.

Side observations (doc-vs-code, not throughput ideas — report separately):
1. `config.heuristic_matrix.threshold_gib` / `manhattan_fallback_cells` are parsed
   (`config.cpp:548-549`) but never read by `init_hm()` — backend selection is MapType-only
   (`heuristic_matrix.cpp:1684-1746`). The bridge comment `shared_env_bridge.cpp:410-412`
   ("init_hm auto-selects via threshold_gib") is stale; `Kind::Lazy` is unreachable via policy.
2. `alt_landmarks` config comment says "preprocessTimeLimit=30s" (`config.hpp`, HeuristicMatrixConfig)
   — contradicts the ~30-min budget confirmed in `iron_hm.md` ("preprocess-бюджет 30 мин").
3. `init_from_shared_env` discards the budget: `(void)preprocess_time_limit_ms;`
   (`shared_env_bridge.cpp:850`) — nothing in the codebase ever schedules against it.

---

## Sub-theme A: iron ClusterPDB (distance-oracle resolution = the proven iron lever)

### HEURISTICS-01. Bench the untested ClusterPDB cluster_size=9 point on iron
- **Hypothesis**: the monotone finer-clusters→more-finished trend (c16 17259 → c12 18055 → c10 18571 →
  c8 19160, `iron_hm.md`) has an unswept point c9 that fits eval RAM and lands +1.5-3% over the shipped c10.
- **Mechanism**: env-only. `LORR_HM_CLUSTER_SIZE=9` (wiring `config.cpp:554`; grow loop
  `heuristic_matrix.cpp:307-342`; triangular alloc `heuristic_matrix.cpp:437-455`). Cluster count scales
  ~1/size: 234032×10/9 ≈ 260k clusters → triangular u16 ≈ 63 GB (between c10's 51 GB and c8's 85 GB),
  peak RSS est. ~93-97 GB vs 128 GB limit (c8's 115 GB was the disqualifier, not its score).
- **Expected effect**: iron only (ClusterPDB is iron-gated, `heuristic_matrix.cpp:1705-1734`). ~+1.5-3%
  finished via the documented fewer-ties mechanism (`iron_hm.md`: тоньше MOVES-граница → лучше градиент).
- **Effort**: S. **Risk**: RSS estimate overshoots → memory pressure slows steps (c8 symptom); must log
  peak RSS; if >110 GB, unshippable and idea dies cleanly.
- **Verify plan**: `run_remote.sh` iron, 10000 ticks, `--parallel 1 --threads 16`,
  `--env-sweep LORR_HM_CLUSTER_SIZE=10,9`; 2 runs max, report spread + peak RSS.

### HEURISTICS-02. A/B the already-implemented compact-grow ClusterPDB on iron
- **Hypothesis**: centroid-compact growth (min-heap frontier by dist² to running centroid,
  `heuristic_matrix.cpp:343-408`) yields smaller cluster diameters than FIFO BFS grow at equal size →
  tighter min-over-pairs `block_dist_` → fewer HM ties → iron finished up. Implemented, default-off,
  never benched (live lead "compact grow untested").
- **Mechanism**: env-only. `LORR_HM_CLUSTER_COMPACT_GROW=1` (`config.cpp:555`, default false per
  `HeuristicMatrixConfig` comment block). Zero code.
- **Expected effect**: iron +0.5-2%; RAM ~unchanged (same target size; verify cluster count in the
  DEBUG_LOG at `heuristic_matrix.cpp:442-445` — compact grow can strand slivers → slightly more clusters).
- **Effort**: S. **Risk**: stranded-sliver fragmentation inflates `num_blocks_` → matrix grows
  quadratically; also stale-key frontier (documented in code comment 344-350) may under-compact.
- **Verify plan**: iron 10k p1t16, 2×2 grid `LORR_HM_CLUSTER_SIZE={10,9} × LORR_HM_CLUSTER_COMPACT_GROW={0,1}`,
  serial; compare finished + num_blocks + build wall (log line `heuristic_matrix.cpp:548`).

### HEURISTICS-03. Cell-space ALT lower-bound layer inside ClusterPDB get()
- **Hypothesis**: `max(manhattan, block_dist, ALT_cell)` is a strictly tighter admissible moves-only
  bound than the current `max(manhattan, block_dist)` (`heuristic_matrix.hpp:185-198`) — it attacks the
  measured aggregation_gap (min-over-pairs collapse, `BlockPdbGapStats` `heuristic_matrix.cpp:758-839`)
  on long wrap-around queries, cutting ties exactly like bs6→bs4 (+36%) and cluster10 (+4.2%) did.
- **Mechanism**: at BlockPDB/ClusterPDB construction add K≈4-8 landmarks (farthest-point, pattern of
  `pick_landmarks` `heuristic_matrix.cpp:1552-1655`) with **walls-only CELL BFS** rows (pattern of
  `physical_bfs_reachable_cells` `heuristic_matrix.cpp:117-155`, distances instead of bools), stored
  compact via `pos_to_row_` (K × F × u16 ≈ 8×2.2M×2B = 35 MiB on iron — negligible vs 51 GB).
  `get()` adds `max_l |dl[src_cell] − dl[tgt_cell]|` into the max. Crucially **cell-space ⇒
  orientation-INDEPENDENT** — immune to the documented PIBT rotation pathology (`iron_hm.md`: any
  orientation-dependent perturbation, even +1, cost −9.6..−72%). Flag `LORR_HM_CLUSTER_ALT_K` (default 0 = off,
  byte-identical).
- **Expected effect**: iron +1-4% (navigation-limited map; tighter bound = better gradient); no effect
  elsewhere (backend iron-only).
- **Effort**: M. **Risk**: hot-path cost — +K u16 loads per `get()`; mitigate with K≤8 and early-exit
  when the running max already exceeds the ALT bound possible (landmark bound ≤ diameter). ALT rarely
  beats exact-min `block_dist` for near pairs; the win concentrates on long queries — could be diluted.
- **Verify plan**: first offline: extend `run_blockpdb_diraware_diagnostics` (`heuristic_matrix.cpp:1014-1165`)
  to print aggregation_gap with/without ALT layer (no throughput run needed to falsify); then iron 10k
  p1t16 `LORR_HM_CLUSTER_ALT_K={0,4,8}`.

### HEURISTICS-04. Constrainedness-adaptive cluster sizing (fine in corridors, coarse in the open)
- **Hypothesis**: HM resolution only matters where walls constrain paths; spending the quadratic
  (num_blocks²) memory budget non-uniformly — small clusters in high-constrainedness zones, large in
  open zones — buys cluster8-grade corridor resolution at ≤cluster10 RAM.
- **Mechanism**: in the grow loops (`heuristic_matrix.cpp:307-342` / `343-408`) make per-cluster target
  size a function of seed constrainedness: `size(seed) = round(base_size × (0.5 + openness(seed)))` with
  `openness = 1 − get_cell_constrainedness(r)[seed]/255` (`cell_openness.cpp:13-70`, O(F·r²) preprocess,
  already lazy-built). A preprocess normalization loop scales `base_size` until predicted triangular
  bytes ≤ `LORR_HM_CLUSTER_RAM_BUDGET_GB` (uses idle preprocess budget, see HEURISTICS-05 plumbing).
  Variant B (simpler, additive): keep uniform coarse tier + build a second fine triangular matrix only
  for corridor-cell cluster pairs, BFS still on the FULL map (⇒ admissible), `get()` = max(coarse, fine)
  when both endpoints are corridor cells (~+17 GB at fine size 5 over 30% corridor cells — fits beside 51 GB).
- **Expected effect**: iron +1-3% at ≤ current RAM. Open zones lose little: there manhattan dominates the
  max anyway (wall-blind ≈ true distance in plazas).
- **Effort**: M-L. **Risk**: cluster count is emergent → the budget loop must converge; mis-tuned openness
  scaling could coarsen semi-open shelf fields that actually need resolution. Variant B is safer (pure
  addition, provably admissible).
- **Verify plan**: iron 10k p1t16 vs cluster10 baseline, 2 runs; log num_blocks/matrix-GB/peak RSS;
  corridor-cell share printed at preprocess.

### HEURISTICS-05. Wire the ignored preprocess budget + boundary-refinement pass for clusters
- **Hypothesis**: iron ClusterPDB build uses ~434 s of the ~30-min budget (`iron_hm.md`); the idle
  ~20 min can pay for k-medoid-style refinement (reassign boundary cells to the adjacent cluster that
  most reduces within-cluster BFS eccentricity, preserving 4-connectivity and size caps) — a strictly
  stronger version of the compact-grow lever at zero RAM cost.
- **Mechanism**: (a) plumbing: `init_from_shared_env(env, preprocess_time_limit_ms)` currently discards
  the limit (`shared_env_bridge.cpp:834-850`, literally `(void)preprocess_time_limit_ms;`) — store
  {start, limit} in a PreprocessBudget accessible from `init_hm`; (b) after `block_cells` are grown
  (`heuristic_matrix.cpp:299-435`) and BEFORE the expensive `block_dist_` build (465-544), run refinement
  sweeps until `deadline − safety_margin(≈build_estimate)`. Flag `LORR_HM_CLUSTER_REFINE=1` default off.
- **Expected effect**: iron +0.5-2% (diameter ↓ ⇒ min-over-pairs slack ≤ diam(A)+diam(B) ↓ ⇒ fewer ties).
  Plumbing itself unlocks every other budget-aware idea (HEURISTICS-04/16).
- **Effort**: M. **Risk**: connectivity-safe moves only (must not split clusters); greedy refinement may
  plateau after 1-2 sweeps; safety margin must be generous or build overruns the eval budget (hard fail).
- **Verify plan**: preprocess-only metric first: mean/max cluster diameter before vs after (DEBUG_LOG);
  then iron 10k p1t16 A/B, 2 runs.

## Sub-theme B: static HM memory (orz 69-78 GiB)

### HEURISTICS-06. Orientation-delta compression of Precomputed HM (orz ~74 GiB → ~37 GiB)
- **Hypothesis**: within one target row, distances of the 4 orientations of a source cell differ by at
  most 2×max_rotate_weight (any orientation is ≤2 in-place rotations away); storing per-cell min (u16) +
  4 packed 4-bit deltas (u16) halves `matrix_flat_` and halves DRAM traffic on the hottest lookup in the
  codebase — a robustness (eval OOM margin) and possibly a speed win on orz.
- **Mechanism**: `matrix_flat_` (`heuristic_matrix.hpp:362-368`, layout `(F+1)×stride` u16) gains a
  compressed twin behind `LORR_HM_COMPRESS_ORIENT=1` (default off): build rows into scratch as today
  (`build_row` `heuristic_matrix.cpp:1307-1542`), then pack. Decode in the Precomputed branch of `get()`
  (`heuristic_matrix.hpp:266-280`): node ids are contiguous per cell with dir as the inner loop
  (`graph.cpp:12-22`: `pos_to_node[pos][dir] = node_to_pos.size()` in pos-then-dir order) ⇒
  `cell_idx=(node−1)>>2`, `dir=(node−1)&3` — O(1), no `get_pos` call. Build-time verify: if any delta
  >14 (weighted-GG rotations, blocked rotations) → loud log + keep uncompressed (correctness-safe fallback).
- **Expected effect**: orz: −37 GiB RSS → margin vs the documented eval OOM class
  (`project_eval_oom_rootcause`), unblocks 2-instance benching (today serial-only, ~120 GB = OOM edge);
  plausible small throughput gain from halved memory bandwidth in `get_smart_dist_IMPL`
  (`epibtx_score.cpp:19`) and scheduler `hm_from_cell` (`topk_hungarian_greedy_scheduler.cpp:118-131`)
  loops. Other Precomputed maps: RAM halved, perf ~neutral (fits in cache anyway).
- **Effort**: M. **Risk**: +decode ALU could offset the bandwidth win on small maps → gate by map size or
  `MapType::GAME` only (single-effect map gate = allowed pattern); exotic GG breaking the delta bound must
  hit the fallback path, which needs its own test.
- **Verify plan**: equivalence harness (1e6 random (node,target) pairs, compressed vs flat, must be
  byte-equal) on rand-C forced + orz preprocess; then orz 10k `--parallel 1 --threads 16` A/B finished +
  RSS (orz is serial per `project_orz_ram_serial`).

## Sub-theme C: DHM lifecycle & compute placement (NOT coverage tuning — that axis is dead)

### HEURISTICS-07. Bounded stale-row cache instead of hard eviction in cell-DHM (semi-contrarian)
- **Hypothesis**: `recompute()` erases rows whose target momentarily left `active_targets`
  (`dynamic_heuristic_matrix.cpp:211-221`); task targets recur (shelf cells on warehouse, recycled task
  cells on random) so the same 4F-node Dijkstra gets redone from scratch on reappearance. Keeping evicted
  rows in an LRU (MB-capped) turns re-appearance into an instant slightly-stale hit that the
  importance×staleness priority (`dynamic_heuristic_matrix.cpp:296-321`) refreshes cheaply.
- **Mechanism**: replace erase with move-to-LRU (cap `LORR_EPIBTX_DIJKSTRA_STALE_CACHE_MB`, default 0 =
  current behavior); `get`/`get_row` (`dynamic_heuristic_matrix.cpp:367-403`) consult live rows then the
  cache; on re-activation promote back with old `built_pass` so staleness ranks it for rebuild. Stale
  reads are by-design acceptable (hpp:44-52: heatmap плавный, slightly-stale строка приемлема).
- **Expected effect**: tight-budget random (rand-C 900 ms) where cell-DHM is compute-starved: more live
  coverage per stolen ms → +0.5-2% rand. Fulfill: expected ~neutral — iter9 proved coverage is NOT the
  fulfill lever; say so up front and treat rand as the target.
- **Effort**: S-M. **Risk**: memory (row = 4F×4B; rand-C 4F≈small, fulfill row 618 KB → cap matters);
  serving very stale congestion could mislead after flow reroutes — decay makes fields slow, bounded risk.
- **Verify plan**: dense p64t1, cache {0, 256 MB}, focus rand family, 2 runs; log `rows_built`/
  `last_pass_rebuilt` (`dynamic_heuristic_matrix.hpp:123-129`) to confirm thrash actually drops.

### HEURISTICS-08. Heatmap-delta gate: skip the whole recompute when the field barely moved
- **Hypothesis**: with `stuck_decay=0.99` the published field is quasi-static across adjacent recompute
  boundaries; rebuilding all rows on an unchanged penalty vector burns pre-solve budget — on WAREHOUSE the
  cap is explicitly NOT applied (`warehouse_uncap`, `async_step_planner.cpp:673-679`: full
  `max(30ms, remaining/3)`) — for zero information gain. A cheap change detector returns that time to solve.
- **Mechanism**: in `recompute()` after `penalty_by_cell` is built (`dynamic_heuristic_matrix.cpp:254-284`),
  keep the previous vector; if `max|Δpenalty| ≤ LORR_EPIBTX_DIJKSTRA_MIN_DELTA` (default 0 = off) and the
  target set is unchanged → bump `pass_`, keep `ready_`, return without rebuilds. O(map_size) check.
- **Expected effect**: fulfill-A (5000 ms budget, ~1180 targets, parallel full recompute ~0.5 s): returns
  several % of boundary budget to EPIBTX_LNS passes → +0-1.5%. Random: recompute cheap → neutral. This is
  NOT the dead budget/coverage knob (iter9 swept the CAP; this removes provably-wasted rebuilds).
- **Effort**: S. **Risk**: if solve is not compute-bound at those budgets the returned time buys nothing
  (iter9's flatness hints this for the 40 ms cap; the uncapped warehouse path is the actual bet); threshold
  too high → stale fields.
- **Verify plan**: fulfill-A/B p4t16, `LORR_EPIBTX_STUCK_DEBUG=1` to read `[DIJKSTRA] avg_ms` drop
  (`async_step_planner.cpp:634-658`), A/B delta {0, 0.02}; 2 runs.

### HEURISTICS-09. (CONTRARIAN) Persistent background thread for DHM recompute — zero-steal placement
- **Hypothesis**: iter12 Run F found post-solve ≈ pre-solve — but both placements still occupy the STEP
  worker; a detached thread recomputing continuously removes the steal entirely AND keeps rows maximally
  fresh. Contrarian vs the "placement doesn't matter" reading: placement on-worker vs off-worker was never
  tested, only pre vs post on the same worker.
- **Mechanism**: follow the shipped tflow-follow-service pattern (`get_epibtx_tflow().ensure_running()` +
  `publish_input`, `async_step_planner.cpp:485-507`): worker publishes {target_cells snapshot,
  `MovementHeatmap::clone_published()` — built for exactly this cross-thread use,
  `movement_heatmap.hpp:71-81`} into a mailbox; the thread loops `recompute()` with a generous deadline.
  `DynamicHeuristicMatrix` is already COW/reader-safe (`rows_mtx_` + shared_ptr rows,
  `dynamic_heuristic_matrix.hpp:44-52`); under the flag the background thread becomes the SOLE writer
  (worker recompute path `async_step_planner.cpp:517-700` disabled). Flag `LORR_EPIBTX_DIJKSTRA_BG=1`,
  default off. Must NOT be wired for the scheduler singleton (owner-thread contract, hpp:163-174).
- **Expected effect**: fulfill: full pre-solve budget returned + always-fresh rows → +0-2% (honest cap:
  coverage per se is non-binding per iter9; the bet is returned solve time and spare cores). dense: neutral.
- **Effort**: M. **Risk**: eval CPU budget — extra thread competes with solve threads (sleep between passes,
  1 thread max); more nondeterminism; `dyn_gg` layer must stay worker-only (race documented in
  `dynamic_heuristic_matrix.hpp:72-79`) → BG mode forces `dyn_gg=nullptr`.
- **Verify plan**: fulfill-A/B p4t16 A/B flag, 2 runs; confirm worker `[DIJKSTRA] avg_ms → ~0` and solve
  pass counters up (out.json stats), then dense regression p64t1.

### HEURISTICS-10. Partition-DHM as the SCHEDULER congestion backend (new niche for a parked feature)
- **Hypothesis**: scheduler-DHM died on warehouse from a documented deadlock — thousands of waypoint
  targets × 3.5-14 ms/cell-row ≫ 40 ms budget → partial coverage + HM-fallback + solve_ms 46→119
  (`loop_ideas/scheduler_dhm/iter0_results.md` "фундаментальная проблема"). Partition rows are 30-85×
  cheaper with FULL coverage and corr 0.90-0.99 to cell excess (`partition_dhm_iter1_results.md` FINAL) —
  and ranking fidelity is all an ASSIGNMENT cost needs, unlike the planner apply where fine per-cell
  gradient decided (why partition-DHM was parked there). Different consumer ⇒ not a re-proposal.
- **Mechanism**: add `get_scheduler_partition_dhm()` (second singleton beside
  `partition_dynamic_heuristic_matrix.cpp:35-38`); in `recompute_congestion`
  (`topk_hungarian_greedy_scheduler.cpp:164-233`) branch on new flag
  `LORR_TOPK_HUNGARIAN_DHM_PARTITION{,_SIZE}`; `dyn_or_hm` (`:134-142`) becomes
  `get_hm() + partition.get(node, target)` (get returns congestion-EXCESS ≥0,
  `partition_dynamic_heuristic_matrix.cpp:332-367`) — same additive semantics the planner apply used
  (`epibtx_score.cpp:66-77`). Owner-thread contract already solved (`Request::congestion_owner`).
- **Expected effect**: RAND: keep the rand-C +6.45% signal at ~1/3 the overhead (solve_ms 59→~20);
  warehouse: actually-full coverage for the first time → retest, but expectation LOW (dead axis 8:
  assignment quality is not the fulfill lever) — target = rand group.
- **Effort**: M. **Risk**: coarse excess quantization (~partition granularity) may noisily flip near-tie
  assignments; heatmap snapshot plumbing (`heatmap_snapshot_`, `:222-224`) must feed the partition instance.
- **Verify plan**: dense p64t1 `LORR_TOPK_HUNGARIAN_DHM_LAMBDA={0,6}` with `PARTITION=1` (2 runs, rand
  focus, vs iter0 numbers); then fulfill p4t16 with `RANDOM_ONLY=0` once, expecting ≥neutral.

## Sub-theme D: topology signals (cell_openness / map_topology — currently near-unused)

### HEURISTICS-11. (CONTRARIAN) Detour-aware DHM penalty mask — stop taxing congestion that cannot be avoided
- **Hypothesis**: DHM's catastrophic mode is penalizing cells on the ONLY path (tunnel-16: 460→84,
  −81.7% with REPLACE, `results.md §1`) — the Dijkstra "reroutes" into detour-stuck because no real detour
  exists. Masking the penalty on no-detour cells inverts the naive premise ("penalize all congestion") and
  removes the known failure class while keeping the warehouse win (aisles have parallel alternatives).
- **Mechanism**: preprocess: `topology::bridge_edges` (`map_topology.hpp:23-28`, today consumed only by GG
  passes via `apply_gg_topology_passes`, `shared_env_bridge.cpp:547-549`) + `get_cell_constrainedness`
  (`cell_openness.cpp:13-70`) → `detour_mask[cell] ∈ {0,1}`: 0 where the cell's free-neighbors ≤2 AND its
  incident edges are bridges (1-wide forced corridor), else 1. Apply in the penalty build of
  `DynamicHeuristicMatrix::recompute` (`dynamic_heuristic_matrix.cpp:257-284`):
  `penalty_by_cell[cell] ×= detour_mask[cell]`; optionally the same mask for the additive stuck penalty
  (`epibtx_score.cpp:147-214`). Flag `LORR_EPIBTX_DIJKSTRA_DETOUR_MASK=1`, default off.
- **Expected effect**: tunnel/maze topologies: DHM flips from catastrophic to ~neutral → the
  `dijkstra_lambda` gates could later widen; fulfill: mask ≈ all-ones on 4-wide aisles → byte-close, no
  regression; net = robustness for hidden eval topologies + possible small structured-map gain.
- **Effort**: M. **Risk**: 1-wide corridors are chains of bridge EDGES — cell-level mapping must not leak
  onto junction cells (there the penalty is exactly what disperses agents across parallel aisles); if
  warehouse cross-aisles got masked we would erode the +23% — first ship a preprocess stat print
  (masked-cell % per map) and require ~0% on warehouse before any throughput run.
- **Verify plan**: dense+tunel p64t1 flag on/off (tunnel-16 is the acceptance case: DHM-on must stop
  collapsing); fulfill p4t16 must stay within noise of baseline.

### HEURISTICS-12. Openness-scaled heat spread radius (spread_mode 5)
- **Hypothesis**: spread helps where detours are wide (cheby r2 = +2.3-4.2% on dense/rand) and is
  useless-to-harmful where the signal is already channelized (anticipatory radius hurt; fulfill spread
  neutral) — making the emit kernel radius per-cell `r_eff = f(openness(loc))` extracts more of the spread
  win on open maps without corridor smear. Extends the live spatial-spread lead (shape > magnitude).
- **Mechanism**: collector `emit()` (`executor_dispatch.cpp:584-674`) gains mode 5: reuse the
  BFS-geodesic emitter (`:611-652`, wall-respecting) with per-emit depth
  `r_eff = round(stuck_radius × (1 − constrainedness[loc]/255) × k)`; constrainedness from
  `get_cell_constrainedness` (cached, `cell_openness.cpp:13`). Config: `stuck_spread_mode=5` +
  `LORR_EPIBTX_STUCK_SPREAD_OPEN_K` (existing stuck_spread block, `config.hpp:623-636`). Default off.
- **Expected effect**: dense rand +0.5-2% over shipped cheby r2; fulfill unchanged (aisle cells are
  constrained → r_eff≈0-1 ≈ current point-ish emission).
- **Effort**: S-M. **Risk**: iter9 marks spatial shape "optimal at default cheby(2)" — but that verdict is
  fulfill-only; this is a dense bet. Per-emit BFS on open cells costs more (bounded depth ≤4, main-thread
  collector — watch the `dbg_max_us` timer `executor_dispatch.cpp:690-698`).
- **Verify plan**: dense p64t1, arms {mode2 baseline, mode5 k=1, mode5 k=2}, Σ dense + per-family table,
  2 runs (noise floor 1.5%).

### HEURISTICS-13. Crowding-weighted WAIT contribution
- **Hypothesis**: a WAIT with occupied neighbor cells is a jam; a solo WAIT (parked, waiting for
  assignment) is noise — weighting the WAIT emit by instantaneous local occupancy sharpens exactly the
  signal component that made WAIT beat PRESENCE/MOVEMENT (planning-10).
- **Mechanism**: WAIT branch of the collector (`executor_dispatch.cpp:737-751`): build a per-tick
  occupancy bitmap from `env->system_states` (O(agents), the loop already iterates them), then
  `effective_weight ×= (1 + β·occupied_4neighbors(loc)/4)`; flag `LORR_EPIBTX_STUCK_CROWD_BETA`
  (default 0 = byte-identical).
- **Expected effect**: fulfill +0-1% (de-noising an already-good signal); dense neutral.
- **Effort**: S. **Risk**: the re-weighting family has a scar — streak_scale was NEGATIVE (iter5); crowding
  correlates with streak → possible double-count with `stuck_streak_scale` if both on. Cheap to kill.
- **Verify plan**: fulfill-A/B p4t16 β∈{0, 0.5, 1}, 1-rep screen → 2-run confirm only on signal.

### HEURISTICS-14. Per-cell decay: choke points remember congestion longer
- **Hypothesis**: uniform `stuck_decay=0.99` is a spatial compromise — open areas should forget fast
  (traffic moves on), recurring choke cells (aisle mouths, shelf corners) should remember; modulating decay
  by constrainedness (up to 0.999 in corridors) preserves warehouse jam memory without random-map smear.
  This is a spatial-SHAPE lever, not the saturated scalar-decay axis (iter1B swept the scalar only).
- **Mechanism**: `MovementHeatmap::begin_commit` decay pass (API `movement_heatmap.hpp:36-46`; the loop
  lives in movement_heatmap.cpp) takes an optional per-cell decay vector precomputed once from
  `get_cell_constrainedness`: `decay[cell] = base + (1−base)·γ·constrainedness/255`. Flag
  `LORR_EPIBTX_STUCK_DECAY_TOPO_GAMMA` (default 0 = scalar path byte-identical).
- **Expected effect**: fulfill +0-1.5% (jams recur at fixed cells there); dense neutral-to-plus.
- **Effort**: S-M. **Risk**: slower forgetting can over-persist a jam after flow reroutes → ghost
  penalties; iter1B says faster decay hurts — this only raises decay locally (the untested direction),
  but it IS adjacent to a saturated axis, so expectations modest.
- **Verify plan**: fulfill-A/B p4t16 γ∈{0, 0.5}, 2 runs; sanity-watch `read_max` drift.

## Sub-theme E: finishing a documented map-split (anticipatory)

### HEURISTICS-15. Ship the anticipatory-only-on-RANDOM map-split (the missing inverse gate)
- **Hypothesis**: ant-only(dj=0, ant=6, r=0) beat both flagship-reactive (+0.83%) and pure HM (+0.72%) on
  dense with per-map consistency, while reactive dominates warehouse (+23%) — `results.md §3-4` concludes
  "ant-only только под RANDOM_ONLY-гейтом", but the gated ship-candidate cannot even be configured today:
  no flag turns REACTIVE OFF on RANDOM while keeping it elsewhere (`dijkstra_random_only` gates the wrong
  direction — keeps reactive ONLY on random).
- **Mechanism**: add `LORR_EPIBTX_DIJKSTRA_REACTIVE_EXCEPT_RANDOM` (default off) to the reactive_on
  predicate — three duplicated sites must change together: worker gate `async_step_planner.cpp:522-528`,
  apply gate `epibtx_score.cpp:55-58`, collector gate `executor_dispatch.cpp:449-453`. Combine with the
  EXISTING `dijkstra_anticipatory_lambda=6` + `dijkstra_anticipatory_random_only=true`
  (`config.hpp:741-744`; apply gate `epibtx_score.cpp:61-65`; TF-фаза-3 machinery already in the worker,
  `async_step_planner.cpp:595-625`). Net: RANDOM = anticipatory-only field; WAREHOUSE = reactive as
  shipped; all other maps unchanged. No stacking (both>ant-only degrades monotonically — Phase 2 data).
- **Expected effect**: flagship dense/random +0.5-1% (per-map consistent: all rand +0.3..+1.0, room-B
  +3.7, known loser maze-B −2.0); warehouse byte-identical by construction.
- **Effort**: S-M. **Risk**: dense deltas sit inside the 1.5% noise floor — acceptance must lean on
  per-map consistency across 2 runs, not Σ alone; TrafficFlow compute cadence on random costs boundary
  time (Phase-1 measured acceptable); predicate duplication is a bug magnet (three sites must agree —
  consider extracting one shared helper while touching them).
- **Verify plan**: dense p64t1 flagship vs gated combo, 2 runs, per-map table; fulfill p4t16 one run to
  confirm byte-close; only then discuss defaults.

## Sub-theme F: preprocess-budget exploitation (beyond iron)

### HEURISTICS-16. (SPECULATIVE) Structural-congestion prior seeded into the heatmap at preprocess
- **Hypothesis**: the heatmap/DHM stack is blind for the first ~100-200 ticks (field accumulates from
  zero; decay memory ≈100 ticks); seeding `published_` with a preprocess-computed betweenness proxy
  (per-cell usage of greedy HM-descent paths over sampled pairs) gives DHM a sane field at tick 0 that
  then DECAYS AWAY — unlike the rejected static bake, which permanently replaced adaptivity
  (`static_congestion_hm/iter1_results.md`: −0.9..−1.2%; explicitly a different mechanism).
- **Mechanism**: after `init_hm` in `ensure_backend` (`shared_env_bridge.cpp:757-770`): sample N≈20k free
  cell pairs, greedy-descend using `get_hm().get()` (Precomputed maps: O(path-len) per pair), accumulate
  per-cell counts, normalize to a small ε of typical WAIT-heat scale, write via a new
  `MovementHeatmap::seed()` (fields `movement_heatmap.hpp:86-92`; publish immediately — preprocess is
  before worker threads, no race). Flag `LORR_EPIBTX_STUCK_PREPROC_SEED` (default 0).
- **Expected effect**: fulfill-B (dense, 5000 agents — congestion from tick 1) +0-0.5% total on 10k ticks
  (early-phase only, diluted); honest: likely within noise — cheap to falsify, and the seed() plumbing is
  reusable for any future prior.
- **Effort**: M. **Risk**: structural prior ≠ realized congestion (Phase-2/3 lesson: predicted vs actual
  fields differ per map class) → a wrong prior could mislead early routing; ε must be small enough to be
  drowned by real signal within ~100 ticks.
- **Verify plan**: fulfill-B p4t16 seed on/off, plus finished-by-tick-1000 cut from event logs (the effect
  must show early or the idea is dead).

### HEURISTICS-17. Topology-fingerprint fallback for *_RANDOM_ONLY gates (hidden-map insurance)
- **Hypothesis**: multiple shipped effects gate on MapType inferred from the map NAME
  (`bootstrap_map_type_from_shared_env_once`, `shared_env_bridge.cpp:289+`); an unseen/renamed eval map
  falls into a default class and silently loses (or wrongly gains) large effects — e.g.
  `dist_compress_random_only` (`epibtx_score.cpp:237-238`, −30..−47% if misapplied to mazes),
  `obj_uniform_power_random_only`, DHM gates (`async_step_planner.cpp:522-528`). A preprocess topology
  fingerprint used ONLY when the name-based type is undefined makes the single-flagship submission robust
  at zero risk to known maps.
- **Mechanism**: preprocess classifier (all inputs already exist): openness histogram
  (`cell_openness.cpp:13-70`), component structure (`find_largest_component_first_cell`,
  `heuristic_matrix.cpp:64-115`), free-cell fraction, dims → {open-random-like | corridor-like |
  warehouse-like | unknown}; expose `get_effective_map_class()`; `*_RANDOM_ONLY` checks route through it
  only in the fallback branch (known MapType short-circuits). Conservative default: `unknown` ⇒ all gated
  effects OFF (current behavior). Flag `LORR_MAP_CLASS_FALLBACK=1`, default off. This is a single-effect
  gating refinement, NOT per-map backend dispatch (planner/scheduler/executor stay identical).
- **Expected effect**: zero on the local bench set (by construction); protects eval score on unseen
  instances — insurance with measurable false-positive risk instead of silent misclassification.
- **Effort**: M. **Risk**: misclassifying a corridor map as random would enable dist_compress (−30..−47%
  class) — thresholds must be conservative and validated on every local map first.
- **Verify plan**: offline table: classifier output vs actual MapType over all maps in the repo (must be
  100% correct on knowns, `unknown` allowed); no throughput run needed until a hidden-map proxy exists.

---

## Coverage checklist
- Sub-themes: A iron ClusterPDB (01-05), B static-HM memory/orz (06), C DHM lifecycle/placement (07-10),
  D topology signals & heat shape (11-14), E anticipatory map-split (15), F preprocess budget (05,16,17) — 6 themes.
- S-effort quick wins: 01, 02, 08, 13 (+ 07/12/14/15 at S-M).
- Contrarian (marked): 09 (off-worker recompute vs "placement doesn't matter"), 11 (unmask only avoidable
  congestion — inverts the DHM premise); 07 is semi-contrarian (cache what the code deliberately evicts).
- Dead-axis audit: no fulfill DHM knob tuning (07/08/09 change compute placement/waste, not λ/decay/budget
  caps), no rotations, no cap/scale, no per-map backends, no tick reservation, no candidate reordering.
