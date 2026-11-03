# Guidance track — idea draft (campaign 2026-07-02)

Track: **Guidance** — static GG, heatmaps, priority fields, flow shaping.
Date: 2026-07-02. Author: idea-generation agent (guidance track).

Files actually opened this session (code = source of truth):
- `solution/src/environment/graph_guidance.{hpp,cpp}` (set_grid/set_iron/set_random dispatch, warehouse zone builder, env_against + connectivity fallback :332-340,:519-584)
- `solution/src/environment/gg_topology_passes.cpp` (full: contraflow/vertex-delay/bridge/one-way+ERS)
- `solution/src/environment/dynamic_graph_guidance.hpp` (flow_/published_/penalty_ pipeline)
- `solution/src/environment/movement_heatmap.{hpp,cpp}` (double-buffer, decay, accumulate)
- `solution/src/environment/priority_field.{hpp,cpp}` (WAREHOUSE-only PROGRAM builder, operator>>)
- `solution/src/environment/guidance_map.hpp`, `solution/src/environment/cell_openness.hpp`
- `solution/src/environment/heuristic_matrix.cpp` (build_row :1307-1436 — relaxes only actions 0..2; init_hm backend policy :1684-1759 — iron=BlockPDB/Manhattan)
- `solution/src/environment/graph.cpp` (ctor :11-91 — bakes gg.get for ALL 4 actions incl WAIT)
- `solution/src/environment/dynamic_heuristic_matrix.cpp` (penalty_by_cell :247-292, relax adds cur_penalty :113-166)
- `solution/src/executor/executor_dispatch.cpp` (heatmap collector :419-780: signal modes, spread modes 0-4, no at-goal gate :429-431, dyn-GG flow collector :763+)
- `solution/src/executor/async_step_planner.cpp` (build_anticipatory_penalty :46-129, congestion dump :136+)
- `solution/src/planner/epibtx/epibtx.cpp` (recompute_order_and_power :728-890: robot_power, PriorityField :824-833, heat-priority :841-861)
- `solution/src/planner/epibtx/epibtx_score.cpp` (:30-260 DHM/stuck/compress; :388-501 op_weight + dyn-GG consumption)
- `solution/src/planner/traffic_flow/traffic_flow.hpp` (+cpp greps: traffic_in_ directed counts), `epibtx_tflow_service.hpp`
- `solution/src/planner/tfog_pibt/planner.hpp`, `flow.hpp`
- `solution/src/bridge/shared_env_bridge.cpp` (:280-480 GG load chain, planner families)
- `solution/src/utils/config.hpp` (defaults: `op_weight_lambda = 0` :2126, heat_priority :2337-2338, tflow_follow :2174, priority_field :2646)
- `solution/guidance_graphs/random-64-64-10.txt` (file format header)

History read (dedup base): `solution/readme/guidance/graph_guidance_research.md` (all 32 GG-ideas + implemented-default-off status note), `solution/readme/guidance/results.md` (GG-30 ablation numbers + DISABLE bug), `solution/readme/guidance/dynamic_gg.md` (implemented dyn-GG/topology-pass/env-profile/bake stack, UNVERIFIED), `loop_ideas/heatmap/SUMMARY.md`, `loop_ideas/gg_warehouse/iter2_penalty_results.md`, `loop_ideas/anticipatory_congestion/iter4_3way_dense_fulfill.md`.

Key verified-by-code facts the ideas below build on:
1. `Graph::Graph` bakes GG weights for ALL 4 actions including WAIT (`graph.cpp:34-51`), but `HeuristicMatrix::build_row` relaxes only FORWARD/ROTATE/COUNTER_ROTATE (`heuristic_matrix.cpp:1365-1382`) — the W-plane never reaches HM. The only W consumer is `op_weight` (`epibtx_score.cpp:398-466`, reads `get_weight(prev_node, op[d])` for any action), and `op_weight_lambda` defaults to **0** (`config.hpp:2126`).
2. On IRON the HM backend is BlockPDB/Manhattan (walls-only, `heuristic_matrix.cpp:1705-1734`), so at flagship defaults the iron snake GG (`set_iron`, `graph_guidance.cpp:100-134`) is baked into `Graph::weight` and then **never read by anything** — GG is effectively dead on iron today.
3. `gg_topology_passes.cpp` corridor detection (`corridor_axis`, :60-72) fires only on strict width-1 corridors (exactly 2 opposite free neighbors); orz "spine" corridors are 2-3 cells wide (map analysis in graph_guidance_research.md) → the implemented GG-05/GG-09 passes are near-no-ops exactly where the literature says the lever is.
4. Heatmap collector cannot gate out at-goal agents (exec_env has no task info, `executor_dispatch.cpp:429-431`) → WAIT-signal heat includes agents legitimately finishing tasks; planner side DOES know every agent target (`robots[r].target`, e.g. `epibtx.cpp:883`).
5. All heat spread modes (0-4) are isotropic point-kernels or free-cell BFS (`executor_dispatch.cpp:521-674`); none is corridor- or flow-direction-aware.
6. DHM congestion penalty is a flat ADDITIVE per-cell add on edge relax (`dynamic_heuristic_matrix.cpp:247-292` builds `penalty_by_cell = round(λ·norm·scale)`, `:166` adds it to edge cost) — it dilutes the GG penalty:ok *ratio* precisely in congested zones.
7. `PriorityField` PROGRAM builder returns an empty (neutral) field for every map type except WAREHOUSE (`priority_field.cpp:29-31`); throughput of the warehouse field itself was never benched (planning-27).

Test conventions used in all Verify plans: 10000 ticks, real delay, baseline = flagship GG ENABLE; small maps (`simple/tunel/dense`) `--parallel 64 --threads 1`; large (`fulfill/iron/orz/bos`) `--parallel 4 --threads 16`; max 2 runs, report spread; every new knob default-off in `config.hpp`+env (no new `-DLORR_*`).

---

## Theme A — static GG weights & W-plane

### GUIDANCE-01. Give the W-plane a dedicated consumer: WAIT-cost addend in EPIBTX score
- **Hypothesis**: penalizing WAIT steps in flow-critical cells (tunnels, crossings) and keeping WAIT cheap in pockets/bays moves queue-parking out of corridors and raises warehouse/orz throughput.
- **Mechanism**: today the W-plane is alive only through `op_weight_lambda>0`, which mixes ALL action weights (`epibtx_score.cpp:394-467`) — you cannot turn on WAIT-shaping without also double-counting FORWARD weights already baked into HM. Add a separate block modeled on the dyn-GG consumer (`epibtx_score.cpp:479-501`): for each `op[d] == ActionType::WAIT`, add `wait_lambda × get_gg().get(pos_at_d, 3)` to `dist` post-compression. Zone builder already writes distinct W weights (`WarehouseZoneWeights.tunnel_wait/cross_wait/highway_wait/bay_wait/pocket_wait`, `graph_guidance.hpp:39-43`, all default 1 → sweep e.g. tunnel_wait=8, pocket_wait=1 via existing `LORR_GG_WH_*_WAIT` envs). New flag `LORR_EPIBTX_GG_WAIT_LAMBDA` (default 0.0) in `config.planner.epibtx`.
- **Expected effect**: fulfill-A/B +1-3% (agents idle in pockets/bays instead of blocking 1-wide H-tunnels); orz small plus if combined with a narrow-cell W-bump (which today is a confirmed no-op via HM). Neutral on open maps (W uniform there).
- **Effort**: M (score block ~40 LOC + config plumbing). **Risk**: WAIT is often forced (queue physics) — penalizing an unavoidable WAIT just inflates dist uniformly and does nothing; may need to apply only to ops with a WAIT alternative. This concretizes open question 5 of graph_guidance_research.md ("teach a consumer to read W") which was never turned into a mechanism.
- **Verify plan**: A/B fulfill-A/B (p4 t16, 10k, 2 runs): baseline vs `LORR_EPIBTX_GG_WAIT_LAMBDA={0.5,1,2}` × `LORR_GG_WH_TUNNEL_WAIT=8, LORR_GG_WH_CROSS_WAIT=8` (pocket/bay stay 1). Regression check dense (p64 t1).

### GUIDANCE-02. Un-kill GG on iron: map-gated op_weight consumption (S quick win)
- **Hypothesis**: iron currently ignores its own snake GG entirely (fact 2 above); routing agents along the baked alternating rows/cols via the already-existing `op_weight` addend recovers guidance value on the one map where HM cannot carry it.
- **Mechanism**: no new machinery — `op_weight_lambda` (`epibtx_score.cpp:394-467`) already aggregates `Graph::weight` (which holds `set_iron`'s PENALTY=10/OK=1 snake, `graph_guidance.cpp:114-133`) along the op. Add a map-gated default: new flag `LORR_EPIBT_OP_WEIGHT_IRON_LAMBDA` (default 0.0) that, when >0 and `get_map_type()==IRON_HARVEST`, is used instead of `op_weight_lambda`. uint16-HM overflow is a non-issue on this path (weights never enter build_row), so `LORR_GG_IRON_PENALTY` can also be swept above the documented 17 cap.
- **Expected effect**: iron +2-5% if snake decongests the ring/blocks (GG-30 ablation showed GG worth +18-166% on maps where it is consumed; iron never had the chance). Causal story: EPIBTX op choice today is purely BlockPDB-distance-driven; head-on meetings in iron corridors are unmanaged.
- **Effort**: S (config field + 3-line gate in score). **Risk**: snake on a 1800×1912 organic map may be misaligned with real streets → neutral; agg=SUM over depth-3 may be too weak a signal (sweep agg AVG/FIRST too).
- **Verify plan**: iron 10k p4 t16 (RAM-safe), 2 runs: baseline vs `LORR_EPIBT_OP_WEIGHT_IRON_LAMBDA={0.5,1,2}`; optional `LORR_GG_IRON_PENALTY={10,30}` cross. Compare vs iron baseline 18241 (EPIBTX d3, lazy-opmap fix line).

### GUIDANCE-03. Widen corridor detection to width 2-3 so contraflow/one-way passes actually fire on orz
- **Hypothesis**: the implemented GG-05/GG-09 passes are near-no-ops on orz (strict width-1 detector, fact 3); detecting 2-3-wide corridors and applying lane-parity contraflow there will finally attack the orz spine bottleneck.
- **Mechanism**: extend `gg_topology_passes.cpp`: replace the per-cell `corridor_axis(neighbor_mask)` (:60-72) with a segment detector — a cell belongs to a wide-H-corridor if its free "column height" ≤ W (walls above and below within W rows) while its row-run is long, symmetric for V (cheap row/col wall-profile scan like `build_warehouse_layout`'s, `graph_guidance.cpp:179-230`, or reuse `get_cell_constrainedness` from `cell_openness.hpp` as prefilter). Within a wide corridor assign per-lane direction by lane parity (row index inside corridor), then feed those cells into the SAME existing contraflow-bump / ERS-one-way machinery (candidates list at :101-131). New env `LORR_GG_CORRIDOR_MAX_WIDTH` (default 1 → byte-identical).
- **Expected effect**: orz +2-5% (per map analysis its bottlenecks are 2-3-wide bridges; today untouched); warehouse V-tunnels unaffected (already zone-colored). Lane-parity inside a wide corridor = the crisscross principle at lane granularity, ERS still guarantees connectivity for the one-way variant.
- **Effort**: M (~150 LOC detector + parity assignment; passes and ERS reused). **Risk**: mis-detected "corridors" in rooms/open pockets get spurious asymmetry → gate by segment length ≥ L and constrainedness ≥ threshold. Distinct from rejected GG-02 lane-splitting: no per-map dispatch, observable-topology only, and it reuses accepted pass machinery.
- **Verify plan**: orz 10k p4 t16, 2 runs: baseline vs `LORR_GG_CORRIDOR_MAX_WIDTH=3` × `LORR_GG_CONTRAFLOW_BUMP={4,8}`; then `LORR_GG_ONEWAY_ENABLE=1` variant (DEBUG-log candidates/accepted counts as sanity — expect >0 where today it is ~0 on orz). Regression: dense.

### GUIDANCE-04. Flow-aligned vertex-delay: penalize only junction entries that CROSS the snake flow (S)
- **Hypothesis**: junction cost comes from crossing/merging traffic, not from through-traffic along the dominant flow; penalizing all entries equally (current pass) taxes the highway itself and wastes the signal.
- **Mechanism**: in the vertex-delay pass (`gg_topology_passes.cpp:163-193`), currently every FW entry into a degree≥3 cell gets `delay·(deg−2)`. Change: read the junction cell's cheapest outgoing FW direction from the GG itself (`gg.get(Position(cell,dir),0)` min over dirs = the snake "along" direction) and bump only entries whose `dir_into` is orthogonal to it; entries parallel to the flow keep base weight. New env `LORR_GG_VERTEX_DELAY_CROSS_ONLY=1` (default 0 → current behavior).
- **Expected effect**: makes GG-05's vertex-delay actually shippable on orz/warehouse: highway speed preserved, cross-merges discouraged. Small (+0.5-2%) but cheap; also sharpens the planned `LORR_GG_VERTEX_DELAY` sweep that currently risks reading "neutral" because along-flow tax cancels cross-flow benefit.
- **Effort**: S (~25 LOC in the pass). **Risk**: on cells where GG is neutral (all dirs equal) there is no "along" — fall back to current uniform bump; may be within noise on maze (few junctions matter).
- **Verify plan**: orz + fulfill-A (p4 t16, 10k): `LORR_GG_VERTEX_DELAY={5,10}` with CROSS_ONLY={0,1} — 4 cells, 1 run each + repeat best vs baseline.

### GUIDANCE-05. Hard one-way H-tunnels on the warehouse zone builder (S quick win)
- **Hypothesis**: soft against-flow penalty 100 still admits head-on entries into 1-wide shelf tunnels under pressure; a full block (`BLOCKED_WEIGHT`) eliminates head-on deadlocks there and beats the soft bias.
- **Mechanism**: mechanism already exists and is safety-checked: `env_against` maps env value 0 → `BLOCKED_WEIGHT` (`graph_guidance.cpp:332-340`), `set_warehouse` then runs a directed strong-connectivity check and degrades to penalty=100 on failure (`:519-584`; offline check on the fulfill map passed 38643/38643 per dynamic_gg.md). What is missing is the experiment + the right combination: block ONLY `LORR_GG_WH_H_TUNNEL_AGAINST=0` (H-tunnels are the 1-wide deadlock hotspots), keep V-tunnels/highways soft (they carry both-way reachability to bays).
- **Expected effect**: fulfill-A/B +1-4% if head-on tunnel conflicts are a real loss source; this is the cheapest test of the "GG-highway/one-way" family — the iter2 penalty sweep (20..400, within-noise) tested only the OLD set_grid builder, never the zonal blocks.
- **Effort**: S (pure env A/B, zero code). **Risk**: BLOCKED removes edges from Graph (`graph.cpp:46-48`) → HM detours lengthen all paths; if throughput loss from longer routes > deadlock savings, it reads negative (that is knowledge too — kills GG-09-on-warehouse cheaply).
- **Verify plan**: fulfill-A/B 10k p4 t16, 2 runs: baseline vs `LORR_GG_WH_H_TUNNEL_AGAINST=0`; optional third cell adding `LORR_GG_WH_CROSS_AGAINST=0`. Watch run log for the connectivity-fallback DEBUG line (must NOT fire).

### GUIDANCE-06. Preprocess auto-phase: pick warehouse snake phases by GG-weighted round-trip proxy
- **Hypothesis**: the 4 flow-phase knobs (`corridor_flow_phase/vtunnel_flow_phase/highway_row_phase/highway_col_phase`, `graph_guidance.hpp:44-47`) default to 0 arbitrarily; the phase combo that minimizes GG-weighted bay↔field round-trip distance yields measurably better task cycles, and preprocess time to compute it is free.
- **Mechanism**: in `set_warehouse` (`graph_guidance.cpp:382+`), after zone classification, loop over the 16 phase combos: build the candidate GG, run a handful of directed Dijkstras on the weighted cell graph (sources = bay cells, targets = field centroid cells; reuse `build_row`-style relax but cell-level, weights from candidate GG), score = mean(bay→field + field→bay). Pick argmin. Gate behind `LORR_GG_WH_AUTO_PHASE=1` (default 0 → phases from env/preset as today). Cost: 16 × few Dijkstras on 140×500 — trivially inside the idle ~30-min preprocess budget.
- **Expected effect**: fulfill +0.5-2% (phase controls whether dominant task flow rides WITH or AGAINST the nearest highway lane); also generalizes: same proxy can rank `LORR_GG_WH_*` presets without live runs.
- **Effort**: M (~200 LOC self-contained in graph_guidance.cpp). **Risk**: proxy (distance) ≠ throughput (congestion); if task distribution is symmetric the 16 combos tie → neutral. Mitigate by reporting the proxy spread in DEBUG_LOG before spending bench time.
- **Verify plan**: first offline sanity — DEBUG_LOG proxy per combo (does any combo differ >2%?); if yes: fulfill-A/B 10k p4 t16, 2 runs, `LORR_GG_WH_AUTO_PHASE=1` vs baseline.

### GUIDANCE-07. Street-run-gated snake for bos (set_city profile 4)
- **Hypothesis**: bos loses to GG-DISABLE (−1.8%, GG-30 ablation) because uniform snake 200/20 taxes short bendy blocks where directional flow is meaningless; keeping snake ONLY on long straight streets recovers highway value without the blanket tax.
- **Mechanism**: extend `set_city` (`graph_guidance.cpp:666-697`) with profile 4: scan each row/col for maximal free runs; runs with length ≥ `LORR_GG_CITY_MIN_RUN` (default e.g. 24) get the alternating snake weights, all other cells stay neutral (weight = ok for all dirs). Selection is observable-topology (run length), no map-name dispatch. Reuses existing `LORR_GG_CITY_{PENALTY,OK}` envs.
- **Expected effect**: bos from −1.8% to ≥0 vs DISABLE, possibly +1-2% (long avenues do benefit from direction sorting — that is the crisscross result — while short blocks don't). Concretizes GG-25 beyond "lighter weights / skip" which is all the doc offers.
- **Effort**: M (~80 LOC). **Risk**: bos GG-impact is small (256×256, many equivalent routes) → likely within between-run noise; needs the 2-run discipline. Boston's disconnected components (28) are unaffected (weights only, no blocks).
- **Verify plan**: bos 10k p4 t16, 2 runs × {DISABLE, profile 0 (current), profile 4}; success = profile 4 ≥ DISABLE and > profile 0.

## Theme B — movement-heatmap dynamics (extending the spatial-spread win)

### GUIDANCE-08. Mask active goal cells out of the DHM/stuck penalty (planner-side, where targets ARE known)
- **Hypothesis**: WAIT-signal heat around task endpoints is fake congestion (agents finishing tasks legitimately stand there — the collector cannot filter them, fact 4); zeroing penalty on cells that are someone's current target stops DHM detouring agents away from the exact places they must reach.
- **Mechanism**: collector side is blind (exec_env task-free, `executor_dispatch.cpp:429-431`), but the DHM rebuild runs planner-side where targets are known. Build a per-recompute bitset of active target cells (planner robots' `target` poses — accessible where `recompute_dijkstra` is triggered in `async_step_planner.cpp`; scheduler-DHM variant can reuse its own goal set) and pass it into the penalty build (`dynamic_heuristic_matrix.cpp:247-292`): `penalty_by_cell[goal_cell] = 0` (or ×`LORR_EPIBTX_DIJKSTRA_GOAL_MASK_SCALE`, default 1.0 = off). Same mask applied in the `stuck` score block (`epibtx_score.cpp:155-214`) for the agent's own target cell.
- **Expected effect**: fulfill (station cells are permanent targets → chronic fake heat) +1-3%; dense/rand small plus. Causal story: today's DHM penalizes entering hot goal cells, directly fighting task completion; the 3-way study showed reactive DHM dominates on fulfill — cleaning its signal is the next lever after params (params are exhausted, this is structural).
- **Effort**: M (~120 LOC: mask plumb through recompute + score). **Risk**: goal cells in narrow aisles ARE real congestion for passers-by — full zeroing may under-warn; scale knob (0.0/0.5) covers this. Not a DHM param retune (dead axis #7) — it changes WHAT the field measures.
- **Verify plan**: fulfill-A/B (p4 t16) + dense (p64 t1), 10k, 2 runs: baseline (DHM defaults on) vs `LORR_EPIBTX_DIJKSTRA_GOAL_MASK_SCALE={0.0,0.5}`.

### GUIDANCE-09. Anisotropic corridor-axis heat spread (spread_mode 5) (S)
- **Hypothesis**: queues are line-shaped, not disk-shaped; spreading heat along the local corridor axis (and not across it) gives DHM a longer early-warning gradient in tunnels/aisles while avoiding cross-wall bleed that punished isotropic kernels on tight maps.
- **Mechanism**: all existing spread modes 0-4 are isotropic (`executor_dispatch.cpp:521-674`). Add mode 5 in `emit()`: at emit time check the cell's free-neighbor mask (same `free_neighbor_mask` logic as `gg_topology_passes.cpp:47-56`, precomputed once per map into a static table); if the cell is corridor-like (2 opposite free neighbors), place the kernel only along that axis (±1..radius with falloff), else fall back to mode-1 ortho kernel. Env: `LORR_EPIBTX_STUCK_SPREAD_MODE=5` (existing knob, new value; default 0 untouched).
- **Expected effect**: tunel group + maze part of dense +1-3% (spatial-spread's residual weakness is exactly tight corridors; SUMMARY notes DHM can collapse tunnels); rand unchanged (few corridor cells → falls back to the winning ortho kernel).
- **Effort**: S (~60 LOC inside the existing kernel branch + one static mask table). **Risk**: axis spread doubles heat density per corridor cell vs disk — may need mass_normalize (knob exists); dense win is only ~1.5% above noise floor so effect must be measured on tunel/maze specifically.
- **Verify plan**: dense + tunel (p64 t1, 10k, 2 runs): shipped-winning spread config (ortho r2 f0.5) vs mode 5 same radius/falloff, DHM defaults on.

### GUIDANCE-10. Upstream (flow-directed) heat shift — warn the queue tail, not the jam core
- **Hypothesis**: heat placed on the jam cell mostly penalizes agents already committed to it; shifting part of the contribution UPSTREAM (against the executed flow direction into that cell) penalizes the approach lanes early enough for DHM to reroute agents before they join the queue.
- **Mechanism**: the dyn-GG collector already computes per-move direction from prev-loc snapshots (`executor_dispatch.cpp:763-780`) and `DynamicGraphGuidance` accumulates directed `flow_[from][dir]` (`dynamic_graph_guidance.hpp:49-57`). Add a read hook (published flow, e.g. `dominant_inflow_dir(cell)`) and, in `emit()`, when `LORR_EPIBTX_STUCK_SPREAD_UPSTREAM_FRAC>0` (default 0), deposit that fraction of the WAIT contribution into the K cells straight upstream of the dominant inflow direction (falloff per step), the rest at the cell. Piggybacks on dyn-GG collection gates (STEP-only, not iron).
- **Expected effect**: rand/dense +1-2% and possibly fulfill (queues into stations have a stable inflow direction). Differs from anticipatory-DHM (predicted TrafficFlow ribbons — which LOST on fulfill −13.5% in the 3-way) by using *executed* flow: it inherits reactive-DHM's precision, only relocating the penalty spatially.
- **Effort**: M (~120 LOC: flow getter + emit branch). **Risk**: dominant direction is noisy at low flow → gate on flow magnitude; double-signal with dyn-GG contra term if both enabled (document exclusivity).
- **Verify plan**: dense (p64 t1) + fulfill-B (p4 t16), 10k, 2 runs: DHM-on baseline vs `UPSTREAM_FRAC={0.3,0.6}`, K=3.

### GUIDANCE-11. Two-timescale heatmap: fast reactive + slow structural field
- **Hypothesis**: one EMA cannot represent both transient jams (need fast decay to release detours) and chronic hotspots (need long memory so agents persistently avoid structurally bad cells); a slow second field captures the Pikachu-style structural signal ONLINE and adds it to the DHM penalty without waiting for the offline bake pipeline.
- **Mechanism**: `MovementHeatmap` is a single-buffer pair with one decay (`movement_heatmap.cpp:14-44`). Add an optional second accumulator inside the class (`slow_badness_`, decay e.g. 0.999 vs fast 0.95), committed in the same `begin_commit` (one extra O(map) pass, gated), published together. Consumption: in the DHM penalty build (`dynamic_heuristic_matrix.cpp:255-282`) `norm = max(norm_fast, LORR_EPIBTX_DIJKSTRA_SLOW_WEIGHT × norm_slow)` (env default 0 → identical). Collector/emit untouched — both fields fed by the same emit stream.
- **Expected effect**: dense/rand +1-2%: after a jam dissolves, fast field forgets in ~20 ticks and agents flood back into a structurally bad junction; slow field keeps a floor penalty there. On fulfill this approximates the two-pass `LORR_HM_CONGESTION_DUMP/LOAD` bake (which needs a separate run) in a single run.
- **Effort**: M (~100 LOC). **Risk**: fulfill DHM env-tuning is exhausted (PR#10) — this is new signal shape, not a λ retune, but the honest prior is that fulfill's reactive field is already near-saturated → primary target dense/rand. Slow field can entrench detours (self-fulfilling avoidance); cap via existing threshold knob.
- **Verify plan**: dense (p64 t1) + rand-C focus, 10k, 2 runs: DHM baseline vs `SLOW_WEIGHT={0.3,0.7}` (fast config = shipped defaults).

### GUIDANCE-12. Openness-adaptive spread radius (S)
- **Hypothesis**: the ideal heat footprint scales with local free space — radius-2 disks won on open dense but a radius-2 disk in a width-1 maze corridor spills through to parallel corridors (mode 1-3) or saturates the corridor (mode 4); scaling the kernel radius by cell openness keeps the dense win and removes the tight-map regression risk that blocks flipping spread to default.
- **Mechanism**: `get_cell_constrainedness(radius)` (`cell_openness.hpp:22`) already provides a lazily-built per-cell [0,255] narrowness score with lock-free reads. In `emit()` (`executor_dispatch.cpp:584+`), when `LORR_EPIBTX_STUCK_SPREAD_ADAPTIVE=1` (default 0): effective_radius = radius × (255 − constrainedness)/255 rounded (open → full r, narrow → 0/point). For kernel modes precompute kernels per radius 0..r once.
- **Expected effect**: unblocks the "flip spread to kDefaults" recommendation from heatmap iter1 (blocked on regression fear): dense keeps ~+4%, tunel/maze protected. Direct extension of the campaign's live lead.
- **Effort**: S (~50 LOC + kernel-per-radius table). **Risk**: openness radius (R for constrainedness) is one more knob; interaction with mode 4 BFS (already wall-aware) is redundant → apply only to modes 1-3.
- **Verify plan**: dense + tunel + simple (p64 t1, 10k, 2 runs): shipped spread (ortho r2) vs adaptive; success = dense parity (±0.5%) AND tunel/maze no regression, enabling a default flip proposal.

### GUIDANCE-13. Finally test the untested DHM dead-zone threshold against tunnel collapse (S quick win)
- **Hypothesis**: `LORR_EPIBTX_DIJKSTRA_THRESHOLD` (implemented in heatmap iter1, explicitly "ещё НЕ тестированы" in SUMMARY) removes penalty from mildly-warm cells and prevents the documented DHM tunnel catastrophe (tunnel-16 −82% in the DHM ablation) where every corridor cell is warm and DHM inflates ALL routes equally.
- **Mechanism**: knob already exists end-to-end: `norm -= threshold` before penalty in `dynamic_heuristic_matrix.cpp:262-266` (and the same threshold concept in the stuck block, `epibtx_score.cpp:196-198`). Pure bench: sweep threshold with DHM defaults on the maps where DHM is risky.
- **Expected effect**: tunel group recovers most of the −82% pathological case while dense keeps the DHM benefit; if confirmed, this is a flagship-safety improvement (DHM currently ships ON with λ6 — one bad map class is a live risk).
- **Effort**: S (bench only). **Risk**: threshold that saves tunnels may shave the dense/fulfill win (dead-zone eats signal); that trade-off is exactly what the A/B quantifies.
- **Verify plan**: tunel + dense (p64 t1) and fulfill-B (p4 t16), 10k: `LORR_EPIBTX_DIJKSTRA_THRESHOLD={0,0.1,0.25}`, 1 run each + repeat winner.

## Theme C — priority fields

### GUIDANCE-14. Bench + sweep the warehouse intersection priority field (never measured) (S quick win)
- **Hypothesis**: the ×10 multiplier for agents standing on 1-wide tunnel intersections (`priority_field.cpp:35-63`: all 4 ortho free + ≥3 diagonal walls) lets turning agents win resource capture before the convoy flattens them — worth throughput on fulfill, but the default 10 is a guess and the whole feature has zero bench data (planning-27).
- **Mechanism**: everything exists: PROGRAM builder (`priority_field.cpp:28-69`), consumption `robot_power[r] *= field.get(pos)` post-modifiers (`epibtx.cpp:824-833`), config `LORR_PRIORITY_FIELD=PROGRAM` + `LORR_PRIORITY_FIELD_INTERSECTION_MULT`. Run the A/B and the mult sweep; nothing to code.
- **Expected effect**: fulfill-A/B +0.5-2% if the "паровозик pushes turners past their turn" story is real; zero on other maps (builder returns empty). Also produces the baseline row every later priority-field idea needs.
- **Effort**: S (bench only). **Risk**: robot_power feeds both build order and consider() objective — a ×10 outlier may distort LNS objective more than it fixes turns (sweep 3/10/30 to see the shape); may be within fulfill noise (1-3%) → 2 runs mandatory.
- **Verify plan**: fulfill-A/B 10k p4 t16, 2 runs: baseline vs `LORR_PRIORITY_FIELD=PROGRAM` × `LORR_PRIORITY_FIELD_INTERSECTION_MULT={3,10,30}`.

### GUIDANCE-15. Topology-programmatic PriorityField beyond warehouse: corridor & bridge cells
- **Hypothesis**: agents standing INSIDE narrow corridors and on bridge cells should clear them before anything else queues; a topology-driven priority field (corridor cells ×m, bridge endpoints ×m) generalizes the warehouse intersection trick to maze/room/orz where the PROGRAM builder today returns an empty field.
- **Mechanism**: extend `PriorityField::PriorityField(MapType, Map)` (`priority_field.cpp:28-31` early-returns for non-WAREHOUSE): for other map types build from observable topology — cells with `corridor_axis`-style mask (2 opposite free neighbors; share the helper with `gg_topology_passes.cpp:60-72`) and cells adjacent to Tarjan bridges (`topology::bridge_edges`, already used at `gg_topology_passes.cpp:197`) get `LORR_PRIORITY_FIELD_CORRIDOR_MULT` (default 1.0 → field stays neutral ⇒ `empty()` semantics preserved by skipping assignment when mult==1).
- **Expected effect**: maze/room/tunel +1-3% (corridor dwellers get built first → corridors drain head-first, same mechanism as heat-priority but structural and zero-runtime-cost); orz bridges likewise. Complements dynamic heat-priority (that one is RANDOM-gated and needs heat to accumulate; this is instant and static).
- **Effort**: M (~70 LOC builder + shared helper extraction). **Risk**: prioritizing everyone in a long corridor is a no-op relative ordering INSIDE the corridor (all ×m) — the win must come from corridor-vs-open ordering; if build order barely matters on these maps the effect is noise. Keep default-off.
- **Verify plan**: dense + tunel (p64 t1, 10k, 2 runs): baseline vs `LORR_PRIORITY_FIELD=PROGRAM, LORR_PRIORITY_FIELD_CORRIDOR_MULT={2,5}`; orz separately (p4 t16).

### GUIDANCE-16. Queue-head gate for heat-priority (S)
- **Hypothesis**: heat-priority (implemented, unverified) multiplies power for EVERY agent standing in a hot cell — the whole queue gets boosted equally, which reorders nothing inside the jam; boosting only queue HEADS (agents whose next forward cell is cooler than their own) drains jams head-first as intended.
- **Mechanism**: in the heat-priority block (`epibtx.cpp:841-861`), before applying the multiplier compare `heatmap.get(pos)` vs `heatmap.get(forward_neighbor(pos, dir))` (position/dir available from `robots[r].pos`): apply boost only if `heat(front) < heat(self) × LORR_EPIBTX_HEAT_PRIORITY_HEAD_RATIO` (default 0 → gate off, current behavior). O(1)/agent preserved.
- **Expected effect**: sharpens the not-yet-benched heat-priority on rand/dense (+0.5-1.5% over ungated variant); rescues it if the ungated version reads neutral because uniform queue boost cancels itself.
- **Effort**: S (~15 LOC). **Risk**: "front cell" for a rotating agent is ill-defined (use current facing dir — that IS the resource it will claim); jam interior mislabeled as head when heat is patchy — ratio knob absorbs it.
- **Verify plan**: dense (p64 t1, 10k, 2 runs), 3 cells: baseline / `HEAT_PRIORITY_LAMBDA=1` / `+HEAD_RATIO=0.8`. Piggyback on the pending dyn-GG validation batch.

## Theme D — GG × DHM interaction

### GUIDANCE-17. Ratio-preserving (multiplicative) DHM penalty mode
- **Hypothesis**: the additive DHM penalty (flat `+round(λ·norm·scale)` per cell entry, `dynamic_heuristic_matrix.cpp:166,:247-282`) dilutes the GG penalty:ok ratio exactly in congested zones (orz 8:1 becomes ~(8+p):(1+p)) — so congestion feedback progressively erases the snake's directional signal where it matters most; scaling the penalty by the edge's GG weight preserves the ratio and keeps flow sorted under load.
- **Mechanism**: in `build_row`'s relax (`dynamic_heuristic_matrix.cpp:113-166`), replace `edge_cost = graph_weight + cur_penalty` with mode 1: `edge_cost = graph_weight × (1 + cur_penalty × inv_scale)` (integerized: `graph_weight + (graph_weight × cur_penalty) >> k`), knob `LORR_EPIBTX_DIJKSTRA_PENALTY_MODE` (default 0 = additive, byte-identical). max_edge_weight bound for the Dial ring recomputed accordingly (`:287-292`).
- **Expected effect**: orz-like and warehouse GG maps where DHM is active: +1-2%; on GG-neutral cells (weight equal all dirs) multiplicative == additive up to scale, so open rand unaffected. This is the first idea to treat GG and DHM as one composed cost, per the doc's "double-count" open question 3, but on the ratio axis nobody touched.
- **Effort**: S-M (~40 LOC + overflow audit vs uint16 dist ASSERT 182). **Risk**: multiplying penalty on already-expensive against-flow edges (100×) can explode distances → cap per-edge extra at `LORR_..._PENALTY_CAP` (knob exists); could over-punish necessary against-flow moves in dead-ends.
- **Verify plan**: fulfill-B + orz (p4 t16) and dense (p64 t1), 10k, 2 runs: DHM defaults, MODE={0,1} (+cap sweep if mode 1 loses to overflow-ish behavior).

### GUIDANCE-18. Task-density anticipatory field: pre-penalize future pickup/delivery hot zones
- **Hypothesis**: cells around many CURRENT agent targets are guaranteed near-future congestion (every targeted agent will converge and dwell); adding a target-density term to the anticipatory penalty warns earlier and more reliably than TrafficFlow ribbons (whose idealized shortest paths lost on fulfill), because target positions are ground truth, not predictions.
- **Mechanism**: alongside `build_anticipatory_penalty` (`async_step_planner.cpp:46-129`, currently `traffic_at`-only), build `target_density[cell] = Σ_r [robots[r].target in ring(cell, R)]` from planner-side targets (the same source the DHM importance ranking already reads), normalize, add `round(λ_task·norm·scale)` into the same penalty vector BEFORE the existing max-relaxation spread. New env `LORR_EPIBTX_DIJKSTRA_TASKDENSITY_LAMBDA` (default 0). NB: exclude each agent's OWN target from its penalty is impossible in a shared field — combine with GUIDANCE-08's mask scale (density warns the crowd; mask spares the finisher) or accept the small self-tax.
- **Expected effect**: rand/dense +1-2% (goal clusters on random maps create emergent hotspots the reactive field only sees after the fact); this is exactly the "goal distribution" input channel Online-GGO feeds its policy — imported without the CNN.
- **Effort**: M (~90 LOC on worker thread, O(N + map)). **Risk**: on fulfill target cells = fixed stations → the field is static and duplicates what reactive heat already learned (expect neutral there, don't oversell); double-count with GUIDANCE-08 mask needs an explicit rule (mask wins at the exact goal cell, density applies to the ring).
- **Verify plan**: dense (p64 t1) + fulfill-B (p4 t16), 10k, 2 runs: anticipatory off baseline vs `TASKDENSITY_LAMBDA={2,6}`, radius 2 (reuse anticipatory_radius plumbing).

### GUIDANCE-19. Directional flow bake: dump DynamicGraphGuidance flow → bake per-direction FW weights into the .txt (offline, extends GG-28)
- **Hypothesis**: the scalar heat bake (GG-28 / `gg_bake_heatmap.py`) can only inflate cells; baking the OBSERVED dominant flow directions (from a real run's executed per-(cell,dir) flow) into per-direction FORWARD weights produces a data-driven snake that fixes hand-snake phase/section errors — the exact fine-tune the LRR2023 winner did by hand from wait heatmaps, but directional and automated.
- **Mechanism**: (1) add `LORR_DYN_GG_DUMP=<tag>`: at run end (same hook family as `maybe_dump_congestion_profile`, `async_step_planner.cpp:136+`) write `published_` flow of `get_dynamic_gg()` (requires enabling the collector via existing dyn-GG λ or a collect-only flag) to `/tmp/ggflow_<tag>`. (2) extend `scripts/gg_bake_heatmap.py`: for each cell with flow asymmetry ≥ τ, set FW weight of the minority direction to `ok×ratio` (bounded), majority to `ok`; write the standard `.txt` (`GraphGuidance::operator>>` format, auto-loaded from `solution/guidance_graphs/<map>.txt` per `shared_env_bridge.cpp:455-469`).
- **Expected effect**: warehouse/orz +1-3% over hand snake if observed equilibrium flow disagrees with the hand phases anywhere (it will — hand snake ignores task distribution); zero eval-runtime cost (static file).
- **Effort**: M (dump hook ~60 LOC + ~120 LOC python). **Risk**: baked directions overfit the run's task seed → validate across 2 dump seeds and bake the intersection; feedback loop (flow measured UNDER old GG) — one iteration only, don't chase fixpoint.
- **Verify plan**: dump on fulfill-A baseline run (collector on, λ tiny), bake, then fulfill-A/B 10k p4 t16 2-run A/B: hand `.txt` vs baked `.txt` (loaded via `LORR_LOAD_GG`).

## Theme E — unconventional / contrarian

### GUIDANCE-20. (CONTRARIAN) Platoon bonus: reward moving WITH the executed flow in tight maps
- **Hypothesis**: on width-1 topology (maze, tunel, warehouse H-tunnels) spreading traffic (LTM usage-penalty) is counterproductive — there is nowhere to spread; throughput there is maximized by CONVOYING: rewarding FORWARD moves aligned with the dominant executed flow direction forms trains, reduces head-to-head rotation churn, and raises corridor utilization.
- **Mechanism**: dyn-GG's `rebuild_penalty` currently only PENALIZES (usage λ / contra λ / ant λ ≥ 0 → uint32 penalty, `dynamic_graph_guidance.hpp:62-71`). Add a signed variant: new env `LORR_EPIBTX_DYN_GG_ALIGN_BONUS_LAMBDA` (default 0) building a second table `bonus[c][d] = round(scale·λ_b·usage_norm)`; consumption in the score block (`epibtx_score.cpp:486-501`): `dist −= bonus(from,dir)` for FORWARD steps, clamped ≥0. Gate INVERTED vs the usual: apply only when `get_cell_constrainedness ≥ thr` (tight cells), i.e. explicitly NOT `_RANDOM_ONLY`.
- **Expected effect**: tunel/maze +1-3% if convoying beats spreading there (TFOG's room −21% result and Online-GGO's 0-gain-on-maze both hint that anti-congestion steering is wrong for tight maps — nobody tested the OPPOSITE sign). Marked contrarian: directly inverts the LTM principle the implemented dyn-GG follows.
- **Effort**: M (~80 LOC reusing dyn-GG tables). **Risk**: positive feedback (rich-get-richer flow) can starve the counter-direction entirely → cap bonus and keep decay; contra-λ and align-bonus must not both be on for the same edge set.
- **Verify plan**: tunel + maze slice of dense (p64 t1, 10k, 2 runs): dyn-GG all-off baseline vs `ALIGN_BONUS_LAMBDA={1,2}` with constrainedness gate; also confirm rand unaffected (gate) in the same dense run.

### GUIDANCE-21. (CONTRARIAN) Priority-scaled guidance adherence: the urgent ignore the snake
- **Hypothesis**: guidance weights exist to organize the MASSES; forcing near-goal/high-power agents to respect snake detours costs completions, so scaling the GG-derived score addends by (1 − robot_power) — strict adherence for far/low-priority agents, near-free routing for imminent finishers — beats uniform adherence.
- **Mechanism**: HM-baked GG can't be per-agent, but every OP-LEVEL guidance addend can: in `epibtx_score.cpp` scale the op_weight addend (:466), the dyn-GG penalty (:500) and the GUIDANCE-01 WAIT addend by `(1.0 − LORR_EPIBTX_GG_ADHERENCE_POWER_SCALE × robot_power[r])` (env default 0 → no change; robot_power ∈ [0,1] already computed per solve in `recompute_order_and_power`, `epibtx.cpp:773-813`). Requires passing r's power into the score path (already accessible — scoring is per-robot).
- **Expected effect**: fulfill/orz +0.5-2% when combined with any active op-level guidance (GUIDANCE-01/02, dyn-GG): finishing agents stop paying tolls. Marked contrarian: guidance research assumes uniform fields; per-agent adherence is an unexplored axis in the whole doc.
- **Effort**: M (~40 LOC, but only meaningful stacked on an active op-level guidance flag). **Risk**: high-power agents cutting against flow into a one-way tunnel can jam the convoy they skipped — cap the discount at e.g. 0.5; effect nil at flagship defaults (all op-level addends off) so it must ride another idea's A/B.
- **Verify plan**: stack on GUIDANCE-02 (iron) or dyn-GG D1 sweep (rand): winner config vs winner+`ADHERENCE_POWER_SCALE=0.5`, 10k, 2 runs, threading per map size.

---

## Coverage check
- Sub-themes: static GG weights/W-plane (01-07), heatmap dynamics (08-13), priority fields (14-16), GG×DHM interaction (08,13,17,18), contraflow/anticipatory concretization (03,04,05,10,18,19), warehouse/iron large-map guidance (01,02,05,06,14,19). ≥4 themes ✔
- Contrarian ideas: GUIDANCE-20, GUIDANCE-21 (marked) ✔
- S-effort quick wins: GUIDANCE-02, 04, 05, 09, 12, 13, 14, 16 ✔ (≥3)
- Dead-axes audit: no per-tick reservation, no desire reordering, no one-step consider gate, no warm-start, no per-map backend dispatch (only single-effect default-off gates), no EXEC delay-stop, no DHM λ/decay retune on fulfill (08/11 change signal STRUCTURE and target dense where noted), no scheduler regret, no occ-bitset/density-gate, no heatmap cap/scale, no BACKGROUND lookahead, no GPU.
- Dedup vs GG-01..32 + implemented default-off stack (dyn-GG, topology passes, env profiles, bake, heat-priority): each idea either adds a NEW mechanism (01,03,04,06,07,08,09,10,11,12,15,16,17,18,19,20,21) or is the first measurement of an implemented-but-never-benched knob with a concrete hypothesis (02,05,13,14).
