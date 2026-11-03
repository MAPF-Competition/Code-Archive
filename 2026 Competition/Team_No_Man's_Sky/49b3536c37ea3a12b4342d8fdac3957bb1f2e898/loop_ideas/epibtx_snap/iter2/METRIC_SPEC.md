# iter2 — FINAL METRIC BATTERY SPEC (synthesis of multistep / goalprox / antigame)

Goal: scalar metrics computed offline on the EPIBTX replay stand (`tools/epibtx_replay.cpp`,
HM-only, after `solve()`) that monotonically correlate with real lifelong throughput
(`numTaskFinished` over 10000-tick sim), beating the current one-step `get_score()`.
All metrics are printed AT ONCE as extra columns per tick, so ONE stand run yields every
metric; correlation vs throughput is computed offline (real-sim is ~15 min/run).

All APIs below were re-opened and verified against code (file:line cited). No source modified
during synthesis.

---

## 0. Verified ground truth (re-opened this session)

- `EPIBTX::get_desires()` → `std::vector<uint32_t>` (epibtx.hpp:342, body epibtx.cpp:3131).
  `desires[r]` = chosen op index, ALWAYS a validated op.
- `EPIBTX::get_smart_dist_dp_ref()` → `const std::vector<std::vector<int64_t>>&`
  (epibtx.hpp:374-376). `smart_dist_dp[r][op]`. **WARNING**: entries for ops that fail
  `validate_path` are 0 — only index `desires[r]` and op 0 (both always valid).
- `EPIBTX::get_action_horizon()` → `std::vector<std::vector<ActionType>>` (epibtx.hpp:368,
  body 3265). Per robot = `desires[r]` unrolled to TRIMMED depth (`get_operation_depth`,
  operations.cpp:206-224; op 0 WWW → length-1 `[WAIT]`). `forced_first_action_override_`
  applied to `out[r][0]` (epibtx.cpp:3267-3271).
- `EPIBTX::get_robot_desires_ref()` → `const std::vector<std::vector<uint32_t>>&`
  (epibtx.hpp:378-380). `robot_desires[r]` = primitive-lock-filtered, smart_dist-sorted
  allowed ops.
- `EPIBTX::get_actions()` → first action per robot (epibtx.cpp:3251-3263).
- `robot_power` is a `std::vector<double>` member (epibtx.hpp:105), PROTECTED, **no getter**.
  Plan adds `get_robot_power_ref()` (see §2). Default battery does NOT need power; power
  variants are deferred.
- Score: `cur_score` (epibtx.hpp:63), accumulated in `update_score` (epibtx.cpp:1137-1140):
  `cur_score += sign·(get_smart_dist(r,0) − get_smart_dist(r,desired))·robot_power[r]`.
  `get_smart_dist(r,x) == smart_dist_dp[r][x]` (O(1), epibtx.cpp:1122-1124). `old_score`
  member at epibtx.hpp:65.
- `get_smart_dist_IMPL` (epibtx.cpp:579): on stand (DIJKSTRA_LAMBDA/STUCK_LAMBDA/OP_INHERIT
  forced 0, replay.cpp:188-190; compress is RANDOM-only) reduces to
  `dist = (dist_hm + depth)·ops_size − op`, `dist_hm = get_hm().get(path.back(),target)`
  (line 591), `ops_size = get_operations().size()` (line 1090).
  **EARLY-HIT** (epibtx.cpp:808-815): for `d∈[0,depth)`, if
  `get_graph().get_pos(path[d]).get_pos() == target` → `dist = d − bonus·(depth−d)` (bonus
  default 0 → `dist = d`), then `·ops_size − op`. This is EXACTLY a NODES-path cell-equality
  test against target → `poses_path[d]==target` is the canonical arrival check (poses_path[d]
  is the cell of nodes_path[d], operations_map.cpp:26).
- Operations: `get_operations()` → `std::vector<Operation>`, `Operation = std::vector<ActionType>`
  length `depth` (WAIT-padded, operations.cpp:129). **op 0 = WWW** (all WAIT), explicitly
  inserted at `pool.begin()` (operations.cpp:147-155) → `desires[r]==0 ⟺ WAIT-op`,
  `get_operations()[0][0]==WAIT`.
- `get_operations_map().get_nodes_path(node,op)` / `.get_poses_path(node,op)` → `const Path&`
  length depth (operations_map.cpp:60-76). **Collapse rule** (get_paths, operations_map.cpp:8-35):
  if ANY action leads to `!to_node` the WHOLE path is `Path(depth,0)`. `validate_path`
  (epibtx.cpp:526-531) checks only `poses_path[0]>0` → **every validated op (incl. every
  `desires[r]`) has all path cells non-zero**. op 0 WWW → `[curr,curr,curr]`.
- `get_hm().get(node, target)` → `uint32_t`; `kInvalidDist == 65535` (heuristic_matrix.hpp:104).
  `max_dist ≤ map_diameter ≤ 3712` (heuristic_matrix.hpp:97-98) → int64 sums over ≤10000
  agents NEVER overflow.
- `ActionType { FORWARD, ROTATE, COUNTER_ROTATE, WAIT }` (action_model.hpp:8-13).
- `robots[r]`: `.node`, `.target` (1-based cell, 0 = no task), `.priority` (-1=disabled),
  `.pos` (Position; `.get_pos()` cell, `.get_dir()`), `.move_phase` (ActionType),
  `.in_delay`, `.is_disable()` (priority==-1, robot.cpp:9-11),
  `.in_forward_primitive()` (robot.cpp:13-16). (robot.hpp:12-48.)
- **FREE-agent** (planner has real op[0] freedom): `!is_disable() && !in_delay &&
  move_phase==WAIT` (primitive_lock semantics, epibtx.hpp:22-53). Only FREE agents' WAIT is
  a planner CHOICE; forced WAIT (delay/mid-primitive) is not the planner's fault.

---

## 1. THE BATTERY (final 9 columns, ranked by expected correlation strength)

Design law (from iter1 THROUGHPUT_VERDICT.md + base-quality.md): a good metric must value
real MOTION toward goals and PENALIZE unproductive STANDING, while NEVER rewarding the
dropping of SACRIFICIAL BACKWARD moves (the consider-gate gold-separator failure: gate raised
one-step score to +1.8M on fulfill-A while throughput collapsed 34669→2400; on tunnels
−95..−99%; mechanism = forbidding backward steps that clear congestion → motion_ratio
0.80→0.087, planned_wait 0.11→0.90). Concretely: a sacrificial backward FORWARD must be
credited as MOTION (its op0==FORWARD / it is non-WAIT), never penalized below a WAIT; only
WAIT-when-you-could-move is penalized.

Anchors (`old_score`, `motion_ratio_free`) are MANDATORY so every offline correlation is
measured against the proxy we must beat AND the simplest proven tracker.

| # | column | kind | why it should beat one-step / which failure it fixes |
|---|---|---|---|
| A0 | `old_score` | anchor | the proxy to beat = current `replay_score`; identical number, kept for direct comparison |
| A1 | `motion_ratio_free` | anchor/primary | iter1's proven 1:1 throughput tracker (0.80↔high, 0.087↔collapse); fraction of FREE agents choosing FORWARD first; gate-killer |
| 1 | `forward_commit_ratio` | primary | scale-free [0,1] plan-side motion_ratio: fraction of fleet horizon steps that are HM-reducing FORWARD; sharpest WAIT/gate discriminator, robust to far-agent magnitude domination |
| 2 | `path_progress_forward` | primary | magnitude companion: Σ per-step HM-reduction over FORWARD steps, clamped ≥0 so sacrificial backward = 0 not negative (gate-safe) |
| 3 | `goal_arrival_count` | primary | most throughput-shaped: # agents whose op-path steps ONTO target within horizon; structurally NOT gameable by standing still |
| 4 | `unproductive_wait_share` | primary (anti) | direct analog of `planned_wait_share` (0.11→0.90 under gate); fraction of FREE-reachable agents that WAIT despite a FORWARD alternative existing; expected NEGATIVE corr → print `1 − share` companion |
| 5 | `proximity_weighted_progress` | secondary | near-goal steps weighted higher via `1/(1+hm/scale)`; rewards finishing-soon agents that drive throughput; SIGNED (sacrificial not clamped) but near-goal weighting makes far-back negligible |
| 6 | `goal_arrival_credit` | secondary | timing-weighted arrivals Σ(depth−arrive_step); finer than the count, mirrors early_hit_bonus semantics |
| 7 | `spin_share` | diagnostic (anti) | fraction of FREE-reachable agents whose whole op is ROTATE/WAIT with zero net cell shift (idle-spin); print `1 − share`; complements wait-share on narrow maps |

Total NEW columns = 8 (A0 is already printed). De-duplication notes are in §6.

### A0 — `old_score` (anchor)
`= solver.get_score()` (current `replay_score`). Already computed; keep verbatim.

### A1 — `motion_ratio_free` (anchor / primary; antigame M1)
```
Free = { r : is_free(r) && reachable(r) }      # FREE and hm(node,target) ∈ (0, kInvalidDist)
motion_ratio_free = |{ r∈Free : ops[desires[r]][0] == FORWARD }| / max(1, |Free|)   ∈ [0,1]
```
- Numerator counts ANY FORWARD first action including sacrificial backward (NOT requiring
  progress>0) — the exact anti-symmetry the gate violated.
- `|Free|==0` → 1.0 (nothing to move; not a penalty). Also print companion `free_cnt` so the
  offline tool can down-weight/filter ticks with tiny `|Free|`.
- Anti-gaming: gate parks FREE agents on WAIT → ratio → ~0.09 (the observed 0.087); all-WAIT
  → 0; sacrificial backward → counted (op0==FORWARD); cannot be raised by dropping FORWARDs.

### 1 — `forward_commit_ratio` (multistep M4)
```
num   = Σ_r Σ_{d=0..D-1} [ op[d]==FORWARD AND hm(P_d,T) < hm(P_{d-1},T) ]     # over active
denom = Σ_r D                                                                  # full depth, active only
forward_commit_ratio = num / max(1, denom)     ∈ [0,1]
```
P_{-1}=robots[r].node, P=nodes_path(node,desires[r]), T=target, D=depth, op=get_operations()[desires[r]].
- Boolean per step (not magnitude) → robust to a few far agents with huge HM dominating
  (the failure of the magnitude-based one-step score).
- Anti-gaming: all-WAIT → num=0 → 0; gate (90% WAIT) → num crashes, denom stays → collapse;
  sacrificial backward step (op[d]==FORWARD, hm increases) NOT in num but in denom → slightly
  lowers locally, BUT the freed agent's forward steps raise num → fleet ratio nets positive.

### 2 — `path_progress_forward` (multistep M1)
```
M = Σ_r Σ_{d=0..D-1} is_forward(o,d) · max(0, hm(P_{d-1},T) − hm(P_d,T))
is_forward(o,d) = (get_operations()[o][d] == FORWARD)
path_progress_forward = M       (also print path_progress_forward_mean = M / max(1, active))
```
- `max(0,·)`: a FORWARD that increases HM (sacrificial/detour) contributes 0, never negative
  — must not score below a WAIT (critical anti-gaming choice).
- Anti-gaming: WWW → 0; gate parks agents → forward credit drops → ranks BELOW base (opposite
  of one-step score); backward-to-clear-tunnel contributes 0 while the freed through-agent
  posts positive forward credit → fleet M reflects cleared throughput.

### 3 — `goal_arrival_count` (multistep M5 / goalprox M1)
```
arrive(r) = 1 if ∃ d∈[0,D): poses_path(node,desires[r])[d] == target  else 0
goal_arrival_count = Σ_{r active} arrive(r)
```
- Anti-gaming: WWW only counts if already ON target (degenerate, those reassign) → ≈0;
  no agent reaches goal under gate/thrash → ≈0; arrivals can only be FEWER if agents move
  less — there is NO way to inflate by standing still (strongest structural guarantee).
- Edge: agent already at target (hm(node,target)==0) over-counts slightly; uniform across
  configs (no ranking bias). Optional knob `exclude_already_on_target` skips hm==0.

### 4 — `unproductive_wait_share` (antigame M3)
```
FreeReach = { r : is_free(r) && reachable(r) }
had_move(r) = ∃ op ∈ robot_desires[r] : get_operations()[op][0] == FORWARD
waited(r)   = (op0(r) != FORWARD)
unproductive_wait_share = |{ r∈FreeReach : waited(r) && had_move(r) }| / max(1, |FreeReach|)
print companion: productive_motion_share = 1 − unproductive_wait_share
```
- Expected NEGATIVE corr with throughput (it MEASURES the vice gate inflated). The `had_move`
  guard (a FORWARD alternative existed in robot_desires) removes false positives where WAIT
  was forced by neighbours.
- Anti-gaming: gate → ~0.9 (the observed planned_wait_share); sacrificial backward
  (op0==FORWARD) NOT counted; all-WAIT → ~1.
- Edge: `robot_desires[r]` never empty for FREE agents (lock-trim only for forced). denom==0 → 0.

### 5 — `proximity_weighted_progress` (goalprox M2)
```
prog_cells(r) = double(smart_dist_dp[r][0] − smart_dist_dp[r][desires[r]]) / ops_size   # SIGNED
w(h)          = 1.0 / (1.0 + h / prox_scale)            # hyperbolic, h=0→1, h→∞→0; prox_scale=10
proximity_weighted_progress = Σ_{r active, reachable} prog_cells(r) · w(hm0(r))
```
- SIGNED prog (sacrificial backward NOT clamped) but near-goal weighting makes far-goal
  backward negligible while strongly valuing near-goal forward → gate (loses near-goal
  forward, "saves" far-goal backward) ranks below base.
- prog via `smart_dist_dp` diff is exact one-step HM-progress (the `/ops_size` removes the
  multiplier; the `−op` residual <ops_size is sub-cell noise, harmless in double).
- Anti-gaming: all-WAIT → desires=0 → prog=0 → 0. Mild risk: a near-goal sacrificial step is
  also penalized; mitigated by motion-share columns + the fact that fleet progress is
  net-positive in normal ticks.

### 6 — `goal_arrival_credit` (multistep M5 / goalprox M1)
```
arrive_step(r) = min d∈[0,D) : poses_path[d]==target   (else "none")
goal_arrival_credit = Σ_{r active, arrive} (D − arrive_step(r))
```
- Earlier arrival (smaller step) = more credit; mirrors early_hit_bonus (epibtx.cpp:807-814).
  Same structural anti-gaming as the count.

### 7 — `spin_share` (antigame M5)
```
FreeReach = { r : is_free(r) && reachable(r) }
has_forward(r) = ∃ d∈[0,D): op[d]==FORWARD
net_shift(r)   = (cell(nodes_path.back()) != robots[r].pos.get_pos())
has_rot(r)     = ∃ d∈[0,D): op[d] ∈ {ROTATE, COUNTER_ROTATE}
spin(r) = is_free(r) && reachable(r) && !has_forward(r) && !net_shift(r) && has_rot(r)
spin_share = |{ r : spin(r) }| / max(1, |FreeReach|)
print companion: productive_orientation = 1 − spin_share
```
- Catches idle-spin (rotate-in-place at reachable goal) that a naive motion metric misses
  (ROTATE looks like a "non-WAIT action"). A single ROTATE leading to a FORWARD has
  has_forward=true → NOT spin (justified turn not penalized). Sacrificial backward has
  has_forward=true → NOT spin.

---

## 2. IMPLEMENTATION PLAN — `tools/epibtx_replay.cpp`

### 2.1 Expose the solver from `run_planner`
`run_planner` (replay.cpp:47-82) currently returns only `solver.get_score()` and lets the
solver die. To compute per-robot metrics the solver must outlive it. Minimal, low-risk
refactor:

- Add a `ReplayMetrics` POD struct (in the anonymous namespace, near `TickResult`):
  ```cpp
  struct ReplayMetrics {
      double old_score = 0.0;
      double motion_ratio_free = 0.0;   uint32_t free_cnt = 0;
      double forward_commit_ratio = 0.0;
      double path_progress_forward = 0.0;   double path_progress_forward_mean = 0.0;
      long long goal_arrival_count = 0;     double goal_arrival_credit = 0.0;
      double unproductive_wait_share = 0.0;
      double proximity_weighted_progress = 0.0;
      double spin_share = 0.0;
  };
  ```
- Add a free function `compute_replay_metrics(const straple::EPIBTX& solver,
  const straple::Robots& robots) -> ReplayMetrics` that runs the §1 formulas in ONE pass
  over robots (each metric is O(N·depth); total O(N·depth), negligible vs solve). It reads
  ONLY `solver.get_desires()` / `get_robot_desires_ref()` + globals `get_hm()`,
  `get_operations()`, `get_operations_map()`, `get_graph()`, `get_config()` + `robots`.
- Change `run_planner` to ALSO emit metrics. Two clean options (pick the first):
  (a) For the `"EPIBTX"` branch, after the multi-pass loop, call
      `out_metrics = compute_replay_metrics(solver, robots); return solver.get_score();`
      where `out_metrics` is a new `ReplayMetrics&` out-param added to `run_planner`'s
      signature (default-construct in `worker`, pass `res_metrics`). For
      `EPIBTX_LNS`/`PEPIBTX_LNS2`, those solvers expose the same getters (they derive the
      objective identically) — compute metrics there too if/when those configs are replayed;
      for the FIRST landing, computing for the `"EPIBTX"` branch covers the whole config
      battery in §5 because every config in §5 sets `LORR_PLANNER=EPIBTX`.
  (b) (heavier) make `run_planner` return `std::pair<double,ReplayMetrics>` — touches the
      return-type at all three planner branches; (a) with an out-param is smaller.

  Insertion point in EPIBTX branch: replay.cpp:66 (`return solver.get_score();`) becomes
  `out_metrics = compute_replay_metrics(solver, robots); return solver.get_score();`.

### 2.2 `TickResult` carries the metrics
Add `ReplayMetrics metrics;` to `TickResult` (replay.cpp:234-243). In `worker`
(replay.cpp:265): `res.replay_score = run_planner(planner, robots, end_time, threads,
res.metrics);`.

### 2.3 EXTENDED output line (KEEP default REPLAY byte-compatible)
`scripts/epibtx_snapshot_bench.py:parse_replay` (line 205-213) splits on `\t` and reads
EXACTLY 10 fields (indices 1..9: tick agents map_type ref_planner replay_planner ref_score
replay_score rel_diff_pct solve_ms). **The first 10 tab-fields MUST stay identical** or every
existing replay run breaks.

Plan: APPEND the new columns AFTER `solve_ms`, gated by an env flag so the default line is
byte-identical:
- Env `LORR_EPIBTX_REPLAY_METRICS` (default off). When OFF → print the SAME line as today
  (replay.cpp:325-327) → `parse_replay` unaffected, all existing tooling works.
- When ON → print the same 10 fields, then append the §1 columns tab-separated, in a FIXED
  documented order:
  ```
  REPLAY\t<...10 existing...>\t<old_score>\t<motion_ratio_free>\t<free_cnt>\t
  <forward_commit_ratio>\t<path_progress_forward>\t<path_progress_forward_mean>\t
  <goal_arrival_count>\t<goal_arrival_credit>\t<unproductive_wait_share>\t
  <proximity_weighted_progress>\t<spin_share>
  ```
  (`old_score` duplicates `replay_score` for self-check; keep it.)
- `epibtx_snapshot_bench.py` change: in `replay_batch`, set the env when a `--metrics` CLI
  flag is passed, and extend `parse_replay` to read the extra fields IF present
  (`if len(f) > 10:` … else leave them absent) — backward-compatible. Write the extra columns
  into the per-snapshot CSV (`process_scenario`, line 240-245 fieldnames list) so the
  correlation tool reads them straight from CSV.

### 2.4 `get_robot_power_ref()` getter (only for deferred power variants)
NOT needed for any §1 default column. If/when a power-weighted variant is wanted, add next to
`get_smart_dist_dp_ref()` (epibtx.hpp:374):
```cpp
[[nodiscard]] const std::vector<double> &get_robot_power_ref() const { return robot_power; }
```
One-line, read-only, no behavior change. Defer until a no-power column proves promising and a
power A/B is justified.

### 2.5 Helpers in `compute_replay_metrics`
- `is_free(r) = !robots[r].is_disable() && !robots[r].in_delay && robots[r].move_phase==WAIT`.
- `reachable(r)`: `h=get_hm().get(robots[r].node,robots[r].target); h!=kInvalidDist && h>0`.
- Guard EVERY `hm.get` against `kInvalidDist` (disconnected sources, Boston-like — MEMORY
  project_bos_disconnected_crash) → treat as 0 contribution / skip, never crash.
- Skip `is_disable()` and `target==0` for "active". Empty/all-disabled fleet → all columns 0
  (ratios guarded by `max(1,·)`), `motion_ratio_free`→1.0 with `free_cnt`=0.

Complexity: O(N·depth) per tick, O(1) extra memory (besides one `unordered_set` IF a future
feasibility column is added — not in this battery). Negligible vs `solve()`.

---

## 3. ANTI-GAMING GATE-RESTORATION PLAN (the bad/gold-separator config)

The metric battery must rank a planner that drops sacrificial moves BELOW base. The empirical
gold separator is the consider-gate (iter1 base-quality.md IDEA 1). It was reverted; this plan
restores it under an env flag, default-OFF, byte-identical when off, so §5 can produce the
"bad" config column without re-deriving anything.

WHAT THE GATE DID (verified, base-quality.md:100-126 + epibtx.cpp:1499-1519):
- It ports the LNS `consider()` (`old_score - 1e-6 <= cur_score`, non-worsening) into base
  `build_impl` at the FREE-LEAF accept. The free-op direct-accept arm is epibtx.cpp:1508-1519
  (`to_r == -1`): it does `wbuf_push(...); add_path(r); return ACCEPTED;`.
- **FREE-LEAF ONLY, NOT push-accept.** iter1 distinguishes Idea 1 (free + push) from Idea 4
  (push only). The gold separator that inflated one-step score while collapsing throughput on
  tunnels is the FREE-leaf gate — it is what refuses the sacrificial side-step a FREE agent
  would otherwise take. The restoration here is the FREE-leaf gate only (matches the
  THROUGHPUT_VERDICT.md A/B that used `LORR_EPIBTX_SCORE_GATE`).

WHERE IT GOES (epibtx.cpp, in `build_impl`, free-op branch):
- At the accept arm `to_r == static_cast<uint32_t>(-1)` (epibtx.cpp:1508), AFTER `add_path(r)`
  (line 1518) and BEFORE `return RetType::ACCEPTED;` (line 1519):
  ```cpp
  if (score_gate_free_leaf_ && cur_score + 1e-6 < old_score) {
      remove_path(r);
      // restore desires[r] to the prior op and continue to the next candidate op
      continue;   // (loop over robot_desires[r]) instead of returning ACCEPTED
  }
  ```
  `old_score` is set at the root `build()` (epibtx.cpp:1819 `old_score = cur_score;` BEFORE
  `remove_path(r)` at 1846), so after `add_path(r)` the running `cur_score` vs `old_score`
  comparison is identical to LNS `consider()`. `build()` already restores on non-accept via
  `add_path(r)` (line 1848-1850), so turning a worsening accept into "try next op / fall
  through" is clean. On full fall-through the existing flow lands on WWW (op 0) — exactly the
  "park on WAIT" behavior that produced the gold-separator collapse.

FLAG NAME: `LORR_EPIBTX_SCORE_GATE` → `config.planner.epibtx.score_gate` (bool, default
`false`), set in `solution/src/utils/config.cpp` (same place as the existing epibtx knobs).
This is the exact flag the THROUGHPUT_VERDICT.md A/B used.

REVERSIBILITY: default-false → the `if` branch is never entered → `build_impl` is byte-identical
to current flagship (no path change, no extra `cur_score` reads on the hot path beyond the
already-present `old_score`/`cur_score` members). Turning it on is the ONLY behavior change and
is confined to one `if` at the free-leaf accept. NOT map-gated (we want it bad on tunnels too,
which is where it most clearly separates).

NOTE on the thrashing red-herring (THROUGHPUT_VERDICT.md:59-93): the same doc first blamed a
per-tick-timeout thrash, then RETRACTED it — the final verdict is that on small maps
`solve_ms≈0` yet throughput collapses, so the gate is an OBJECTIVE/algorithmic killer
(forbids congestion-resolving backward moves), NOT a timeout. The restoration above is the
objective gate; that is precisely the config the battery must rank low.

---

## 4. CORRELATION TOOLING PLAN

Reuse the EXISTING pure-python Spearman in `scripts/metric_relevance.py` (it already has
`spearman()` and `_to_float()` and NO scipy/pandas dependency — same constraint as the rest of
the repo's analysis scripts). Add a Pearson helper alongside it.

New script: `scripts/epibtx_metric_correlation.py` (sibling of `metric_relevance.py`):
- INPUT 1: the per-snapshot CSVs written by `epibtx_snapshot_bench.py` with `--metrics` on
  (logs/epibtx_replay_*/replay_<group>_<scenario>_<label>.csv) — one row per tick with the §1
  columns. The metric VALUE for a (config, scenario) is the MEAN over that scenario's ticks
  (matching how `summarize()` averages, line 263-281).
- INPUT 2: a throughput table = `numTaskFinished` per (config, scenario) from the real-sim
  `run_remote.sh` runs (§5). Simple CSV: `config,scenario,throughput`. (The user pastes/points
  the analysis at the real-sim summary; throughput runs are expensive and separate.)
- OUTPUT: for EACH metric column, print Spearman AND Pearson vs throughput, computed
  - POOLED across all (config,scenario) pairs, AND
  - PER-SCENARIO (rank configs within each scenario, then average the per-scenario Spearman —
    this is the decision-relevant number: "does the metric rank configs correctly on a fixed
    map"). Pooling across scenarios with wildly different agent counts is dominated by scale,
    so per-scenario is the headline; print both.
- Sort metrics by mean per-scenario Spearman descending; flag the winner. Mirror
  `metric_relevance.py`'s table style.
- Also print the ANTI-GAMING check explicitly: for each metric, the rank of the gate-ON config
  vs base — a PASS requires gate-ON ranked BELOW base (and below the weakened config) on the
  tunnel/dense scenarios.

No new dependencies (stdlib `csv`, `math`, `statistics`).

---

## 5. RECOMMENDED CONFIG SET (throughput SPREAD; reproducible by run_remote.sh AND the stand)

Need a spread of throughputs so correlation has signal, and the gate-bad config to test
anti-gaming. ALL set `LORR_PLANNER=EPIBTX` (so the stand's EPIBTX metric path covers them) and
are reproducible BOTH in real-sim (`run_remote.sh`) and on the stand (`epibtx_snapshot_bench.py
--env ...` / the stand sets the same `LORR_*`). 6 configs:

1. **base EPIBTX** (flagship layers ON in real-sim): no extra flags. Reference high-throughput.
   - real-sim: default flagship (DHM/stuck/op_inherit/solve_passes=4 per CONFIG_DEFAULT).
   - stand: HM-only (forced), base EPIBTX — this is the snapshot-dump config.
2. **EPIBTX_LNS** (real-sim) — known +17% over base on fulfill-B (THROUGHPUT_VERDICT.md:47).
   Highest throughput anchor. On the stand, replay these SAME snapshots with `--planner
   EPIBTX_LNS` (the metric battery is computed for EPIBTX branch; for LNS landing, extend §2.1
   to the LNS branch — its getters are identical). For the FIRST pass, the throughput spread
   from configs 1,3,4,5,6 (all EPIBTX-family flag variants) is sufficient.
3. **weakened: solve_passes=1** — `LORR_EPIBTX_SOLVE_PASSES=1`. One greedy pass, no multi-pass
   refinement → measurably lower throughput than base. Clean mid-spread point.
4. **weakened: depth=2** — `LORR_EPIBTX_DEPTH=2` (config.hpp:1285 default 3). Shorter horizon →
   lower throughput; also stresses the depth-dependent columns. (Confirm the flag name in
   config.cpp before running.)
5. **weakened: dijkstra/stuck off in real-sim** — `LORR_EPIBTX_DIJKSTRA_LAMBDA=0
   LORR_EPIBTX_STUCK_LAMBDA=0` (strip the congestion layers the flagship uses) → lower
   throughput on dense/warehouse; makes real-sim config closer to the stand's HM-only pipeline
   (reduces validation mismatch for this point).
6. **the gate (BAD) config** — `LORR_EPIBTX_SCORE_GATE=1` (§3). The gold separator: one-step
   score LOVES it, throughput COLLAPSES (tunnels −95..−99%, fulfill-A→2400). A correct metric
   MUST rank this BELOW base and below #3/#4/#5.

Threading per CLAUDE.md map-size rule:
- small maps (simple/tunel/dense): `--parallel 16 --threads 1`.
- large maps (fulfill): `--parallel 1 --threads 16`.
- 10000 ticks always (MEMORY feedback_always_10k_ticks); real pDelay (NO `--delay disable`).
- Run real-sim per config to get `numTaskFinished` per scenario; run the stand ONCE per config
  (with `--metrics`) to get all metric columns. Correlate offline (§4).

Scenario coverage: include at least tunnels (where the gate collapses hardest), one open-random
(rand-A, where the gate is neutral/+), and dense (maze/room) so the per-scenario Spearman and
the anti-gaming check both have the discriminating maps.

---

## 6. DE-DUPLICATION & WHY THESE (not the others)

- The three lenses proposed overlapping motion/arrival/wait families. Kept ONE representative
  of each idea, preferring the parameter-free / scale-free / structurally-anti-gameable form:
  - motion_ratio: kept antigame's `motion_ratio_free` (FREE-only, the truest planner-choice
    signal and the literal iter1 tracker) as A1, PLUS the plan-side ratio over all horizon
    steps (`forward_commit_ratio`) as #1. Dropped antigame M1b `motion_ratio_phys` and
    goalprox M4 `near_goal_motion_rate` (near-boost knob adds tuning without clear gain over
    the two ratios already kept) — fold their intent into the two ratios.
  - progress: kept multistep M1 `path_progress_forward` (clamped, gate-safe magnitude) and
    goalprox M2 `proximity_weighted_progress` (near-goal weighting). DROPPED multistep M2c
    `path_progress_discounted` (γ-sensitive; at γ→1 it telescopes to the endpoint = old score —
    a trap) and M3 `detour_penalized_progress` (λ tuning, at λ=0 it is just floored old-score)
    and goalprox M3 `proximity_potential_drop` (convex-φ near-goal emphasis is already captured
    by `proximity_weighted_progress`'s hyperbolic weight).
  - arrivals: kept both the count (#3) and the timing-credit (#6) — cheap, the most
    throughput-shaped and the most structurally un-gameable signals. DROPPED goalprox M1's
    early-bonus/power knobs (start parameter-free).
  - wait/idle: kept antigame M3 `unproductive_wait_share` (the planned_wait_share analog with
    the had-move guard) and M5 `spin_share`. DROPPED goalprox M5 `completion_efficiency` and
    antigame's `combo` — composites with blend/penalty knobs are best FIT offline from the
    pure component columns, not hard-coded (and a bad composite hides which component carries
    the signal). The correlation tool can fit a composite later from the printed columns.
  - DROPPED antigame M4 `feasible_motion_share` (occupancy/next-cell model): adds an
    `unordered_set` and a degeneracy (share→1.0 on empty Moving under the gate, must use
    per_active) for a defense against a FUTURE gaming vector not present in the current battery;
    revisit if a "draw FORWARD into a wall" config appears.
- ALWAYS kept: A0 `old_score` (the proxy to beat) and A1 `motion_ratio_free` (the proven
  tracker) — both mandatory anchors per the task.

## 7. RISKS

- **Validation mismatch (the dominant risk):** snapshots were dumped by base EPIBTX HM-only,
  but real throughput uses the flagship (DHM/stuck/op_inherit/LNS). The metric measures "how
  well config plans on representative fixed states". Structural ratios/counts (motion_ratio_free,
  forward_commit_ratio, arrivals, wait/spin shares) should transfer better than absolute
  magnitudes; the magnitude columns (path_progress_forward, proximity_weighted_progress) are
  more exposed. Mitigation: print the `_mean` companions and rely on PER-SCENARIO Spearman
  (rank within a fixed map) not pooled.
- **`get_smart_dist_dp` for non-chosen ops is 0** — only index `desires[r]` and op 0; never
  scan all ops. `proximity_weighted_progress` uses dp[r][0]−dp[r][desires[r]] (both valid).
- **`kInvalidDist` (disconnected, Boston-like):** every `hm.get` is guarded → 0 contribution,
  no crash. `reachable()` already filters `h==kInvalidDist` and `h==0`.
- **Gate restoration:** the `continue`-on-reject is the same control flow that iter1 flagged
  as possibly thrash-prone at large budgets — irrelevant for the metric goal (we WANT it to
  produce a low-throughput, gameable-high-score config). It must stay default-off and
  byte-identical when off; verify with one `EPIBTX, gate=0` stand run that `replay_score` is
  bit-identical to a pre-change run before trusting any A/B.
- **Off-by-one in early-hit vs poses_path:** confirmed identical — early-hit tests
  `get_pos(path[d]).get_pos()==target` over d∈[0,depth), and poses_path[d] IS that cell; the
  arrival columns use the same predicate.
- **Sparse arrivals on depth-3 horizon:** `goal_arrival_count` may be noisy (few imminent
  arrivals per tick); kept BECAUSE it is the only structurally un-gameable signal and is cheap;
  treat its correlation as confirmation, not the sole selector.
