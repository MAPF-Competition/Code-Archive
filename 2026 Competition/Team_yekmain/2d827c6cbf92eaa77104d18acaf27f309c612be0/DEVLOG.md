# DEVLOG - LoRR MAPF Development Log

This file serves as portable memory across Claude Code sessions.
Each session records: completed work, metrics, failed approaches, and next priority.

---

## Session 1 - 2026-04-08

### Completed
- Cloned Start-Kit v3.0.0 from MAPF-Competition/Start-Kit
- Verified WSL build environment (cmake 3.28, g++ 13.3, boost 1.83, python 3.12)
- Successfully built project (Release mode, C++ only)
- Ran first test: random_32_32_20_100.json with 100 agents - WORKING
- Created GitHub repo: yek44/LoRR-MAPF (private)
- Set up project infrastructure: CLAUDE.md, scripts, CI/CD
- Default planner uses PIBT + Traffic Flow (Frank-Wolfe) + Guide Paths

### Metrics (Baseline - Default Planner, 500 timesteps)
- random_32_32_20_100: 0.062 tasks/timestep (31 tasks), 0 timeouts, 0 errors
- warehouse_small_200: 0.564 tasks/timestep (282 tasks), 0 timeouts, 0 errors
- paris_1_256_250: 0.000 tasks/timestep (0 tasks!!), 0 timeouts, 0 errors
- brc202d_500: 0.004 tasks/timestep (2 tasks), 0 timeouts, 0 errors

### Key Findings
- **Flow phase is the bottleneck**: setup_elapsed ≈ flow_budget on all maps
  - Paris 250 agents: 976ms of 990ms spent in flow phase, almost no PIBT time
  - Heuristic table initialization causes latency spikes on large maps
- **Large map performance is catastrophic**: Paris (65K cells) and game (48K+ cells) maps
  essentially produce zero throughput with default planner
- **2023 winner (Team Pikachu)** used: PIBT + LNS + RHCR (highways)
  - Key: Parallelized LNS across CPU cores, guidance graphs, agent disabling
  - Windowed planning for computational tractability
  - Map-specific parameter tuning

### Algorithm Architecture Analysis
- **planner.cpp**: Two-phase (Flow optimization → PIBT execution), multi-step
- **pibt.cpp**: Causal PIBT with priority inheritance, O(b^k) worst-case backtracking
- **flow.cpp**: Frank-Wolfe iterative A* replanning, O(n * iterations * A* cost)
- **heuristics.cpp**: Lazy backward BFS/Dijkstra, O(map_size) per goal
- **search.cpp**: Flow-aware A* with congestion penalties
- **scheduler.cpp**: Greedy closest-task assignment
- **const.h**: PIBT_RUNTIME_PER_100_AGENTS=1ms, FLOW_TOLERANCE=10ms

### Failed Approaches
- None yet (first session)

### Next Priority (Session 2)
1. **Immediate**: Optimize heuristic computation for large maps
   - Pre-compute heuristics during initialize() (30s budget) instead of during plan()
   - Use lazy BFS with early termination
2. **Multi-threading**: Add OpenMP parallelization for heuristic precomputation
3. **PIBT priority tuning**: Study Team Pikachu's approach to priorities
4. **LNS integration**: Begin implementing Large Neighborhood Search refinement
5. **Agent disabling**: For congested scenarios, temporarily disable blocked agents

---

## Session 2 - 2026-04-08

### Completed
- Added planner candidate-mode framework (`LORR_PLANNER_MODE=A|B|C`) for controlled experiments.
- Added runtime instrumentation:
  - Flow stats (`iterations`, `replans`, `rounds`, `early_stop`)
  - Search stats (`astar_calls`, `expanded`, `generated`, `partial_paths`)
  - Optional profile logs via `LORR_PROFILE=1`.
- Added experiment harness script:
  - `scripts/compare_modes.py` (standardized 4-case benchmark + CSV-like summary).
- Implemented candidate strategies:
  - **A (stabil)**: bounded FW iterations + early-stop + guarded A* expansions.
  - **B (hybrid core)**: selective guide-path updates + limited FW subset + deterministic PIBT tie-break.
  - **C (LNS-lite)**: reduced FW subset with conservative limits.
- Selected **Candidate B** as default runtime mode.

### Metrics (makespan=500, no timeout wrapper)

Baseline:
- random: 31
- warehouse_small: 282
- paris: 0
- game: 2
- total: 315

Candidate A:
- random: 28
- warehouse_small: 278
- paris: 0
- game: 2
- total: 308

Candidate B:
- random: 33
- warehouse_small: 288
- paris: 0~1 (run-to-run variance observed)
- game: 2
- total: 323 (best)

Candidate C:
- random: 27
- warehouse_small: 288
- paris: 0
- game: 2
- total: 317

### Key Findings
- Candidate B gave the best total throughput and remained stable on error counters.
- Large-map bottleneck persists (especially Paris), but hybrid selective replanning improved global score.
- Deterministic tie-break in PIBT reduced randomness from `rand()` in successor ordering.

### Stability / Safety
- `numEntryTimeouts=0`, `numPlannerErrors=0`, `numScheduleErrors=0` across validated runs.
- `compare_modes.py` now handles per-case failures gracefully and continues reporting.

### Next Priority (Session 3)
1. Reduce run-to-run variance on Paris (investigate partial-path fallback effects).
2. Add per-map adaptive knobs for candidate B:
   - FW subset ratio
   - A* expansion budget
3. Improve Paris throughput above zero consistently without regressing random/warehouse.
4. Prepare submit branch after a stable 3-run average benchmark.

### Session 2 Continuation (stability + packaging)
- Ran 3-repeat stability checks on Candidate B after PIBT safety fix:
  - no FAIL cases observed
  - totals observed in repeats: 324, 324, 310 (avg 319.33)
- Tried an additional variance-reduction tuning pass; it regressed random/game quality, so reverted that pass.
- Final package benchmark (mode B, makespan=500) after revert:
  - random: 33
  - warehouse_small: 294
  - paris: 1
  - game: 2
  - total: 330
- Final package remained error-clean (`numEntryTimeouts=0`, `numPlannerErrors=0`, `numScheduleErrors=0`).
