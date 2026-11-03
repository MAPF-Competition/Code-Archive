# FWRB26 C0b — Frank-Wolfe cost decomposition receipt

Status: measurement receipt. Behavior-neutral instrumentation; no ship claim.
Campaign: FWRB26 node C0b (the FW cost-decomposition half of C0).

## Provenance

- Instrumentation: `fw_cost.h` + `search.h`/`search.cpp`/`flow.cpp` wiring, built
  from a clean HEAD (`d7303a7`) worktree. The shared-branch commit of the
  flow/search wiring is deferred because a concurrent session held those files;
  the full wiring is preserved as `c0b_wiring.patch` and the new files as
  `c0b_fw_cost.h.txt` / `c0b_fw_cost_test.cpp.txt`.
- Run: isolated box dir `~/LORR26_c0b` (24 vCPU), 500 ticks, `LORR_FW_LOG=on`.
  Kept out of `~/LORR26_ekusiadadus` so the concurrent session's runs were
  untouched. Box load ~3.3/24 during the run (light co-tenancy).
- Raw logs frozen: `c0b_orz.log`, `c0b_bos.log`, `c0b_fulfill.log`.

## What was instrumented

astar() accumulates its node-expansion count into a per-thread accumulator on
every main-path exit (via an RAII flush guard). frank_wolfe() snapshots the
accumulator delta and its own wall time across the FW loop (guide runs before FW
in the same window, so the delta is FW-only). The `[FWLOG]` line now carries
`expansions=`, `exp_per_attempt=`, `us_per_exp=`, `us_per_attempt=`,
`fw_wall_us=`. Gated on `fw_log_enabled()`, so the ship path is byte-identical.

## Result (steady-state, tick >= 200, 29 windows)

| map | exp / search | us / expansion | us / search | attempts / window |
|---|---:|---:|---:|---:|
| orz_1800 | **22,380** | 0.320 | **7,158** | ~110 |
| bos_600 | 5,452 | 0.388 | 2,117 | ~398 |
| fulfill_2500 | 4,656 | 0.357 | 1,660 | ~348 |
| room_150 (ref) | ~11 | ~0.39 | ~4 | ~100 |

## The decomposition's answer

FW cost per search = (expansions per search) x (microseconds per expansion).
The two factors separate cleanly and point at one of them:

- **us / expansion is constant** at 0.32-0.39 across every map, room included.
  The A* inner loop is not the problem; each node expansion costs the same
  everywhere, and this figure is stable even under the light co-tenancy load
  (so the co-tenancy caveat does not affect the conclusion).
- **expansions / search varies ~2000x** (room 11 -> orz 22,380). A single orz
  FW A* search explores ~22,000 nodes and takes ~7.2 ms. With active_n = 1200,
  even ~100 such searches (110 attempts/window observed) consume the whole FW
  window. This is exactly why C0a saw orz FW reach only ~100 of 1200 agents.

orz is ~4x worse per search than bos/fulfill (22,380 vs ~5,000), which is why
orz is the most FW-starved of the three.

## Decision it settles (the real orz FW lever)

The FW bottleneck is **expansions-per-search, not per-expansion cost**. Therefore:

1. The orz FW lever is to **reduce A* expansions per search** — a stronger /
   admissible heuristic, an exact distance oracle that survives the flow-cost
   augmentation, or a bounded search — NOT inner-loop micro-optimization.
2. **C2 (mandatory + K-optional residual) does not fix the root cause.** Even a
   single orz FW search is ~7.2 ms; subsetting the agent count cannot make
   many searches fit while each one is this expensive. C2 may still help
   throughput at the margin, but the dominant cost is per-search.
3. Specific next probe: `search.cpp` already fetches an exact per-goal
   `DistOracle` table intended to cut expansions ("Manhattan here expanded
   31-85% of walkable cells"), yet orz FW searches still expand ~22,000 nodes.
   The question for C0c/search work is why that oracle does not bound the
   flow-cost-augmented FW A* on orz's corridors.

## Caveats

- 500 ticks, isolated box dir, light co-tenancy (load ~3.3). Expansion counts
  are deterministic given code+input and load-independent; us_per_exp is stable
  across maps and loads, so both halves of the decomposition are trustworthy.
- The oriented-guide early return in astar is not counted; on these FW-bound
  maps oriented guidance is off, so the main-path count is complete.
- fulfill's early windows (tick 200-210) showed zero FW work (scheduler still
  ramping at 500 ticks); the steady-state figure aggregates its later windows.
