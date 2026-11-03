# GPU (A10G) Acceleration Analysis

Synthesis of a multi-agent analysis (6 lenses) of where a GPU could help
LORR26_Straple, by how much, and whether it offloads the CPU. Ingested from the
pruned root note `GPU_ACCELERATION_ANALYSIS.md` (dated 2026-06-16). Claims are
code-anchored; code is the source of truth.

## TL;DR

GPU is a weak lever for the **submission score** and a meaningful lever for
**dev-iteration speed**. The dominant CPU sink (per-tick PIBT/LNS search) is the
most GPU-hostile part of the system; the best GPU fit (preprocess heuristic
matrix) does not gate the score because it runs in a separate 30-minute budget.

## Claims

### GPU is available in eval and buildable

- Status: current (as of source date; doc-backed, recheck eval docs before relying)
- As of: 2026-06-16
- Evidence: `Evaluation_Environment.md:42-77` (A10G + 128 GB + 32 vCPU; Docker
  base `pytorch/pytorch:2.4.1-cuda11.8-cudnn9-devel` with nvcc 11.8 +
  cuBLAS/cuRAND/cuSOLVER), `Prepare_Your_Submission.md:346-351` (`CMakeLists.txt`
  and `compile.sh` are modifiable and not overwritten by eval).
- Next check: confirm `--gpus` passthrough to the scoring container — the repo
  has no `nvidia-smi` log from a scored run, so GPU presence at scoring time is
  not contractually guaranteed.

### The main CPU sink is the most GPU-hostile part (per-tick PIBT/LNS search)

- Status: current
- As of: 2026-06-16
- Evidence: recursion in `epibtx.cpp:1582-1936`; sequential agent dependency via
  `used_pos`/`used_edge` (`epibtx.cpp:1255-1356`); 4-action branching; default
  `λ` congestion/tflow = 0 so the objective is "one HM gather + a few FLOP" (too
  little arithmetic to offload). Search is given ~80% of step budget
  (`executor_dispatch.cpp:1382`) and runs destroy/repair to deadline
  (`epibtx_lns.cpp:198-312`). Planner parallelism is a best-of-N portfolio of
  independent searches via `std::thread` (`pepibtx_lns.cpp:28-121`,
  `tools.hpp:12-21`), not intra-search — on big maps 16 cores are already busy.
  Literature 45× is vs a single CPU core on a large batch search; against an
  already-16-threaded portfolio it is break-even-to-loss.
- Next check: profile a fulfill/iron step to confirm the portfolio saturates all
  16 cores (repo only has per-component splits for small maps; fulfill/iron rows
  are CRASH-only).

### Preprocess (heuristic-matrix build) is the best GPU fit but does not move score

- Status: current
- As of: 2026-06-16
- Evidence: preprocess and simulation are **separate budgets** — preprocess hard
  cap is 30 min (`-p 1800000` ms, `src/driver.cpp:53`) while it actually takes
  0.5–15 s. Per-call planning budget is `-t 900` ms (soft,
  `src/driver.cpp:43-65`); in `PlannerMode::STEP` (the default, `config.hpp:1306`)
  the heavy EPIBTX solve runs in an async worker with deadline
  `action_cost*100 - 20` ms (≈280 ms at `action_cost=3`), replanning every
  `action_cost` ticks, not every tick (`executor_dispatch.cpp:2153,2298`). The
  graph is direction-aware, out-degree ≤3 (`graph.hpp:25-87`) → ideal CSR for a
  GPU frontier; `build_row` is single-source backward BFS/Dial
  (`heuristic_matrix.cpp:1296`), Precomputed = F independent `build_row` already
  work-stealing across threads (`heuristic_matrix.cpp:193-218`). Measured timings
  (`solution/readme/guidance/heuristic_matrix_benchmark.md`): fulfill 4.7 ms/row,
  orz 14.5 ms/row, iron 145.7 ms/row; full preprocess bos ~0.17 s / fulfill
  ~0.59 s / orz ~1.3 s / iron BlockPDB ~5–15 s on 30 cores. All fit the 30-min
  budget with huge slack → GPU saves wall-clock, not score.
- Note: full Precomputed on iron = 37 TB — fits nowhere (why iron uses
  BlockPDB/ClusterPDB); GPU does not lift this memory wall.

### Per-component GPU-fit verdict

- Status: current (analysis), recommendations below are hypothesis
- As of: 2026-06-16
- Evidence: see code anchors in the claims above and the source-anchor list.

| Component | GPU fit | Speedup vs 16-thread CPU | Score gain | CPU offload |
|---|---|---|---|---|
| Per-tick PIBT/LNS search (main sink) | bad | ≤1× / worse | none | — (it *is* the load) |
| Preprocess heuristic matrix (multi-src BFS) | excellent | 5–20× | none (30-min budget) | yes, at startup |
| DHM / congestion recompute (amortized, default-off) | good | 5–15× | possible (via quality) | yes |
| Scheduler cost-matrix + Hungarian | weak | ~1× | none | a little |
| Movement heatmap (stencil decay) | medium | high per-pass but cheap | none | marginal |
| NN heuristic (new R&D, tensor cores) | excellent | n/a | possible, R&D | yes |

## CUDA integration feasibility

- Status: current (build analysis), MED-HIGH confidence
- As of: 2026-06-16
- Evidence: `CMakeLists.txt:4` (global `CMAKE_CXX_STANDARD 20`, but
  `CXX_STANDARD_REQUIRED` not set and no global `-std`/`-march`).
- Plan: `enable_language(CUDA)` / `find_package(CUDAToolkit)`,
  `CUDA_ARCHITECTURES 86` (A10G = GA102, sm_86); one `.cu` →
  `add_library(... STATIC)` linked only into `lifelong` + `CUDA::cudart_static`.
- Gotcha: nvcc 11.8 does not support C++20 for device code → isolate the `.cu` on
  `CUDA_STANDARD 17` behind a C-style (`extern "C"`) interface.
- Runtime fallback is mandatory: gate on `LORR_ENABLE_CUDA` (`parse_bool_env`,
  `config.cpp:177`) **and** `cudaGetDeviceCount > 0` → otherwise CPU path, no
  crash. `apt.txt`/`pip.txt` need no changes (everything is in the base image).
- Precedent: LRR-2024 winner Team_SYSU-LCIS was CUDA-based
  (`solution/readme/problem/competitors.md:524-535`); the eval pytorch-cuda image
  hints at NN-guided approaches.

## Recommendation

- Status: hypothesis (needs A/B outside noise before any adoption)
- As of: 2026-06-16
- For submission score: GPU is not a priority — the bottleneck (per-tick search)
  is the worst GPU case; the best GPU case (preprocess) does not limit score.
- If spending GPU on score anyway, the only justified move is to offload the
  amortized congestion/DHM recompute (default-off, `dynamic_heuristic_matrix.cpp`,
  `async_step_planner.cpp:414-425`) + scheduler cost-matrix gather **on large
  maps**, to return ~16 transient cores to the planner portfolio. Effect is
  modest; A/B mandatory (fulfill/iron 1-run variance 1–3%).
- For dev-iteration speed: GPU preprocess (HM build) genuinely speeds bench
  turnaround 5–20× on large maps — useful regardless of score.
- Blue-sky: NN-guided heuristic (A10G tensor cores) is a separate research
  project, not a port; literature is mixed (learned ≈ rule-based on some benches).

## Source anchors

Key code: `src/driver.cpp:43-65`, `config.hpp:1283,1306,1560-1690`,
`executor_dispatch.cpp:1382,2153,2298`, `epibtx.cpp:1255-1356,1582-1936`,
`epibtx_lns.cpp:198-312`, `pepibtx_lns.cpp:28-121`,
`heuristic_matrix.cpp:193-218,1296`, `dynamic_heuristic_matrix.cpp:49-162`,
`topk_hungarian_greedy_scheduler.cpp:420-486,690-809`,
`scheduler_dispatch.cpp:407-514`, `graph.hpp:25-87`,
`Evaluation_Environment.md:42-77`, `Prepare_Your_Submission.md:346-351`. The
per-agent reports live in the originating session transcript (not archived).

## Related

- [planner/heuristic_matrix.md](planner/heuristic_matrix.md) — HM backends and memory.
- [maps/iron.md](maps/iron.md) — iron (BlockPDB), the 37 TB memory wall.
- [current_state.md](current_state.md) — current default `EPIBTX + STEP`.
