# Robot Runner Project (v3.1.0 - Main Round)

## Eval workflow — use the `rr` runner (../rr; see ../rr/README.md)
- `../bin/rr run <map>` builds-if-changed, launches on the farm, waits, saves our viz
  PNGs + verbose stats locally. `rr vbest` refreshes scoring; `rr serve` = dashboard.
- Maps are calibrated proxies scored against OUR OWN best per config (not the noisy
  leaderboard); eval is secondary reference. See **CALIBRATION.md** for the per-map
  table, the pessimistic-tuning rationale, and the deterministic scoring model.

## Per-map config — `config/maps/*.json` (source of truth for levers)
Every per-map lever lives in an explicit config file, NOT baked in C++. At startup the
binary reads `env->map_name`, loads `config/maps/<map>.json` over `config/maps/default.json`
(via `my_planner/lever_config`), and applies the resolved values. Precedence:
`LORR_* env` > per-map file > `default.json`. Values may be conditional
(`{"frac":0.30,"min":1200}`, `{"value":6,"when_agents_gte":7500,"else":1}`,
`{"frac_trav":0.104}`) and per-track (`"track_overrides":{"sched":{…}}`). Overlay files
list only a map's deltas; open one to see exactly what runs on that map. To change a
map's behavior, **edit its JSON file, not initialize()**. `../bin/rr config-check`
asserts every `lever_config::get_*` key exists in `default.json` and overlays use only
known keys. `MECHANISMS.md` is the human inventory; the JSON is authoritative. (Pending:
the always-default geo/tfog knobs still read compiled defaults == default.json.)

## Critical Constraints
- **ALL simulations on the farm (polimi-gpu), NEVER local** (laptop burns).
  Local is for compiling only. ~6 concurrent sims max on the farm — these
  benchmarks are TIMING-SENSITIVE (wall-clock planner budgets).
- **Every farm test uses the FROZEN eval configs** (from private
  evaluation_data; see "Eval instance configs" below). Tuning at other
  configs does not transfer (proven repeatedly: E13b/E25/E38).
- **NEVER pre-compute BFS tables for all cells** — OOM. (APSP over the
  block-component graph is fine: my_planner/block_oracle.)

## Session toolkit (utils/) — use these, don't retype the protocols
- `utils/farm_build.sh lifelong_vXX [files...]` — sync changed files to
  polimi, g++-7 static build, ship binary to polimi-gpu (handles the
  HUGE→HUGE_MAP sed).
- `utils/farm_run.sh <name> <binary> <problem.json> <ticks> [ENV=V...]` —
  launch a named sim on polimi-gpu; appends `done <name> ...` to
  `lorr_bench/staging/evx_progress.txt` (watch that file from monitors).
  FAST=10 mode: ~10x faster, GeoPIBT maps only, detects only >=20% effects
  (E47/E47b); INVALID on sealed-planner maps (orz -83%). NOTE: calling
  farm_run.sh multiple times from one shell has bitten twice (silent stop
  after first call) — launch batches via a single inline ssh instead.
- `utils/lorr_api.py subs|eval|board|refresh` — private submissions,
  per-instance eval data, leaderboard, JWT refresh (token expires daily;
  header is x-access-token).
- `utils/analyze_run.py output.json` — bottleneck decomposition: agent-tick
  budget (move/rotate/forced_delay/idle_unassigned/blocked_wait), task
  pipeline (pickup/service/deadhead + trends), per-decile cliff detection.
  NOTE start-kit output bugs it compensates for: initial assignments stamped
  with garbage timestamps; actualPaths chunk headers all repeat chunk-0
  state (Simulator.cpp indexes [0] — dead-reckon continuously).

## Eval instance configs (FROZEN; from evaluation_data)
iron 10000a/60000t · orz 4000a/40000t · fulfill-A 10000a/30000t ·
fulfill-B 5000a/20000t · fulfill-C 10000a/25000t · rand-A 1500a/25000t ·
bos 2000a/10000t · room-A 200a/3000t · room-B 200a/10000t ·
maze-A 50a/5000t · maze-B 50a/4000t.
Real-config problem files exist: iron-real_10000.json, orz-real_4000.json,
rand-real_1500.json (+90k/40k task files). Eval noise: ±13% per single
instance; run-level jitter shifts all instances together.
- **HOW the config works + what's randomized (frozen vs runtime) + per-map research
  methodology: see `EVAL_CONFIG_RESEARCH.md`.** It documents the `problem.json`/`.tasks`/
  `.agents` format, the parameter axes + official ranges (teamSize, agentCounter, #errands,
  numTasksReveal, delayConfig, sim length, comm time), and a step-by-step recipe to
  deep-research a map's config. Worked example (room): `room_config_research.md`.

## Build & Test
- Local compile check: `./compile.sh` (never run sims locally)
- Farm: utils/farm_build.sh + utils/farm_run.sh (above)

## v3.0.0 Key Changes (Main Round)
- **Executor component**: two-rate loop — planning (slow) + execution ticks (fast)
- **Random delays**: Bernoulli events per tick (1-2% chance), force STOP for 1-20 ticks
- **Geometric collision**: overlap-based safety bubbles, not vertex/edge
- **Multi-tick actions**: FW/CR/CCR take `max_counter` ticks (default 10)
- **Three tracks**: Scheduling ($2,500), Execution ($2,500), Combined ($5,000)

## Architecture
- **Scheduler**: `my_planner/my_scheduler.cpp`
  - ≤400 agents: Hungarian algorithm (optimal)
  - >400 agents: Spatial-bucket sorted greedy
- **Planner**: per-bucket dispatch in `src/MAPFPlanner.cpp`:
  - iron-class (area>=2M): **GeoPIBT** (`my_planner/geo_pibt.cpp`) — our own
    oracle-guided PIBT (push chains, persistent priorities, congestion tiles,
    priority-seed ensemble, rotation pricing, cliff-guard recovery).
  - elsewhere: sealed TFOG-PIBT (`default_planner/` — ALL protected, see below)
    + bounded-A* supplements for wait-locked agents (HUGE only).
  - `my_planner/block_oracle.cpp`: preprocess APSP over block-component graph
    (B=8 on >=2M maps, B=4 below) — O(1) distances for scheduler+supplements.
- **Executor**: `src/Executor.cpp` — GeoExec: tick-level geometric pipelining executor
  (convoy following at 1-tick headway; delay-safe GO rule mirrors ActionModel verbatim;
  predicted states by construction). See memory project_geoexec_breakthrough.md.
- **Entry**: `src/Entry.cpp` — orchestrates scheduler -> goal update -> planner
- **Time allocation**: `src/TaskScheduler.cpp` — adaptive by agent count

## Modifiable / Unmodifiable (PROVEN by v4 eval failure 2026-06-11)
- **Unmodifiable in EVERY track**: ALL of `default_planner/*` INCLUDING `const.h`
  (the eval OVERWRITES these with the official start-kit — our const.h edit was
  silently discarded and the build failed; Evaluation_Environment.md:23 lists it),
  protected `inc/*.h` (ActionModel, SharedEnv, Tasks, Counter, Delay, Plan, …
  but NOT Executor.h / MAPFPlanner.h / TaskScheduler.h / Entry.h), the system
  `src/*` files (ActionModel, Simulator, CompetitionSystem, TaskManager,
  DelayGenerator, driver, Grid, Logger, Evaluation, States, common)
- **Combined-track modifiable**: `src/Entry.cpp`, `src/MAPFPlanner.cpp`, `src/Executor.cpp`,
  `src/TaskScheduler.cpp`, `inc/Executor.h`, `my_planner/*`,
  `compile.sh`, `CMakeLists.txt`, `apt.txt`, `pip.txt`
- **NEVER assign to `DefaultPlanner::` constants** — they are `const` at eval.
  To change planner internals, copy the code into `my_planner/` (like GeoPIBT).
- Before queueing a branch: `git diff v3.1.0 <branch> -- default_planner/ inc/ src/`
  filtered by the protected list must be EMPTY (modulo modifiable files).
- "Implement the planner" for Combined means: rewrite `src/MAPFPlanner.cpp::plan()` —
  the inner `DefaultPlanner::plan()` call is just the default wrapper choice.
  We can call it multiple times, run it with different goal orderings, swap in our
  own algorithm, etc.

## Underused Levers
1. ~~MAPFPlanner ensemble~~ — done (GeoPIBT seed ensemble; DENSE_SMALL 2-call).
2. ~~`default_planner/const.h` parameters~~ — **PROTECTED, cannot be changed at eval**
   (proven 2026-06-11: v4 submission failed to compile). For reference only:
   - `PIBT_RUNTIME_PER_100_AGENTS` (default 1) — PIBT-vs-FlowAssignment time split
   - `MIN_PIBT_TIME` (default 100ms) — minimum PIBT budget
   - `TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE` (default 10ms)
   - `PLANNER_TIMELIMIT_TOLERANCE` (default 10ms)
   - `SCHEDULER_TIMELIMIT_TOLERANCE` (default 10ms)
   Per-map tuning is on the table. Never reduce tolerances below 10ms (eval jitter).
3. **🚨 Eval server has NVIDIA A10G GPU + PyTorch 2.4.1 + CUDA 11.8 + cuDNN**.
   We've completely ignored this. Top teams (SmartPath 10.06) likely use it.
4. **Python interface available** — `--plannerPython`, `--schedulerPython`,
   `--executorPython` CLI flags. Pybind11 already wired (`python/common/*`).
5. **Multi-component time orchestration** — Entry.cpp could run scheduler and
   planner with overlapping budgets, not just sequentially.

## Submission
- Repo: `git@github.com:MAPF-COMPETITION-REPOS/LORR26_janwan2003.git`
- Team: Trzy Kwaterki
- Track: Combined
- Queue: push branch to lorr-submit-queue repo's queue.txt (cron submits when
  prior eval finishes; retries code failures up to 4x; see submit_queue/)
- This round's 7 public maps: maze-32-32-2, room-64-64-16, random-64-64-10,
  Boston_0_256, warehouse 140x500 (fulfill), orz900d, iron harvest 1800x1912

## Huge-map degradation (CORRECTED E46; biggest remaining pools)
First analysis used the wrong event format (events = [t, agent, task, seq]).
Corrected truth at real configs:
- **iron**: NO cliff — smooth 4x completion decay over 60k (rotate% 18→34,
  move% 70→42). FIXED by rotation pricing: GeoPIBT rotw=4 default (E48:
  +30.4% @60k; was 30% of all capacity as staircase walking). Anti-livelock
  knobs (ANTIOSC/PRIOCAP/CLIFF_GUARD) exist but COST 5-8% — keep off.
- **orz**: real 8x collapse at t≈4-8k to a permanent ~180/4k-tick crawl.
  Agents die mid-task (processing leg p90 28.7k t); pickup p50=0 and
  deadhead p50=147 — scheduler/matching exonerated. Knob gains (+11-12%:
  rematch, delay-freeze OFF, B=4) only slow the fall — same crawl floor.
  GeoPIBT-rescue refuted (E49). **FLEET SWEEP (E50): 1,600-2,400 agents
  beat 4,000 by +15-21% (flat plateau)** — oversaturation is the disease;
  activation-cap bake = the open v6.1 lever (cap1600/2400 A/B pending:
  parked-body blocking is the unknown).

## Key Performance Insights## Key Performance Insights
- **#1 lever now: THE CLIFFS** (above). Pre-cliff, planner quality rules:
  more FW iterations = better guide paths (sealed); rotation pricing (GeoPIBT)
- **Executor matters in v3**: delays cause cascading waits — smarter GO/STOP = more throughput
- **Scores are RELATIVE**: your_tasks / best_known
- **Local scores != eval scores** — only use for A/B comparisons
- **Failed approaches**: tight tolerances, congestion penalty (cell-level via my_scheduler
  cost), orientation penalty, BFS pre-computation, more plan steps (fewer FW rounds),
  TPG chain push (all forms), SA/2-opt on assignment, lookahead bias
- **Local-win approaches that didn't translate to eval**: SA (+6% orz local),
  congestion penalty (+16% room, +6% maze local) — eval scores stayed flat 5.0–5.4

## Pre-Round Score History (v2 evaluation, no delays)
- Sub 1: brc202d=540, paris=284, random=332, sortation=4582, warehouse=7173
- Sub 3 (best): brc202d=554, random=332, warehouse=8081. Line Honours on warehouse+sortation
- Sub 4-5: FAILED (SIGSEGV from pre-computation / PIBT_RUNTIME=0)

## v3 Score History (current round; scores are RELATIVE, board moves)
- exec-geo (06-10): 6.199 Combined 5th; **5.733 Execution #1**.
- exec-geo-v2 (06-11): 6.44 Combined 5th (best per-instance: rand-A 0.974).
- exec-geo-v4 (06-11): compile-FAILED twice on protected const.h, fixed
  80500c8; iron ~v2-level, throttle hurt fulfill-A (local proxy invalid).
- exec-geo-v5 (06-12, current board entry): **6.303 Combined 5th** — iron
  24,438 (+42% via GeoPIBT, score 0.346), zero errors. Board: SmartPath
  9.689, NMS 9.540 (raised rand-A vbest 36%!), hcp 7.471, wonder 7.064.
- exec-geo-v6 (06-12, sha 3704782, EVALUATING): rotw4 baked, parallel
  ensemble, orz rematch bake, df-OFF. Farm @real configs: iron 33,145
  (+23%), orz components +11%. Projection ~6.6.
- Biggest pools: iron 0.35, orz 0.29, fulfill-A 0.33 (leaders ~1.0 each)
  = ~2 points; cliffs are most of it.
