# Mission: benchmark & improvement campaign — tasks 22, 18, 23, 21, 24

You are running an autonomous test-and-improve campaign in the LORR26 (League of Robot
Runners) repo at `/Users/evyukhnevich/Documents/Projects/LORR26_Straple`. Work on `main`
(everything needed is merged; the scheduling-15 code compiles — smoke rc=0). Your goal is
NOT to just run the listed benchmarks once — it is to **aggressively sweep parameters,
improve the code where results point, and end each task with either a confirmed
out-of-noise win (numbers vs baseline) or a documented negative close with a root-cause
explanation**. First-shot results are a starting point, never the end. The main metric is
always `numTaskFinished` (`finished`).

## Read first (mandatory, before any run)
1. `solution/CLAUDE.md` — hard rules (build/bench protocol, baseline tracking, branches/PR).
2. Task files: `solution/readme/todo/22_strack_package_testing.md`,
   `18_orz_vein_guidance.md`, `23_bos_lane_gg.md`, `21_dynamic_agent_priority.md`,
   `24_agent_weighting_structure.md`.
3. Baselines registry: `solution/readme/baselines.md` + per-component
   `readme/{scheduler,guidance,planners}/baselines*.md`.
4. Supporting research: `solution/readme/scheduler/strack_gap_2026-07-02.md` (task 22),
   `solution/readme/guidance/graph_guidance_research.md` (tasks 18/23).

## Absolute rules (violating any of these invalidates the campaign)
- **No local builds or runs, ever.** Everything — compile check, smoke, bench — goes
  through `./scripts/run_remote.sh` (rsync → build → run → pull). Exception: pure local
  tooling like `scripts/lane_gg.py` (Python dump/PNG generator) runs locally — it does
  not touch the C++ build.
- **One build dir on the server → strictly serial run_remote invocations.** Never two at once.
- 10000 ticks always (don't pass `--steps` except explicitly-allowed short smokes), real
  pDelay (never `--delay disable`).
- Threading by map size: small maps (`dense` group / rand / room / maze / simple / tunnel)
  → `--parallel 64 --threads 1`; fulfill / iron → `--parallel 4 --threads 16`;
  orz → `--parallel 1 --threads 16` SERIAL (RAM peak ~78 GB); bos → `--parallel 4
  --threads 16`. Never mix small and big maps in one command. When `parallel×threads` is
  small, add `--build-jobs 64`.
- Max 2 runs per verdict: report mean + spread, say explicitly whether the delta is
  outside noise (rand ~0.5–2.5%, fulfill/iron 1–3%, dense floor ~1.5%).
- After EVERY experiment: add a full-config row to the component baselines file
  (`readme/scheduler|guidance|planners/baselines*.md`) + a dated write-up in that
  component's `results.md` + raw CSV/log archive in `bench_results/<run>/`. Config truth
  = `out.json["config"]` / CSV `config.*` columns, not memory.
- All code changes: default-off runtime flags (`config.hpp` + env, no new `-DLORR_*`),
  reversible; map-type gating via the `*_RANDOM_ONLY`-style pattern; the submission stays
  ONE flagship config — no per-map planner/scheduler hybrids.
- Branch/PR discipline: one research = one branch = one PR. Use
  `scheduling-16/strack-package-verify` (task 22; the scheduling-15 code itself is already
  merged to main), `guidance-1/lane-gg-orz` (18), `guidance-2/lane-gg-bos` (23),
  `planning-30/dynamic-agent-priority` (21), `planning-31/agent-weight-model` (24).
  PR titles tagged `[Submit]` / `[negative]` /
  `[in process]`; `gh pr create` is broken — use
  `gh api repos/.../pulls -f head=... -f base=main -F body=@file`.
- If ssh to the server times out → the server is down: retry 1–2 times over ~60 s, then
  stop and report. Do not hunt for another host.
- Do not stop between tasks; a negative result is a valid deliverable (PR with a
  «Выводы» section), silent rollbacks are forbidden. Work through all four tasks.

## Task 22 — verify & tune the S-track scheduler package (5 levers, throughput untested)
Code is in main (`LORR_SCHEDULER_STRACK_PROFILE`, `SCHED_CONG_WEIGHT/_ZONE`,
`GREEDY_ZONE_WEIGHT/_SIZE/_STEP_CAP`, `LORR_SCHEDULER_ACTIVE_FRACTION`,
`TASK_METRIC_MIN_DIRS`); compile-smoke passed, throughput never measured. Follow the task
file's step 0→8 protocol exactly: no-op parity vs main → anchor #14 (fulfill-A 8370 /
orz 2825) → 2×2 mode×reassign profile validation → whole profile on/off across all 11
maps → congestion probe → within-solve zone sweep → throttle (check the parked `-1`
agent behavior FIRST with a cheap 100-step run) → min-dirs → combo of winners. S-track
frame for every run: `--planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors
DEFAULT --guidances DISABLE`, env axes via repeated `--env-sweep KEY=v1,v2`. Watch the
risk list in the task file (heap-reprice ASSERT, BG starvation on small maps, solve_ms
blowup from zone stamping on orz).
**Go beyond the file:** if a lever shows signal, sweep around its winning value (finer
grid, per-map), fix bugs you find in the lever code, re-run. Target: a combo S-track
candidate config that beats the step-1 anchor outside noise.

## Task 18 — lane-GG on orz (biggest single lever available)
Guidance moves orz more than anything (+20%: disable 5239 → program 6307 on
EPIBTX+SYNC_STEP). The generator `scripts/lane_gg.py` (wall-on-the-right lanes) is done,
all axes implemented; the orz dump is NOT in the repo — regenerate it first. A/B via
`LORR_LOAD_GG=<dump>` needs no C++ port and no rebuild between variants.
Config: EPIBTX depth 3, 10k ticks, orz serial `--parallel 1 --threads 16`. Beat BOTH
baselines: STEP file 6164 and SYNC_STEP program 6307 (test both modes; also check on the
LNS flagship). Sweep hard: `--w-along/cross/against/neutral/rotate/wait`,
`--align-threshold`, `--open-mode neutral|voronoi|snake|vortex` (+`--vortex-count`),
`--median-neutral`, `--chirality right|left|random --seed N --flip-prob p` (batch of
5–10 seeds), `--narrow-dir`. orz cells are ~15 min each at 10k — plan sweeps in
coarse-to-fine rounds, log every cell to the guidance baselines file. Improve
`lane_gg.py` itself when the PNGs/results reveal structural problems (e.g. broken lane
continuity at junctions, dead-end guidance cells). If a dump wins outside noise → port
the construction to C++ `GraphGuidance::set_game()` (weights/seed as parameters, like
`WarehouseZoneWeights`) and re-verify the port reproduces the dump numbers.

## Task 23 — lane-GG sweep on bos (Boston_0_256, 2000 agents)
Same tool, `--map example_problems/city.domain/maps/Boston_0_256.map`; dumps are tagged
per-variant, 24-variant galleries already in `gg_viz/Boston_0_256_lanes/`. Baselines to
beat: current CITY default (ENABLE file `guidance_graphs/Boston_0_256.txt`), PROGRAM
(`set_city`), DISABLE — measure all three first, EPIBTX(3), 10k, `--parallel 4
--threads 16`. bos context: 28 physical components (split connectivity-verify must be
on), plain EPIBTX beats LNS here. Sweep: chirality×seeds×`--flip-prob 0.3/0.5/0.7`,
`--median-neutral`, `--open-radius 3/5/8/16`, narrow modes
(`--narrow-mode twolane|oneway × --narrow-span 3/4/6 × --narrow-against 8/16/100/0
× --narrow-dir snake|random`), weight axes. Winner → C++ port into `set_city` + baselines
row + `guidance/results.md` write-up.

## Task 21 — dynamic agent priority (build on a PROVEN +12.8% win)
Static PROGRAM intersection field (×10 on tunnel crossings) already gives fulfill-A
+12.80% / fulfill-B +7.82% vs DISABLE (2-run, outside noise). Comparison bar for
everything here: (1) DISABLE and (2) **static PROGRAM — dynamics must beat the static
field, not just DISABLE**. GG ENABLE, delay real, 10k; fulfill/iron p4×t16, orz p1×t16,
dense p64×t1.
(A) Sweep the multiplier {3, 30, 100} on fulfill (10 was the first shot); port the
PROGRAM detector to iron (corridor map), orz (bottleneck entries, detect exists in
`set_game`: free<30% in R=3), maze/room; cheap check on rand (expect nothing — open map).
(B) Per-agent dynamic priority: modulate `robot_power` in `recompute_order_and_power`
(`solution/src/planner/epibtx/epibtx.cpp`) from existing signals
(`epibtx_deadlock_state().consec_wait_per_agent`, HM-dist progress over a window). Try
BOTH signs (γ<1 «yield» vs γ>1 «pull out») — watch starvation metrics for the γ<1 arm.
New env knobs, default-off.
(C) Dynamic priority ZONE: make `PriorityField` updatable — BACKGROUND recompute every K
ticks from per-cell wait-pressure (owner-thread pattern like the DHM), with decay + cap
against positive feedback. Compare honestly vs static PROGRAM.
Order: A first (cheap, pure runs), then B, then C (most code). Each sub-lever its own
flag; wins go into the baselines + `planners/results.md`.

## Task 24 — dedicated agent-weighting structure (MUST test on both EPIBTX and EPIBTX_LNS)
`robot_power` is the weight vector of everything the planner decides: build order
(`epibtx.cpp:865`, `epibtx_build.cpp:61`), greedy op value (`op_value = progress × power`,
`epibtx_build.cpp:563`) and the LNS objective itself (`cur_score += diff · power`,
`epibtx_score.cpp:701`). Today it is a static rank polynomial (`((max−rank)/max)^exp`)
plus a pile of independent default-off point hacks in `recompute_order_and_power`
(`epibtx.cpp:728+`): uniform (proven +4.86% LNS on rand), floor, stuck-flatten,
PriorityField (proven fulfill +12.8%), heat-priority, neargoal-deprio. The base rank never
looks at how the agent ACTUALLY moves.
Build a dedicated persistent structure (`AgentWeightModel`, lifecycle like
`epibtx_deadlock_state`) that observes per-agent movement quality — EMA of real HM-dist
progress over a K-tick window, WAIT streaks (`consec_wait_per_agent` exists), executed-vs-
planned move ratio — and produces the weight in ONE place:
`weight(r) = base_rank_power(r) × g(observations)`. Shape/sign/window/decay/cap of `g` as
env knobs, default-off byte-identical. Try BOTH signs («bad mover yields» γ<1 vs «pull the
stuck one out» γ>1) — the right sign is an open experiment.
**Benchmark on BOTH planners, per-planner verdicts:** plain `EPIBTX` (power → build order
+ consider) AND `EPIBTX_LNS` (power → the objective being optimized — LNS is the component
that actually decides how agents walk, weight changes matter most there); confirm winners
on the `PEPIBTX_LNS` flagship. Maps: dense set (p64×t1) + fulfill-A/B (p4×t16), 10k,
GG ENABLE, real delay, 2 runs. Bars to beat: (1) the default exp3 stack, (2) the best
existing levers as competitors — `obj_uniform_power_random_only` on rand and PriorityField
PROGRAM on fulfill: the structure must beat or subsume them, not just DISABLE.
Known traps: starvation on the γ<1 arm (watch zero_task_pct), positive feedback (decay +
cap mandatory), and weights ≠ rewards — `obj_path_progress` reward in the objective was
already tried and is an out-of-noise LOSS on fulfill+DHM; do not re-add reward terms,
change the weights.

## Execution order & reporting
22 → 18 → 23 → 21 → 24 (server is serial anyway; while a long orz/bos sweep runs you may
prepare code/dumps for the next step locally, but never launch a second run_remote).
Keep a running campaign log in `loop_ideas/campaign_2026-07/<task>_log.md` (what ran,
numbers, verdicts, next hypothesis). Final deliverable per task: PR + baselines rows +
results.md section + explicit verdict «out-of-noise win / within noise / negative,
because X». Then a short overall summary ranking the wins found.
