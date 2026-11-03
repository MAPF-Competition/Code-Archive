---
name: lorr-local-setup
description: "Local LoRR dev env — Linux host at Desktop/robotRunnner (2026-07-13); build/harness gotchas + why the 989 random baseline is NOT a regression"
metadata: 
  node_type: memory
  type: project
  originSessionId: 8517732b-251d-41c7-bd3b-5825a7b31d38
---

## Current host: Linux (2026-07-13)

Tree at `/home/bjs/Desktop/robotRunnner` (Ubuntu 24.04, kernel 6.11), restored from a one-clone of
`LORR26_bshen95` per `agent_state/RESTART.md`. Layout: `Start-Kit/` and `bench/` side by side.
Prior host was macOS at `/Users/bshe21/Desktop/robotRunnner` (stock v3.1.0, Homebrew, cmake 3.27 + boost 1.90
+ pybind11 3.0). The two hosts' numbers are NOT interchangeable — see below.

### ⚠️ CORRECTED 13 Jul — those "16 errors" were REAL, and they were E1 killing us
This entry used to say *"the 16 errors are congestion / directed-dependency-cycle waits, not crashes"* and
*"never regression-test against random-example_400"*. **The first half was FLAT WRONG; the second was
misapplied.** Those errors were **E1 TAILGATE emitting illegal actions** — the bug that cost −81% throughput
(see [[lorr-e1-dead]]). Explaining them away delayed discovery by days. See [[lorr-overfit-lesson]] §3.

The narrow point that entry was reaching for is still true: **do not compare ABSOLUTE task counts across
hosts or codebases** (macOS stock 1388 vs Linux ours 989 tells you nothing). But a **paired A/B on one host
with one variable is valid on ANY instance** — which is exactly how E1 was caught: `random-example_400`
(400 agents, agentCounter=3), executor-isolated, **off 3362 / 0 err vs E1-on 645 / 9 err**.

**mock26 is still the primary suite**, but `random-example_400` is a valuable ADVERSARIAL instance precisely
because it is crowded and low-counter — the regime mock26's signal maps under-represent. Keep it as a guard.

### Noise re-baseline (CHECKPOINT §4/§8.2): DONE + PASSED on this Linux host (13 Jul)
TRUE-ISOLATION T0-vs-T0 (identical code path, direct binary, nothing running concurrently):
**3362 vs 3334 = ±0.83%** at 5000 steps; 684 vs 688 = ±0.6% at 1000 steps. **±2%, NOT the old ±100 craters.**
The measurement wall is GONE on this box (12 cores / 125 GB) — small executor effects (E4's predicted +2–8%)
are now measurable. The rule that produces this cleanliness: **run ONE simulation at a time, no concurrency**
(CPU contention is what made the old 16 GB box crater).

### Claude Code harness on this host
- **`node` was missing** → every ECC PreToolUse hook died with `command not found` (that was the error spam).
  Fixed 13 Jul: `sudo apt install nodejs` (v18). Do NOT use conda's nodejs — its `libnode.so` needs sqlite
  session symbols conda's libsqlite3 lacks (`undefined symbol: sqlite3session_attach`). GateGuard is now live
  and fact-gates every Bash/Edit/Write.
- **RESTART.md §2b is WRONG** where it says memory-loading depends on the ECC plugin. Memory is loaded by
  Claude Code's **native auto-memory** (`~/.claude/projects/<path-slug>/memory/`), independent of ECC.

Harness verified on this host: `run.py --suite mock26 --only CITY-03-md --steps 300` → 85 tasks,
throughput 0.283, 30s wall.

### Linux build gotchas (none of this applied on the old macOS box)
- **`gh` is a snap** → AppArmor denies it `/etc/gitconfig`, so *every* git subprocess it spawns dies with
  `fatal: unknown error occurred while reading the configuration files`. Both `gh auth setup-git` and
  `gh repo clone` fail. Plain `git` is unaffected. Clone with `git`, and set the helper by hand:
  `git config --global credential."https://github.com".helper '!gh auth git-credential'`.
- **apt install is not needed.** gcc 13, cmake 3.28, and Boost 1.83 (all five components CMake wants) are
  already present. Only **pybind11** was missing.
- **Install pybind11 via pip, NOT `apt install pybind11-dev`.** `python3` here is conda's **3.12.7** (that is
  what CMake resolves); apt's `pybind11-dev`/`python3-dev` target *system* Python **3.12.3**, which would mix
  conda headers against a system libpython when linking `pybind11::embed`. Do
  `pip install pybind11` (3.0.4), then configure with `-Dpybind11_DIR=$(python3 -m pybind11 --cmakedir)`.
  Correct result: `Found PythonLibs: /home/bjs/miniconda3/lib/libpython3.12.so`.
- `agent_state/scripts/setup_newhost.sh` is **macOS-only** (brew / xcode-select / sysctl) — do not run it here.

### Harness layout gotcha (bites on every fresh clone)
`run.py` derives paths from its own location (`REPO = __file__.parent.parent`), so it only works when it lives
at `robotRunnner/bench/run.py` with instances at `robotRunnner/bench/mock26/`. `agent_state/` is *storage only*
for the one-clone restart — after cloning you must deploy `agent_state/scripts/*.py` → `bench/` and
`agent_state/benchmark/` → `bench/mock26/` (**recursively** — a flat `cp` silently drops `maps/`, `agents/`,
`tasks/`, which the instance JSONs reference). Left undeployed, run.py looks for the binary at
`agent_state/Start-Kit/build/lifelong` and finds nothing.

⚠️ `bench/gen26.py` now sits next to `run.py` — **never run it**; it `rmtree`s the benchmark, and losing those
exact instances invalidates every recorded result.

## Host-independent notes
CLI: example files are named `random-example_400.json` (not `random_32_32_20_100.json`). Sim length is
`-s/--simulationTime` (ticks); `-t` planner comm time, `-p` preprocess limit, `--prettyPrintJson`,
`--plannerPython/--schedulerPython/--executorPython` for Python impls. `--planTimeLimit` is NOT a flag —
per-step budget is fixed 1s (`-n` is initial only).

`bench/run.py --suite {quick,main24,main23,ex26,mock26,pdiv20,bench<N>} --tag <name>` writes
`bench/results/<tag>/<suite>/summary.csv` (throughput = tasks/steps).

`Benchmarks/` = shallow clone of github.com/MAPF-Competition/Benchmark-Archive (2023+2024 instances, official
`simulation_time.json`, per-instance `best_solutions/`, generators). Old instances lack `delayConfig` /
`agentCounter` / `agentSize` so the 2026 kit rejects them — `bench/convert.py` writes `*.2026.json` siblings
(87 converted). Not re-cloned on the Linux host yet; only mock26 is deployed.

Submission repo: user logged into leagueofrobotrunners.org with GitHub (2026-07-03); submissions push to the
private submission repo ("My Submission" → "Show Git Link"), not the public Start-Kit.

Related: [[lorr-startkit-interface]], [[lorr-competition-overview]], [[lorr-run9-execution]].
