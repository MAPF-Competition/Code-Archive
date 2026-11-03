# Research Wiki Log

Append new entries at the top. Keep entries short and source-backed.

## 2026-06-22 - Root .md consolidation (GPU analysis + TESTING_REPORT)

- Moved the pruned root note `GPU_ACCELERATION_ANALYSIS.md` (dated 2026-06-16)
  into a maintained synthesis page [gpu_acceleration.md](gpu_acceleration.md)
  with per-claim Status/As-of/Evidence. Why: it is research synthesis (does the
  A10G help score?), belongs in the wiki, not in `solution/readme/`. Linked from
  [README.md](README.md). Root source deleted.
- `TESTING_REPORT.md` (the planner-mode-matrix run report) was consolidated into
  `solution/readme/tooling/planner_mode_matrix_report.md` by the same pass, then
  the root file deleted. Repointed the wiki evidence links that referenced
  `../TESTING_REPORT.md` (in [coverage.md](coverage.md), [claims.md](claims.md),
  [contradictions.md](contradictions.md), [maps/dense.md](maps/dense.md),
  [maps/simple_tunnel.md](maps/simple_tunnel.md), [planner/epibtx.md](planner/epibtx.md),
  [experiments/planner_mode_matrix.md](experiments/planner_mode_matrix.md),
  [experiments/benchmark_evidence.md](experiments/benchmark_evidence.md)) to the
  new tooling report. The matrix's durable numbers were already ingested into
  [experiments/planner_mode_matrix.md](experiments/planner_mode_matrix.md); this
  pass only fixes the now-dangling raw-artifact links.
- Ran `python3 scripts/wiki_lint.py` after edits.

## 2026-06-10 - run_remote orphan gotcha (tooling)

- **Lesson:** `run_remote.sh bench` launches the remote `benchmark.py` via
  `setsid` (detached). Stopping the LOCAL process does NOT kill the remote run:
  - Local **Ctrl-C** → `interrupt_remote` trap kills the remote PGID (OK).
  - **TaskStop / SIGKILL of the local poller does NOT trigger the trap** → the
    remote `benchmark.py` keeps running as an **orphan**.
- **Consequence:** launching a new `bench` while a prior remote run is still
  alive → multiple competing runs on one `bench_build` (breaks seriality:
  clean+rebuild collide, shared `logs/benchmark_results.csv` corrupted; per-
  scenario CSVs + env-override config correctness survive, aggregate does not).
  Hit 2026-06-10 (3 concurrent runs).
- **Rule:** before a new `bench`, verify the prior remote run is dead
  (`run_remote.sh ssh` → `pgrep -af benchmark.py`); to stop a remote run, kill
  its PGID from `.bench_runs/<id>.pid` on the server, or Ctrl-C the local poller.
  NB: Claude Code's classifier blocks SSH `kill`/`pkill` on the shared host →
  prefer waiting for completion over spawning competitors.
- Full write-up: [`../solution/readme/tooling/run_remote.md`](../solution/readme/tooling/run_remote.md)
  §«Остановка прогона и orphan-процессы».

## 2026-06-08 - Executor in STEP/SYNC_STEP

- New experiment [experiments/executor_in_step_matrix.md](experiments/executor_in_step_matrix.md):
  executor-policy (NONE + 6 types) × {STEP, SYNC_STEP} × map (simple/tunel/dense),
  metric finished tasks. Source CSVs in `loop_ideas/executor_in_step/`.
- Finding: **NONE wins in both modes** (STEP 31632, SYNC_STEP 33237) — EPIBTX plans
  the full coordinated horizon, so apply the planner's plan as-is; an executor-policy
  layer only duplicates coordination worse and loses throughput. Best non-NONE:
  LOOKAHEAD (STEP −3.4%, SYNC −2.3%). Flagman keeps executor delegation default-OFF.
- New flags (`executor_dispatch.cpp`): `LORR_STEP_USE_EXECUTOR` (delegate GO/STOP to
  executor.type in STEP/SYNC_STEP), `LORR_STEP_RAW_HORIZON` (drop executor +
  head_guard). All executors fixed to be callable in STEP/SYNC_STEP (Rolling pnp
  bounds-guard, SMART ASSERT→graceful, per-tick clear+seed tpg).
- head_conflict_guard confirmed critical (raw-horizon −85% STEP + crashes).
- Prediction mismatch (STEP hurts `simple`) not fixable uniformly (RESYNC −99.5%,
  HOLD −3.2% net); size-based STEP→SYNC switch rejected as hybrid. Side note:
  SYNC_STEP baseline > STEP baseline +5% on this set.
- Doc: `solution/readme/planners/planner_modes.md` §11. Memory:
  `project_executor_in_step_verdict`.

## 2026-06-08 - Autoresearch Tooling Hardening

- Refreshed current-code wiki metadata to HEAD `f8a697f` after rechecking
  [../solution/src/utils/config.hpp](../solution/src/utils/config.hpp).
- Extended [../scripts/autoresearch_score.py](../scripts/autoresearch_score.py)
  with explicit higher/lower-is-better handling, acceptance thresholds,
  regression guards, and keep/discard/crash/inconclusive decisions.
- Added [../scripts/autoresearch_init.py](../scripts/autoresearch_init.py) to
  scaffold run manifests and `results.tsv` ledgers with the required schema.
- Added [../scripts/autoresearch_validate.py](../scripts/autoresearch_validate.py)
  to validate run manifests, result rows, and basic wiki-sync hygiene.
- Updated [../autoresearch/program.md](../autoresearch/program.md) with the
  concrete init, score, and validate commands.
- Added profile defaults to [../scripts/autoresearch_init.py](../scripts/autoresearch_init.py)
  so a normal dense run only needs a tag and focus; the resolved benchmark,
  metric, acceptance threshold, and regression guard are written to the
  manifest.
- Updated [../AGENTS.md](../AGENTS.md) so autonomous experiment loops point to
  the autoresearch protocol.

## 2026-06-07 - Pruned Raw loop_ideas Tree

- Removed the raw `loop_ideas/` directory (45 files) from the working tree at
  user request. The iteration history remains recoverable from git history.
- Useful conclusions are preserved in the maintained index
  [experiments/loop_ideas_history.md](experiments/loop_ideas_history.md); raw
  per-file markdown links across the wiki were converted to pruned markers so
  the link lint stays clean.
- Updated references in [README.md](README.md), [coverage.md](coverage.md),
  [claims.md](claims.md), [current_state.md](current_state.md),
  [maps/dense.md](maps/dense.md), [maps/simple_tunnel.md](maps/simple_tunnel.md),
  [experiments/capstone_dense_ablation.md](experiments/capstone_dense_ablation.md),
  [experiments/benchmark_evidence.md](experiments/benchmark_evidence.md),
  [sources/bench/README.md](sources/bench/README.md), plus
  `solution/readme/planners/epibtx/multi_conflict_resolver.md` and a
  `config.hpp` comment.
- Ran `python3 scripts/wiki_lint.py` after edits.

## 2026-06-07 - Autoresearch Wiki Sync Protocol

- Added [../autoresearch/program.md](../autoresearch/program.md) as the
  LORR26-specific autonomous research protocol: directed/self-directed modes,
  remote-only benchmark rules, run manifests, ledgers, and wiki sync.
- Added [experiments/negative_results.md](experiments/negative_results.md) as
  the maintained rejected-hypothesis index for autoresearch "do not repeat"
  checks.
- Added [../scripts/autoresearch_score.py](../scripts/autoresearch_score.py)
  for summarizing and comparing `logs/benchmark_results.csv` files.
- Updated `.gitignore` so `autoresearch/runs/` stays local while selected raw
  evidence under `wiki/sources/` can be tracked despite global CSV/TXT/PNG
  ignores.

## 2026-06-07 - Wiki Structure And Source Backing Refresh

- Split maintained component synthesis into [planner/](planner/),
  [scheduler/](scheduler/), and [executor/](executor/), replacing the older
  `components/` directory.
- Refreshed current-code references to HEAD `22c7688`; `config.hpp` still says
  `EPIBTX + STEP`, depth `3`, scheduler `TOPK_HUNGARIAN_GREEDY`.
- Added maintained ingest indexes for `loop_ideas/`, `solution/readme/`, and
  `solution/research/_archive/`.
- Added source-specific synthesis pages for every archived May deep dive/review
  and feedback-rule redirects under [archive/](archive/).
- Added raw benchmark source indexing under [sources/bench/README.md](sources/bench/README.md)
  plus [experiments/benchmark_evidence.md](experiments/benchmark_evidence.md)
  and an experiment page for the EPIBTX_LNS adaptive STEP fix.
- Ran `python3 scripts/wiki_lint.py` after edits.

## 2026-06-06 - LLM Wiki Scaffold

- Added the first LLM Wiki structure: protocol, index, source areas, current
  state, claims, contradictions, and link lint workflow.
- Moved the canonical maintained wiki to root `wiki/` for discoverability.
  Historical research remains under `solution/research/`.
- Motivation: the project already had strong research artifacts, but old
  synthesis files and current code had started to diverge. The wiki layer makes
  that divergence explicit instead of relying on session memory.
- Current HEAD while creating the scaffold: `66a4588`.
- Added compatibility redirect pages for the archived May deep dives and
  reviews, then fixed archive-relative links that moved one directory deeper.
- Added tracked feedback-rule pages for project-memory rules that were
  previously linked through an unavailable `.claude` path.
- Link lint result:
  - before redirects: `538` broken local markdown links under `solution/research`;
  - after redirects: `248`;
  - after archive path fixes and feedback pages: `0`.
- Main evidence checked:
  - `solution/src/utils/config.hpp` default planner block.
  - `prompt_next_session.md` post-EPIBTX_TICK handoff.
  - `solution/research/MASTER_RESEARCH.md` and `solution/research/ideas/README.md`.
  - `research_20260604_tflow_fulfill.md` TFLOW methodology pause.

## 2026-06-06 - Existing Research Ingest

- Added maintained wiki pages for current planner state, TFLOW, scheduler,
  executor, guidance graph, heuristic matrix, warehouse, iron, dense,
  simple/tunnel, and key experiments.
- Added [coverage.md](coverage.md) to track which existing research files have
  been ingested into maintained wiki pages.
- Ingested summaries from:
  - `solution/src/utils/config.hpp`;
  - `prompt_next_session.md`;
  - `research_20260604_tflow_fulfill.md`;
  - `TESTING_REPORT.md`;
  - `ALL_ALGOS_RESULTS.md`;
  - `loop_ideas/CAPSTONE_ablation.md`;
  - May synthesis files under `solution/research/`.
- Explicitly marked `prompt_next_session.md` as stale on current default config
  because code now says `EPIBTX + STEP`, not `EPIBTX_MICRO`.
