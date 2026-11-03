#!/usr/bin/env bash
# Guard test for benchmark tooling invariants.
#
# Protects the measurement pipeline from regressions:
#  1. Score runs must execute the submission-identical Release binary
#     (built via compile.sh); the tick-dump instrumented binary is opt-in only.
#  2. Build/run provenance must be recorded (local git state survives rsync).
#  3. Every Makefile flag must be understood by bench.sh (no dead targets).
#  4. No references to nonexistent test files or phantom CMake flags.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
MAKEFILE="$ROOT_DIR/Makefile"
BENCH_SCRIPT="$ROOT_DIR/scripts/bench.sh"
SETUP_SCRIPT="$ROOT_DIR/scripts/setup_docker.sh"
BYPASS_PARAM_SCRIPT="$ROOT_DIR/tests/exec_bypass_param_space.sh"
GITIGNORE="$ROOT_DIR/.gitignore"

test -f "$MAKEFILE"
test -f "$BENCH_SCRIPT"
test -f "$SETUP_SCRIPT"
test -f "$BYPASS_PARAM_SCRIPT"
test -f "$GITIGNORE"

# --- Makefile structure -----------------------------------------------------
grep -Eq '^build:' "$MAKEFILE"
grep -Eq '^docker-build:' "$MAKEFILE"
grep -Eq '^quick:' "$MAKEFILE"
grep -Eq '^remote-push:' "$MAKEFILE"
grep -Eq '^remote-build:' "$MAKEFILE"
grep -Eq '^remote-quick:' "$MAKEFILE"
grep -Eq '^ALLOW_DIRTY \?= 0' "$MAKEFILE"
grep -Eq '^SMOKE_TICKS \?= \$\(or \$\(TICKS\),500\)' "$MAKEFILE"
grep -Eq '^QUICK_TICKS \?= \$\(or \$\(TICKS\),3000\)' "$MAKEFILE"
grep -Eq '^MEDIUM_TICKS \?= \$\(or \$\(TICKS\),2000\)' "$MAKEFILE"
grep -Eq '^FULL_TICKS \?= \$\(or \$\(TICKS\),5000\)' "$MAKEFILE"
grep -Eq 'DIRTY_FLAG :=' "$MAKEFILE"
grep -Eq '^PROFILE_FLAG :=' "$MAKEFILE"
grep -Eq '^BENCH_FLAGS := \$\(DIRTY_FLAG\) \$\(TICKDUMP_FLAG\) \$\(PROFILE_FLAG\)' "$MAKEFILE"
grep -Eq 'bash \./scripts/bench\.sh --compile-only \$\(DIRTY_FLAG\)' "$MAKEFILE"
grep -Eq 'bash \./scripts/bench\.sh --suite smoke --ticks \$\(SMOKE_TICKS\)' "$MAKEFILE"
grep -Eq 'bash \./scripts/bench\.sh --suite quick --ticks \$\(QUICK_TICKS\) \$\(DIRTY_FLAG\)' "$MAKEFILE"
grep -Eq '^artifacts/$' "$GITIGNORE"
grep -Eq 'bash \./scripts/bench\.sh --suite medium --ticks \$\(MEDIUM_TICKS\)' "$MAKEFILE"
grep -Eq 'bash \./scripts/bench\.sh --suite full --ticks \$\(FULL_TICKS\)' "$MAKEFILE"
grep -Eq 'cd \$\(REMOTE_DIR\) && LORR_USE_PROVENANCE=1 bash \./scripts/bench\.sh --suite smoke --ticks \$\(SMOKE_TICKS\)' "$MAKEFILE"
grep -Eq 'cd \$\(REMOTE_DIR\) && LORR_USE_PROVENANCE=1 bash \./scripts/bench\.sh --suite quick --ticks \$\(QUICK_TICKS\)' "$MAKEFILE"
grep -Eq 'cd \$\(REMOTE_DIR\) && LORR_USE_PROVENANCE=1 bash \./scripts/bench\.sh --suite medium --ticks \$\(MEDIUM_TICKS\)' "$MAKEFILE"
grep -Eq 'cd \$\(REMOTE_DIR\) && LORR_USE_PROVENANCE=1 bash \./scripts/bench\.sh --suite full --ticks \$\(FULL_TICKS\)' "$MAKEFILE"
grep -Eq '^REMOTE_BENCH_LOCAL \?= 1' "$MAKEFILE"
grep -Eq '^REMOTE_LOCAL_FLAG :=' "$MAKEFILE"
for target in remote-build remote-smoke remote-quick remote-medium remote-full \
              remote-quick-parallel remote-medium-parallel remote-full-parallel \
              remote-bench remote-iron-mini remote-ab; do
    awk -v target="$target" '
        $0 ~ "^" target ":" { in_target=1; next }
        in_target && /^[A-Za-z0-9_.-]+:/ { exit found ? 0 : 1 }
        in_target && /\$\(REMOTE_LOCAL_FLAG\)/ { found=1 }
        END { if (!in_target || !found) exit 1 }
    ' "$MAKEFILE"
done
# `make test` must force BUILD_TESTS=ON. The score build path deliberately
# uses BUILD_TESTS=OFF in bench.sh; if that cache is reused, stale CTest entries
# can survive and point at deleted scripts.
grep -Eq -- '-DBUILD_TESTS=ON' "$MAKEFILE"
! grep -Eq '^test: build$' "$MAKEFILE"
phony_tokens="$(
    awk '
        /^\.PHONY:/ { in_phony=1; sub(/^\.PHONY:[[:space:]]*/, ""); }
        in_phony {
            line=$0
            gsub(/\\$/, "", line)
            print line
            if ($0 !~ /\\$/) in_phony=0
        }
    ' "$MAKEFILE" | tr ' ' '\n' | sed '/^$/d'
)"
duplicate_phony="$(printf '%s\n' "$phony_tokens" | sort | uniq -d)"
test -z "$duplicate_phony"
printf '%s\n' "$phony_tokens" | grep -Eq '^remote-ab$'
! grep -Eq '^PLANVIZ_CMD[[:space:]]*=' "$MAKEFILE"

# --- bench.sh: flags accepted by the arg parser ------------------------------
grep -Eq -- '--compile-only' "$BENCH_SCRIPT"
grep -Eq -- '--suite' "$BENCH_SCRIPT"
grep -Eq -- '--problem' "$BENCH_SCRIPT"
grep -Eq 'missing value for --problem' "$BENCH_SCRIPT"
grep -Eq -- '--allow-dirty' "$BENCH_SCRIPT"
grep -Eq -- '--tickdump\)' "$BENCH_SCRIPT"
grep -Eq -- '--parallel\)' "$BENCH_SCRIPT"
grep -Eq -- '--save\)' "$BENCH_SCRIPT"
grep -Eq -- '--baseline\)' "$BENCH_SCRIPT"
grep -Eq -- '--preprocess-time\)' "$BENCH_SCRIPT"
grep -Eq -- '--expect\)' "$BENCH_SCRIPT"
grep -Eq -- '--allow-stale\)' "$BENCH_SCRIPT"
grep -Eq 'validate_run_artifacts' "$BENCH_SCRIPT"
grep -Eq 'run_problem_checked' "$BENCH_SCRIPT"
grep -Eq 'mark_invalid_result' "$BENCH_SCRIPT"
grep -Eq 'verify_knobs.py" --expect' "$BENCH_SCRIPT"
grep -Eq 'verify_knobs.py" --build-stamp' "$BENCH_SCRIPT"
grep -Eq 'docker image inspect' "$BENCH_SCRIPT"
# Host-protection: no-swap containers + memory preflight (swap thrash on
# the 15GB host starved sshd/cloudflared and looked like a dead server).
# Sequential quick needs a larger cap for warehouse-2500 @3000t; the parallel
# A/B harness can still override with LORR_PAR_MEM. The invariant stays:
# swap cap == memory cap, and the cap is selected before docker launch so an OOM
# is prevented or rejected by preflight instead of surfacing as exit 137.
grep -Eq -- '--memory="\$mem" --memory-swap="\$mem"' "$BENCH_SCRIPT"
grep -Eq 'docker_memory_for_problem' "$BENCH_SCRIPT"
grep -Eq 'LORR_WAREHOUSE_MEM:-12g' "$BENCH_SCRIPT"
grep -Eq 'parse_mem_mb' "$BENCH_SCRIPT"
grep -Eq 'preflight_memory "\$mem"' "$BENCH_SCRIPT"
grep -Eq 'docker\[\$problem\] memory=\$mem' "$BENCH_SCRIPT"
! grep -Eq 'local mem="\$\{LORR_PAR_MEM:-6g\}"' "$BENCH_SCRIPT"
! grep -Eq -- '--memory-swap=10g' "$BENCH_SCRIPT"
! grep -Eq 'LORR_PAR_MEM:-10g' "$BENCH_SCRIPT"
grep -Eq 'preflight_memory' "$BENCH_SCRIPT"

# Progress/ETA must be a parent-process sidecar that reads existing log output;
# it must not set LORR_PROF or add solver-side instrumentation.
grep -Eq '^PROGRESS="\$\{PROGRESS:-auto\}"' "$BENCH_SCRIPT"
grep -Eq 'auto\) \[ -t 2 \]' "$BENCH_SCRIPT"
grep -Eq 'LORR_SKIP_POST:-0' "$BENCH_SCRIPT"
grep -Eq 'monitor_progress' "$BENCH_SCRIPT"
grep -Eq 'run_with_progress' "$BENCH_SCRIPT"
grep -Eq 'timetick=\[0-9\]' "$BENCH_SCRIPT"
! grep -Eq 'PROGRESS.*LORR_PROF' "$BENCH_SCRIPT"
# Artifact mount: LORR_FSP -> ro volume + --fileStoragePath (LFS mirror).
grep -Eq 'LORR_FSP' "$BENCH_SCRIPT"
grep -Eq -- '--fileStoragePath' "$BENCH_SCRIPT"
# Parallel harness invariants (audit 2026-06-11): per-slot RUN_DIR
# isolation, deferred post-processing, same-cpuset sequential arms.
grep -Eq 'LORR_RUN_DIR' "$BENCH_SCRIPT"
grep -Eq 'LORR_SKIP_POST' "$BENCH_SCRIPT"
grep -Eq 'slot_worker' "$ROOT_DIR/scripts/ab_bench.sh"
! grep -Eq 'run_pair' "$ROOT_DIR/scripts/ab_bench.sh"

# Run identity / latest mirror invariant: normal bench runs must write their
# canonical logs to a unique results/runs/<run_id>/ directory and mirror that
# completed run to results/latest only after post-processing. This prevents
# stale latest files from being mixed into the next single-problem report.
grep -Eq '^LATEST_DIR="\$RESULTS_DIR/latest"' "$BENCH_SCRIPT"
grep -Eq 'make_run_uuid' "$BENCH_SCRIPT"
grep -Eq 'uuidgen' "$BENCH_SCRIPT"
grep -Eq '_ARCHIVE_ID=.*_RUN_UUID' "$BENCH_SCRIPT"
grep -Eq 'RUN_DIR="\$_ARCHIVE_DIR"' "$BENCH_SCRIPT"
grep -Eq 'run_id=\$_ARCHIVE_ID' "$BENCH_SCRIPT"
grep -Eq 'run_uuid=\$_RUN_UUID' "$BENCH_SCRIPT"
grep -Eq 'source_run_dir=' "$BENCH_SCRIPT"
grep -Eq 'latest_dir=' "$BENCH_SCRIPT"
grep -Eq 'cp "\$_ARCHIVE_DIR"/\* "\$LATEST_DIR/"' "$BENCH_SCRIPT"
grep -Eq "bn in \\('meta\\.json', 'analysis\\.json'\\)" "$BENCH_SCRIPT"
! grep -Eq 'RUN_DIR="\$\{LORR_RUN_DIR:-\$RESULTS_DIR/latest\}"' "$BENCH_SCRIPT"

# --- Bench-default profiling --------------------------------------------------
# quick must use production-equivalent timing. The old S=4/S=10 time-compression
# path is intentionally rejected; bench runs collect process CPU and per-tick
# phase timing by default, while scored/evaluation binaries stay inert unless
# the bench wrapper explicitly sets LORR_PROF in the child environment.
grep -Eq 'quick\)' "$BENCH_SCRIPT"
grep -Eq 'DEFAULT_TICKS=3000' "$BENCH_SCRIPT"
grep -Eq 'TICKS="\$\{SIM_TICKS:-3000\}"' "$BENCH_SCRIPT"
grep -Eq -- '--time-scale\)' "$BENCH_SCRIPT"
grep -Eq 'ERROR: --time-scale has been removed' "$BENCH_SCRIPT"
! grep -Eq '\$\(\(1000 / TIME_SCALE\)\)' "$BENCH_SCRIPT"
! grep -Eq '\$\(\(100 / TIME_SCALE\)\)' "$BENCH_SCRIPT"
# Profiling is BENCH-default ON: LORR_PROF must remain wrapper-gated and
# disable-able so production/evaluation never inherits solver instrumentation.
grep -Eq '^PROFILE="\$\{PROFILE:-true\}"' "$BENCH_SCRIPT"
grep -Eq -- '--profile\)' "$BENCH_SCRIPT"
grep -Eq -- '--no-profile\)' "$BENCH_SCRIPT"
grep -Eq 'PROF_ENV="env LORR_PROF=1"' "$BENCH_SCRIPT"     # gated resolver
grep -Eq '\$PROF_ENV ' "$BENCH_SCRIPT"                    # run paths use the gate
! grep -Eq '\$time_prefix env LORR_PROF=1' "$BENCH_SCRIPT" # never hardcoded
! grep -Eq 'LORR_PROF' "$ROOT_DIR/compile.sh"
! grep -Eq 'LORR_PROF' "$ROOT_DIR/CMakeLists.txt"
! grep -Eq 'LORR_PROF' "$ROOT_DIR/src/driver.cpp"
# Make-driven bench runs default to the tickdump binary so every quick/smoke
# run captures native per-tick position, STOP-reason, and candidate-window
# KPIs. This remains production-inert because score/eval use compile.sh and the
# CMake option defaults OFF.
grep -Eq '^TICKDUMP \?= 1' "$MAKEFILE"
grep -Eq 'TICKDUMP=0' "$MAKEFILE"
grep -Eq 'option\(ENABLE_TICK_DUMP .* OFF\)' "$ROOT_DIR/CMakeLists.txt"
! grep -Eq 'ENABLE_TICK_DUMP=ON' "$ROOT_DIR/compile.sh"
grep -Eq '/usr/bin/time -v' "$BENCH_SCRIPT"
grep -Eq 'has_gnu_time' "$BENCH_SCRIPT"
grep -Eq '/usr/bin/time -v -o /dev/null true' "$BENCH_SCRIPT"
grep -Eq 'has_gnu_time && time_prefix=' "$BENCH_SCRIPT"
grep -Eq 'has_gnu_time && TP=' "$BENCH_SCRIPT"
for target in remote-smoke remote-quick remote-medium remote-full \
              remote-quick-parallel remote-medium-parallel remote-full-parallel \
              remote-bench remote-iron-mini; do
    awk -v target="$target" '
        $0 ~ "^" target ":" { in_target=1; next }
        in_target && /^[A-Za-z0-9_.-]+:/ { exit found ? 0 : 1 }
        in_target && /\$\(PROFILE_FLAG\)/ { found=1 }
        END { if (!found) exit 1 }
    ' "$MAKEFILE"
done
test -f "$ROOT_DIR/inc/ProfTimer.h"
grep -Eq 'enum class Phase' "$ROOT_DIR/inc/ProfTimer.h"
grep -Eq 'ScopedPhase' "$ROOT_DIR/inc/ProfTimer.h"
grep -Eq '\[PROF_TICK\]' "$ROOT_DIR/inc/ProfTimer.h"
grep -Eq 'enum class Counter' "$ROOT_DIR/inc/ProfTimer.h"
grep -Eq '\[PROF_COUNTER\]' "$ROOT_DIR/inc/ProfTimer.h"
grep -Eq 'planned_turn_ticks' "$ROOT_DIR/inc/ProfTimer.h"
grep -Eq 'safety_blocked_ticks' "$ROOT_DIR/inc/ProfTimer.h"
grep -Eq 'rss_kb_from_rusage' "$ROOT_DIR/inc/ProfTimer.h"
grep -Eq '__APPLE__' "$ROOT_DIR/inc/ProfTimer.h"
grep -Eq 'usage\.ru_maxrss \+ 1023' "$ROOT_DIR/inc/ProfTimer.h"
grep -Eq 'rss_kb_from_rusage\(usage\)' "$ROOT_DIR/inc/ProfTimer.h"
grep -Eq 'env == nullptr \? -1 : env->system_timestep' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'const int prof_tick = env->system_timestep' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'parse_prof_log' "$ROOT_DIR/scripts/analyze_run.py"
grep -Eq 'parse_focus_windows' "$ROOT_DIR/scripts/analyze_run.py"
grep -Eq 'LORR_FOCUS_WINDOWS' "$ROOT_DIR/scripts/analyze_run.py"
grep -Eq -- '--focus-window' "$ROOT_DIR/scripts/analyze_run.py"
grep -Eq 'Detailed Focus Windows -- Native TickDump Bins' "$ROOT_DIR/scripts/analyze_run.py"
grep -Eq 'parse_prace_log' "$ROOT_DIR/scripts/analyze_run.py"
grep -Eq 'parse_restarts_log' "$ROOT_DIR/scripts/analyze_run.py"
grep -Eq 'Path Shape / Block KPIs' "$ROOT_DIR/scripts/analyze_run.py"
grep -Eq 'PRACE Path Diversity / Selection KPIs' "$ROOT_DIR/scripts/analyze_run.py"
grep -Eq 'Restart Racing Candidate / Selection KPIs' "$ROOT_DIR/scripts/analyze_run.py"
grep -Eq 'prace_score_resolution' "$ROOT_DIR/scripts/analyze_run.py"
grep -Eq 'path_shape' "$ROOT_DIR/scripts/kpi_extra.py"
grep -Eq 'tickdump_window_bins' "$ROOT_DIR/scripts/kpi_extra.py"
grep -Eq 'PROF_COUNTER' "$ROOT_DIR/scripts/analyze_run.py"
python3 "$ROOT_DIR/scripts/analyze_run.py" --self-test

# Provenance must not report dirty=false when new source files are untracked.
grep -Eq 'git_dirty_files' "$BENCH_SCRIPT"
grep -Eq 'status --porcelain --untracked-files=normal' "$BENCH_SCRIPT"
grep -Eq 'LORR_USE_PROVENANCE' "$BENCH_SCRIPT"
grep -Eq 'USING_PROVENANCE' "$BENCH_SCRIPT"
grep -Eq 'status --porcelain --untracked-files=normal' "$MAKEFILE"
grep -Eq 'LORR_USE_PROVENANCE=1' "$MAKEFILE"
! grep -Eq 'PROV_GIT_DIRTY=.*git diff --quiet' "$MAKEFILE"

# Seeds still multiplex delayConfig.seed for paired comparisons; experiment env
# knobs must reach the Docker container.
grep -Eq -- '--seeds\)' "$BENCH_SCRIPT"
grep -Eq -- '--seed\)' "$BENCH_SCRIPT"
grep -Eq -- '--no-compile\)' "$BENCH_SCRIPT"
grep -Eq -- '--delay-profile\)' "$BENCH_SCRIPT"
grep -Eq -- '--plan-comm\)' "$BENCH_SCRIPT"

# Safe-bypass default-ON gate harness must sweep the real planner
# communication budget (-t/planCommTimeLimit), not -c/outputScreen, and must
# cover the seven-map evaluation surface plus JSON action-error records.
grep -Eq 'MIN_COMMS=' "$BYPASS_PARAM_SCRIPT"
grep -Eq 'SEEDS=' "$BYPASS_PARAM_SCRIPT"
grep -Eq 'MIN_RATIO=' "$BYPASS_PARAM_SCRIPT"
grep -Eq 'for min_comm in \$MIN_COMMS' "$BYPASS_PARAM_SCRIPT"
grep -Eq 'for seed in \$SEEDS' "$BYPASS_PARAM_SCRIPT"
grep -Eq -- '-t "\$min_comm"' "$BYPASS_PARAM_SCRIPT"
! grep -Eq -- ' -c 1' "$BYPASS_PARAM_SCRIPT"
grep -Eq 'median_value' "$BYPASS_PARAM_SCRIPT"
grep -Eq 'ratio_ok' "$BYPASS_PARAM_SCRIPT"
grep -Eq 'LORR_PARAM_ALLOW_BIG' "$BYPASS_PARAM_SCRIPT"
grep -Eq 'LORR_PARAM_PROBLEMS without iron-example_10000.json' "$BYPASS_PARAM_SCRIPT"
grep -Eq 'random.domain/random-example_400.json' "$BYPASS_PARAM_SCRIPT"
grep -Eq 'warehouse.domain/fulfill-example_2500.json' "$BYPASS_PARAM_SCRIPT"
grep -Eq 'game.domain/orz-example_1800.json' "$BYPASS_PARAM_SCRIPT"
grep -Eq 'maze.domain/maze-example_40.json' "$BYPASS_PARAM_SCRIPT"
grep -Eq 'city.domain/bos-example_600.json' "$BYPASS_PARAM_SCRIPT"
grep -Eq 'room.domain/room-example_150.json' "$BYPASS_PARAM_SCRIPT"
grep -Eq 'iron_harvest.domain/iron-example_10000.json' "$BYPASS_PARAM_SCRIPT"
grep -Eq 'len\(.*errors' "$BYPASS_PARAM_SCRIPT"
# Scoreboard names must work at the bench.sh layer too, because GGO/bake
# scripts call bench.sh directly rather than going through Makefile aliases.
grep -Eq 'rand\) echo "example_problems/random.domain/random-example_400.json"' "$BENCH_SCRIPT"
grep -Eq 'fulfill\) echo "example_problems/warehouse.domain/fulfill-example_2500.json"' "$BENCH_SCRIPT"
grep -Eq 'bos\) echo "example_problems/city.domain/bos-example_600.json"' "$BENCH_SCRIPT"
grep -Eq 'orz\) echo "example_problems/game.domain/orz-example_1800.json"' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_SCHEDULER' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_REASSIGN' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_WARMUP_MB' "$BENCH_SCRIPT"
# EVERY solver knob must reach the Docker container: a missing -e silently
# turned a day of ablations into identical-config noise comparisons.
grep -Eq -- '-e LORR_DELAY_AWARE' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_FROZEN_SCHED' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_PLANNER_DELAY' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_ROT_RANK' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_FW_CAP' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_FW_MS' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_ORACLE' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_DIST_MB' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_GPU_DIST' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_H0' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_ALT' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_ALT_K' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_ALT_SEL' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_ALT_SUBSET' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_GUIDE' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_GUIDE_P' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_GUIDE_MS' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_GUIDE_SHARE' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_GUIDE_ADMIT' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_GUIDE_ADMIT_FILL' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_GOAL_BFS' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_GOAL_BFS_PREFETCH' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_GOAL_BFS_PREFETCH_THREADS' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_PROG_LOG' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_ANTI_OSC' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_CAP' "$BENCH_SCRIPT"
grep -Eq 'cap=' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq -- '-e LORR_PLANNER' "$BENCH_SCRIPT"
grep -Eq -- '-e LORR_EXEC' "$BENCH_SCRIPT"
# And the solver must PROVE its effective config in every log.
grep -Eq '\[Knobs\]' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'guide_share=' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'guide_admit_fill' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'goal_bfs' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'goal_bfs_prefetch' "$ROOT_DIR/src/TaskScheduler.cpp"

# Paired A/B harness and stats (stdlib-only, self-testable).
AB_BENCH="$ROOT_DIR/scripts/ab_bench.sh"
AB_STATS="$ROOT_DIR/scripts/ab_stats.py"
test -f "$AB_BENCH"
test -f "$AB_STATS"
grep -Eq -- '--seeds' "$AB_BENCH"
grep -Eq -- '--expect-a' "$AB_BENCH"
grep -Eq -- '--expect-b' "$AB_BENCH"
grep -Eq -- '--expect "\$expect"' "$AB_BENCH"
grep -Eq -- '--allow-dirty' "$AB_BENCH"
grep -Eq 'DIRTY_FLAG=.*--allow-dirty' "$AB_BENCH"
grep -Eq 'bench\.sh" --compile-only \$LOCAL_FLAG \$DIRTY_FLAG' "$AB_BENCH"
grep -Eq -- '--seed "\$seed" --expect "\$expect"' "$AB_BENCH"
python3 "$AB_STATS" --self-test
test -f "$ROOT_DIR/scripts/verify_knobs.py"
python3 "$ROOT_DIR/scripts/verify_knobs.py" --self-test
grep -Eq 'verify_knobs' "$AB_BENCH"
grep -Eq 'EXPECT_A' "$AB_BENCH"
grep -Eq 'EXPECT_B' "$AB_BENCH"

# --- Score binary identity ----------------------------------------------------
# Score builds go through compile.sh (the exact script the evaluation server
# runs) and score runs execute ./build/lifelong. The tick-dump binary must
# never be preferred silently.
grep -Eq '\./compile\.sh' "$BENCH_SCRIPT"
grep -Eq '\./build/lifelong' "$BENCH_SCRIPT"
! grep -Eq 'Use tick dump build if available' "$BENCH_SCRIPT"
! grep -Eq '\[ -x \./build-tickdump/lifelong \] && BIN=' "$BENCH_SCRIPT"

# --- Provenance ---------------------------------------------------------------
# remote-push writes .bench_provenance with the LOCAL git state (the remote
# .git is stale because rsync excludes it); bench.sh consumes it; summary
# records the binary identity and time limits actually used.
grep -Eq '\.bench_provenance' "$MAKEFILE"
grep -Eq '\.bench_provenance' "$BENCH_SCRIPT"
grep -Eq 'EXPECT_A' "$MAKEFILE"
grep -Eq 'EXPECT_B' "$MAKEFILE"
grep -Eq '\[BUILD\] stamp=' "$ROOT_DIR/src/driver.cpp"
grep -Eq 'LORR_BUILD_STAMP' "$ROOT_DIR/CMakeLists.txt"
grep -Eq 'binary=' "$BENCH_SCRIPT"
grep -Eq 'preprocess_ms=' "$BENCH_SCRIPT"
grep -Eq -- '--preprocessTimeLimit' "$BENCH_SCRIPT"

# --- Single-problem targets must use names bench.sh can resolve ---------------
grep -Eq '^bench-random:' "$MAKEFILE"
grep -Eq '^bench-warehouse:' "$MAKEFILE"
grep -Eq '^bench-city:' "$MAKEFILE"
grep -Eq '^bench-game:' "$MAKEFILE"
grep -Eq '^bench-maze:' "$MAKEFILE"
grep -Eq '^bench-room:' "$MAKEFILE"
grep -Eq '^bench-iron:' "$MAKEFILE"
grep -Eq '^remote-bench-random:' "$MAKEFILE"
grep -Eq '^remote-bench-warehouse:' "$MAKEFILE"
grep -Eq '^remote-bench-city:' "$MAKEFILE"
grep -Eq '^remote-bench-game:' "$MAKEFILE"
grep -Eq '^remote-bench-maze:' "$MAKEFILE"
grep -Eq '^remote-bench-room:' "$MAKEFILE"
grep -Eq '^remote-bench-iron:' "$MAKEFILE"
grep -Eq '^remote-bench-iron-mini:' "$MAKEFILE"
make -n remote-bench-iron-mini 2>/dev/null | grep -E 'PROBLEM=iron_mini' >/dev/null
grep -Eq 'remote-bench requires PROBLEM=' "$MAKEFILE"
awk '/^remote-bench:/{in_target=1} /^remote-bench-random:/{exit} in_target && /remote-fetch-latest/{found=1} END{exit found?0:1}' "$MAKEFILE"
! awk '/^remote-bench:/{in_target=1} /^remote-bench-random:/{exit} in_target && /remote-fetch-quiet/{found=1} END{exit found?0:1}' "$MAKEFILE"
! grep -Eq '^bench-paris:' "$MAKEFILE"
! grep -Eq '^bench-brc202d:' "$MAKEFILE"
! grep -Eq '^bench-sortation:' "$MAKEFILE"

# --- No phantom flags or missing test files -----------------------------------
! grep -Eq 'ENABLE_OBS_EVENTS' "$MAKEFILE"
! grep -Eq 'obs_event_test' "$MAKEFILE"
for f in $(grep -oE 'tests/[A-Za-z0-9_]+\.(cpp|sh)' "$MAKEFILE" | sort -u); do
    test -f "$ROOT_DIR/$f"
done

# --- Docker base image pinned (bench environment must stay reproducible) ------
grep -Eq 'pytorch/pytorch:2\.5\.1-cuda11\.8-cudnn9-devel' "$SETUP_SCRIPT"

echo "benchmark_tooling_guard_test: ok"
