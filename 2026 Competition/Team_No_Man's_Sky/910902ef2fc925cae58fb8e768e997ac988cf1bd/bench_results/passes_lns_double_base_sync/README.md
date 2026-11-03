# passes_lns_double_base_sync

run_remote.sh solve_passes/single-pass A/B (2026-06-26, planning-6). 10k ticks, real pDelay,
PULL_JSON=0. Analysis: ../../solution/readme/planners/epibtx_solve_passes_2026-06-26.md

Command:
--scenarios simple tunel dense --planners EPIBTX_LNS --threads 1 --parallel 64 --env-sweep LORR_LNS_DOUBLE_BASE=0,1 --env-sweep LORR_PLANNER_MODE=SYNC_STEP
