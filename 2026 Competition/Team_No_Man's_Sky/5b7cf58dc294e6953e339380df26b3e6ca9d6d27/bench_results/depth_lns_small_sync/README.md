# depth_lns_small_sync

run_remote.sh depth-sweep (2026-06-26, planning-5). Config: STEP flagship, 10k ticks,
real pDelay, PULL_JSON=0. Analysis: ../../solution/readme/planners/epibt_depth_research_2026-06-26.md

Command:
--scenarios simple tunel dense --planners EPIBTX_LNS --threads 1 --parallel 64 --env-sweep LORR_EPIBT_DEPTH=3,4,5,6 --env-sweep LORR_PLANNER_MODE=SYNC_STEP
