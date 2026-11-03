# Differential Heuristic Tables

This directory stores precomputed differential-heuristic (DH) shards used by
`solution/dh_table.cpp`.

## Source

The initial table set was ported from `idea/epibt-largemap-differential` onto
`dev` so the non-EPIBT planner path can use the same large-map heuristic data
without depending on EPIBT, SA-LNS, skip-lock, or operation-assignment code.

## Runtime lookup

`DefaultPlanner::DHTable::try_load()` strips a trailing `.map` suffix from
`SharedEnvironment::map_name` and looks for:

1. `$LORR_DH_DIR/<map-key>/`
2. `precompute/dh/<map-key>/`
3. `./precompute/dh/<map-key>/`
4. `../precompute/dh/<map-key>/`

Shard files must be named `shard_*.dh`; multi-shard maps are concatenated in
lexicographic order before parsing.

## Verification

`dh_table_load_test` verifies that the bundled `random-64-64-10` table loads
from this directory in a CTest working directory rooted at the repository.
