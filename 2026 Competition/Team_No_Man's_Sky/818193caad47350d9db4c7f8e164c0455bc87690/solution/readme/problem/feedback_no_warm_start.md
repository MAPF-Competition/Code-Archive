# Feedback: No Warm Start

Status: current project rule.

Do not add warm-start memory between planning rounds for planner desires,
decisions, horizons, or shifted previous plans.

Allowed:

- Read-only observations such as traffic or flow statistics, if they do not
  store previous planner choices as the next planner's seed.
- Caches whose key is the current static map, graph, heuristic, or task state.

Disallowed:

- Previous desires memory.
- Horizon memory carried across planning rounds.
- Time-shifted seeds that make the next round inherit prior decisions.
