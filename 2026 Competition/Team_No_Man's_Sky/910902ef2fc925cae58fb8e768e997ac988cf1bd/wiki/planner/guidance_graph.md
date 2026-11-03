# Planner: Guidance Graph

## Current Role

- Status: active component, map-dependent evidence
- Evidence: `solution/research/guidance_graph_state.md`,
  `solution/research/ideas/guidance_graph.md`,
  `solution/research/_archive/guidance_graph_state.md`,
  [solution/readme/guidance/improve.md](../../solution/readme/guidance/improve.md)

Guidance graph knowledge is mostly historical and map-family specific. The May
research is still useful for understanding warehouse/iron/Boston ideas, but
claims about current flagship impact need revalidation against current
`EPIBTX + STEP`.

## Important Historical Claims

- `BLOCKED_WEIGHT` infrastructure exists and was historically not activated in
  generator functions.
- Dedicated `.txt` guidance files were missing for some problem maps in May.
- Warehouse guidance can dominate performance, but hard one-way constraints can
  create reachability failures.

## Current Risk

Guidance changes are high blast-radius because they can alter heuristic matrix
distances and planner behavior across entire map families.

## Next Check

Audit actual current `solution/guidance_graphs/` coverage and current
`graph_guidance.cpp` behavior before porting May GG ideas into defaults.
