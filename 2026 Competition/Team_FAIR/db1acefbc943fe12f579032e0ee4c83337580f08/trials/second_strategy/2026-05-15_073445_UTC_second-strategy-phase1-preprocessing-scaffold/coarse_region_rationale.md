# Coarse Region Rationale

## Why Coarse Regions

The purpose of coarse region preprocessing is to create a cheap, stable summary of map structure before changing assignment logic.

Phase 3e assigns each free agent by scanning available tasks and choosing the nearest task by estimated task distance. That is simple and safe, but it has limits:

- large maps can have many free agents and available tasks
- every free agent can end up comparing against a broad global task set
- the scheduler has no cheap notion of local task supply
- the scheduler has no cheap signal for obstacle-heavy regions or narrow passages
- long cross-map assignments can create unnecessary traffic before the planner sees the problem

Coarse regions give the scheduler a map-level prior without requiring exact all-pairs shortest paths or a complex graph decomposition.

## What Phase 1 Computes

Phase 1 divides the map into map-size-relative rectangular regions. For each cell and region it records:

- cell-to-region mapping
- traversable and obstacle counts
- traversable ratio
- obstacle density per region
- average free-neighbor degree per region
- bottleneck candidate count per region
- region adjacency
- region center coordinates

This data is built once in `TaskScheduler::initialize()` and is intentionally unused by `TaskScheduler::plan()` in Phase 1.

## Algorithmic Meaning

The region scaffold lets later phases answer cheap online questions:

- Which region is an agent currently in?
- Which region contains a task's next goal?
- Is the task local, adjacent, or cross-region?
- Is the target region obstacle-heavy?
- Does the target region look corridor-like or bottleneck-prone?
- Which neighboring regions are plausible spillover candidates?

This does not replace the existing distance heuristic. The intended Phase 2 use is to restrict or prioritize candidate tasks by region, then still use `estimate_task_distance()` inside the candidate set.

## Why Rectangular Regions

Rectangular coarse regions are intentionally conservative.

They are:

- fast: O(map cells) preprocessing
- predictable in memory
- independent of public map names
- applicable across maze, room, random, city, warehouse, game, and iron-style maps
- safe to ignore when they are not useful

More exact approaches, such as connected components, all-pairs region shortest paths, or landmark distances, may become useful later. Phase 1 avoids those because the first goal is a low-risk scaffold, not a new scoring strategy.

## Bottleneck Proxy

For each traversable cell, Phase 1 counts the number of traversable 4-neighbors.

Approximate interpretation:

- degree 4: open space
- degree 3: mostly open space
- degree 2: corridor, corner, or passage-like cell
- degree 1: dead end
- degree 0: isolated cell

Cells with degree `<= 2` are counted as bottleneck candidates.

This is not a proof that the cell is a true traffic bottleneck. It is a cheap proxy for regions where too many assignments may create planner pressure.

## Intended Phase 2 Use

The safest next step is region-local candidate filtering:

1. For each free agent, first consider tasks whose next goal is in the agent's current region.
2. If no local candidate is usable, consider adjacent-region tasks.
3. If that still produces no assignment, fall back to the existing Phase 3e global nearest-task greedy behavior.

This keeps the guardrail behavior intact while reducing global task scans and encouraging local assignments on large maps.

The region signal should not immediately override distance. It should narrow or order candidate sets, with `estimate_task_distance()` still choosing the task within those candidates.

## Practical Interpretation

Coarse regions are not expected to improve Phase 1 scores by themselves. Phase 1 is infrastructure.

The expected value is that later phases can use the scaffold to:

- reduce candidate task counts
- prefer local task assignment
- avoid excessive cross-region pulls
- expose obstacle and bottleneck pressure
- keep large-map scheduling bounded under short communication budgets

Small score changes in Phase 1 should be treated as runtime variation unless `plan()` behavior changes.
