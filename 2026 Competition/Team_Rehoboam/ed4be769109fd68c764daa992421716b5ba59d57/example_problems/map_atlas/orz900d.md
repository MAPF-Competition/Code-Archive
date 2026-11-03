# orz900d

- Domain: `game.domain`
- Source map: `game.domain/maps/orz900d.map`
- Render: ![orz900d](orz900d.svg)

## Geometry Summary

- Dimensions: `1491 x 656`
- Traversable cells: `96603` / `978096` (9.88%)
- Connected components: `1`
- Largest component size: `96603`
- Cell degree distribution: `deg1=249`, `deg2=3393`, `deg3=9173`, `deg4=83788`
- Articulation bottlenecks: `369`
- Example instance: `game.domain/orz-example_1800.json`
- Example team size: `1800`
- Example agent counter: `3`
- Example task reveal multiplier: `1.5`
- Example agent density over traversable cells: `0.019`

## Structural Hotspots

- 1. cells x[736,767] y[96,127] | hotspot score 320 | traversable cells 364
- 2. cells x[512,543] y[384,415] | hotspot score 318 | traversable cells 797
- 3. cells x[832,863] y[32,63] | hotspot score 272 | traversable cells 632
- 4. cells x[864,895] y[96,127] | hotspot score 263 | traversable cells 306
- 5. cells x[672,703] y[480,511] | hotspot score 251 | traversable cells 133
- 6. cells x[512,543] y[320,351] | hotspot score 238 | traversable cells 772

## Task-Length Snapshot

- Example task count inspected: 7200
- Total Manhattan route length: p50=449, p90=818, p99=1128
- Errand count per task: min=2, max=2, unique=[2]

## Expected Runtime Risks

- Traversal is uneven: open regions are mixed with a handful of thin road-like connectors.
- Hot spots often emerge around terrain funnels and road junctions rather than uniformly across the map.
- Large detours are possible, but they can become expensive if assignment ignores regional load balance.

## Interpretation Notes

- Hotspot score combines articulation impact and low-degree corridor concentration.
- This report is geometry-driven: it highlights where traffic is structurally likely to compress, not where a specific solver already failed.
- Large open maps can still perform poorly even with few hotspots if task assignment creates too much crossing flow.
