# scene_mp_2p_01

- Domain: `iron_harvest.domain`
- Source map: `iron_harvest.domain/maps/scene_mp_2p_01.map`
- Render: ![scene_mp_2p_01](scene_mp_2p_01.svg)

## Geometry Summary

- Dimensions: `1800 x 1912`
- Traversable cells: `2217759` / `3441600` (64.44%)
- Connected components: `47`
- Largest component size: `2109360`
- Cell degree distribution: `deg1=145`, `deg2=6060`, `deg3=44247`, `deg4=2167293`
- Articulation bottlenecks: `537`
- Example instance: `iron_harvest.domain/iron-example_10000.json`
- Example team size: `10000`
- Example agent counter: `3`
- Example task reveal multiplier: `1.0`
- Example agent density over traversable cells: `0.005`

## Structural Hotspots

- 1. cells x[1600,1631] y[864,895] | hotspot score 3643 | traversable cells 681
- 2. cells x[1632,1663] y[896,927] | hotspot score 1797 | traversable cells 612
- 3. cells x[160,191] y[1024,1055] | hotspot score 894 | traversable cells 237
- 4. cells x[608,639] y[480,511] | hotspot score 513 | traversable cells 351
- 5. cells x[160,191] y[992,1023] | hotspot score 491 | traversable cells 651
- 6. cells x[1632,1663] y[672,703] | hotspot score 428 | traversable cells 689

## Task-Length Snapshot

- Example task count inspected: 25000
- Total Manhattan route length: p50=984, p90=1735, p99=2279
- Errand count per task: min=2, max=2, unique=[2]

## Expected Runtime Risks

- The map is large and mostly traversable, so throughput is often limited by long transport commitments rather than pure deadlock.
- Sparse structural bottlenecks still matter, but the main risk is locking too many agents into long second-leg deliveries.
- Planner time lost on full-population coordination can outweigh the benefit of globally better paths.

## Interpretation Notes

- Hotspot score combines articulation impact and low-degree corridor concentration.
- This report is geometry-driven: it highlights where traffic is structurally likely to compress, not where a specific solver already failed.
- Large open maps can still perform poorly even with few hotspots if task assignment creates too much crossing flow.
