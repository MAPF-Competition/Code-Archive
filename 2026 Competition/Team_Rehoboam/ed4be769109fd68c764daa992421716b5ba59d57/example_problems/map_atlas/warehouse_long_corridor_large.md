# warehouse_long_corridor_large

- Domain: `warehouse.domain`
- Source map: `warehouse.domain/maps/warehouse_long_corridor_large.map`
- Render: ![warehouse_long_corridor_large](warehouse_long_corridor_large.svg)

## Geometry Summary

- Dimensions: `500 x 140`
- Traversable cells: `38643` / `70000` (55.20%)
- Connected components: `1`
- Largest component size: `38643`
- Cell degree distribution: `deg1=0`, `deg2=27511`, `deg3=2954`, `deg4=8178`
- Articulation bottlenecks: `0`
- Example instance: `warehouse.domain/fulfill-example_2500.json`
- Example team size: `2500`
- Example agent counter: `3`
- Example task reveal multiplier: `1.5`
- Example agent density over traversable cells: `0.065`

## Structural Hotspots

- 1. cells x[464,479] y[112,127] | hotspot score 384 | traversable cells 136
- 2. cells x[464,479] y[96,111] | hotspot score 384 | traversable cells 136
- 3. cells x[464,479] y[48,63] | hotspot score 384 | traversable cells 136
- 4. cells x[464,479] y[16,31] | hotspot score 384 | traversable cells 136
- 5. cells x[448,463] y[96,111] | hotspot score 384 | traversable cells 144
- 6. cells x[448,463] y[48,63] | hotspot score 384 | traversable cells 144

## Task-Length Snapshot

- Example task count inspected: 22500
- Total Manhattan route length: p50=175, p90=308, p99=324
- Errand count per task: min=2, max=3, unique=[2, 3]

## Expected Runtime Risks

- Shelf aisles feed into a smaller set of cross aisles, which creates sustained merge pressure.
- Task pickups often cluster in storage bands, so queue spillback from crossings is common.
- Leaving idle robots in aisles can reduce effective lane capacity for long periods.

## Interpretation Notes

- Hotspot score combines articulation impact and low-degree corridor concentration.
- This report is geometry-driven: it highlights where traffic is structurally likely to compress, not where a specific solver already failed.
- Large open maps can still perform poorly even with few hotspots if task assignment creates too much crossing flow.
